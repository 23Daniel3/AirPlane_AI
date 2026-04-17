#!/usr/bin/env python3
"""
AirPlane Ground Control Station
================================
Real-time telemetry dashboard using DearPyGui (GPU-accelerated via OpenGL).

Run:
    pip install dearpygui
    python dashboard.py

Connect your PC to the "AirPlane_Network" WiFi before launching.
"""

import socket
import struct
import threading
import time
import math
from collections import deque
from dataclasses import dataclass, field
from typing import Dict, Optional, Callable, Tuple

import dearpygui.dearpygui as dpg

# ==============================================================================
#  Protocol — mirrors Protocol.hpp exactly
#  If you add a field/command in the firmware, add it here too.
# ==============================================================================

SYNC_1        = 0xAA
SYNC_2        = 0x55
PKT_TELEMETRY = 0x54  # 'T'
PKT_COMMAND   = 0x43  # 'C'

# Telemetry field ID → human-readable name
FIELD_NAMES: Dict[int, str] = {
    0x01: "roll",
    0x02: "pitch",
    0x03: "yaw",
    0x04: "accel_x",
    0x05: "accel_y",
    0x06: "accel_z",
    0x07: "altitude",
    0x08: "airspeed",
    0x09: "battery_v",
    0x0A: "loop_time_us",
    0x0B: "rssi",
}

FIELD_UNITS: Dict[str, str] = {
    "roll":         "°",
    "pitch":        "°",
    "yaw":          "°",
    "accel_x":      "m/s²",
    "accel_y":      "m/s²",
    "accel_z":      "m/s²",
    "altitude":     "m",
    "airspeed":     "m/s",
    "battery_v":    "V",
    "loop_time_us": "μs",
    "rssi":         "dBm",
}

# Command IDs
CMD_SET_THROTTLE  = 0x01
CMD_SET_AILERON   = 0x02
CMD_SET_ELEVATOR  = 0x03
CMD_SET_RUDDER    = 0x04
CMD_ARM           = 0x10
CMD_DISARM        = 0x11
CMD_CALIBRATE_IMU = 0x20


def _crc8(data: bytes) -> int:
    """CRC-8 Dallas/Maxim — must match firmware implementation."""
    crc = 0
    for b in data:
        crc ^= b
        for _ in range(8):
            crc = ((crc << 1) ^ 0x31) if (crc & 0x80) else (crc << 1)
            crc &= 0xFF
    return crc


def build_command_packet(cmd_id: int, value: float) -> bytes:
    """Build a complete binary command frame to send to the ESP32."""
    payload = struct.pack('<Bf', cmd_id, value)
    crc     = _crc8(payload)
    header  = struct.pack('<BBBH', SYNC_1, SYNC_2, PKT_COMMAND, len(payload))
    return header + payload + bytes([crc])


# ==============================================================================
#  Protocol Parser — Stateful binary frame parser
# ==============================================================================

class ProtocolParser:
    """
    Stateful byte-by-byte frame parser. Feed raw TCP bytes into feed();
    decoded telemetry fields are dispatched to the on_telemetry callback.
    """

    _WAIT_SYNC1, _WAIT_SYNC2, _WAIT_TYPE, _WAIT_LEN_LO, \
    _WAIT_LEN_HI, _READ_PAYLOAD, _WAIT_CRC = range(7)

    def __init__(self, on_telemetry: Callable[[Dict[str, float]], None]):
        self._cb      = on_telemetry
        self._state   = self._WAIT_SYNC1
        self._type    = 0
        self._len     = 0
        self._buf     = bytearray()
        self._good    = 0  # stats
        self._bad     = 0

    def feed(self, data: bytes):
        for b in data:
            self._byte(b)

    @property
    def stats(self) -> Tuple[int, int]:
        return self._good, self._bad

    def _byte(self, b: int):
        s = self._state

        if s == self._WAIT_SYNC1:
            if b == SYNC_1:
                self._state = self._WAIT_SYNC2

        elif s == self._WAIT_SYNC2:
            self._state = self._WAIT_TYPE if b == SYNC_2 else self._WAIT_SYNC1

        elif s == self._WAIT_TYPE:
            self._type  = b
            self._state = self._WAIT_LEN_LO

        elif s == self._WAIT_LEN_LO:
            self._len   = b
            self._state = self._WAIT_LEN_HI

        elif s == self._WAIT_LEN_HI:
            self._len  |= (b << 8)
            self._buf   = bytearray()
            # Sanity bound: reject absurdly large payloads
            self._state = self._READ_PAYLOAD if 0 < self._len < 256 else self._WAIT_SYNC1

        elif s == self._READ_PAYLOAD:
            self._buf.append(b)
            if len(self._buf) >= self._len:
                self._state = self._WAIT_CRC

        elif s == self._WAIT_CRC:
            expected = _crc8(bytes(self._buf))
            if b == expected:
                self._dispatch(self._type, bytes(self._buf))
                self._good += 1
            else:
                self._bad += 1
            self._state = self._WAIT_SYNC1

    def _dispatch(self, pkt_type: int, payload: bytes):
        if pkt_type != PKT_TELEMETRY or len(payload) < 1:
            return

        num_fields = payload[0]
        offset     = 1
        data: Dict[str, float] = {}

        for _ in range(num_fields):
            if offset + 5 > len(payload):
                break
            fid   = payload[offset]
            value = struct.unpack_from('<f', payload, offset + 1)[0]
            offset += 5

            name = FIELD_NAMES.get(fid)
            if name:
                data[name] = value

        if data:
            self._cb(data)


# ==============================================================================
#  Telemetry Store — Thread-safe rolling time-series buffer
# ==============================================================================

HISTORY_SECONDS = 12
HISTORY_HZ      = 50   # max expected packet rate


@dataclass
class TimeSeries:
    maxlen: int
    times:  deque = field(init=False)
    values: deque = field(init=False)

    def __post_init__(self):
        self.times  = deque(maxlen=self.maxlen)
        self.values = deque(maxlen=self.maxlen)

    def push(self, t: float, v: float):
        self.times.append(t)
        self.values.append(v)

    def snapshot(self) -> Tuple[list, list]:
        return list(self.times), list(self.values)


class TelemetryStore:
    def __init__(self):
        self._series:  Dict[str, TimeSeries] = {}
        self._latest:  Dict[str, float]      = {}
        self._lock     = threading.Lock()
        self._t0       = time.monotonic()
        self._maxlen   = HISTORY_SECONDS * HISTORY_HZ

    def update(self, fields: Dict[str, float]):
        t = time.monotonic() - self._t0
        with self._lock:
            for k, v in fields.items():
                if k not in self._series:
                    self._series[k] = TimeSeries(maxlen=self._maxlen)
                self._series[k].push(t, v)
                self._latest[k] = v

    def snapshot(self, name: str) -> Tuple[list, list]:
        with self._lock:
            if name in self._series:
                return self._series[name].snapshot()
            return [], []

    def latest(self, name: str) -> Optional[float]:
        with self._lock:
            return self._latest.get(name)


# ==============================================================================
#  Connection Manager — Reconnecting TCP client on a background thread
# ==============================================================================

class ConnectionManager(threading.Thread):

    ESP_IP   = "192.168.4.1"
    ESP_PORT = 8080

    def __init__(self,
                 store:     TelemetryStore,
                 on_status: Callable[[str, str], None]):
        super().__init__(daemon=True, name="CommsThread")
        self._store      = store
        self._on_status  = on_status
        self._parser     = ProtocolParser(store.update)
        self._sock:      Optional[socket.socket] = None
        self._connected  = False
        self._running    = True
        self._send_q:    list = []
        self._q_lock     = threading.Lock()
        self._pkt_count  = 0
        self._pkt_ts     = time.monotonic()
        self.pps         = 0.0

    def send(self, cmd_id: int, value: float):
        pkt = build_command_packet(cmd_id, value)
        with self._q_lock:
            self._send_q.append(pkt)

    def stop(self):
        self._running = False

    def run(self):
        while self._running:
            self._on_status("connecting", f"Connecting to {self.ESP_IP}:{self.ESP_PORT}…")
            try:
                s = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
                s.settimeout(4.0)
                s.connect((self.ESP_IP, self.ESP_PORT))
                s.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
                s.settimeout(0.05)  # 50ms recv timeout (non-blocking feel)
                self._sock = s
                self._connected = True
                self._on_status("connected", f"Connected  ●  {self.ESP_IP}:{self.ESP_PORT}")
            except Exception as e:
                self._on_status("error", f"Connect failed: {e}")
                time.sleep(2)
                continue

            try:
                while self._running and self._connected:
                    # ---- Flush send queue ----
                    with self._q_lock:
                        for pkt in self._send_q:
                            self._sock.sendall(pkt)
                        self._send_q.clear()

                    # ---- Receive telemetry ----
                    try:
                        data = self._sock.recv(512)
                        if not data:
                            raise ConnectionResetError("Remote closed")
                        self._parser.feed(data)
                        self._pkt_count += 1
                    except socket.timeout:
                        pass

                    # ---- Compute PPS ----
                    now = time.monotonic()
                    elapsed = now - self._pkt_ts
                    if elapsed >= 1.0:
                        self.pps       = self._pkt_count / elapsed
                        self._pkt_count = 0
                        self._pkt_ts    = now

            except Exception as e:
                self._on_status("disconnected", f"Disconnected: {e}")
                self._connected = False
                try:
                    self._sock.close()
                except Exception:
                    pass
                time.sleep(1)


# ==============================================================================
#  Dashboard — DearPyGui UI
# ==============================================================================

# Colour palette (RGBA)
PALETTE = {
    "roll":         (255,  90,  90, 255),
    "pitch":        ( 90, 220, 100, 255),
    "yaw":          ( 90, 160, 255, 255),
    "accel_x":      (255, 200,  80, 255),
    "accel_y":      ( 80, 230, 200, 255),
    "accel_z":      (200,  90, 255, 255),
    "altitude":     (255, 240, 100, 255),
    "airspeed":     ( 80, 230, 230, 255),
    "battery_v":    (255, 150,  50, 255),
    "loop_time_us": (160, 160, 160, 255),
    "rssi":         (200, 200,  90, 255),
}

# Which fields appear in which plot panel
PLOT_GROUPS = {
    "Attitude  (Roll / Pitch / Yaw)": ["roll", "pitch", "yaw"],
    "Accelerometers  (X / Y / Z)":    ["accel_x", "accel_y", "accel_z"],
    "Navigation":                      ["altitude", "airspeed"],
    "System":                          ["battery_v", "loop_time_us"],
}

# Gauge display in the top bar
GAUGE_FIELDS = ["roll", "pitch", "yaw", "altitude", "airspeed", "battery_v"]


class Dashboard:

    def __init__(self):
        self._store  = TelemetryStore()
        self._status_text  = "Initializing…"
        self._status_color = (180, 180, 180, 255)

        self._conn = ConnectionManager(
            store=self._store,
            on_status=self._on_status,
        )

        # DPG item tags
        self._series: Dict[str, int] = {}   # field → series tag
        self._y_axes: Dict[str, int] = {}   # plot_title → y-axis tag
        self._x_axes: Dict[str, int] = {}   # plot_title → x-axis tag

    # --------------------------------------------------------------------------
    #  Status callback (called from comms thread)
    # --------------------------------------------------------------------------

    def _on_status(self, state: str, msg: str):
        colors = {
            "connected":    ( 80, 220, 100, 255),
            "connecting":   (255, 200,  60, 255),
            "disconnected": (255,  80,  80, 255),
            "error":        (255,  60,  60, 255),
        }
        self._status_text  = msg
        self._status_color = colors.get(state, (180, 180, 180, 255))

    # --------------------------------------------------------------------------
    #  Theme
    # --------------------------------------------------------------------------

    def _apply_theme(self):
        with dpg.theme() as global_theme:
            with dpg.theme_component(dpg.mvAll):
                dpg.add_theme_color(dpg.mvThemeCol_WindowBg,      ( 14,  16,  24, 255))
                dpg.add_theme_color(dpg.mvThemeCol_ChildBg,       ( 20,  23,  34, 255))
                dpg.add_theme_color(dpg.mvThemeCol_FrameBg,       ( 28,  32,  48, 255))
                dpg.add_theme_color(dpg.mvThemeCol_FrameBgHovered,( 38,  44,  66, 255))
                dpg.add_theme_color(dpg.mvThemeCol_TitleBg,       ( 20,  23,  34, 255))
                dpg.add_theme_color(dpg.mvThemeCol_TitleBgActive, ( 30,  80, 160, 255))
                dpg.add_theme_color(dpg.mvThemeCol_Button,        ( 30,  80, 160, 255))
                dpg.add_theme_color(dpg.mvThemeCol_ButtonHovered, ( 45, 110, 200, 255))
                dpg.add_theme_color(dpg.mvThemeCol_ButtonActive,  ( 20,  60, 130, 255))
                dpg.add_theme_color(dpg.mvThemeCol_SliderGrab,    ( 60, 140, 255, 255))
                dpg.add_theme_color(dpg.mvThemeCol_SliderGrabActive,(80, 180, 255, 255))
                dpg.add_theme_color(dpg.mvThemeCol_Header,        ( 30,  80, 160, 200))
                dpg.add_theme_color(dpg.mvThemeCol_HeaderHovered, ( 45, 110, 200, 200))
                dpg.add_theme_color(dpg.mvThemeCol_Separator,     ( 40,  45,  65, 255))
                dpg.add_theme_color(dpg.mvThemeCol_Text,          (220, 225, 240, 255))
                dpg.add_theme_style(dpg.mvStyleVar_WindowRounding,  10)
                dpg.add_theme_style(dpg.mvStyleVar_FrameRounding,    6)
                dpg.add_theme_style(dpg.mvStyleVar_GrabRounding,     4)
                dpg.add_theme_style(dpg.mvStyleVar_ItemSpacing,      8, 6)
                dpg.add_theme_style(dpg.mvStyleVar_WindowPadding,   12, 10)
        dpg.bind_theme(global_theme)

    def _series_theme(self, field: str) -> int:
        color = PALETTE.get(field, (200, 200, 200, 255))
        with dpg.theme() as t:
            with dpg.theme_component(dpg.mvLineSeries):
                dpg.add_theme_color(dpg.mvPlotCol_Line,  color,
                                    category=dpg.mvThemeCat_Plots)
                dpg.add_theme_style(dpg.mvPlotStyleVar_LineWeight, 2.0,
                                    category=dpg.mvThemeCat_Plots)
        return t

    # --------------------------------------------------------------------------
    #  Build UI
    # --------------------------------------------------------------------------

    def _build(self):
        dpg.create_context()
        self._apply_theme()

        dpg.create_viewport(
            title="✈  AirPlane Ground Control Station",
            width=1340, height=840,
            min_width=900, min_height=600,
        )
        dpg.setup_dearpygui()

        with dpg.window(tag="__main__", no_title_bar=True, no_move=True, no_resize=True):

            # ----------------------------------------------------------------
            #  Header bar
            # ----------------------------------------------------------------
            with dpg.group(horizontal=True):
                dpg.add_text("✈  AirPlane GCS",
                             color=(100, 190, 255, 255))
                dpg.add_spacer(width=20)
                dpg.add_text("●", tag="ui_dot",  color=(200, 80, 80, 255))
                dpg.add_text("",  tag="ui_status")
                dpg.add_spacer(width=30)
                dpg.add_text("", tag="ui_pps", color=(130, 140, 160, 255))

            dpg.add_separator()
            dpg.add_spacer(height=6)

            # ----------------------------------------------------------------
            #  Gauge strip (top bar with live readouts)
            # ----------------------------------------------------------------
            with dpg.group(horizontal=True):
                for fname in GAUGE_FIELDS:
                    unit = FIELD_UNITS.get(fname, "")
                    color = PALETTE.get(fname, (220, 225, 240, 255))
                    with dpg.child_window(width=185, height=68, border=True):
                        dpg.add_text(f"  {fname.upper().replace('_',' ')}",
                                     color=(130, 165, 210, 255))
                        with dpg.group(horizontal=True):
                            dpg.add_text("---", tag=f"gauge_{fname}",
                                         color=color)
                            dpg.add_text(f" {unit}", color=(130, 140, 160, 255))

            dpg.add_spacer(height=8)

            # ----------------------------------------------------------------
            #  Two-column layout: plots | controls
            # ----------------------------------------------------------------
            with dpg.group(horizontal=True):

                # ---- Left: Plots ----
                with dpg.child_window(width=-320, height=-1, border=False):
                    for title, fields in PLOT_GROUPS.items():
                        open_by_default = title.startswith("Attitude")
                        with dpg.collapsing_header(label=title,
                                                   default_open=open_by_default):
                            height = 230 if open_by_default else 200
                            with dpg.plot(height=height, width=-1,
                                          anti_aliased=True):
                                dpg.add_plot_legend(location=dpg.mvPlot_Location_NorthEast,
                                                    outside=False)
                                x_tag = dpg.add_plot_axis(dpg.mvXAxis,
                                                          label="Time (s)",
                                                          auto_fit=True)
                                with dpg.plot_axis(dpg.mvYAxis, label="",
                                                   auto_fit=True) as y_tag:
                                    for f in fields:
                                        s_tag = dpg.add_line_series([], [],
                                                                     label=f)
                                        dpg.bind_item_theme(s_tag,
                                                            self._series_theme(f))
                                        self._series[f] = s_tag
                                self._y_axes[title] = y_tag
                                self._x_axes[title] = x_tag

                # ---- Right: Control panel ----
                with dpg.child_window(width=310, height=-1, border=True):
                    # -- Arm / Disarm --
                    dpg.add_text("FLIGHT CONTROLS",
                                 color=(130, 165, 210, 255))
                    dpg.add_separator()
                    dpg.add_spacer(height=4)

                    with dpg.group(horizontal=True):
                        dpg.add_button(
                            label="  ARM  ✅",
                            width=142, height=38,
                            callback=lambda: self._conn.send(CMD_ARM, 1.0),
                        )
                        dpg.add_button(
                            label="DISARM  ❌",
                            width=142, height=38,
                            callback=lambda: self._conn.send(CMD_DISARM, 0.0),
                        )

                    dpg.add_spacer(height=12)

                    # -- Channel sliders --
                    sliders = [
                        ("Throttle  [0 – 100%]",    "ctrl_thr",  0.0, 100.0, CMD_SET_THROTTLE),
                        ("Aileron   [-100 – +100%]", "ctrl_ail", -100.0, 100.0, CMD_SET_AILERON),
                        ("Elevator  [-100 – +100%]", "ctrl_ele", -100.0, 100.0, CMD_SET_ELEVATOR),
                        ("Rudder    [-100 – +100%]", "ctrl_rud", -100.0, 100.0, CMD_SET_RUDDER),
                    ]
                    for label, tag, lo, hi, cmd_id in sliders:
                        dpg.add_text(label, color=(180, 190, 210, 255))
                        # Capture cmd_id in default arg to avoid closure bug
                        dpg.add_slider_float(
                            tag=tag, min_value=lo, max_value=hi,
                            default_value=0.0, width=-1,
                            callback=lambda s, v, c=cmd_id: self._conn.send(c, v),
                        )
                        dpg.add_spacer(height=6)

                    dpg.add_separator()
                    dpg.add_spacer(height=8)

                    # -- Utility buttons --
                    dpg.add_text("UTILITIES", color=(130, 165, 210, 255))
                    dpg.add_separator()
                    dpg.add_spacer(height=4)
                    dpg.add_button(
                        label="Calibrate IMU",
                        width=-1, height=32,
                        callback=lambda: self._conn.send(CMD_CALIBRATE_IMU, 1.0),
                    )

                    dpg.add_spacer(height=12)
                    dpg.add_separator()
                    dpg.add_spacer(height=8)

                    # -- Diagnostics --
                    dpg.add_text("DIAGNOSTICS", color=(130, 165, 210, 255))
                    dpg.add_separator()
                    dpg.add_text("Loop time:")
                    dpg.add_text("---", tag="gauge_loop_time_us",
                                 color=PALETTE.get("loop_time_us"))

                    dpg.add_spacer(height=6)
                    good, bad = 0, 0
                    dpg.add_text("Packets (good/bad):")
                    dpg.add_text("0 / 0", tag="ui_pkt_stats",
                                 color=(160, 170, 190, 255))

        dpg.set_primary_window("__main__", True)
        dpg.show_viewport()

    # --------------------------------------------------------------------------
    #  Per-frame update — called every rendered frame (~60fps)
    # --------------------------------------------------------------------------

    def _update(self):
        # Status bar
        dpg.set_value("ui_status", self._status_text)
        dpg.configure_item("ui_dot", color=self._status_color)
        dpg.set_value("ui_pps", f"{self._conn.pps:.1f} pkt/s")

        # Packet stats
        good, bad = self._conn._parser.stats
        dpg.set_value("ui_pkt_stats", f"{good} / {bad}")

        # Gauges
        for fname in GAUGE_FIELDS + ["loop_time_us"]:
            val  = self._store.latest(fname)
            gtag = f"gauge_{fname}"
            if val is not None and dpg.does_item_exist(gtag):
                dpg.set_value(gtag, f"{val:8.2f}")

        # Plot series
        for title, fields in PLOT_GROUPS.items():
            any_data = False
            for fname in fields:
                if fname not in self._series:
                    continue
                xs, ys = self._store.snapshot(fname)
                if xs:
                    dpg.set_value(self._series[fname], [xs, ys])
                    any_data = True

    # --------------------------------------------------------------------------
    #  Run
    # --------------------------------------------------------------------------

    def run(self):
        self._build()
        self._conn.start()

        while dpg.is_dearpygui_running():
            self._update()
            dpg.render_dearpygui_frame()

        self._conn.stop()
        dpg.destroy_context()


# ==============================================================================
#  Entry point
# ==============================================================================

if __name__ == "__main__":
    print("AirPlane GCS starting…")
    print("Make sure you are connected to 'AirPlane_Network' WiFi.\n")
    Dashboard().run()