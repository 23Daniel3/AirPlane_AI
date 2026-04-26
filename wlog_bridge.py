#!/usr/bin/env python3
"""
wlog_bridge.py — ESP32 WLOG (UDP broadcast) → NT4 localhost + .wpilog

Fluxo:
  ESP32 AP (192.168.4.1)
    └─ UDP broadcast 192.168.4.255:5800 → este script
         ├─ WlogParser  (decodifica binário WLOG)
         ├─ NT4Publisher → localhost:5810  ← AdvantageScope conecta aqui
         └─ WpilogWriter → robot.wpilog    ← replay offline

Dependências:
  pip install robotpy-ntcore

Uso:
  python wlog_bridge.py [--port 5800] [--log-file robot.wpilog] [--verbose]
"""

import socket
import struct
import time
import logging
import argparse
import threading
from typing import Any, Dict, List, Optional, Tuple
from enum import IntEnum
from datetime import datetime

# ── NT4 (robotpy-ntcore) ────────────────────────────────────────────────────
try:
    from ntcore import NetworkTableInstance
    NT_AVAILABLE = True
except ImportError:
    NT_AVAILABLE = False
    print("[AVISO] ntcore não encontrado. Instale: pip install robotpy-ntcore")
    print("        Continuando apenas com gravação .wpilog...")

# ─────────────────────────────────────────────────────────────────────────────
#  Protocolo WLOG — espelha Logger.hpp
# ─────────────────────────────────────────────────────────────────────────────
MAGIC_WLOG = b'\x57\x4C\x4F\x47'   # "WLOG"
MAGIC_WFRG = b'\x57\x46\x52\x47'   # "WFRG" (fragmento)

class LogType(IntEnum):
    DOUBLE   = 0x01
    FLOAT    = 0x02
    INT64    = 0x03
    BOOL     = 0x04
    STRING   = 0x05
    DOUBLE_A = 0x06
    FLOAT_A  = 0x07
    INT64_A  = 0x08
    BOOL_A   = 0x09

# Mapeamento para strings de tipo WPILib (usadas no .wpilog e NT4)
WPILIB_TYPE = {
    LogType.DOUBLE:   "double",
    LogType.FLOAT:    "float",
    LogType.INT64:    "int",
    LogType.BOOL:     "boolean",
    LogType.STRING:   "string",
    LogType.DOUBLE_A: "double[]",
    LogType.FLOAT_A:  "float[]",
    LogType.INT64_A:  "int[]",
    LogType.BOOL_A:   "boolean[]",
}

class WlogEntry:
    __slots__ = ("key", "log_type", "value", "esp_ts_us")
    def __init__(self, key: str, log_type: LogType, value: Any, ts: int):
        self.key        = key
        self.log_type   = log_type
        self.value      = value
        self.esp_ts_us  = ts

class WlogPacket:
    __slots__ = ("esp_ts_us", "entries")
    def __init__(self, ts: int, entries: List[WlogEntry]):
        self.esp_ts_us = ts
        self.entries   = entries

# ─────────────────────────────────────────────────────────────────────────────
#  Parser binário WLOG
# ─────────────────────────────────────────────────────────────────────────────
class WlogParser:
    def __init__(self):
        # {addr_str: {"total": int, "chunks": {idx: bytes}}}
        self._frags: Dict[str, Any] = {}

    def feed(self, data: bytes, addr: Tuple) -> Optional[WlogPacket]:
        if len(data) < 4:
            return None
        magic = data[:4]
        if magic == MAGIC_WFRG:
            return self._reassemble(data, addr)
        if magic == MAGIC_WLOG:
            return self._parse(data)
        return None

    def _reassemble(self, data: bytes, addr: Tuple) -> Optional[WlogPacket]:
        if len(data) < 6:
            return None
        total, idx = data[4], data[5]
        payload    = data[6:]
        key        = f"{addr[0]}:{addr[1]}"

        buf = self._frags.get(key)
        if buf is None or buf["total"] != total:
            self._frags[key] = {"total": total, "chunks": {}}
            buf = self._frags[key]

        buf["chunks"][idx] = payload

        if len(buf["chunks"]) == total:
            assembled = b"".join(buf["chunks"][i] for i in range(total))
            del self._frags[key]
            return self._parse(assembled)
        return None

    def _parse(self, data: bytes) -> Optional[WlogPacket]:
        if len(data) < 10:
            return None
        pos = 0
        if data[pos:pos+4] != MAGIC_WLOG:
            return None
        pos += 4

        ts_us,       = struct.unpack_from('<I', data, pos); pos += 4
        entry_count, = struct.unpack_from('<H', data, pos); pos += 2

        entries = []
        for _ in range(entry_count):
            if pos >= len(data):
                break
            klen        = data[pos]; pos += 1
            key         = data[pos:pos+klen].decode("utf-8", errors="replace"); pos += klen
            type_byte   = data[pos]; pos += 1
            try:
                log_type = LogType(type_byte)
            except ValueError:
                break  # tipo desconhecido, aborta este pacote
            value, pos  = self._parse_value(data, pos, log_type)
            entries.append(WlogEntry(key, log_type, value, ts_us))

        return WlogPacket(ts_us, entries)

    @staticmethod
    def _parse_value(data: bytes, pos: int, t: LogType) -> Tuple[Any, int]:
        if t == LogType.DOUBLE:
            v, = struct.unpack_from('<d', data, pos); pos += 8
        elif t == LogType.FLOAT:
            v, = struct.unpack_from('<f', data, pos); pos += 4
        elif t == LogType.INT64:
            v, = struct.unpack_from('<q', data, pos); pos += 8
        elif t == LogType.BOOL:
            v = bool(data[pos]); pos += 1
        elif t == LogType.STRING:
            n,  = struct.unpack_from('<H', data, pos); pos += 2
            v   = data[pos:pos+n].decode("utf-8", errors="replace"); pos += n
        elif t == LogType.DOUBLE_A:
            n,  = struct.unpack_from('<H', data, pos); pos += 2
            v   = list(struct.unpack_from(f'<{n}d', data, pos)); pos += n * 8
        elif t == LogType.FLOAT_A:
            n,  = struct.unpack_from('<H', data, pos); pos += 2
            v   = list(struct.unpack_from(f'<{n}f', data, pos)); pos += n * 4
        elif t == LogType.INT64_A:
            n,  = struct.unpack_from('<H', data, pos); pos += 2
            v   = list(struct.unpack_from(f'<{n}q', data, pos)); pos += n * 8
        elif t == LogType.BOOL_A:
            n,  = struct.unpack_from('<H', data, pos); pos += 2
            v   = [bool(b) for b in data[pos:pos+n]]; pos += n
        else:
            v = None
        return v, pos

# ─────────────────────────────────────────────────────────────────────────────
#  Gravador de .wpilog nativo (WPILib DataLog format v1.0)
#  Referência: https://github.com/wpilibsuite/allwpilib/blob/main/wpiutil/doc/datalog.md
# ─────────────────────────────────────────────────────────────────────────────
class WpilogWriter:
    # Header: "WPILOG" + version uint16 LE (1.0 = 0x0100) + extra_len uint32 LE (0)
    _HEADER = b'WPILOG\x00\x01\x00\x00\x00\x00'

    def __init__(self, path: str):
        self._f       = open(path, 'wb')
        self._f.write(self._HEADER)
        self._ids: Dict[str, int] = {}
        self._next_id = 1
        self._lock    = threading.Lock()
        self._offset: Optional[int] = None  # diferença pc_ts - esp_ts na 1ª entrada

    def write(self, entry: WlogEntry, pc_ts_us: int):
        with self._lock:
            if self._offset is None:
                self._offset = pc_ts_us - entry.esp_ts_us

            # Timestamp absoluto: base do PC + precisão do ESP32
            ts = entry.esp_ts_us + self._offset

            eid  = self._ensure_entry(entry.key, entry.log_type, ts)
            data = self._encode(entry.log_type, entry.value)
            if data is not None:
                self._write_record(eid, ts, data)

    def _ensure_entry(self, key: str, log_type: LogType, ts: int) -> int:
        if key in self._ids:
            return self._ids[key]
        eid = self._next_id; self._next_id += 1
        self._ids[key] = eid
        # Control record tipo 0x01 (start)
        payload = (
            b'\x01'
            + struct.pack('<I', eid)
            + self._str(key)
            + self._str(WPILIB_TYPE.get(log_type, "double"))
            + self._str('{"source":"ESP32-AP"}')
        )
        self._write_record(0, ts, payload)
        return eid

    def _write_record(self, entry_id: int, timestamp_us: int, data: bytes):
        # Record header: entry_id uint32 + size uint32 + timestamp uint64
        hdr = struct.pack('<IIQ', entry_id, len(data), timestamp_us)
        self._f.write(hdr + data)
        self._f.flush()

    @staticmethod
    def _str(s: str) -> bytes:
        b = s.encode('utf-8')
        return struct.pack('<I', len(b)) + b

    @staticmethod
    def _encode(t: LogType, v: Any) -> Optional[bytes]:
        if v is None: return None
        if t == LogType.DOUBLE:   return struct.pack('<d', float(v))
        if t == LogType.FLOAT:    return struct.pack('<f', float(v))
        if t == LogType.INT64:    return struct.pack('<q', int(v))
        if t == LogType.BOOL:     return struct.pack('<B', 1 if v else 0)
        if t == LogType.STRING:
            b = str(v).encode('utf-8')
            return struct.pack('<I', len(b)) + b
        if t == LogType.DOUBLE_A:
            a = [float(x) for x in v]
            return struct.pack('<I', len(a)) + struct.pack(f'<{len(a)}d', *a)
        if t == LogType.FLOAT_A:
            a = [float(x) for x in v]
            return struct.pack('<I', len(a)) + struct.pack(f'<{len(a)}f', *a)
        if t == LogType.INT64_A:
            a = [int(x) for x in v]
            return struct.pack('<I', len(a)) + struct.pack(f'<{len(a)}q', *a)
        if t == LogType.BOOL_A:
            a = [1 if x else 0 for x in v]
            return struct.pack('<I', len(a)) + bytes(a)
        return None

    def close(self):
        with self._lock:
            if not self._f.closed:
                self._f.close()

# ─────────────────────────────────────────────────────────────────────────────
#  NT4 Publisher (localhost:5810 — AdvantageScope conecta como cliente)
# ─────────────────────────────────────────────────────────────────────────────
class NT4Publisher:
    def __init__(self, table: str = "ESP32"):
        self._available = NT_AVAILABLE
        if not self._available:
            return
        self._inst  = NetworkTableInstance.getDefault()
        # Rodamos como SERVIDOR NT4 em localhost
        # AdvantageScope conecta em 127.0.0.1 (Robot Address)
        self._inst.startServer()
        self._table = self._inst.getTable(table)
        self._pubs: Dict[str, Any] = {}

    def publish(self, entry: WlogEntry):
        if not self._available:
            return
        k, t, v = entry.key, entry.log_type, entry.value
        if k not in self._pubs:
            self._pubs[k] = self._make_publisher(k, t)

        pub = self._pubs.get(k)
        if pub is None:
            return
        try:
            if   t in (LogType.DOUBLE, LogType.FLOAT): pub.set(float(v))
            elif t == LogType.INT64:                    pub.set(int(v))
            elif t == LogType.BOOL:                     pub.set(bool(v))
            elif t == LogType.STRING:                   pub.set(str(v))
            elif t in (LogType.DOUBLE_A, LogType.FLOAT_A):
                pub.set([float(x) for x in v])
            elif t == LogType.INT64_A:
                pub.set([int(x) for x in v])
            elif t == LogType.BOOL_A:
                pub.set([bool(x) for x in v])
        except Exception as exc:
            logging.debug(f"NT publish [{k}]: {exc}")

    def _make_publisher(self, key: str, t: LogType) -> Optional[Any]:
        try:
            if   t == LogType.DOUBLE:   return self._table.getDoubleTopic(key).publish()
            elif t == LogType.FLOAT:    return self._table.getFloatTopic(key).publish()
            elif t == LogType.INT64:    return self._table.getIntegerTopic(key).publish()
            elif t == LogType.BOOL:     return self._table.getBooleanTopic(key).publish()
            elif t == LogType.STRING:   return self._table.getStringTopic(key).publish()
            elif t == LogType.DOUBLE_A: return self._table.getDoubleArrayTopic(key).publish()
            elif t == LogType.FLOAT_A:  return self._table.getFloatArrayTopic(key).publish()
            elif t == LogType.INT64_A:  return self._table.getIntegerArrayTopic(key).publish()
            elif t == LogType.BOOL_A:   return self._table.getBooleanArrayTopic(key).publish()
        except Exception as exc:
            logging.warning(f"Não foi possível criar publisher para '{key}': {exc}")
        return None

# ─────────────────────────────────────────────────────────────────────────────
#  Main loop
# ─────────────────────────────────────────────────────────────────────────────
def run(args: argparse.Namespace):
    logging.basicConfig(
        level   = logging.DEBUG if args.verbose else logging.INFO,
        format  = "%(asctime)s [%(levelname)s] %(message)s",
        datefmt = "%H:%M:%S",
    )
    log = logging.getLogger("wlog_bridge")

    # ── UDP socket ────────────────────────────────────────────────────────────
    # Escuta em INADDR_ANY; recebe tanto unicast quanto broadcast
    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
    sock.setsockopt(socket.SOL_SOCKET, socket.SO_BROADCAST, 1)
    sock.bind(("0.0.0.0", args.port))
    sock.settimeout(1.0)
    log.info(f"UDP escutando em 0.0.0.0:{args.port}")

    # ── NT4 publisher (localhost) ─────────────────────────────────────────────
    nt = NT4Publisher(table="ESP32")
    if NT_AVAILABLE:
        log.info("NT4 server ativo em localhost:5810")
        log.info("→ No AdvantageScope: File > Connect to Robot > address: 127.0.0.1")

    # ── WPILog writer ─────────────────────────────────────────────────────────
    log_path = args.log_file
    if not log_path:
        log_path = f"robot_{datetime.now().strftime('%Y%m%d_%H%M%S')}.wpilog"
    writer = WpilogWriter(log_path)
    log.info(f"Gravando: {log_path}")

    # ── Parser ────────────────────────────────────────────────────────────────
    parser = WlogParser()

    # ── Estatísticas ──────────────────────────────────────────────────────────
    pkts_ok  = 0
    pkts_bad = 0
    t_stats  = time.monotonic()

    log.info("Bridge ativa. Conecte o PC ao Wi-Fi do ESP32 e inicie o firmware.")
    log.info("─" * 60)

    try:
        while True:
            try:
                data, addr = sock.recvfrom(4096)
            except socket.timeout:
                continue
            except OSError as e:
                log.error(f"Erro UDP: {e}")
                continue

            pc_ts = int(time.time() * 1_000_000)
            pkt   = parser.feed(data, addr)

            if pkt is None:
                pkts_bad += 1
                log.debug(f"Pacote ignorado de {addr} ({len(data)} B)")
                continue

            pkts_ok += 1
            log.debug(f"{addr[0]} → {len(pkt.entries)} entries | esp_ts={pkt.esp_ts_us}µs")

            for entry in pkt.entries:
                nt.publish(entry)
                writer.write(entry, pc_ts)

            # Stats a cada 10 s
            now = time.monotonic()
            if now - t_stats >= 10.0:
                log.info(
                    f"[Stats] recebidos={pkts_ok} | inválidos={pkts_bad} "
                    f"| última origem={addr[0]}"
                )
                t_stats = now

    except KeyboardInterrupt:
        log.info("Encerrando...")
    finally:
        sock.close()
        writer.close()
        log.info(f"Log salvo: {log_path}")


def main():
    p = argparse.ArgumentParser(
        description="Bridge ESP32 WLOG (AP/UDP broadcast) → NT4 + .wpilog"
    )
    p.add_argument("--port",     type=int, default=5800,
                   help="Porta UDP (padrão: 5800)")
    p.add_argument("--log-file", default="",
                   help="Caminho do .wpilog (padrão: robot_YYYYMMDD_HHMMSS.wpilog)")
    p.add_argument("--verbose",  action="store_true",
                   help="Log detalhado de cada pacote")
    main_args = p.parse_args()
    run(main_args)


if __name__ == "__main__":
    main()
