#!/usr/bin/env python3
"""
wlog_bridge.py — ESP32 WLOG (structs WPILib) → NT4 + .wpilog
Corrigido: Compatibilidade nativa com Schemas AdvantageScope e WPILog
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

try:
    from ntcore import NetworkTableInstance
    NT_AVAILABLE = True
except ImportError:
    NT_AVAILABLE = False
    print("[AVISO] ntcore não encontrado. Instale: pip install robotpy-ntcore")

class LogType(IntEnum):
    DOUBLE   = 0x01; FLOAT    = 0x02; INT64    = 0x03; BOOL     = 0x04; STRING   = 0x05
    DOUBLE_A = 0x06; FLOAT_A  = 0x07; INT64_A  = 0x08; BOOL_A   = 0x09
    TRANSLATION2D = 0x10; ROTATION2D    = 0x11; POSE2D        = 0x12
    TRANSLATION3D = 0x13; ROTATION3D    = 0x14; POSE3D        = 0x15
    SWERVE_STATE  = 0x16; SWERVE_POS    = 0x17; CHASSIS_SPEED = 0x18
    TWIST2D       = 0x19; TWIST3D       = 0x1A
    POSE2D_A      = 0x20; POSE3D_A      = 0x21; TRANS2D_A     = 0x22; TRANS3D_A     = 0x23
    SWERVE_STATE_A= 0x24; SWERVE_POS_A  = 0x25

TYPE_INFO: Dict[LogType, Tuple[str, int]] = {
    LogType.DOUBLE:        ("double",                         8),
    LogType.FLOAT:         ("float",                          4),
    LogType.INT64:         ("int",                            8),
    LogType.BOOL:          ("boolean",                        1),
    LogType.STRING:        ("string",                         0),
    LogType.DOUBLE_A:      ("double[]",                       8),
    LogType.FLOAT_A:       ("float[]",                        4),
    LogType.INT64_A:       ("int[]",                          8),
    LogType.BOOL_A:        ("boolean[]",                      1),
    LogType.TRANSLATION2D: ("struct:Translation2d",          16),
    LogType.ROTATION2D:    ("struct:Rotation2d",              8),
    LogType.POSE2D:        ("struct:Pose2d",                 24),
    LogType.TRANSLATION3D: ("struct:Translation3d",          24),
    LogType.ROTATION3D:    ("struct:Rotation3d",             32),
    LogType.POSE3D:        ("struct:Pose3d",                 56),
    LogType.SWERVE_STATE:  ("struct:SwerveModuleState",      16),
    LogType.SWERVE_POS:    ("struct:SwerveModulePosition",   16),
    LogType.CHASSIS_SPEED: ("struct:ChassisSpeeds",          24),
    LogType.TWIST2D:       ("struct:Twist2d",                24),
    LogType.TWIST3D:       ("struct:Twist3d",                48),
    LogType.POSE2D_A:      ("struct:Pose2d[]",               24),
    LogType.POSE3D_A:      ("struct:Pose3d[]",               56),
    LogType.TRANS2D_A:     ("struct:Translation2d[]",        16),
    LogType.TRANS3D_A:     ("struct:Translation3d[]",        24),
    LogType.SWERVE_STATE_A:("struct:SwerveModuleState[]",    16),
    LogType.SWERVE_POS_A:  ("struct:SwerveModulePosition[]", 16),
}

WPILIB_SCHEMAS: Dict[str, str] = {
    "Translation2d":         "double x;double y",
    "Rotation2d":            "double value",
    "Pose2d":                "Translation2d translation;Rotation2d rotation",
    "Translation3d":         "double x;double y;double z",
    "Quaternion":            "double w;double x;double y;double z",
    "Rotation3d":            "Quaternion q",
    "Pose3d":                "Translation3d translation;Rotation3d rotation",
    "SwerveModuleState":     "double speed;Rotation2d angle",
    "SwerveModulePosition":  "double distance;Rotation2d angle",
    "ChassisSpeeds":         "double vx;double vy;double omega",
    "Twist2d":               "double dx;double dy;double dtheta",
    "Twist3d":               "double dx;double dy;double dz;double rx;double ry;double rz",
}

MAGIC_WLOG = b'\x57\x4C\x4F\x47'
MAGIC_WFRG = b'\x57\x46\x52\x47'

class WlogEntry:
    __slots__ = ("key", "log_type", "raw_bytes", "esp_ts_us")
    def __init__(self, key: str, log_type: LogType, raw_bytes: bytes, ts: int):
        self.key       = key
        self.log_type  = log_type
        self.raw_bytes = raw_bytes
        self.esp_ts_us = ts

class WlogPacket:
    __slots__ = ("esp_ts_us", "entries")
    def __init__(self, ts: int, entries: List[WlogEntry]):
        self.esp_ts_us = ts
        self.entries   = entries

class WlogParser:
    def __init__(self):
        self._frags: Dict[str, Any] = {}

    def feed(self, data: bytes, addr: Tuple) -> Optional[WlogPacket]:
        if len(data) < 4: return None
        magic = data[:4]
        if magic == MAGIC_WFRG: return self._reassemble(data, addr)
        if magic == MAGIC_WLOG: return self._parse(data)
        return None

    def _reassemble(self, data: bytes, addr: Tuple) -> Optional[WlogPacket]:
        if len(data) < 6: return None
        total, idx = data[4], data[5]
        payload = data[6:]
        key = f"{addr[0]}:{addr[1]}"
        buf = self._frags.setdefault(key, {"total": total, "chunks": {}})
        if buf["total"] != total:
            buf = self._frags[key] = {"total": total, "chunks": {}}
        buf["chunks"][idx] = payload
        if len(buf["chunks"]) == total:
            assembled = b"".join(buf["chunks"][i] for i in range(total))
            del self._frags[key]
            return self._parse(assembled)
        return None

    def _parse(self, data: bytes) -> Optional[WlogPacket]:
        if len(data) < 10: return None
        pos = 0
        if data[pos:pos+4] != MAGIC_WLOG: return None
        pos += 4
        ts_us, = struct.unpack_from('<I', data, pos); pos += 4
        entry_count, = struct.unpack_from('<H', data, pos); pos += 2

        entries = []
        for _ in range(entry_count):
            if pos >= len(data): break
            klen = data[pos]; pos += 1
            key = data[pos:pos+klen].decode("utf-8", errors="replace"); pos += klen
            try:
                log_type = LogType(data[pos])
            except ValueError:
                break
            pos += 1

            raw_bytes, pos = self._extract_raw(data, pos, log_type)
            entries.append(WlogEntry(key, log_type, raw_bytes, ts_us))

        return WlogPacket(ts_us, entries)

    def _extract_raw(self, data: bytes, pos: int, t: LogType) -> Tuple[bytes, int]:
        if t == LogType.DOUBLE: return data[pos:pos+8], pos+8
        if t == LogType.FLOAT:  return data[pos:pos+4], pos+4 # Mantém os 4 bytes para o .wpilog
        if t == LogType.INT64:  return data[pos:pos+8], pos+8
        if t == LogType.BOOL:   return data[pos:pos+1], pos+1
        if t == LogType.STRING:
            slen, = struct.unpack_from('<H', data, pos); pos += 2
            return data[pos:pos+slen], pos+slen

        # Arrays - Removemos o prefixo de contagem para encaixar perfeitamente no WPILog e NT4
        if t in (LogType.DOUBLE_A, LogType.INT64_A, LogType.BOOL_A, LogType.FLOAT_A):
            count, = struct.unpack_from('<H', data, pos); pos += 2
            if t == LogType.DOUBLE_A: bytes_len = count * 8
            elif t == LogType.FLOAT_A: bytes_len = count * 4
            elif t == LogType.INT64_A: bytes_len = count * 8
            else: bytes_len = count
            raw = data[pos:pos+bytes_len]; pos += bytes_len
            return raw, pos

        if 0x10 <= t <= 0x1A:
            elem_bytes = TYPE_INFO.get(t, (None, 0))[1]
            return data[pos:pos+elem_bytes], pos+elem_bytes

        if 0x20 <= t <= 0x25:
            count, = struct.unpack_from('<H', data, pos); pos += 2
            elem_size = TYPE_INFO.get(t, (None, 0))[1]
            bytes_len = count * elem_size
            raw = data[pos:pos+bytes_len]; pos += bytes_len
            return raw, pos

        return b'', pos

class WpilogWriter:
    _HEADER = b'WPILOG\x00\x01\x00\x00\x00\x00'

    def __init__(self, path: str):
        self._f = open(path, 'wb')
        self._f.write(self._HEADER)
        self._ids: Dict[str, int] = {}
        self._next_id = 1
        self._lock = threading.Lock()
        self._offset: Optional[int] = None
        self._schemas_sent: set = set()

    def write(self, entry: WlogEntry, pc_ts_us: int):
        with self._lock:
            if self._offset is None:
                self._offset = pc_ts_us - entry.esp_ts_us
            ts = entry.esp_ts_us + self._offset
            
            type_str = TYPE_INFO.get(entry.log_type, ("raw", 0))[0]
            if type_str.startswith("struct:"):
                struct_name = type_str.replace("struct:", "").rstrip("[]")
                self._ensure_schema(struct_name, ts)

            eid = self._ensure_entry(entry.key, entry.log_type, ts, type_str)
            data = self._encode_for_wpilog(entry)
            if data is not None:
                self._write_record(eid, ts, data)

    def _ensure_schema(self, struct_name: str, ts: int):
        """Registra schemas recursivamente no .wpilog (Exigência do WPILib)"""
        if struct_name in self._schemas_sent: return
        self._schemas_sent.add(struct_name)
        schema_str = WPILIB_SCHEMAS.get(struct_name)
        if not schema_str: return

        # Registra dependências primeiro
        for dep in ["Translation2d", "Rotation2d", "Translation3d", "Rotation3d", "Quaternion"]:
            if dep in schema_str: self._ensure_schema(dep, ts)

        key = f"/.schema/struct:{struct_name}"
        eid = self._next_id; self._next_id += 1
        self._ids[key] = eid

        payload = b'\x01' + struct.pack('<I', eid) + self._str(key) + self._str("raw") + self._str("{}")
        self._write_record(0, ts, payload)
        self._write_record(eid, ts, schema_str.encode('utf-8'))

    def _ensure_entry(self, key: str, log_type: LogType, ts: int, type_str: str) -> int:
        if key in self._ids: return self._ids[key]
        eid = self._next_id; self._next_id += 1
        self._ids[key] = eid

        payload = b'\x01' + struct.pack('<I', eid) + self._str(key) + self._str(type_str) + self._str('{"source":"ESP32-AP"}')
        self._write_record(0, ts, payload)
        return eid

    def _encode_for_wpilog(self, entry: WlogEntry) -> Optional[bytes]:
        if entry.log_type == LogType.STRING:
            return struct.pack('<I', len(entry.raw_bytes)) + entry.raw_bytes
        return entry.raw_bytes  # Agora perfeitamente formatado na extração

    def _write_record(self, entry_id: int, timestamp_us: int, data: bytes):
        hdr = struct.pack('<IIQ', entry_id, len(data), timestamp_us)
        self._f.write(hdr + data)
        self._f.flush()

    @staticmethod
    def _str(s: str) -> bytes:
        b = s.encode('utf-8')
        return struct.pack('<I', len(b)) + b

    def close(self):
        with self._lock:
            if not self._f.closed: self._f.close()

class NT4Publisher:
    def __init__(self, table: str = "ESP32"):
        self._available = NT_AVAILABLE
        if not self._available: return
        self._inst = NetworkTableInstance.getDefault()
        self._inst.startServer()
        self._table = self._inst.getTable(table)
        self._pubs: Dict[str, Any] = {}
        self._raw_topics: Dict[str, Any] = {}
        self._schemas_sent: set = set()

    def publish(self, entry: WlogEntry):
        if not self._available: return
        k, t, b = entry.key, entry.log_type, entry.raw_bytes

        try:
            if t == LogType.DOUBLE:
                self._get_pub(k, t).set(struct.unpack('<d', b)[0])
            elif t == LogType.FLOAT:
                self._get_pub(k, t).set(struct.unpack('<f', b)[0])  # Desempacota Float corretamente
            elif t == LogType.INT64:
                self._get_pub(k, t).set(struct.unpack('<q', b)[0])
            elif t == LogType.BOOL:
                self._get_pub(k, t).set(bool(b[0]))
            elif t == LogType.STRING:
                self._get_pub(k, t).set(b.decode('utf-8', errors='replace'))
            elif t == LogType.DOUBLE_A:
                vals = list(struct.unpack(f'<{len(b)//8}d', b))
                self._get_pub(k, t).set(vals)
            elif t == LogType.FLOAT_A:
                vals = list(struct.unpack(f'<{len(b)//4}f', b))
                self._get_pub(k, t).set([float(v) for v in vals])
            elif t == LogType.INT64_A:
                vals = list(struct.unpack(f'<{len(b)//8}q', b))
                self._get_pub(k, t).set(vals)
            elif t == LogType.BOOL_A:
                self._get_pub(k, t).set([bool(x) for x in b])
            else:
                self._publish_raw(k, t, b)
        except Exception as exc:
            logging.debug(f"NT publish [{k}]: {exc}")

    def _get_pub(self, key: str, t: LogType):
        if key in self._pubs: return self._pubs[key]
        if t == LogType.DOUBLE or t == LogType.FLOAT: pub = self._table.getDoubleTopic(key).publish()
        elif t == LogType.INT64: pub = self._table.getIntegerTopic(key).publish()
        elif t == LogType.BOOL: pub = self._table.getBooleanTopic(key).publish()
        elif t == LogType.STRING: pub = self._table.getStringTopic(key).publish()
        elif t in (LogType.DOUBLE_A, LogType.FLOAT_A): pub = self._table.getDoubleArrayTopic(key).publish()
        elif t == LogType.INT64_A: pub = self._table.getIntegerArrayTopic(key).publish()
        elif t == LogType.BOOL_A: pub = self._table.getBooleanArrayTopic(key).publish()
        else: pub = self._table.getDoubleTopic(key).publish()
        self._pubs[key] = pub
        return pub

    def _publish_schema(self, struct_name: str):
        """Publica o schema no NT4 em /.schema/struct:Name para o AS decodificar"""
        if struct_name in self._schemas_sent: return
        self._schemas_sent.add(struct_name)
        schema_str = WPILIB_SCHEMAS.get(struct_name)
        if not schema_str: return

        for dep in ["Translation2d", "Rotation2d", "Translation3d", "Rotation3d", "Quaternion"]:
            if dep in schema_str: self._publish_schema(dep)

        topic = self._inst.getRawTopic(f"/.schema/struct:{struct_name}")
        pub = topic.publish("raw")
        pub.set(schema_str.encode('utf-8'))
        self._raw_topics[f"schema_{struct_name}"] = pub # Garante que a ref não se perca

    def _publish_raw(self, key: str, t: LogType, raw: bytes):
        type_str = TYPE_INFO.get(t, ("raw", 0))[0]
        
        # Garante que o AS conheça essa struct
        if type_str.startswith("struct:"):
            struct_name = type_str.replace("struct:", "").rstrip("[]")
            self._publish_schema(struct_name)

        if key not in self._raw_topics:
            topic = self._inst.getRawTopic(f"ESP32/{key}")
            pub   = topic.publish(type_str)
            self._raw_topics[key] = pub

        try:
            self._raw_topics[key].set(raw)
        except Exception as exc:
            logging.debug(f"NT raw publish [{key}]: {exc}")

def run(args: argparse.Namespace):
    logging.basicConfig(level=logging.DEBUG if args.verbose else logging.INFO, format="%(asctime)s [%(levelname)s] %(message)s", datefmt="%H:%M:%S")
    log = logging.getLogger("wlog_bridge")

    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
    sock.setsockopt(socket.SOL_SOCKET, socket.SO_BROADCAST, 1)
    sock.bind(("0.0.0.0", args.port))
    sock.settimeout(1.0)
    log.info(f"UDP escutando em 0.0.0.0:{args.port}")

    nt = NT4Publisher(table="ESP32")
    if NT_AVAILABLE:
        log.info("NT4 server ativo em localhost:5810")
        log.info("→ AdvantageScope: File > Connect to Robot > 127.0.0.1")

    log_path = args.log_file or f"robot_{datetime.now().strftime('%Y%m%d_%H%M%S')}.wpilog"
    writer = WpilogWriter(log_path)
    log.info(f"Gravando: {log_path}")

    parser = WlogParser()
    pkts_ok = pkts_bad = 0
    t_stats = time.monotonic()

    log.info("Bridge ativa. Conecte o PC ao Wi-Fi do ESP32.")
    log.info("─" * 60)

    try:
        while True:
            try:
                data, addr = sock.recvfrom(4096)
            except socket.timeout: continue
            except OSError as e:
                log.error(f"Erro UDP: {e}"); continue

            pc_ts = int(time.time() * 1_000_000)
            pkt = parser.feed(data, addr)

            if pkt is None:
                pkts_bad += 1
                continue

            pkts_ok += 1
            for entry in pkt.entries:
                nt.publish(entry)
                writer.write(entry, pc_ts)

            now = time.monotonic()
            if now - t_stats >= 10.0:
                log.info(f"[Stats] ok={pkts_ok} bad={pkts_bad} src={addr[0]}")
                t_stats = now

    except KeyboardInterrupt:
        log.info("Encerrando...")
    finally:
        sock.close(); writer.close()
        log.info(f"Log salvo: {log_path}")

if __name__ == "__main__":
    p = argparse.ArgumentParser(description="ESP32 WLOG structs → NT4 + .wpilog")
    p.add_argument("--port", type=int, default=5800)
    p.add_argument("--log-file", default="")
    p.add_argument("--verbose", action="store_true")
    run(p.parse_args())