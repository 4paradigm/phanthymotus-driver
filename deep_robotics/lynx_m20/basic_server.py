"""山猫 M20 basic_server TCP/UDP 原生协议客户端。"""

from __future__ import annotations

import json
import math
import socket
import struct
import threading
import time
from contextlib import contextmanager
from datetime import datetime


SYNC = b"\xeb\x91\xeb\x90"
HEADER = struct.Struct("<4sHHB7x")
REPORT_STALE_AFTER_S = 3.0
REPORT_GROUPS = {
    "1002:4": ("MotionStatus", "MotorStatus"),
    "1002:5": ("BatteryStatus", "DeviceTemperature", "DevEnable", "GPS", "CPU"),
    "1002:6": ("BasicStatus",),
    "1002:7": ("LocationStatus",),
    "1007:3": ("LocationStatus",),
}


def _has_data(value):
    if isinstance(value, (dict, list)):
        return any(map(_has_data, value.values() if isinstance(value, dict) else value))
    return math.isfinite(value) if isinstance(value, float) else value not in (None, "")


def _finite_number(value):
    return type(value) is int or (type(value) is float and math.isfinite(value))


def _report_error(key, items):
    if not isinstance(items, dict):
        return "invalid"
    if (code := str(items.get("ErrorCode", 0))) != "0":
        return f"ErrorCode={code}"
    if key == "1002:6" and type(items.get("ControlUsageMode")) is int:
        return None  # Mode feedback may arrive without a BasicStatus wrapper.
    if key in ("1002:7", "1007:3"):
        status = items.get("LocationStatus")
        return None if isinstance(status, dict) and _finite_number(status.get("Location")) else "invalid"
    groups = [items.get(field) for field in REPORT_GROUPS[key]]
    if key == "1002:5" and isinstance(items.get("BatteryList"), list):
        groups.extend(items["BatteryList"])
    return None if any(_has_data(group) for group in groups if isinstance(group, dict)) else "invalid"


def encode_frame(message_id: int, message_type: int, command: int, items: dict | None = None) -> bytes:
    payload = json.dumps(
        {
            "PatrolDevice": {
                "Type": int(message_type),
                "Command": int(command),
                "Time": datetime.now().astimezone().strftime("%Y-%m-%d %H:%M:%S.%f")[:-3],
                "Items": items or {},
            }
        },
        ensure_ascii=False,
        separators=(",", ":"),
    ).encode("utf-8")
    return HEADER.pack(SYNC, len(payload), message_id & 0xFFFF, 1) + payload


def decode_frame(frame: bytes) -> tuple[int, dict]:
    if len(frame) < HEADER.size:
        raise ValueError("basic_server 报文头不完整")
    sync, length, message_id, data_format = HEADER.unpack_from(frame)
    if sync != SYNC:
        raise ValueError("basic_server 同步字符错误")
    if data_format != 1:
        raise ValueError("当前 Driver 仅支持官方推荐的 JSON ASDU")
    if len(frame) != HEADER.size + length:
        raise ValueError("basic_server ASDU 长度不匹配")
    return message_id, json.loads(frame[HEADER.size:].decode("utf-8"))


class StreamDecoder:
    def __init__(self):
        self.buffer = bytearray()

    def feed(self, data: bytes) -> list[tuple[int, dict]]:
        self.buffer.extend(data)
        frames = []
        while True:
            offset = self.buffer.find(SYNC)
            if offset < 0:
                self.buffer[:] = self.buffer[-3:]
                break
            if offset:
                del self.buffer[:offset]
            if len(self.buffer) < HEADER.size:
                break
            _, length, _, _ = HEADER.unpack_from(self.buffer)
            total = HEADER.size + length
            if len(self.buffer) < total:
                break
            frames.append(decode_frame(bytes(self.buffer[:total])))
            del self.buffer[:total]
        return frames


class BasicServerClient:
    """可靠指令走 TCP，高频速度指令走 UDP，并用 1Hz 心跳接收状态上报。"""

    def __init__(self, config: dict):
        native = config.get("basic_server", {})
        self.host = str(native.get("host", "10.21.31.103"))
        self.udp_port = int(native.get("udp_port", 30000))
        self.tcp_port = int(native.get("tcp_port", 30001))
        self.timeout = float(native.get("timeout", 1.5))
        self.enabled = bool(native.get("enabled", True))
        self._tcp = None
        self._reply_timeouts = 0
        self._udp = None
        self._decoder = StreamDecoder()
        # Reliable TCP requests may block for up to ``timeout`` while waiting
        # for a reply.  Keep them independent from the 20 Hz UDP velocity
        # stream so a slow heartbeat can never delay motion or its zero frame.
        self._tcp_lock = threading.RLock()
        self._udp_lock = threading.Lock()
        self._message_id_lock = threading.Lock()
        self._state_lock = threading.Lock()
        self._message_id = 0
        self._stop = threading.Event()
        self._thread = None
        self._reports = {}  # key -> (received_at, valid payload, error)
        self.last_error = None

    def _next_id(self) -> int:
        with self._message_id_lock:
            self._message_id = (self._message_id + 1) & 0xFFFF
            return self._message_id

    @contextmanager
    def _tcp_session(self):
        if self._tcp is None:
            self._tcp = socket.create_connection((self.host, self.tcp_port), timeout=self.timeout)
            self._tcp.settimeout(self.timeout)
        try:
            yield
        except (OSError, ValueError):
            self._close_tcp()
            raise

    def _remember(self, payload: dict) -> dict:
        body = payload.get("PatrolDevice") if isinstance(payload, dict) else None
        if not isinstance(body, dict):
            return {}
        key = f"{body.get('Type')}:{body.get('Command')}"
        error = _report_error(key, body.get("Items")) if key in REPORT_GROUPS else None
        with self._state_lock:
            self._reports[key] = (time.monotonic(), None if error else payload, error)
        return body

    def read_report(self, key: str, *, since: float, max_age: float) -> dict | None:
        with self._state_lock:
            received_at, payload, _ = self._reports.get(key, (0.0, None, None))
            if received_at <= since or time.monotonic() - received_at > max_age:
                return None
            return payload

    def report(self, command: int) -> dict:
        if not self.enabled:
            return {"state": "disabled"}
        with self._state_lock:
            key = f"1002:{command}"
            if command == 7:
                # The M20 navigation report table says 1007/3, its JSON example says 1002/7.
                key = max((key, "1007:3"), key=lambda k: self._reports.get(k, (0,))[0])
            return self._report(key, time.monotonic())

    def _report(self, key, now):
        received_at, payload, error = self._reports.get(key, (None, None, None))
        if error:
            return {"state": "invalid" if error == "invalid" else "error", "report": key, "error": error}
        if received_at is None:
            return {"state": "waiting", "report": key}
        return payload if now - received_at < REPORT_STALE_AFTER_S else {"state": "stale", "report": key}

    def localization(self):
        report = self.report(7)
        if "PatrolDevice" not in report:
            return {"code": None, "confidence": None, "report_state": report["state"]}
        location = report["PatrolDevice"]["Items"]["LocationStatus"]
        confidence = location.get("Confidence")
        return {"code": location["Location"], "report_state": "received",
                "confidence": confidence if _finite_number(confidence) else None}

    def request(self, message_type: int, command: int, items: dict | None = None) -> dict:
        if not self.enabled:
            return {"state": "disabled"}
        with self._tcp_lock, self._tcp_session():
            message_id = self._next_id()
            self._tcp.sendall(encode_frame(message_id, message_type, command, items))
            deadline = time.monotonic() + self.timeout
            while time.monotonic() < deadline:
                try:
                    data = self._tcp.recv(65536)
                except TimeoutError:
                    break
                if not data:
                    raise ConnectionError("basic_server TCP 连接已关闭")
                # TCP pushes and replies share this socket. Cache every frame, even after the matching reply.
                response = None
                for received_id, payload in self._decoder.feed(data):
                    body = self._remember(payload)
                    if received_id == message_id and body.get("Type") == int(message_type) and body.get("Command") == int(command):
                        response = payload
                if response is not None:
                    self._reply_timeouts = 0
                    return response
            # One late reply is tolerated. Two timeouts indicate a half-open session.
            self._reply_timeouts += 1
            if self._reply_timeouts >= 2:
                self._close_tcp()
        raise TimeoutError("basic_server TCP 响应超时")

    def send_velocity(self, command: int, items: dict) -> dict:
        if not self.enabled:
            return {"state": "disabled"}
        with self._udp_lock:
            if self._udp is None:
                self._udp = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
            message_id = self._next_id()
            self._udp.sendto(encode_frame(message_id, 2, command, items), (self.host, self.udp_port))
        return {"state": "sent", "transport": "udp", "type": 2, "command": command, "message_id": message_id}

    def start(self) -> None:
        if not self.enabled or self._thread:
            return
        def heartbeat():
            while not self._stop.is_set():
                deadline = time.monotonic() + 1.0
                try:
                    self.request(100, 100)
                    self.last_error = None
                except Exception as exc:
                    self.last_error = str(exc)
                self._stop.wait(max(0, deadline - time.monotonic()))
        self._thread = threading.Thread(target=heartbeat, daemon=True, name="m20-basic-server")
        self._thread.start()

    def snapshot(self) -> dict:
        with self._state_lock:
            now = time.monotonic()
            latest = {k: data for k, (_, data, error) in self._reports.items() if not error}
            errors = {k: error for k, (_, _, error) in self._reports.items() if error}
            stale = [k for k in latest if k in REPORT_GROUPS and self._report(k, now).get("state") == "stale"]
            return dict(enabled=self.enabled, host=self.host, connected=self._tcp is not None,
                        last_error=self.last_error, reports=latest, stale_reports=stale, report_errors=errors)

    def _close_tcp(self):
        with self._tcp_lock:
            if self._tcp:
                try: self._tcp.close()
                except OSError: pass
                self._tcp = None
            self._decoder = StreamDecoder()
            self._reply_timeouts = 0
            with self._state_lock:
                self._reports.clear()

    def _close_udp(self):
        with self._udp_lock:
            if self._udp:
                try: self._udp.close()
                except OSError: pass
                self._udp = None

    def _close_sockets(self):
        self._close_tcp()
        self._close_udp()

    def close(self) -> None:
        self._stop.set()
        self._close_sockets()
