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
}


def _has_data(value):
    if isinstance(value, dict):
        return any(map(_has_data, value.values()))
    if isinstance(value, list):
        return any(map(_has_data, value))
    return math.isfinite(value) if isinstance(value, float) else value not in (None, "")


def _finite_number(value):
    return type(value) is int or (type(value) is float and math.isfinite(value))


def _report_error(key, items):
    """Reject failed replies and reports with no data for this command."""
    if not isinstance(items, dict):
        return "invalid"
    code = items.get("ErrorCode", 0)
    if type(code) not in (int, str) or code not in (0, "0"):
        return f"ErrorCode={code}"
    if key == "1002:7":
        location = items.get("LocationStatus")
        value = location.get("Location") if isinstance(location, dict) else None
        return None if _finite_number(value) else "invalid"
    groups = [items.get(field) for field in REPORT_GROUPS[key]]
    if key == "1002:5" and isinstance(items.get("BatteryList"), list):
        groups.extend(items["BatteryList"])
    return None if any(isinstance(group, dict) and _has_data(group) for group in groups) else "invalid"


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
        self._udp = None
        self._decoder = StreamDecoder()
        # Reliable TCP requests may block for up to ``timeout`` while waiting
        # for a reply.  Keep them independent from the 20 Hz UDP velocity
        # stream so a slow heartbeat can never delay motion or its zero frame.
        self._tcp_lock = threading.Lock()
        self._udp_lock = threading.Lock()
        self._message_id_lock = threading.Lock()
        self._state_lock = threading.Lock()
        self._message_id = 0
        self._stop = threading.Event()
        self._thread = None
        self._reports: dict[str, tuple[float, dict]] = {}
        self._report_errors = {}
        self._location = None
        self.last_error = None

    def _next_id(self) -> int:
        with self._message_id_lock:
            self._message_id = (self._message_id + 1) & 0xFFFF
            return self._message_id

    @contextmanager
    def _tcp_session(self):
        with self._tcp_lock:
            try:
                if self._tcp is None:
                    self._tcp = socket.create_connection((self.host, self.tcp_port), timeout=self.timeout)
                yield self._tcp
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
            if error:
                self._report_errors[key] = error
                return body
            self._report_errors.pop(key, None)
            self._reports[key] = time.monotonic(), payload
            if key == "1002:7":
                location = body["Items"]["LocationStatus"]
                confidence = location.get("Confidence")
                self._location = {
                    "code": location["Location"], "report_state": "received",
                    "confidence": confidence if _finite_number(confidence) else None,
                }
        return body

    def latest_report(self, command: int, now=None) -> tuple[float | None, dict]:
        """Return the receipt time and the last valid heartbeat report or its status."""
        with self._state_lock:
            return self._latest_report(command, now)

    def _latest_report(self, command, now=None):
        if not self.enabled:
            return None, {"state": "disabled"}
        key = f"1002:{command}"
        received_at, payload = self._reports.get(key, (None, None))
        error = self._report_errors.get(key)
        # Never attach a previous fix to odometry after a failed location update.
        if error and (received_at is None or command == 7):
            return None, {"state": "invalid" if error == "invalid" else "error", "report": key, "error": error}
        if received_at is None:
            return None, {"state": "waiting", "report": key}
        if (time.monotonic() if now is None else now) - received_at >= REPORT_STALE_AFTER_S:
            return received_at, {"state": "stale", "report": key}
        return received_at, payload

    def report(self, command: int) -> dict:
        return self.latest_report(command)[1]

    def localization(self):
        with self._state_lock:
            _, report = self._latest_report(7)
            if "PatrolDevice" in report:
                return self._location
            return {"code": None, "confidence": None, "report_state": report["state"]}

    def request(self, message_type: int, command: int, items: dict | None = None) -> dict:
        if not self.enabled:
            return {"state": "disabled"}
        with self._tcp_session() as tcp:
            message_id = self._next_id()
            tcp.sendall(encode_frame(message_id, message_type, command, items))
            deadline = time.monotonic() + self.timeout
            while time.monotonic() < deadline:
                try:
                    data = tcp.recv(65536)
                except TimeoutError:
                    break  # Keep the session and partial frame. Late replies have their own message ID.
                if not data:
                    raise ConnectionError("basic_server TCP 连接已关闭")
                response = None
                for received_id, payload in self._decoder.feed(data):
                    body = self._remember(payload)
                    if received_id == message_id and body.get("Type") == int(message_type) and body.get("Command") == int(command):
                        response = payload
                if response is not None:
                    return response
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
            while not self._stop.wait(1.0):
                try:
                    self.request(100, 100)
                    self.last_error = None
                except Exception as exc:
                    self.last_error = str(exc)
        self._thread = threading.Thread(target=heartbeat, daemon=True, name="m20-basic-server")
        self._thread.start()

    def snapshot(self) -> dict:
        with self._state_lock:
            latest = {key: payload for key, (_, payload) in self._reports.items()}
            errors = dict(self._report_errors)
            connected = self._tcp is not None
        return {"enabled": self.enabled, "host": self.host, "connected": connected,
                "last_error": self.last_error, "reports": latest, "report_errors": errors}

    def _close_tcp(self):
        # Caller holds _tcp_lock. Invalidate reports before another request can reconnect.
        with self._state_lock:
            tcp, self._tcp = self._tcp, None
            self._reports.clear()
            self._report_errors.clear()
            self._location = None
        self._decoder = StreamDecoder()
        if tcp is not None:
            try: tcp.close()
            except OSError: pass

    def _close_udp(self):
        with self._udp_lock:
            if self._udp:
                try: self._udp.close()
                except OSError: pass
                self._udp = None

    def _close_sockets(self):
        with self._tcp_lock:
            self._close_tcp()
        self._close_udp()

    def close(self) -> None:
        self._stop.set()
        self._close_sockets()
