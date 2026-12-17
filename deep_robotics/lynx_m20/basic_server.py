"""山猫 M20 basic_server TCP/UDP 原生协议客户端。"""

from __future__ import annotations

import json
import socket
import struct
import threading
import time
from datetime import datetime


SYNC = b"\xeb\x91\xeb\x90"
HEADER = struct.Struct("<4sHHB7x")
HEARTBEAT_INTERVAL_S = 1.0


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
        self.latest = {}
        self.last_error = None
        self._heartbeat = {
            "success_count": 0,
            "failure_count": 0,
            "timeout_count": 0,
            "consecutive_failures": 0,
            "last_success_unix_ms": None,
            "last_response_ms": None,
        }
        self._last_heartbeat_success = None
        self._tcp_connected = False
        self._tcp_connect_count = 0
        self._tcp_disconnect_count = 0
        self._received_frame_count = 0
        self._last_frame_mono = None
        self._udp_send_count = 0
        self._udp_error_count = 0
        self._udp_last_send_mono = None
        self._udp_last_error = None

    def _next_id(self) -> int:
        with self._message_id_lock:
            self._message_id = (self._message_id + 1) & 0xFFFF
            return self._message_id

    def _connect_tcp(self):
        if self._tcp is None:
            sock = socket.create_connection((self.host, self.tcp_port), timeout=self.timeout)
            sock.settimeout(self.timeout)
            self._tcp = sock
            with self._state_lock:
                self._tcp_connected = True
                self._tcp_connect_count += 1

    def _remember(self, payload: dict) -> None:
        body = payload.get("PatrolDevice", {})
        key = f"{body.get('Type')}:{body.get('Command')}"
        now = time.monotonic()
        with self._state_lock:
            self.latest[key] = payload
            self._received_frame_count += 1
            self._last_frame_mono = now

    def request(self, message_type: int, command: int, items: dict | None = None) -> dict:
        if not self.enabled:
            return {"state": "disabled"}
        try:
            with self._tcp_lock:
                self._connect_tcp()
                message_id = self._next_id()
                self._tcp.sendall(encode_frame(message_id, message_type, command, items))
                deadline = time.monotonic() + self.timeout
                while time.monotonic() < deadline:
                    chunk = self._tcp.recv(65536)
                    if not chunk:
                        raise ConnectionResetError("basic_server TCP 对端已关闭连接")
                    for received_id, payload in self._decoder.feed(chunk):
                        self._remember(payload)
                        body = payload.get("PatrolDevice", {})
                        if received_id == message_id and body.get("Type") == int(message_type) and body.get("Command") == int(command):
                            return payload
                raise TimeoutError("basic_server TCP 响应超时")
        except ConnectionResetError:
            self._close_tcp()
            raise

    def send_velocity(self, command: int, items: dict) -> dict:
        if not self.enabled:
            return {"state": "disabled"}
        try:
            with self._udp_lock:
                if self._udp is None:
                    self._udp = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
                message_id = self._next_id()
                self._udp.sendto(encode_frame(message_id, 2, command, items), (self.host, self.udp_port))
        except OSError as exc:
            with self._state_lock:
                self._udp_error_count += 1
                self._udp_last_error = str(exc) or type(exc).__name__
            raise
        sent_at = time.monotonic()
        with self._state_lock:
            self._udp_send_count += 1
            self._udp_last_send_mono = sent_at
            self._udp_last_error = None
        return {"state": "sent", "transport": "udp", "type": 2, "command": command, "message_id": message_id}

    def start(self) -> None:
        if not self.enabled or self._thread:
            return

        def heartbeat():
            while not self._stop.wait(HEARTBEAT_INTERVAL_S):
                self._heartbeat_once()

        self._thread = threading.Thread(target=heartbeat, daemon=True, name="m20-basic-server")
        self._thread.start()

    def _heartbeat_once(self) -> None:
        started = time.monotonic()
        try:
            self.request(100, 100)
        except Exception as exc:
            with self._state_lock:
                self.last_error = str(exc) or type(exc).__name__
                self._heartbeat["failure_count"] += 1
                self._heartbeat["consecutive_failures"] += 1
                if isinstance(exc, TimeoutError):
                    self._heartbeat["timeout_count"] += 1
            self._close_tcp()
        else:
            completed = time.monotonic()
            with self._state_lock:
                self.last_error = None
                self._heartbeat["success_count"] += 1
                self._heartbeat["consecutive_failures"] = 0
                self._heartbeat["last_success_unix_ms"] = time.time_ns() // 1_000_000
                self._heartbeat["last_response_ms"] = round((completed - started) * 1_000, 1)
                self._last_heartbeat_success = completed

    def heartbeat_snapshot(self, now: float | None = None) -> dict:
        stale_after_s = 2 * (HEARTBEAT_INTERVAL_S + self.timeout)
        with self._state_lock:
            current = time.monotonic() if now is None else float(now)
            age_s = None
            if self._last_heartbeat_success is not None:
                age_s = max(0.0, current - self._last_heartbeat_success)

            if not self.enabled:
                status = "disabled"
            elif self._stop.is_set():
                status = "stopped"
            elif self._heartbeat["consecutive_failures"]:
                status = "failed"
            elif age_s is None:
                status = "waiting"
            elif age_s > stale_after_s:
                status = "stale"
            else:
                status = "healthy"

            return {
                **self._heartbeat,
                "status": status,
                "last_success_age_ms": None if age_s is None else round(age_s * 1_000, 1),
                "last_error": self.last_error,
            }

    def comm_snapshot(self, now: float | None = None) -> dict:
        """Read-only lock-safe snapshot of native basic_server TCP and UDP link health."""
        stale_after_s = 2 * (HEARTBEAT_INTERVAL_S + self.timeout)
        with self._state_lock:
            current = time.monotonic() if now is None else float(now)
            hb_age_s = (
                max(0.0, current - self._last_heartbeat_success)
                if self._last_heartbeat_success is not None
                else None
            )
            frame_age_s = (
                max(0.0, current - self._last_frame_mono)
                if self._last_frame_mono is not None
                else None
            )
            udp_age_s = (
                max(0.0, current - self._udp_last_send_mono)
                if self._udp_last_send_mono is not None
                else None
            )

            if not self.enabled:
                tcp_status = "disabled"
                udp_status = "disabled"
            elif self._stop.is_set():
                tcp_status = "stopped"
                udp_status = "stopped"
            else:
                if self._heartbeat["consecutive_failures"]:
                    tcp_status = "failed"
                elif hb_age_s is None:
                    tcp_status = "waiting"
                elif hb_age_s > stale_after_s:
                    tcp_status = "stale"
                else:
                    tcp_status = "healthy"

                if self._udp_last_error is not None:
                    udp_status = "error"
                elif self._udp_send_count > 0:
                    udp_status = "active"
                else:
                    udp_status = "idle"

            return {
                "enabled": self.enabled,
                "host": self.host,
                "tcp_port": self.tcp_port,
                "udp_port": self.udp_port,
                "tcp": {
                    **self._heartbeat,
                    "status": tcp_status,
                    "connected": self._tcp_connected,
                    "connect_count": self._tcp_connect_count,
                    "disconnect_count": self._tcp_disconnect_count,
                    "received_frame_count": self._received_frame_count,
                    "last_frame_age_ms": None if frame_age_s is None else round(frame_age_s * 1_000, 1),
                    "last_success_age_ms": None if hb_age_s is None else round(hb_age_s * 1_000, 1),
                    "last_error": self.last_error,
                },
                "udp": {
                    "status": udp_status,
                    "send_count": self._udp_send_count,
                    "error_count": self._udp_error_count,
                    "last_send_age_ms": None if udp_age_s is None else round(udp_age_s * 1_000, 1),
                    "last_error": self._udp_last_error,
                },
            }

    def snapshot(self) -> dict:
        with self._state_lock:
            latest = dict(self.latest)
            connected = self._tcp_connected
            last_error = self.last_error
        return {"enabled": self.enabled, "host": self.host, "connected": connected, "last_error": last_error, "reports": latest}

    def _close_tcp(self):
        with self._tcp_lock:
            was_connected = self._tcp is not None
            if self._tcp:
                try: self._tcp.close()
                except OSError: pass
                self._tcp = None
            self._decoder = StreamDecoder()
        with self._state_lock:
            self._tcp_connected = False
            if was_connected:
                self._tcp_disconnect_count += 1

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
