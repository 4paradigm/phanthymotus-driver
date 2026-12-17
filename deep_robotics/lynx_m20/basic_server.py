"""山猫 M20 basic_server TCP/UDP 原生协议客户端。"""

from __future__ import annotations

import json
import select
import socket
import struct
import threading
import time
from datetime import datetime


SYNC = b"\xeb\x91\xeb\x90"
HEADER = struct.Struct("<4sHHB7x")
BASIC_STATUS_PERIOD_S = 0.5  # 1002/6 is pushed at 2 Hz.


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
        self._basic_received_at = None
        self._message_id = 0
        self._stop = threading.Event()
        self._thread = None
        self.latest = {}
        self.last_error = None

    def _next_id(self) -> int:
        with self._message_id_lock:
            self._message_id = (self._message_id + 1) & 0xFFFF
            return self._message_id

    def _connect_tcp(self):
        if self._tcp is None:
            self._tcp = socket.create_connection((self.host, self.tcp_port), timeout=self.timeout)
            self._tcp.settimeout(self.timeout)

    def _receive(self, deadline: float) -> list[tuple[int, dict]]:
        remaining = deadline - time.monotonic()
        if remaining <= 0:
            raise TimeoutError("basic_server TCP 响应超时")
        self._tcp.settimeout(remaining)
        try:
            data = self._tcp.recv(65536)
        finally:
            self._tcp.settimeout(self.timeout)
        if not data:
            raise ConnectionError("basic_server TCP 连接已关闭")
        frames = self._decoder.feed(data)
        # feed() has already consumed the entire batch, including reports
        # following a matching reply in the same TCP read.
        with self._state_lock:
            for _, payload in frames:
                body = payload.get("PatrolDevice") if isinstance(payload, dict) else None
                if not isinstance(body, dict):
                    raise ValueError("basic_server 响应缺少 PatrolDevice")
                self.latest[f"{body.get('Type')}:{body.get('Command')}"] = payload
                if (body.get("Type"), body.get("Command")) == (1002, 6):
                    self._basic_received_at = time.monotonic()
        return frames

    def _request_locked(self, message_type: int, command: int, items: dict | None, deadline: float):
        message_id = self._next_id()
        self._tcp.sendall(encode_frame(message_id, message_type, command, items))
        while True:
            frames = self._receive(deadline)
            for index, (received_id, payload) in enumerate(frames):
                body = payload["PatrolDevice"]
                if (received_id, body.get("Type"), body.get("Command")) == (message_id, message_type, command):
                    return payload, frames[index + 1:]

    def request(self, message_type: int, command: int, items: dict | None = None, *, expected_basic=None) -> dict:
        if not self.enabled:
            return {"state": "disabled"}
        with self._tcp_lock:
            # A sleep precheck can be overtaken while queued for the TCP lock.
            # Never carry it across a reconnect, a control command or a stale sample.
            if expected_basic is not None and (
                self._basic_received_at is None
                or time.monotonic() - self._basic_received_at >= BASIC_STATUS_PERIOD_S
                or self.latest.get("1002:6", {}).get("PatrolDevice") is not expected_basic
            ):
                return {"state": "precondition_failed", "reason": "basic_status_changed"}
            self._connect_tcp()
            if message_type != 100:
                self._basic_received_at = None
            reply, _ = self._request_locked(message_type, command, items, time.monotonic() + self.timeout)
            return reply

    def read_basic_status(self) -> dict:
        """Read a 2 Hz push after a matching heartbeat, never a queued sample."""
        if not self.enabled:
            return {"state": "disabled"}
        with self._tcp_lock:
            self._connect_tcp()
            tcp = self._tcp
            deadline = time.monotonic() + self.timeout
            _, trailing = self._request_locked(100, 100, None, deadline)
            previous = self.latest.get("1002:6")
            if any(payload is previous for _, payload in trailing):
                return previous

        # Let other TCP commands run while waiting. They may consume the
        # next push, so check the cache and socket again under the lock.
        while True:
            remaining = deadline - time.monotonic()
            if remaining <= 0:
                raise TimeoutError("basic_server 基础状态上报超时")
            ready, _, _ = select.select([tcp], [], [], min(remaining, 0.1))
            with self._tcp_lock:
                if self._tcp is not tcp:
                    raise ConnectionError("basic_server TCP 连接已更换")
                if time.monotonic() >= deadline:
                    raise TimeoutError("basic_server 基础状态上报超时")
                if ready and select.select([tcp], [], [], 0)[0]:
                    self._receive(deadline)
                report = self.latest.get("1002:6")
                if report is not previous:
                    return report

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
                    self._close_tcp()
        self._thread = threading.Thread(target=heartbeat, daemon=True, name="m20-basic-server")
        self._thread.start()

    def snapshot(self) -> dict:
        with self._state_lock:
            latest = dict(self.latest)
        return {"enabled": self.enabled, "host": self.host, "connected": self._tcp is not None, "last_error": self.last_error, "reports": latest}

    def _close_tcp(self):
        with self._tcp_lock:
            self._basic_received_at = None
            if self._tcp:
                try: self._tcp.close()
                except OSError: pass
                self._tcp = None
            self._decoder = StreamDecoder()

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
