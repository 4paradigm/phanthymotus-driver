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


def _protocol_int(value):
    """Accept decimal and space-separated hexadecimal fields from basic_server."""
    if type(value) is int:
        return value
    text = "".join(str(value).split())
    return int(text, 10 if text.isdecimal() else 16)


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
        if not data:
            raise ConnectionError("basic_server TCP connection closed")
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
            message_id, payload = decode_frame(bytes(self.buffer[:total]))
            if not isinstance(payload, dict) or not isinstance(payload.get("PatrolDevice"), dict):
                raise ValueError("invalid basic_server response")
            frames.append((message_id, payload))
            del self.buffer[:total]
        return frames


class BasicServerClient:
    """可靠指令走 TCP，高频速度指令走 UDP，并用 1Hz 心跳接收状态上报。"""

    FAULT_QUERY = (1002, 3)
    FAULT_POLL_INTERVAL_SEC = 2.0
    FAULT_TIMEOUT_SEC = 0.25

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
        self._tcp_lock = threading.RLock()
        self._udp_lock = threading.Lock()
        self._message_id_lock = threading.Lock()
        self._state_lock = threading.Lock()
        self._message_id = 0
        self._stop = threading.Event()
        self._thread = None
        self._fault_report_at = self._fault_query_error = None
        self.latest = {}
        self.last_error = None

    def _next_id(self) -> int:
        with self._message_id_lock:
            self._message_id = (self._message_id + 1) & 0xFFFF
            return self._message_id

    def latest_fault_report(self):
        with self._state_lock:
            report = self.latest.get("1002:3")
            error = self._fault_query_error or (self.last_error if report is None else None)
            return report, self._fault_report_at, error

    def _remember(self, payload: dict) -> None:
        body = payload.get("PatrolDevice", {})
        body["Type"] = _protocol_int(body.get("Type"))
        body["Command"] = _protocol_int(body.get("Command"))
        # Fault replies are solicited. Only the matching request can commit one.
        if (body["Type"], body["Command"]) == self.FAULT_QUERY:
            return
        key = f"{body.get('Type')}:{body.get('Command')}"
        with self._state_lock:
            self.latest[key] = payload

    def request(self, message_type: int, command: int, items: dict | None = None) -> dict:
        if not self.enabled:
            return {"state": "disabled"}
        with self._tcp_lock:
            return self._exchange((int(message_type), int(command)), items)

    def _exchange(self, query, items=None):
        """Perform one request under the caller's TCP lock, including all interleaved reports."""
        fault = query == self.FAULT_QUERY
        timeout = min(self.timeout, self.FAULT_TIMEOUT_SEC) if fault else self.timeout
        deadline = time.monotonic() + timeout
        sent = False
        try:
            if self._stop.is_set():
                raise ConnectionError("basic_server closed")
            if self._tcp is None:
                self._tcp = socket.create_connection((self.host, self.tcp_port), timeout=timeout)
            message_id = self._next_id()
            self._tcp.settimeout(max(0, deadline - time.monotonic()))
            self._tcp.sendall(encode_frame(message_id, *query, items))
            sent = True
            self._tcp.settimeout(max(0, deadline - time.monotonic()))
            reply = None
            while time.monotonic() < deadline:
                for received_id, payload in self._decoder.feed(self._tcp.recv(65536)):
                    self._remember(payload)
                    body = payload.get("PatrolDevice", {})
                    if reply is None and received_id == message_id and (body["Type"], body["Command"]) == query:
                        reply = payload
                # Process every interleaved report in the batch before returning the reply.
                if reply is not None:
                    if fault:
                        with self._state_lock:
                            self.latest["1002:3"] = reply
                            self._fault_report_at, self._fault_query_error = time.monotonic(), None
                    return reply
                self._tcp.settimeout(max(0, deadline - time.monotonic()))
            raise TimeoutError("basic_server TCP 响应超时")
        except (OSError, ValueError) as exc:
            # Keep a healthy connection after a fault read timeout with no partial frame.
            read_timeout = sent and isinstance(exc, TimeoutError) and not self._decoder.buffer
            if not fault or not read_timeout:
                self._close_tcp()
            if fault:
                with self._state_lock:
                    self._fault_query_error = str(exc) or type(exc).__name__
            raise

    def send_velocity(self, command: int, items: dict) -> dict:
        if not self.enabled:
            return {"state": "disabled"}
        with self._udp_lock:
            if self._udp is None:
                self._udp = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
            message_id = self._next_id()
            self._udp.sendto(encode_frame(message_id, 2, command, items), (self.host, self.udp_port))
        return {"state": "sent", "transport": "udp", "type": 2, "command": command, "message_id": message_id}

    def _heartbeat(self):
        next_beat = next_fault = time.monotonic() + 1.0
        while not self._stop.wait(max(0, next_beat - time.monotonic())):
            try:
                self.request(100, 100)
                self.last_error = None
            except (OSError, ValueError) as exc:
                self.last_error = str(exc) or type(exc).__name__
            # Skip missed beats and only poll when there is room before the next one.
            now = time.monotonic()
            tick = next_beat + int(now - next_beat)
            next_beat = tick + 1.0
            if self.last_error or tick < next_fault or now + self.FAULT_TIMEOUT_SEC > next_beat:
                continue
            if self._stop.is_set() or not self._tcp_lock.acquire(blocking=False):
                continue
            try:
                next_fault = tick + self.FAULT_POLL_INTERVAL_SEC
                self._exchange(self.FAULT_QUERY)
            except (OSError, ValueError):
                pass  # _exchange recorded the error for the next diagnostics tick.
            finally:
                self._tcp_lock.release()

    def start(self) -> None:
        if not self.enabled or self._thread:
            return

        self._thread = threading.Thread(target=self._heartbeat, daemon=True, name="m20-basic-server")
        self._thread.start()

    def snapshot(self) -> dict:
        with self._state_lock:
            latest = dict(self.latest)
        return {"enabled": self.enabled, "host": self.host, "connected": self._tcp is not None, "last_error": self.last_error, "reports": latest}

    def _close_tcp(self):
        with self._tcp_lock:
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
