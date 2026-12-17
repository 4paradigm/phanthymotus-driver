"""山猫 M20 basic_server TCP/UDP 原生协议客户端。"""

from __future__ import annotations

import json
import socket
import struct
import threading
import time
from collections import deque
from datetime import datetime

SYNC = b"\xeb\x91\xeb\x90"
HEADER = struct.Struct("<4sHHB7x")
HEARTBEAT_INTERVAL_S = 1.0
HEARTBEAT_WINDOW_S = 60
UDP_IDLE_AFTER_S = 3.0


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
        self._tcp_lock = threading.RLock()
        self._udp_lock = threading.Lock()
        self._message_id_lock = threading.Lock()
        self._state_lock = threading.Lock()
        self._message_id = 0
        self._stop = threading.Event()
        self._thread = None
        self.latest = {}
        self.last_error = None
        self._hb = {"success_count": 0, "failure_count": 0, "timeout_count": 0,
                    "consecutive_failures": 0, "last_success_unix_ms": None, "last_response_ms": None}
        self._hb_ok_at = self._udp_ok_at = self._udp_err = None
        # Each completed heartbeat contributes its duration in ms or None on failure.
        self._recent: deque[tuple[float, float | None]] = deque(
            maxlen=int(HEARTBEAT_WINDOW_S / HEARTBEAT_INTERVAL_S) + 1
        )
        self._failure_since: float | None = None
        self._last_failure: str | None = None
        self._last_failure_unix_ms: int | None = None
        self._last_recovery_ms: float | None = None
        self._tcp_up = False
        self._tcp_disconnects = self._udp_sends = self._udp_errs = 0

    def _next_id(self) -> int:
        with self._message_id_lock:
            self._message_id = (self._message_id + 1) & 0xFFFF
            return self._message_id

    def _connect_tcp(self):
        if self._tcp is None:
            sock = socket.create_connection((self.host, self.tcp_port), timeout=self.timeout)
            self._tcp = sock
            with self._state_lock:
                self._tcp_up = True

    def _remember(self, payload: dict) -> None:
        body = payload.get("PatrolDevice", {})
        key = f"{body.get('Type')}:{body.get('Command')}"
        with self._state_lock:
            self.latest[key] = payload

    def request(self, message_type: int, command: int, items: dict | None = None) -> dict:
        if not self.enabled:
            return {"state": "disabled"}
        with self._tcp_lock:
            deadline = time.monotonic() + self.timeout
            try:
                self._connect_tcp()
                message_id = self._next_id()
                remaining = deadline - time.monotonic()
                if remaining <= 0:
                    raise TimeoutError("basic_server TCP 响应超时")
                self._tcp.settimeout(remaining)
                self._tcp.sendall(encode_frame(message_id, message_type, command, items))
                while True:
                    remaining = deadline - time.monotonic()
                    if remaining <= 0:
                        raise TimeoutError("basic_server TCP 响应超时")
                    self._tcp.settimeout(remaining)
                    frames = self._decoder.feed(self._tcp.recv(65536))
                    response = None
                    for received_id, payload in frames:
                        body = payload.get("PatrolDevice") if isinstance(payload, dict) else None
                        if not isinstance(body, dict):
                            raise ConnectionError("basic_server invalid response envelope")
                        self._remember(payload)
                        if (received_id, body.get("Type"), body.get("Command")) == (
                            message_id, int(message_type), int(command)
                        ):
                            response = payload
                    # Cache all reports even when they follow the reply in a single read.
                    if response is not None:
                        return response
            except (OSError, ValueError, RecursionError) as exc:
                # Only the failing request owns this socket. A later caller can reconnect.
                self._close_tcp(exc)
                raise

    def send_velocity(self, command: int, items: dict) -> dict:
        if not self.enabled:
            return {"state": "disabled"}
        with self._udp_lock:
            try:
                if self._udp is None:
                    self._udp = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
                message_id = self._next_id()
                frame = encode_frame(message_id, 2, command, items)
                self._udp.sendto(frame, (self.host, self.udp_port))
            except OSError as exc:
                with self._state_lock:
                    self._udp_errs += 1
                    self._udp_err = str(exc) or type(exc).__name__
                raise
            with self._state_lock:
                self._udp_sends += 1
                self._udp_ok_at = time.monotonic()
                self._udp_err = None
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
        # Keep the result associated with this session until accounting is complete.
        with self._tcp_lock:
            if self._stop.is_set() or not self.enabled:
                return
            started = time.monotonic()
            try:
                self.request(100, 100)
            except (OSError, ValueError, RecursionError) as exc:
                with self._state_lock:
                    self._hb["failure_count"] += 1
                    self._hb["consecutive_failures"] += 1
                    if isinstance(exc, TimeoutError):
                        self._hb["timeout_count"] += 1
                    self._recent.append((time.monotonic(), None))
                return

            done = time.monotonic()
            response_ms = (done - started) * 1_000
            with self._state_lock:
                if self._failure_since is not None:
                    self._last_recovery_ms = round((done - self._failure_since) * 1_000, 1)
                    self._failure_since = None
                self.last_error = None
                self._hb["success_count"] += 1
                self._hb["consecutive_failures"] = 0
                self._hb["last_success_unix_ms"] = time.time_ns() // 1_000_000
                self._hb["last_response_ms"] = round(response_ms, 1)
                self._hb_ok_at = done
                self._recent.append((done, response_ms))

    def _recent_heartbeats(self, now: float) -> dict:
        """Read the bounded window under _state_lock without advancing it on queries."""
        cutoff = now - HEARTBEAT_WINDOW_S
        samples = [ms for stamp, ms in self._recent if cutoff < stamp <= now]
        replies = [ms for ms in samples if ms is not None]
        return {
            "attempts_60s": len(samples),
            "success_pct_60s": round(100 * len(replies) / len(samples), 1) if samples else None,
            "avg_response_ms_60s": round(sum(replies) / len(replies), 1) if replies else None,
            "max_response_ms_60s": round(max(replies), 1) if replies else None,
        }

    def comm_snapshot(self, now: float | None = None) -> dict:
        stale_s = 2 * (HEARTBEAT_INTERVAL_S + self.timeout)
        with self._state_lock:
            cur = time.monotonic() if now is None else float(now)

            def age_ms(stamp: float | None) -> float | None:
                return None if stamp is None else round(max(0.0, cur - stamp) * 1_000, 1)

            if not self.enabled:
                tcp_st = udp_st = "disabled"
            elif self._stop.is_set():
                tcp_st = udp_st = "stopped"
            else:
                if self._failure_since is not None or self._hb["consecutive_failures"]:
                    tcp_st = "failed"
                elif self._hb_ok_at is None:
                    tcp_st = "waiting"
                elif not self._tcp_up:
                    tcp_st = "failed"
                elif cur - self._hb_ok_at > stale_s:
                    tcp_st = "stale"
                else:
                    tcp_st = "healthy"

                if self._udp_err is not None:
                    udp_st = "error"
                elif self._udp_ok_at is None or cur - self._udp_ok_at >= UDP_IDLE_AFTER_S:
                    udp_st = "idle"
                else:
                    udp_st = "active"

            return {
                "host": self.host,
                "tcp_port": self.tcp_port,
                "udp_port": self.udp_port,
                "tcp": {
                    **self._hb,
                    **self._recent_heartbeats(cur),
                    "status": tcp_st,
                    "connected": self._tcp_up,
                    "disconnect_count": self._tcp_disconnects,
                    "last_success_age_ms": age_ms(self._hb_ok_at),
                    "last_error": self.last_error,
                    "last_failure": self._last_failure,
                    "last_failure_unix_ms": self._last_failure_unix_ms,
                    "failure_age_ms": age_ms(self._failure_since),
                    "last_recovery_ms": self._last_recovery_ms,
                },
                "udp": {
                    "status": udp_st,
                    "send_count": self._udp_sends,
                    "error_count": self._udp_errs,
                    "last_error": self._udp_err,
                    "last_send_age_ms": age_ms(self._udp_ok_at),
                },
            }

    def snapshot(self) -> dict:
        with self._state_lock:
            return {"enabled": self.enabled, "host": self.host, "connected": self._tcp_up,
                    "last_error": self.last_error, "reports": dict(self.latest)}

    def _close_tcp(self, error: Exception | None = None) -> None:
        with self._tcp_lock:
            sock, self._tcp = self._tcp, None
            self._decoder = StreamDecoder()
            with self._state_lock:
                self._tcp_up = False
                if sock is not None:
                    self._tcp_disconnects += 1
                if error is not None:
                    if self._failure_since is None:
                        self._failure_since = time.monotonic()
                    self.last_error = self._last_failure = str(error) or type(error).__name__
                    self._last_failure_unix_ms = time.time_ns() // 1_000_000
            if sock is not None:
                try:
                    sock.close()
                except OSError:
                    pass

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
