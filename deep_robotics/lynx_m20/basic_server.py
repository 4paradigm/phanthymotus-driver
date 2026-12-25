"""山猫 M20 basic_server TCP/UDP 原生协议客户端。"""

from __future__ import annotations

import json
import socket
import struct
import threading
import time
from collections.abc import Callable
from contextlib import AbstractContextManager, contextmanager, nullcontext
from datetime import datetime


SYNC = b"\xeb\x91\xeb\x90"
HEADER = struct.Struct("<4sHHB7x")
NAVIGATION_GOAL = (1003, 1)
NAVIGATION_QUERIES = {(1007, 1), (1007, 2), (2002, 1)}
WriteGuard = Callable[[], AbstractContextManager | None]


def _query_receipt(items) -> int | None:
    # Only the basic_server receipt envelope is separate from business
    # data. Never skip malformed fields or an explicit lost fix.
    if (isinstance(items, dict) and items.keys() <= {"ErrorCode", "ErrorMessage"}
            and type(items.get("ErrorCode")) is int):
        if items["ErrorCode"] != 0 or items.get("ErrorMessage", "Success") == "Success":
            return items["ErrorCode"]
    return None


def _running_target(items, target_value) -> bool:
    return (isinstance(items, dict)
            and type(items.get("ErrorCode")) is int and items["ErrorCode"] == 0
            and type(items.get("Status")) is int and items["Status"] in (2, 3)
            and type(items.get("Value")) is int and type(target_value) is int
            and items["Value"] == target_value)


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
        # Keep the legacy default. A quoted "false" is a non-empty string,
        # never permission to start a heartbeat or send a robot command.
        self.enabled = native.get("enabled", True) is True
        self._tcp = None
        self._udp = None
        self._decoder = StreamDecoder()
        self._pending_goal_ids: set[int] = set()
        self._last_goal: dict | None = None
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
        self._estop = (None, {})
        self._estop_generation = 0
        self._usage_mode = (None, None)
        self.last_error = None

    def _next_id(self, reserved: set[int] | None = None) -> int:
        with self._message_id_lock:
            if reserved and len(reserved) == 0x10000:
                raise OSError("basic_server has no available navigation request IDs")
            self._message_id = (self._message_id + 1) & 0xFFFF
            while reserved and self._message_id in reserved:
                self._message_id = (self._message_id + 1) & 0xFFFF
            return self._message_id

    @contextmanager
    def _tcp_turn(self):
        # Allow another write and its reply to finish, but do not enqueue
        # a command indefinitely behind a busy control connection.
        if not 0 < self.timeout <= threading.TIMEOUT_MAX / 2:
            raise ValueError("basic_server TCP timeout must be positive and finite")
        if not self._tcp_lock.acquire(timeout=2 * self.timeout):
            raise TimeoutError("basic_server TCP 请求排队超时")
        try:
            yield
        finally:
            self._tcp_lock.release()

    def _send_tcp_locked(self, frame: bytes, before_send=None) -> None:
        if self._stop.is_set():
            raise ConnectionError("basic_server TCP client is closed")
        try:
            if self._tcp is None:
                self._tcp = socket.create_connection(
                    (self.host, self.tcp_port), timeout=self.timeout
                )
            self._tcp.settimeout(self.timeout)
            guard = before_send() if before_send is not None else None
            if self._stop.is_set():
                raise ConnectionError("basic_server TCP client is closed")
            # A caller may serialize cancellation with the final write,
            # without holding its lock across connect or the reply.
            with guard if guard is not None else nullcontext():
                self._tcp.sendall(frame)
        except OSError:
            # A failed write can leave a partial frame in the stream.
            self._disconnect_tcp_locked()
            raise

    def submit_navigation_goal(
        self, items: dict, *, before_send: WriteGuard | None = None
    ) -> dict:
        """Send once. A fast guard may raise ValueError under the TCP lock before writing."""
        if not self.enabled:
            return {"state": "disabled"}
        target_value = items["Value"]
        with self._tcp_turn():
            message_id = self._next_id(self._pending_goal_ids)
            self._send_tcp_locked(encode_frame(message_id, *NAVIGATION_GOAL, items), before_send)
            self._pending_goal_ids.add(message_id)
            with self._state_lock:
                self._last_goal = {
                    "request_id": message_id,
                    "target_value": target_value,
                    "reply_state": "pending",
                }
        return {"state": "submitted", "request_id": message_id}

    def navigation_goal_feedback(self) -> dict | None:
        with self._state_lock:
            return dict(self._last_goal) if self._last_goal is not None else None

    def _remember(self, payload: dict, message_id: int | None = None) -> dict:
        body = payload.get("PatrolDevice") if isinstance(payload, dict) else None
        if not isinstance(body, dict):
            raise ValueError("basic_server invalid response envelope")
        kind = body.get("Type"), body.get("Command")
        if any(type(value) is not int for value in kind):
            return {}
        items = body.get("Items")
        with self._state_lock:
            self.latest[f"{kind[0]}:{kind[1]}"] = payload
            if kind == (1002, 6):
                self._remember_basic_status(items, payload)
            elif kind == NAVIGATION_GOAL:
                self._remember_goal(message_id, items, payload)
            elif kind == (1007, 1) and _query_receipt(items) != 0:
                # A global report can invalidate ownership, never establish
                # it. A later task may reuse the same default point number.
                goal = self._last_goal
                if goal and not _running_target(items, goal["target_value"]):
                    goal.pop("active_confirmed", None)
        return body

    def _remember_goal(self, message_id, items, payload):
        # Caller holds _state_lock. A send, generic ACK or global status
        # cannot establish ownership of the robot's active navigation task.
        code = items.get("ErrorCode") if isinstance(items, dict) else None
        status = items.get("Status") if isinstance(items, dict) else None
        terminal = type(code) is int and (code != 0 or (type(status) is int and status == 4))
        goal = self._last_goal
        if goal and goal["reply_state"] == "pending":
            goal.pop("active_confirmed", None)
        if message_id not in self._pending_goal_ids:
            return
        if terminal:
            self._pending_goal_ids.remove(message_id)
        if not goal or goal["request_id"] != message_id or goal["reply_state"] != "pending":
            return
        if terminal:
            goal.update(reply_state="received", reply=payload)
        elif _running_target(items, goal["target_value"]):
            goal["active_confirmed"] = True

    def _remember_basic_status(self, items, payload):
        # Mode and HES can arrive in separate 1002/6 reports. Validate both
        # envelopes before using either signal, but keep independent clocks.
        if isinstance(items, dict) and isinstance(items.get("BasicStatus", {}), dict):
            parts = (items, items.get("BasicStatus", {}))
            errors = [part.get("ErrorCode", 0) for part in parts]
            modes = [part["ControlUsageMode"] for part in parts if "ControlUsageMode" in part]
            hes = [part["HES"] for part in parts if "HES" in part]
            # A following clear report must not erase a pulse between control ticks.
            if any(type(code) is int and code == 1 for code in hes):
                self._estop_generation += 1
            if (all(type(code) is int and code == 0 for code in errors)
                    and all(part.get("ErrorMessage", "Success") == "Success" for part in parts)
                    and all(type(mode) is int and mode in (0, 1, 2) and mode == modes[0] for mode in modes)
                    and all(type(v) is int and v in (0, 1) for v in hes)):
                if modes:
                    self._usage_mode = (time.monotonic(), modes[0])
                if hes:
                    # Keep both values so the guard can veto a conflict.
                    self._estop = time.monotonic(), payload
                    return
                if any(type(part.get("Gait")) is int for part in parts):
                    return
                # A recognized mode delta never supplies or refreshes HES.
                allowed = {"ControlUsageMode", "ErrorCode", "ErrorMessage"}
                if modes and items.keys() <= allowed | {"BasicStatus"} and parts[1].keys() <= allowed:
                    return
        self._usage_mode = (None, None)
        self.latest.pop("1002:6", None)
        self._estop = (None, {"state": "invalid"})

    def latest_usage_mode(self) -> tuple[float | None, int | None]:
        """Return monotonic receipt time and ControlUsageMode (1 = navigation)."""
        with self._state_lock:
            return self._usage_mode

    def latest_estop(self):
        with self._state_lock:
            return self._estop

    @property
    def estop_generation(self):
        with self._state_lock:
            return self._estop_generation

    def request(
        self, message_type: int, command: int, items: dict | None = None,
        *, before_send: WriteGuard | None = None,
    ) -> dict:
        if not self.enabled:
            return {"state": "disabled"}
        request_kind = int(message_type), int(command)
        with self._tcp_turn():
            if request_kind == (1004, 1) and before_send is not None and self._tcp is None:
                raise ConnectionError("原导航连接已断开，未重连发送全局取消")
            reserved = self._pending_goal_ids if request_kind == NAVIGATION_GOAL else None
            message_id = self._next_id(reserved)
            self._send_tcp_locked(encode_frame(message_id, *request_kind, items), before_send)
            deadline = time.monotonic() + self.timeout
            query = request_kind in NAVIGATION_QUERIES
            saw_ack = False
            try:
                while (remaining := deadline - time.monotonic()) > 0:
                    self._tcp.settimeout(remaining)
                    data = self._tcp.recv(65536)
                    if not data:
                        raise ConnectionError("basic_server TCP connection closed")
                    response = rejection = None
                    for received_id, payload in self._decoder.feed(data):
                        body = self._remember(payload, received_id)
                        kind = body.get("Type"), body.get("Command")
                        if received_id != message_id or kind != request_kind:
                            continue
                        if query:
                            receipt = _query_receipt(body.get("Items"))
                            if receipt == 0:
                                saw_ack = True
                                continue
                            if receipt is not None:
                                rejection = payload
                                continue
                            if response is not None:
                                raise ValueError(f"{message_type}/{command} 同编号返回多份业务数据")
                        if response is None:
                            response = payload
                    # A goal result may follow the synchronous reply in this same read.
                    if rejection is not None:
                        return rejection
                    if response is not None:
                        return response
                raise TimeoutError("basic_server TCP 响应超时")
            except TimeoutError as exc:
                # Other requests may time out while the connection can still
                # deliver a goal result. Heartbeat timeout triggers reconnection.
                if request_kind == (100, 100):
                    self._disconnect_tcp_locked()
                elif request_kind == NAVIGATION_GOAL:
                    # A legacy synchronous goal can still reply after timeout.
                    self._pending_goal_ids.add(message_id)
                if saw_ack:
                    raise TimeoutError(
                        f"{message_type}/{command} 仅收到受理确认，等待同编号业务数据超时"
                    ) from exc
                raise
            except (OSError, ValueError, RecursionError):
                self._disconnect_tcp_locked()
                raise

    def send_velocity(self, command: int, items: dict) -> dict:
        if not self.enabled:
            return {"state": "disabled"}
        with self._udp_lock:
            if self._stop.is_set():
                raise ConnectionError("basic_server UDP client is closed")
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
            latest = dict(self.latest)
        return {"enabled": self.enabled, "host": self.host, "connected": self._tcp is not None, "last_error": self.last_error, "reports": latest}

    def _disconnect_tcp_locked(self) -> None:
        self._decoder = StreamDecoder()
        self._pending_goal_ids.clear()
        with self._state_lock:
            tcp, self._tcp = self._tcp, None
            self.latest.pop("1002:6", None)
            self._estop = (None, {})
            self._usage_mode = (None, None)
            if self._last_goal is not None and self._last_goal["reply_state"] == "pending":
                self._last_goal["reply_state"] = "connection_lost"
                self._last_goal.pop("active_confirmed", None)
        if tcp is not None:
            try:
                tcp.close()
            except OSError:
                pass

    def _close_tcp(self):
        with self._tcp_lock:
            self._disconnect_tcp_locked()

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
