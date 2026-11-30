"""Read the six iNex motor telemetry topics over one WebSocket."""

from __future__ import annotations

import asyncio
import json
import threading
import time
from dataclasses import dataclass

import aiohttp

from .feedback import GROUPS, parse_scope, parse_state, positive_number, validate_url


JOINTS = "joint/state"
SCOPE = "joint/scope"
SERVO = "hardware/servo_status"
HARDWARE = "hardware/hardware_status"
ETHERCAT = "hardware/ethercat_slaves_status"
SYSTEM = "robot/system_status"
TOPICS = (JOINTS, SCOPE, SERVO, HARDWARE, ETHERCAT, SYSTEM)
MOTOR_TOPICS = (JOINTS, SCOPE, SERVO)

# Source group and wire width. Only the leading physical axes appear in GROUPS.
SERVO_GROUPS = {
    "left_arm": ("left_arm", 7),
    "right_arm": ("right_arm", 7),
    "waist": ("body", 6),
    "head": ("extend", 6),
}


def _field(record, key, kind):
    # bool is a subclass of int in Python, but a distinct type on the wire.
    if not isinstance(record, dict) or type(record.get(key)) is not kind:
        raise ValueError(f"expected {kind.__name__} field {key}")
    return record[key]


def _parse_servo(data):
    motors = {}
    for part, (group, width) in SERVO_GROUPS.items():
        bank = _field(data, group, dict)
        columns = {}
        for key, kind in (("online", bool), ("enable", bool), ("error", bool), ("error_code", int)):
            column = _field(bank, key, list)
            active = column[:len(GROUPS[part])]
            if len(column) != width or any(type(value) is not kind for value in active):
                raise ValueError(f"invalid servo column {group}.{key}")
            columns[key] = column
        for i, name in enumerate(GROUPS[part]):
            motors[name] = {"online": columns["online"][i], "enabled": columns["enable"][i],
                            "error": columns["error"][i], "error_code": columns["error_code"][i]}
    return motors


def _parse_ethercat(data):
    count = _field(data, "slave_count", int)
    slaves = _field(data, "slaves", list)
    if count != len(slaves):
        raise ValueError("slave_count disagrees with the slave list")
    positions = {_field(slave, "position", int) for slave in slaves}
    if len(positions) != count or any(position < 0 for position in positions):
        raise ValueError("invalid or duplicate EtherCAT slave position")
    states = [_field(slave, "al_state", int) for slave in slaves]
    return {"count": count, "all_op": count > 0 and all(state == 0x08 for state in states)}


def _parse(topic, message):
    if topic == JOINTS:
        return {row["name"]: row for row in parse_state(message)}
    if topic == SCOPE:
        return {row["name"]: row for row in parse_scope(message)}
    data = _field(message, "params", dict)
    if topic == SERVO:
        return _parse_servo(data)
    if topic == ETHERCAT:
        return _parse_ethercat(data)
    if topic == HARDWARE:
        return {key: _field(data, key, kind) for key, kind in (
            ("fault_code", int), ("fault_message", str), ("hardware_error_code", int),
            ("is_all_op", bool), ("is_hardware_error", bool))}
    if topic == SYSTEM:
        return {key: _field(data, key, int) for key in ("powered_mask", "robot_mode")}
    raise ValueError("unknown motor telemetry topic")


@dataclass(frozen=True)
class Sample:
    data: dict
    received: float
    received_at_ms: int


class MotorFeedback:
    """The card serializes start/stop; the worker owns the socket and its subscriptions."""

    def __init__(self, url, config):
        if not isinstance(url, str):
            raise ValueError("state_url must be a string")
        self.url = validate_url(url)
        self._stale = positive_number(config.get("stale_timeout_s", 1), "stale_timeout_s")
        self._retry = positive_number(config.get("reconnect_delay_s", 1), "reconnect_delay_s")
        self._timeout = positive_number(config.get("connect_timeout_s", 3), "connect_timeout_s")
        self._lock = threading.Lock()
        self._stopping = threading.Event()
        self._thread = None
        self._task = None
        self._connection = "idle"
        self._samples = {}
        self._errors = {}

    def _reset(self, state):
        with self._lock:
            self._connection = state
            self._samples.clear()
            self._errors.clear()

    def start(self):
        if self._thread is not None and self._thread.is_alive():
            if self._stopping.is_set():
                raise RuntimeError("motor feedback worker is still stopping")
            return
        self._stopping.clear()
        self._reset("reconnecting")
        self._thread = threading.Thread(target=lambda: asyncio.run(self._run()),
                                        name="helios-motor-state", daemon=True)
        self._thread.start()

    def stop(self):
        self._stopping.set()
        with self._lock:
            if self._task is not None:
                self._task.get_loop().call_soon_threadsafe(self._task.cancel)
        if self._thread is not None and self._thread.is_alive():
            self._thread.join(timeout=self._timeout + 2)
            if self._thread.is_alive():
                raise RuntimeError("motor feedback worker did not stop")
        self._thread = None
        self._reset("idle")

    async def _run(self):
        with self._lock:
            if self._stopping.is_set():
                return
            self._task = asyncio.current_task()
        try:
            timeout = aiohttp.ClientTimeout(total=None, sock_connect=self._timeout)
            async with aiohttp.ClientSession(timeout=timeout, trust_env=False) as session:
                while not self._stopping.is_set():
                    try:
                        await self._listen(session)
                    except (aiohttp.ClientError, OSError, asyncio.TimeoutError):
                        pass
                    await asyncio.sleep(self._retry)
        except asyncio.CancelledError:
            pass
        finally:
            with self._lock:
                self._task = None

    async def _listen(self, session):
        ws = await asyncio.wait_for(session.ws_connect(self.url, max_msg_size=65536), self._timeout)
        try:
            self._reset("waiting")
            for topic in TOPICS:
                await ws.send_json({"jsonrpc": "2.0", "method": "subscribe", "params": [topic]})
            last_valid = time.monotonic()
            while True:
                remaining = self._stale - (time.monotonic() - last_valid)
                if remaining <= 0:
                    return
                frame = await ws.receive(timeout=remaining)
                if frame.type != aiohttp.WSMsgType.TEXT:
                    if frame.type in (aiohttp.WSMsgType.CLOSE, aiohttp.WSMsgType.CLOSING,
                                      aiohttp.WSMsgType.CLOSED, aiohttp.WSMsgType.ERROR):
                        return
                    continue
                if self._accept(frame.data):
                    last_valid = time.monotonic()
        finally:
            self._reset("reconnecting")
            await asyncio.wait_for(ws.close(), timeout=1)

    def _accept(self, text):
        try:
            message = json.loads(text)
        except (ValueError, RecursionError):
            return False
        topic = message.get("method") if isinstance(message, dict) else None
        if topic not in TOPICS:
            return False
        try:
            data = _parse(topic, message)
        except (TypeError, ValueError, OverflowError) as exc:
            with self._lock:
                self._samples.pop(topic, None)
                self._errors[topic] = str(exc)
            return False
        sample = Sample(data, time.monotonic(), int(time.time() * 1000))
        with self._lock:
            self._samples[topic] = sample
            self._errors.pop(topic, None)
        return True

    def snapshot(self):
        """Select all fresh inputs at one monotonic instant. Parsed samples are never mutated."""
        with self._lock:
            now = time.monotonic()
            values, sources = {}, {}
            for topic in TOPICS:
                sample = self._samples.get(topic)
                state = self._connection
                age = None
                received_at = None
                if sample is not None:
                    age = now - sample.received
                    received_at = sample.received_at_ms
                    state = "stale"
                    if age <= self._stale:
                        state = "online"
                        values[topic] = sample.data
                if topic in self._errors:
                    state = "invalid"
                sources[topic] = {"state": state, "age_ms": None if age is None else round(age * 1000),
                                  "received_at_ms": received_at}
                if state == "invalid":
                    sources[topic]["error"] = self._errors[topic]

            states = {sources[topic]["state"] for topic in MOTOR_TOPICS}
            state = next(s for s in ("idle", "reconnecting", "invalid", "stale", "waiting", "online") if s in states)
            oldest = None
            if all(topic in self._samples for topic in MOTOR_TOPICS):
                oldest = min((self._samples[topic] for topic in MOTOR_TOPICS), key=lambda item: item.received)
            status = {"state": state, "sources": sources, "timestamp_source": "driver_receive",
                      "received_at_ms": oldest.received_at_ms if oldest else None,
                      "age_ms": round((now - oldest.received) * 1000) if oldest else None}
        return status, values
