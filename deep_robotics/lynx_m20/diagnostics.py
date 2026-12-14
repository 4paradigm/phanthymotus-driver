"""Read-only M20 diagnostic query and optional firmware-provided fault stream."""
from __future__ import annotations

import copy
import threading
import time

from common.vendor_runtime import tool

FAULT_FIELDS = (
    "imu_error", "wifi_error", "driver_heat_warn", "driver_heat_error",
    "motor_heat_warn", "motor_heat_error", "battery_low_warn",
    "battery_low_error", "battery_voltage_warn", "battery_voltage_error",
    "battery_heat_warn", "battery_heat_error", "cpu_heat_warn", "cpu_freq_warn",
)
MAX_AGE_S = 3.0


def _native_result(status, **extra):
    return {"status": status, "errors": None, "error_count": None, **extra}


def parse_native_errors(response):
    if isinstance(response, dict) and response.get("state") == "disabled":
        return _native_result("disabled")
    body = response.get("PatrolDevice") if isinstance(response, dict) else None
    if not isinstance(body, dict) or (body.get("Type"), body.get("Command")) != (1002, 3):
        return _native_result("invalid")
    items = body.get("Items")
    if not isinstance(items, dict):
        return _native_result("invalid")
    for source in (body, items):
        if "ErrorCode" in source:
            code = source["ErrorCode"]
            if type(code) not in (int, str) or code not in (0, "0"):
                return _native_result("protocol_error", error_code=code,
                                      error_message=source.get("ErrorMessage"))
    errors = items.get("ErrorList")
    if not isinstance(errors, list):
        return _native_result("invalid")
    return _native_result("valid", errors=copy.deepcopy(errors), error_count=len(errors))


def _fault_message():
    # The pinned upstream ZIP does not contain this type. Do not guess its IDL.
    try:
        from drdds.msg import FaultStatus
    except (ImportError, AttributeError):
        return None
    return FaultStatus


class FaultStatusCache:
    """One passive sample cache; preserve vendor codes without interpreting bitmasks."""
    def __init__(self, clock=time.monotonic):
        self.clock = clock
        self.lock = threading.Lock()
        self.enabled = False
        self.status = "unavailable"
        self.received = None
        self.received_at_ms = None
        self.values = None

    def available(self):
        with self.lock:
            self.enabled = True
            self.status = "waiting"
            self.received = self.received_at_ms = self.values = None

    def unavailable(self):
        with self.lock:
            self.enabled = False
            self.status = "unavailable"
            self.received = self.received_at_ms = self.values = None

    def update(self, msg):
        data = getattr(msg, "data", None)
        values = {name: getattr(data, name, None) for name in FAULT_FIELDS}
        valid = all(type(value) is (bool if name in ("imu_error", "wifi_error") else int)
                    for name, value in values.items())
        with self.lock:
            if not self.enabled:
                return
            self.received = self.clock()
            self.received_at_ms = int(time.time() * 1000)
            self.status = "fresh" if valid else "invalid"
            self.values = values if valid else None

    def snapshot(self):
        with self.lock:
            age = None if self.received is None else max(0.0, self.clock() - self.received)
            status = self.status
            if status == "fresh" and age > MAX_AGE_S:
                status = "stale"
            return {"status": status, "age_s": age, "received_at_ms": self.received_at_ms,
                    "values": dict(self.values) if status == "fresh" else None}


class DiagnosticsPlugin:
    """Use the existing serialized basic_server client and robot-side ROS node.

    Queries are explicit, not a new polling loop. Fault subscription is passive
    and shared for the lifetime of the bundle; stopping a canvas does not stop it.
    """
    def __init__(self, nodes):
        self.nodes = nodes
        self.faults = FaultStatusCache()
        self.subscription = None
        self.fault_reason = "message_type_unavailable"
        self.fault_topic = nodes.config.get("topics", {}).get("fault_status", "/FAULT_STATUS")
        self.lock = threading.Lock()
        self.native = _native_result("waiting")
        self.native_received = None

    def get_tool(self):
        return tool("diagnostics", "sensor",
                    "Read-only M20 fault query (1002/3) and optional /FAULT_STATUS; "
                    "call diagnostics to refresh. Empty errors are not a safety guarantee.")

    def start(self):
        if self.subscription is not None:
            return
        message = _fault_message()
        if message is None:
            return
        self.faults.available()
        try:
            self.subscription = self.nodes.robot.create_subscription(
                message, self.fault_topic, self.faults.update, 10)
        except Exception:
            self.faults.unavailable()
            self.fault_reason = "subscription_failed"
            return
        self.fault_reason = None

    def stop(self):
        self.faults.unavailable()
        if self.subscription is not None:
            self.nodes.robot.destroy_subscription(self.subscription)
            self.subscription = None
        self.fault_reason = "bundle_stopped"

    def _snapshot(self):
        with self.lock:
            age = None if self.native_received is None else max(0.0, time.monotonic() - self.native_received)
            native = copy.deepcopy(self.native)
            if native["status"] == "valid" and age > MAX_AGE_S:
                native = _native_result("stale", received_at_ms=native.get("received_at_ms"))
            native["age_s"] = age
        fault = self.faults.snapshot()
        fault["topic"] = self.fault_topic
        fault["unavailable_reason"] = self.fault_reason
        state = ("ready" if native["status"] == "valid" or fault["status"] == "fresh" else
                 "error" if native["status"] in ("transport_error", "protocol_error", "invalid") else "waiting")
        return {"state": state,
                "native": native, "fault": fault,
                "both_sources_fresh": native["status"] == "valid" and fault["status"] == "fresh",
                "safety_verified": False, "shared_sampling": True}

    def dispatch(self, action, args):
        if action == "stop":
            return {"state": "idle", "shared_sampling": True}
        if action in ("start", "info"):
            return self._snapshot()
        if action not in ("diagnostics", "query"):
            return None
        with self.lock:
            try:
                self.native = parse_native_errors(self.nodes.native.request(1002, 3))
            except Exception as exc:
                self.native = _native_result("transport_error", error_type=type(exc).__name__)
            self.native_received = time.monotonic()
            self.native["received_at_ms"] = int(time.time() * 1000)
        return self._snapshot()
