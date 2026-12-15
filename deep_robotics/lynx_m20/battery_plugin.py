"""Read-only Battery Card on the existing M20 ROS nodes."""

import json
import threading
import time
from math import isfinite

from common.vendor_runtime import tool
from deep_robotics.lynx_m20.battery import BatteryMonitor
from deep_robotics.lynx_m20.domain_bridge import CoreBridgeError, CorePublisher


_TOPIC_SLOT_FIELDS = (
    "state", "soc_percent", "voltage_v", "current_a", "remaining_capacity_ah",
    "nominal_capacity_ah", "signed_power_w", "temperature_avg_c",
)


def _safe_native_json(value):
    # The native cache comes from json.loads(), which also accepts NaN/Inf.
    if isinstance(value, float):
        return value if isfinite(value) else None
    if value is None or isinstance(value, (str, bool, int)):
        return value
    if isinstance(value, dict):
        if any(not isinstance(key, str) for key in value):
            raise ValueError("Battery cache contains a non-string JSON key")
        return {key: _safe_native_json(item) for key, item in value.items()}
    if isinstance(value, list):
        return [_safe_native_json(item) for item in value]
    raise ValueError("Battery cache contains a non-JSON value")


class M20BatteryPlugin:
    def __init__(self, nodes, config, namespace, *, monotonic=time.monotonic, wall_time=time.time):
        self._robot = nodes.robot
        self._core = nodes.core
        self._native = nodes.native
        self._input_topic = config.get("topics", {}).get("battery", "/BATTERY_DATA")
        self._output_topic = f"/{namespace}/state/battery"
        self._monitor = BatteryMonitor(config.get("battery", {}), self._input_topic)
        self._monotonic = monotonic
        self._wall_time = wall_time
        self._lock = threading.Lock()
        self._lifecycle_lock = threading.Lock()
        self._subscription = None
        self._publisher = None
        self._timer = None
        self._state = "unavailable"
        self._last_published = None
        self._published_count = 0
        self._last_publish_error = None
        self._last_stop_error = None

    def _topic_out(self):
        return [{"topic": self._output_topic, "format": "data/json"}]

    def get_tool(self):
        return tool(
            "battery", "sensor", "山猫 M20 双电池 BMS 状态与放电分析",
            topic_out=self._topic_out(),
        )

    def start(self):
        """Bundle startup attaches endpoints. MCP start enables publication."""
        from drdds.msg import BatteryData
        from rclpy.clock import Clock, ClockType
        from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
        from std_msgs.msg import String

        with self._lifecycle_lock, self._lock:
            if self._state != "unavailable":
                return
            input_qos = QoSProfile(depth=10, reliability=ReliabilityPolicy.BEST_EFFORT,
                                   durability=DurabilityPolicy.VOLATILE)
            try:
                self._publisher = self._core.create_publisher(String, self._output_topic, 10)
                self._subscription = self._robot.create_subscription(
                    BatteryData, self._input_topic, self._receive, input_qos,
                )
                self._timer = self._core.create_timer(
                    0.25, self._publish_if_changed, clock=Clock(clock_type=ClockType.STEADY_TIME),
                )
            except Exception:
                self._destroy_endpoints()
                raise
            self._state = "idle"

    def stop(self):
        """Bundle shutdown detaches only the endpoints owned by Battery."""
        with self._lifecycle_lock, self._lock:
            self._state = "closed"
            self._destroy_endpoints()

    def _destroy_endpoints(self):
        for name, destroy in (
            ("_timer", self._core.destroy_timer),
            ("_subscription", self._robot.destroy_subscription),
            ("_publisher", self._core.destroy_publisher),
        ):
            endpoint = getattr(self, name)
            if endpoint is not None:
                destroy(endpoint)
                setattr(self, name, None)

    def _receive(self, msg):
        with self._lock:
            if self._state not in ("unavailable", "closed"):
                self._monitor.observe(msg, self._monotonic(), self._wall_time())

    def _publish_if_changed(self):
        from std_msgs.msg import String

        with self._lock:
            if self._state != "running":
                return
            now = self._monotonic()
            key = (self._monitor.sample_count, self._monitor.status(now)["state"])
            if key == self._last_published:
                return
            try:
                snapshot = self._monitor.snapshot(now)
                for slot in snapshot["slots"]:
                    prefix = f"battery_{slot['slot']}_"
                    snapshot.update({prefix + field: slot[field] for field in _TOPIC_SLOT_FIELDS})
                output = String()
                output.data = json.dumps(snapshot, ensure_ascii=False, allow_nan=False)
                self._publisher.publish(output)
            except Exception as exc:
                # A Battery publication error should not stop the shared executor.
                self._last_publish_error = str(exc)
                return
            self._last_published = key
            self._published_count += 1
            self._last_publish_error = None

    def dispatch(self, action, args):
        if action == "battery":
            with self._lock:
                snapshot = self._monitor.snapshot(self._monotonic())
            snapshot["native_aux"] = self._native_aux()
            return snapshot

        if action == "info":
            with self._lock:
                status = self._monitor.status(self._monotonic())
                status["data_state"] = status.pop("state")
                publisher = self._publisher
                result = {
                    "state": self._state,
                    **status,
                    "topic_out": self._topic_out(),
                    "dds_input_topic": self._input_topic,
                    "dds_discovered_publishers": (
                        self._robot.count_publishers(self._input_topic) if self._subscription is not None else None
                    ),
                    "received_samples": self._monitor.sample_count,
                    "published_messages": self._published_count,
                    "published_messages_basis": "ipc_accepted",
                    "last_publish_error": self._last_publish_error,
                    "last_stop_error": self._last_stop_error,
                }
            result["core_matched_subscriptions"] = publisher.get_subscription_count() if publisher is not None else None
            return result
        if action == "start":
            with self._lifecycle_lock, self._lock:
                if self._state == "idle":
                    self._state = "running"
                    self._last_published = None
                result = {"state": self._state, "topic_out": self._topic_out()}
                if self._last_stop_error is not None:
                    result["error"] = self._last_stop_error
                return result
        if action == "stop":
            with self._lifecycle_lock:
                return self._stop_publishing()
        raise ValueError(f"unknown battery action: {action}")

    def _stop_publishing(self):
        with self._lock:
            if self._state not in ("running", "stop_unconfirmed"):
                return {"state": self._state}
            self._state = "stopping"
            publisher = self._publisher
        # Keep DDS reception independent of the worker's confirmation latency.
        error = None
        try:
            if isinstance(publisher, CorePublisher):
                publisher.fence()
        except CoreBridgeError as exc:
            error = str(exc)
        with self._lock:
            self._last_stop_error = error
            if error is not None:
                self._state = "stop_unconfirmed"
                return {"state": self._state, "error": error}
            self._state = "idle"
            return {"state": self._state}

    def _native_aux(self):
        result = {
            "state": "unavailable",
            "source": {"kind": "basic_server_cache", "type": 1002, "command": 5},
            "fresh": None,
            "age_s": None,
            "received_at_unix_s": None,
            "raw": None,
        }
        try:
            cache = self._native.snapshot()
        except Exception as exc:
            return {**result, "state": "error", "reason": "cache_read_failed", "error": type(exc).__name__}

        try:
            reports = cache.get("reports") if isinstance(cache, dict) else None
            if not isinstance(reports, dict):
                raise ValueError("Native snapshot reports must be an object")
            if "1002:5" not in reports:
                return {**result, "reason": "report_missing"}
            report = reports["1002:5"]
            if not isinstance(report, dict):
                raise ValueError("Native report 1002:5 must be an object")
            for field in ("PatrolDevice", "Items"):
                report = report.get(field)
                if not isinstance(report, dict):
                    raise ValueError(f"{field} must be an object")
            battery = {}
            for key, expected in (("BatteryStatus", dict), ("BatteryList", list)):
                if key in report:
                    if not isinstance(report[key], expected):
                        raise ValueError(f"{key} has an invalid type")
                    battery[key] = _safe_native_json(report[key])
        except Exception as exc:
            return {**result, "state": "error", "reason": "invalid_cache_structure", "error": str(exc)}
        if battery:
            return {**result, "state": "unverified", "raw": battery}
        return {**result, "reason": "battery_fields_missing"}
