"""Read-only localization status sensor card for Lynx M20 Pro."""

from __future__ import annotations

import json
import math
import threading
import time
from typing import Any

from common.vendor_runtime import action_schema, tool

DEFAULT_STALE_AFTER_S = 3.0
DEFAULT_MATCHING_ERROR_TOPIC = "/LOCATION_STATUS/MATCHING_ERROR"
DEFAULT_ACCUMULATE_STATUS_TOPIC = "/accumulate_cloud/status_code"
DEFAULT_VENDOR_STATUS_TOPIC = "/LOCATION_STATUS"
# Vendor float32 max (3.4028235e+38) is used as an uninitialized/missing sentinel.
SENTINEL_ABS_THRESHOLD = 3.4e38


def _validate_stale_after(raw: object) -> float:
    if isinstance(raw, bool) or not isinstance(raw, (int, float)):
        raise ValueError("stale_after_s must be a number in [0.5, 60.0]")
    value = float(raw)
    if not math.isfinite(value) or not 0.5 <= value <= 60.0:
        raise ValueError("stale_after_s must be a number in [0.5, 60.0]")
    return value


def _extract_matching_error(msg: Any) -> dict[str, Any]:
    raw_data = getattr(msg, "data", None)
    if raw_data is None:
        return {"state": "invalid", "reason": "missing_data", "values": None, "mean": None, "max": None}
    try:
        items = list(raw_data)
    except TypeError:
        return {"state": "invalid", "reason": "non_iterable_data", "values": None, "mean": None, "max": None}
    if not items:
        return {"state": "invalid", "reason": "empty_array", "values": None, "mean": None, "max": None}
    valid: list[float] = []
    filtered_sentinels = 0
    for item in items:
        if isinstance(item, bool) or not isinstance(item, (int, float)):
            return {"state": "invalid", "reason": "non_numeric_entry", "values": None, "mean": None, "max": None}
        val = float(item)
        if not math.isfinite(val) or abs(val) >= SENTINEL_ABS_THRESHOLD:
            filtered_sentinels += 1
            continue
        valid.append(round(val, 6))
    if not valid:
        return {
            "state": "invalid",
            "reason": "all_nonfinite_or_sentinel",
            "values": None,
            "mean": None,
            "max": None,
            "filtered_sentinels": filtered_sentinels,
        }
    return {
        "state": "fresh",
        "values": valid,
        "count": len(valid),
        "mean": round(sum(valid) / len(valid), 6),
        "max": max(valid),
        "filtered_sentinels": filtered_sentinels,
    }


def _extract_int_code(msg: Any) -> dict[str, Any]:
    value = getattr(msg, "data", None)
    if type(value) is not int:
        return {"state": "invalid", "reason": "non_int_code", "code_raw": None}
    return {"state": "fresh", "code_raw": value}


def _extract_vendor_ros_status(msg: Any) -> dict[str, Any]:
    fields: dict[str, Any] = {}
    slots = getattr(msg, "__slots__", ())
    names = [slot.lstrip("_") for slot in slots] if slots else [
        key for key in vars(msg) if not key.startswith("_")
    ]
    for name in names:
        value = getattr(msg, name, None)
        if isinstance(value, bool) or isinstance(value, int):
            fields[name] = value
        elif isinstance(value, float):
            fields[name] = value if math.isfinite(value) and abs(value) < SENTINEL_ABS_THRESHOLD else None
        elif isinstance(value, str):
            fields[name] = value
    if not fields:
        return {"state": "invalid", "reason": "empty_vendor_status", "fields": None}
    return {"state": "fresh", "fields": fields}


def _parse_native_location_report(report: Any, age: float | None, stale_after_s: float) -> dict[str, Any]:
    base = {
        "source": "basic_server:1002:7",
        "age_s": None if age is None else round(max(0.0, age), 3),
        "status_code_raw": None,
        "confidence_raw": None,
    }
    if age is None:
        return {**base, "state": "waiting"}
    if age >= stale_after_s:
        return {**base, "state": "stale"}
    body = report.get("PatrolDevice") if isinstance(report, dict) else None
    items = body.get("Items") if isinstance(body, dict) else None
    if not isinstance(items, dict):
        return {**base, "state": "invalid", "reason": "missing_items"}
    for section in (items, body, report):
        code = section.get("ErrorCode", 0)
        if type(code) not in (int, str) or code not in (0, "0"):
            return {**base, "state": "invalid", "reason": "vendor_error_code"}
    loc = items.get("LocationStatus")
    if not isinstance(loc, dict) or type(loc.get("Location")) is not int:
        return {**base, "state": "invalid", "reason": "invalid_location_status"}
    confidence = loc.get("Confidence")
    clean_conf = (
        float(confidence)
        if type(confidence) in (int, float)
        and math.isfinite(confidence)
        and abs(float(confidence)) < SENTINEL_ABS_THRESHOLD
        else None
    )
    return {
        **base,
        "state": "fresh",
        "status_code_raw": loc["Location"],
        "confidence_raw": clean_conf,
    }


class LocalizationStatusMonitor:
    """Thread-safe aggregator for ROS 2 and native M20 Pro localization telemetry."""

    def __init__(
        self,
        *,
        stale_after_s: float = DEFAULT_STALE_AFTER_S,
        matching_error_topic: str = DEFAULT_MATCHING_ERROR_TOPIC,
        accumulate_status_topic: str = DEFAULT_ACCUMULATE_STATUS_TOPIC,
        vendor_status_topic: str = DEFAULT_VENDOR_STATUS_TOPIC,
    ):
        self.stale_after_s = _validate_stale_after(stale_after_s)
        self.matching_error_topic = matching_error_topic
        self.accumulate_status_topic = accumulate_status_topic
        self.vendor_status_topic = vendor_status_topic
        self._samples: dict[str, tuple[float, dict[str, Any]]] = {}
        self.sample_count = 0
        self.vendor_ros_type_available = False

    def observe_matching_error(self, msg: Any, now: float) -> None:
        self._samples["matching_error"] = (now, _extract_matching_error(msg))
        self.sample_count += 1

    def observe_accumulate_status(self, msg: Any, now: float) -> None:
        self._samples["accumulate_status"] = (now, _extract_int_code(msg))
        self.sample_count += 1

    def observe_vendor_ros_status(self, msg: Any, now: float) -> None:
        self._samples["vendor_ros_status"] = (now, _extract_vendor_ros_status(msg))
        self.sample_count += 1

    def _ros_source_view(self, key: str, topic: str, now: float) -> dict[str, Any]:
        entry = self._samples.get(key)
        if entry is None:
            if key == "vendor_ros_status" and not self.vendor_ros_type_available:
                return {"source": topic, "state": "unavailable", "reason": "message_type_unavailable", "age_s": None}
            return {"source": topic, "state": "waiting", "age_s": None}
        stamp, parsed = entry
        age = round(max(0.0, now - stamp), 3)
        if parsed.get("state") == "fresh" and age >= self.stale_after_s:
            stale: dict[str, Any] = {"source": topic, "state": "stale", "age_s": age}
            for clear_key in ("values", "mean", "max", "code_raw", "fields"):
                if clear_key in parsed:
                    stale[clear_key] = None
            return stale
        return {"source": topic, "age_s": age, **parsed}

    def snapshot(self, now: float, native_client: Any = None) -> dict[str, Any]:
        matching = self._ros_source_view("matching_error", self.matching_error_topic, now)
        accumulate = self._ros_source_view("accumulate_status", self.accumulate_status_topic, now)
        vendor_ros = self._ros_source_view("vendor_ros_status", self.vendor_status_topic, now)
        if native_client is not None and getattr(native_client, "enabled", False) is True:
            cached = native_client.cached_report(1002, 7)
            report, native_age = cached if isinstance(cached, tuple) and len(cached) == 2 else (None, None)
            native_view = _parse_native_location_report(report, native_age, self.stale_after_s)
        elif native_client is not None and getattr(native_client, "enabled", None) is False:
            native_view = {
                "source": "basic_server:1002:7",
                "state": "disabled",
                "age_s": None,
                "status_code_raw": None,
                "confidence_raw": None,
            }
        else:
            native_view = {
                "source": "basic_server:1002:7",
                "state": "waiting",
                "age_s": None,
                "status_code_raw": None,
                "confidence_raw": None,
            }

        sources = {
            "matching_error": matching,
            "accumulate_status": accumulate,
            "vendor_ros_status": vendor_ros,
            "native_location_status": native_view,
        }
        states = [src["state"] for src in sources.values()]
        if "fresh" in states:
            overall = "fresh"
        elif "stale" in states:
            overall = "stale"
        elif "invalid" in states:
            overall = "invalid"
        else:
            overall = "waiting"

        fresh_ages = [src["age_s"] for src in sources.values() if src["state"] == "fresh" and src["age_s"] is not None]
        all_ages = [src["age_s"] for src in sources.values() if src["age_s"] is not None]
        age_s = min(fresh_ages) if fresh_ages else (min(all_ages) if all_ages else None)

        return {
            "state": overall,
            "fresh": overall == "fresh",
            "age_s": age_s,
            "valid_position": None,
            "semantics_verified": False,
            "matching_error_mean": matching.get("mean") if matching["state"] == "fresh" else None,
            "matching_error_max": matching.get("max") if matching["state"] == "fresh" else None,
            "matching_error_count": matching.get("count") if matching["state"] == "fresh" else None,
            "accumulate_status_code": accumulate.get("code_raw") if accumulate["state"] == "fresh" else None,
            "native_status_code_raw": native_view.get("status_code_raw") if native_view["state"] == "fresh" else None,
            "native_confidence_raw": native_view.get("confidence_raw") if native_view["state"] == "fresh" else None,
            "sources": sources,
        }

    def canvas_telemetry(self, now: float, native_client: Any = None) -> dict[str, Any]:
        snap = self.snapshot(now, native_client=native_client)
        return {
            "state": snap["state"],
            "fresh": snap["fresh"],
            "age_s": snap["age_s"],
            "valid_position": None,
            "semantics_verified": False,
            "matching_error_mean": snap["matching_error_mean"],
            "matching_error_max": snap["matching_error_max"],
            "matching_error_count": snap["matching_error_count"],
            "accumulate_status_code": snap["accumulate_status_code"],
            "native_status_code_raw": snap["native_status_code_raw"],
            "native_confidence_raw": snap["native_confidence_raw"],
        }


class M20LocalizationStatusPlugin:
    """Read-only sensor card exposing ROS 2 and native localization observations."""

    PREFIX = "localization_status"

    def __init__(
        self,
        nodes,
        config: dict[str, Any],
        namespace: str,
        *,
        monotonic=time.monotonic,
    ):
        section = dict(config.get("localization_status") or {})
        topics = dict(config.get("topics") or {})
        self._robot = nodes.robot
        self._core = nodes.core
        self._native = getattr(nodes, "native", None)
        prefix = f"/{namespace}" if namespace else ""
        self._output_topic = f"{prefix}/lynx_m20/{self.PREFIX}"
        self._monitor = LocalizationStatusMonitor(
            stale_after_s=section.get("stale_after_s", DEFAULT_STALE_AFTER_S),
            matching_error_topic=topics.get("localization_matching_error", DEFAULT_MATCHING_ERROR_TOPIC),
            accumulate_status_topic=topics.get("localization_accumulate_status", DEFAULT_ACCUMULATE_STATUS_TOPIC),
            vendor_status_topic=topics.get("localization_status", DEFAULT_VENDOR_STATUS_TOPIC),
        )
        self._monotonic = monotonic
        self._lock = threading.Lock()
        self._publisher = None
        self._subscriptions: list[Any] = []
        self._timer = None
        self._state = "idle"
        self._last_published: str | None = None
        self._published_count = 0
        self._last_publish_error: str | None = None

    def _topic_out(self) -> list[dict[str, str]]:
        return [{"topic": self._output_topic, "format": "data/json"}]

    def get_tool(self) -> dict[str, Any]:
        return tool(
            self.PREFIX,
            "sensor",
            "山猫 M20 Pro 只读定位状态：聚合匹配误差、累计点云状态码与原生定位上报，保留原始码与新鲜度",
            action_schema(
                {
                    "query": ([], "读取当前各来源定位观测与原始状态码"),
                    "info": ([], "查看定位状态卡来源与数据流状态"),
                    "start": ([], "启动画布定位状态流发布"),
                    "stop": ([], "停止画布定位状态流发布"),
                },
                {},
            ),
            topic_out=self._topic_out(),
        )

    def prepare_publisher(self) -> None:
        from std_msgs.msg import String

        self._publisher = self._core.create_publisher(String, self._output_topic, 10)

    def start(self) -> None:
        from rclpy.clock import Clock, ClockType
        from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
        from std_msgs.msg import Float64MultiArray, Int32

        with self._lock:
            if self._subscriptions or self._state == "closed":
                return
            qos = QoSProfile(
                depth=10,
                reliability=ReliabilityPolicy.BEST_EFFORT,
                durability=DurabilityPolicy.VOLATILE,
            )
            created: list[Any] = []
            try:
                created.append(
                    self._robot.create_subscription(
                        Float64MultiArray,
                        self._monitor.matching_error_topic,
                        self._on_matching_error,
                        qos,
                    )
                )
                created.append(
                    self._robot.create_subscription(
                        Int32,
                        self._monitor.accumulate_status_topic,
                        self._on_accumulate_status,
                        qos,
                    )
                )
                try:
                    from drdds.msg import LocationStatus as vendor_type
                except ImportError:
                    vendor_type = None
                if vendor_type is not None:
                    created.append(
                        self._robot.create_subscription(
                            vendor_type,
                            self._monitor.vendor_status_topic,
                            self._on_vendor_ros_status,
                            qos,
                        )
                    )
                    self._monitor.vendor_ros_type_available = True
                self._timer = self._robot.create_timer(
                    0.5,
                    self._publish_if_changed,
                    clock=Clock(clock_type=ClockType.STEADY_TIME),
                )
                self._subscriptions = created
            except Exception:
                for sub in created:
                    self._robot.destroy_subscription(sub)
                raise

    def stop(self) -> None:
        with self._lock:
            self._state = "closed"
            if self._timer is not None:
                self._robot.destroy_timer(self._timer)
                self._timer = None
            for sub in self._subscriptions:
                self._robot.destroy_subscription(sub)
            self._subscriptions = []

    def _on_matching_error(self, msg: Any) -> None:
        with self._lock:
            if self._state != "closed":
                self._monitor.observe_matching_error(msg, self._monotonic())

    def _on_accumulate_status(self, msg: Any) -> None:
        with self._lock:
            if self._state != "closed":
                self._monitor.observe_accumulate_status(msg, self._monotonic())

    def _on_vendor_ros_status(self, msg: Any) -> None:
        with self._lock:
            if self._state != "closed":
                self._monitor.observe_vendor_ros_status(msg, self._monotonic())

    def _publish_if_changed(self) -> None:
        from std_msgs.msg import String

        with self._lock:
            if self._state != "running" or self._publisher is None:
                return
            telemetry = self._monitor.canvas_telemetry(self._monotonic(), native_client=self._native)
            encoded = json.dumps(telemetry, ensure_ascii=False, allow_nan=False)
            if encoded == self._last_published:
                return
            output = String()
            output.data = encoded
            try:
                self._publisher.publish(output)
            except Exception as exc:
                self._last_publish_error = type(exc).__name__
                return
            self._last_published = encoded
            self._published_count += 1
            self._last_publish_error = None

    def dispatch(self, action: str, args: dict[str, Any]) -> dict[str, Any]:
        if action == "query":
            with self._lock:
                return self._monitor.snapshot(self._monotonic(), native_client=self._native)
        if action == "info":
            with self._lock:
                snap = self._monitor.snapshot(self._monotonic(), native_client=self._native)
                return {
                    "state": "ready" if self._state == "idle" else self._state,
                    "data_state": snap["state"],
                    "fresh": snap["fresh"],
                    "age_s": snap["age_s"],
                    "topic_out": self._topic_out(),
                    "sources": {
                        name: {"source": info["source"], "state": info["state"]}
                        for name, info in snap["sources"].items()
                    },
                    "received_samples": self._monitor.sample_count,
                    "published_messages": self._published_count,
                    "last_publish_error": self._last_publish_error,
                }
        if action == "start":
            with self._lock:
                if self._state == "idle":
                    self._state = "running"
                    self._last_published = None
                return {"state": self._state, "topic_out": self._topic_out()}
        if action == "stop":
            with self._lock:
                if self._state == "running":
                    self._state = "idle"
                return {"state": self._state}
        raise ValueError(f"Unsupported localization_status action: {action}")
