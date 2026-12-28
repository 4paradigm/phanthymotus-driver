"""Read-only Battery Card on the existing M20 ROS nodes."""

import json
import threading
import time

from common.vendor_runtime import action_schema, tool
from deep_robotics.lynx_m20.battery import BatteryMonitor

_TOPIC_SLOT_FIELDS = (
    "state", "soc_percent", "voltage_v", "current_a",
    "remaining_capacity_ah", "nominal_capacity_ah",
    "cycles",
)


class M20BatteryPlugin:
    def __init__(self, nodes, config, namespace, *, monotonic=time.monotonic, wall_time=time.time):
        self._robot = nodes.robot
        self._core = nodes.core
        self._input_topic = config.get("topics", {}).get("battery", "/BATTERY_DATA")
        self._output_topic = f"/{namespace}/state/battery"
        self._monitor = BatteryMonitor(config.get("battery", {}), self._input_topic)
        self._motion_sample = None
        self._motion_stamp = None
        self._monotonic = monotonic
        self._wall_time = wall_time
        self._lock = threading.Lock()
        self._subscription = self._timer = self._publisher = None
        self._state = "idle"
        self._last_published = None
        self._published_count = 0
        self._last_publish_error = None

    def _topic_out(self):
        return [{"topic": self._output_topic, "format": "data/json"}]

    def get_tool(self):
        return tool("battery", "sensor", "山猫 M20 双电池槽位的只读 BMS 电量、电压、电流和容量",
                    action_schema({
                        "info": ([], "Read Battery stream and source status"),
                        "start": ([], "Start Battery telemetry publication"),
                        "stop": ([], "Stop Battery telemetry publication"),
                        "query": ([], "Read current Battery data"),
                    }, {}), topic_out=self._topic_out())

    def prepare_publisher(self):
        from std_msgs.msg import String

        self._publisher = self._core.create_publisher(String, self._output_topic, 10)

    def start(self):
        """Keep source reception available for queries even while the stream is idle."""
        from drdds.msg import BatteryData
        from rclpy.clock import Clock, ClockType
        from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy

        with self._lock:
            if self._subscription is not None or self._state == "closed":
                return
            input_qos = QoSProfile(depth=10, reliability=ReliabilityPolicy.BEST_EFFORT,
                                   durability=DurabilityPolicy.VOLATILE)
            self._subscription = self._robot.create_subscription(
                BatteryData, self._input_topic, self._receive, input_qos)
            try:
                self._timer = self._robot.create_timer(
                    0.25, self._publish_if_changed, clock=Clock(clock_type=ClockType.STEADY_TIME))
            except Exception:
                self._robot.destroy_subscription(self._subscription)
                self._subscription = None
                raise

    def stop(self):
        """During bundle shutdown, release endpoints owned by Battery."""
        with self._lock:
            self._state = "closed"
            self._motion_sample = None
            if self._timer is not None:
                self._robot.destroy_timer(self._timer)
                self._timer = None
            if self._subscription is not None:
                self._robot.destroy_subscription(self._subscription)
                self._subscription = None
            # The publisher is a bridge lane, released with the bridge.

    def _receive(self, msg):
        with self._lock:
            if self._state != "closed":
                self._monitor.observe(msg, self._monotonic(), self._wall_time())
                self._record_motion_sample()

    def _record_motion_sample(self):
        if not self._unique_source():
            return
        # The vendor clock is not necessarily Unix time. Compare source order,
        # and measure freshness on the receiver's monotonic clock.
        monitor = self._monitor
        source = monitor.source_stamp
        stamp = (source["sec"], source["nanosec"]) if source is not None else None
        error, lower = None, None
        if ((stamp is None and self._motion_stamp is not None)
                or (stamp is not None and stamp <= (self._motion_stamp or (0, 0)))):
            error = "源时间未更新、倒退或丢失"
        else:
            self._motion_stamp = stamp
            if monitor.data_quality != "valid":
                error = "无法核实双槽电量，请检查两个槽位的有效读数"
            else:
                lower = min(slot["soc_percent"] for slot in monitor.slots)
        # One immutable reading per callback lets motion avoid the publisher
        # lock and never consumes a mix of old and new slots.
        self._motion_sample = (monitor.received_at_monotonic, lower, error)

    def _unique_source(self):
        try:
            count = self._robot.count_publishers(self._input_topic)
        except Exception:
            # Discovery failure must not take down the independent Battery card.
            count = None
        if type(count) is int and count == 1:
            return True
        # Once a conflict was observed, wait for a new unambiguous frame.
        self._motion_sample = None
        return False

    def motion_feedback(self, *, cached_only=False):
        topic = self._input_topic
        if not cached_only and not self._unique_source():
            raise ValueError(f"{topic} 电量来源缺失或冲突，请核对唯一发布端")
        sample = self._motion_sample
        if sample is None:
            raise ValueError(f"{topic} 无电量反馈")
        received, lower, error = sample
        age = self._monotonic() - received
        if not 0 <= age < min(3., self._monitor.stale_after_s):
            raise ValueError(f"{topic} 电量反馈过期或时间异常，接收已过 {age:.3f} 秒")
        if error:
            raise ValueError(f"{topic} 电量反馈异常，{error}")
        return dict(topic=topic, min_soc_percent=lower, age_ms=round(age * 1000, 3))

    def _publish_if_changed(self):
        from std_msgs.msg import String

        with self._lock:
            if self._state != "running":
                return
            now = self._monotonic()
            key = self._monitor.sample_count, self._monitor.status(now)["state"]
            if key == self._last_published:
                return
            snapshot = self._monitor.snapshot(now)
            # Canvas renders every key. Keep its stream flat and focused on
            # battery readings; query/info retain the diagnostic details.
            telemetry = {field: snapshot[field] for field in
                         ("state", "fresh", "age_s", "data_quality")}
            for slot in snapshot["slots"]:
                prefix = f"bat{slot['slot'] + 1}_"
                telemetry.update({prefix + field: slot[field] for field in _TOPIC_SLOT_FIELDS})
                if slot["field_issues"]:
                    telemetry[prefix + "field_issues"] = slot["field_issues"]
            telemetry.update({field: snapshot["summary"][field] for field in
                              ("soc_difference_percent_points", "voltage_difference_v", "min_soc_percent")})
            output = String()
            output.data = json.dumps(telemetry, ensure_ascii=False, allow_nan=False)
            try:
                self._publisher.publish(output)
            except Exception as exc:
                self._last_publish_error = type(exc).__name__
                return
            self._last_published = key
            self._published_count += 1
            self._last_publish_error = None

    def dispatch(self, action, args):
        if action == "query":
            with self._lock:
                return self._monitor.snapshot(self._monotonic())
        if action == "info":
            with self._lock:
                status = self._monitor.status(self._monotonic())
                status["data_state"] = status.pop("state")
                return {"state": "ready" if self._state == "idle" else self._state,
                        **status, "topic_out": self._topic_out(), "dds_input_topic": self._input_topic,
                        "received_samples": self._monitor.sample_count,
                        "published_messages": self._published_count,
                        "last_publish_error": self._last_publish_error}
        if action == "start":
            with self._lock:
                if self._state == "idle":
                    self._state = "running"
                    self._last_published = (self._monitor.sample_count,
                                            self._monitor.status(self._monotonic())["state"])
                return {"state": self._state, "topic_out": self._topic_out()}
        if action == "stop":
            with self._lock:
                if self._state == "running":
                    self._state = "idle"
                return {"state": self._state}
        return None
