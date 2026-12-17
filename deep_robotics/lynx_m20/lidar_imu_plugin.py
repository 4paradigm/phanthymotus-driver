"""Read-only dual-LiDAR built-in IMU sensor card on the existing M20 ROS nodes."""

from __future__ import annotations

import json
import math
import threading
import time

from common.vendor_runtime import action_schema, tool
from deep_robotics.lynx_m20.lidar_imu import CHANNELS, DEFAULT_TOPICS, LidarImuMonitor

DEFAULT_PUBLISH_INTERVAL_S = 0.25


def _publish_interval(value: object) -> float:
    if isinstance(value, bool) or not isinstance(value, (int, float)):
        raise ValueError("lidar_imu.publish_interval_s must be in [0.05, 5.0]")
    interval = float(value)
    if not math.isfinite(interval) or not 0.05 <= interval <= 5.0:
        raise ValueError("lidar_imu.publish_interval_s must be in [0.05, 5.0]")
    return interval


class M20LidarImuPlugin:
    """Read-only sensor exposing both LiDAR built-in IMUs (/LIDAR/IMU201 & /LIDAR/IMU202)."""

    PREFIX = "lidar_imu"

    def __init__(self, nodes, config, namespace, *, monotonic=time.monotonic, wall_time=time.time):
        raw_cfg = config.get("lidar_imu")
        if raw_cfg is not None and not isinstance(raw_cfg, dict):
            raise ValueError("lidar_imu config must be a mapping")
        settings = dict(raw_cfg or {})
        topics_cfg = config.get("topics") or {}
        if not isinstance(topics_cfg, dict):
            raise ValueError("topics config must be a mapping")
        robot_topics = {
            "imu201": topics_cfg.get("lidar_imu201", DEFAULT_TOPICS["imu201"]),
            "imu202": topics_cfg.get("lidar_imu202", DEFAULT_TOPICS["imu202"]),
        }
        self._robot = nodes.robot
        self._core = nodes.core
        self._output_topic = f"/{namespace}/state/lidar_imu"
        self._publish_interval_s = _publish_interval(
            settings.get("publish_interval_s", DEFAULT_PUBLISH_INTERVAL_S)
        )
        self._monitor = LidarImuMonitor(settings, robot_topics)
        self._monotonic = monotonic
        self._wall_time = wall_time
        self._lock = threading.Lock()
        self._subscriptions: list = []
        self._timer = None
        self._publisher = None
        self._state = "idle"
        self._last_published = None
        self._published_count = 0
        self._last_publish_error: str | None = None
        self._drop_counts: dict[str, int] = {}

    def _topic_out(self) -> list[dict[str, str]]:
        return [{"topic": self._output_topic, "format": "data/json"}]

    def get_tool(self) -> dict:
        return tool(
            self.PREFIX,
            "sensor",
            "山猫 M20 双雷达内置 IMU 只读数据流（/LIDAR/IMU201 与 /LIDAR/IMU202；201/202 为设备传感器 ID，不假定物理前后安装位置）",
            action_schema(
                {
                    "info": ([], "Read dual-LiDAR IMU stream and source status"),
                    "start": ([], "Start dual-LiDAR IMU telemetry publication"),
                    "stop": ([], "Stop dual-LiDAR IMU telemetry publication"),
                    "query": ([], "Read current dual-LiDAR IMU channels"),
                },
                {},
            ),
            topic_out=self._topic_out(),
        )

    def prepare_publisher(self) -> None:
        from std_msgs.msg import String

        if self._publisher is None:
            self._publisher = self._core.create_publisher(String, self._output_topic, 10)

    def _log_drop(self, label: str, exc: Exception) -> None:
        count = self._drop_counts[label] = self._drop_counts.get(label, 0) + 1
        if count == 1 or count % 100 == 0:
            print(
                f"[lynx-m20] lidar_imu {label} failed count={count} error={type(exc).__name__}",
                flush=True,
            )

    def _writers_for(self, channel: str) -> frozenset[bytes] | None:
        try:
            endpoints = self._robot.get_publishers_info_by_topic(self._monitor.topics[channel])
            return frozenset(bytes(endpoint.endpoint_gid) for endpoint in endpoints)
        except Exception as exc:
            self._log_drop(f"writers:{channel}", exc)
            return None

    def _live_writers(self) -> dict[str, frozenset[bytes]] | None:
        result: dict[str, frozenset[bytes]] = {}
        for channel in CHANNELS:
            writers = self._writers_for(channel)
            if writers is None:
                return None
            result[channel] = writers
        return result

    def _on_liveliness(self, channel: str, event) -> None:
        # Loss and rejoin can coalesce into alive_count_change == 0.
        if getattr(event, "alive_count_change", 0) <= 0:
            with self._lock:
                self._monitor.invalidate_writers(channel)

    def start(self) -> None:
        """Keep source subscriptions available for queries even while canvas publishing is idle."""
        from rclpy.clock import Clock, ClockType
        from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
        from rclpy.qos_event import SubscriptionEventCallbacks
        from sensor_msgs.msg import Imu

        with self._lock:
            if self._subscriptions or self._state == "closed":
                return
            input_qos = QoSProfile(
                depth=10,
                reliability=ReliabilityPolicy.BEST_EFFORT,
                durability=DurabilityPolicy.VOLATILE,
            )
            created: list = []
            try:
                for channel in CHANNELS:
                    callbacks = SubscriptionEventCallbacks(
                        liveliness=lambda event, ch=channel: self._on_liveliness(ch, event)
                    )
                    sub = self._robot.create_subscription(
                        Imu,
                        self._monitor.topics[channel],
                        lambda msg, ch=channel: self._receive(ch, msg),
                        input_qos,
                        event_callbacks=callbacks,
                    )
                    created.append(sub)
                timer = self._robot.create_timer(
                    self._publish_interval_s,
                    self._publish_if_changed,
                    clock=Clock(clock_type=ClockType.STEADY_TIME),
                )
            except Exception:
                for sub in created:
                    self._robot.destroy_subscription(sub)
                raise
            self._subscriptions = created
            self._timer = timer

    def stop(self) -> None:
        """During bundle shutdown, release subscriptions and timer owned by lidar_imu."""
        with self._lock:
            self._state = "closed"
            if self._timer is not None:
                self._robot.destroy_timer(self._timer)
                self._timer = None
            for sub in self._subscriptions:
                self._robot.destroy_subscription(sub)
            self._subscriptions.clear()
            # Publisher is a CoreBridge lane released with the shared bridge.

    def _receive(self, channel: str, msg) -> None:
        # Query RMW writer GIDs outside self._lock so graph calls never block queries.
        writers = self._writers_for(channel)
        now = self._monotonic()
        wall = self._wall_time()
        with self._lock:
            if self._state != "closed":
                self._monitor.observe(channel, msg, now, wall, writers)

    def _publish_if_changed(self) -> None:
        from std_msgs.msg import String

        live = self._live_writers()
        with self._lock:
            if self._state != "running":
                return
            if live is not None:
                for channel, writers in live.items():
                    self._monitor.sync_writers(channel, writers)
            now = self._monotonic()
            key = self._monitor.change_key(now, live)
            if key == self._last_published:
                return
            telemetry = self._monitor.canvas_telemetry(now, live)
            publisher = self._publisher

        if publisher is None:
            return
        output = String()
        output.data = json.dumps(telemetry, ensure_ascii=False, allow_nan=False)
        try:
            publisher.publish(output)
        except Exception as exc:
            self._log_drop("publish", exc)
            with self._lock:
                self._last_publish_error = type(exc).__name__
            return
        with self._lock:
            if self._state == "running":
                self._last_published = key
                self._published_count += 1
                self._last_publish_error = None

    def dispatch(self, action: str, args: dict) -> dict:
        if action in ("query", self.PREFIX):
            live = self._live_writers()
            with self._lock:
                return self._monitor.snapshot(self._monotonic(), self._output_topic, live)
        if action == "info":
            live = self._live_writers()
            with self._lock:
                now = self._monotonic()
                snap = self._monitor.snapshot(now, self._output_topic, live)
                channels = {
                    ch: {
                        "robot_topic": item["robot_topic"],
                        "data_status": item["data_status"],
                        "fresh": item["fresh"],
                        "age_s": item["age_s"],
                        "publisher_count": item["publisher_count"],
                        "sample_count": item["sample_count"],
                        "invalid_count": item["invalid_count"],
                        "data_quality": item["data_quality"],
                    }
                    for ch, item in snap["channels"].items()
                }
                return {
                    "state": "ready" if self._state == "idle" else self._state,
                    "data_state": snap["state"],
                    "fresh": snap["fresh"],
                    "all_fresh": snap["all_fresh"],
                    "topic_out": self._topic_out(),
                    "channels": channels,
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
        raise ValueError(f"Unsupported {self.PREFIX} action: {action}")
