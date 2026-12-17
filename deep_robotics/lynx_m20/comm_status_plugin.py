"""Read-only Lynx M20 robot-driver communication status sensor plugin."""

from __future__ import annotations

import json
import threading
import time
from typing import Any

from common.vendor_runtime import action_schema, tool
from deep_robotics.lynx_m20.comm_status import (
    DEFAULT_PUBLISH_INTERVAL_S,
    DEFAULT_STALE_AFTER_S,
    MAX_PUBLISH_INTERVAL_S,
    format_canvas_payload,
    summarize_comm_status,
    validate_positive_float,
)


class M20CommStatusPlugin:
    """Read-only sensor monitoring M20 native TCP/UDP, robot DDS, and CoreBridge links."""

    PREFIX = "comm_status"

    def __init__(
        self,
        nodes,
        config: dict[str, Any] | None,
        namespace: str,
        *,
        monotonic=time.monotonic,
    ):
        raw_cfg = (config or {}).get(self.PREFIX) if isinstance(config, dict) else None
        if raw_cfg is not None and not isinstance(raw_cfg, dict):
            raise ValueError("comm_status config must be a mapping")
        cfg = dict(raw_cfg or {})
        self._stale_after_s = validate_positive_float(
            cfg.get("stale_after_s", DEFAULT_STALE_AFTER_S),
            "stale_after_s",
        )
        self._publish_interval_s = validate_positive_float(
            cfg.get("publish_interval_s", DEFAULT_PUBLISH_INTERVAL_S),
            "publish_interval_s",
            upper=MAX_PUBLISH_INTERVAL_S,
        )
        self._nodes = nodes
        self._robot = nodes.robot
        self._core = nodes.core
        self._native = nodes.native
        ns_clean = namespace.strip("/") if isinstance(namespace, str) else ""
        prefix = f"/{ns_clean}" if ns_clean else ""
        self._output_topic = f"{prefix}/lynx_m20/{self.PREFIX}"
        self._monotonic = monotonic
        self._lock = threading.Lock()
        self._publisher = None
        self._timer = None
        self._state = "idle"
        self._published_count = 0
        self._last_publish_error: str | None = None

    def _topic_out(self) -> list[dict[str, str]]:
        return [{"topic": self._output_topic, "format": "data/json"}]

    def get_tool(self) -> dict[str, Any]:
        return tool(
            self.PREFIX,
            "sensor",
            "Read-only Lynx M20 communication status across native TCP heartbeat, UDP velocity link, robot Fast DDS streams, and Core DDS bridge",
            action_schema(
                {
                    "info": ([], "Read communication status summary and stream state"),
                    "query": ([], "Read detailed per-link communication diagnostics"),
                    "start": ([], "Start periodic communication status publication to Canvas"),
                    "stop": ([], "Stop Canvas publication without stopping native heartbeat"),
                },
                {},
            ),
            topic_out=self._topic_out(),
        )

    def prepare_publisher(self) -> None:
        """Register the CoreBridge lane before nodes.core.start()."""
        from std_msgs.msg import String

        self._publisher = self._core.create_publisher(String, self._output_topic, 10)

    def start(self) -> None:
        """Create the robot-node steady timer; Canvas start controls publication."""
        from rclpy.clock import Clock, ClockType

        with self._lock:
            if self._timer is not None or self._state == "closed":
                return
            self._timer = self._robot.create_timer(
                self._publish_interval_s,
                self._publish_tick,
                clock=Clock(clock_type=ClockType.STEADY_TIME),
            )

    def stop(self) -> None:
        """Release only the timer owned by comm_status without stopping shared links."""
        with self._lock:
            self._state = "closed"
            timer = self._timer
            self._timer = None
        if timer is not None:
            self._robot.destroy_timer(timer)

    def _collect_dds_streams(self, now: float) -> dict[str, dict[str, Any]]:
        """Inspect robot DDS stream freshness and publisher counts outside locks."""
        raw_streams = getattr(self._nodes, "streams", None)
        if not isinstance(raw_streams, dict):
            return {}
        stream_topics = {
            str(name): info.get("robot_topic")
            for name, info in raw_streams.items()
            if isinstance(info, dict) and info.get("robot_topic")
        }
        nodes_lock = getattr(self._nodes, "lock", None)
        raw_received = getattr(self._nodes, "_received_at", None)
        received_copy: dict[str, float] = {}
        if isinstance(raw_received, dict):
            if nodes_lock is not None:
                with nodes_lock:
                    received_copy = dict(raw_received)
            else:
                received_copy = dict(raw_received)

        get_pubs = getattr(self._robot, "get_publishers_info_by_topic", None)
        count_pubs = getattr(self._robot, "count_publishers", None)
        result: dict[str, dict[str, Any]] = {}
        for name, robot_topic in stream_topics.items():
            pub_count: int | None = None
            if callable(get_pubs):
                try:
                    pubs = get_pubs(robot_topic)
                    if isinstance(pubs, (list, tuple, set)):
                        pub_count = len(pubs)
                except Exception:
                    pub_count = None
            if pub_count is None and callable(count_pubs):
                try:
                    raw_count = count_pubs(robot_topic)
                    if type(raw_count) is int and raw_count >= 0:
                        pub_count = raw_count
                except Exception:
                    pub_count = None
            stamp = received_copy.get(name)
            age_s = (
                max(0.0, now - float(stamp))
                if not isinstance(stamp, bool) and isinstance(stamp, (int, float))
                else None
            )
            result[name] = {
                "robot_topic": robot_topic,
                "publisher_count": pub_count,
                "sample_age_s": age_s,
            }
        return result

    def _collect_core_bridge(self) -> tuple[dict[str, str] | None, bool | None]:
        errors_fn = getattr(self._core, "errors", None)
        core_errors: dict[str, str] | None = None
        if callable(errors_fn):
            try:
                raw = errors_fn()
                if isinstance(raw, dict):
                    core_errors = raw
            except Exception:
                core_errors = None
        worker = getattr(self._core, "_worker", None)
        worker_alive: bool | None = None
        if worker is not None and callable(getattr(worker, "is_alive", None)):
            try:
                alive = worker.is_alive()
                if isinstance(alive, bool):
                    worker_alive = alive
            except Exception:
                worker_alive = None
        return core_errors, worker_alive

    def _collect_native(self, now: float) -> dict[str, Any]:
        comm_fn = getattr(self._native, "comm_snapshot", None)
        if callable(comm_fn):
            try:
                raw = comm_fn(now)
                if isinstance(raw, dict):
                    return raw
            except TypeError:
                raw = comm_fn()
                if isinstance(raw, dict):
                    return raw
        return {
            "enabled": bool(getattr(self._native, "enabled", False)),
            "host": getattr(self._native, "host", None),
            "tcp_port": getattr(self._native, "tcp_port", None),
            "udp_port": getattr(self._native, "udp_port", None),
            "tcp": {"status": "unknown", "connected": False},
            "udp": {"status": "unknown", "send_count": 0, "error_count": 0},
        }

    def snapshot(self) -> dict[str, Any]:
        """Collect an up-to-date read-only communication snapshot without mutating state."""
        now = self._monotonic()
        native_comm = self._collect_native(now)
        dds_streams = self._collect_dds_streams(now)
        core_errors, worker_alive = self._collect_core_bridge()
        return summarize_comm_status(
            native_comm,
            dds_streams,
            core_errors,
            stale_after_s=self._stale_after_s,
            core_worker_alive=worker_alive,
        )

    def _publish_tick(self) -> None:
        with self._lock:
            if self._state != "running" or self._publisher is None:
                return
            publisher = self._publisher

        # Collect ROS graph and native status outside self._lock.
        payload = format_canvas_payload(self.snapshot())
        from std_msgs.msg import String

        msg = String()
        msg.data = json.dumps(payload, ensure_ascii=False, allow_nan=False)

        with self._lock:
            if self._state != "running":
                return
            try:
                publisher.publish(msg)
            except Exception as exc:
                self._last_publish_error = type(exc).__name__
                return
            self._published_count += 1
            self._last_publish_error = None

    def dispatch(self, action: str, args: dict[str, Any]) -> dict[str, Any]:
        if action == "query" or action == self.PREFIX:
            return self.snapshot()
        if action == "info":
            snap = self.snapshot()
            with self._lock:
                card_state = "ready" if self._state == "idle" else self._state
                published = self._published_count
                publish_error = self._last_publish_error
            return {
                "state": card_state,
                "comm_status": snap["status"],
                "degraded_links": snap["degraded_links"],
                "tcp_status": snap["tcp"].get("status"),
                "udp_status": snap["udp"].get("status"),
                "dds_robot_status": snap["dds_robot"].get("status"),
                "core_bridge_status": snap["core_bridge"].get("status"),
                "topic_out": self._topic_out(),
                "published_messages": published,
                "last_publish_error": publish_error,
            }
        if action == "start":
            with self._lock:
                if self._state == "closed":
                    return {"state": "error", "error": "plugin closed"}
                if self._state == "idle":
                    self._state = "running"
                return {"state": self._state, "topic_out": self._topic_out()}
        if action == "stop":
            with self._lock:
                if self._state == "running":
                    self._state = "idle"
                return {"state": self._state}
        raise ValueError(f"Unsupported comm_status action: {action}")
