"""Relay three existing JPEG camera streams as one live three-view sensor card."""

from contextlib import ExitStack
from threading import RLock
from time import time_ns

from common.vendor_runtime import tool


TOOL_NAME = "piper_three_view"
LIVE_NAMES = {"front": "front_live", "left": "left_wrist_live", "right": "right_wrist_live"}
MAX_AGE_MS = 2000
MAX_CLOCK_LEAD_MS = 100
MAX_JPEG_BYTES = 4 * 1024 * 1024


def source_topics(config):
    """The configured CompressedImage topic for each view; every view is required."""
    sources = (config or {}).get("sources") or {}
    missing = [view for view in LIVE_NAMES if not isinstance(sources.get(view), str) or not sources[view]]
    if missing:
        raise ValueError("three_view.sources needs a topic for: " + ", ".join(missing))
    return {view: sources[view] for view in LIVE_NAMES}


class ThreeViewLive:
    def __init__(self, namespace, ros2, config=None):
        self.ros2 = ros2
        self.sources = source_topics(config)
        self.source_domain = config.get("source_domain", "core")
        if self.source_domain not in ("core", "robot"):
            raise ValueError("three_view.source_domain must be core or robot")
        self.outputs = {
            view: f"/{namespace}/piper/three_view/{name}" for view, name in LIVE_NAMES.items()
        }
        self.node_name = f"piper_three_view_{namespace}"
        self._lock = RLock()
        self._node = None
        self._cleanup = ExitStack()
        # Per view: frames relayed, frames dropped by reason, last relayed frame.
        self._stats = {view: {"relayed": 0, "dropped": {}, "last_ms": None} for view in LIVE_NAMES}

    def get_tool(self):
        definition = tool(
            TOOL_NAME, "sensor", "Live video from the front and both wrist cameras.",
            topic_out=[
                {"topic": topic, "format": "image/jpeg", "description": f"{view} live"}
                for view, topic in self.outputs.items()
            ],
        )
        definition["title"] = "Three-View Live"
        return definition

    def start(self):
        with self._lock, ExitStack() as cleanup:
            if self._node is not None or self.ros2 is None or self.ros2.ctx_core is None:
                return

            from rclpy.node import Node
            from rclpy.qos import qos_profile_sensor_data
            from sensor_msgs.msg import CompressedImage

            node = Node(self.node_name, context=self.ros2.ctx_core)
            cleanup.callback(node.destroy_node)
            source = node
            if self.source_domain == "robot":
                source = Node(f"{self.node_name}_source", context=self.ros2.ctx_robot)
                cleanup.callback(source.destroy_node)

            for view, output in self.outputs.items():
                publisher = node.create_publisher(CompressedImage, output, qos_profile_sensor_data)
                source.create_subscription(
                    CompressedImage, self.sources[view],
                    lambda message, view=view, publisher=publisher:
                        self._publish(node, view, publisher, message),
                    qos_profile_sensor_data,
                )
            cleanup.callback(self.ros2.executor_core.remove_node, node)
            self.ros2.executor_core.add_node(node)
            if source is not node:
                cleanup.callback(self.ros2.executor_robot.remove_node, source)
                self.ros2.executor_robot.add_node(source)
            self._node, self._cleanup = node, cleanup.pop_all()

    def stop(self):
        with self._lock:
            self._node = None
            cleanup, self._cleanup = self._cleanup, ExitStack()
        cleanup.close()

    @staticmethod
    def _reject_reason(message, now_ms):
        stamp = message.header.stamp
        timestamp_ms = stamp.sec * 1000 + stamp.nanosec // 1_000_000
        age_ms = now_ms - timestamp_ms
        data = message.data
        if timestamp_ms <= 0:
            return "no_timestamp"
        if age_ms > MAX_AGE_MS:
            return "stale"
        if age_ms < -MAX_CLOCK_LEAD_MS:
            return "timestamp_ahead"
        if not 4 <= len(data) <= MAX_JPEG_BYTES:
            return "bad_size"
        if bytes(data[:2]) != b"\xff\xd8" or bytes(data[-2:]) != b"\xff\xd9":
            return "not_jpeg"
        return None

    def _publish(self, node, view, publisher, message):
        now_ms = time_ns() // 1_000_000
        reason = self._reject_reason(message, now_ms)
        with self._lock:
            if self._node is not node:
                return
            stats = self._stats[view]
            if reason is not None:
                # Counted, not logged per frame: a source on another clock drops
                # every frame, and info is where that has to show up.
                stats["dropped"][reason] = stats["dropped"].get(reason, 0) + 1
                return
            publisher.publish(message)
            stats["relayed"] += 1
            stats["last_ms"] = now_ms

    def _info(self):
        now_ms = time_ns() // 1_000_000
        with self._lock:
            views = {
                view: {"source_topic": self.sources[view], "topic": self.outputs[view],
                       "relayed": stats["relayed"], "dropped": dict(stats["dropped"]),
                       "age_ms": None if stats["last_ms"] is None else now_ms - stats["last_ms"]}
                for view, stats in self._stats.items()
            }
            return {"state": "running" if self._node is not None else "idle", "views": views}

    def dispatch(self, action, args):
        if action == "start":
            self.start()
        elif action == "stop":
            # The live stream belongs to the driver, independent of the canvas project.
            return {"state": "idle"}
        elif action != "info":
            return None
        return self._info()
