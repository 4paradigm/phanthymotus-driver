"""Optional ROS graph stream for the existing M20 Pro ros_graph query."""
import json
from threading import RLock
from time import monotonic

from common.vendor_runtime import tool


class GraphSource:
    PREFIX = "ros_graph"
    PERIOD_SECONDS = 1.0

    def __init__(self, nodes, namespace, *, string_type=None):
        self.nodes = nodes
        self.topic = "/" + "/".join(filter(None, (namespace.strip("/"), "lynx_m20", self.PREFIX)))
        self.string_type = string_type
        self._lock = RLock()
        self._generation = 0
        self._timer = self._publisher = None
        self._closed = False
        self._samples = self._failures = 0
        self._last_received = self._last_error = None

    def _port(self):
        return [{"topic": self.topic, "format": "data/json"}]

    def get_tool(self):
        return tool(self.PREFIX, "sensor",
                    "查看机器人 ROS 2 图；read 单次查询，start 后每秒向画布发布一次发现快照。"
                    "话题被发现不代表已收到数据。",
                    {"type": "object", "properties": {"action": {"type": "string",
                     "enum": ["read", "info", "start", "stop", "configure"]}}},
                    topic_out=self._port())

    def start(self):
        """DriverBundle startup leaves this optional stream idle."""

    def stop(self):
        """Final bundle teardown; subsequent stream starts are rejected."""
        self._end(close=True)

    def _read(self):
        return {"topics": self.nodes.robot.get_topic_names_and_types(),
                "nodes": self.nodes.robot.get_node_names_and_namespaces()}

    @staticmethod
    def _encode(snapshot):
        # ROS returns a list of tuples. Preserve order and repeated names, which
        # carry information about node collisions and distinct topic types.
        def rows(key):
            values = snapshot[key]
            if not isinstance(values, (tuple, list)):
                raise ValueError("invalid graph list")
            for row in values:
                if not isinstance(row, (tuple, list)) or len(row) != 2:
                    raise ValueError("invalid graph row")
                yield row

        for topic, types in rows("topics"):
            if (not isinstance(topic, str) or not topic or not isinstance(types, (tuple, list))
                    or any(not isinstance(t, str) or not t for t in types)):
                raise ValueError("invalid graph topic")
        for node, namespace in rows("nodes"):
            if not isinstance(node, str) or not node or not isinstance(namespace, str) or not namespace:
                raise ValueError("invalid graph node")
        return json.dumps(snapshot, ensure_ascii=False, allow_nan=False, separators=(",", ":"))

    def info(self):
        with self._lock:
            active = self._timer is not None
            age = None if self._last_received is None else max(0.0, monotonic() - self._last_received)
            status = ("idle" if not active else "error" if self._last_error else
                      "waiting_for_data" if age is None else "stale" if age > 3*self.PERIOD_SECONDS else "fresh")
            return {"state": "idle" if not active else "error" if self._last_error else "running" if status == "fresh" else "ready",
                    "active": active, "data_status": status, "age_s": age, "period_s": self.PERIOD_SECONDS,
                    "sample_count": self._samples, "invalid_sample_count": self._failures,
                    "last_error": self._last_error, "topic_out": self._port()}

    def _tick(self, generation):
        with self._lock:
            if self._timer is None or generation != self._generation:
                return
        try:
            # Discovery can take time. A stop may safely finish during this
            # read; only the current generation is allowed to touch a publisher.
            message = self.string_type()
            message.data = self._encode(self._read())
            with self._lock:
                if self._timer is None or generation != self._generation:
                    return
                self._publisher.publish(message)
                self._samples += 1
                self._last_received = monotonic()
                self._last_error = None
        except Exception as exc:
            with self._lock:
                if self._timer is not None and generation == self._generation:
                    self._failures += 1
                    self._last_error = type(exc).__name__

    def _begin(self):
        with self._lock:
            if self._closed:
                raise RuntimeError("graph source closed")
            if self._timer is not None:
                return self.info()
            if self.string_type is None:
                from std_msgs.msg import String
                self.string_type = String
            self._generation += 1
            generation = self._generation
            publisher = self.nodes.core.create_publisher(self.string_type, self.topic, 5)
            try:
                timer = self.nodes.core.create_timer(self.PERIOD_SECONDS, lambda: self._tick(generation))
            except Exception:
                self.nodes.core.destroy_publisher(publisher)
                raise
            self._publisher, self._timer = publisher, timer
            self._last_received = self._last_error = None
            self._samples = self._failures = 0
            return self.info()

    def _end(self, close=False):
        with self._lock:
            self._closed |= close
            self._generation += 1
            timer, publisher = self._timer, self._publisher
            self._timer = self._publisher = None
            self._last_received = self._last_error = None
            try:
                if timer is not None:
                    self.nodes.core.destroy_timer(timer)
            finally:
                if publisher is not None:
                    self.nodes.core.destroy_publisher(publisher)
            return self.info()

    def dispatch(self, action, args):
        if action in (None, self.PREFIX, "read"):
            return self._read()
        if action in ("info", "configure"):
            return self.info()
        if action == "start":
            return self._begin()
        if action == "stop":
            return self._end()
        raise ValueError("unknown ros_graph action")

