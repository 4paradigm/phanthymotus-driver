"""Read-only M20 Pro processors for the robot's ROS graph snapshots."""
from __future__ import annotations

import json
import re
import threading
import time
from collections.abc import Mapping

from common.vendor_runtime import tool

NAMES = ("graph_sdk_contract", "graph_topic_changes")
_SDK = {
    "imu": ("/IMU", "sensor_msgs/msg/Imu"),
    "gps": ("/GPS", "drdds/msg/NavSat"),
    "joints": ("/JOINTS_DATA", "drdds/msg/JointsData"),
    "odometry": ("/ODOM", "nav_msgs/msg/Odometry"),
}
_TOKEN = r"[a-zA-Z_][a-zA-Z_0-9]*"
_PATH = re.compile(rf"(?:/{_TOKEN})+")
_TYPE = re.compile(rf"{_TOKEN}(?:/{_TOKEN}){{1,2}}")
_NODE = re.compile(_TOKEN)
_MAX_JSON = 1_048_576
_MAX_ROWS = 4096


def _topic(value):
    """Accept only fully expanded absolute ROS topic names."""
    if not isinstance(value, str) or len(value) > 255 or not _PATH.fullmatch(value):
        raise ValueError("expected an absolute ROS topic name without substitutions")
    return value


def _unique_fields(pairs):
    obj = {}
    for key, value in pairs:
        if key in obj:
            raise ValueError("duplicate JSON field")
        obj[key] = value
    return obj


def _invalid_constant(value):
    raise ValueError("non-finite JSON constant")


def _graph(raw):
    if not isinstance(raw, str) or len(raw) > _MAX_JSON:
        raise ValueError("invalid or oversized graph JSON")
    obj = json.loads(raw, object_pairs_hook=_unique_fields, parse_constant=_invalid_constant)
    if not isinstance(obj, dict):
        raise ValueError("graph snapshot must be an object")
    topics, nodes = obj.get("topics"), obj.get("nodes")
    if not isinstance(topics, list) or not isinstance(nodes, list):
        raise ValueError("graph snapshot requires topics and nodes arrays")
    if max(len(topics), len(nodes)) > _MAX_ROWS:
        raise ValueError("graph snapshot exceeds supported row count")
    found = {}
    for row in topics:
        if not isinstance(row, list) or len(row) != 2:
            raise ValueError("expected [topic, types]")
        name, types = row
        _topic(name)
        if (not isinstance(types, list) or not 1 <= len(types) <= 32 or
                any(not isinstance(t, str) or len(t) > 255 or not _TYPE.fullmatch(t) for t in types)):
            raise ValueError("invalid graph topic type list")
        found.setdefault(name, set()).update(types)
    for row in nodes:
        if not isinstance(row, list) or len(row) != 2:
            raise ValueError("expected [node, namespace]")
        node, ns = row
        if not isinstance(node, str) or not _NODE.fullmatch(node):
            raise ValueError("invalid graph node name")
        if ns != "/":
            _topic(ns)
    return found


class GraphCheck:
    """One Canvas tool at a time. All DDS entities belong to one start generation."""

    def __init__(self, core, namespace, name, topics, *, string_type=None,
                 input_qos=None, clock=time.monotonic):
        if name not in NAMES or not isinstance(topics, Mapping):
            raise ValueError("unknown graph check or invalid topic configuration")
        self.core, self.name, self.clock = core, name, clock
        self.default = _topic("/" + "/".join(filter(None, (namespace.strip("/"), "lynx_m20", "ros_graph"))))
        self.roles = {key: (_topic(topics.get(key, default)), expected)
                      for key, (default, expected) in _SDK.items()} if name == NAMES[0] else {}
        self._string_type, self._input_qos = string_type, input_qos
        self._lifecycle, self._lock = threading.RLock(), threading.RLock()
        self._publisher = self._subscription = self._source = None
        self._closed = False
        self._generation = 0
        self._previous = self._last = self._error = None
        self._valid = self._invalid = self._publish_errors = 0

    def get_tool(self):
        desc = ("核对机器人域 ROS 图内配置的 IMU、GPS、关节和里程计名称与消息类型。"
                if self.name == NAMES[0] else "比较相邻两次有效机器人域图快照，列出新增与消失的话题。")
        schema = {"type": "object", "properties": {
            "action": {"type": "string", "enum": ["info", "start", "stop", "read", "configure"]},
            "instance_id": {"type": "string"},
            "input_topic": {"type": "string", "description": "ros_graph 或兼容图快照的绝对 ROS 话题"},
            "input_topics": {"type": "array", "items": {"type": "string"}, "minItems": 1, "maxItems": 1},
        }}
        return tool(self.name, "processor", desc, schema,
                    topic_in=[{"format": "data/json", "desc": "机器人域 ROS 图快照"}],
                    topic_out=[{"format": "data/json", "topic": self._output(self.default)}])

    def start(self):
        """Bundle startup advertises the tool without creating DDS entities."""

    def _output(self, source):
        return _topic(f"{source}/{self.name}")

    def _wire(self, args, required):
        if "input_topic" not in args and "input_topics" not in args:
            if required:
                raise ValueError("start requires one explicitly wired ROS graph input")
            return None
        if "input_topics" in args:
            many = args["input_topics"]
            if not isinstance(many, list) or len(many) != 1:
                raise ValueError("expected one graph input")
            if "input_topic" in args and args["input_topic"] != many[0]:
                raise ValueError("conflicting graph inputs")
            source = many[0]
        else:
            source = args["input_topic"]
        # Canvas inputArgs([]) uses input_topic="" when placed without a wire.
        if not required and source == "" and "input_topics" not in args:
            return None
        source = _topic(source)
        if source.rsplit("/", 1)[-1] in NAMES:
            raise ValueError("a graph-check result cannot be a graph snapshot input")
        self._output(source)  # Validate the full, derived DDS output path as well.
        return source

    def _info(self, preview=None):
        with self._lock:
            source = preview or self._source or self.default
            age = None if self._last is None else max(0.0, self.clock() - self._last)
            active = self._source is not None
            status = ("idle" if not active else "error" if self._error else "waiting_for_data"
                      if age is None else "stale" if age > 5 else "fresh")
            return {"state": "idle" if not active else "error" if self._error else "running",
                    "active": active, "data_status": status, "age_s": age,
                    "active_input_topic": self._source, "sample_count": self._valid,
                    "invalid_sample_count": self._invalid, "publish_error_count": self._publish_errors,
                    "last_error": self._error, "source_topic": source,
                    "topic_in": [{"format": "data/json", "topic": source}],
                    "topic_out": [{"format": "data/json", "topic": self._output(source)}]}

    def _begin(self, args):
        source = self._wire(args, required=True)
        with self._lifecycle, self._lock:
            if self._closed:
                raise RuntimeError("graph check is closed")
            if self._source is not None:
                if source != self._source:
                    raise ValueError("stop the running graph check before switching inputs")
                return self._info()
            # An undiscovered upstream is normal during Canvas startup. Reject
            # known type conflicts, then validate each payload from String topics.
            for topic, types in self.core.get_topic_names_and_types():
                if topic == source and set(types) != {"std_msgs/msg/String"}:
                    raise ValueError("graph input must carry std_msgs/msg/String JSON")
            if self._string_type is None:
                from std_msgs.msg import String
                self._string_type = String
            if self._input_qos is None:
                from rclpy.qos import QoSProfile, ReliabilityPolicy
                self._input_qos = QoSProfile(depth=5, reliability=ReliabilityPolicy.BEST_EFFORT)
            self._generation += 1
            epoch = self._generation
            pub = self.core.create_publisher(self._string_type, self._output(source), 5)
            try:
                sub = self.core.create_subscription(self._string_type, source,
                    lambda msg: self._receive(epoch, msg), self._input_qos)
            except BaseException:
                self.core.destroy_publisher(pub)
                raise
            self._publisher, self._subscription, self._source = pub, sub, source
            self._previous = self._last = self._error = None
            self._valid = self._invalid = self._publish_errors = 0
            return self._info()

    def _receive(self, epoch, message):
        with self._lock:
            if self._source is None or self._generation != epoch:
                return
            try:
                graph = _graph(message.data)
            except (ValueError, AttributeError, TypeError, RecursionError):
                # Discontinuity: the next good snapshot becomes a new baseline.
                self._previous = None
                self._error = "invalid_graph_snapshot"
                self._invalid += 1
                return
            names = set(graph)
            if self.name == "graph_sdk_contract":
                role_checks, by_topic = {}, {}
                for role, (topic, expected) in self.roles.items():
                    by_topic.setdefault(topic, set()).add(expected)
                    status = ("absent" if topic not in graph else "match"
                              if graph[topic] == {expected} else "type_mismatch")
                    role_checks[role] = {"topic": topic, "expected_type": expected, "status": status}
                conflicts = sorted(k for k, types in by_topic.items() if len(types) > 1)
                result = {"checks": {k: "absent" if k not in graph else "match"
                                     if len(v) == 1 and graph[k] == v else "type_mismatch"
                                     for k, v in by_topic.items()},
                          "role_checks": role_checks, "config_conflicts": conflicts,
                          "expected_types": {k: sorted(v) for k, v in by_topic.items()},
                          "observed_types": {k: sorted(graph.get(k, ())) for k in by_topic},
                          "discovery_only": True,
                          "discovery_scope": "ROS graph names and types include subscriptions, including the driver's own; no message or publisher verification."}
            else:
                old = self._previous
                result = {"baseline_only": old is None, "topic_count": len(names),
                          "added": [] if old is None else sorted(names - old),
                          "removed": [] if old is None else sorted(old - names)}
            try:
                out = self._string_type()
                out.data = json.dumps({"card": self.name,
                    "source_card": "ros_graph" if self._source == self.default else None,
                    "source_topic": self._source, "result": result}, separators=(",", ":"), allow_nan=False)
                self._publisher.publish(out)
            except Exception:
                self._previous = None
                self._error = "output_publish_failed"
                self._publish_errors += 1
                return
            self._previous = names if self.name == "graph_topic_changes" else None
            self._last, self._error = self.clock(), None
            self._valid += 1

    def _end(self, close=False):
        with self._lifecycle:
            with self._lock:
                self._closed |= close
                self._generation += 1
                sub, pub = self._subscription, self._publisher
                self._subscription = self._publisher = self._source = None
                self._previous = self._last = self._error = None
            try:
                if sub is not None:
                    self.core.destroy_subscription(sub)
            finally:
                if pub is not None:
                    self.core.destroy_publisher(pub)
            return self._info()

    def stop(self):
        """Called by the bundle at shutdown; subsequent starts are refused."""
        return self._end(close=True)

    def dispatch(self, action, args):
        if action in ("info", "read", "configure", self.name):
            return self._info(self._wire(args, required=False))
        if action == "start":
            return self._begin(args)
        if action == "stop":
            return self._end()
        raise ValueError("unknown graph-check action")
