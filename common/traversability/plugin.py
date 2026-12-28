"""Single-tool ROS adapter for traversability."""

from dataclasses import dataclass
import json
import math
from threading import RLock
from time import monotonic

from ._ros_lifecycle import CaptureReference, RosIO
from .processor import HazardTracker, declared_intrinsics, depth_declarations, process, resolve_intrinsics
from .schemas import (
    CONFIG_DEFAULTS, DEFAULT_WATCH_INTERVAL_MS, DEPTH_FORMAT, RESULT_FORMAT,
    RESULT_TOPIC, STALE_AFTER_S, TOOL_NAME,
)


_FORMATS = (DEPTH_FORMAT, "16UC1; compressedDepth zlib")


def _config(raw):
    config = CONFIG_DEFAULTS | raw
    for name, default in CONFIG_DEFAULTS.items():
        value = config[name]
        if isinstance(default, bool):
            valid = isinstance(value, bool)
        elif isinstance(default, str):
            valid = isinstance(value, str) and (name != "depth_topic" or value.startswith("/"))
        elif isinstance(default, int):
            valid = type(value) is int and value > 0
        else:
            valid = type(value) in (int, float) and math.isfinite(value) and value > 0
        if not valid:
            raise ValueError(f"invalid traversability setting: {name}")
    if config["min_inlier_ratio"] > 1 or config["gravity_angle_max_deg"] >= 90:
        raise ValueError("invalid traversability ground thresholds")
    if config["step_min_m"] > config["step_max_m"]:
        raise ValueError("step_min_m exceeds step_max_m")
    return {key: config[key] for key in CONFIG_DEFAULTS}


def _settings_schema():
    types = {bool: "boolean", str: "string", int: "integer", float: "number"}
    properties = {}
    for key, default in CONFIG_DEFAULTS.items():
        entry = {"type": types[type(default)], "default": default}
        if type(default) in (int, float):
            entry["exclusiveMinimum"] = 0
        properties[key] = entry
    properties["min_inlier_ratio"]["maximum"] = 1
    properties["gravity_angle_max_deg"]["exclusiveMaximum"] = 90
    return {"type": "object", "properties": properties, "additionalProperties": False}


def _stamp_ns(stamp):
    return stamp.sec * 1_000_000_000 + stamp.nanosec


@dataclass(frozen=True)
class _Frame:
    payload: bytes | None
    stamp: object
    optical_frame: str
    receipt: float
    sequence: int


class TraversabilityPlugin:
    PREFIX = TOOL_NAME

    def __init__(self, config, namespace, executor, *, declarations=(),
                 clock=monotonic, reference_factory=None):
        self.config = _config(config)
        self.namespace = namespace.strip("/")
        self.depth_topic = self.config["depth_topic"].replace("{ns}", self.namespace)
        self.result_topic = RESULT_TOPIC.format(ns=self.namespace)
        self.declarations = depth_declarations(declarations, self.depth_topic)
        info_topics = (info.raw.get("camera_info_topic") for info in self.declarations)
        self.info_topic = next(
            (topic for topic in info_topics if isinstance(topic, str) and topic.startswith("/")),
            self.depth_topic + "/camera_info")
        self.executor = executor
        self.clock = clock
        self.reference_factory = reference_factory or (
            lambda node: CaptureReference(node, self.config["gravity_frame"]))
        self.lock = RLock()
        self.io = None
        self.token = None
        self.timer = None
        self.watch_token = None
        self.interval = None
        self.frame = None
        self.calibrations = {}
        self.sequence = 0
        self.last_result = None
        self.last_result_sequence = -1
        self.extrinsics_missing = None
        self.watch_sequence = None
        self.processing_token = None
        self.watch_context = None
        self.tracker = HazardTracker(self.config["publish_confirm_frames"],
                                     self.config["publish_release_frames"])

    def get_tool(self):
        return {
            "name": TOOL_NAME, "type": "actuator", "multiInstance": False,
            "description": "Scan local ground, slope and negative terrain obstacles.",
            "inputSchema": {
                "type": "object", "required": ["action"], "additionalProperties": False,
                "properties": {
                    "action": {"enum": ["scan", "watch", "stop", "status"]},
                    "interval_ms": {"type": "integer", "minimum": 1,
                                    "maximum": 9_223_372_036_854},
                },
                "x-action-params": {
                    "scan": {"params": [], "description": "Scan the latest depth frame."},
                    "watch": {"params": ["interval_ms"], "description": "Start periodic terrain detection."},
                    "stop": {"params": [], "description": "Stop periodic terrain detection."},
                    "status": {"params": [], "description": "Get the card health and latest result summary."},
                },
                "allOf": [{"if": {"required": ["interval_ms"]},
                           "then": {"properties": {"action": {"const": "watch"}}}}],
            },
            "configSchema": _settings_schema(),
            "topic_out": [{"topic": self.result_topic, "format": RESULT_FORMAT}],
        }

    def start(self):
        with self.lock:
            if not self.config["enabled"] or self.io is not None:
                return
            token = object()
            io = RosIO(self, self.reference_factory, token)
            try:
                self.executor.add_node(io.node)
            except Exception:
                io.node.destroy_node()
                raise
            self.io, self.token = io, token

    def _stop_watch(self):
        if self.timer is not None:
            self.io.node.destroy_timer(self.timer)
        self.timer = self.interval = self.watch_token = None
        self.watch_sequence = self.watch_context = self.processing_token = None
        self.tracker.clear()

    def stop(self):
        with self.lock:
            self._stop_watch()
            if self.io is not None:
                node = self.io.node
                self.io = self.token = None
                try:
                    self.executor.remove_node(node)
                finally:
                    node.destroy_node()
            self.frame = self.last_result = self.extrinsics_missing = None
            self.calibrations.clear()
            self.last_result_sequence = -1

    def receive(self, msg, token):
        with self.lock:
            if token is not self.token:
                return
            stamp = msg.header.stamp
            if self.frame is not None and _stamp_ns(stamp) <= _stamp_ns(self.frame.stamp):
                return
            self.sequence += 1
            payload = bytes(msg.data) if msg.format in _FORMATS else None
            self.frame = _Frame(payload, stamp, msg.header.frame_id, self.clock(), self.sequence)

    def calibrate(self, msg, token):
        with self.lock:
            if token is not self.token:
                return
            frame = msg.header.frame_id
            if not frame:
                return
            key = _stamp_ns(msg.header.stamp)
            if any(msg.d):
                intrinsics = None
            else:
                projection = getattr(msg, "p", ())
                matrix = ([projection[i] for i in (0, 1, 2, 4, 5, 6)]
                          if len(projection) == 12 and projection[0] and projection[5] else msg.k)
                intrinsics = resolve_intrinsics(msg.width, msg.height, matrix)
            history = self.calibrations.setdefault(frame, {})
            history[key] = intrinsics
            dated = sorted(stamp for stamp in history if stamp != 0)
            for retired in dated[:-4]:
                del history[retired]

    def _input_failure(self):
        if self.io is None:
            return "not_running"
        if self.frame is None:
            return "no_depth"
        if self.clock() - self.frame.receipt > STALE_AFTER_S:
            return "stale_stream"
        return None

    def _snapshot(self):
        frame = self.frame
        history = self.calibrations.get(frame.optical_frame, {})
        capture = _stamp_ns(frame.stamp)
        eligible = max((stamp for stamp in history if stamp <= capture), default=None)
        if eligible is None:
            intrinsics = declared_intrinsics(self.declarations, frame.optical_frame)
        else:
            intrinsics = history[eligible]
        return frame, intrinsics, self.io.reference

    def _analyze(self, frame, intrinsics, reference):
        if frame.payload is None:
            return {"ok": False, "reason": "bad_depth_format"}, None
        resolved = reference(frame.optical_frame, frame.stamp)
        result = process(frame.payload, _stamp_ns(frame.stamp) / 1e9, intrinsics, resolved, self.config)
        return result, resolved[0] != "base_link"

    def _record(self, result, frame, extrinsics_missing):
        if frame.sequence >= self.last_result_sequence:
            self.last_result_sequence = frame.sequence
            self.extrinsics_missing = extrinsics_missing
            self.last_result = (dict(stamp=result["stamp"], frame=result["frame"],
                                     hazard_count=len(result["hazards"]))
                                if result["ok"] else result.copy())

    def scan(self):
        with self.lock:
            reason = self._input_failure()
            if reason:
                return {"ok": False, "reason": reason}
            token = self.token
            snapshot = self._snapshot()
        result, missing = self._analyze(*snapshot)
        with self.lock:
            if token is not self.token:
                return {"ok": False, "reason": "not_running"}
            if self.clock() - snapshot[0].receipt > STALE_AFTER_S:
                return {"ok": False, "reason": "stale_stream"}
            self._record(result, snapshot[0], missing)
        return result

    def _tick(self, token):
        with self.lock:
            if token is not self.watch_token or self.processing_token is token:
                return
            reason = self._input_failure()
            if reason:
                self.tracker.clear()
                self.watch_context = None
                self.io.publish(json.dumps({"ok": False, "reason": reason}))
                return
            if self.frame.sequence == self.watch_sequence:
                return
            snapshot = self._snapshot()
            self.processing_token = token
        try:
            result, missing = self._analyze(*snapshot)
            self._finish_tick(token, snapshot, result, missing)
        finally:
            with self.lock:
                if self.processing_token is token:
                    self.processing_token = None

    def _finish_tick(self, token, snapshot, result, missing):
        frame, intrinsics, _ = snapshot
        with self.lock:
            if token is not self.watch_token:
                return
            self.watch_sequence = frame.sequence
            if self.clock() - frame.receipt > STALE_AFTER_S:
                result = {"ok": False, "reason": "stale_stream"}
            context = (frame.optical_frame, result.get("frame"), intrinsics)
            if not result["ok"] or context != self.watch_context:
                self.tracker.clear()
            self.watch_context = context
            if result["ok"]:
                result["hazards"] = self.tracker.update(result["hazards"])
            self._record(result, frame, missing)
            self.io.publish(json.dumps(result, allow_nan=False))

    def _watch(self, interval):
        if self.io is None:
            return {"ok": False, "reason": "not_running"}
        if interval != self.interval:
            token = object()
            new_timer = self.io.node.create_timer(interval / 1000, lambda: self._tick(token))
            if self.timer is not None:
                self.io.node.destroy_timer(self.timer)
            self.watch_token, self.timer, self.interval = token, new_timer, interval
        return {"ok": True, "watching": True, "interval_ms": self.interval}

    def _status(self):
        reason = self._input_failure()
        if reason == "not_running":
            health = "stopped"
        elif reason == "no_depth":
            health = "waiting"
        elif reason:
            health = "fault"
        elif self.last_result is None:
            health = "waiting"
        elif "reason" in self.last_result:
            health, reason = "fault", self.last_result["reason"]
        else:
            health = "ready"
        return {"ok": True, "config": self.config.copy(), "running": self.io is not None,
                "watching": self.timer is not None, "interval_ms": self.interval,
                "health": health, "reason": reason, "extrinsics_missing": self.extrinsics_missing,
                "last_result": self.last_result.copy() if self.last_result is not None else None}

    def dispatch(self, action, args):
        args = {key: value for key, value in args.items() if key != "_tool_name"}
        if set(args) - ({"interval_ms"} if action == "watch" else set()):
            return {"error": "invalid traversability arguments"}
        if action == "scan":
            return self.scan()
        with self.lock:
            if action == "watch":
                interval = args.get("interval_ms", DEFAULT_WATCH_INTERVAL_MS)
                if type(interval) is not int or not 0 < interval <= 9_223_372_036_854:
                    return {"error": "interval_ms must be a positive ROS timer interval"}
                return self._watch(interval)
            if action == "stop":
                self._stop_watch()
                return {"ok": True, "watching": False, "interval_ms": None, "state": "idle"}
            if action == "status":
                return self._status()
            if action == "start":
                return {"state": "ready"}
            if action == "info":
                return {"state": "ready" if self.io is not None else "idle",
                        "topic_out": self.get_tool()["topic_out"]}
            return {"error": f"unknown action: {action}"}
