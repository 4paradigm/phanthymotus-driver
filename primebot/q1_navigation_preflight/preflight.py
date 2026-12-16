from __future__ import annotations

import json
import math
import re
import threading
import time
import zlib
from collections import deque
from dataclasses import dataclass, field

from common import camera_info, odom
from common.vendor_runtime import action_schema, tool

NAME = "navi_preflight"
STATUS_TOPIC = "/primebot_q1/navi_preflight"
STATUS_PORT = {"topic": STATUS_TOPIC, "format": "data/json", "desc": 'Q1 navigation preflight status'}
DEPTH_FORMAT = "16UC1; compressedDepth zlib"
DEPTH_BYTES = 640 * 480 * 2
DEPTH_SUFFIX = "/visual_depth"
FORMATS = {"rgb": "image/jpeg", "depth": "image/depth-zlib", "odom": "state/odom"}
TOPIC = re.compile(r"(?:/[A-Za-z_][A-Za-z0-9_]*)+")


def depth_coverage(data):
    if not data or len(data) > DEPTH_BYTES + 1024:
        raise ValueError("invalid compressed depth size")
    try:
        decoder = zlib.decompressobj()
        raw = decoder.decompress(bytes(data), DEPTH_BYTES + 1)
    except zlib.error as exc:
        raise ValueError("invalid zlib depth payload") from exc
    if len(raw) != DEPTH_BYTES or not decoder.eof or decoder.unused_data:
        raise ValueError("expected exactly one 640x480 uint16 depth image")
    return sum(1 for low, high in zip(raw[::2], raw[1::2]) if low or high) / (DEPTH_BYTES // 2)


def frame_key(msg):
    """Return the source timestamp; frame_id names may differ across streams."""
    stamp = msg.header.stamp
    if (stamp.sec < 0 or not 0 <= stamp.nanosec < 10**9
            or not (stamp.sec or stamp.nanosec)):
        return None
    return stamp.sec, stamp.nanosec


def resolve_topics(args):
    topics = args.get("input_topics", [])
    if not isinstance(topics, list):
        raise ValueError("input_topics must be a list")
    topics = topics + ([args["input_topic"]] if args.get("input_topic") else [])
    if any(not isinstance(t, str) or not TOPIC.fullmatch(t) for t in topics):
        raise ValueError("expected absolute ROS topic names")
    choices = set(topics)
    pairs = [(t[:-len(DEPTH_SUFFIX)], t) for t in choices if t.endswith(DEPTH_SUFFIX)
             and t[:-len(DEPTH_SUFFIX)] in choices]
    if len(pairs) != 1 or len(choices) != 3:
        raise ValueError("connect one Q1 RGB topic, its visual_depth output, and one loco_state topic")
    rgb, depth = pairs[0]
    return {"rgb": rgb, "depth": depth, "odom": (choices - {rgb, depth}).pop()}


@dataclass
class Observation:
    received: float | None = None
    error: str | None = None
    details: dict = field(default_factory=dict)


class NavigationPreflight:
    def __init__(self, subscribe, unsubscribe, clock=time.monotonic, wall_clock=time.time):
        self._subscribe = subscribe
        self._unsubscribe = unsubscribe
        self._clock = clock
        self._wall_clock = wall_clock
        self._lock = threading.RLock()
        self._generation = 0
        self._subscriptions = []
        self._topics = {}
        self._camera = None
        self._samples = {}
        self._rgb_frames = deque(maxlen=180)
        self._depth_key = None
        self._depth_frame_id = ""

    def get_tool(self):
        topic_name = {"type": "string", "pattern": f"^{TOPIC.pattern}$"}
        camera_declaration = {
            "type": "object",
            "required": ["schema", "topic", "id"],
            "properties": {
                "schema": {"const": camera_info.SCHEMA},
                "topic": topic_name,
                "id": {"type": "string", "minLength": 1},
            },
        }
        schema = action_schema({
            "start": (["input_topic", "input_topics", "camera_info"], 'Subscribe to the three inputs and start navigation preflight.'),
            "stop": ([], 'Unsubscribe and stop navigation preflight.'),
            "info": ([], 'Get navigation preflight status.'),
        }, {
            "input_topic": {**topic_name, "description": 'First input topic supplied by the canvas.'},
            "input_topics": {
                "type": "array",
                "items": topic_name,
                "description": 'Together with input_topic, this should include the RGB topic, its corresponding visual_depth topic, and an odometry topic.',
            },
            "camera_info": {
                "description": 'Optional list of motus.camera/1 camera descriptors or a mapping keyed by topic.',
                "oneOf": [
                    {"type": "array", "items": camera_declaration},
                    {"type": "object", "additionalProperties": camera_declaration},
                    {"type": "null"},
                ],
            },
        })
        return tool(NAME, "processor", 'Check the Q1 visual-navigation inputs: RGB, monocular depth, and odometry.',
                    schema,
                    topic_out=[STATUS_PORT.copy()],
                    topic_in=[{"format": fmt, "desc": desc} for fmt, desc in zip(
                        FORMATS.values(), ('Q1 RGB camera', 'visual_depth map from the same camera', 'Q1 loco_state odometry'))])

    def dispatch(self, action, args):
        if action == "start":
            return self.start(args)
        if action == "stop":
            return self.stop()
        if action in ("info", NAME):
            return self.info()
        raise ValueError("unsupported action")

    def start(self, args=None):
        if args is None:
            return self.info()
        topics = resolve_topics(args)
        declarations = args.get("camera_info")
        if isinstance(declarations, dict):
            declarations = declarations.values()
        elif declarations is not None and not isinstance(declarations, list):
            raise ValueError("camera_info must be a list or a mapping keyed by topic")
        camera = camera_info.for_topic(declarations, topics["rgb"])
        with self._lock:
            if self._topics:
                if topics != self._topics:
                    raise ValueError("stop the card before rewiring its inputs")
                return self.info()
            self._topics = topics
            self._camera = camera
            generation = self._generation
            try:
                for kind, topic in topics.items():
                    self._subscriptions.append(self._subscribe(
                        kind, topic, lambda msg, kind=kind: self._observe(generation, kind, msg)))
            except Exception:
                self.stop()
                raise
            return self.info()

    def stop(self):
        with self._lock:
            self._generation += 1
            for sub in self._subscriptions:
                self._unsubscribe(sub)
            self._subscriptions.clear()
            self._topics = {}
            self._camera = None
            self._samples.clear()
            self._rgb_frames.clear()
            self._depth_key = None
            self._depth_frame_id = ""
            return {"state": "idle"}

    def _observe(self, generation, kind, msg):
        received = self._clock()
        key, details, error = None, {}, None
        try:
            if kind == "rgb":
                if "jpeg" not in msg.format.lower() or bytes(msg.data[:2]) != b"\xff\xd8":
                    raise ValueError("expected a JPEG frame")
                key = frame_key(msg)
            elif kind == "depth":
                if msg.format != DEPTH_FORMAT:
                    raise ValueError("unexpected visual_depth format")
                coverage = depth_coverage(msg.data)
                details["valid_fraction"] = coverage
                if not coverage:
                    raise ValueError("depth image has no usable coverage")
                key = frame_key(msg)
            else:
                raw = json.loads(msg.data) if len(msg.data) <= 16384 else None
                if not isinstance(raw, dict) or raw.get("schema") != odom.SCHEMA or raw.get("frame") != odom.BODY_FRAME:
                    raise ValueError("expected body-frame motus.odom/1")
                twist = raw.get("twist")
                if (not isinstance(twist, list) or len(twist) != len(odom.AXES)
                        or not all(type(twist[i]) in (float, int) and math.isfinite(twist[i]) for i in (0, 5))):
                    raise ValueError("odometry must report finite vx and wz")
                details["stamp_ms"] = raw.get("stamp_ms")
                if type(details["stamp_ms"]) is not int:
                    raise ValueError("odometry timestamp must be integer milliseconds")
                details["has_pose"] = bool(raw.get("pose"))
                if not odom.is_fresh(raw, int(self._wall_clock() * 1000), 1500):
                    raise ValueError("odometry timestamp is missing, stale, or in the future")
        except (ValueError, OverflowError) as exc:
            error = "invalid odometry payload" if isinstance(exc, (json.JSONDecodeError, OverflowError)) else str(exc)
        with self._lock:
            if generation != self._generation:
                return
            if kind == "rgb" and key is not None:
                self._rgb_frames.append((key, msg.header.frame_id, received))
            if kind == "depth":
                self._depth_key = key
                self._depth_frame_id = msg.header.frame_id
            if kind in ("rgb", "depth"):
                details["has_frame_stamp"] = key is not None
            self._samples[kind] = Observation(received, error, details)

    def info(self):
        with self._lock:
            return {
                **self._diagnostics(),
                "topic_in": [{"topic": topic, "format": FORMATS[kind]} for kind, topic in self._topics.items()],
                "topic_out": [STATUS_PORT.copy()],
            }

    def monitor_status(self):
        status = self._diagnostics()
        streams = status.pop("streams")
        # Put each stream at the top level so the dashboard's one-level
        # JSON renderer displays its status and age in separate cells.
        for kind, stream in streams.items():
            status[kind] = {key: stream[key] for key in ("state", "arrival_age_ms", "error")}
        status["depth"]["valid_fraction"] = streams["depth"].get("valid_fraction")
        return status

    def _diagnostics(self):
        with self._lock:
            now = self._clock()
            streams = {}
            for kind, limit in (("rgb", 1.0), ("depth", 2.0), ("odom", 1.0)):
                sample = self._samples.get(kind, Observation())
                age = None if sample.received is None else now - sample.received
                state = "waiting" if age is None else "stale" if age > limit else "invalid" if sample.error else "ok"
                if kind == "odom" and state == "ok" and not odom.is_fresh(
                        sample.details, int(self._wall_clock() * 1000), 1500):
                    state = "stale"
                streams[kind] = {"state": state, "arrival_age_ms": None if age is None else round(age * 1000),
                                 "error": sample.error, **sample.details}
            recent_rgb = [(key, frame_id, arrived)
                          for key, frame_id, arrived in self._rgb_frames
                          if now - arrived <= 2.0]
            paired_frames = [(frame_id, arrived) for key, frame_id, arrived in recent_rgb
                             if key == self._depth_key]
            paired = (streams["rgb"]["state"] == streams["depth"]["state"] == "ok"
                      and self._depth_key is not None and bool(paired_frames))
            nearest_delta_ms = None
            if self._depth_key is not None and recent_rgb:
                depth_ns = self._depth_key[0] * 1_000_000_000 + self._depth_key[1]
                nearest_delta_ms = round(min(
                    abs(key[0] * 1_000_000_000 + key[1] - depth_ns)
                    for key, _frame_id, _arrived in recent_rgb) / 1_000_000)
            frame_id_match = (any(frame_id == self._depth_frame_id
                                  for frame_id, _arrived in paired_frames)
                              if paired else False)
            source = self._camera.source if self._camera else "unknown"
            intrinsics_declared = bool(self._camera and self._camera.K and source != "unknown"
                                       and self._camera.K[0] > 0 and self._camera.K[4] > 0)
            input_blockers = [f"{kind}:{status['state']}"
                              for kind, status in streams.items()
                              if status["state"] != "ok"]
            if not paired:
                input_blockers.append("rgb_depth_frame_unverified")
            blockers = list(input_blockers)
            if not intrinsics_declared:
                blockers.append("camera_intrinsics_missing")
            return {
                "state": "running" if self._topics else "idle",
                "input_checks_passed": not input_blockers,
                "input_blockers": input_blockers,
                "navigation_ready": not blockers,
                "blockers": blockers,
                "rgb_depth_header_match": paired,
                "rgb_depth_frame_id_match": frame_id_match,
                "rgb_depth_stamp_delta_ms": nearest_delta_ms,
                "camera_intrinsics_declared": intrinsics_declared,
                "camera_info_source": source,
                "streams": streams,
            }
