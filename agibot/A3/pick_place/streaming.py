"""Bounded timestamp association for externally supplied A3 RGB-D frames.

An adapter may feed recorded frames or ROS callbacks through push(). No motion
or ROS subscription is owned by this module.
"""
import base64
from copy import deepcopy
import hashlib
import math
from types import SimpleNamespace

from .inputs import CachedInputs
from .planning import build_preview, select_target

try:
    from ..latest_frames import LatestFrameCache
except ImportError:
    from latest_frames import LatestFrameCache


RGB = "chest_front_d457_rgb"
DEPTH = "chest_front_d457_depth"


def stamp_ns(value):
    if isinstance(value, bool) or not isinstance(value, (int, float)) or not math.isfinite(value) or value <= 0:
        raise ValueError("positive Unix capture timestamp required")
    return round(value * 1_000_000_000)


class ObservationHistory:
    def __init__(self, clock, *, capacity=64, max_age_s=1.5, depth_skew_s=.03):
        self.clock = clock
        self.capacity = capacity
        self.max_age_ns = round(max_age_s * 1e9)
        self.depth_skew_ns = round(depth_skew_s * 1e9)
        self.frames = {RGB: {}, DEPTH: {}}
        self.last_result = None
        self.last_stamp = 0
        self.newest_detection_stamp = 0

    def clear(self):
        for history in self.frames.values():
            history.clear()
        self.last_result = None
        self.last_stamp = 0
        self.newest_detection_stamp = 0

    def _prune(self, now):
        for history in self.frames.values():
            for key in list(history):
                if now - key > self.max_age_ns:
                    del history[key]
            while len(history) > self.capacity:
                del history[min(history)]
            while sum(map(len, history.values())) > 16 * 1024 * 1024:
                del history[min(history)]

    def push(self, stream, captured_at_s, data):
        """Ingress boundary for future stamped camera callbacks or replay."""
        if stream not in self.frames:
            raise ValueError("unknown chest RGB-D stream")
        stamp, now = stamp_ns(captured_at_s), stamp_ns(self.clock())
        if not 0 <= now - stamp <= self.max_age_ns:
            raise ValueError("frame timestamp is stale or in the future")
        if not isinstance(data, bytes) or not data or len(data) > 4 * 1024 * 1024:
            raise ValueError("frame must contain 1..4 MiB of compressed bytes")
        history = self.frames[stream]
        if stamp in history and history[stamp] != data:
            raise ValueError("conflicting frame at the same capture timestamp")
        history[stamp] = data
        self._prune(now)
        return self.status()

    def push_encoded(self, frame):
        encoded = frame["data_base64"]
        if not isinstance(encoded, str) or len(encoded) > 6 * 1024 * 1024:
            raise ValueError("invalid frame encoding size")
        return self.push(frame["stream"], frame["captured_at_s"], base64.b64decode(encoded, validate=True))

    def status(self):
        now = stamp_ns(self.clock())
        self._prune(now)
        if self.last_result and now - min(self.last_stamp, stamp_ns(self.last_result["depth_stamp"])) > self.max_age_ns:
            self.last_result = None
        if self.last_result:
            self.last_result["observation_age_ms"] = (now - min(self.last_stamp, stamp_ns(self.last_result["depth_stamp"]))) / 1e6
        return {"ok": True, "rgb_frames": len(self.frames[RGB]), "depth_frames": len(self.frames[DEPTH]),
                "latest_feedback": deepcopy(self.last_result), "hardware_commands_sent": 0}

    def observe(self, vop, provenance, profile, target_label, place_id, target_id=None):
        """Resolve exactly the RGB used by VOP and the closest eligible depth."""
        stamp, now = stamp_ns(vop["image_stamp"]), stamp_ns(self.clock())
        self._prune(now)
        if not 0 <= now - stamp <= self.max_age_ns:
            return self._failure("STALE_DETECTION")
        if stamp <= self.last_stamp or stamp < self.newest_detection_stamp:
            return {"ok": False, "code": "OLD_DETECTION", "hardware_commands_sent": 0}
        self.newest_detection_stamp = stamp
        self.last_result = None
        rgb = self.frames[RGB].get(stamp)
        if rgb is None:
            return self._failure("RGB_FRAME_NOT_FOUND")
        depths = sorted(self.frames[DEPTH], key=lambda value: (abs(value - stamp), value))
        if not depths or abs(depths[0] - stamp) > self.depth_skew_ns:
            return self._failure("DEPTH_FRAME_NOT_FOUND")
        depth_stamp = depths[0]
        if len(depths) > 1 and abs(depths[1] - stamp) == abs(depth_stamp - stamp):
            return self._failure("DEPTH_FRAME_AMBIGUOUS")
        depth = self.frames[DEPTH][depth_stamp]
        # A temporary cache contains only the matched pair. Existing geometry
        # validation still requires explicit registration/calibration evidence.
        cache = LatestFrameCache(clock=lambda: 0.)
        capture_time = max(stamp / 1e9, depth_stamp / 1e9, vop["image_stamp"])
        adapter = CachedInputs(SimpleNamespace(latest_frames=cache), clock=lambda: capture_time)
        cache.put("camera_" + RGB, rgb)
        cache.put("camera_" + DEPTH, depth)
        meta = {**provenance, "rgb_capture_s": stamp / 1e9, "depth_capture_s": depth_stamp / 1e9,
                "rgb_sha256": hashlib.sha256(rgb).hexdigest(), "depth_sha256": hashlib.sha256(depth).hexdigest()}
        adapted = adapter.read(vop, meta, profile)
        selected = select_target(adapted["observation"]["objects"], target_label, target_id)
        if not selected["ok"]:
            self.last_result = None
            return {**selected, "hardware_commands_sent": 0}
        preview = build_preview(adapted["observation"], profile, selected["target_id"], place_id, self.clock())
        feedback = {"ok": True, "schema": "a3.visual_feedback/1", "image_stamp": stamp / 1e9,
                    "depth_stamp": depth_stamp / 1e9, "rgb_depth_skew_ms": abs(depth_stamp - stamp) / 1e6,
                    "observation_age_ms": (now - min(stamp, depth_stamp)) / 1e6,
                    "target_label": target_label, "target": selected["target"], "preview": preview,
                    "motion_ready": False, "hardware_commands_sent": 0}
        self.last_stamp = stamp
        self.last_result = deepcopy(feedback)
        return feedback

    def _failure(self, code):
        self.last_result = None
        return {"ok": False, "code": code, "hardware_commands_sent": 0}
