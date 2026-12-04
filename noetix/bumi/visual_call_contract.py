"""ROS-free visual call confirmation, using the existing pose JSON contract.

The upstream timestamp describes publication, NOT camera capture. No distance
in metres or physical action/audio completion is inferred here.
"""
from __future__ import annotations

import math
from collections import deque

CONFIG_SCHEMA = {
    "type": "object",
    "properties": {
        "allow_static_raise": {"type": "boolean", "default": False},
        "min_confirm_frames": {"type": "integer", "minimum": 2, "maximum": 120, "default": 6},
        "min_confirm_s": {"type": "number", "minimum": 0.2, "maximum": 10, "default": 0.8},
        "confidence_threshold": {"type": "number", "minimum": 0, "maximum": 1, "default": 0.75},
        "posture_confidence_threshold": {"type": "number", "minimum": 0, "maximum": 1, "default": 0.6},
        "keypoint_confidence_threshold": {"type": "number", "minimum": 0, "maximum": 1, "default": 0.5},
        "max_center_drift": {"type": "number", "minimum": 0, "maximum": 2, "default": 0.1},
        "cooldown_s": {"type": "number", "minimum": 0, "maximum": 300, "default": 8.0},
        "release_s": {"type": "number", "minimum": 0.1, "maximum": 10, "default": 0.5},
        "bbox_height_ratio_min": {"type": ["number", "null"], "minimum": 0, "maximum": 1, "default": None},
        "bbox_height_ratio_max": {"type": ["number", "null"], "minimum": 0, "maximum": 1, "default": None},
        "image_height_px": {"type": "integer", "minimum": 1, "maximum": 16384, "default": 480},
        "response_text": {"type": "string", "minLength": 1, "maxLength": 120, "default": "你好，我看到你啦！有什么可以帮你？"},
        "response_action": {"type": "string", "enum": ["wave"], "default": "wave"},
        "stale_timeout_s": {"type": "number", "minimum": 0.1, "maximum": 10, "default": 0.75},
        "max_frame_gap_s": {"type": "number", "minimum": 0.02, "maximum": 2, "default": 0.25},
        "future_tolerance_s": {"type": "number", "minimum": 0, "maximum": 1, "default": 0.2},
    },
    "additionalProperties": False,
}
FRESHNESS = "pose_publication_and_local_receipt_only"


def finite(value):
    return type(value) in (int, float) and math.isfinite(value)


def configuration(values=None, previous=None):
    result = dict(previous or {k: v["default"] for k, v in CONFIG_SCHEMA["properties"].items()})
    for key, value in (values or {}).items():
        if key not in CONFIG_SCHEMA["properties"]:
            raise ValueError(f"unknown config: {key}")
        spec = CONFIG_SCHEMA["properties"][key]
        kind = spec["type"]
        if value is None and isinstance(kind, list) and "null" in kind:
            result[key] = value
            continue
        if kind == "boolean":
            valid = type(value) is bool
        elif kind == "integer":
            valid = type(value) is int
        elif kind == "string":
            valid = isinstance(value, str)
            if valid:
                value = value.strip()
                valid = spec.get("minLength", 0) <= len(value) <= spec.get("maxLength", 10000)
        else:
            valid = finite(value)
        if not valid or ("enum" in spec and value not in spec["enum"]):
            raise ValueError(f"invalid config: {key}")
        if finite(value) and not spec.get("minimum", -math.inf) <= value <= spec.get("maximum", math.inf):
            raise ValueError(f"config out of range: {key}")
        result[key] = value
    low, high = result["bbox_height_ratio_min"], result["bbox_height_ratio_max"]
    if (low is None) != (high is None) or (low is not None and not 0 < low < high <= 1):
        raise ValueError("bbox ratio bounds must both be null or 0 < min < max <= 1")
    if result["max_frame_gap_s"] > result["stale_timeout_s"]:
        raise ValueError("max_frame_gap_s must not exceed stale_timeout_s")
    return result


class CallTracker:
    """Caller holds its RLock. All clocks are supplied; timers never add frames."""

    def __init__(self, config=None):
        self.config = configuration(config)
        self.cooldown_until = 0.0
        self.busy = False
        self.last_stamp = None
        self.last_received = None
        self.counts = {}
        self.revision = 0
        self.reset()

    def reset(self, reason="started"):
        self.revision += 1
        self.status, self.reason = "stale", reason
        self.candidates = {}
        self.starts = {}
        self.frames = deque(maxlen=32)
        self.armed = False
        self.release_since = None
        self.last_stamp = self.last_received = None

    def invalidate(self, reason, stale=False):
        self.revision += 1
        self.candidates.clear()
        self.starts.clear()
        self.frames.clear()
        self.release_since = None
        self.last_received = None
        self.armed = False
        self.status = "stale" if stale else "idle"
        self.reason = reason
        self.counts[reason] = self.counts.get(reason, 0) + 1

    def tick(self, wall, mono):
        if (self.status != "stale" and (self.last_received is None
                or mono - self.last_received >= self.config["stale_timeout_s"]
                or wall - self.last_stamp >= self.config["stale_timeout_s"])):
            self.invalidate("source_stale", stale=True)
        return self.status

    def _time_ok(self, stamp, wall):
        return (finite(stamp) and stamp > 0
                and -self.config["future_tolerance_s"] <= wall - stamp < self.config["stale_timeout_s"])

    def _person(self, person):
        if not isinstance(person, dict) or type(person.get("id")) is not int:
            raise ValueError("invalid person id")
        gesture = person.get("activity")
        allowed = ("hand waving", "raising hand") if self.config["allow_static_raise"] else ("hand waving",)
        if gesture not in allowed:
            return None, "no_gesture"
        if (person.get("posture") != "standing"
                or not finite(person.get("posture_confidence"))
                or person["posture_confidence"] < self.config["posture_confidence_threshold"]):
            return None, "invalid_pose"
        if not finite(person.get("activity_score")) or not self.config["confidence_threshold"] <= person["activity_score"] <= 1:
            return None, "low_confidence"
        pos = person.get("position")
        if not isinstance(pos, list) or len(pos) != 2 or not all(finite(v) and -1 <= v <= 1 for v in pos):
            return None, "invalid_pose"
        points = person.get("keypoints")
        needed = (5, 6, 9, 10, 11, 12)  # COCO-17 shoulders, wrists, hips
        if not isinstance(points, list) or len(points) < 17:
            return None, "missing_keypoints"
        for index in needed:
            p = points[index]
            if (not isinstance(p, list) or len(p) != 3 or not all(finite(v) for v in p)
                    or not self.config["keypoint_confidence_threshold"] <= p[2] <= 1):
                return None, "missing_keypoints"
        # Negative filter only: both wrists towards the head along the torso.
        down = [(points[11][i] + points[12][i] - points[5][i] - points[6][i]) / 2 for i in (0, 1)]
        if math.hypot(*down) < 1:
            return None, "invalid_pose"
        if all(sum((points[s][i] - points[w][i]) * down[i] for i in (0, 1)) > 0
               for s, w in ((5, 9), (6, 10))):
            return None, "bilateral_raise"
        low, high = self.config["bbox_height_ratio_min"], self.config["bbox_height_ratio_max"]
        box = person.get("bbox")
        if low is not None:
            if (not isinstance(box, list) or len(box) != 4 or not all(finite(v) for v in box)
                    or not 0 <= box[1] < box[3] <= self.config["image_height_px"] or box[2] <= box[0]):
                return None, "invalid_pose"
            if not low <= (box[3] - box[1]) / self.config["image_height_px"] <= high:
                return None, "size_out_of_range"
        return (person["id"], gesture), "confirming"

    def pose(self, payload, wall, mono):
        if not isinstance(payload, dict) or not self._time_ok(payload.get("timestamp"), wall):
            self.invalidate("publication_time_invalid", stale=True)
            return None
        stamp = payload["timestamp"]
        if self.last_stamp is not None and stamp <= self.last_stamp:
            self.invalidate("duplicate_or_reordered", stale=True)
            return None
        people = payload.get("persons")
        if (not isinstance(people, list) or len(people) > 64
                or type(payload.get("count")) is not int or payload["count"] != len(people)):
            self.invalidate("invalid_message")
            return None
        latency = payload.get("latency_ms", 0)
        if not finite(latency) or not 0 <= latency < self.config["stale_timeout_s"] * 1000:
            self.invalidate("inference_too_slow", stale=True)
            return None
        if self.last_received is not None and (mono - self.last_received > self.config["max_frame_gap_s"]
                or stamp - self.last_stamp > self.config["max_frame_gap_s"]):
            self.invalidate("frame_gap")
        old_stamp = self.last_stamp
        self.last_stamp, self.last_received = stamp, mono
        eligible, reasons, identities = {}, [], set()
        try:
            for person in people:
                key, reason = self._person(person)
                if person["id"] in identities:
                    raise ValueError("duplicate person id")
                identities.add(person["id"])
                reasons.append(reason)
                if key:
                    eligible[key] = person
        except (ValueError, TypeError, KeyError):
            self.invalidate("invalid_message")
            return None
        # Release requires neutral fresh frames, never missing/invalid data or
        # low-confidence flicker. A held gesture cannot re-arm on a new ID.
        allowed = {"hand waving"}
        if self.config["allow_static_raise"]:
            allowed.add("raising hand")
        neutral = not any(p.get("activity") in allowed for p in people)
        if neutral:
            if self.release_since is None:
                self.release_since = mono
            if mono - self.release_since >= self.config["release_s"]:
                self.armed = True
        else:
            self.release_since = None
        self.frames.append((stamp, set(eligible)))
        for key in list(self.candidates):
            if key not in eligible:
                del self.candidates[key]
                self.starts.pop(key, None)
        for key, person in eligible.items():
            current = self.candidates.get(key)
            if current and (old_stamp is None or current["last"] != old_stamp):
                current = None
            if current and math.dist(person["position"], current["origin"]) > self.config["max_center_drift"]:
                self.candidates.pop(key, None)
                self.starts.pop(key, None)
                reasons.append("non_stationary")
                continue
            if not current:
                current = {"first": stamp, "mono": mono, "count": 0, "origin": list(person["position"])}
                self.candidates[key] = current
            current.update(last=stamp, person=person, count=current["count"] + 1)
        self._match_starts(wall)
        if self.busy or mono < self.cooldown_until:
            self.status, self.reason = "cooldown", "cooldown"
            self.candidates.clear()
            self.starts.clear()
            return None
        if not self.armed:
            self.status, self.reason = "idle", "awaiting_release"
            self.candidates.clear()
            self.starts.clear()
            return None
        self.status = "confirming" if self.candidates else "idle"
        self.reason = "confirming" if self.candidates else (reasons[-1] if reasons else "no_gesture")
        return self._confirm(mono)

    def gesture(self, payload, wall, mono):
        if not isinstance(payload, dict) or not self._time_ok(payload.get("t"), wall):
            return None
        key = (payload.get("track"), payload.get("gesture"))
        if type(key[0]) is not int or key[1] not in ("hand waving", "raising hand"):
            return None
        if payload.get("event") == "gesture_end":
            self.candidates.pop(key, None)
            self.starts.pop(key, None)
            if not self.busy and self.status == "confirming":
                self.status, self.reason = "idle", "gesture_ended"
            return None
        if payload.get("event") != "gesture_start" or len(self.starts) >= 64:
            return None
        if self.status == "stale" or self.busy or not self.armed or mono < self.cooldown_until:
            return None
        # Repeated/replayed starts cannot refresh an existing edge.
        self.starts.setdefault(key, {"stamp": payload["t"], "matched": False})
        self._match_starts(wall)
        return self._confirm(mono)

    def _match_starts(self, wall):
        for key, edge in list(self.starts.items()):
            if not edge["matched"]:
                first = self.candidates.get(key, {}).get("first", math.inf)
                edge["matched"] = any(t >= first and abs(t - edge["stamp"]) <= 0.0011 and key in keys for t, keys in self.frames)
                if not edge["matched"] and wall - edge["stamp"] >= self.config["stale_timeout_s"]:
                    del self.starts[key]

    def _confirm(self, mono):
        if self.busy or not self.armed or mono < self.cooldown_until or self.status == "stale":
            return None
        ready = [(key, candidate) for key, candidate in self.candidates.items()
                 if self.starts.get(key, {}).get("matched")
                 and candidate["count"] >= self.config["min_confirm_frames"]
                 and self.last_stamp - candidate["first"] >= self.config["min_confirm_s"]
                 and mono - candidate["mono"] >= self.config["min_confirm_s"]]
        if len(ready) != 1:
            if len(ready) > 1:
                self.reason = "ambiguous_callers"
            return None
        key, candidate = ready[0]
        self.busy, self.armed = True, False
        self.release_since = None
        self.cooldown_until = mono + self.config["cooldown_s"]
        self.status, self.reason = "triggered", "confirmed"
        self.candidates.clear()
        self.starts.clear()
        return {"track_id": key[0], "gesture": key[1], "position": list(candidate["person"]["position"]),
                "source_timestamp": self.last_stamp}

    def finish(self, reason):
        self.busy = False
        if self.status != "stale":
            self.status, self.reason = "cooldown", reason
