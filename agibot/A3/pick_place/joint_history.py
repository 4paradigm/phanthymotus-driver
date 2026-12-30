"""Associate measured JointState groups with the RGB acquisition time."""
from copy import deepcopy
from .streaming import stamp_ns
from .joints import normalize_joints

GROUPS = ("arm", "hand", "leg", "neck", "waist")


class JointHistory:
    def __init__(self, clock, capacity=256):
        self.clock = clock
        self.capacity = capacity
        self.frames = {name: {} for name in GROUPS}

    def clear(self):
        for frames in self.frames.values():
            frames.clear()

    def push(self, name, group):
        if name not in self.frames:
            raise ValueError("unknown joint group")
        stamp = stamp_ns(group["captured_at_s"])
        now = stamp_ns(self.clock())
        if not 0 <= now - stamp <= 1_500_000_000:
            raise ValueError("joint timestamp stale or future")
        frames = self.frames[name]
        if stamp in frames and frames[stamp] != group:
            raise ValueError("conflicting joint group at same timestamp")
        frames[stamp] = deepcopy(group)
        for key in list(frames):
            if now - key > 1_500_000_000:
                del frames[key]
        while len(frames) > self.capacity:
            del frames[min(frames)]

    def match(self, image_stamp, model):
        stamp = stamp_ns(image_stamp)
        if not 0 <= stamp_ns(self.clock()) - stamp <= 500_000_000:
            return None
        selected = {}
        for name, frames in self.frames.items():
            keys = sorted(frames, key=lambda key: (abs(key - stamp), key))
            if not keys or abs(keys[0] - stamp) > 25_000_000:
                return None
            if len(keys) > 1 and abs(keys[0] - stamp) == abs(keys[1] - stamp):
                return None
            selected[name] = frames[keys[0]]
        timestamps = [g["captured_at_s"] for g in selected.values()]
        normalized = normalize_joints({"schema": "a3.joints/1", "clock_domain": "unix", "groups": selected},
                                      now=max(timestamps), model=model)
        return {**normalized, "image_stamp": image_stamp,
                "max_image_skew_ms": max(abs(t - image_stamp) for t in timestamps) * 1000,
                "group_capture_times": dict(zip(selected, timestamps))}

    def latest(self, model):
        if any(not frames for frames in self.frames.values()):
            return None
        groups = {name: frames[max(frames)] for name, frames in self.frames.items()}
        return normalize_joints({"schema": "a3.joints/1", "clock_domain": "unix", "groups": groups},
                                now=self.clock(), model=model)
