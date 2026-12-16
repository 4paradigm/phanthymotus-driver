"""Short-lived, anonymous face tracks. No robot, ROS or model dependencies."""
import math
from collections import deque
from dataclasses import dataclass


@dataclass(frozen=True)
class Face:
    x: float  # fraction of image width, positive right
    y: float
    size: float  # interocular span as a fraction of width
    gap: float  # inner lip distance divided by interocular span


class Track:
    def __init__(self, number):
        self.number = number
        self.history = deque(maxlen=12)

    def near(self, face):
        prev = self.history[-1][1]
        if prev.size <= 0 or face.size <= 0:
            return False
        return (0.65 < face.size / prev.size < 1.55
                and math.hypot(prev.x - face.x, prev.y - face.y) < min(.14, prev.size * .9))

    def observe(self, stamp, face):
        h = self.history
        h.append((stamp, face))
        while stamp - h[0][0] > .45:
            h.popleft()
        # Measure changes only while voice is present. A held-open mouth,
        # image translation and speech from an otherwise static photo don't count.
        changes = [(t, abs(b.gap - a.gap)) for (_, a), (t, b) in zip(h, list(h)[1:])]
        moved = [t for t, d in changes if d >= .022]
        return (stamp - h[0][0] >= .16 and len(changes) >= 3 and len(moved) >= 2
                and stamp - moved[-1] <= .16 and sum(d for _, d in changes) >= .085)


class SpeakerFusion:
    def __init__(self):
        self.tracks = []
        self.serial = 0
        self.last = None
        self.candidate = None
        self.since = 0
        self.yaw = 0.

    def _hold(self, reason):
        self.candidate = None
        self.yaw = 0.
        return {"reason": reason, "target": None, "yaw": 0.}

    def update(self, stamp, faces, audio):
        if self.last is not None and stamp <= self.last:
            self.tracks = []
            return self._hold("old_frame")
        if self.last is not None and stamp - self.last > .22:
            self.tracks = []
            self._hold("gap")
        self.last = stamp
        faces = [
            f for f in faces
            if all(math.isfinite(v) for v in (f.x, f.y, f.size, f.gap)) and f.size > 0 and f.gap >= 0
        ]
        if audio != "speech" or not faces or len(faces) > 4:
            self.tracks = []
            return self._hold(audio if audio != "speech" else "crowd" if faces else "no_face")
        # Reject both one-to-many and many-to-one associations at crossings.
        matches = [[t for t in self.tracks if t.near(f)] for f in faces]
        flat = [t for group in matches for t in group]
        close = any(math.hypot(f.x - g.x, f.y - g.y) < 1.2 * max(f.size, g.size)
                    for i, f in enumerate(faces) for g in faces[:i])
        if close or any(len(group) > 1 for group in matches) or len(set(flat)) < len(flat):
            self.tracks = []
            return self._hold("ambiguous_tracks")
        current, speaking = [], []
        for face, group in zip(faces, matches):
            if not group:
                self.serial += 1
            track = group[0] if group else Track(self.serial)
            current.append(track)
            if track.observe(stamp, face):
                speaking.append((track.number, face.x))
        self.tracks = current
        if len(speaking) != 1:
            return self._hold("multiple_speakers" if speaking else "no_lip_evidence")
        number, x = speaking[0]
        if number != self.candidate:
            self.candidate, self.since, self.yaw = number, stamp, 0.
        if stamp - self.since < .15:
            return {"reason": "confirming", "target": None, "yaw": 0.}
        error = .5 - x  # Q1 positive yaw turns left
        # Hysteresis and a zero crossing before reversing. Q1 rejects
        # non-zero commands below 0.2 rad/s.
        prev_yaw = self.yaw
        threshold = .055 if prev_yaw else .10
        if abs(error) <= threshold:
            self.yaw = 0.
            reason = "centered"
        elif error * prev_yaw < 0:
            self.yaw = 0.
            reason = "reversing"
        else:
            speed = min(.32, max(.20, abs(error)), max(.20, abs(prev_yaw) + .04))
            self.yaw = math.copysign(speed, error)
            reason = "turn"
        return {"reason": reason,
                "target": number, "x": round(x, 3), "yaw": self.yaw}
