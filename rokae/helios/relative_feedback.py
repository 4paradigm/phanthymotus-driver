"""Timestamp validation and planar frame alignment for a single chassis worker."""

from dataclasses import dataclass, replace
import math
import threading
import time

FRESH_S = 0.3


def rotate_xy(x, y, angle):
    c, s = math.cos(angle), math.sin(angle)
    return c * x - s * y, s * x + c * y


@dataclass(frozen=True)
class Pose:
    x: float
    y: float
    yaw: float  # radians, continuous within this frame

    def compose(self, dx, dy, angle):
        x, y = rotate_xy(dx, dy, self.yaw)
        return Pose(self.x + x, self.y + y, self.yaw + angle)

    def relative_to(self, origin):
        x, y = rotate_xy(self.x - origin.x, self.y - origin.y, -origin.yaw)
        return Pose(x, y, self.yaw - origin.yaw)

    def record(self):
        return {"x_m": self.x, "y_m": self.y, "yaw_deg": math.degrees(self.yaw)}


@dataclass(frozen=True)
class Sample:
    pose: Pose
    stamp: int
    received: float
    epoch: int
    valid: bool
    speed: float
    angular_speed: float
    confidence: float | None


class Feedback:
    def __init__(self, confidence_min=0.5, clock=time.monotonic):
        self.clock = clock
        self.confidence_min = confidence_min
        self.lock = threading.Lock()
        self.samples = {}
        self.offset = {}

    def on_loc(self, data):
        self._update("localization", data)

    def on_odom(self, data):
        self._update("odometry", data)

    def _update(self, name, data):
        with self.lock:
            now = self.clock()
            old = self.samples.get(name)
            try:
                stamp = int(data.timestamp_ns)
                pose = Pose(float(data.x), float(data.y), float(data.theta))
                loc = name == "localization"
                confidence = float(data.confidence) if loc else None
                quality = (
                    (
                        int(data.status) == 0
                        and math.isfinite(confidence)
                        and confidence >= self.confidence_min
                    )
                    if loc
                    else True
                )
                if stamp <= 0 or not all(map(math.isfinite, (pose.x, pose.y, pose.yaw))):
                    raise ValueError("invalid pose")
                speed = math.inf if loc else math.hypot(data.vx, data.vy)
                angular = math.inf if loc else abs(float(data.w))
                if not loc and not all(map(math.isfinite, (speed, angular))):
                    raise ValueError("invalid odometry velocity")
            except (AttributeError, OverflowError, TypeError, ValueError):
                if old:
                    self.samples[name] = replace(old, valid=False)
                return
            if old and stamp <= old.stamp:
                # Replayed packets cannot renew freshness. A reported fault still
                # invalidates the stream even when its timestamp is unchanged.
                if not quality:
                    self.samples[name] = replace(old, valid=False)
                return
            offset = now - stamp / 1e9
            self.offset[name] = min(self.offset.get(name, offset), offset)
            timely = offset - self.offset[name] <= FRESH_S
            epoch = old.epoch if old else 0
            continuous = False
            if old:
                dt = (stamp - old.stamp) / 1e9
                distance = math.hypot(pose.x - old.pose.x, pose.y - old.pose.y)
                dyaw = math.remainder(pose.yaw - old.pose.yaw, 2 * math.pi)
                continuous = (
                    now - old.received <= FRESH_S
                    and dt <= FRESH_S
                    and distance <= 0.2
                    and abs(dyaw) <= math.radians(10)
                )
                if continuous:
                    pose = Pose(pose.x, pose.y, old.pose.yaw + dyaw)
                    if loc:
                        speed, angular = distance / dt, abs(dyaw) / dt
                if not continuous or not old.valid:
                    epoch += 1
            self.samples[name] = Sample(
                pose, stamp, now, epoch, quality and timely and continuous, speed, angular, confidence
            )

    def snapshot(self):
        with self.lock:
            now = self.clock()
            return {
                key: value
                for key, value in self.samples.items()
                if value.valid and now - value.received <= FRESH_S
            }


class AlignedFeedback:
    """Per-action coordinates. Anchor both streams while their observations overlap."""

    def __init__(self, feedback):
        self.feedback = feedback
        self.anchors = {}
        self.source = None
        self.origin_frame = None
        self.paired_stamp = None
        self.map_stamp = None
        self.aligning = False

    def _map(self, name, sample):
        epoch, raw, world = self.anchors[name]
        if epoch != sample.epoch:
            return None
        delta = sample.pose.relative_to(raw)
        return world.compose(delta.x, delta.y, delta.yaw)

    def read(self):
        samples = self.feedback.snapshot()
        if not samples:
            return None
        preferred = "localization" if "localization" in samples else "odometry"
        if self.source is None:
            first = samples[preferred]
            world = first.pose if preferred == "localization" else Pose(0, 0, 0)
            self.origin_frame = "map" if preferred == "localization" else "start_odometry"
            self.anchors[preferred] = (first.epoch, first.pose, world)
        elif self.source in samples and preferred != self.source:
            # On recovery align the returning source with the current motion frame.
            current = self._map(self.source, samples[self.source])
            if current is not None:
                s = samples[preferred]
                self.anchors[preferred] = (s.epoch, s.pose, current)
        s = samples[preferred]
        pose = self._map(preferred, s) if preferred in self.anchors else None
        if pose is None:
            # A discontinuous primary stream needs an overlapping, aligned backup.
            backup = samples.get("odometry")
            if backup is None or "odometry" not in self.anchors:
                return None
            pose = self._map("odometry", backup)
            if pose is None:
                return None
            self.anchors[preferred] = (s.epoch, s.pose, pose)
        self.aligning = False
        if self.origin_frame == "map" and preferred == "localization":
            # Preserve continuity at handover, but do not keep wheel drift as
            # a permanent offset to a healthy map. Advance only on new frames.
            dx, dy = s.pose.x - pose.x, s.pose.y - pose.y
            distance = math.hypot(dx, dy)
            yaw_error = math.remainder(s.pose.yaw - pose.yaw, 2 * math.pi)
            if distance > 0.2 or abs(yaw_error) > math.radians(10):
                backup = samples.get("odometry")
                if backup is None or "odometry" not in self.anchors:
                    return None
                pose = self._map("odometry", backup)
                if pose is None:
                    return None
                preferred, s = "odometry", backup
            else:
                dt = min(0.1, max(0.0, (s.stamp - (self.map_stamp or s.stamp)) / 1e9))
                step = min(distance, 0.10 * dt)
                fraction = step / distance if distance else 0.0
                yaw_step = max(-math.radians(6) * dt, min(math.radians(6) * dt, yaw_error))
                pose = Pose(pose.x + fraction * dx, pose.y + fraction * dy, pose.yaw + yaw_step)
                self.aligning = distance - step > 0.0001 or abs(yaw_error - yaw_step) > math.radians(0.02)
                self.anchors[preferred] = (s.epoch, s.pose, pose)
                self.map_stamp = s.stamp
        self.source = preferred
        other = samples.get("odometry") if preferred == "localization" else None
        if other is not None and self.paired_stamp != s.stamp and abs(other.received - s.received) <= 0.12:
            self.paired_stamp = s.stamp
            self.anchors["odometry"] = (other.epoch, other.pose, pose)
        velocity = samples.get("odometry", s)
        return pose, preferred, s.confidence, velocity, s.received
