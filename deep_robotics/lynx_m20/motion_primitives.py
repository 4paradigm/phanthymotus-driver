"""Closed-loop relative motion primitives for the Lynx M20.

The controller is independent of ROS. The driver plugin feeds it fresh IMU or
odometry samples and relays the returned normalized axis command to the
basic_server motion stream. Both primitives stop inside the requested
tolerance, expose a stall guard, and leave the timeout and hard-stop handling
to the plugin.
"""

from __future__ import annotations

import math

CONTROL_INTERVAL_S = 0.05
SETTLE_S = 0.25
STALL_S = 5.0
MAX_DISTANCE_M = 10.0
MAX_ANGLE_DEG = 180.0
MIN_SPEED = 0.05
MAX_SPEED = 0.5
DEFAULT_SPEED = 0.25
MIN_TIMEOUT_S = 1.0
MAX_TIMEOUT_S = 60.0
DEFAULT_TIMEOUT_S = 20.0
MIN_TOLERANCE_M = 0.01
MAX_TOLERANCE_M = 0.2
DEFAULT_TOLERANCE_M = 0.05
MIN_TOLERANCE_DEG = 0.5
MAX_TOLERANCE_DEG = 10.0
DEFAULT_TOLERANCE_DEG = 2.0
APPROACH_SPEED_FRACTION = 0.3


def wrap_angle(angle):
    return math.remainder(angle, math.tau)


def finite_number(value, name):
    if isinstance(value, bool) or not isinstance(value, (int, float)) or not math.isfinite(value):
        raise ValueError(f"{name} must be a finite number")
    return float(value)


def _clamp(value, low, high):
    return max(low, min(high, value))


def quaternion_yaw(orientation):
    """Return yaw in radians from an xyzw orientation, or None when unusable."""
    if not isinstance(orientation, dict):
        return None
    try:
        x, y, z, w = (float(orientation[key]) for key in ("x", "y", "z", "w"))
    except (KeyError, TypeError, ValueError):
        return None
    if not all(math.isfinite(value) for value in (x, y, z, w)):
        return None
    norm = math.sqrt(x * x + y * y + z * z + w * w)
    if norm <= 1e-6:
        return None
    x, y, z, w = x / norm, y / norm, z / norm, w / norm
    return math.atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z))


def imu_yaw(payload):
    """Extract yaw from a JSON IMU sample; orientation_covariance[0] < 0 is invalid."""
    if not isinstance(payload, dict):
        return None
    covariance = payload.get("orientation_covariance")
    if isinstance(covariance, (list, tuple)) and covariance:
        try:
            if float(covariance[0]) < 0:
                return None
        except (TypeError, ValueError):
            return None
    return quaternion_yaw(payload.get("orientation"))


def odometry_pose(payload):
    """Return (x, y, yaw) from a JSON nav_msgs/Odometry sample, or None."""
    if not isinstance(payload, dict):
        return None
    try:
        pose = payload["pose"]["pose"]
        position = pose["position"]
        x = float(position["x"])
        y = float(position["y"])
    except (KeyError, TypeError, ValueError):
        return None
    yaw = quaternion_yaw(pose.get("orientation"))
    if yaw is None or not (math.isfinite(x) and math.isfinite(y)):
        return None
    return x, y, yaw


def estop_active(payload):
    """Interpret /HES_STATUS (StdMsgInt32) conservatively: nonzero means active."""
    if payload is None:
        return False
    if isinstance(payload, dict):
        payload = payload.get("value")
    try:
        return int(payload) != 0
    except (TypeError, ValueError):
        return False


class MotionPrimitive:
    """One relative move or turn driven by fresh pose samples."""

    def __init__(self, action, *, distance_m=None, angle_deg=None, speed=DEFAULT_SPEED,
                 tolerance=None, timeout_s=DEFAULT_TIMEOUT_S):
        if action not in ("move_distance", "turn_angle"):
            raise ValueError(f"unsupported motion primitive: {action}")
        self.action = action
        self.speed = finite_number(speed, "speed")
        if not MIN_SPEED <= self.speed <= MAX_SPEED:
            raise ValueError(f"speed must be within [{MIN_SPEED}, {MAX_SPEED}]")
        self.timeout_s = finite_number(timeout_s, "timeout_s")
        if not MIN_TIMEOUT_S <= self.timeout_s <= MAX_TIMEOUT_S:
            raise ValueError(f"timeout_s must be within [{MIN_TIMEOUT_S}, {MAX_TIMEOUT_S}]")
        if action == "move_distance":
            self.distance_m = finite_number(distance_m, "distance_m")
            if self.distance_m == 0 or abs(self.distance_m) > MAX_DISTANCE_M:
                raise ValueError(f"distance_m must be non-zero and within +/-{MAX_DISTANCE_M:g}")
            self.tolerance_m = finite_number(DEFAULT_TOLERANCE_M if tolerance is None else tolerance, "tolerance_m")
            if not MIN_TOLERANCE_M <= self.tolerance_m <= MAX_TOLERANCE_M:
                raise ValueError(f"tolerance_m must be within [{MIN_TOLERANCE_M}, {MAX_TOLERANCE_M}]")
            self.angle_deg = None
            self.tolerance_deg = None
            self._tolerance = self.tolerance_m
            self._slow_zone = max(0.15, 4.0 * self.tolerance_m)
            self._progress_threshold = max(0.005, 0.25 * self.tolerance_m)
        else:
            self.angle_deg = finite_number(angle_deg, "angle_deg")
            if self.angle_deg == 0 or abs(self.angle_deg) > MAX_ANGLE_DEG:
                raise ValueError(f"angle_deg must be non-zero and within +/-{MAX_ANGLE_DEG:g}")
            self.tolerance_deg = finite_number(DEFAULT_TOLERANCE_DEG if tolerance is None else tolerance, "tolerance_deg")
            if not MIN_TOLERANCE_DEG <= self.tolerance_deg <= MAX_TOLERANCE_DEG:
                raise ValueError(f"tolerance_deg must be within [{MIN_TOLERANCE_DEG}, {MAX_TOLERANCE_DEG}]")
            self.distance_m = None
            self.tolerance_m = None
            self._tolerance = math.radians(self.tolerance_deg)
            self._slow_zone = max(0.1, 4.0 * self._tolerance)
            self._progress_threshold = math.radians(max(0.5, 0.25 * self.tolerance_deg))
        self.phase = "ready"
        self.failure_code = None
        self.reason = None
        self.started_at = None
        self.finished_at = None
        self.progress = 0.0
        self.remaining = None
        self.command = {"X": 0.0, "Y": 0.0, "Z": 0.0, "Roll": 0.0, "Pitch": 0.0, "Yaw": 0.0}
        self._origin = None
        self._last_yaw = None
        self._settle_since = None
        self._best_progress = 0.0
        self._last_progress_at = None

    def begin(self, sample, now):
        if self.phase != "ready":
            raise RuntimeError("motion primitive already started")
        if self.action == "move_distance":
            try:
                x, y, yaw = sample
                x, y, yaw = float(x), float(y), float(yaw)
            except (TypeError, ValueError):
                raise ValueError("move_distance requires an (x, y, yaw) pose sample")
            if not all(math.isfinite(value) for value in (x, y, yaw)):
                raise ValueError("initial pose must be finite")
            self._origin = (x, y, yaw)
            self.progress = 0.0
        else:
            yaw = finite_number(sample, "initial yaw")
            self._last_yaw = yaw
            self.progress = 0.0
        self.started_at = now
        self.finished_at = None
        self._last_progress_at = now
        self._best_progress = 0.0
        self._settle_since = None
        self.phase = "running"
        self._measure(sample)
        if self._within_tolerance():
            self.phase = "settling"
            self._settle_since = now
        return self.update(sample, now)

    def _measure(self, sample):
        if self.action == "move_distance":
            x, y, yaw = sample
            dx, dy = x - self._origin[0], y - self._origin[1]
            forward = dx * math.cos(self._origin[2]) + dy * math.sin(self._origin[2])
            self.progress = forward
            self.remaining = self.distance_m - forward
        else:
            yaw = float(sample)
            self.progress += wrap_angle(yaw - self._last_yaw)
            self._last_yaw = yaw
            self.remaining = math.radians(self.angle_deg) - self.progress

    def _within_tolerance(self):
        return abs(self.remaining) <= self._tolerance

    def update(self, sample, now):
        if self.phase in ("ready", "completed", "failed"):
            return dict(self.command)
        self._measure(sample)
        if self.phase == "settling":
            if not self._within_tolerance():
                self.phase = "running"
                self._settle_since = None
                self._last_progress_at = now
            elif now - self._settle_since >= SETTLE_S:
                self.phase = "completed"
                self.reason = "target_reached"
                self.finished_at = now
                self.command = {"X": 0.0, "Y": 0.0, "Z": 0.0, "Roll": 0.0, "Pitch": 0.0, "Yaw": 0.0}
                return dict(self.command)
            else:
                self.command = {"X": 0.0, "Y": 0.0, "Z": 0.0, "Roll": 0.0, "Pitch": 0.0, "Yaw": 0.0}
                return dict(self.command)

        if self._within_tolerance():
            self.phase = "settling"
            self._settle_since = now
            self.command = {"X": 0.0, "Y": 0.0, "Z": 0.0, "Roll": 0.0, "Pitch": 0.0, "Yaw": 0.0}
            return dict(self.command)

        if abs(self.progress) - self._best_progress >= self._progress_threshold:
            self._best_progress = abs(self.progress)
            self._last_progress_at = now
        if now - self._last_progress_at > STALL_S:
            self.phase = "failed"
            self.failure_code = "NO_PROGRESS"
            self.reason = "no measurable progress"
            self.finished_at = now
            self.command = {"X": 0.0, "Y": 0.0, "Z": 0.0, "Roll": 0.0, "Pitch": 0.0, "Yaw": 0.0}
            return dict(self.command)

        factor = _clamp(abs(self.remaining) / self._slow_zone, APPROACH_SPEED_FRACTION, 1.0)
        demand = math.copysign(self.speed * factor, self.remaining)
        self.command = {"X": 0.0, "Y": 0.0, "Z": 0.0, "Roll": 0.0, "Pitch": 0.0, "Yaw": 0.0}
        if self.action == "move_distance":
            self.command["X"] = demand
        else:
            self.command["Yaw"] = demand
        return dict(self.command)

    def status(self, now):
        elapsed = 0.0 if self.started_at is None else max(0.0, now - self.started_at)
        if self.action == "move_distance":
            measured = self.progress
            remaining = self.remaining if self.remaining is not None else self.distance_m
            unit = "m"
            tolerance = self.tolerance_m
            requested = {"distance_m": self.distance_m, "speed": self.speed}
        else:
            measured = math.degrees(self.progress)
            remaining = math.degrees(self.remaining) if self.remaining is not None else self.angle_deg
            unit = "deg"
            tolerance = self.tolerance_deg
            requested = {"angle_deg": self.angle_deg, "rate": self.speed}
        return {
            "action": self.action,
            "phase": self.phase,
            "requested": requested,
            "measured": {self.action: measured},
            "remaining": remaining,
            "unit": unit,
            "tolerance": tolerance,
            "timeout_s": self.timeout_s,
            "elapsed_s": round(elapsed, 3),
            "failure_code": self.failure_code,
            "reason": self.reason,
            "command": dict(self.command),
        }
