"""Q5-specific wheel-odometry adapter over `common.motion.relative` (no ROS, no hardware)."""

from __future__ import annotations

import math
import threading
import time

from common.motion.relative import (
    DifferentialRelativeController,
    MotionSafety,
    SafetyViolation,
    clamp,
    coerce_number,
    finite_number as _finite,
    plan_relative_move as _plan_relative_move,
    quat_to_rpy,
    wrap,
)

# At 0.20 m the 5% band (10 mm) and full aim band (+/-4 mm = 8 mm) exceed the
# 5.0 mm creep tick (0.05 m/s at 10 Hz), preventing bang-bang stall while
# preserving strict <= 5% wheel-odometry relative error across legal distances.
MIN_NONZERO_DISTANCE_M = 0.20
MAX_DISTANCE_M = 5.0
MAX_ANGLE_DEG = 360.0


def plan_relative_move(args: dict) -> dict:
    """Validate Q5 move(x, y, angle) without touching hardware."""
    return _plan_relative_move(
        args,
        min_nonzero_distance_m=MIN_NONZERO_DISTANCE_M,
        max_distance_m=MAX_DISTANCE_M,
        max_angle_deg=MAX_ANGLE_DEG,
    )


class Q5OdomTracker:
    """Thread-safe planar pose tracker over ``/wr1_base_drive_controller/odom``."""

    FEEDBACK_SOURCE = "/wr1_base_drive_controller/odom"

    def __init__(
        self,
        clock=time.monotonic,
        timeout: float = 0.5,
        distance_scale: float = 1.0,
        yaw_scale: float = 1.0,
    ):
        self.timeout = _finite(timeout, "timeout")
        if self.timeout <= 0:
            raise ValueError("timeout must be > 0")
        self.distance_scale = _finite(distance_scale, "distance_scale")
        if not 0.5 <= self.distance_scale <= 1.5:
            raise ValueError("distance_scale must be in [0.5, 1.5]")
        self.yaw_scale = _finite(yaw_scale, "yaw_scale")
        if not 0.5 <= self.yaw_scale <= 1.5:
            raise ValueError("yaw_scale must be in [0.5, 1.5]")
        self.clock = clock
        self._lock = threading.Lock()
        self._pose: dict | None = None
        self._raw_x: float | None = None
        self._raw_y: float | None = None
        self._raw_yaw: float | None = None
        self._x = 0.0
        self._y = 0.0
        self._unwrapped_yaw = 0.0
        self.odom_generation = 0
        self.samples = 0

    def _reset_locked(self) -> None:
        self._pose = None
        self._raw_x = None
        self._raw_y = None
        self._raw_yaw = None
        self._x = 0.0
        self._y = 0.0
        self._unwrapped_yaw = 0.0
        self.odom_generation += 1

    def update_raw(
        self,
        px: float,
        py: float,
        qx: float,
        qy: float,
        qz: float,
        qw: float,
        vx: float,
        vy: float,
        wz: float,
    ) -> None:
        """Ingest one raw ROS Odometry sample."""
        try:
            px_f, py_f = _finite(px, "px"), _finite(py, "py")
            vx_f, vy_f, wz_f = _finite(vx, "vx"), _finite(vy, "vy"), _finite(wz, "wz")
            roll, pitch, raw_yaw = quat_to_rpy(qx, qy, qz, qw)
        except ValueError:
            with self._lock:
                self._reset_locked()
            return

        with self._lock:
            now = float(self.clock())
            if self._pose is not None:
                dt = now - self._pose["odom_stamp"]
                if dt < 0 or dt > self.timeout:
                    self._reset_locked()

            if self._pose is None or self._raw_x is None or self._raw_y is None or self._raw_yaw is None:
                self._raw_x, self._raw_y, self._raw_yaw = px_f, py_f, raw_yaw
                self._x = 0.0
                self._y = 0.0
                self._unwrapped_yaw = raw_yaw
            else:
                dx_raw = px_f - self._raw_x
                dy_raw = py_f - self._raw_y
                dyaw_raw = wrap(raw_yaw - self._raw_yaw)
                # Project raw world step into previous raw heading frame, apply
                # distance_scale & yaw_scale, and accumulate into calibrated pose.
                c_raw, s_raw = math.cos(self._raw_yaw), math.sin(self._raw_yaw)
                body_fwd = (c_raw * dx_raw + s_raw * dy_raw) * self.distance_scale
                body_lat = (-s_raw * dx_raw + c_raw * dy_raw) * self.distance_scale
                dyaw = dyaw_raw * self.yaw_scale
                mid_yaw = self._unwrapped_yaw + 0.5 * dyaw
                c_cal, s_cal = math.cos(mid_yaw), math.sin(mid_yaw)
                self._x += body_fwd * c_cal - body_lat * s_cal
                self._y += body_fwd * s_cal + body_lat * c_cal
                self._unwrapped_yaw += dyaw
                self._raw_x, self._raw_y, self._raw_yaw = px_f, py_f, raw_yaw

            scaled_vx = vx_f * self.distance_scale
            scaled_vy = vy_f * self.distance_scale
            scaled_wz = wz_f * self.yaw_scale
            self.samples += 1
            self._pose = {
                "x": self._x,
                "y": self._y,
                "vx": scaled_vx,
                "vy": scaled_vy,
                "speed": math.hypot(scaled_vx, scaled_vy),
                "yaw": self._unwrapped_yaw,
                "odom_yaw": wrap(self._unwrapped_yaw),
                "raw_yaw": raw_yaw,
                "roll": roll,
                "pitch": pitch,
                "yaw_rate": scaled_wz,
                "angular_speed": abs(scaled_wz),
                "odom_stamp": now,
                "odom_generation": self.odom_generation,
                "samples": self.samples,
                "feedback_source": self.FEEDBACK_SOURCE,
            }

    def update_ros_msg(self, msg) -> None:
        try:
            p = msg.pose.pose.position
            o = msg.pose.pose.orientation
            tl = msg.twist.twist.linear
            ta = msg.twist.twist.angular
            self.update_raw(p.x, p.y, o.x, o.y, o.z, o.w, tl.x, tl.y, ta.z)
        except Exception:
            with self._lock:
                self._reset_locked()

    def snapshot(self) -> dict:
        with self._lock:
            if self._pose is None:
                raise SafetyViolation("feedback_missing", "Q5 wheel odometry sample not received yet")
            pose = dict(self._pose)
        if float(self.clock()) - pose["odom_stamp"] > self.timeout:
            raise SafetyViolation("feedback_stale", "Q5 wheel odometry feedback is stale")
        return pose

    def health(self) -> dict:
        with self._lock:
            if self._pose is None:
                return {
                    "available": False,
                    "samples": self.samples,
                    "odom_generation": self.odom_generation,
                    "distance_scale": self.distance_scale,
                    "yaw_scale": self.yaw_scale,
                    "source_topic": self.FEEDBACK_SOURCE,
                }
            age_s = max(0.0, float(self.clock()) - self._pose["odom_stamp"])
            return {
                "available": age_s <= self.timeout,
                "age_s": round(age_s, 4),
                "samples": self.samples,
                "odom_generation": self.odom_generation,
                "distance_scale": self.distance_scale,
                "yaw_scale": self.yaw_scale,
                "x": round(self._pose["x"], 4),
                "y": round(self._pose["y"], 4),
                "yaw_deg": round(math.degrees(wrap(self._pose["yaw"])), 2),
                "source_topic": self.FEEDBACK_SOURCE,
            }


class Q5RelativeController(DifferentialRelativeController):
    """Q5 specialization of `common.motion.relative.DifferentialRelativeController`."""

    # Stricter than G1/Bunker 0.05 m/s; verified on Q5 #010 where
    # /wr1_base_drive_controller/odom reports 0.000 m/s at rest across 6 moves.
    STOP_SPEED = 0.03
    STOP_YAW_RATE = 0.05  # Matches G1/Bunker 0.05 rad/s; verified 0.000 rad/s at rest on Q5 #010.


__all__ = [
    "MIN_NONZERO_DISTANCE_M",
    "MAX_DISTANCE_M",
    "MAX_ANGLE_DEG",
    "MotionSafety",
    "Q5OdomTracker",
    "Q5RelativeController",
    "SafetyViolation",
    "clamp",
    "coerce_number",
    "plan_relative_move",
    "quat_to_rpy",
    "wrap",
]
