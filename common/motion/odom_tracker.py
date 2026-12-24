"""ROS-free planar odometry tracker for closed-loop chassis motion cards.

Validates sample freshness, odometry segment continuity, monotonic source
timestamps, quaternion validity, and dt-scaled position/yaw jump limits while
unwrapping planar heading across the +/-pi boundary.
"""

from __future__ import annotations

import math
from dataclasses import dataclass


class MotionAbort(Exception):
    """Structured abort reason surfaced in terminal motion results."""

    def __init__(self, reason: str, message: str):
        super().__init__(message)
        self.reason = reason
        self.message = message


@dataclass(frozen=True)
class Pose2D:
    x: float
    y: float
    yaw: float
    vx: float | None
    vy: float | None
    wz: float | None


def _finite_float(value, field: str) -> float:
    if isinstance(value, bool) or not isinstance(value, (int, float)):
        raise ValueError(f"{field} must be a number")
    number = float(value)
    if not math.isfinite(number):
        raise ValueError(f"{field} must be finite")
    return number


def quat_to_yaw(quaternion) -> float:
    """Extract planar yaw (rad) from a finite, non-zero [x, y, z, w] quaternion."""
    if not isinstance(quaternion, (list, tuple)) or len(quaternion) != 4:
        raise ValueError("quaternion must contain 4 numbers")
    qx, qy, qz, qw = (_finite_float(v, f"quaternion[{i}]") for i, v in enumerate(quaternion))
    norm = math.sqrt(qx * qx + qy * qy + qz * qz + qw * qw)
    if not math.isfinite(norm) or norm < 1e-6:
        raise ValueError("quaternion norm is zero")
    qx, qy, qz, qw = qx / norm, qy / norm, qz / norm, qw / norm
    siny_cosp = 2.0 * (qw * qz + qx * qy)
    cosy_cosp = 1.0 - 2.0 * (qy * qy + qz * qz)
    return math.atan2(siny_cosp, cosy_cosp)


def rotate_2d(x: float, y: float, angle: float) -> tuple[float, float]:
    c, s = math.cos(angle), math.sin(angle)
    return c * x - s * y, s * x + c * y


class OdomTracker:
    """Validate /odom freshness, segment continuity, dt-scaled jumps, and unwrap yaw.

    All bounds are caller-supplied (keyword-only) so no robot's chassis caps are
    baked into common/. ``odom_stamp_regressed`` guards callers that reuse a
    single segment identifier across timestamp resets; drivers that rotate
    ``segment`` on regression (like PantherDevice._on_odom) trip
    ``odom_segment_changed`` first.
    """

    def __init__(
        self,
        *,
        max_age_s: float,
        max_linear_mps: float,
        max_angular_rad_s: float,
        pos_jump_slack_m: float,
        yaw_jump_slack_rad: float,
        jump_speed_factor: float,
    ):
        self.max_age_s = max_age_s
        self.max_linear_mps = max_linear_mps
        self.max_angular_rad_s = max_angular_rad_s
        self.pos_jump_slack_m = pos_jump_slack_m
        self.yaw_jump_slack_rad = yaw_jump_slack_rad
        self.jump_speed_factor = jump_speed_factor
        self.segment: str | None = None
        self.last_stamp_ns: int | None = None
        self.last_x: float | None = None
        self.last_y: float | None = None
        self.last_raw_yaw: float | None = None
        self.unwrapped_yaw: float | None = None
        self.latest: Pose2D | None = None

    def read(self, snapshot: dict | None, now: float) -> Pose2D:
        if not isinstance(snapshot, dict):
            raise MotionAbort("odom_unavailable", "no /odom feedback available")
        received = snapshot.get("received")
        if isinstance(received, bool) or not isinstance(received, (int, float)) or not math.isfinite(received):
            raise MotionAbort("odom_invalid", "/odom receive timestamp is invalid")
        age = now - float(received)
        if age > self.max_age_s:
            raise MotionAbort("odom_stale", f"/odom feedback is stale ({age:.2f}s > {self.max_age_s:.2f}s)")

        segment = snapshot.get("segment")
        if not isinstance(segment, str) or not segment:
            raise MotionAbort("odom_invalid", "/odom segment identifier is missing")
        if self.segment is None:
            self.segment = segment
        elif segment != self.segment:
            raise MotionAbort("odom_segment_changed", "/odom segment changed during motion")

        stamp_ns = snapshot.get("stamp_ns")
        if isinstance(stamp_ns, bool) or not isinstance(stamp_ns, int) or stamp_ns <= 0:
            raise MotionAbort("odom_invalid", "/odom measurement timestamp is invalid")
        if self.last_stamp_ns is not None and stamp_ns < self.last_stamp_ns:
            raise MotionAbort("odom_stamp_regressed", "/odom timestamp regressed during motion")

        pose = snapshot.get("pose")
        if not isinstance(pose, dict):
            raise MotionAbort("odom_invalid", "/odom pose is unavailable or invalid")
        pos = pose.get("position")
        quat = pose.get("quaternion")
        if not isinstance(pos, (list, tuple)) or len(pos) < 2:
            raise MotionAbort("odom_invalid", "/odom position is invalid")
        try:
            px = _finite_float(pos[0], "odom.position[0]")
            py = _finite_float(pos[1], "odom.position[1]")
            raw_yaw = quat_to_yaw(quat)
        except ValueError as exc:
            raise MotionAbort("odom_invalid", f"/odom pose validation failed: {exc}") from exc

        if self.last_raw_yaw is None:
            unwrapped = raw_yaw
        else:
            dt = max(0.0, (stamp_ns - self.last_stamp_ns) / 1_000_000_000.0)
            dyaw = math.remainder(raw_yaw - self.last_raw_yaw, math.tau)
            dpos = math.hypot(px - self.last_x, py - self.last_y)
            pos_limit = self.jump_speed_factor * self.max_linear_mps * dt + self.pos_jump_slack_m
            yaw_limit = self.jump_speed_factor * self.max_angular_rad_s * dt + self.yaw_jump_slack_rad
            if dpos > pos_limit or abs(dyaw) > yaw_limit:
                raise MotionAbort(
                    "odom_jump",
                    f"/odom pose jumped over dt={dt:.3f}s (pos={dpos:.3f}m>{pos_limit:.3f}m, "
                    f"yaw={math.degrees(abs(dyaw)):.1f}deg>{math.degrees(yaw_limit):.1f}deg)",
                )
            unwrapped = self.unwrapped_yaw + dyaw

        self.last_stamp_ns = stamp_ns
        self.last_x = px
        self.last_y = py
        self.last_raw_yaw = raw_yaw
        self.unwrapped_yaw = unwrapped

        def _opt_float(key: str) -> float | None:
            val = snapshot.get(key)
            if val is None or isinstance(val, bool):
                return None
            if isinstance(val, (int, float)) and math.isfinite(val):
                return float(val)
            return None

        reading = Pose2D(
            x=px,
            y=py,
            yaw=unwrapped,
            vx=_opt_float("vx"),
            vy=_opt_float("vy"),
            wz=_opt_float("wz"),
        )
        self.latest = reading
        return reading
