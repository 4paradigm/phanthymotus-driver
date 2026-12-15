"""T800 joint feedback and override execution. No ROS or PICO dependencies."""
from __future__ import annotations

import math

import numpy as np

from common.motion.protocol import vector
from control import T800_JOINT_NAMES, T800_JOINT_POSITION_LIMITS, validate_joint_positions
from teleop_kinematics import DUAL_ARM_INDICES, TORSO_JOINT_INDEX

ARM_BOUNDS = np.array([T800_JOINT_POSITION_LIMITS[i] for i in DUAL_ARM_INDICES])
ZERO = (0.0,) * len(DUAL_ARM_INDICES)


def _fresh(sample, max_age):
    age = sample.get("age_sec")
    return (sample.get("stale") is False and sample.get("state") != "no_data"
            and type(age) in (int, float) and 0 <= age <= max_age)


def read_joints(snapshot):
    sample = snapshot.get("joints") or {}
    if not _fresh(sample, .1):
        return None, "joint_state_stale"
    rows = sample.get("joints") or []
    if len(rows) != len(T800_JOINT_NAMES) or any(not isinstance(row, dict) or row.get("idx") != i for i, row in enumerate(rows)):
        return None, "joint_state_incomplete"
    try:
        return vector([row.get("q") for row in rows], len(rows), "joints"), None
    except ValueError:
        return None, "joint_state_non_finite"


def live_feedback_error(snapshot, q):
    motion = snapshot.get("motion_state") or {}
    if not _fresh(motion, .3):
        return "motion_state_stale"
    if motion.get("current_motion_task") != "lower_body_balance":
        return "lower_body_balance_required"
    power = snapshot.get("battery") or {}
    if not _fresh(power, 1.0):
        return "power_state_stale"
    if power.get("enabled") is not True or power.get("error_code") != 0:
        return "power_disabled_or_fault"
    motor = snapshot.get("motor_health") or {}
    if not _fresh(motor, .3):
        return "motor_health_stale"
    for key in ("offline", "enabled", "error_code"):
        values = motor.get(key)
        if not isinstance(values, (list, tuple)) or len(values) != len(T800_JOINT_NAMES):
            return "motor_health_incomplete:" + key
        for idx in (TORSO_JOINT_INDEX, *DUAL_ARM_INDICES):
            value = values[idx]
            if type(value) not in (int, bool) or (key != "error_code" and value not in (0, 1)):
                return f"motor_health_invalid:J{idx:02d}:{key}"
            if key == "error_code" and isinstance(value, bool):
                return f"motor_health_invalid:J{idx:02d}:{key}"
            if value != int(key == "enabled"):
                return f"J{idx:02d}:{key}={value}"
    try:
        indices = [TORSO_JOINT_INDEX, *DUAL_ARM_INDICES]
        validate_joint_positions(indices, [q[i] for i in indices])
    except ValueError as exc:
        return str(exc)
    return None


class EnvelopeError(ValueError):
    """Invalid target or a pose outside the range used by the solver."""


class ArmOutput:
    """Single writer. Commit a reference only after the transport accepts it."""

    def __init__(self, publish, entry_sec, release_sec):
        self.publish = publish
        self.entry_sec = entry_sec
        self.release_ns = int(release_sec * 1e9)
        self.release_start = None
        self.release_error = None
        self.previous = None
        self.last_pub_ns = 0

    @property
    def active(self):
        return self.previous is not None

    def move(self, target_arms, measured, now_ns, freshly_engaged, snapshot, speed):
        previous = self.previous if self.active else measured
        # G1 motion_envelope: bind bounds to the solve, not a later sample.
        bounds = ARM_BOUNDS
        points = (*snapshot, target_arms)
        for point in (*points, measured, previous):
            if point is None or point.shape != measured.shape or not np.isfinite(point).all():
                raise EnvelopeError("motion_envelope_nonfinite")
            if np.any(point < bounds[:, 0]) or np.any(point > bounds[:, 1]):
                raise EnvelopeError("motion_envelope_joint_limit")
        lo = np.maximum(bounds[:, 0], np.min(points, axis=0) - .002)
        hi = np.minimum(bounds[:, 1], np.max(points, axis=0) + .002)

        def inside(q):
            return np.all((lo <= q) & (q <= hi))

        if not inside(measured) or not inside(previous):
            raise EnvelopeError("motion_envelope_exceeded")
        if freshly_engaged or not self.active:
            self.blend_start_arms = previous.copy()
            self.blend_start_ns = now_ns
        dt = max(0.0, min(.05, (now_ns - self.last_pub_ns) / 1e9))
        elapsed_blend = (now_ns - self.blend_start_ns) / 1e9
        alpha = min(1.0, max(0.0, elapsed_blend / self.entry_sec))
        # Smooth quintic entry ramp (0 -> 1 with zero velocity/accel at endpoints)
        smooth = alpha * alpha * alpha * (10.0 + alpha * (-15.0 + 6.0 * alpha))
        blended = self.blend_start_arms + smooth * (target_arms - self.blend_start_arms)

        max_step = speed * dt
        gain = -math.expm1(-dt / .12)
        delta = np.clip(gain * (blended - previous), -max_step, max_step)
        next_arms = previous + delta
        if not inside(next_arms):
            raise EnvelopeError("motion_envelope_exceeded")
        vel = delta / dt if dt else np.zeros_like(delta)
        self.publish(next_arms.tolist(), vel.tolist(), weight=1.0)
        self.previous = next_arms
        self.last_pub_ns = now_ns

    def hold(self, now_ns):
        self.publish(self.previous.tolist(), ZERO, weight=1.)
        self.last_pub_ns = now_ns

    def advance_release(self, now_ns):
        elapsed = now_ns - self.release_start
        if 0 <= elapsed < self.release_ns:
            self.publish(self.previous.tolist(), ZERO, weight=1. - elapsed / self.release_ns)
            return False
        return self.release()

    def release(self):
        self.release_start = None
        try:
            self.publish(ZERO, ZERO, weight=0.)
        except Exception as exc:
            self.release_error = f"override release failed: {exc}"
            return False
        self.previous = None
        self.release_error = None
        return True
