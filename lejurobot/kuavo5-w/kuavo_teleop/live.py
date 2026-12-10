"""Live dual-arm output for the Kuavo teleop card.

Preview stays the default. Live output exists only when the operator selects
``mode: live`` **and** supplies calibrated per-joint signs, because a wrong sign
or offset drives a joint into its limit at speed. There is no safe default for
that mapping: the URDF, the card convention and the controller convention are
three different frames of reference.

Every published sample passes four gates:

1. engaged and fresh (grips held, input younger than the contract limit),
2. per-joint slew limit, so a jump in the operator's hand cannot become a step,
3. the controller's own joint limits, read from the live model,
4. a lease on the ``arms`` channel, so another card cannot be publishing too.

Releasing, losing tracking, an unreachable IK solution or an error all stop the
stream and finish the lease. The controller then holds the last commanded pose;
this module never sends "move to zero".
"""
from __future__ import annotations

import math
import threading
import time

ARM_TOPIC = "/kuavo_arm_traj"
TORSO_JOINTS = 14
MODES = (3,)


def _numbers(value, size, name):
    if (not isinstance(value, (list, tuple)) or len(value) != size
            or any(type(v) not in (int, float) or not math.isfinite(v) for v in value)):
        raise ValueError(f"{name}_must_be_{size}_finite_numbers")
    return [float(v) for v in value]


class LiveExecutor:
    """Streams dual-arm joint targets; refuses to run without calibration."""

    def __init__(self, bundle, config):
        cfg = config or {}
        self.bundle = bundle
        self.rate_hz = float(cfg.get("rate_hz", 20.))
        self.max_speed = float(cfg.get("max_joint_speed_rad_s", .6))
        self.max_jump = float(cfg.get("max_engage_jump_rad", 1.2))
        # Signs may be absent on purpose: that is the state you calibrate from.
        # Output stays blocked until they are supplied, so an uncalibrated card
        # can still preview and still run calibrate, but never drives a joint.
        signs = cfg.get("joint_signs")
        self.calibrated = signs is not None
        self.signs = _numbers(signs, TORSO_JOINTS, "joint_signs") if self.calibrated else None
        self.offsets = _numbers(cfg.get("joint_offsets_rad", [0.] * TORSO_JOINTS),
                                TORSO_JOINTS, "joint_offsets_rad")
        if self.rate_hz <= 0 or not math.isfinite(self.rate_hz):
            raise ValueError("live_rate_hz_must_be_positive")
        if not 0 < self.max_speed <= 2.:
            raise ValueError("live_max_joint_speed_out_of_range")
        self._lock = threading.RLock()
        self._lease = None
        self._last = None
        self._last_mono = 0.
        self._published = 0
        self._refused = 0
        self._error = None

    # -- state -----------------------------------------------------------
    def measured(self):
        return list(self.bundle.sensors.joint_positions()[0][4:4 + TORSO_JOINTS])

    def status(self):
        with self._lock:
            return {"enabled": True, "calibrated": self.calibrated,
                    "rate_hz": self.rate_hz,
                    "max_joint_speed_rad_s": self.max_speed, "published": self._published,
                    "refused": self._refused, "leased": self._lease is not None,
                    "error": self._error}

    # -- mapping ---------------------------------------------------------
    def command(self, preview):
        """URDF radians -> controller radians, in left-then-right order."""
        if not self.calibrated:
            raise RuntimeError("live_output_needs_calibrated_joint_signs")
        raw = list(preview["arms"]["left"]["joints"]) + list(preview["arms"]["right"]["joints"])
        if len(raw) != TORSO_JOINTS:
            raise ValueError("preview_joint_count_changed")
        return [s * q + o for s, q, o in zip(self.signs, raw, self.offsets)]

    def slew(self, target, dt):
        if self._last is None:
            return list(target)
        limit = self.max_speed * max(0., min(dt, .2))
        return [now + max(-limit, min(limit, want - now))
                for now, want in zip(self._last, target)]

    # -- output ----------------------------------------------------------
    def _publish(self, positions):
        self.bundle.ros1.publish(ARM_TOPIC, "sensor_msgs/JointState", {
            "header": {"seq": 0, "stamp": {"secs": 0, "nsecs": 0}, "frame_id": ""},
            "name": [f"joint{i}" for i in range(1, TORSO_JOINTS + 1)],
            "position": [math.degrees(v) for v in positions], "velocity": [], "effort": []})

    def _ensure_lease(self):
        if self._lease is not None:
            aid = self._lease[0]
            if self.bundle.tracker.current("arms", aid):
                return
            self._lease = None
        current = self.measured()
        if self._last is None:
            self._last = current
        jump = max(abs(a - b) for a, b in zip(self._last, current))
        if jump > self.max_jump:
            raise RuntimeError(
                f"live_output_refused_joint_jump={jump:.2f}rad; "
                "the model and the measured pose disagree, re-confirm the baseline")
        self.bundle.sensors.validate_joint_target("arm", self._last)
        self._lease = self.bundle.start_motion(
            "arms", "teleop_control", MODES,
            lambda: self._publish(self._last),
            lambda: self.bundle.sensors.validate_joint_target("arm", self._last),
            notify=False)

    def tick(self, preview, engaged, now_mono=None):
        """One output period. Caller owns pacing; errors abort the stream."""
        with self._lock:
            if not engaged or preview is None:
                self.stop_publishing("disengaged")
                return
            if not self.calibrated:
                self.stop_publishing("not_calibrated")
                return
            now_mono = time.monotonic() if now_mono is None else now_mono
            dt = min(now_mono - self._last_mono, .2) if self._last_mono else 1. / self.rate_hz
            try:
                command = self.slew(self.command(preview), dt)
                self._ensure_lease()
                self.bundle.sensors.validate_joint_target("arm", command)
                self._publish(command)
            except Exception as exc:
                self._refused += 1
                self._error = f"{type(exc).__name__}: {exc}"
                self.stop_publishing("live_output_failed")
                raise
            self._last, self._last_mono = command, now_mono
            self._published += 1
            self._error = None

    def stop_publishing(self, reason="idle"):
        with self._lock:
            if self._lease is not None:
                aid = self._lease[0]
                if self.bundle.tracker.current("arms", aid):
                    self.bundle.tracker.finish("arms", aid, "teleop_control",
                                               "cancelled", {"reason": reason})
                self._lease = None

    def close(self):
        self.stop_publishing("shutdown")
        with self._lock:
            self._last = None

    # -- bring-up --------------------------------------------------------
    def calibrate(self, index, delta_rad, settle_s=.8):
        """Nudge one joint and report which way it moved.

        This is how the per-joint sign is established on a specific robot:
        the operator commands +delta on a single joint, reads the measured
        change, and records sign = +1 when both agree.
        """
        index = int(index)
        delta_rad = float(delta_rad)
        if not 0 <= index < TORSO_JOINTS:
            raise ValueError("calibrate_joint_out_of_range")
        if not .005 <= abs(delta_rad) <= .1:
            raise ValueError("calibrate_delta_must_be_between_0.005_and_0.1_rad")
        with self._lock:
            before = self.measured()
            target = list(before)
            target[index] += delta_rad
            self.bundle.sensors.validate_joint_target("arm", target)
            lease = self.bundle.start_motion(
                "arms", "teleop_control", MODES,
                lambda: self._publish(target),
                lambda: self.bundle.sensors.validate_joint_target("arm", target),
                notify=False)
            aid = lease[0]
        time.sleep(settle_s)
        with self._lock:
            after = self.measured()
            if self.bundle.tracker.current("arms", aid):
                self.bundle.tracker.finish("arms", aid, "teleop_control", "completed",
                                           {"reason": "calibration"})
        change = after[index] - before[index]
        return {"joint": index, "commanded_rad": delta_rad, "measured_change_rad": change,
                "same_sign": bool(change * delta_rad > 0),
                "hint": "record +1 if same_sign is true, -1 otherwise"}
