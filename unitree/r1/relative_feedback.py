"""Feedback integration, safety checks, and closed-loop planar pose controller for Unitree R1.

Why R1 integrates body-frame velocity + IMU yaw rather than reading `position`
------------------------------------------------------------------------------
Measured on `r1_sz` (see `unitree/r1/device.py` `_LocoStateNode.health`):

1. `rt/odommodestate.position` is **not usable** on R1: over a tape-measured
   3.0 m straight walk it reported 0.81 m (-73%) and stayed inside a
   0.53 x 0.61 m box with path/net = 2.3x, losing the trajectory shape as well
   as scale. That is why R1's `motus.odom/1` stream sets `pose = null`.
2. `rt/odommodestate.velocity` (`vx, vy`) is **body-frame** (verified to +0.2 deg
   against a 3.0 m walk, integrating straight with path/net = 1.03). It reads
   ~20% high on one uncalibrated run, and per repo policy (`device.py` L1052)
   `velocity_scale` defaults to `1.0` rather than baking in an uncalibrated
   scalar; site calibration can set `velocity_scale` explicitly in `config.yaml`.
3. `imu.rpy[2]` (yaw) and `yaw_speed` (`wz`) are accurate to within 0.4% across
   360-degree in-place turns.

`R1PoseFeedback` therefore integrates body-frame `(vx, vy)` rotated by the
midpoint unwrapped IMU heading `(yaw_prev + yaw_curr) / 2` over each sample
interval `dt`, resetting and bumping `odom_generation` across any stale gap or
malformed sample so an active motion aborts loudly instead of bridging blind
time.

No ROS or Unitree SDK imports at module level so every safety and control
invariant runs in unit tests on a laptop.
"""
from __future__ import annotations

import json
import math
import threading
import time


# Import R1's measured chassis limits and deadbands from `loco_servo` so there
# is a single authoritative table across both R1 chassis controllers.
try:
    from .loco_servo import MIN_VX as R1_MIN_VX, MIN_VY as R1_MIN_VY, MIN_WZ as R1_MIN_WZ
    from .loco_servo import VX_LIMIT as R1_VX_LIMIT, VY_LIMIT as R1_VY_LIMIT, WZ_LIMIT as R1_WZ_LIMIT
except ImportError:
    from loco_servo import MIN_VX as R1_MIN_VX, MIN_VY as R1_MIN_VY, MIN_WZ as R1_MIN_WZ
    from loco_servo import VX_LIMIT as R1_VX_LIMIT, VY_LIMIT as R1_VY_LIMIT, WZ_LIMIT as R1_WZ_LIMIT

R1_DEFAULT_SPEED = 0.5
R1_DEFAULT_YAW_SPEED = 1.2


def wrap(angle: float) -> float:
    return math.atan2(math.sin(angle), math.cos(angle))


class SafetyViolation(RuntimeError):
    def __init__(self, reason: str, message: str, details: dict | None = None):
        super().__init__(message)
        self.reason = reason
        self.details = details or {}


class MotionSafety:
    """Latched per-job checks; persistence uses new sensor samples, not loop ticks."""

    DEFAULTS = dict(
        feedback_timeout_s=0.5,
        tilt_threshold_deg=25.0,
        tilt_stop_deg=35.0,
        tilt_hold_s=0.15,
        speed_factor=1.5,
        speed_margin_m_s=0.15,
        yaw_margin_rad_s=0.25,
        overspeed_hold_s=0.2,
        position_jump_slack_m=0.12,
        angle_jump_slack_deg=12.0,
    )

    def __init__(self, speed: float, yaw_speed: float, config: dict | None = None):
        self.config = {**self.DEFAULTS, **(config or {})}
        self.config.pop("feedback_skew_s", None)
        for key, value in self.config.items():
            if (
                key not in self.DEFAULTS
                or isinstance(value, bool)
                or not math.isfinite(float(value))
                or float(value) <= 0
            ):
                raise ValueError(f"Invalid motion safety setting: {key}")
            self.config[key] = float(value)
        if self.config["tilt_stop_deg"] < self.config["tilt_threshold_deg"]:
            raise ValueError("Severe tilt threshold must not be below sustained threshold")
        self.speed_limit = speed * self.config["speed_factor"] + self.config["speed_margin_m_s"]
        self.angular_limit = yaw_speed * self.config["speed_factor"] + self.config["yaw_margin_rad_s"]
        self.previous: dict | None = None
        self.since: dict[str, float] = {}
        self.last_stamp: dict[str, float] = {}
        self.violation: SafetyViolation | None = None

    def _fail(self, reason: str, message: str, details: dict | None = None) -> None:
        self.violation = SafetyViolation(reason, message, details)
        raise self.violation

    def _sustained(self, name: str, exceeded: bool, stamp: float, duration: float) -> None:
        if self.last_stamp.get(name) == stamp:
            return
        self.last_stamp[name] = stamp
        if not exceeded:
            self.since.pop(name, None)
        else:
            start = self.since.setdefault(name, stamp)
            if stamp - start >= duration - 1e-9:
                self._fail(name, f"{name} persisted for {stamp - start:.3f}s")

    def check(self, pose: dict, now: float) -> None:
        if self.violation:
            raise self.violation
        c = self.config
        keys = ("x", "y", "yaw", "roll", "pitch", "speed", "yaw_rate", "angular_speed", "odom_stamp")
        if any(key not in pose or not math.isfinite(pose[key]) for key in keys):
            self._fail("feedback_invalid", "Missing or nonfinite safety feedback")
        if now - pose["odom_stamp"] < -1e-6:
            self._fail("feedback_invalid", "Feedback timestamp is in the future")
        if now - pose["odom_stamp"] > c["feedback_timeout_s"]:
            self._fail("feedback_stale", "Odometry feedback is stale")
        tilt = math.degrees(max(abs(pose["roll"]), abs(pose["pitch"])))
        if tilt >= c["tilt_stop_deg"]:
            self._fail("tilt", f"Severe body tilt: {tilt:.1f} degrees")
        previous = self.previous
        if previous:
            if pose.get("odom_generation", 0) != previous.get("odom_generation", 0):
                self._fail("odom_reset", "Odometry reference was reinitialized during the active task")
            dt = pose["odom_stamp"] - previous["odom_stamp"]
            if dt < 0:
                self._fail("feedback_invalid", "Feedback timestamps moved backwards")
            if math.hypot(pose["x"] - previous["x"], pose["y"] - previous["y"]) > (
                self.speed_limit * dt + c["position_jump_slack_m"]
            ):
                self._fail("position_jump", "Integrated displacement changed beyond the sample-time limit")
            if abs(pose["yaw"] - previous["yaw"]) > (
                self.angular_limit * dt + math.radians(c["angle_jump_slack_deg"])
            ):
                self._fail(
                    "attitude_jump",
                    "IMU heading changed beyond the sample-time limit",
                    {
                        "odom_heading_jump": {
                            "previous_raw_yaw_deg": (
                                math.degrees(previous["raw_yaw"]) if "raw_yaw" in previous else None
                            ),
                            "current_raw_yaw_deg": (
                                math.degrees(pose["raw_yaw"]) if "raw_yaw" in pose else None
                            ),
                            "previous_unwrapped_yaw_deg": math.degrees(previous["yaw"]),
                            "current_unwrapped_yaw_deg": math.degrees(pose["yaw"]),
                            "previous_receive_monotonic_s": previous["odom_stamp"],
                            "current_receive_monotonic_s": pose["odom_stamp"],
                            "sample_interval_s": dt,
                            "actual_change_deg": math.degrees(abs(pose["yaw"] - previous["yaw"])),
                            "allowed_change_deg": (
                                math.degrees(self.angular_limit * dt) + c["angle_jump_slack_deg"]
                            ),
                            "yaw_speed_rad_s": pose["yaw_rate"],
                            "angular_speed_rad_s": pose["angular_speed"],
                            "time_basis": "local_callback_receive",
                        }
                    },
                )
            if max(abs(pose["roll"] - previous["roll"]), abs(pose["pitch"] - previous["pitch"])) > (
                self.angular_limit * dt + math.radians(c["angle_jump_slack_deg"])
            ):
                self._fail("attitude_jump", "IMU roll/pitch changed beyond the sample-time limit")
        self.previous = dict(pose)
        self._sustained("tilt", tilt >= c["tilt_threshold_deg"], pose["odom_stamp"], c["tilt_hold_s"])
        self._sustained(
            "linear_overspeed", pose["speed"] > self.speed_limit, pose["odom_stamp"], c["overspeed_hold_s"]
        )
        self._sustained(
            "angular_overspeed",
            pose["angular_speed"] > self.angular_limit,
            pose["odom_stamp"],
            c["overspeed_hold_s"],
        )


class R1PoseFeedback:
    """Trapezoidal body-velocity + unwrapped-IMU-yaw planar pose estimator for R1."""

    FEEDBACK_SOURCE = "rt/odommodestate(body_velocity+imu_rpy)"

    def __init__(self, clock=time.monotonic, timeout: float = 0.5, velocity_scale: float = 1.0):
        if isinstance(timeout, bool) or not math.isfinite(float(timeout)) or float(timeout) <= 0:
            raise ValueError("feedback timeout must be a positive finite number")
        if (
            isinstance(velocity_scale, bool)
            or not math.isfinite(float(velocity_scale))
            or not 0.2 <= float(velocity_scale) <= 2.5
        ):
            raise ValueError("velocity_scale must be finite and within [0.2, 2.5]")
        self.clock = clock
        self.timeout = float(timeout)
        self.velocity_scale = float(velocity_scale)
        self.lock = threading.Lock()
        self.odom: dict | None = None
        self.last_yaw: float | None = None
        self.unwrapped: float = 0.0
        self._x: float = 0.0
        self._y: float = 0.0
        self._prev_vx: float = 0.0
        self._prev_vy: float = 0.0
        self.odom_generation: int = 0
        self.samples: int = 0

    def _reset(self) -> None:
        self.odom = None
        self.last_yaw = None
        self.unwrapped = 0.0
        self._x = 0.0
        self._y = 0.0
        self._prev_vx = 0.0
        self._prev_vy = 0.0
        self.odom_generation += 1

    def update_sample(
        self,
        vx: float,
        vy: float,
        yaw_rate: float,
        roll: float,
        pitch: float,
        yaw: float,
        extra: dict | None = None,
    ) -> None:
        """Ingest one body-velocity + IMU attitude sample (495 Hz DDS or 10 Hz ROS)."""
        try:
            vx_f = float(vx) * self.velocity_scale
            vy_f = float(vy) * self.velocity_scale
            rate_f = float(yaw_rate)
            roll_f = float(roll)
            pitch_f = float(pitch)
            yaw_f = float(yaw)
            if not all(math.isfinite(v) for v in (vx_f, vy_f, rate_f, roll_f, pitch_f, yaw_f)):
                raise ValueError("Nonfinite odometry sample")
        except (ValueError, TypeError, OverflowError):
            with self.lock:
                self._reset()
            return

        with self.lock:
            now = float(self.clock())
            prev = self.odom
            if prev is not None:
                dt = now - prev["odom_stamp"]
                if dt < 0 or dt > self.timeout:
                    # A clock rollback or stale gap breaks velocity integration;
                    # rebaseline and bump generation so active tasks abort cleanly.
                    self._reset()
                    prev = None

            if prev is None or self.last_yaw is None:
                self._x = 0.0
                self._y = 0.0
                self.unwrapped = yaw_f
                self.last_yaw = yaw_f
            else:
                dt = now - prev["odom_stamp"]
                dyaw = wrap(yaw_f - self.last_yaw)
                prev_unwrapped = self.unwrapped
                self.unwrapped = prev_unwrapped + dyaw
                self.last_yaw = yaw_f
                if dt > 0:
                    mid_heading = prev_unwrapped + 0.5 * dyaw
                    avg_vx = 0.5 * (self._prev_vx + vx_f)
                    avg_vy = 0.5 * (self._prev_vy + vy_f)
                    c, s = math.cos(mid_heading), math.sin(mid_heading)
                    self._x += (avg_vx * c - avg_vy * s) * dt
                    self._y += (avg_vx * s + avg_vy * c) * dt

            self._prev_vx = vx_f
            self._prev_vy = vy_f
            self.samples += 1
            sample = dict(
                x=self._x,
                y=self._y,
                vx=vx_f,
                vy=vy_f,
                speed=math.hypot(vx_f, vy_f),
                odom_yaw=self.unwrapped,
                yaw=self.unwrapped,
                raw_yaw=yaw_f,
                roll=roll_f,
                pitch=pitch_f,
                yaw_rate=rate_f,
                angular_speed=abs(rate_f),
                odom_stamp=now,
                odom_generation=self.odom_generation,
                samples=self.samples,
                velocity_scale=self.velocity_scale,
                feedback_source=self.FEEDBACK_SOURCE,
            )
            if extra:
                sample.update(extra)
            self.odom = sample

    def update_odom(self, data: dict) -> None:
        """Ingest a `loco/state` dictionary payload."""
        try:
            if not isinstance(data, dict):
                raise TypeError("Odometry payload must be a dict")
            vel = data["velocity"]
            imu = data["imu"]
            rpy = imu["rpy"]
            vx, vy = float(vel[0]), float(vel[1])
            roll, pitch, yaw = float(rpy[0]), float(rpy[1]), float(rpy[2])
            rate = float(data["yaw_speed"])
        except (ValueError, TypeError, KeyError, IndexError):
            with self.lock:
                self._reset()
            return
        extra = {}
        if isinstance(data.get("imu"), dict):
            for key in ("gyroscope", "quaternion", "accelerometer"):
                if key in data["imu"]:
                    extra[key] = data["imu"][key]
        if "mode" in data:
            extra["vendor_mode"] = data["mode"]
        self.update_sample(vx, vy, rate, roll, pitch, yaw, extra=extra or None)

    def snapshot(self) -> dict:
        with self.lock:
            if self.odom is None:
                raise SafetyViolation("feedback_missing", "Odometry feedback is required")
            result = dict(self.odom)
        if self.clock() - result["odom_stamp"] > self.timeout:
            raise SafetyViolation("feedback_stale", "Odometry feedback is stale")
        return result

    def health(self) -> dict:
        with self.lock:
            if self.odom is None:
                return {
                    "available": False,
                    "samples": self.samples,
                    "odom_generation": self.odom_generation,
                    "velocity_scale": self.velocity_scale,
                    "feedback_source": self.FEEDBACK_SOURCE,
                }
            age_s = max(0.0, float(self.clock()) - self.odom["odom_stamp"])
            return {
                "available": age_s <= self.timeout,
                "age_s": round(age_s, 4),
                "samples": self.samples,
                "odom_generation": self.odom_generation,
                "velocity_scale": self.velocity_scale,
                "feedback_source": self.FEEDBACK_SOURCE,
                "x": round(self.odom["x"], 4),
                "y": round(self.odom["y"], 4),
                "raw_yaw_deg": round(math.degrees(self.odom["raw_yaw"]), 2),
            }


# Alias for drop-in parity with G1 test & helper naming.
PoseFeedback = R1PoseFeedback


class RelativeController:
    """Decoupled translate-then-rotate closed-loop controller respecting R1 deadbands.

    Translation acceptance uses a **5% relative displacement tolerance**
    (`POSITION_TOLERANCE_RATIO = 0.05`, e.g. <= 1.5 cm at 0.3 m, <= 5 cm at 1.0 m),
    while pure in-place turns (`target_distance == 0`) allow `PURE_TURN_DRIFT_TOLERANCE`
    before triggering a post-turn drift correction.
    """

    POSITION_TOLERANCE_RATIO = 0.05
    PURE_TURN_DRIFT_TOLERANCE = 0.08
    ANGLE_TOLERANCE = math.radians(5)
    SETTLE_SECONDS = 0.5
    STOP_SPEED = 0.05
    STOP_YAW_RATE = 0.05
    STALL_SECONDS = 10.0

    def __init__(
        self,
        initial: dict,
        target: dict,
        speed: float = R1_DEFAULT_SPEED,
        yaw_speed: float = R1_DEFAULT_YAW_SPEED,
        now: float = 0.0,
        min_speed: float = R1_MIN_VX,
        min_yaw_speed: float = R1_MIN_WZ,
        stop_lead_s: float = 0.0,
    ):
        if not math.isfinite(min_speed) or not 0 < min_speed <= speed:
            raise ValueError("Minimum translation speed must be positive and no higher than the speed cap")
        if not math.isfinite(min_yaw_speed) or not 0 < min_yaw_speed <= yaw_speed:
            raise ValueError("Minimum rotation speed must be positive and no higher than the angular speed cap")
        if isinstance(stop_lead_s, bool) or not math.isfinite(float(stop_lead_s)) or not 0.0 <= float(stop_lead_s) <= 0.5:
            raise ValueError("stop_lead_s must be finite and within [0.0, 0.5]")
        self.initial = initial
        c, s = math.cos(initial["odom_yaw"]), math.sin(initial["odom_yaw"])
        self.x = initial["x"] + c * target["x"] - s * target["y"]
        self.y = initial["y"] + s * target["x"] + c * target["y"]
        self.yaw = initial["yaw"] + target["yaw"]
        self.requested_turn = target["yaw"]
        self.target_distance = math.hypot(target["x"], target["y"])
        self.position_tolerance = (
            self.POSITION_TOLERANCE_RATIO * self.target_distance
            if self.target_distance > 0.0
            else self.PURE_TURN_DRIFT_TOLERANCE
        )
        self.speed = speed
        self.yaw_speed = yaw_speed
        self.min_speed = min_speed
        self.min_yaw_speed = min_yaw_speed
        self.stop_lead_s = float(stop_lead_s)
        has_translation = self.target_distance > 0.0
        self.final_turn_started = not has_translation
        self.phase = "rotate" if not has_translation and target["yaw"] != 0 else "translate"
        self.settle_since: float | None = None
        self.best = float("inf")
        self.progress_time = now
        self.error: dict = {}

    def update_error(self, pose: dict) -> tuple[float, float, float, float]:
        """Observe errors without advancing phases or generating commands."""
        ex, ey = self.x - pose["x"], self.y - pose["y"]
        heading_target = self.yaw if self.final_turn_started else self.initial["yaw"]
        ea = wrap(heading_target - pose["yaw"])
        # At a 180-degree half-turn both directions describe the same heading.
        # Preserve the requested direction around that tie against startup noise.
        if (
            abs(abs(self.requested_turn) - math.pi) < 1e-9
            and abs(abs(ea) - math.pi) <= self.ANGLE_TOLERANCE
            and ea * self.requested_turn < 0
        ):
            ea = math.copysign(2 * math.pi - abs(ea), self.requested_turn)
        distance = math.hypot(ex, ey)
        err = dict(
            position_error_m=distance,
            position_tolerance_m=self.position_tolerance,
            angle_error_deg=math.degrees(wrap(self.yaw - pose["yaw"])),
            heading_error_deg=math.degrees(ea),
            phase=self.phase,
        )
        if self.target_distance > 0.0:
            err["position_error_ratio"] = distance / self.target_distance
        self.error = err
        return ex, ey, ea, distance

    def step(self, pose: dict, now: float) -> tuple[tuple[float, float, float], bool]:
        ex, ey, ea, distance = self.update_error(pose)
        pos_tol = self.position_tolerance
        if self.phase == "rotate":
            settling_error = None
            if abs(ea) <= self.ANGLE_TOLERANCE:
                settling_error = (
                    "Rotation settling timed out: angle within tolerance, "
                    f"speed={pose['speed']:.3f} m/s, "
                    f"angular_speed={pose['angular_speed']:.3f} rad/s"
                )
            self._progress(0.2 * abs(ea), now, settling_error)
            if abs(ea) <= self.ANGLE_TOLERANCE:
                if self._settled(pose, now):
                    self._transition("translate", now)
                return (0.0, 0.0, 0.0), False
            self.settle_since = None
            # Optional coasting prediction lead: command zero once remaining angle
            # is covered by current angular_speed * stop_lead_s, while completion
            # above still requires measured |ea| <= ANGLE_TOLERANCE after settling.
            if self.stop_lead_s > 0.0 and pose["angular_speed"] > self.STOP_YAW_RATE:
                if abs(ea) - pose["angular_speed"] * self.stop_lead_s <= 0.5 * self.ANGLE_TOLERANCE:
                    return (0.0, 0.0, 0.0), False
            rotation = math.copysign(min(self.yaw_speed, max(self.min_yaw_speed, 1.2 * abs(ea))), ea)
            return (0.0, 0.0, rotation), False

        self._progress(distance, now)
        if distance <= pos_tol:
            settled = self._settled(pose, now)
            # Correct heading only after reaching and settling at the position.
            if settled and (not self.final_turn_started or abs(ea) > self.ANGLE_TOLERANCE):
                self.final_turn_started = True
                self._transition("rotate", now)
                return (0.0, 0.0, 0.0), False
            return (0.0, 0.0, 0.0), settled

        self.settle_since = None
        if self.stop_lead_s > 0.0 and pose["speed"] > self.STOP_SPEED:
            if distance - pose["speed"] * self.stop_lead_s <= 0.5 * pos_tol:
                return (0.0, 0.0, 0.0), False

        heading = self.initial["odom_yaw"] + pose["yaw"] - self.initial["yaw"]
        c, s = math.cos(heading), math.sin(heading)
        errors = [c * ex + s * ey, -s * ex + c * ey]
        velocity = [0.0, 0.0]
        if distance > pos_tol:
            # Per-axis deadband keeps combined position error inside the circular
            # 5% tolerance without commanding sub-deadband components that R1 ignores.
            active = [i for i in range(2) if abs(errors[i]) > pos_tol / math.sqrt(2)]
            if len(active) == 2 and self.speed < math.sqrt(2) * self.min_speed:
                active = [max(active, key=lambda i: abs(errors[i]))]
            magnitudes = [max(self.min_speed, 0.8 * abs(errors[i])) for i in active]
            base = len(active) * self.min_speed ** 2
            extra = sum(value ** 2 - self.min_speed ** 2 for value in magnitudes)
            scale = min(1.0, max(0.0, self.speed ** 2 - base) / extra) if extra > 0 else 1.0
            for i, value in zip(active, magnitudes):
                bounded = math.sqrt(self.min_speed ** 2 + scale * (value ** 2 - self.min_speed ** 2))
                velocity[i] = math.copysign(bounded, errors[i])
        vx, vy = velocity
        return (vx, vy, 0.0), False

    def _transition(self, phase: str, now: float) -> None:
        self.phase = phase
        self.error["phase"] = phase
        self.settle_since = None
        self.best, self.progress_time = float("inf"), now

    def _progress(self, score: float, now: float, stalled_message: str | None = None) -> None:
        if score < self.best - 0.005:
            self.best, self.progress_time = score, now
        if now - self.progress_time > self.STALL_SECONDS:
            raise RuntimeError(stalled_message or f"No progress in {self.phase} phase")

    def _settled(self, pose: dict, now: float) -> bool:
        if pose["speed"] > self.STOP_SPEED or pose["angular_speed"] > self.STOP_YAW_RATE:
            self.settle_since = None
            return False
        if self.settle_since is None:
            self.settle_since = now
        return pose["odom_stamp"] - self.settle_since >= self.SETTLE_SECONDS
