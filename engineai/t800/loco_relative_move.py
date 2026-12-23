"""Closed-loop relative pose movement for EngineAI T800 using Odin2 odometry.

This module intentionally avoids importing ``rclpy`` or ``device`` at module
level so pure control, safety, feedback, and plugin contract tests run without
a ROS 2 environment.  Motion commands follow the same safety posture as
``unitree/g1/loco_relative_move.py`` and ``primebot/q1/relative_motion.py``:
translate to the target and settle first, then rotate to the requested heading,
and never command translation and rotation simultaneously.  No obstacle
avoidance is performed; use only in open, flat environments.
"""

from __future__ import annotations

import json
import math
import os
import threading
import time
from collections import deque
from pathlib import Path
from uuid import uuid4

try:
    from .control import WALK_MOTION_STATES, RepeatingCommand, action_schema
except ImportError:
    from control import WALK_MOTION_STATES, RepeatingCommand, action_schema


def wrap_angle(angle: float) -> float:
    """Wrap an angle in radians to (-pi, pi]."""
    return math.atan2(math.sin(angle), math.cos(angle))


def _is_finite_number(value) -> bool:
    if isinstance(value, bool) or not isinstance(value, (int, float)):
        return False
    try:
        return math.isfinite(float(value))
    except OverflowError:
        return False


def _positive_finite(value, name: str) -> float:
    if not _is_finite_number(value) or float(value) <= 0.0:
        raise ValueError(f"{name} must be a positive finite number")
    return float(value)


def _nonnegative_finite(value, name: str) -> float:
    if not _is_finite_number(value) or float(value) < 0.0:
        raise ValueError(f"{name} must be a non-negative finite number")
    return float(value)


def _ros_stamp_seconds(header) -> float | None:
    stamp = getattr(header, "stamp", None)
    if stamp is None:
        return None
    try:
        seconds = float(stamp.sec) + float(stamp.nanosec) * 1e-9
    except (AttributeError, TypeError, ValueError, OverflowError):
        return None
    return seconds if math.isfinite(seconds) and seconds > 0.0 else None


def _quaternion_yaw(x: float, y: float, z: float, w: float) -> float:
    values = (x, y, z, w)
    if not all(math.isfinite(v) for v in values):
        raise ValueError("odometry quaternion contains a non-finite value")
    norm = math.sqrt(sum(v * v for v in values))
    if norm <= 1e-9:
        raise ValueError("odometry quaternion has zero length")
    qx, qy, qz, qw = (v / norm for v in values)
    return math.atan2(
        2.0 * (qw * qz + qx * qy),
        1.0 - 2.0 * (qy * qy + qz * qz),
    )


def _clamp(value: float, limit: float) -> float:
    return max(-limit, min(limit, value))


class MotionTrace:
    """Bounded preview plus full task history; avoids per-tick stdout spam."""

    def __init__(self, initial: dict, target: dict, settings: dict):
        self.started = time.monotonic()
        self.wall_time = time.time()
        self.records: deque[dict] = deque(maxlen=400)
        self.all_records: list[dict] = []
        self.total = 0
        self.initial = dict(initial)
        self.target = dict(target)
        self.settings = dict(settings)

    def add(self, event: str, **fields) -> dict:
        record = {
            "event": event,
            "elapsed_s": time.monotonic() - self.started,
            **fields,
        }
        self.records.append(record)
        self.all_records.append(record)
        self.total += 1
        return record

    def export(self, full: bool = False) -> dict:
        def clean(value):
            if isinstance(value, float) and not math.isfinite(value):
                return None
            if isinstance(value, dict):
                return {k: clean(v) for k, v in value.items()}
            if isinstance(value, (list, tuple, deque)):
                return [clean(item) for item in value]
            return value

        records = self.all_records if full else self.records
        dropped = 0 if full else max(0, self.total - len(self.records))
        return clean(
            {
                "version": 1,
                "started_unix_s": self.wall_time,
                "started_monotonic_s": self.started,
                "time_basis": "local_callback_receive",
                "initial": self.initial,
                "requested_target": self.target,
                "settings": self.settings,
                "record_count": self.total,
                "dropped_records": dropped,
                "records": records,
            }
        )


class SafetyViolation(RuntimeError):
    """Safety failure that latches the current motion job."""

    def __init__(self, reason: str, message: str, details: dict | None = None):
        super().__init__(message)
        self.reason = str(reason)
        self.details = dict(details or {})


class MotionSafety:
    """Latched per-job safety checks over Odin2 odometry and chassis IMU."""

    DEFAULTS = {
        "feedback_timeout_s": 0.5,
        "tilt_threshold_deg": 25.0,
        "tilt_stop_deg": 35.0,
        "tilt_hold_s": 0.15,
        "fall_angular_speed_rad_s": 3.0,
        "speed_factor": 1.5,
        "speed_margin_m_s": 0.15,
        "yaw_margin_rad_s": 0.25,
        "overspeed_hold_s": 0.2,
        "position_jump_slack_m": 0.15,
        "angle_jump_slack_deg": 10.0,
    }

    def __init__(self, speed: float, yaw_speed: float, config: dict | None = None):
        merged = {**self.DEFAULTS, **(config or {})}
        self.config: dict[str, float] = {}
        for key, value in merged.items():
            if key not in self.DEFAULTS or not _is_finite_number(value) or float(value) <= 0.0:
                raise ValueError(f"Invalid motion safety setting: {key}")
            self.config[key] = float(value)
        if self.config["tilt_stop_deg"] < self.config["tilt_threshold_deg"]:
            raise ValueError("tilt_stop_deg must not be below tilt_threshold_deg")
        self.speed_limit = (
            float(speed) * self.config["speed_factor"] + self.config["speed_margin_m_s"]
        )
        self.angular_limit = (
            float(yaw_speed) * self.config["speed_factor"] + self.config["yaw_margin_rad_s"]
        )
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
            return
        start = self.since.setdefault(name, stamp)
        if stamp - start >= duration - 1e-9:
            self._fail(name, f"{name} persisted for {stamp - start:.3f}s")

    def _validate_imu(self, imu: dict | None, now: float) -> tuple[float, float, float, float]:
        timeout = self.config["feedback_timeout_s"]
        if not isinstance(imu, dict) or imu.get("state") == "no_data" or imu.get("stale", True):
            self._fail("imu_stale", "Chassis IMU feedback is missing or stale")
        if "imu_stamp" in imu and _is_finite_number(imu["imu_stamp"]):
            imu_stamp = float(imu["imu_stamp"])
            imu_age = now - imu_stamp
        else:
            age = imu.get("age_sec")
            if not _is_finite_number(age):
                self._fail("imu_stale", "Chassis IMU age is missing or invalid")
            imu_age = float(age)
            imu_stamp = now - imu_age
        if imu_age < -1e-6:
            self._fail("imu_invalid", "Chassis IMU timestamp is in the future")
        if imu_age > timeout:
            self._fail("imu_stale", "Chassis IMU feedback is stale")

        rpy = imu.get("rpy_rad")
        angular = imu.get("angular_velocity_rad_s")
        if (
            not isinstance(rpy, (list, tuple))
            or len(rpy) < 2
            or not _is_finite_number(rpy[0])
            or not _is_finite_number(rpy[1])
        ):
            self._fail("imu_invalid", "Chassis IMU roll/pitch is missing or non-finite")
        if (
            not isinstance(angular, (list, tuple))
            or len(angular) < 3
            or not all(_is_finite_number(v) for v in angular[:3])
        ):
            self._fail("imu_invalid", "Chassis IMU angular velocity is missing or non-finite")
        roll, pitch = float(rpy[0]), float(rpy[1])
        wx, wy, wz = (float(v) for v in angular[:3])
        tilt_deg = math.degrees(max(abs(roll), abs(pitch)))
        omega_norm = math.sqrt(wx * wx + wy * wy + wz * wz)
        return tilt_deg, omega_norm, imu_stamp, imu_age

    def check_attitude(self, imu: dict | None, now: float) -> tuple[float, float]:
        """Validate IMU freshness, tilt, and fall angular speed."""
        tilt_deg, omega_norm, imu_stamp, _ = self._validate_imu(imu, now)
        if tilt_deg >= self.config["tilt_stop_deg"]:
            self._fail("tilt", f"Severe body tilt: {tilt_deg:.1f} degrees")
        if omega_norm >= self.config["fall_angular_speed_rad_s"]:
            self._fail(
                "fall_risk",
                f"Angular speed {omega_norm:.2f} rad/s exceeded fall threshold",
            )
        return tilt_deg, imu_stamp

    def check(self, pose: dict | None, imu: dict | None, now: float) -> None:
        if self.violation is not None:
            raise self.violation
        c = self.config
        required_keys = ("x", "y", "yaw", "speed", "yaw_rate", "angular_speed", "odom_stamp")
        if not isinstance(pose, dict) or any(
            key not in pose or not _is_finite_number(pose[key]) for key in required_keys
        ):
            self._fail("feedback_invalid", "Missing or non-finite odometry feedback")
        odom_stamp = float(pose["odom_stamp"])
        if now - odom_stamp < -1e-6:
            self._fail("feedback_invalid", "Odometry feedback timestamp is in the future")
        if now - odom_stamp > c["feedback_timeout_s"]:
            self._fail("feedback_stale", "Odometry feedback is stale")

        tilt_deg, imu_stamp = self.check_attitude(imu, now)

        previous = self.previous
        if previous is not None:
            if pose.get("odom_generation", 0) != previous.get("odom_generation", 0):
                self._fail("odom_reset", "Odometry reference was reset during motion")
            if pose.get("frame_id", "") != previous.get("frame_id", ""):
                self._fail("odom_reset", "Odometry frame_id changed during motion")

            cur_src = pose.get("source_stamp")
            prev_src = previous.get("source_stamp")
            if _is_finite_number(cur_src) and _is_finite_number(prev_src):
                dt = float(cur_src) - float(prev_src)
            else:
                dt = odom_stamp - float(previous["odom_stamp"])
            if dt < 0.0:
                self._fail("feedback_invalid", "Odometry timestamps moved backwards")

            moved = math.hypot(float(pose["x"]) - float(previous["x"]), float(pose["y"]) - float(previous["y"]))
            if moved > self.speed_limit * dt + c["position_jump_slack_m"]:
                self._fail("position_jump", "Odometry position changed beyond sample-time limit")

            yaw_delta = abs(float(pose["yaw"]) - float(previous["yaw"]))
            yaw_limit = self.angular_limit * dt + math.radians(c["angle_jump_slack_deg"])
            if yaw_delta > yaw_limit:
                self._fail(
                    "attitude_jump",
                    "Odometry heading changed beyond sample-time limit",
                    {
                        "odom_heading_jump": {
                            "previous_unwrapped_yaw_deg": math.degrees(float(previous["yaw"])),
                            "current_unwrapped_yaw_deg": math.degrees(float(pose["yaw"])),
                            "sample_interval_s": dt,
                            "actual_change_deg": math.degrees(yaw_delta),
                            "allowed_change_deg": math.degrees(yaw_limit),
                            "yaw_speed_rad_s": float(pose["yaw_rate"]),
                            "angular_speed_rad_s": float(pose["angular_speed"]),
                        }
                    },
                )

        self.previous = dict(pose)
        self._sustained("tilt", tilt_deg >= c["tilt_threshold_deg"], imu_stamp, c["tilt_hold_s"])
        self._sustained(
            "linear_overspeed",
            float(pose["speed"]) > self.speed_limit,
            odom_stamp,
            c["overspeed_hold_s"],
        )
        self._sustained(
            "angular_overspeed",
            float(pose["angular_speed"]) > self.angular_limit,
            odom_stamp,
            c["overspeed_hold_s"],
        )


class RelativePoseFeedback:
    """Thread-safe cache over Odin2 Odometry with unwrapped heading and reset tracking."""

    def __init__(self, *, clock=time.monotonic, timeout: float = 0.5):
        self._clock = clock
        self._timeout = _positive_finite(timeout, "feedback_timeout_s")
        self._lock = threading.Lock()
        self._odom: dict | None = None
        self._last_yaw: float | None = None
        self._unwrapped = 0.0
        self._frame_id = ""
        self._last_source_stamp: float | None = None
        self._odom_generation = 0

    def _reset_locked(self) -> None:
        self._odom = None
        self._last_yaw = None
        self._unwrapped = 0.0
        self._frame_id = ""
        self._last_source_stamp = None
        self._odom_generation += 1

    def update_odometry(self, msg) -> bool:
        try:
            pose = msg.pose.pose
            twist = msg.twist.twist
            x = float(pose.position.x)
            y = float(pose.position.y)
            z = float(pose.position.z)
            qx = float(pose.orientation.x)
            qy = float(pose.orientation.y)
            qz = float(pose.orientation.z)
            qw = float(pose.orientation.w)
            vx = float(twist.linear.x)
            vy = float(twist.linear.y)
            yaw_rate = float(twist.angular.z)
            if not all(math.isfinite(v) for v in (x, y, z, vx, vy, yaw_rate)):
                raise ValueError("non-finite odometry field")
            raw_yaw = _quaternion_yaw(qx, qy, qz, qw)
            header = getattr(msg, "header", None)
            frame_id = str(getattr(header, "frame_id", ""))
            source_stamp = _ros_stamp_seconds(header)
        except (AttributeError, TypeError, ValueError, OverflowError):
            with self._lock:
                self._reset_locked()
            return False
        return self.update_sample(
            x,
            y,
            raw_yaw,
            vx,
            vy,
            yaw_rate,
            frame_id=frame_id,
            source_stamp=source_stamp,
        )

    def update_sample(
        self,
        x: float,
        y: float,
        raw_yaw: float,
        vx: float,
        vy: float,
        yaw_rate: float,
        *,
        frame_id: str = "",
        source_stamp: float | None = None,
        now: float | None = None,
    ) -> bool:
        values = (x, y, raw_yaw, vx, vy, yaw_rate)
        if not all(_is_finite_number(v) for v in values):
            with self._lock:
                self._reset_locked()
            return False
        if source_stamp is not None and (not _is_finite_number(source_stamp) or float(source_stamp) <= 0.0):
            with self._lock:
                self._reset_locked()
            return False
        x, y, raw_yaw, vx, vy, yaw_rate = (float(v) for v in values)
        src = None if source_stamp is None else float(source_stamp)
        stamp = self._clock() if now is None else float(now)

        with self._lock:
            if self._odom is not None:
                if stamp - self._odom["odom_stamp"] > self._timeout:
                    self._reset_locked()
                elif frame_id != self._frame_id:
                    self._reset_locked()
                elif src is not None and self._last_source_stamp is not None:
                    if src == self._last_source_stamp:
                        # Ignore duplicate samples so cached messages cannot look fresh.
                        return False
                    if src < self._last_source_stamp:
                        self._reset_locked()
                        return False

            if self._last_yaw is None:
                self._unwrapped = raw_yaw
            else:
                self._unwrapped += wrap_angle(raw_yaw - self._last_yaw)
            self._last_yaw = raw_yaw
            self._frame_id = frame_id
            self._last_source_stamp = src
            self._odom = {
                "x": x,
                "y": y,
                "vx": vx,
                "vy": vy,
                "speed": math.hypot(vx, vy),
                "odom_yaw": raw_yaw,
                "yaw": self._unwrapped,
                "raw_yaw": raw_yaw,
                "yaw_rate": yaw_rate,
                "angular_speed": abs(yaw_rate),
                "frame_id": frame_id,
                "source_stamp": src,
                "odom_stamp": stamp,
                "odom_generation": self._odom_generation,
            }
            return True

    def snapshot(self) -> dict:
        with self._lock:
            if self._odom is None:
                raise SafetyViolation("feedback_missing", "Odin2 odometry feedback is required")
            result = dict(self._odom)
        if self._clock() - result["odom_stamp"] > self._timeout:
            raise SafetyViolation("feedback_stale", "Odin2 odometry feedback is stale")
        return result


class RelativeController:
    """Two-phase decoupled controller with dual-criteria settle detection."""

    STOP_SPEED = 0.05
    STOP_YAW_RATE = 0.05
    QUIET_POSITION_M = 0.005
    QUIET_YAW_RAD = math.radians(1.0)

    def __init__(
        self,
        initial: dict,
        target: dict,
        speed: float,
        yaw_speed: float,
        now: float,
        *,
        min_speed: float = 0.2,
        min_yaw_speed: float = 0.3,
        position_tolerance: float = 0.08,
        angle_tolerance: float = math.radians(5.0),
        settle_seconds: float = 0.5,
        stall_timeout_s: float = 10.0,
        brake_lead_m: float = 0.0,
        yaw_brake_lead_rad: float = 0.0,
        max_correction_cycles: int = 3,
    ):
        speed = _positive_finite(speed, "translation_speed")
        yaw_speed = _positive_finite(yaw_speed, "rotation_speed")
        min_speed = _positive_finite(min_speed, "min_translation_speed")
        min_yaw_speed = _positive_finite(min_yaw_speed, "min_rotation_speed")
        if min_speed > speed:
            raise ValueError("min_translation_speed must not exceed translation_speed")
        if min_yaw_speed > yaw_speed:
            raise ValueError("min_rotation_speed must not exceed rotation_speed")
        self.position_tolerance = _positive_finite(position_tolerance, "position_tolerance_m")
        self.angle_tolerance = _positive_finite(angle_tolerance, "angle_tolerance_deg")
        self.settle_seconds = _positive_finite(settle_seconds, "settle_seconds")
        self.stall_timeout_s = _positive_finite(stall_timeout_s, "stall_timeout_s")
        self.brake_lead_m = _nonnegative_finite(brake_lead_m, "brake_lead_m")
        self.yaw_brake_lead_rad = _nonnegative_finite(yaw_brake_lead_rad, "yaw_brake_lead_rad")
        if isinstance(max_correction_cycles, bool) or not isinstance(max_correction_cycles, int) or max_correction_cycles < 0:
            raise ValueError("max_correction_cycles must be a non-negative integer")
        self.max_correction_cycles = max_correction_cycles

        self.initial = dict(initial)
        c = math.cos(initial["odom_yaw"])
        s = math.sin(initial["odom_yaw"])
        x_m = float(target["x_m"])
        y_m = float(target["y_m"])
        yaw_rad = float(target["yaw_rad"])
        self.x = initial["x"] + c * x_m - s * y_m
        self.y = initial["y"] + s * x_m + c * y_m
        self.yaw = initial["yaw"] + yaw_rad
        self.requested_turn = yaw_rad
        self.speed = speed
        self.yaw_speed = yaw_speed
        self.min_speed = min_speed
        self.min_yaw_speed = min_yaw_speed

        has_translation = (x_m != 0.0 or y_m != 0.0)
        self.final_turn_started = not has_translation
        self.phase = "rotate" if (not has_translation and yaw_rad != 0.0) else "translate"
        self.correction_cycles = 0
        self._quiet_pose: dict | None = None
        self._settle_since: float | None = None
        self._pre_braking = False
        self._braking_released = False
        self.best = float("inf")
        self.progress_time = now
        self.error: dict = {}

    def update_error(self, pose: dict) -> tuple[float, float, float, float]:
        """Compute current tracking errors without advancing controller state."""
        ex = self.x - pose["x"]
        ey = self.y - pose["y"]
        heading_target = self.yaw if self.final_turn_started else self.initial["yaw"]
        ea = wrap_angle(heading_target - pose["yaw"])
        # Preserve requested direction around half-turns despite minor noise.
        if (
            abs(abs(self.requested_turn) - math.pi) < 1e-9
            and abs(abs(ea) - math.pi) <= self.angle_tolerance
            and ea * self.requested_turn < 0.0
        ):
            ea = math.copysign(2.0 * math.pi - abs(ea), self.requested_turn)
        distance = math.hypot(ex, ey)
        self.error = {
            "position_error_m": distance,
            "angle_error_deg": math.degrees(wrap_angle(self.yaw - pose["yaw"])),
            "heading_error_deg": math.degrees(ea),
            "phase": self.phase,
            "correction_cycles": self.correction_cycles,
        }
        return ex, ey, ea, distance

    def _transition(self, phase: str, now: float) -> None:
        self.phase = phase
        self.error["phase"] = phase
        self._quiet_pose = None
        self._settle_since = None
        self._pre_braking = False
        self._braking_released = False
        self.best = float("inf")
        self.progress_time = now

    def _progress(self, score: float, now: float, stalled_message: str | None = None) -> None:
        if score < self.best - 0.005:
            self.best = score
            self.progress_time = now
        if now - self.progress_time > self.stall_timeout_s:
            raise RuntimeError(stalled_message or f"No progress in {self.phase} phase")

    def _settled(self, pose: dict) -> bool:
        """Require both low reported twist and a quiet odometry pose window."""
        if pose["speed"] > self.STOP_SPEED or pose["angular_speed"] > self.STOP_YAW_RATE:
            self._quiet_pose = None
            self._settle_since = None
            return False
        if (
            self._quiet_pose is None
            or math.hypot(
                pose["x"] - self._quiet_pose["x"],
                pose["y"] - self._quiet_pose["y"],
            )
            > self.QUIET_POSITION_M
            or abs(pose["yaw"] - self._quiet_pose["yaw"]) > self.QUIET_YAW_RAD
        ):
            self._quiet_pose = dict(pose)
            self._settle_since = pose["odom_stamp"]
            return False
        return pose["odom_stamp"] - self._settle_since >= self.settle_seconds - 1e-9

    def _translation_command(self, ex: float, ey: float, pose: dict) -> tuple[float, float, float]:
        heading = self.initial["odom_yaw"] + (pose["yaw"] - self.initial["yaw"])
        c, s = math.cos(heading), math.sin(heading)
        errors = (c * ex + s * ey, -s * ex + c * ey)
        deadband = self.position_tolerance / math.sqrt(2.0)
        active = [i for i in (0, 1) if abs(errors[i]) > deadband]
        if len(active) == 2 and self.speed < math.sqrt(2.0) * self.min_speed:
            active = [max(active, key=lambda i: abs(errors[i]))]
        magnitudes = [max(self.min_speed, 0.8 * abs(errors[i])) for i in active]
        base = len(active) * (self.min_speed ** 2)
        extra = sum(value ** 2 - self.min_speed ** 2 for value in magnitudes)
        scale = min(1.0, max(0.0, self.speed ** 2 - base) / extra) if extra > 0.0 else 1.0
        velocity = [0.0, 0.0]
        for i, value in zip(active, magnitudes):
            bounded = math.sqrt(self.min_speed ** 2 + scale * (value ** 2 - self.min_speed ** 2))
            velocity[i] = math.copysign(bounded, errors[i])
        return (velocity[0], velocity[1], 0.0)

    def step(self, pose: dict, now: float) -> tuple[tuple[float, float, float], bool]:
        ex, ey, ea, distance = self.update_error(pose)

        if self.phase == "rotate":
            settling_error = None
            if abs(ea) <= self.angle_tolerance:
                settling_error = (
                    "Rotation settling timed out: angle within tolerance, "
                    f"speed={pose['speed']:.3f} m/s, "
                    f"angular_speed={pose['angular_speed']:.3f} rad/s"
                )
            self._progress(0.2 * abs(ea), now, settling_error)
            if abs(ea) <= self.angle_tolerance:
                if self._settled(pose):
                    if distance <= self.position_tolerance:
                        return (0.0, 0.0, 0.0), True
                    self.correction_cycles += 1
                    if self.correction_cycles > self.max_correction_cycles:
                        raise RuntimeError(
                            "Position drift after rotation exceeded correction limit"
                        )
                    self._transition("translate", now)
                return (0.0, 0.0, 0.0), False

            if (
                not self._pre_braking
                and self.yaw_brake_lead_rad > 0.0
                and not self._braking_released
                and abs(ea) <= self.angle_tolerance + self.yaw_brake_lead_rad
            ):
                self._pre_braking = True
            if self._pre_braking:
                if self._settled(pose):
                    self._pre_braking = False
                    self._braking_released = True
                    self._quiet_pose = None
                    self._settle_since = None
                else:
                    return (0.0, 0.0, 0.0), False

            self._quiet_pose = None
            self._settle_since = None
            rotation = math.copysign(
                min(self.yaw_speed, max(self.min_yaw_speed, 1.2 * abs(ea))),
                ea,
            )
            return (0.0, 0.0, rotation), False

        # Translate phase: never issue yaw_rate simultaneously.
        self._progress(distance, now)
        if distance <= self.position_tolerance:
            if self._settled(pose):
                if not self.final_turn_started and (
                    abs(ea) > self.angle_tolerance or abs(self.requested_turn) > 1e-9
                ):
                    self.final_turn_started = True
                    self._transition("rotate", now)
                    return (0.0, 0.0, 0.0), False
                if abs(wrap_angle(self.yaw - pose["yaw"])) > self.angle_tolerance:
                    self.final_turn_started = True
                    self._transition("rotate", now)
                    return (0.0, 0.0, 0.0), False
                return (0.0, 0.0, 0.0), True
            return (0.0, 0.0, 0.0), False

        if (
            not self._pre_braking
            and self.brake_lead_m > 0.0
            and not self._braking_released
            and distance <= self.position_tolerance + self.brake_lead_m
        ):
            self._pre_braking = True
        if self._pre_braking:
            if self._settled(pose):
                self._pre_braking = False
                self._braking_released = True
                self._quiet_pose = None
                self._settle_since = None
            else:
                return (0.0, 0.0, 0.0), False

        self._quiet_pose = None
        self._settle_since = None
        return self._translation_command(ex, ey, pose), False


def _default_acp_notify(action_id: str, status: str, result: dict, tool: str) -> bool:
    from device import _t800_acp_notify

    return _t800_acp_notify(action_id, status, result, tool)


class LocoRelativeMovePlugin:
    """EngineAI T800 closed-loop relative translation and rotation card."""

    PREFIX = "loco_relative_move"
    IS_BASE_LOCOMOTION = True
    TIMEOUT = 300
    HANDOFF_TIMEOUT = 4.0
    MIN_ANGLE_DEG = 5.0
    MAX_ANGLE_DEG = 180.0
    STOP_CONFIRM_TIMEOUT_S = 3.0

    def __init__(
        self,
        config: dict,
        namespace: str,
        ros2,
        state,
        *,
        clock=time.monotonic,
        acp_notify=None,
    ):
        self._config = config
        self._namespace = namespace
        self._state = state
        self._clock = clock
        self._acp_notify = acp_notify or _default_acp_notify
        plugin_cfg = config.get("plugins", {}).get(self.PREFIX, {})
        control_cfg = config.get("control", {})

        self._max_vx = _positive_finite(control_cfg.get("max_vx", 2.0), "control.max_vx")
        self._max_vy = _positive_finite(control_cfg.get("max_vy", 1.0), "control.max_vy")
        self._max_vyaw = _positive_finite(control_cfg.get("max_vyaw", 2.0), "control.max_vyaw")

        self.speed = _positive_finite(plugin_cfg.get("translation_speed", 0.3), "translation_speed")
        self.min_speed = _positive_finite(
            plugin_cfg.get("min_translation_speed", 0.2), "min_translation_speed"
        )
        self.yaw_speed = _positive_finite(plugin_cfg.get("rotation_speed", 0.5), "rotation_speed")
        self.min_yaw_speed = _positive_finite(
            plugin_cfg.get("min_rotation_speed", 0.3), "min_rotation_speed"
        )
        if self.speed > min(self._max_vx, self._max_vy):
            raise ValueError(
                "translation_speed must not exceed min(control.max_vx, control.max_vy)"
            )
        if self.min_speed > self.speed:
            raise ValueError("min_translation_speed must not exceed translation_speed")
        if self.yaw_speed > self._max_vyaw:
            raise ValueError("rotation_speed must not exceed control.max_vyaw")
        if self.min_yaw_speed > self.yaw_speed:
            raise ValueError("min_rotation_speed must not exceed rotation_speed")

        self.min_distance_m = _positive_finite(
            plugin_cfg.get("min_distance_m", 0.3), "min_distance_m"
        )
        self.max_distance_m = _positive_finite(
            plugin_cfg.get("max_distance_m", 5.0), "max_distance_m"
        )
        if self.min_distance_m > self.max_distance_m:
            raise ValueError("min_distance_m must not exceed max_distance_m")

        self.control_rate_hz = _positive_finite(
            plugin_cfg.get("control_rate_hz", 20.0), "control_rate_hz"
        )
        self._control_period = 1.0 / self.control_rate_hz
        self._velocity_rate_hz = _positive_finite(
            control_cfg.get("velocity_rate_hz", 100.0), "control.velocity_rate_hz"
        )
        self._command_lease_sec = max(0.35, 4.0 * self._control_period)
        self.max_motion_seconds = _positive_finite(
            plugin_cfg.get("max_motion_seconds", 120.0), "max_motion_seconds"
        )
        self.position_tolerance_m = _positive_finite(
            plugin_cfg.get("position_tolerance_m", 0.08), "position_tolerance_m"
        )
        self.angle_tolerance_deg = _positive_finite(
            plugin_cfg.get("angle_tolerance_deg", 5.0), "angle_tolerance_deg"
        )
        self.settle_seconds = _positive_finite(
            plugin_cfg.get("settle_seconds", 0.5), "settle_seconds"
        )
        self.stall_timeout_s = _positive_finite(
            plugin_cfg.get("stall_timeout_s", 10.0), "stall_timeout_s"
        )
        self.brake_lead_m = _nonnegative_finite(
            plugin_cfg.get("brake_lead_m", 0.0), "brake_lead_m"
        )
        self.yaw_brake_lead_deg = _nonnegative_finite(
            plugin_cfg.get("yaw_brake_lead_deg", 0.0), "yaw_brake_lead_deg"
        )
        self.diagnostics_dir = Path(
            plugin_cfg.get("diagnostics_dir", "/tmp/t800-relative-motion")
        )

        safety_defaults = {}
        if "fall_angular_speed_rad_s" in control_cfg:
            safety_defaults["fall_angular_speed_rad_s"] = control_cfg["fall_angular_speed_rad_s"]
        self.safety_config = {**safety_defaults, **dict(plugin_cfg.get("safety", {}))}
        validated_safety = MotionSafety(self.speed, self.yaw_speed, self.safety_config)
        self._feedback = RelativePoseFeedback(
            clock=self._clock,
            timeout=validated_safety.config["feedback_timeout_s"],
        )

        self._node = None
        if ros2 is not None:
            from rclpy.node import Node

            self._node = Node("t800_loco_relative_move", context=ros2.ctx_robot)
            ros2.executor_robot.add_node(self._node)
        self._publisher = None
        self._message_type = None
        self._stream = RepeatingCommand(
            self._publish_payload,
            self._publish_zero,
            rate_hz=self._velocity_rate_hz,
            clock=self._clock,
        )
        self._interrupt_group = None
        self.admission_lock = threading.RLock()
        self._command_lock = threading.RLock()
        self._active: dict | None = None
        self._faulted = False
        self._closed = False
        self._last_result: dict | None = None

    def set_interrupt_group(self, group) -> None:
        self._interrupt_group = group

    def get_tool(self) -> dict:
        schema = action_schema(
            {
                "move": (
                    ["x_m", "y_m", "yaw_deg"],
                    "先平移至相对目标并停稳，再原地旋转到目标航向；旋转漂移超差自动回修。不含避障。",
                ),
                "stop_move": ([], "立即取消当前相对移动并确认停稳"),
                "status": ([], "查询当前执行状态、里程计/IMU 健康与最近结果"),
                "start": ([], "启用卡片"),
                "stop": ([], "停用卡片并取消当前任务"),
                "info": ([], "查询卡片配置与状态"),
            },
            {
                "x_m": {
                    "type": "number",
                    "title": "X (m)",
                    "default": 0.0,
                    "minimum": -self.max_distance_m,
                    "maximum": self.max_distance_m,
                    "description": "起步机身系前后目标位移（米，正=前，负=后）",
                },
                "y_m": {
                    "type": "number",
                    "title": "Y (m, +left / -right)",
                    "default": 0.0,
                    "minimum": -self.max_distance_m,
                    "maximum": self.max_distance_m,
                    "description": "起步机身系左右目标位移（米，正=左，负=右）",
                },
                "yaw_deg": {
                    "type": "number",
                    "title": "Yaw (°)",
                    "default": 0.0,
                    "minimum": -self.MAX_ANGLE_DEG,
                    "maximum": self.MAX_ANGLE_DEG,
                    "description": "最终相对航向变化（度，正=左转，负=右转；0 表示保持初始朝向）",
                },
            },
            "闭环相对位移与转向动作",
            completion=(["move"], self.TIMEOUT),
        )
        schema["x-resource"] = "base"
        schema["x-hooks"] = {"on_interrupt_motion": {"action": "stop_move"}}
        return {
            "name": self.PREFIX,
            "type": "actuator",
            "multiInstance": False,
            "description": (
                "T800 闭环相对位移与原地转向卡片：仅基于 Odin2 里程计、机身 IMU 与运控状态闭环控制。"
                "先平移停稳再旋转，绝不同时下发平移与转向；旋转引起位置漂移时自动回修。"
                "需处于行走模式且仅限空旷平地使用（不含避障）。默认速度/死区与刹车提前量为待实机校准的保守估值。"
            ),
            "inputSchema": schema,
        }

    def start(self) -> None:
        if self._node is None:
            return
        from device import _BEST_EFFORT, _RELIABLE
        from interface_protocol.msg import BodyVelCmd
        from nav_msgs.msg import Odometry
        from rclpy.callback_groups import MutuallyExclusiveCallbackGroup

        topics = self._config.get("topics", {})
        odom_topic = str(topics.get("odometry", "")).strip()
        if not odom_topic:
            raise ValueError(
                "topics.odometry must be configured when loco_relative_move is enabled"
            )
        body_topic = str(topics.get("body_velocity", "")).strip()
        if not body_topic:
            raise ValueError(
                "topics.body_velocity must be configured when loco_relative_move is enabled"
            )
        self._message_type = BodyVelCmd
        self._publisher = self._node.create_publisher(BodyVelCmd, body_topic, _RELIABLE)
        self._node.create_subscription(
            Odometry,
            odom_topic,
            self._feedback.update_odometry,
            _BEST_EFFORT,
            callback_group=MutuallyExclusiveCallbackGroup(),
        )

    def stop(self) -> None:
        with self.admission_lock:
            with self._command_lock:
                self._closed = True
                job = self._active
            self.halt()
            if job is not None:
                worker = job.get("worker")
                if worker is not None and worker is not threading.current_thread():
                    worker.join(12.0)

    def motion_active(self) -> bool:
        with self._command_lock:
            return (
                self._active is not None
                or self._stream.snapshot().active
                or self._faulted
            )

    def plan(self, args: dict) -> dict:
        def read_number(key: str) -> float:
            raw = args.get(key, 0.0)
            if raw is None:
                raw = 0.0
            if not _is_finite_number(raw):
                raise ValueError(f"{key} must be a finite number")
            return float(raw)

        x_m = read_number("x_m")
        y_m = read_number("y_m")
        yaw_deg = read_number("yaw_deg")
        distance = math.hypot(x_m, y_m)
        if distance > 0.0 and not (self.min_distance_m <= distance <= self.max_distance_m):
            raise ValueError(
                f"displacement distance {distance:.3f} m must be 0 or within "
                f"[{self.min_distance_m:g}, {self.max_distance_m:g}] m"
            )
        if yaw_deg != 0.0 and not (self.MIN_ANGLE_DEG <= abs(yaw_deg) <= self.MAX_ANGLE_DEG):
            raise ValueError(
                f"yaw_deg {yaw_deg:g} must be 0 or have absolute value within "
                f"[{self.MIN_ANGLE_DEG:g}, {self.MAX_ANGLE_DEG:g}] deg"
            )
        return {
            "x_m": x_m,
            "y_m": y_m,
            "yaw_deg": yaw_deg,
            "yaw_rad": math.radians(yaw_deg),
        }

    def dispatch(self, action: str, args: dict) -> dict | None:
        if action == "start":
            with self._command_lock:
                if self._closed:
                    return {"error": f"{self.PREFIX} is shut down"}
                return {"state": "ready"}
        if action == "stop":
            self.halt()
            return {"state": "idle"}
        if action in ("status", "info", self.PREFIX):
            return self._status()
        if action == "stop_move":
            if self._interrupt_group is not None:
                group_result = self._interrupt_group.interrupt()
                result = dict(
                    group_result["outputs"].get(self.PREFIX)
                    or {"state": group_result["state"]}
                )
                result["interrupted_outputs"] = group_result["outputs"]
                return result
            return self.halt()
        if action != "move":
            return None

        try:
            target = self.plan(args)
        except (ValueError, TypeError, OverflowError) as exc:
            return {"error": str(exc), "code": "INVALID_ARGUMENT"}

        if target["x_m"] == 0.0 and target["y_m"] == 0.0 and target["yaw_deg"] == 0.0:
            return {"ret": 0, "state": "idle", "noop": True}

        with self.admission_lock:
            with self._command_lock:
                if self._closed:
                    return {"error": f"{self.PREFIX} is shut down"}
                if self._faulted:
                    return {
                        "error": "Previous stop or safety fault was not cleared; retry stop_move first"
                    }
                if self._active is not None:
                    return {"error": f"{self.PREFIX} is already running"}
                try:
                    admission = self._check_admission()
                    initial = self._feedback.snapshot()
                    imu = self._read_imu()
                    safety = MotionSafety(self.speed, self.yaw_speed, self.safety_config)
                    safety.check(initial, imu, self._clock())
                except SafetyViolation as exc:
                    return {"error": str(exc), "safety_reason": exc.reason, **exc.details}
                except Exception as exc:
                    return {"error": str(exc)}

                action_id = f"t800_{self.PREFIX}_{uuid4().hex[:12]}"
                job = {
                    "id": action_id,
                    "cancel": threading.Event(),
                    "motion_done": threading.Event(),
                    "stop_confirmed": False,
                    "deadline": self._clock() + self.max_motion_seconds,
                    "initial": initial,
                    "safety": safety,
                    "admission": admission,
                    "started_monotonic": self._clock(),
                }
                self._active = job
                worker = threading.Thread(
                    target=self._run,
                    args=(job, target),
                    daemon=True,
                    name="t800-loco-relative-move",
                )
                job["worker"] = worker
                try:
                    worker.start()
                except Exception:
                    self._active = None
                    raise
        return {
            "ret": 0,
            "state": "moving",
            "action_id": action_id,
            "target": target,
            "control": "closed_loop",
        }

    def halt(self) -> dict:
        """Cancel any active relative move and fail closed if stopping is unconfirmed."""
        with self.admission_lock:
            with self._command_lock:
                job = self._active
                stream_active = self._stream.snapshot().active
                was_faulted = self._faulted
                if job is not None:
                    job["cancel"].set()
                stop_result = self._send_stop()
                # When idle, healthy, and not streaming (e.g. a sibling card triggered
                # MotionInterruptGroup.interrupt), avoid falsely latching faulted if Odin2
                # odometry happens to be offline.
                if job is None and not was_faulted and not stream_active:
                    if stop_result["ret"] != 0:
                        self._faulted = True
                        return {
                            **stop_result,
                            "state": "stop_failed",
                            "was_active": False,
                            "stop_confirmed_by_feedback": False,
                        }
                    return {
                        "ret": 0,
                        "state": "stopped",
                        "was_active": False,
                        "stop_confirmed_by_feedback": None,
                    }

            if job is not None:
                # Never wait under _command_lock: the worker acquires it to publish
                # its terminal state and stop confirmation.
                finished = job["motion_done"].wait(self.HANDOFF_TIMEOUT)
                with self._command_lock:
                    stopped = bool(finished and job["stop_confirmed"] and not self._faulted)
                    if not stopped:
                        self._faulted = True
                    return {
                        "ret": 0 if stopped else None,
                        "state": "idle" if stopped else "stop_failed",
                        "was_active": True,
                        "stop_confirmed_by_feedback": bool(finished and job["stop_confirmed"]),
                        "error": (
                            None
                            if stopped
                            else "Cancelled motion did not release the base with a confirmed stop"
                        ),
                    }

            stopped = stop_result["ret"] == 0 and self._confirm_stop()
            if stopped:
                try:
                    now = self._clock()
                    pose = self._feedback.snapshot()
                    imu = self._read_imu()
                    safety = MotionSafety(self.speed, self.yaw_speed, self.safety_config)
                    safety.check(pose, imu, now)
                except Exception:
                    stopped = False
            with self._command_lock:
                self._faulted = not stopped
            return {
                "ret": 0 if stopped else None,
                "state": "idle" if stopped else "stop_failed",
                "was_active": stream_active,
                "stop_confirmed_by_feedback": stopped,
                "error": (
                    None
                    if stopped
                    else "Stop could not be confirmed from fresh odometry and IMU feedback"
                ),
            }

    def _status(self) -> dict:
        with self._command_lock:
            job = self._active
            faulted = self._faulted
            last_result = dict(self._last_result) if self._last_result is not None else None
        try:
            pose = self._feedback.snapshot()
            odom_status = {
                "available": True,
                "frame_id": pose["frame_id"],
                "x": round(pose["x"], 4),
                "y": round(pose["y"], 4),
                "yaw_deg": round(math.degrees(pose["raw_yaw"]), 2),
                "speed_m_s": round(pose["speed"], 4),
                "angular_speed_rad_s": round(pose["angular_speed"], 4),
                "age_sec": round(max(0.0, self._clock() - pose["odom_stamp"]), 3),
            }
        except SafetyViolation as exc:
            odom_status = {"available": False, "reason": exc.reason, "error": str(exc)}
        try:
            motion = self._check_admission()
            motion_status = {"ready": True, "current_motion_task": motion["current_motion_task"]}
        except SafetyViolation as exc:
            motion_status = {"ready": False, "reason": exc.reason, "error": str(exc)}
        imu = self._read_imu()
        imu_status = {
            "available": bool(isinstance(imu, dict) and not imu.get("stale", True)),
            "stale": bool(not isinstance(imu, dict) or imu.get("stale", True)),
            "age_sec": imu.get("age_sec") if isinstance(imu, dict) else None,
        }
        state = "moving" if job is not None else ("faulted" if faulted else "idle")
        return {
            "state": state,
            "active_action_id": job["id"] if job is not None else None,
            "faulted": faulted,
            "odometry": odom_status,
            "motion": motion_status,
            "imu": imu_status,
            "last_result": last_result,
            "config": {
                "translation_speed": self.speed,
                "min_translation_speed": self.min_speed,
                "rotation_speed": self.yaw_speed,
                "min_rotation_speed": self.min_yaw_speed,
                "min_distance_m": self.min_distance_m,
                "max_distance_m": self.max_distance_m,
                "position_tolerance_m": self.position_tolerance_m,
                "angle_tolerance_deg": self.angle_tolerance_deg,
                "settle_seconds": self.settle_seconds,
                "brake_lead_m": self.brake_lead_m,
                "yaw_brake_lead_deg": self.yaw_brake_lead_deg,
                "control_rate_hz": self.control_rate_hz,
            },
        }

    def _read_imu(self) -> dict | None:
        if self._state is None:
            return None
        return self._state.dispatch("imu", {})

    def _check_admission(self) -> dict:
        try:
            snap = self._state.dispatch("motion_state", {}) if self._state is not None else None
        except Exception as exc:
            raise SafetyViolation(
                "locomotion_not_ready", f"Could not read motion_state: {exc}"
            ) from exc
        if not isinstance(snap, dict) or snap.get("stale", True):
            raise SafetyViolation(
                "locomotion_not_ready",
                "Fresh motion_state feedback is required before relative movement",
                {"motion_state": snap},
            )
        task = snap.get("current_motion_task")
        if task not in WALK_MOTION_STATES:
            raise SafetyViolation(
                "locomotion_not_ready",
                f"Relative movement requires motion state in {WALK_MOTION_STATES} "
                f"(current: {task or 'unknown'})",
                {"current_motion_task": task},
            )
        return {"admitted": True, "current_motion_task": task}

    def _publish_payload(self, payload: dict) -> None:
        if self._publisher is None or self._message_type is None:
            return
        msg = self._message_type()
        if self._node is not None:
            msg.header.stamp = self._node.get_clock().now().to_msg()
        msg.header.frame_id = "body"
        msg.linear_velocity = [
            _clamp(float(payload["vx"]), self._max_vx),
            _clamp(float(payload["vy"]), self._max_vy),
        ]
        msg.yaw_velocity = _clamp(float(payload["vyaw"]), self._max_vyaw)
        self._publisher.publish(msg)

    def _publish_zero(self) -> None:
        if self._publisher is not None and self._message_type is not None:
            self._publish_payload({"vx": 0.0, "vy": 0.0, "vyaw": 0.0})

    def _send_stop(self) -> dict:
        try:
            self._stream.stop()
            self._publish_zero()
            return {"ret": 0, "error": None}
        except Exception as exc:
            return {"ret": None, "error": f"stop publish failed: {exc}"}

    def _confirm_stop(self) -> bool:
        deadline = self._clock() + self.STOP_CONFIRM_TIMEOUT_S
        quiet_pose: dict | None = None
        stable_since: float | None = None
        while self._clock() < deadline:
            if self._send_stop()["ret"] != 0:
                return False
            try:
                pose = self._feedback.snapshot()
            except Exception:
                return False
            if (
                pose["speed"] <= RelativeController.STOP_SPEED
                and pose["angular_speed"] <= RelativeController.STOP_YAW_RATE
            ):
                if (
                    quiet_pose is None
                    or math.hypot(pose["x"] - quiet_pose["x"], pose["y"] - quiet_pose["y"])
                    > RelativeController.QUIET_POSITION_M
                    or abs(pose["yaw"] - quiet_pose["yaw"]) > RelativeController.QUIET_YAW_RAD
                ):
                    quiet_pose = dict(pose)
                    stable_since = pose["odom_stamp"]
                if pose["odom_stamp"] - stable_since >= self.settle_seconds - 1e-9:
                    return True
            else:
                quiet_pose = None
                stable_since = None
            time.sleep(0.05)
        return False

    def _save_diagnostics(self, action_id: str, status: str, result: dict) -> dict:
        """Persist full diagnostics locally while capping ACP payload below 560 bytes."""
        if status != "error" and not result.get("error"):
            result = {k: v for k, v in result.items() if k != "motion_trace"}
        payload = json.dumps(
            {"action_id": action_id, "status": status, "result": result},
            ensure_ascii=True,
            allow_nan=False,
        )
        summary = {
            key: result[key]
            for key in ("safety_reason", "stop_confirmed_by_feedback")
            if key in result
        }
        if "error" in result:
            summary["error"] = str(result["error"])[:120]
        for key in ("position_error_m", "angle_error_deg", "phase"):
            if key in result:
                value = result[key]
                summary[key] = round(value, 4) if isinstance(value, float) else value
        temporary: Path | None = None
        try:
            self.diagnostics_dir.mkdir(parents=True, exist_ok=True)
            destination = self.diagnostics_dir / f"{action_id}.json"
            temporary = destination.with_suffix(f".{uuid4().hex}.tmp")
            with temporary.open("x", encoding="utf-8") as stream:
                stream.write(payload)
                stream.flush()
                os.fsync(stream.fileno())
            os.replace(temporary, destination)
            summary["diagnostics_file"] = str(destination)
            if len(json.dumps(summary, ensure_ascii=True)) > 560:
                summary = {"diagnostics_file": str(destination)}
            if len(json.dumps(summary, ensure_ascii=True)) > 560:
                summary = {
                    "diagnostics": "See container log for file path",
                    "action_id": action_id,
                }
            if status == "error" or result.get("error"):
                print(
                    f"[loco_relative_move] action_id={action_id} status={status} "
                    f"error={summary.get('error')} diagnostics_file={destination}",
                    flush=True,
                )
        except Exception as exc:
            if temporary is not None:
                try:
                    temporary.unlink(missing_ok=True)
                except OSError:
                    pass
            chunks = [payload[i : i + 700] for i in range(0, len(payload), 700)]
            print(
                f"[loco_relative_move] action_id={action_id} "
                f"diagnostics_write_failed={str(exc)[:160]} chunks={len(chunks)}",
                flush=True,
            )
            for index, chunk in enumerate(chunks):
                print(
                    f"[loco_relative_move_data] {action_id} {index + 1}/{len(chunks)} {chunk}",
                    flush=True,
                )
            summary["diagnostics_error"] = "File write failed; data logged"
        return summary

    def _run(self, job: dict, target: dict) -> None:
        status = "error"
        result: dict = {}
        controller = RelativeController(
            job["initial"],
            target,
            self.speed,
            self.yaw_speed,
            self._clock(),
            min_speed=self.min_speed,
            min_yaw_speed=self.min_yaw_speed,
            position_tolerance=self.position_tolerance_m,
            angle_tolerance=math.radians(self.angle_tolerance_deg),
            settle_seconds=self.settle_seconds,
            stall_timeout_s=self.stall_timeout_s,
            brake_lead_m=self.brake_lead_m,
            yaw_brake_lead_rad=math.radians(self.yaw_brake_lead_deg),
        )
        trace = MotionTrace(
            job["initial"],
            target,
            {
                "translation_speed": self.speed,
                "min_translation_speed": self.min_speed,
                "rotation_speed": self.yaw_speed,
                "min_rotation_speed": self.min_yaw_speed,
                "position_tolerance_m": self.position_tolerance_m,
                "angle_tolerance_deg": self.angle_tolerance_deg,
                "settle_seconds": self.settle_seconds,
                "brake_lead_m": self.brake_lead_m,
                "yaw_brake_lead_deg": self.yaw_brake_lead_deg,
                "control_rate_hz": self.control_rate_hz,
                "safety": dict(job["safety"].config),
            },
        )
        trace.add(
            "start",
            absolute_target={"x": controller.x, "y": controller.y, "yaw": controller.yaw},
            admission=job["admission"],
        )
        last_velocity = (0.0, 0.0, 0.0)
        try:
            while True:
                if job["cancel"].is_set():
                    break
                now = self._clock()
                if now >= job["deadline"]:
                    raise TimeoutError("Relative movement deadline expired")
                admission = self._check_admission()
                pose = self._feedback.snapshot()
                imu = self._read_imu()
                if all(_is_finite_number(pose.get(k)) for k in ("x", "y", "yaw")):
                    controller.update_error(pose)
                job["safety"].check(pose, imu, now)
                velocity, done = controller.step(pose, now)
                trace.add(
                    "control",
                    phase=controller.phase,
                    admission=admission["current_motion_task"],
                    pose={
                        "x": pose["x"],
                        "y": pose["y"],
                        "yaw": pose["yaw"],
                        "speed": pose["speed"],
                        "angular_speed": pose["angular_speed"],
                    },
                    command=list(velocity),
                    error=dict(controller.error),
                    done=done,
                )
                with self._command_lock:
                    if job["cancel"].is_set():
                        break
                    if velocity == (0.0, 0.0, 0.0):
                        stop_result = self._send_stop()
                        if stop_result["ret"] != 0:
                            raise RuntimeError(stop_result["error"] or "Velocity stop failed")
                    else:
                        self._stream.retarget(
                            {
                                "vx": _clamp(velocity[0], self._max_vx),
                                "vy": _clamp(velocity[1], self._max_vy),
                                "vyaw": _clamp(velocity[2], self._max_vyaw),
                            },
                            self._command_lease_sec,
                        )
                    last_velocity = velocity
                if done:
                    status = "completed"
                    break
                job["cancel"].wait(self._control_period)
            if job["cancel"].is_set() and status != "completed":
                status = "cancelled"
        except Exception as exc:
            trace.add("exception", error=str(exc), exception_type=type(exc).__name__)
            result["error"] = str(exc)
            job["cancel"].set()
            if isinstance(exc, SafetyViolation):
                result["safety_reason"] = exc.reason
                result.update(exc.details)
                if "odom_heading_jump" in result:
                    result["odom_heading_jump"]["commanded_vyaw_rad_s"] = last_velocity[2]
        finally:
            stop_result = self._send_stop()
            if stop_result["ret"] != 0:
                stopped = False
                status = "error"
                result.setdefault("error", stop_result["error"] or "Stop publish failed")
            elif status == "completed":
                stopped = True
            else:
                stopped = self._confirm_stop()
                if not stopped:
                    status = "error"
                    result.setdefault(
                        "error", "Stop could not be confirmed from fresh odometry feedback"
                    )
            result.update(controller.error)
            result["stop_confirmed_by_feedback"] = stopped
            result["target"] = {"x": controller.x, "y": controller.y, "yaw": controller.yaw}
            trace.add(
                "terminal",
                status=status,
                stop_confirmed_by_feedback=stopped,
                error=result.get("error"),
            )
            if status == "error" or result.get("error"):
                result["motion_trace"] = trace.export(full=True)
            with self._command_lock:
                self._faulted = (not stopped) or ("safety_reason" in result)
                self._last_result = {
                    "action_id": job["id"],
                    "status": status,
                    "stop_confirmed_by_feedback": stopped,
                    **controller.error,
                    **({"safety_reason": result["safety_reason"]} if "safety_reason" in result else {}),
                    **({"error": result["error"]} if "error" in result else {}),
                }
                job["stop_confirmed"] = stopped
                if self._active is job:
                    self._active = None
                job["motion_done"].set()
            summary = self._save_diagnostics(job["id"], status, result)
            elapsed = self._clock() - job["started_monotonic"]
            if elapsed < 0.05:
                time.sleep(0.05 - elapsed)
            self._acp_notify(job["id"], status, summary, self.PREFIX)
