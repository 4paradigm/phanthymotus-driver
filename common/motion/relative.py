"""Shared pure-math relative-motion safety and differential-drive controller core.

ROS-free and hardware-independent so driver bundles can share one latched
safety chain and `align -> translate -> rotate` controller instead of forking
copies that drift over time.
"""

from __future__ import annotations

import math


def wrap(angle: float) -> float:
    """Normalize an angle in radians to (-pi, pi]."""
    return math.atan2(math.sin(angle), math.cos(angle))


def clamp(value: float, low: float, high: float) -> float:
    return low if value < low else high if value > high else value


def finite_number(value, name: str) -> float:
    if isinstance(value, bool) or not isinstance(value, (int, float)):
        raise ValueError(f"{name} must be a number")
    result = float(value)
    if not math.isfinite(result):
        raise ValueError(f"{name} must be finite")
    return result


def coerce_number(value, name: str) -> float:
    """Parse a finite numeric input (including numeric strings from Canvas UI)."""
    if isinstance(value, bool):
        raise ValueError(f"{name} must be a number")
    try:
        result = float(value)
    except (TypeError, ValueError):
        raise ValueError(f"{name} must be a number") from None
    if not math.isfinite(result):
        raise ValueError(f"{name} must be finite")
    return result


def quat_to_rpy(qx: float, qy: float, qz: float, qw: float) -> tuple[float, float, float]:
    """Convert quaternion (x, y, z, w) to (roll, pitch, yaw) in radians."""
    vals = (
        finite_number(qx, "qx"),
        finite_number(qy, "qy"),
        finite_number(qz, "qz"),
        finite_number(qw, "qw"),
    )
    norm = math.hypot(*vals)
    if not 0.8 <= norm <= 1.2:
        raise ValueError(f"Quaternion norm {norm:.3f} outside valid range [0.8, 1.2]")
    x, y, z, w = (v / norm for v in vals)
    sinr_cosp = 2.0 * (w * x + y * z)
    cosr_cosp = 1.0 - 2.0 * (x * x + y * y)
    roll = math.atan2(sinr_cosp, cosr_cosp)

    sinp = clamp(2.0 * (w * y - z * x), -1.0, 1.0)
    pitch = math.asin(sinp)

    siny_cosp = 2.0 * (w * z + x * y)
    cosy_cosp = 1.0 - 2.0 * (y * y + z * z)
    yaw = math.atan2(siny_cosp, cosy_cosp)
    return roll, pitch, yaw


class SafetyViolation(RuntimeError):
    def __init__(self, reason: str, message: str, details: dict | None = None):
        super().__init__(message)
        self.reason = reason
        self.details = details or {}


class MotionSafety:
    """Latched per-job checks; persistence uses distinct sensor sample timestamps."""

    # Canonical defaults aligned with unitree/g1/relative_feedback.py.
    DEFAULTS = dict(
        feedback_timeout_s=0.5,
        tilt_threshold_deg=25.0,
        tilt_stop_deg=35.0,
        tilt_hold_s=0.15,
        speed_factor=1.5,
        speed_margin_m_s=0.1,
        yaw_margin_rad_s=0.2,
        overspeed_hold_s=0.2,
        position_jump_slack_m=0.1,
        angle_jump_slack_deg=10.0,
    )

    def __init__(self, speed: float, yaw_speed: float, config: dict | None = None):
        self.config = {**self.DEFAULTS, **(config or {})}
        self.config.pop("feedback_skew_s", None)  # Legacy G1 dual-stream setting; now one stream.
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
            raise ValueError("tilt_stop_deg must not be below tilt_threshold_deg")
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
        if any(
            key not in pose
            or isinstance(pose[key], bool)
            or not isinstance(pose[key], (int, float))
            or not math.isfinite(pose[key])
            for key in keys
        ):
            self._fail("feedback_invalid", "Missing or nonfinite odometry feedback")
        if now - pose["odom_stamp"] < -1e-6:
            self._fail("feedback_invalid", "Odometry timestamp is in the future")
        if now - pose["odom_stamp"] > c["feedback_timeout_s"]:
            self._fail("feedback_stale", "Odometry feedback is stale")
        tilt = math.degrees(max(abs(pose["roll"]), abs(pose["pitch"])))
        if tilt >= c["tilt_stop_deg"]:
            self._fail("tilt", f"Severe chassis tilt: {tilt:.1f} deg")
        previous = self.previous
        if previous:
            if pose.get("odom_generation", 0) != previous.get("odom_generation", 0):
                self._fail("odom_reset", "Odometry reference reset during active move")
            dt = pose["odom_stamp"] - previous["odom_stamp"]
            if dt < -1e-9:
                self._fail("feedback_invalid", "Odometry timestamps moved backwards")
            dt = max(0.0, dt)
            if math.hypot(pose["x"] - previous["x"], pose["y"] - previous["y"]) > (
                self.speed_limit * dt + c["position_jump_slack_m"]
            ):
                self._fail("position_jump", "Odometry position jumped beyond sample-time limit")
            if abs(pose["yaw"] - previous["yaw"]) > (
                self.angular_limit * dt + math.radians(c["angle_jump_slack_deg"])
            ):
                self._fail(
                    "attitude_jump",
                    "Odometry heading jumped beyond sample-time limit",
                    {
                        "odom_heading_jump": {
                            "previous_raw_yaw_deg": (
                                math.degrees(previous["raw_yaw"])
                                if "raw_yaw" in previous
                                else None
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
                self._fail("attitude_jump", "Odometry roll/pitch jumped beyond sample-time limit")
        self.previous = dict(pose)
        self._sustained("tilt", tilt >= c["tilt_threshold_deg"], pose["odom_stamp"], c["tilt_hold_s"])
        self._sustained(
            "linear_overspeed",
            pose["speed"] > self.speed_limit,
            pose["odom_stamp"],
            c["overspeed_hold_s"],
        )
        self._sustained(
            "angular_overspeed",
            pose["angular_speed"] > self.angular_limit,
            pose["odom_stamp"],
            c["overspeed_hold_s"],
        )


def plan_relative_move(
    args: dict,
    *,
    min_nonzero_distance_m: float = 0.20,
    max_distance_m: float = 5.0,
    max_angle_deg: float = 360.0,
    min_nonzero_angle_deg: float = 2.0,
) -> dict:
    """Validate move(x, y, angle) without touching hardware."""
    x = coerce_number(args.get("x", 0), "x")
    y = coerce_number(args.get("y", 0), "y")
    angle = coerce_number(args.get("angle", 0), "angle")

    if abs(x) > max_distance_m or abs(y) > max_distance_m:
        raise ValueError(f"x and y must be within [-{max_distance_m:g}, {max_distance_m:g}] m")
    distance = math.hypot(x, y)
    if 0.0 < distance < min_nonzero_distance_m:
        raise ValueError(
            f"Non-zero displacement must be at least {min_nonzero_distance_m:g} m (got {distance:.3f} m)"
        )
    if distance > max_distance_m:
        raise ValueError(f"Total displacement hypot(x, y) must be <= {max_distance_m:g} m")
    if abs(angle) > max_angle_deg:
        raise ValueError(f"angle must be within [-{max_angle_deg:g}, {max_angle_deg:g}] degrees")
    if 0.0 < abs(angle) < min_nonzero_angle_deg:
        raise ValueError(f"Non-zero angle must be at least {min_nonzero_angle_deg:g} degrees")

    return {
        "x": x,
        "y": y,
        "distance": distance,
        "angle_deg": angle,
        "angle_rad": math.radians(angle),
        "noop": distance == 0.0 and angle == 0.0,
    }


class DifferentialRelativeController:
    """Differential-drive align -> translate -> rotate relative pose controller."""

    POSITION_TOLERANCE_RATIO = 0.05
    PURE_TURN_DRIFT_TOLERANCE_M = 0.05
    ANGLE_TOLERANCE_RAD = math.radians(5.0)
    AIM_POSITION_CAP_M = 0.015
    AIM_ANGLE_RAD = math.radians(1.5)
    CREEP_SECONDS = 1.5
    SETTLE_SECONDS = 0.5
    STOP_SPEED = 0.05
    STOP_YAW_RATE = 0.05
    STALL_SECONDS = 10.0
    MAX_CORRECTIONS = 2

    def __init__(
        self,
        initial: dict,
        plan: dict,
        now: float,
        *,
        speed: float = 0.25,
        min_speed: float = 0.05,
        reverse_speed: float = 0.18,
        reverse_correction_speed: float = 0.08,
        yaw_speed: float = math.radians(25.0),
        min_yaw_speed: float = math.radians(6.0),
        stop_lead_s: float = 0.0,
        stop_speed_m_s: float | None = None,
        stop_yaw_rate_rad_s: float | None = None,
        settle_s: float | None = None,
        stall_s: float | None = None,
        max_corrections: int | None = None,
    ):
        self.x0 = finite_number(initial["x"], "initial.x")
        self.y0 = finite_number(initial["y"], "initial.y")
        self.yaw0 = finite_number(initial["yaw"], "initial.yaw")

        self.x_req = finite_number(plan["x"], "x")
        self.y_req = finite_number(plan["y"], "y")
        self.distance_req = math.hypot(self.x_req, self.y_req)
        self.requested_turn = finite_number(plan["angle_rad"], "angle_rad")

        self.speed = finite_number(speed, "speed")
        self.min_speed = finite_number(min_speed, "min_speed")
        self.reverse_speed = finite_number(reverse_speed, "reverse_speed")
        self.reverse_correction_speed = finite_number(
            reverse_correction_speed, "reverse_correction_speed"
        )
        self.yaw_speed = finite_number(yaw_speed, "yaw_speed")
        self.min_yaw_speed = finite_number(min_yaw_speed, "min_yaw_speed")
        self.stop_lead_s = finite_number(stop_lead_s, "stop_lead_s")
        self.stop_speed = finite_number(
            self.STOP_SPEED if stop_speed_m_s is None else stop_speed_m_s, "stop_speed_m_s"
        )
        self.stop_yaw_rate = finite_number(
            self.STOP_YAW_RATE if stop_yaw_rate_rad_s is None else stop_yaw_rate_rad_s,
            "stop_yaw_rate_rad_s",
        )
        self.settle_s = finite_number(
            self.SETTLE_SECONDS if settle_s is None else settle_s, "settle_s"
        )
        self.stall_s = finite_number(
            self.STALL_SECONDS if stall_s is None else stall_s, "stall_s"
        )
        self.max_corrections = int(
            self.MAX_CORRECTIONS if max_corrections is None else max_corrections
        )

        if not 0 < self.min_speed <= self.speed:
            raise ValueError("min_speed must be in (0, speed]")
        if not 0 < self.min_yaw_speed <= self.yaw_speed:
            raise ValueError("min_yaw_speed must be in (0, yaw_speed]")
        if not 0 <= self.stop_lead_s <= 1.0:
            raise ValueError("stop_lead_s must be in [0, 1]")
        if self.stop_speed <= 0:
            raise ValueError("stop_speed_m_s must be > 0")
        if self.stop_yaw_rate <= 0:
            raise ValueError("stop_yaw_rate_rad_s must be > 0")
        if self.settle_s <= 0:
            raise ValueError("settle_s must be > 0")
        if self.stall_s <= 0:
            raise ValueError("stall_s must be > 0")

        self.travel_sign = -1 if self.x_req < 0 else 1
        self.travel_bearing = math.atan2(self.y_req, self.x_req) if self.distance_req > 0 else 0.0
        self.translation_heading = self.yaw0 + self.travel_bearing + (
            math.pi if self.x_req < 0 else 0.0
        )
        self.travel_speed = self.reverse_speed if self.x_req < 0 else self.speed
        self.creep_speed = min(self.min_speed, self.travel_speed)
        self.reverse_creep_speed = min(self.min_speed, self.reverse_correction_speed)

        if self.distance_req > 0.0:
            self.position_tolerance = self.POSITION_TOLERANCE_RATIO * self.distance_req
        else:
            self.position_tolerance = self.PURE_TURN_DRIFT_TOLERANCE_M
        self.aim_position = min(self.AIM_POSITION_CAP_M, 0.4 * self.position_tolerance)

        if self.requested_turn != 0.0:
            self.angle_tolerance = min(self.ANGLE_TOLERANCE_RAD, 0.5 * abs(self.requested_turn))
        else:
            self.angle_tolerance = self.ANGLE_TOLERANCE_RAD
        self.aim_angle = min(self.AIM_ANGLE_RAD, 0.5 * self.angle_tolerance)

        c0, s0 = math.cos(self.yaw0), math.sin(self.yaw0)
        self.target_x = self.x0 + self.x_req * c0 - self.y_req * s0
        self.target_y = self.y0 + self.x_req * s0 + self.y_req * c0
        self.target_yaw = self.yaw0 + self.requested_turn

        self.done = self.distance_req == 0.0 and self.requested_turn == 0.0
        if self.done:
            self.phase = "done"
        elif self.distance_req > 0.0:
            init_align_err = abs(wrap(self.translation_heading - self.yaw0))
            self.phase = "translate" if init_align_err <= self.aim_angle else "align"
        else:
            self.phase = "rotate"

        self.corrections = 0
        self.settle_since: float | None = None
        self.holding = False
        self.inside_since: float | None = None
        self.best = float("inf")
        self.progress_time = now
        self.error: dict = {}
        self.update_error(initial)

    @property
    def target(self) -> dict:
        return {
            "x": self.target_x,
            "y": self.target_y,
            "yaw": self.target_yaw,
            "yaw_deg": math.degrees(self.requested_turn),
            "distance": self.distance_req,
        }

    def update_error(self, pose: dict) -> tuple[float, float, float, float, float]:
        ex = self.target_x - pose["x"]
        ey = self.target_y - pose["y"]
        c0, s0 = math.cos(self.yaw0), math.sin(self.yaw0)
        e_fwd = c0 * ex + s0 * ey
        e_lat = -s0 * ex + c0 * ey
        distance = math.hypot(e_fwd, e_lat)

        heading_error = (
            wrap(self.translation_heading - pose["yaw"])
            if self.phase in ("align", "translate")
            else 0.0
        )
        ea = self.target_yaw - pose["yaw"]

        err = {
            "position_error_m": distance,
            "position_tolerance_m": self.position_tolerance,
            "angle_error_deg": math.degrees(ea),
            "heading_error_deg": math.degrees(heading_error),
            "phase": self.phase,
            "e_fwd": e_fwd,
            "e_lat": e_lat,
        }
        if self.distance_req > 0.0:
            err["position_error_ratio"] = distance / self.distance_req
        self.error = err
        return e_fwd, e_lat, heading_error, ea, distance

    def step(self, pose: dict, now: float) -> tuple[tuple[float, float], bool]:
        if self.done:
            return (0.0, 0.0), True

        e_fwd, e_lat, heading_error, ea, distance = self.update_error(pose)

        if self.phase == "align":
            self._progress(abs(heading_error), now)
            err_after_coast = heading_error - pose["yaw_rate"] * self.stop_lead_s
            if self._goal_reached(
                abs(heading_error) <= self.angle_tolerance,
                abs(err_after_coast) <= self.aim_angle,
                now,
            ):
                if self._settled(pose):
                    self._transition("translate", now)
                return (0.0, 0.0), False
            self.settle_since = None
            return (0.0, self._rotate_command(heading_error)), False

        if self.phase == "translate":
            self._progress(distance, now)
            along_rate = pose.get("vx", 0.0) * math.cos(
                wrap(pose["yaw"] - self.yaw0) - self.travel_bearing
            )
            fwd_after_coast = (
                e_fwd * math.cos(self.travel_bearing)
                + e_lat * math.sin(self.travel_bearing)
                - along_rate * self.stop_lead_s
            )
            if self._goal_reached(
                distance <= self.position_tolerance,
                distance <= self.position_tolerance and abs(fwd_after_coast) <= self.aim_position,
                now,
            ):
                if self._settled(pose):
                    self._transition("rotate", now)
                return (0.0, 0.0), False
            self.settle_since = None
            return self._translate_command(e_fwd, e_lat, distance, pose), False

        if self.phase == "rotate":
            self._progress(abs(ea), now)
            ea_after_coast = ea - pose["yaw_rate"] * self.stop_lead_s
            if self._goal_reached(
                abs(ea) <= self.angle_tolerance,
                abs(ea_after_coast) <= self.aim_angle,
                now,
            ):
                if self._settled(pose):
                    if distance > self.position_tolerance:
                        if self.corrections < self.max_corrections:
                            self.corrections += 1
                            self._transition("align", now)
                            return (0.0, 0.0), False
                        raise SafetyViolation(
                            "position_residual",
                            f"Position error {distance:.4f} m exceeds {self.position_tolerance:.4f} m "
                            f"(5% limit) after {self.corrections} corrections",
                            {**self.error, "corrections": self.corrections},
                        )
                    self.phase = "done"
                    self.done = True
                    self.error["phase"] = "done"
                    return (0.0, 0.0), True
                return (0.0, 0.0), False
            self.settle_since = None
            return (0.0, self._rotate_command(ea)), False

        self.done = True
        self.phase = "done"
        return (0.0, 0.0), True

    def _translate_command(
        self, e_fwd: float, e_lat: float, distance: float, pose: dict
    ) -> tuple[float, float]:
        tb = self.travel_bearing
        along = e_fwd * math.cos(tb) + e_lat * math.sin(tb)
        cross = -e_fwd * math.sin(tb) + e_lat * math.cos(tb)
        cross_heading = clamp(math.atan2(cross, max(abs(along), 0.25)), -0.35, 0.35)
        factor = 1.0 if along >= 0 else -1.0
        aim_heading = self.translation_heading + factor * cross_heading
        body_error = wrap(aim_heading - pose["yaw"])
        vx_sign = self.travel_sign if along >= 0 else -self.travel_sign
        requested_direction = vx_sign == self.travel_sign
        floor = self.creep_speed if requested_direction else self.reverse_creep_speed
        cap = self.travel_speed if requested_direction else self.reverse_correction_speed

        if distance > self.position_tolerance:
            if abs(body_error) > math.radians(8.0):
                vx = 0.0
            else:
                vx = vx_sign * clamp(0.8 * distance, floor, cap) * max(0.0, math.cos(body_error))
            return vx, self._steer(body_error)

        vx = 0.0 if distance <= self.aim_position else vx_sign * floor
        return vx, self._steer(body_error)

    def _goal_reached(self, in_tolerance: bool, in_aim: bool, now: float) -> bool:
        if not in_tolerance:
            self.holding = False
            self.inside_since = None
            return False
        if in_aim:
            self.holding = True
        if self.inside_since is None:
            self.inside_since = now
        if now - self.inside_since >= self.CREEP_SECONDS:
            self.holding = True
        return self.holding

    def _steer(self, error: float) -> float:
        if abs(error) <= math.radians(1.5):
            return 0.0
        magnitude = max(self.min_yaw_speed, 1.2 * abs(error))
        return math.copysign(min(self.yaw_speed, magnitude), error)

    def _rotate_command(self, error: float) -> float:
        magnitude = max(self.min_yaw_speed, 1.2 * abs(error))
        return math.copysign(min(self.yaw_speed, magnitude), error)

    def _settled(self, pose: dict) -> bool:
        if pose["speed"] > self.stop_speed or pose["angular_speed"] > self.stop_yaw_rate:
            self.settle_since = None
            return False
        if self.settle_since is None:
            self.settle_since = pose["odom_stamp"]
        return pose["odom_stamp"] - self.settle_since >= self.settle_s

    def _progress(self, score: float, now: float) -> None:
        if score < self.best - 0.003:
            self.best = score
            self.progress_time = now
        if now - self.progress_time > self.stall_s:
            raise SafetyViolation(
                "stalled",
                f"No progress in phase '{self.phase}' for {now - self.progress_time:.2f}s",
            )

    def _transition(self, next_phase: str, now: float) -> None:
        self.phase = next_phase
        self.settle_since = None
        self.holding = False
        self.inside_since = None
        self.best = float("inf")
        self.progress_time = now
