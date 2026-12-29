"""Pure-math relative motion core for RobotEra Q5 differential chassis (no ROS, no hardware).

Provides:
  * ``Q5OdomTracker``        - tracks planar pose (x, y) and unwrapped yaw from
                               ``/wr1_base_drive_controller/odom`` samples with
                               optional site calibration ``distance_scale`` / ``yaw_scale``.
  * ``MotionSafety``         - latched checks for stale/invalid feedback, odom
                               generation resets, tilt, pose/attitude jumps, and overspeed.
  * ``Q5RelativeController`` - differential-drive ``align -> translate -> rotate``
                               closed-loop controller with post-stop re-verification
                               and strict **<= 5% relative displacement acceptance**.
"""

from __future__ import annotations

import math
import threading
import time


# At 0.20 m the 5% band (10 mm) and aim band (+/-4 mm = 8 mm) exceed 3x the
# 2.5 mm creep tick (0.05 m/s at 20 Hz), preventing bang-bang stall while
# preserving strict <= 5% relative error across all legal distances.
MIN_NONZERO_DISTANCE_M = 0.20
MAX_DISTANCE_M = 5.0
MAX_ANGLE_DEG = 360.0


def wrap(angle: float) -> float:
    """Normalize an angle in radians to (-pi, pi]."""
    return math.atan2(math.sin(angle), math.cos(angle))


def clamp(value: float, low: float, high: float) -> float:
    return low if value < low else high if value > high else value


def _finite(value, name: str) -> float:
    if isinstance(value, bool) or not isinstance(value, (int, float)):
        raise ValueError(f"{name} must be a number")
    result = float(value)
    if not math.isfinite(result):
        raise ValueError(f"{name} must be finite")
    return result


def quat_to_rpy(qx: float, qy: float, qz: float, qw: float) -> tuple[float, float, float]:
    """Convert quaternion (x, y, z, w) to (roll, pitch, yaw) in radians."""
    vals = (_finite(qx, "qx"), _finite(qy, "qy"), _finite(qz, "qz"), _finite(qw, "qw"))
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

    # Estimated engineering bounds (configurable under plugins.loco_relative_move.safety):
    # - feedback_timeout_s (0.5 s): ~25 ticks at 50 Hz odom; verified no false trips on Q5 #010.
    # - tilt_threshold_deg / tilt_stop_deg / tilt_hold_s: estimated anti-tip bounds for wheeled Q5.
    # - speed_factor / speed_margin_m_s / yaw_margin_rad_s / overspeed_hold_s: estimated envelope
    #   above commanded speed to catch runaway wheel commands without tripping on transient spikes.
    # - position_jump_slack_m (0.08 m): estimated per-sample slack (tightened from 0.12 m).
    # - angle_jump_slack_deg (12 deg): estimated per-sample heading/attitude jump slack.
    DEFAULTS = dict(
        feedback_timeout_s=0.5,
        tilt_threshold_deg=20.0,
        tilt_stop_deg=30.0,
        tilt_hold_s=0.15,
        speed_factor=1.5,
        speed_margin_m_s=0.12,
        yaw_margin_rad_s=0.25,
        overspeed_hold_s=0.2,
        position_jump_slack_m=0.08,
        angle_jump_slack_deg=12.0,
    )

    def __init__(self, speed: float, yaw_speed: float, config: dict | None = None):
        self.config = {**self.DEFAULTS, **(config or {})}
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
        if any(key not in pose or not math.isfinite(pose[key]) for key in keys):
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
            if dt < 0:
                self._fail("feedback_invalid", "Odometry timestamps moved backwards")
            if math.hypot(pose["x"] - previous["x"], pose["y"] - previous["y"]) > (
                self.speed_limit * dt + c["position_jump_slack_m"]
            ):
                self._fail("position_jump", "Odometry position jumped beyond sample-time limit")
            if abs(pose["yaw"] - previous["yaw"]) > (
                self.angular_limit * dt + math.radians(c["angle_jump_slack_deg"])
            ):
                self._fail("attitude_jump", "Odometry heading jumped beyond sample-time limit")
            if max(abs(pose["roll"] - previous["roll"]), abs(pose["pitch"] - previous["pitch"])) > (
                self.angular_limit * dt + math.radians(c["angle_jump_slack_deg"])
            ):
                self._fail("attitude_jump", "Odometry roll/pitch jumped beyond sample-time limit")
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


def plan_relative_move(args: dict) -> dict:
    """Validate move(x, y, angle[, direction]) without touching hardware."""
    x = _finite(args.get("x", 0), "x")
    y = _finite(args.get("y", 0), "y")
    # Canvas UI may serialize numeric inputs as strings when edited.
    raw_angle = args.get("angle", 0)
    if isinstance(raw_angle, bool):
        raise ValueError("angle must be a number")
    try:
        angle = float(raw_angle)
    except (TypeError, ValueError):
        raise ValueError("angle must be a number") from None
    if not math.isfinite(angle):
        raise ValueError("angle must be finite")

    if abs(x) > MAX_DISTANCE_M or abs(y) > MAX_DISTANCE_M:
        raise ValueError(f"x and y must be within [-{MAX_DISTANCE_M:g}, {MAX_DISTANCE_M:g}] m")
    distance = math.hypot(x, y)
    if 0.0 < distance < MIN_NONZERO_DISTANCE_M:
        raise ValueError(
            f"Non-zero displacement must be at least {MIN_NONZERO_DISTANCE_M:g} m (got {distance:.3f} m)"
        )
    if distance > MAX_DISTANCE_M:
        raise ValueError(f"Total displacement hypot(x, y) must be <= {MAX_DISTANCE_M:g} m")
    if abs(angle) > MAX_ANGLE_DEG:
        raise ValueError(f"angle must be within [-{MAX_ANGLE_DEG:g}, {MAX_ANGLE_DEG:g}] degrees")
    if 0.0 < abs(angle) < 2.0:
        raise ValueError("Non-zero angle must be at least 2 degrees")

    return {
        "x": x,
        "y": y,
        "distance": distance,
        "angle_deg": angle,
        "angle_rad": math.radians(angle),
        "noop": distance == 0.0 and angle == 0.0,
    }


class Q5RelativeController:
    """Differential-drive relative pose controller with <= 5% displacement error."""

    POSITION_TOLERANCE_RATIO = 0.05
    PURE_TURN_DRIFT_TOLERANCE_M = 0.05
    ANGLE_TOLERANCE_RAD = math.radians(5.0)
    AIM_POSITION_CAP_M = 0.015
    AIM_ANGLE_RAD = math.radians(1.5)
    CREEP_SECONDS = 1.5
    # Estimated settle/stall defaults (overridable via plugins.loco_relative_move in config.yaml):
    # STOP_SPEED / STOP_YAW_RATE match G1 relative-move stillness thresholds;
    # SETTLE_SECONDS = 0.5 s verified clean stop confirmation across 6 real moves on Q5 #010;
    # STALL_SECONDS = 10.0 s estimated patience before aborting a non-progressing phase.
    SETTLE_SECONDS = 0.5
    STOP_SPEED = 0.03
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
        stop_speed_m_s: float = STOP_SPEED,
        stop_yaw_rate_rad_s: float = STOP_YAW_RATE,
        settle_s: float = SETTLE_SECONDS,
        stall_s: float = STALL_SECONDS,
        max_corrections: int = MAX_CORRECTIONS,
    ):
        self.x0 = _finite(initial["x"], "initial.x")
        self.y0 = _finite(initial["y"], "initial.y")
        self.yaw0 = _finite(initial["yaw"], "initial.yaw")

        self.x_req = _finite(plan["x"], "x")
        self.y_req = _finite(plan["y"], "y")
        self.distance_req = math.hypot(self.x_req, self.y_req)
        self.requested_turn = _finite(plan["angle_rad"], "angle_rad")

        self.speed = _finite(speed, "speed")
        self.min_speed = _finite(min_speed, "min_speed")
        self.reverse_speed = _finite(reverse_speed, "reverse_speed")
        self.reverse_correction_speed = _finite(reverse_correction_speed, "reverse_correction_speed")
        self.yaw_speed = _finite(yaw_speed, "yaw_speed")
        self.min_yaw_speed = _finite(min_yaw_speed, "min_yaw_speed")
        self.stop_lead_s = _finite(stop_lead_s, "stop_lead_s")
        self.stop_speed = _finite(stop_speed_m_s, "stop_speed_m_s")
        self.stop_yaw_rate = _finite(stop_yaw_rate_rad_s, "stop_yaw_rate_rad_s")
        self.settle_s = _finite(settle_s, "settle_s")
        self.stall_s = _finite(stall_s, "stall_s")
        self.max_corrections = int(max_corrections)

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

        # Strict 5% relative displacement acceptance band when translating.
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
            # Skip align if already pointing along the travel ray within aim_angle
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
        # Preserve signed unwrapped turn (including ±180 / ±360 deg).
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
        return vx, clamp(1.2 * body_error, -self.yaw_speed, self.yaw_speed)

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
                f"No progress in {self.phase} phase for {self.stall_s:.1f}s",
                {**self.error, "best": self.best},
            )

    def _transition(self, phase: str, now: float) -> None:
        self.phase = phase
        self.settle_since = None
        self.holding = False
        self.inside_since = None
        self.best = float("inf")
        self.progress_time = now
        self.error["phase"] = phase
