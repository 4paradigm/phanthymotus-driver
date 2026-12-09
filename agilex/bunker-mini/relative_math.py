"""Pure-math relative motion for Bunker Mini 2.0 (no ROS, no CAN, no robot).

This is the offline-testable core of the ``loco_relative_move`` card:

  * ``BunkerPoseTracker``   – wheel-odometry dead reckoning (left/right mm -> x/y/yaw)
  * ``MotionSafety``        – stale feedback / position jump / heading jump / overspeed
  * ``BunkerRelativeController`` – forward distance + heading, with position re-check

It is deliberately dependency-free (stdlib only). The tracker consumes
``BunkerCAN.snapshot()`` dicts (``wheel_odometry_raw`` / ``_seq`` / ``_age_ms``).
The integration layer (MCP dispatch, ACP, CAN mode negotiation, servo
arbitration) lives in ``device.py``.

Provenance: the safety checks and the translate/rotate alternation follow
``unitree/g1/relative_feedback.py`` (Apache-2.0 repository), adapted for a
differential tracked chassis: no lateral motion, no IMU, wheel odometry only.
"""

from __future__ import annotations

import math
import time


# ---------------------------------------------------------------------------
# Errors
# ---------------------------------------------------------------------------


class FeedbackMissing(RuntimeError):
    """No usable wheel-odometry sample (never received, or missing fields)."""


class FeedbackInvalid(RuntimeError):
    """A sample arrived but its timing/counts cannot be trusted."""


class OdomReset(RuntimeError):
    """Wheel counters jumped/reset; pose was re-zeroed and the task must abort."""

    def __init__(self, generation: int, message: str = "wheel odometry reset"):
        super().__init__(message)
        self.generation = generation


class SafetyViolation(RuntimeError):
    def __init__(self, reason: str, message: str, details: dict | None = None):
        super().__init__(message)
        self.reason = reason
        self.details = details or {}


class ControllerError(RuntimeError):
    def __init__(self, reason: str, message: str, details: dict | None = None):
        super().__init__(message)
        self.reason = reason
        self.details = details or {}


class ControllerStalled(ControllerError):
    pass


class PositionResidual(ControllerError):
    pass


# ---------------------------------------------------------------------------
# Helpers
# ---------------------------------------------------------------------------


def wrap(angle: float) -> float:
    """Normalize an angle in radians to [-pi, pi)."""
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


# ---------------------------------------------------------------------------
# Pose tracker
# ---------------------------------------------------------------------------


class BunkerPoseTracker:
    """Integrate Bunker's left/right track counters into a relative pose.

    Expected ``snapshot`` keys (produced by ``can_runtime.BunkerCAN.snapshot()``):

      ``wheel_odometry_raw``: {"left_wheel_mm": int, "right_wheel_mm": int}
      ``wheel_odometry_age_ms``: int | None
      ``wheel_odometry_seq``: int | None
      ``wheel_pulse_rebases``: int (optional, monotonic reset count)

    ``now`` is monotonic seconds; it is injected so tests do not sleep.
    """

    def __init__(self, wheel_track_m: float, distance_scale: float = 1.0,
                 max_delta_m: float = 1.0):
        self.wheel_track_m = _finite(wheel_track_m, "wheel_track_m")
        if self.wheel_track_m <= 0:
            raise ValueError("wheel_track_m must be > 0")
        self.distance_scale = _finite(distance_scale, "distance_scale")
        if not 0.5 <= self.distance_scale <= 1.5:
            raise ValueError("distance_scale must be in [0.5, 1.5]")
        self.max_delta_m = _finite(max_delta_m, "max_delta_m")
        if self.max_delta_m <= 0:
            raise ValueError("max_delta_m must be > 0")

        self._initialized = False
        self._last_seq = None
        self.pulse_rebases = 0
        self._last_left_mm = 0.0
        self._last_right_mm = 0.0
        self._generation = 0
        self._pose = None

    # -- public ---------------------------------------------------------

    def update(self, snapshot: dict, now: float | None = None) -> dict:
        now = time.monotonic() if now is None else _finite(now, "now")
        rebases = snapshot.get("wheel_pulse_rebases", 0)
        if self._initialized and rebases != self.pulse_rebases:
            raise OdomReset(rebases, "motor position counter reset")
        raw = snapshot.get("wheel_odometry_raw")
        if not isinstance(raw, dict):
            raise FeedbackMissing("wheel_odometry_raw is missing")
        try:
            left_mm = float(raw["left_wheel_mm"])
            right_mm = float(raw["right_wheel_mm"])
        except (KeyError, TypeError, ValueError) as exc:
            raise FeedbackMissing(f"wheel counters invalid: {exc}") from None
        if not (math.isfinite(left_mm) and math.isfinite(right_mm)):
            raise FeedbackMissing("wheel counters are not finite")

        age_ms = snapshot.get("wheel_odometry_age_ms")
        seq = snapshot.get("wheel_odometry_seq")
        if age_ms is None or seq is None:
            raise FeedbackMissing(
                "wheel_odometry_age_ms / wheel_odometry_seq missing; "
                "apply the can_runtime.py change first")
        age_ms = _finite(age_ms, "wheel_odometry_age_ms")
        seq = int(seq)
        if age_ms < 0:
            raise FeedbackInvalid("wheel_odometry_age_ms is negative")
        stamp = now - age_ms / 1000.0
        if stamp > now + 1e-6:
            raise FeedbackInvalid("wheel odometry timestamp is in the future")

        if not self._initialized:
            self.pulse_rebases = rebases
            self._pose = self._new_pose(stamp, now)
            self._last_seq = seq
            self._last_left_mm = left_mm
            self._last_right_mm = right_mm
            self._initialized = True
            return dict(self._pose)

        # Same CAN frame read twice: do not integrate again.
        if seq == self._last_seq:
            return self._refresh_age(now)

        # A new frame with a non-increasing receive stamp: skip it, keep the
        # old counters so the next usable frame integrates both deltas.
        if stamp <= self._pose["odom_stamp"]:
            return self._refresh_age(now)

        d_l = (left_mm - self._last_left_mm) / 1000.0 * self.distance_scale
        d_r = (right_mm - self._last_right_mm) / 1000.0 * self.distance_scale

        if abs(d_l) > self.max_delta_m or abs(d_r) > self.max_delta_m:
            self._generation += 1
            self._pose = self._new_pose(stamp, now)
            self._last_seq = seq
            self._last_left_mm = left_mm
            self._last_right_mm = right_mm
            raise OdomReset(self._generation,
                            f"wheel counter jump: dL={d_l:.3f} m dR={d_r:.3f} m")

        dt = stamp - self._pose["odom_stamp"]
        ds = (d_l + d_r) / 2.0
        d_theta = (d_r - d_l) / self.wheel_track_m

        pose = dict(self._pose)
        pose["x"] += ds * math.cos(pose["yaw"] + d_theta / 2.0)
        pose["y"] += ds * math.sin(pose["yaw"] + d_theta / 2.0)
        pose["yaw"] += d_theta
        pose["odom_yaw"] = wrap(pose["yaw"])
        pose["raw_yaw"] = wrap(pose["yaw"])
        pose["odom_stamp"] = stamp
        pose["odom_generation"] = self._generation
        pose["speed"] = abs(ds) / dt
        pose["yaw_rate"] = d_theta / dt
        pose["angular_speed"] = abs(pose["yaw_rate"])
        pose["vx"] = ds / dt
        pose["feedback_age_s"] = max(0.0, now - stamp)
        pose["left_wheel_mm"] = left_mm
        pose["right_wheel_mm"] = right_mm

        self._pose = pose
        self._last_seq = seq
        self._last_left_mm = left_mm
        self._last_right_mm = right_mm
        return dict(pose)

    def snapshot(self) -> dict:
        if self._pose is None:
            raise FeedbackMissing("no wheel-odometry sample yet")
        return dict(self._pose)

    def reset(self) -> None:
        """Drop the baseline; next sample re-zeroes the pose."""
        self._initialized = False
        self._last_seq = None
        self._pose = None
        self._generation += 1

    @property
    def generation(self) -> int:
        return self._generation

    # -- internal -------------------------------------------------------

    def _new_pose(self, stamp: float, now: float) -> dict:
        return {
            "x": 0.0, "y": 0.0, "yaw": 0.0,
            "odom_yaw": 0.0, "raw_yaw": 0.0,
            "odom_stamp": stamp,
            "odom_generation": self._generation,
            "speed": 0.0, "yaw_rate": 0.0, "angular_speed": 0.0,
            "vx": 0.0,
            "roll": 0.0, "pitch": 0.0,
            "feedback_age_s": max(0.0, now - stamp),
        }

    def _refresh_age(self, now: float) -> dict:
        pose = dict(self._pose)
        pose["feedback_age_s"] = max(0.0, now - pose["odom_stamp"])
        self._pose = pose
        return dict(pose)


# ---------------------------------------------------------------------------
# Safety
# ---------------------------------------------------------------------------


class MotionSafety:
    """Latched per-job checks; persistence uses new samples, not loop ticks.

    ``roll``/``pitch`` are always 0 on Bunker (no IMU), so the tilt checks are
    retained only as an interface; speed/heading jumps and feedback age do the
    real work.
    """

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
        for key, value in self.config.items():
            if key not in self.DEFAULTS:
                raise ValueError(f"invalid motion safety setting: {key}")
            if isinstance(value, bool) or not math.isfinite(float(value)) or float(value) <= 0:
                raise ValueError(f"invalid motion safety setting: {key}")
            self.config[key] = float(value)
        if self.config["tilt_stop_deg"] < self.config["tilt_threshold_deg"]:
            raise ValueError("tilt_stop_deg must be >= tilt_threshold_deg")
        speed = _finite(speed, "speed")
        yaw_speed = _finite(yaw_speed, "yaw_speed")
        if speed <= 0 or yaw_speed <= 0:
            raise ValueError("speed and yaw_speed must be > 0")
        self.speed_limit = speed * self.config["speed_factor"] + self.config["speed_margin_m_s"]
        self.angular_limit = yaw_speed * self.config["speed_factor"] + self.config["yaw_margin_rad_s"]
        self.previous = None
        self.since: dict[str, float] = {}
        self.last_stamp: dict[str, float] = {}
        self.violation = None

    def check(self, pose: dict, now: float) -> None:
        if self.violation is not None:
            raise self.violation
        c = self.config
        keys = ("x", "y", "yaw", "roll", "pitch", "speed", "yaw_rate",
                "angular_speed", "odom_stamp")
        if any(key not in pose or not math.isfinite(pose[key]) for key in keys):
            self._fail("feedback_invalid", "missing or non-finite safety feedback")

        stamp = float(pose["odom_stamp"])
        if now - stamp < -1e-6:
            self._fail("feedback_invalid", "feedback timestamp is in the future")
        if now - stamp > c["feedback_timeout_s"]:
            self._fail("feedback_stale", "wheel-odometry feedback is stale")

        tilt_deg = math.degrees(max(abs(pose["roll"]), abs(pose["pitch"])))
        if tilt_deg >= c["tilt_stop_deg"]:
            self._fail("tilt", f"severe body tilt: {tilt_deg:.1f} deg")

        previous = self.previous
        if previous is not None:
            if pose.get("odom_generation", 0) != previous.get("odom_generation", 0):
                self._fail("odom_reset", "odometry reference was reinitialized")
            dt = stamp - previous["odom_stamp"]
            if dt < 0:
                self._fail("feedback_invalid", "feedback timestamps moved backwards")
            jump = math.hypot(pose["x"] - previous["x"], pose["y"] - previous["y"])
            if jump > self.speed_limit * dt + c["position_jump_slack_m"]:
                self._fail("position_jump",
                           "odometry position changed beyond the sample-time limit")
            yaw_jump = abs(pose["yaw"] - previous["yaw"])
            if yaw_jump > self.angular_limit * dt + math.radians(c["angle_jump_slack_deg"]):
                self._fail("attitude_jump",
                           "odometry heading changed beyond the sample-time limit")

        self.previous = dict(pose)
        self._sustained("tilt", tilt_deg >= c["tilt_threshold_deg"],
                        stamp, c["tilt_hold_s"])
        self._sustained("linear_overspeed", pose["speed"] > self.speed_limit,
                        stamp, c["overspeed_hold_s"])
        self._sustained("angular_overspeed", pose["angular_speed"] > self.angular_limit,
                        stamp, c["overspeed_hold_s"])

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


# ---------------------------------------------------------------------------
# Relative controller
# ---------------------------------------------------------------------------


class BunkerRelativeController:
    """Differential-chassis relative move: signed x, then cumulative turn.

    The controller alternates ``translate`` and ``rotate``: after a rotation it
    re-checks position and performs at most ``max_corrections`` extra
    translate/rotate cycles. It never commands lateral motion.

    ``initial`` is a tracker snapshot. ``x`` is signed along the starting
    body axis; ``angle_rad`` is the signed cumulative heading change.
    """

    POSITION_TOLERANCE = 0.02
    ANGLE_TOLERANCE = math.radians(5.0)
    SETTLE_SECONDS = 0.5
    STOP_SPEED = 0.05
    STOP_YAW_RATE = 0.05
    STALL_SECONDS = 10.0
    MAX_CORRECTIONS = 2
    # The controller aims well inside the acceptance band so that lag, coast
    # and measurement noise still land inside it. If it cannot reach the aim
    # band (drive dead band, hunting) but is already inside the acceptance
    # band, it holds after CREEP_SECONDS without progress.
    AIM_POSITION = 0.02
    AIM_ANGLE = math.radians(1.5)
    CREEP_SECONDS = 1.5

    def __init__(self, initial: dict, x: float, angle_rad: float,
                 speed: float, min_speed: float,
                 yaw_speed: float, min_yaw_speed: float,
                 now: float,
                  *, y: float = 0.0, reverse_speed: float = 0.08,
                  reverse_travel_speed: float = 0.15,
                 position_tolerance: float | None = None,
                 angle_tolerance: float | None = None,
                 aim_position: float | None = None,
                 aim_angle: float | None = None,
                 creep_s: float | None = None,
                 stop_lead_s: float = 0.0,
                 settle_s: float | None = None,
                 stall_s: float | None = None,
                 max_corrections: int | None = None,
                 deadline: float | None = None):
        self.x0 = _finite(initial["x"], "initial.x")
        self.y0 = _finite(initial["y"], "initial.y")
        self.yaw0 = _finite(initial["yaw"], "initial.yaw")
        for key in ("x", "y", "yaw"):
            if not math.isfinite(initial[key]):
                raise ValueError(f"initial.{key} must be finite")

        self.x_req = _finite(x, "x")
        self.y_req = _finite(y, "y")
        self.distance_req = math.hypot(self.x_req, self.y_req)
        self.travel_sign = -1 if self.x_req < 0 else 1
        # Travel axis in the initial body frame. A negative x goal faces the
        # chassis' rear at the target and reverses along the same line.
        self.travel_bearing = (math.atan2(self.y_req, self.x_req)
                               if self.distance_req else 0.0)
        # Direction is selected once from x. For x < 0 the rear, rather than
        # the nose, points at the target and the translation command is reverse.
        self.translation_heading = self.yaw0 + self.travel_bearing + (
            math.pi if self.x_req < 0 else 0.0)
        self.requested_turn = _finite(angle_rad, "angle_rad")
        self.speed = _finite(speed, "speed")
        self.min_speed = _finite(min_speed, "min_speed")
        self.yaw_speed = _finite(yaw_speed, "yaw_speed")
        self.min_yaw_speed = _finite(min_yaw_speed, "min_yaw_speed")
        self.reverse_speed = _finite(reverse_speed, "reverse_speed")
        if not 0 < self.min_speed <= self.speed:
            raise ValueError("min_speed must be in (0, speed]")
        if not 0 < self.min_yaw_speed <= self.yaw_speed:
            raise ValueError("min_yaw_speed must be in (0, yaw_speed]")
        if not 0 < self.reverse_speed <= self.speed:
            raise ValueError("reverse_speed must be in (0, speed]")
        reverse_travel_speed = _finite(reverse_travel_speed, "reverse_travel_speed")
        if reverse_travel_speed <= 0:
            raise ValueError("reverse_travel_speed must be > 0")
        self.travel_speed = reverse_travel_speed if self.x_req < 0 else self.speed

        self.position_tolerance = _finite(
            self.POSITION_TOLERANCE if position_tolerance is None else position_tolerance,
            "position_tolerance")
        self.angle_tolerance = _finite(
            self.ANGLE_TOLERANCE if angle_tolerance is None else angle_tolerance,
            "angle_tolerance")
        self.aim_position = _finite(
            self.AIM_POSITION if aim_position is None else aim_position, "aim_position")
        self.aim_angle = _finite(
            self.AIM_ANGLE if aim_angle is None else aim_angle, "aim_angle")
        if not 0 < self.aim_position <= self.position_tolerance:
            raise ValueError("aim_position must be in (0, position_tolerance]")
        if not 0 < self.aim_angle <= self.angle_tolerance:
            raise ValueError("aim_angle must be in (0, angle_tolerance]")
        # A short nonzero goal cannot be accepted at its starting pose.
        if self.distance_req:
            self.position_tolerance = min(self.position_tolerance, self.distance_req / 2)
        if self.requested_turn:
            self.angle_tolerance = min(self.angle_tolerance, abs(self.requested_turn) / 2)
        self.aim_position = min(self.aim_position, self.position_tolerance)
        self.aim_angle = min(self.aim_angle, self.angle_tolerance)
        self.creep_s = _finite(
            self.CREEP_SECONDS if creep_s is None else creep_s, "creep_s")
        if self.creep_s <= 0:
            raise ValueError("creep_s must be > 0")
        # Coast after the last command: the aim check uses the error predicted
        # after stop_lead_s at the current measured rate (calibrated on site
        # from the stopping-distance test; 0 disables the prediction).
        self.stop_lead_s = _finite(stop_lead_s, "stop_lead_s")
        if not 0 <= self.stop_lead_s <= 2.0:
            raise ValueError("stop_lead_s must be in [0, 2]")
        # Lowest commanded speed near the goal, so the base never sits in its
        # drive dead band with a small proportional command. Reverse creep is
        # additionally capped by the (small) reverse correction speed.
        self.creep_speed = min(self.min_speed, self.travel_speed)
        self.reverse_creep_speed = min(self.min_speed, self.reverse_speed)
        self.settle_s = _finite(
            self.SETTLE_SECONDS if settle_s is None else settle_s, "settle_s")
        self.stall_s = _finite(
            self.STALL_SECONDS if stall_s is None else stall_s, "stall_s")
        self.max_corrections = int(self.MAX_CORRECTIONS if max_corrections is None
                                   else max_corrections)
        if self.max_corrections < 0:
            raise ValueError("max_corrections must be >= 0")
        self.deadline = None if deadline is None else _finite(deadline, "deadline")

        self.target_x = self.x0 + self.x_req * math.cos(self.yaw0) - self.y_req * math.sin(self.yaw0)
        self.target_y = self.y0 + self.x_req * math.sin(self.yaw0) + self.y_req * math.cos(self.yaw0)
        self.target_yaw = self.yaw0 + self.requested_turn

        self.phase = "align" if self.distance_req != 0 else "rotate"
        self.done = self.distance_req == 0 and self.requested_turn == 0
        if self.done:
            self.phase = "done"

        self.corrections = 0
        self.settle_since = None
        self.holding = False
        self.inside_since = None
        self.best = float("inf")
        self.progress_time = now
        self.error = {
            "position_error_m": math.hypot(self.target_x - self.x0,
                                           self.target_y - self.y0),
            "angle_error_deg": math.degrees(self.requested_turn),
            "heading_error_deg": 0.0,
            "phase": self.phase,
            "e_fwd": self.x_req,
            "e_lat": self.y_req,
        }

    # -- public ---------------------------------------------------------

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
        c, s = math.cos(self.yaw0), math.sin(self.yaw0)
        e_fwd = c * ex + s * ey
        e_lat = -s * ex + c * ey
        distance = math.hypot(e_fwd, e_lat)
        psi = wrap(pose["yaw"] - self.yaw0)

        if self.phase == "align":
            heading_error = wrap(self.translation_heading - pose["yaw"])
        elif self.phase == "translate":
            heading_error = wrap(self.translation_heading - pose["yaw"])
        else:
            heading_error = 0.0

        # Tracker yaw is unwrapped; retain requested turns beyond ±180/360°.
        ea = self.target_yaw - pose["yaw"]

        self.error = {
            "position_error_m": distance,
            "angle_error_deg": math.degrees(ea),
            "heading_error_deg": math.degrees(heading_error),
            "phase": self.phase,
            "e_fwd": e_fwd,
            "e_lat": e_lat,
        }
        return e_fwd, e_lat, heading_error, ea, distance

    def step(self, pose: dict, now: float) -> tuple[float, float, bool]:
        if self.done:
            return 0.0, 0.0, True
        if self.deadline is not None and now > self.deadline:
            raise ControllerError("timeout", "relative move deadline expired")

        e_fwd, e_lat, heading_error, ea, distance = self.update_error(pose)

        if self.phase == "align":
            self._progress(abs(heading_error), now)
            if self._goal_reached(abs(heading_error) <= self.angle_tolerance,
                                  abs(heading_error) <= self.aim_angle, now):
                if self._settled(pose, now):
                    self._transition("translate", now)
                return 0.0, 0.0, False
            self.settle_since = None
            return 0.0, self._rotate_command(heading_error), False

        if self.phase == "translate":
            self._progress(distance, now)
            # Driving along the travel line can only remove the along-line
            # error; a small cross-track offset inside the tolerance is
            # accepted as is.
            along_rate = pose.get("vx", 0.0) * math.cos(
                wrap(pose["yaw"] - self.yaw0) - self.travel_bearing)
            fwd_after_coast = (
                e_fwd * math.cos(self.travel_bearing)
                + e_lat * math.sin(self.travel_bearing)
                - along_rate * self.stop_lead_s)
            if self._goal_reached(distance <= self.position_tolerance,
                                  distance <= self.position_tolerance
                                  and abs(fwd_after_coast) <= self.aim_position, now):
                if self._settled(pose, now):
                    self._transition("rotate", now)
                return 0.0, 0.0, False
            self.settle_since = None
            vx, vyaw = self._translate_command(e_fwd, e_lat, heading_error, distance,
                                                pose)
            return vx, vyaw, False

        if self.phase == "rotate":
            self._progress(abs(ea), now)
            ea_after_coast = ea - pose["yaw_rate"] * self.stop_lead_s
            if self._goal_reached(abs(ea) <= self.angle_tolerance,
                                  abs(ea_after_coast) <= self.aim_angle, now):
                if self._settled(pose, now):
                    if distance > self.position_tolerance:
                        if self.corrections < self.max_corrections:
                            self.corrections += 1
                            self._transition("translate", now)
                            return 0.0, 0.0, False
                        raise PositionResidual(
                            "position_residual",
                            "position still outside tolerance after corrections",
                            {**self.error, "corrections": self.corrections})
                    self.phase = "done"
                    self.done = True
                    self.error["phase"] = "done"
                    return 0.0, 0.0, True
                return 0.0, 0.0, False
            self.settle_since = None
            vyaw = self._rotate_command(ea)
            return 0.0, vyaw, False

        self.done = True
        self.phase = "done"
        return 0.0, 0.0, True

    def result(self) -> dict:
        return {**self.error, "corrections": self.corrections, "target": self.target}

    def reopen(self, pose: dict, now: float) -> bool:
        """Re-check the goal after the chassis has stopped.

        Returns False if position and heading are within tolerance. Otherwise
        spends one correction and re-enters translate (position off) or rotate
        (heading off) and returns True. Raises ``PositionResidual`` when the
        correction budget is exhausted.
        """
        _e_fwd, _e_lat, _herr, ea, distance = self.update_error(pose)
        position_ok = distance <= self.position_tolerance
        if position_ok and abs(ea) <= self.angle_tolerance:
            return False
        if self.corrections >= self.max_corrections:
            raise PositionResidual(
                "position_residual",
                "goal drifted outside tolerance after stopping",
                {**self.error, "corrections": self.corrections})
        self.corrections += 1
        self.done = False
        self._transition("rotate" if position_ok else "align", now)
        return True

    # -- internal -------------------------------------------------------

    def _translate_command(self, e_fwd: float, e_lat: float,
                           heading_error: float, distance: float,
                           pose: dict) -> tuple[float, float]:
        psi = wrap(pose["yaw"] - self.yaw0)
        body_error = wrap(self.translation_heading - (self.yaw0 + psi))
        tb = self.travel_bearing
        along = e_fwd * math.cos(tb) + e_lat * math.sin(tb)
        cross = -e_fwd * math.sin(tb) + e_lat * math.cos(tb)
        # Small cross-track correction around the selected diagonal. Unlike
        # re-choosing the target bearing every tick, this cannot flip the
        # chassis direction after a small overshoot.
        cross_heading = clamp(math.atan2(cross, max(abs(along), 0.3)), -0.35, 0.35)
        aim_heading = self.translation_heading + self.travel_sign * cross_heading
        body_error = wrap(aim_heading - pose["yaw"])
        vx_sign = self.travel_sign if along >= 0 else -self.travel_sign
        requested_direction = vx_sign == self.travel_sign
        floor = self.creep_speed if requested_direction else self.reverse_creep_speed
        cap = self.travel_speed if requested_direction else self.reverse_speed

        if distance > self.position_tolerance:
            if abs(body_error) > math.radians(5):
                vx = 0.0
            else:
                vx = vx_sign * self._creep(distance, floor, cap) * max(
                    0.0, math.cos(body_error))
            return vx, self._steer(body_error)

        if distance <= self.aim_position:
            vx = 0.0
        else:
            vx = vx_sign * self._creep(distance, floor, floor)
        return vx, clamp(1.2 * body_error, -self.yaw_speed, self.yaw_speed)

    @staticmethod
    def _creep(error: float, floor: float, cap: float) -> float:
        """Proportional speed for a positive error, floored to beat the dead band."""
        return clamp(0.8 * error, floor, cap)

    def _goal_reached(self, in_tolerance: bool, in_aim: bool, now: float) -> bool:
        """Stop commanding once in the aim band, or after creep_s in tolerance.

        The hold is released if the error leaves the acceptance band again
        (e.g. coasting), so the phase never settles outside tolerance.
        """
        if not in_tolerance:
            self.holding = False
            self.inside_since = None
            return False
        if in_aim:
            self.holding = True
        if self.inside_since is None:
            self.inside_since = now
        if now - self.inside_since >= self.creep_s:
            self.holding = True
        return self.holding

    def _steer(self, error: float) -> float:
        if abs(error) <= math.radians(2):
            return 0.0
        magnitude = max(self.min_yaw_speed, 1.2 * abs(error))
        return math.copysign(min(self.yaw_speed, magnitude), error)

    def _rotate_command(self, error: float) -> float:
        magnitude = max(self.min_yaw_speed, 1.2 * abs(error))
        return math.copysign(min(self.yaw_speed, magnitude), error)

    def _settled(self, pose: dict, now: float) -> bool:
        if (pose["speed"] > self.STOP_SPEED
                or pose["angular_speed"] > self.STOP_YAW_RATE):
            self.settle_since = None
            return False
        if self.settle_since is None:
            self.settle_since = pose["odom_stamp"]
        return pose["odom_stamp"] - self.settle_since >= self.settle_s

    def _progress(self, score: float, now: float) -> None:
        if score < self.best - 0.005:
            self.best = score
            self.progress_time = now
        if now - self.progress_time > self.stall_s:
            raise ControllerStalled(
                "stalled", f"no progress in {self.phase} for {self.stall_s:.1f}s",
                {**self.error, "best": self.best})

    def _transition(self, phase: str, now: float) -> None:
        self.phase = phase
        self.settle_since = None
        self.holding = False
        self.inside_since = None
        self.best = float("inf")
        self.progress_time = now
        self.error["phase"] = phase
