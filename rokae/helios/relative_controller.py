"""Feedback-driven translation, turn and settled endpoint correction."""

from dataclasses import dataclass
import math

from .chassis_startup import START_GRACE_S, motion_start_reason
from .relative_feedback import AlignedFeedback, rotate_xy

POS_TOL = 0.03
YAW_TOL = math.radians(1.5)
# Two measured braking windows needed about 1.55 and 1.93 s including quiet time.
SETTLE_LIMIT_S = 3.0
QUIET_WINDOW_S = 0.30
# Resolution floors above three sigma of the stationary laser capture (all zero).
QUIET_DISTANCE_M = 0.005
QUIET_ANGLE_RAD = math.radians(0.4)
QUIET_SPEED_M_S = 0.01
QUIET_RATE_RAD_S = math.radians(0.5)
ZERO = (0.0, 0.0, 0.0)


@dataclass(frozen=True)
class Limits:
    linear: float = 0.3
    angular: float = 30.0  # degrees/s
    linear_accel: float = 0.4
    angular_accel: float = 45.0
    linear_decel: float = 0.25
    angular_decel: float = 29.0
    corrections: int = 5

    def __post_init__(self):
        for value in (
            self.linear,
            self.angular,
            self.linear_accel,
            self.angular_accel,
            self.linear_decel,
            self.angular_decel,
        ):
            if not math.isfinite(value) or value <= 0:
                raise ValueError("relative motion speeds and accelerations must be positive and finite")
        if type(self.corrections) is not int or not 0 <= self.corrections <= 20:
            raise ValueError("relative_max_corrections must be an integer in [0, 20]")

    def budget(self, x, y, yaw_deg):
        # Includes steering, settling, approaches and bounded corrective pulses.
        return math.ceil(
            22
            + 2
            * (
                math.hypot(x, y) / self.linear
                + abs(yaw_deg) / self.angular
                + self.linear / self.linear_accel
                + self.angular / self.angular_accel
            )
            + START_GRACE_S
            + 2 * SETTLE_LIMIT_S
            + (1 + SETTLE_LIMIT_S) * self.corrections
        )


class MotionEnded(Exception):
    pass


class Controller:
    def __init__(
        self,
        feedback,
        limits,
        clock,
        sleep,
        send,
        cancelled,
        blocked,
        progress,
        period=0.02,
    ):
        self.feed = AlignedFeedback(feedback)
        self.limits = limits
        self.clock, self.sleep, self.send = clock, sleep, send
        self.cancelled, self.blocked, self.progress = cancelled, blocked, progress
        self.period = period
        self.start = self.pose = self.target = None
        self.source = self.confidence = self.velocity = None
        self.phase = "starting"
        self.since = clock()
        self.times = {}
        self.count = 0
        self.next_report = 0
        self.sources = []
        self.brakes = []
        self.first_drive = None
        self.start_reason = None
        self.start_delay_s = None

    def _phase(self, name):
        now = self.clock()
        self.times[self.phase] = self.times.get(self.phase, 0) + now - self.since
        self.phase, self.since, self.next_report = name, now, 0

    def result(self, reason):
        error = None
        if self.pose and self.target:
            dx = self.target.x - self.pose.x
            dy = self.target.y - self.pose.y
            forward, left = rotate_xy(dx, dy, -self.start.yaw)
            error = dict(
                position_m=math.hypot(dx, dy),
                forward_m=forward,
                left_m=left,
                yaw_deg=math.degrees(self.target.yaw - self.pose.yaw),
            )
        times = dict(self.times)
        times[self.phase] = times.get(self.phase, 0) + self.clock() - self.since
        return dict(
            phase=self.phase,
            **({"braking": list(self.brakes)} if reason else {}),
            start_reason=self.start_reason,
            start_delay_s=self.start_delay_s,
            phases=times,
            corrections=self.count,
            stop_reason=reason,
            pose_source=self.source,
            pose_sources=list(self.sources),
            confidence=self.confidence,
            frame=self.feed.origin_frame,
            start_pose=self.start.record() if self.start else None,
            target=self.target.record() if self.target else None,
            final_pose=self.pose.record() if self.pose else None,
            error=error,
        )

    def _guard(self):
        if self.cancelled():
            raise MotionEnded("cancelled")
        starting = (
            self.first_drive is not None
            and self.start_reason is None
            and self.phase
            in (
                "starting",
                "translate",
                "translate_approach",
                "rotate",
                "rotate_approach",
            )
            and self.clock() - self.first_drive < START_GRACE_S
        )
        if self.blocked(starting=starting):
            raise MotionEnded("chassis_exception")
        if self.clock() >= self.deadline:
            raise MotionEnded("timeout")

    def _read(self):
        self._guard()
        reading = self.feed.read()
        if reading is None:
            raise MotionEnded("feedback_unavailable")
        self.pose, self.source, self.confidence, self.velocity, self.pose_time = reading
        if self.source not in self.sources:
            self.sources.append(self.source)
        if self.target and self.clock() >= self.next_report:
            self.progress(self.result(None))
            self.next_report = self.clock() + 0.2

    def _command(self, command):
        self._guard()
        if not self.send(*command):
            raise MotionEnded("speed_command_failed")
        self.sleep(self.period)

    def _errors(self):
        return self.target.relative_to(self.pose)

    def _settle(self):
        brake = {
            "after_phase": self.phase,
            "speed_m_s": self.velocity.speed,
            "yaw_rate_deg_s": math.degrees(self.velocity.angular_speed),
        }
        before = self.pose
        self.brakes.append(brake)
        self._phase("settle")
        quiet = None
        while self.clock() - self.since < SETTLE_LIMIT_S:
            self._command(ZERO)
            self._read()
            coast = self.pose.relative_to(before)
            brake.update(
                wait_s=self.clock() - self.since,
                coast_m=math.hypot(coast.x, coast.y),
                coast_yaw_deg=math.degrees(coast.yaw),
                settled=False,
            )
            observed = min(self.pose_time, self.velocity.received)
            if (
                observed > self.since
                and self.velocity.speed < QUIET_SPEED_M_S
                and self.velocity.angular_speed < QUIET_RATE_RAD_S
            ):
                if quiet is None:
                    quiet = observed, self.pose
                drift = self.pose.relative_to(quiet[1])
                if math.hypot(drift.x, drift.y) > QUIET_DISTANCE_M or abs(drift.yaw) > QUIET_ANGLE_RAD:
                    quiet = observed, self.pose
                if observed - quiet[0] >= QUIET_WINDOW_S and not self.feed.aligning:
                    brake["settled"] = True
                    return
            else:
                quiet = None
        raise MotionEnded("not_settled")

    def _drive(self, angular, goal_yaw):
        phase = "rotate" if angular else "translate"
        self._phase(phase)
        lim = self.limits
        if angular:
            cap, accel, decel = map(math.radians, (lim.angular, lim.angular_accel, lim.angular_decel))
            inner, approach, minimum = YAW_TOL * 0.55, math.radians(25), math.radians(2)
        else:
            cap, accel, decel = lim.linear, lim.linear_accel, lim.linear_decel
            inner, approach, minimum = POS_TOL * 0.55, 0.28, 0.02
        best, progress_at, ramp = math.inf, self.clock(), 0.0
        initial_sign = None
        while True:
            self._read()
            err = self._errors()
            yaw = goal_yaw - self.pose.yaw
            remaining = abs(yaw) if angular else math.hypot(err.x, err.y)
            if remaining < approach and self.phase == phase:
                self._phase(phase + "_approach")
            if initial_sign is None:
                initial_sign = math.copysign(1, yaw)
            if remaining <= inner or (angular and yaw * initial_sign < 0):
                return
            if self.start_reason is None:
                elapsed = self.clock() - self.first_drive
                moved = self.pose.relative_to(self.start)
                goal = self.target.relative_to(self.start)
                self.start_reason = motion_start_reason(
                    moved.x,
                    moved.y,
                    math.degrees(moved.yaw),
                    0 if angular else goal.x,
                    0 if angular else goal.y,
                    goal.yaw if angular else 0,
                )
                if elapsed >= START_GRACE_S and not self.start_reason:
                    self.start_reason = "grace"
                if self.start_reason:
                    self.start_delay_s = elapsed
                progress_at = self.clock()
            if best - remaining > inner / 4:
                best, progress_at = remaining, self.clock()
            if self.clock() - progress_at > 5.0:
                raise MotionEnded("no_progress")
            speed = self.velocity.angular_speed if angular else self.velocity.speed
            braking = math.sqrt(2 * decel * max(0.0, remaining - inner / 2))
            ramp = min(cap, ramp + accel * self.period, braking)
            # For translation, start tapering while there is still room for
            # both the next laser sample and the coast at the measured speed.
            lead_s = max(0.0, self.clock() - self.pose_time) + 0.1
            stopping_distance = speed * (lead_s + speed / (2 * decel))
            drive_distance = remaining if angular else max(0.0, remaining - stopping_distance)
            request = min(ramp, max(minimum, 0.85 * drive_distance))
            if not self.start_reason:
                request = min(request, math.radians(6) if angular else 0.06)
            ramp = request
            # Actual speed can exceed the setpoint. Remove drive ahead of the goal
            # and measure the full coast before choosing a correction.
            if stopping_distance >= remaining and remaining < approach:
                return
            if angular:
                command = (0.0, 0.0, math.copysign(request, yaw))
            else:
                vy = request * err.y / remaining if self.lateral else 0.0
                hold = max(
                    -math.radians(lim.angular),
                    min(math.radians(lim.angular), 1.5 * yaw),
                )
                command = (request * err.x / remaining, vy, hold)
            self._command(command)

    def _correct(self):
        # Estimate each type of pulse from its own measured settled response.
        rates = {}
        while True:
            e = self._errors()
            distance = math.hypot(e.x, e.y)
            if distance <= POS_TOL and abs(e.yaw) <= YAW_TOL:
                return
            if self.count >= self.limits.corrections:
                raise MotionEnded("tolerance_not_reached")
            angular = abs(e.yaw) > YAW_TOL
            remaining = abs(e.yaw) if angular else distance
            if angular:
                speed = math.radians(min(7.0, self.limits.angular))
                command = (0, 0, math.copysign(speed, e.yaw))
            else:
                speed = min(0.07, self.limits.linear)
                command = (
                    speed * e.x / distance,
                    speed * e.y / distance if self.lateral else 0.0,
                    0,
                )
                if not self.lateral and abs(e.x) < 0.005:
                    raise MotionEnded("tolerance_not_reached")
            self._phase("correct_yaw" if angular else "correct_position")
            self.count += 1
            duration = min(0.8, max(0.08, 0.7 * remaining / rates.get(angular, speed)))
            before = self.pose
            while self.clock() - self.since < duration:
                self._read()
                self._command(command)
            self._settle()
            change = self.pose.relative_to(before)
            measured = abs(change.yaw) if angular else math.hypot(change.x, change.y)
            rates[angular] = max(speed / 4, min(4 * speed, measured / duration))

    def run(self, x, y, yaw_deg, lateral, timeout):
        self.lateral, self.deadline = lateral, self.clock() + timeout
        if x or y or yaw_deg:
            self.first_drive = self.clock()
        try:
            self._read()
            self.start = self.pose
            self.target = self.start.compose(x, y, math.radians(yaw_deg))
            if x or y:
                self._drive(False, self.start.yaw)
                self._settle()
            if yaw_deg:
                segments = math.ceil(abs(yaw_deg) / 150)
                for n in range(1, segments + 1):
                    self._drive(True, self.start.yaw + math.radians(yaw_deg) * n / segments)
                self._settle()
            if not (x or y or yaw_deg):
                self._settle()
            self._correct()
            return "completed", self.result("target_reached")
        except MotionEnded as exc:
            reason = str(exc)
            return ("cancelled" if reason == "cancelled" else "error"), self.result(reason)
