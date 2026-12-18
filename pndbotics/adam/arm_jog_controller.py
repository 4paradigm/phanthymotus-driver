"""Shared Adam jog state machine. No DDS setup or hardware defaults."""

from dataclasses import dataclass
import secrets
from typing import Protocol

from arm_jog_feedback import DOF, RealLowState, finite_number, uint32_advanced
from arm_jog_motion import Arrival, arm_indices, non_target_motion, plan_jog, valid_feedback


class JogActuator(Protocol):
    def acquire(self, owner: str) -> bool: ...
    def owns(self, owner: str) -> bool: ...
    def release(self, owner: str) -> None: ...
    def write(self, owner: str, positions: tuple[float, ...]) -> bool: ...


class ConfirmedJogActuator(JogActuator, Protocol):
    def release(self, owner: str, *, fault: str | None = None) -> None: ...
    def release_confirmed(self, owner: str) -> bool: ...


@dataclass(frozen=True)
class MotionPolicy:
    """Explicit limits and thresholds supplied by the caller."""

    limits_rad: tuple[tuple[float, float], ...]
    max_step_rad: float
    command_speed_rad_s: float
    max_cycle_s: float
    feedback_age_s: float
    motion_timeout_s: float
    release_timeout_s: float
    target_tracking_rad: float
    hold_position_rad: float
    hold_speed_rad_s: float
    arrival_position_rad: float
    arrival_speed_rad_s: float
    arrival_samples: int
    arrival_time_s: float

    def __post_init__(self):
        tolerances = (
            self.max_step_rad, self.command_speed_rad_s, self.max_cycle_s, self.feedback_age_s,
            self.motion_timeout_s, self.release_timeout_s, self.target_tracking_rad,
            self.hold_position_rad, self.hold_speed_rad_s, self.arrival_position_rad,
            self.arrival_speed_rad_s, self.arrival_time_s,
        )
        if (not all(finite_number(v) and v > 0 for v in tolerances)
                or not finite_number(self.command_speed_rad_s * self.max_cycle_s)
                or self.arrival_position_rad > self.target_tracking_rad
                or type(self.arrival_samples) is not int or self.arrival_samples < 2):
            raise ValueError("invalid motion policy")
        if len(self.limits_rad) != DOF or any(
            not finite_number(lo) or not finite_number(hi) or lo >= hi for lo, hi in self.limits_rad
        ):
            raise ValueError("invalid motion joint limits")


@dataclass(frozen=True)
class MotionInterlocks:
    """Independent evidence tied to one feedback sample and a validity deadline."""

    sequence: int
    valid_until: float
    mode_allowed: bool
    motion_authorized: bool
    device_healthy: bool

    def problem(self, sample, now):
        if (self.sequence != sample.sequence or not finite_number(self.valid_until)
                or now >= self.valid_until):
            return "interlocks_unverified"
        if self.mode_allowed is not True:
            return "mode_not_allowed"
        if self.device_healthy is not True:
            return "device_health_unverified"
        if self.motion_authorized is not True:
            return "motion_not_authorized"
        return None


class JogMotionController:
    """Shared single-caller controller. Transport and interlocks are supplied separately."""

    def __init__(self, joint_order, policy: MotionPolicy, *, clock, actuator: ConfirmedJogActuator,
                 right_only=False, hold_on_ready=False):
        self.indices = arm_indices(joint_order)
        if right_only:
            self.indices = {name: index for name, index in self.indices.items() if name.endswith("_Right")}
        self._hold_on_ready = hold_on_ready
        self.joint_order = tuple(joint_order)
        self.policy = policy
        self.clock = clock
        self._actuator = actuator
        self.state = "IDLE"
        self.owner = self.sample = self.command = None
        self.plan = self.arrival = None
        self.command_generated = self.measured_arrival = self.released = False
        self.initial_hold_pending = False
        self.anomalies = ()
        self.fault = self.release_error = None
        self.feedback_error = None
        self._last_frame_at = self._motion_deadline = self._release_deadline = None
        self._released_at = None

    def _accept(self, sample):
        if sample is None:
            return None
        if not isinstance(sample, RealLowState) or not valid_feedback(sample):
            return "feedback_invalid"
        if self.sample is None or (
            uint32_advanced(sample.sequence, self.sample.sequence)
            and sample.received_at > self.sample.received_at
        ):
            self.sample = sample
        return None

    def _interlock_problem(self, now, interlocks):
        sample = self.sample
        if sample is None:
            return "feedback_missing"
        if not 0 <= now - sample.received_at <= self.policy.feedback_age_s:
            return "feedback_stale"
        if any(not lo <= q <= hi for q, (lo, hi) in zip(sample.q, self.policy.limits_rad)):
            return "measured_joint_limit"
        if not isinstance(interlocks, MotionInterlocks):
            return "interlocks_unverified"
        return interlocks.problem(sample, now)

    def prepare(self, sample, interlocks):
        if self.state != "IDLE":
            return "not_idle"
        now = self.clock()
        # Require a new observation for every takeover, even across releases.
        if sample is None:
            return "feedback_missing"
        previous = self.sample
        self.feedback_error = self._accept(sample)
        problem = self.feedback_error or self._interlock_problem(now, interlocks)
        if problem:
            return problem
        if self._released_at is not None and self.sample.received_at <= self._released_at:
            return "feedback_before_release"
        if self.sample is previous:
            return "feedback_replayed"
        if any(abs(dq) > self.policy.hold_speed_rad_s for dq in self.sample.dq):
            return "body_not_still"
        owner = secrets.token_hex(16)
        try:
            acquired = self._actuator.acquire(owner)
        except Exception:
            self.owner = owner
            self._begin_release(now, "acquire_failed")
            return self.fault
        if acquired is not True:
            return "resource_busy"
        self.owner, self.command = owner, self.sample.q
        self.plan = self.arrival = None
        self.command_generated = self.measured_arrival = self.released = False
        self.initial_hold_pending = self._hold_on_ready
        self.anomalies = ()
        self._last_frame_at = self.clock()
        self.state = "READY"
        return None

    def jog(self, joint, delta_rad, interlocks):
        if self.state not in ("READY", "HOLDING"):
            return "not_ready"
        if self.initial_hold_pending:
            return "initial_hold_pending"
        now = self.clock()
        problem = self._active_problem(now, interlocks)
        if problem:
            self._begin_release(now, problem)
            return problem
        if not isinstance(joint, str) or joint not in self.indices:
            return "invalid_joint"
        index = self.indices[joint]
        lo, hi = self.policy.limits_rad[index]
        try:
            self.plan = plan_jog(index, delta_rad, self.sample.q, lo, hi, self.policy.max_step_rad)
        except ValueError as exc:
            return str(exc)
        self.command_generated = self.measured_arrival = False
        self.arrival = None
        self._last_frame_at = now
        self._motion_deadline = now + self.policy.motion_timeout_s
        self.state = "MOVING"
        return None

    def _active_problem(self, now, interlocks):
        try:
            owns = self._actuator.owns(self.owner)
        except Exception:
            return "authority_unavailable"
        if owns is not True:
            return "authority_lost"
        problem = self._interlock_problem(now, interlocks)
        if problem:
            return problem
        index = self.plan.index if self.plan else None
        self.anomalies = non_target_motion(self.sample, self.command, index,
                                           self.policy.hold_position_rad, self.policy.hold_speed_rad_s)
        if self.anomalies:
            return "non_target_motion"
        if index is not None and abs(self.sample.q[index] - self.command[index]) > self.policy.target_tracking_rad:
            return "target_tracking_error"
        if self.state == "HOLDING" and (
            abs(self.sample.q[index] - self.command[index]) > self.policy.hold_position_rad
            or abs(self.sample.dq[index]) > self.policy.hold_speed_rad_s
        ):
            return "target_hold_lost"
        return None

    def tick(self, sample, interlocks):
        now = self.clock()
        if self._release_deadline is not None:
            self._poll_release(now)
            return
        if self.state not in ("READY", "MOVING", "HOLDING"):
            return
        self.feedback_error = self._accept(sample)
        problem = self.feedback_error or self._active_problem(now, interlocks)
        if problem:
            self._begin_release(now, problem)
            return
        if self.state == "READY":
            if self._hold_on_ready:
                self._write_frame(now)
            return
        if self.state == "MOVING" and now >= self._motion_deadline:
            self._begin_release(now, "motion_timeout")
            return
        if self.state == "MOVING" and self.command_generated and self.arrival.observe(self.sample, self.plan, self.policy):
            self.measured_arrival = True
            self.state = "HOLDING"
        self._write_frame(now)

    def _write_frame(self, now):
        dt = now - self._last_frame_at
        if not 0 <= dt <= self.policy.max_cycle_s:
            self._begin_release(now, "cycle_timing_invalid")
            return
        if dt == 0:
            return
        frame = self.command if self.plan is None else self.plan.next_frame(self.command, dt * self.policy.command_speed_rad_s)
        if self.plan and not self.command_generated and frame[self.plan.index] == self.plan.target:
            self.command_generated = True
            self.arrival = Arrival(self.sample.sequence)
        try:
            written = self._actuator.write(self.owner, frame)
        except Exception:
            written = False
        if written is not True:
            self._begin_release(now, "write_failed")
            return
        self.initial_hold_pending = False
        self._last_frame_at, self.command = now, frame

    def stop(self):
        if self.state in ("READY", "MOVING", "HOLDING"):
            self._begin_release(self.clock())

    def fail(self, problem):
        if self.state in ("READY", "MOVING", "HOLDING"):
            self._begin_release(self.clock(), problem)

    @property
    def release_pending(self):
        return self._release_deadline is not None

    def _begin_release(self, now, problem=None):
        self.fault = problem
        self.state = "FAULT" if problem else "STOPPING"
        self._release_deadline = now + self.policy.release_timeout_s
        try:
            self._actuator.release(self.owner, fault=problem)
        except Exception:
            self.release_error = "release_request_failed"
            self.state = "FAULT"

    def _poll_release(self, now):
        if now >= self._release_deadline:
            self.mark_release_timeout()
        try:
            confirmed = self._actuator.release_confirmed(self.owner)
        except Exception:
            self.release_error = self.release_error or "release_status_unavailable"
            self.state = "FAULT"
            return
        if confirmed is True:
            self.released = True
            self._released_at = now
            self._release_deadline = self.owner = None
            self.state = "FAULT" if self.fault or self.release_error else "IDLE"

    def mark_release_timeout(self):
        self.release_error = self.release_error or "release_unconfirmed"
        self.state = "FAULT"
