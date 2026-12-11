"""Offline-only jog state machine. The only command output is an in-memory log."""

from dataclasses import dataclass
import secrets

from arm_jog import JogActuator
from arm_jog_feedback import DOF, RealLowState, finite_number, uint32_advanced
from arm_jog_motion import Arrival, arm_indices, non_target_motion, plan_jog, valid_feedback


@dataclass(frozen=True)
class OfflinePolicy:
    """Explicit test inputs, with no production defaults or hardware approval."""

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
            raise ValueError("invalid offline policy")
        if len(self.limits_rad) != DOF or any(
            not finite_number(lo) or not finite_number(hi) or lo >= hi for lo, hi in self.limits_rad
        ):
            raise ValueError("invalid offline joint limits")


@dataclass(frozen=True)
class SimulatedInterlocks:
    """Independent fixture evidence. No inference from PAC, tick or raw motor codes."""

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


class RecordingJogActuator:
    """JogActuator test double with a separately observable release acknowledgement."""

    def __init__(self):
        self.owner = None
        self.frames = []
        self.release_requests = []
        self.fail_write = False
        self.fail_release = False
        self._released = None

    def acquire(self, owner):
        if self.owner is not None:
            return False
        self.owner, self._released = owner, None
        return True

    def owns(self, owner):
        return self.owner == owner and owner not in self.release_requests

    def write(self, owner, positions):
        if not self.owns(owner) or self.fail_write:
            return False
        self.frames.append(positions)
        return True

    def release(self, owner):
        self.release_requests.append(owner)
        if self.fail_release:
            raise RuntimeError("fixture release request failed")

    def acknowledge_release(self, owner):
        if owner not in self.release_requests or self.owner not in (None, owner):
            return False
        self.owner, self._released = None, owner
        return True

    def release_confirmed(self, owner):
        return self._released == owner


class OfflineJogController:
    """Single-caller deterministic controller, deliberately absent from driver assembly."""

    def __init__(self, joint_order, policy: OfflinePolicy, *, clock):
        self.indices = arm_indices(joint_order)
        self.joint_order = tuple(joint_order)
        self.policy = policy
        self.clock = clock
        self.recorder = RecordingJogActuator()
        self._actuator: JogActuator = self.recorder
        self.state = "IDLE"
        self.owner = self.sample = self.command = None
        self.plan = self.arrival = None
        self.command_generated = self.measured_arrival = self.released = False
        self.anomalies = ()
        self.fault = self.release_error = None
        self.feedback_error = None
        self._last_frame_at = self._motion_deadline = self._release_deadline = None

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
        if not isinstance(interlocks, SimulatedInterlocks):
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
        if self.sample is previous:
            return "feedback_replayed"
        if any(abs(dq) > self.policy.hold_speed_rad_s for dq in self.sample.dq):
            return "body_not_still"
        owner = secrets.token_hex(16)
        if not self._actuator.acquire(owner):
            return "resource_busy"
        self.owner, self.command = owner, self.sample.q
        self.plan = self.arrival = None
        self.command_generated = self.measured_arrival = self.released = False
        self.anomalies = ()
        self.state = "READY"
        return None

    def jog(self, joint, delta_rad, interlocks):
        if self.state not in ("READY", "HOLDING"):
            return "not_ready"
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
        if not self._actuator.owns(self.owner):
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
        frame = self.plan.next_frame(self.command, dt * self.policy.command_speed_rad_s)
        if not self.command_generated and frame[self.plan.index] == self.plan.target:
            self.command_generated = True
            self.arrival = Arrival(self.sample.sequence)
        if not self._actuator.write(self.owner, frame):
            self._begin_release(now, "write_failed")
            return
        self._last_frame_at, self.command = now, frame

    def stop(self):
        if self.state in ("READY", "MOVING", "HOLDING"):
            self._begin_release(self.clock())

    def _begin_release(self, now, problem=None):
        self.fault = problem
        self.state = "FAULT" if problem else "STOPPING"
        self._release_deadline = now + self.policy.release_timeout_s
        try:
            self._actuator.release(self.owner)
        except RuntimeError:
            self.release_error = "release_request_failed"
            self.state = "FAULT"

    def _poll_release(self, now):
        if now >= self._release_deadline:
            self.release_error = self.release_error or "release_unconfirmed"
            self.state = "FAULT"
        if self.recorder.release_confirmed(self.owner):
            self.released = True
            self._release_deadline = self.owner = None
            self.state = "FAULT" if self.fault or self.release_error else "IDLE"

    def diagnostic(self, joint):
        index = self.indices[joint]
        sample = self.sample
        age = self.clock() - sample.received_at if sample is not None else None
        fresh = not self.feedback_error and age is not None and 0 <= age <= self.policy.feedback_age_s
        target = self.plan.target if self.plan and self.plan.index == index else None
        measured = sample.q[index] if fresh else None
        return {
            "state": self.state,
            "authority": "release_pending" if self._release_deadline is not None else
                         "released" if self.released else "simulated" if self.owner else "none",
            "command_generated": self.command_generated, "measured_arrival": self.measured_arrival,
            "holding": self.state == "HOLDING", "released": self.released,
            "fault": self.fault, "release_error": self.release_error,
            "joint": joint, "q_rad": measured, "target_rad": target,
            "error_rad": target - measured if measured is not None and target is not None else None,
            "dq_rad_s": sample.dq[index] if fresh else None,
            "tau_est_nm": sample.tau_est[index] if fresh else None,
            "feedback_sequence": sample.sequence if fresh else None,
            "feedback_age_ms": age * 1000 if age is not None else None,
            "lowstate_mode_pr": sample.mode_pr if fresh else None,
            "motor_mode": sample.motor_modes[index] if fresh else None,
            "motor_state": sample.motor_states[index] if fresh else None,
            "non_target_joints": [self.joint_order[i] for i in self.anomalies],
        }
