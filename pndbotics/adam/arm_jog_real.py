"""Server-side right arm session and the vendor integration contract."""

import math
from typing import Protocol

from arm_jog_controller import ConfirmedJogActuator, JogMotionController, MotionInterlocks, MotionPolicy
from arm_jog_feedback import RealLowState, finite_number


class VendorJogBackend(ConfirmedJogActuator, Protocol):
    """Supplied by trusted driver assembly after device verification.

    Calls must be bounded. An unsuccessful acquire must leave control untouched.
    Write checks live ownership at the transport boundary. Release requests the
    confirmed device-specific stop/handoff, and its acknowledgement is separate.
    Policies, timing, verified feedback age and safety evidence come from this
    adapter. A local DDS match and PAC mode alone are insufficient evidence.
    """

    motion_policy: MotionPolicy
    period_s: float
    lease_s: float

    def interlocks(self, sample: RealLowState | None) -> MotionInterlocks | None: ...


class RealJogSession:
    """Accessed under the card's lock by MCP dispatch and the feedback loop."""

    def __init__(self, joint_order, joints, backend: VendorJogBackend, *, clock):
        if (not finite_number(backend.period_s) or not 0 < backend.period_s <= backend.motion_policy.max_cycle_s
                or not finite_number(backend.lease_s) or not backend.period_s < backend.lease_s):
            raise ValueError("invalid vendor jog timing")
        self.clock = clock
        self.backend = backend
        self.period_s = backend.period_s
        self.joints = joints
        self.motion = JogMotionController(joint_order, backend.motion_policy, clock=clock,
                                          actuator=backend, right_only=True, hold_on_ready=True)
        self.session_id = None
        self.sequence = 0
        self.deadline = None

    def _evidence(self, sample):
        try:
            return self.backend.interlocks(sample)
        except Exception:
            return None

    def _renew(self):
        self.deadline = self.clock() + self.backend.lease_s

    def _expire(self):
        if self.session_id is not None and self.clock() >= self.deadline:
            self.stop("session_timeout")

    def stop(self, fault=None):
        self.session_id = self.deadline = None
        if fault:
            self.motion.fail(fault)
        else:
            self.motion.stop()

    def tick(self, sample, feedback_error=None):
        self._expire()
        if feedback_error:
            self.stop(feedback_error)
            sample = None
        evidence = self._evidence(sample) if self.session_id is not None or self.motion.release_pending else None
        self._expire()
        self.motion.tick(sample, evidence)
        if self.motion.state == "FAULT":
            self.session_id = self.deadline = None

    def dispatch(self, action, args, sample, feedback_error):
        self._expire()
        if action == "prepare":
            if feedback_error:
                return feedback_error
            if self.motion.state != "IDLE":
                return "not_idle"
            error = self.motion.prepare(sample, self._evidence(sample))
            if error is None:
                self.session_id = self.motion.owner
                self.sequence = 0
                self._renew()
            return error
        if action not in ("jog", "renew", "stop"):
            return "invalid_action"
        if self.session_id is None or args.get("session_id") != self.session_id:
            return "invalid_session"
        if action == "stop":
            self.stop()
            return None
        if feedback_error:
            self.stop(feedback_error)
            return feedback_error
        sequence = args.get("seq")
        if type(sequence) is not int or sequence <= self.sequence:
            return "stale_request"
        if action == "renew":
            self.sequence = sequence
            self._renew()
            return None
        joint, delta = args.get("joint"), args.get("delta_deg")
        if not isinstance(joint, str) or joint not in self.joints or not finite_number(delta):
            return "invalid_input"
        evidence = self._evidence(sample)
        self._expire()
        if self.session_id is None:
            return "invalid_session"
        error = self.motion.jog(self.joints[joint], math.radians(delta), evidence)
        if self.motion.state == "FAULT":
            self.session_id = self.deadline = None
        if error is None:
            self.sequence = sequence
            self._renew()
        return error
