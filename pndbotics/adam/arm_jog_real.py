"""Permission, lease and handoff for an ArmControlPlugin elbow session.

All methods run under the arm controller's existing lock. The controller owns
the feedback reader, interpolation, measured arrival and the only DDS writer.
"""

import math
import secrets

from arm_jog_feedback import finite_number
from arm_jog_motion import non_target_motion


class RealJogSession:
    def __init__(self, control, site):
        self.control = control
        self.site = site
        self.policy = site.motion_policy
        if not math.isclose(site.period_s, 1 / control._rate_hz):
            raise ValueError("arm_control rate differs from the reviewed site period")
        self.state = "IDLE"
        self.session_id = self.deadline = self.motion_deadline = None
        self.sequence = 0
        self.consumed = self.released = False
        self.fault = self.release_error = self.handoff_state = None
        self.initial_hold_pending = False
        self.last_write = self.release_deadline = None
        self.stop_confirmed = False
        self.index = control._joint_index("elbow_Right")

    @property
    def owns(self):
        return self.control._jog is self

    @property
    def authorized(self):
        return (not self.consumed or self.session_id is not None) and self.site.decision() == "authorized"

    @staticmethod
    def _modes(sample):
        return sample.mode_pr, sample.motor_modes, sample.motor_states

    def feedback_problem(self, now):
        arm = self.control
        problem = arm._feedback_problem(now)
        if problem:
            return problem
        if now - arm._sample.received_at > self.policy.feedback_age_s:
            return "feedback_stale"
        return None

    def _check_pose(self, now, *, acquiring=False):
        arm, policy = self.control, self.policy
        problem = self.feedback_problem(now)
        if problem:
            return problem
        sample = arm._sample
        if any(not lo <= q <= hi for q, (lo, hi) in zip(sample.q, policy.limits_rad)):
            return "measured_joint_limit"
        if acquiring:
            if any(abs(dq) > policy.hold_speed_rad_s for dq in sample.dq):
                return "body_not_still"
            return None
        if self._modes(sample) != self.modes:
            return "device_health_unverified"
        if non_target_motion(sample, self.snapshot, self.index, policy.hold_position_rad, policy.hold_speed_rad_s):
            return "non_target_motion"
        error = abs(sample.q[self.index] - arm._seg_current[self.index])
        if error > policy.target_tracking_rad:
            return "target_tracking_error"
        if self.state in ("READY", "HOLDING") and (
                error > policy.hold_position_rad or abs(sample.dq[self.index]) > policy.hold_speed_rad_s):
            return "target_hold_lost"
        return None

    def prepare(self):
        arm = self.control
        if self.state != "IDLE" or arm._jog is not None or arm._active or arm._streaming or arm._writing:
            return "resource_busy"
        if not self.authorized:
            return "site_authorization_pending"
        problem = self._check_pose(arm._clock(), acquiring=True)
        if problem:
            return problem
        if (arm._last_error or not arm._state_ready.is_set() or arm._release_started_at is not None
                or arm._stop_event.is_set()):
            return "not_ready"
        try:
            self.site.check_sdk()
            if not arm.ensure_arm_writer():
                return "vendor_adapter_unavailable"
        except Exception:
            return "acquire_failed"
        now = arm._clock()
        # Channel discovery can take time. Never acquire from an expired sample.
        problem = self._check_pose(now, acquiring=True)
        if problem or not self.authorized:
            return problem or "site_authorization_pending"
        self.session_id = secrets.token_hex(16)
        self.consumed = self.initial_hold_pending = True
        self.deadline = now + self.site.lease_s
        self.last_write = now
        self.state = "READY"
        self.snapshot = arm._sample.q
        self.modes = self._modes(arm._sample)
        arm.begin_elbow_jog(self)
        return None

    def dispatch(self, action, args):
        if action == "prepare":
            return self.prepare()
        if action not in ("stop", "renew", "jog"):
            return "invalid_action"
        if self.session_id is None or args.get("session_id") != self.session_id:
            return "invalid_session"
        if action == "stop":
            self.stop()
            return None
        if action == "jog" and self.control._writing:
            if not self.control._write_result.wait_for(lambda: not self.control._writing, timeout=0.15):
                return "resource_busy"
            if not self.session_id or self.session_id != args["session_id"]:
                return "invalid_session"
        if not self.check(self.control._clock()):
            return self.fault or "invalid_session"
        seq = args.get("seq")
        if type(seq) is not int or seq <= self.sequence:
            return "stale_request"
        if action == "jog":
            delta = args.get("delta_deg")
            if args.get("joint") != "right_elbow" or not finite_number(delta) or abs(delta) != 1:
                return "invalid_input"
            if self.initial_hold_pending:
                return "initial_hold_pending"
            if self.state not in ("READY", "HOLDING"):
                return "not_ready"
            if self.state == "HOLDING" and not self.control._settled_locked(self.control._clock()):
                return "not_ready"
            error = self.control.jog_relative(self, delta)
            if error:
                return error
        self.sequence = max(self.sequence, seq)
        self.deadline = self.control._clock() + self.site.lease_s
        return None

    def stop(self, fault=None):
        if not self.owns:
            return
        self.session_id = self.deadline = None
        self.initial_hold_pending = False
        arm = self.control
        arm._stable_since = None
        if self.release_deadline is None:
            now = arm._clock()
            self.release_deadline = now + self.policy.release_timeout_s
            arm._release_started_at = now
            self.state, self.handoff_state = "STOPPING", "ramping"
        if fault:
            self.fault = self.fault or fault
            self.state = "FAULT"
        if (self.fault or not arm._has_output) and not arm._writing:
            self._close_stream()
        arm._write_result.notify_all()

    def _close_stream(self):
        if self.handoff_state == "stream_closed":
            return
        self.handoff_state = "stream_closed"
        if not self.control.suspend_arm_writer():
            self.release_error = "release_request_failed"
            self.state = "FAULT"

    def check(self, now):
        """Called every writer cycle, even while waiting for site handoff."""
        arm = self.control
        if self.released:
            return False
        decision = self.site.decision()
        if self.release_deadline is not None:
            if now >= self.release_deadline and not self.release_error:
                self.release_error = "release_unconfirmed"
                self.state = "FAULT"
            if self.fault or self.release_error or decision != "authorized" or not arm._has_output:
                if decision == "stop_stream":
                    if self.handoff_state not in ("damping", "stream_closed") and arm._has_output:
                        self.release_error = "early_stop_stream"
                        self.state = "FAULT"
                    self.stop_confirmed = True
                if not arm._writing:
                    self._close_stream()
                if (decision == "released" and self.stop_confirmed and not self.release_error
                        and self.handoff_state == "stream_closed"):
                    self.released = True
                    self.handoff_state = "operator_confirmed"
                    if not self.fault:
                        self.state = "IDLE"
                        arm.end_elbow_jog(self)
                return False
            if self.handoff_state == "stream_closed":
                return False
        elif decision != "authorized":
            self.stop("authority_lost")
            return False
        elif now >= self.deadline:
            self.stop("session_timeout")
            return False
        elif self.state == "MOVING" and now >= self.motion_deadline:
            self.stop("motion_timeout")
            return False
        problem = self._check_pose(now)
        if not 0 <= now - self.last_write <= self.policy.max_cycle_s:
            problem = problem or "cycle_timing_invalid"
        if problem:
            self.stop(problem)
            return False
        return True
