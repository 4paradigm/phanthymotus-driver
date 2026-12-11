"""Offline jog test double. The only command output is an in-memory log."""

from arm_jog_controller import (
    JogMotionController,
    MotionInterlocks as SimulatedInterlocks,
    MotionPolicy as OfflinePolicy,
)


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

    def release(self, owner, *, fault=None):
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


class OfflineJogController(JogMotionController):
    def __init__(self, joint_order, policy: OfflinePolicy, *, clock):
        self.recorder = RecordingJogActuator()
        super().__init__(joint_order, policy, clock=clock, actuator=self.recorder)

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
