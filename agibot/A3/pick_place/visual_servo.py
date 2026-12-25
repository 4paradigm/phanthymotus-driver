"""Offline 5 Hz position-based visual servo, using checked incremental IK."""
from copy import deepcopy
import numpy as np


class VisualServo:
    def __init__(self, model, checker, initial, clock):
        model.validate(initial)
        self.model = model
        self.checker = checker
        self.q = dict(initial)
        self.clock = clock
        self.last_stamp = None
        self.last_update = None
        self.target_label = None
        self.state = "ready"
        self.trace = []
        self.consecutive = 0
        self.fault_code = None
        self.started_at = clock()
        self.last_goal = None

    def status(self):
        return {"ok": self.state != "fault", "code": self.fault_code, "state": self.state, "joint_state": dict(self.q),
                "steps": len(self.trace), "last_step": deepcopy(self.trace[-1]) if self.trace else None,
                "hardware_commands_sent": 0, "motion_ready": False,
                "verification_level": "offline_kinematic_loopback"}

    def cancel(self):
        self.state = "cancelled"
        return self.status()

    def step(self, feedback):
        if self.state in ("cancelled", "converged", "fault"):
            return self.status()
        now = self.clock()
        if now - self.started_at > 90:
            self.state, self.fault_code = "fault", "SERVO_TIMEOUT"
            return self.status()
        if not feedback or not feedback.get("ok"):
            self.state = "waiting_for_target"
            self.consecutive = 0
            return self.status()
        stamp = feedback["image_stamp"]
        if not 0 <= now - min(stamp, feedback["depth_stamp"]) <= .5:
            self.state = "waiting_for_fresh_frame"
            self.consecutive = 0
            return self.status()
        if self.last_stamp is not None and stamp <= self.last_stamp:
            return self.status()
        if self.last_update is not None and now - self.last_update < .2 - 1e-9:
            return self.status()
        label = feedback["target_label"]
        if self.target_label is not None and label != self.target_label:
            self.state, self.fault_code = "fault", "TARGET_CHANGED"
            return self.status()
        self.target_label = label
        if len(self.trace) >= 300:
            self.state, self.fault_code = "fault", "SERVO_STEP_LIMIT"
            return self.status()
        self.last_stamp, self.last_update = stamp, now
        current = self.model.forward(self.q)[0][self.model.tip]
        goal = np.asarray(feedback["preview"]["waypoints_m"]["approach"], dtype=float)
        if goal.shape != (3,) or not np.isfinite(goal).all():
            raise ValueError("invalid approach point")
        if self.last_goal is not None and np.linalg.norm(goal - self.last_goal) > .10:
            self.state, self.fault_code = "fault", "TARGET_JUMP"
            return self.status()
        self.last_goal = goal.copy()
        error = goal - current[:3, 3]
        distance = float(np.linalg.norm(error))
        record = {"image_stamp": stamp, "error_m": distance, "target_m": goal.tolist(),
                  "end_effector_m": current[:3, 3].tolist()}
        # Preserve current orientation; only approach position is tested here.
        if distance <= .005:
            self.consecutive += 1
            self.state = "converged" if self.consecutive >= 3 else "tracking"
        else:
            self.consecutive = 0
            target = current.copy()
            target[:3, 3] += error * min(.5, .005 / distance)
            ik = self.model.solve(target, self.q)
            if not ik["converged"]:
                self.state, self.fault_code = "fault", "IK_FAILED"
                return self.status()
            candidate = ik["joint_state"]
            # Bound virtual joint increments as well as Cartesian increments.
            delta = max(abs(candidate[n] - self.q[n]) for n in self.q)
            fraction = min(1., .02 / max(delta, 1e-12))
            candidate = {n: self.q[n] + fraction * (candidate[n] - self.q[n]) for n in self.q}
            check = self.checker.path(self.q, candidate)
            if not check["clear"]:
                self.state, self.fault_code = "fault", "COLLISION"
                return {**self.status(), "collision": check}
            self.q = candidate
            self.state = "tracking"
        self.trace.append(record)
        return self.status()
