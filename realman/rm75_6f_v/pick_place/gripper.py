"""Direct RM_ARM+ control for the installed ZX one-DOF gripper."""

import math
import time

from .motion import FeedbackPending

POSITION_TOLERANCE = 5


class Gripper:
    def __init__(self, client, motion, send, check):
        self.client, self.motion, self.send, self.check = client, motion, send, check

    def read(self, method, *args):
        def sample():
            self.motion.check_cancel()
            started = time.monotonic()
            result = self.client.call(method, *args)
            # A slow response containing a real fault must not be discarded.
            if method == "rm_get_rm_plus_state_info":
                self.validate_state(result)
            stale = time.monotonic() - started > 1
            self.check()
            if stale:
                raise FeedbackPending("Gripper feedback is stale")
            return result
        return self.motion.retry_feedback(sample)

    def verify(self):
        info = self.read("rm_get_rm_plus_base_info")
        if info.get("manu") != "ZX" or info.get("type") != 1 or info.get("dof") != 1 or not info.get("force"):
            raise RuntimeError("Expected a ZX one-DOF gripper with force control")
        self.state()

    def state(self):
        return self.read("rm_get_rm_plus_state_info")

    @staticmethod
    def validate_state(state):
        errors = state.get("dof_err")
        if not isinstance(errors, list) or not errors or any(int(value) for value in errors) or int(state.get("sys_state", -1)):
            raise RuntimeError("Gripper feedback is missing or faulted")
        for name in ("pos", "speed", "dof_state"):
            values = state.get(name)
            if not isinstance(values, list) or not values or not math.isfinite(float(values[0])):
                raise RuntimeError(f"Gripper {name} feedback is missing")

    def force(self, value):
        self.verify()
        self.send("rm_set_rm_plus_reg", 1220, 1, [value])
        matches = 0
        matched_at = None
        while True:
            for length in (2, 1):
                values = self.read("rm_get_rm_plus_reg", 1220, length)
                if not isinstance(values, list) or len(values) != length:
                    raise RuntimeError("Invalid gripper force readback")
                actual = values[0]
                if type(actual) is not int or not 0 <= actual <= 100:
                    raise RuntimeError("Invalid gripper force readback")
                if length == 2:
                    self.motion.cancel.wait(0.15)
            if actual == value:
                if matches == 0:
                    matched_at = time.monotonic()
                matches += 1
                if matches >= 3:
                    return matched_at
            else:
                matches = 0
            self.motion.cancel.wait(0.15)

    def move(self, position) -> None:
        self.state()
        self.send("rm_set_hand_follow_pos", [position, 0, 0, 0, 0, 0], True)
        if position != 0:
            self.wait_for_position(position)
            return
        # An object may prevent zero opening; do not gate lifting on it.
        closed_after = time.monotonic() + 1.0
        while True:
            self.state()
            if time.monotonic() >= closed_after:
                return
            self.motion.cancel.wait(0.15)

    def wait_for_position(self, position, *, diagnostics=None):
        stable, previous, checks = 0, None, 0
        while True:
            state = self.state()
            actual, speed, status = (state[k][0] for k in ("pos", "speed", "dof_state"))
            at_target = abs(actual - position) <= POSITION_TOLERANCE and status == 2 and abs(speed) <= 1
            stable = stable + 1 if at_target and (previous is None or abs(actual - previous) <= 2) else 0
            previous = actual
            checks += 1
            if diagnostics is not None:
                diagnostics.update(closed_position=actual, closed_speed=speed, closed_dof_state=status,
                                   close_checks=checks, close_best_run=max(stable, diagnostics.get("close_best_run", 0)))
            if stable >= 4:
                return True
            if position == 0 and checks >= 12:
                return False
            self.motion.cancel.wait(0.15)
