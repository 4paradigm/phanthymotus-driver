"""Arm-specific iNex operations and side validation."""

from common.inex_sdk_rpc import (
    InexRpcError, InexTransport, MotionReply, PlanFeedback as ArmPlanFeedback, decode_plan,
)


def decode_arm_plan_feedback(raw, side):
    return decode_plan(raw, InexSdkRpc._arm_part(side))


class InexSdkRpc(InexTransport):
    @staticmethod
    def _arm_part(side):
        if side not in ("left", "right"):
            raise ValueError("side must be left or right")
        return 1 if side == "left" else 2

    def start_waypoints(self, side, *, timeout_ms=5000):
        return self.start_part(self._arm_part(side), timeout_ms=timeout_ms)

    def resume_waypoints(self, side, *, timeout_ms=5000):
        return self.motion("robot/resume_joint_waypoint_path", self._part.pack(self._arm_part(side)),
                           timeout_ms=timeout_ms)

    def halt(self, side, *, timeout_ms=5000):
        return self.halt_part(self._arm_part(side), timeout_ms=timeout_ms)

    def cancel_waypoints(self, side, *, timeout_ms=5000):
        return self.cancel_part(self._arm_part(side), timeout_ms=timeout_ms)

    def query_plan(self, side, *, timeout_ms=5000):
        return self.query_part(self._arm_part(side), timeout_ms=timeout_ms)
