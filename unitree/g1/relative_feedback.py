"""Relative locomotion feedback and controller bindings for G1."""
from common.relative_motion import (MotionSafety, PoseFeedback, RelativeController as _RelativeController,
                                    SafetyViolation, create_feedback_node as _create_feedback_node, wrap)


class RelativeController(_RelativeController):
    def _needs_final_turn(self, pose, heading_error):
        # Preserve the G1 phase transition and settling behavior.
        return not self.final_turn_started or abs(heading_error) > self.ANGLE_TOLERANCE


def create_feedback_node(namespace, feedback):
    return _create_feedback_node(namespace, feedback, node_name='g1_relative_move_feedback')
