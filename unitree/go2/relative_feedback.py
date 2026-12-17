"""Relative locomotion feedback and controller bindings for GO2."""
from common.relative_motion import (MotionSafety, PoseFeedback, RelativeController,
                                    SafetyViolation, create_feedback_node as _create_feedback_node, wrap)


def create_feedback_node(namespace, feedback):
    return _create_feedback_node(namespace, feedback, node_name='go2_relative_move_feedback')
