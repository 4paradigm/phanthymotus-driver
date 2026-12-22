"""Primitive Tool: control_right_gripper — direct vendor right gripper opening control."""

from __future__ import annotations

from ..base import ToolModule
from ._common import GripperControlToolBase


class ControlRightGripperTool(GripperControlToolBase):
    side = "right"
    order = 21


def create_tool() -> ToolModule:
    return ControlRightGripperTool()
