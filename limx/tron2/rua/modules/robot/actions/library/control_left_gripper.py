"""Primitive Tool: control_left_gripper — direct vendor left gripper opening control."""

from __future__ import annotations

from ..base import ToolModule
from ._common import GripperControlToolBase


class ControlLeftGripperTool(GripperControlToolBase):
    side = "left"
    order = 20


def create_tool() -> ToolModule:
    return ControlLeftGripperTool()
