"""Math/Planning Tool: move_right_eef_to_pose — absolute target pose + safe corridor + semantic orientation."""

from __future__ import annotations

from ..base import ToolModule
from ._common import MoveEefToPoseToolBase


class MoveRightEefToPoseTool(MoveEefToPoseToolBase):
    arm = "right"
    order = 36


def create_tool() -> ToolModule:
    return MoveRightEefToPoseTool()
