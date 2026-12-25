"""Math/Planning Tool: move_left_eef_to_pose — absolute target pose + safe corridor + semantic orientation."""

from __future__ import annotations

from ..base import ToolModule
from ._common import MoveEefToPoseToolBase


class MoveLeftEefToPoseTool(MoveEefToPoseToolBase):
    arm = "left"
    order = 35


def create_tool() -> ToolModule:
    return MoveLeftEefToPoseTool()
