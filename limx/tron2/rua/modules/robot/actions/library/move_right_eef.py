"""Math/Planning Tool: move_right_eef — base/tool frame delta transform -> vendor MoveP."""

from __future__ import annotations

from ..base import ToolModule
from ._common import MoveEefDeltaToolBase


class MoveRightEefTool(MoveEefDeltaToolBase):
    arm = "right"
    order = 31


def create_tool() -> ToolModule:
    return MoveRightEefTool()
