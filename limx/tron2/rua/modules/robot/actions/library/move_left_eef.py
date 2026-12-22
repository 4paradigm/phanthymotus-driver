"""Math/Planning Tool: move_left_eef — base/tool frame delta transform -> vendor MoveP."""

from __future__ import annotations

from ..base import ToolModule
from ._common import MoveEefDeltaToolBase


class MoveLeftEefTool(MoveEefDeltaToolBase):
    arm = "left"
    order = 30


def create_tool() -> ToolModule:
    return MoveLeftEefTool()
