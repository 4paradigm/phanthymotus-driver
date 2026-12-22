"""Math/Planning Tool: set_right_eef_orientation — semantic orientation + TRON2 rear-arc waypoints -> MoveP."""

from __future__ import annotations

from ..base import ToolModule
from ._common import SetEefOrientationToolBase


class SetRightEefOrientationTool(SetEefOrientationToolBase):
    arm = "right"
    order = 41


def create_tool() -> ToolModule:
    return SetRightEefOrientationTool()
