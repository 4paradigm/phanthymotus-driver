"""Math/Planning Tool: set_left_eef_orientation — semantic orientation + TRON2 rear-arc waypoints -> MoveP."""

from __future__ import annotations

from ..base import ToolModule
from ._common import SetEefOrientationToolBase


class SetLeftEefOrientationTool(SetEefOrientationToolBase):
    arm = "left"
    order = 40


def create_tool() -> ToolModule:
    return SetLeftEefOrientationTool()
