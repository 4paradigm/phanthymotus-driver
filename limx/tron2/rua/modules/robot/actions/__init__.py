"""In-process tool port backed by the same controller as manual commands."""

from __future__ import annotations

from .algorithms.camera_geometry import solve_head_calibration
from .base import TOOL_KIND_LABELS, ToolContext, ToolError, ToolModule
from .library import discover_builtin_tools
from .registry import ToolService, matches_pose


def create_actions(robot) -> ToolService:
    tools = ToolService(robot, data_dir=str(robot.directory or "."))
    tools.register_many(discover_builtin_tools())
    return tools


__all__ = [
    "TOOL_KIND_LABELS",
    "ToolContext",
    "ToolError",
    "ToolModule",
    "ToolService",
    "create_actions",
    "matches_pose",
    "solve_head_calibration",
]
