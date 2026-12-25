"""Core abstractions for plug-and-play RUA Tool modules (Tool -> MCP upwards, Math/ML/SDK downwards)."""

from __future__ import annotations

from abc import ABC, abstractmethod
from pathlib import Path
from typing import Any, Dict, List, Optional

from ....core.ports import RecorderHook, TOOL_KIND_LABELS, ToolError


class ToolContext:
    """Runtime handles exposed to robot action modules."""

    def __init__(self, robot: Any, calibration: Any, data_dir: Optional[str | Path] = None) -> None:
        self.robot = robot.controller
        self.cameras = robot.cameras
        self.bridge = getattr(robot, "bridge", None)
        self.calibration = calibration
        base_dir = (
            data_dir
            if data_dir is not None
            else getattr(calibration, "data_dir", None)
            or getattr(robot, "directory", None)
            or "."
        )
        self.station_path = Path(base_dir) / "station.json"
        self.record_upper: Optional[RecorderHook] = None


class ToolModule(ABC):
    """Base class for every independent RUA Tool plugin under `modules/robot/actions/library/`."""

    name: str = ""
    title: str = ""
    description: str = ""
    # "primitive" | "composite" | "math_planning" | "perception"
    kind: str = "primitive"
    category: str = "general"
    order: int = 100
    target_subsystem: str = "robot_control"
    unit_notes: str = ""
    pipeline: str = ""
    dependencies: List[str] = []
    # False for read-only perception / rehearsal tools (no physical robot motion).
    modifies_robot_state: bool = True
    # True for tools relying on fixed head-camera calibration (auto-disabled until calibration is saved).
    requires_calibration: bool = False
    input_schema: Dict[str, Any] = {
        "type": "object",
        "properties": {},
        "required": [],
        "additionalProperties": False,
    }

    def __init__(self, *, enabled: bool = True) -> None:
        self.enabled: bool = enabled
        self.call_count: int = 0
        self.last_status: Optional[str] = None
        self.last_called_at: Optional[str] = None
        self.last_elapsed_s: Optional[float] = None
        self.source_module: str = self.__class__.__module__

    @abstractmethod
    async def execute(self, args: Dict[str, Any], ctx: ToolContext) -> Dict[str, Any]:
        """Run intermediate math/vision/orchestration logic and invoke lower-layer primitives."""

    def to_mcp_definition(self) -> Dict[str, Any]:
        return {
            "name": self.name,
            "description": self.description,
            "inputSchema": self.input_schema,
        }

    def to_anthropic_definition(self) -> Dict[str, Any]:
        return {
            "name": self.name,
            "description": self.description,
            "input_schema": self.input_schema,
        }

    def to_openai_definition(self) -> Dict[str, Any]:
        return {
            "type": "function",
            "name": self.name,
            "description": self.description,
            "parameters": self.input_schema,
        }

    def to_admin_dict(self) -> Dict[str, Any]:
        return {
            "name": self.name,
            "title": self.title,
            "description": self.description,
            "kind": self.kind,
            "kind_label": TOOL_KIND_LABELS.get(self.kind, self.kind),
            "category": self.category,
            "order": self.order,
            "target_subsystem": self.target_subsystem,
            "source_module": self.source_module,
            "pipeline": self.pipeline,
            "dependencies": list(self.dependencies),
            "modifies_robot_state": self.modifies_robot_state,
            "requires_calibration": self.requires_calibration,
            "enabled": self.enabled,
            "unit_notes": self.unit_notes,
            "input_schema": self.input_schema,
            "definitions": {
                "mcp": self.to_mcp_definition(),
                "anthropic": self.to_anthropic_definition(),
                "openai": self.to_openai_definition(),
            },
            "stats": {
                "call_count": self.call_count,
                "last_status": self.last_status,
                "last_called_at": self.last_called_at,
                "last_elapsed_s": self.last_elapsed_s,
            },
        }


__all__ = ["RecorderHook", "TOOL_KIND_LABELS", "ToolContext", "ToolError", "ToolModule"]
