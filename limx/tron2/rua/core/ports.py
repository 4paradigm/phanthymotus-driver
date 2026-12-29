"""Abstract cross-module interfaces and shared error types.

Modules import from here instead of importing sibling modules directly,
so each module can be developed, replaced, and unit-tested independently.
"""

from __future__ import annotations

import asyncio
from typing import Any, Awaitable, Callable, Dict, List, Optional, Protocol

TOOL_KIND_LABELS: Dict[str, str] = {
    'primitive': '原厂直调',
    'composite': '组合编排',
    'math_planning': '数学 / 规划',
    'perception': '感知 / 小模型',
}


class ToolError(ValueError):
    """Structured tool discovery, validation, or execution error."""

    def __init__(
        self,
        message: str,
        *,
        code: str = 'tool_error',
        http_status: int = 400,
    ) -> None:
        super().__init__(message)
        self.code = code
        self.http_status = http_status


RecorderHook = Callable[[Callable[[], Awaitable[Dict[str, Any]]]], Awaitable[Dict[str, Any]]]


class ModelPort(Protocol):
    """Model catalog and dialogue session interface provided by modules.models."""

    def catalog(self) -> Dict[str, Any]: ...
    def dialogue(self, profile_id: Optional[str] = None) -> Any: ...
    async def generate(self, request: Any, profile_id: Optional[str] = None) -> Any: ...


class RobotControllerPort(Protocol):
    """Robot control & observation interface provided by modules.robot."""

    operator_task: Optional[asyncio.Task]

    async def get_state(self, *, fresh: bool = False) -> Dict[str, Any]: ...
    async def capture_cameras(self, cameras: Optional[List[str]] = None, **kwargs: Any) -> Dict[str, Any]: ...
    def claim(self, stop_event: asyncio.Event) -> None: ...
    def release(self) -> None: ...
    async def cancel_motion(self) -> Dict[str, Any]: ...


class ToolRegistryPort(Protocol):
    """Unified tool registry and head-calibration interface."""

    def list_tools(self, *, include_disabled: bool = False) -> List[Any]: ...
    def list_admin_tools(self) -> List[Dict[str, Any]]: ...
    def get_tool(self, name: str) -> Any: ...
    def summary(self) -> Dict[str, Any]: ...
    def set_tool_enabled(self, name: str, enabled: bool) -> Dict[str, Any]: ...
    def set_all_enabled(self, enabled: bool) -> List[Dict[str, Any]]: ...
    def get_history(self, limit: int = 50) -> List[Dict[str, Any]]: ...
    def export_tools(self, fmt: str = 'mcp') -> List[Dict[str, Any]]: ...
    def export_mcp_tools(self) -> List[Dict[str, Any]]: ...
    def export_anthropic_tools(self) -> List[Dict[str, Any]]: ...
    async def call_tool(self, name: str, args: Dict[str, Any], *, caller: str = 'web') -> Dict[str, Any]: ...
    def set_transfer_recorder(self, hook: Optional[RecorderHook]) -> None: ...
    def get_head_calibration(self) -> Dict[str, Any]: ...
    async def sample_head_calibration(self) -> Dict[str, Any]: ...
    async def solve_head_calibration(
        self,
        *,
        points: List[Dict[str, Any]],
        pose: Dict[str, Any],
        image_width: int = 640,
        image_height: int = 480,
        default_table_z_mm: float = -393.0,
        auto_enable_tools: bool = True,
    ) -> Dict[str, Any]: ...
    def clear_head_calibration(self) -> Dict[str, Any]: ...


class HarnessPort(Protocol):
    """Policy snapshot interface provided by modules.harness."""

    def snapshot(self) -> Dict[str, Any]: ...


class AgentPort(Protocol):
    """High-level task runtime interface consumed by motus_bridge."""

    def status(self) -> Dict[str, Any]: ...
    async def run_instruction(self, instruction: str, *, mode: Optional[str] = None) -> Dict[str, Any]: ...
    async def cancel(self) -> Dict[str, Any]: ...
