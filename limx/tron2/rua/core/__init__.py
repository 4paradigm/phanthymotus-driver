"""Shared RUA core infrastructure. Imports nothing from rua.modules."""

from .events import MotionTrace, active_trace, conversation
from .module import Module, create_shell
from .ports import (
    AgentPort,
    HarnessPort,
    ModelPort,
    RecorderHook,
    RobotControllerPort,
    TOOL_KIND_LABELS,
    ToolError,
    ToolRegistryPort,
)
from .storage import atomic_write, atomic_write_json

__all__ = [
    'AgentPort',
    'HarnessPort',
    'ModelPort',
    'Module',
    'MotionTrace',
    'RecorderHook',
    'RobotControllerPort',
    'TOOL_KIND_LABELS',
    'ToolError',
    'ToolRegistryPort',
    'active_trace',
    'atomic_write',
    'atomic_write_json',
    'conversation',
    'create_shell',
]
