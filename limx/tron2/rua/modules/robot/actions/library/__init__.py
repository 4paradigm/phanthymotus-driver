"""Auto-discovery loader for standalone plug-and-play RUA robot action modules.

Every non-underscore `.py` file placed inside `modules/robot/actions/library/` that exports
a `create_tool() -> ToolModule` factory (or `create_tools() -> List[ToolModule]`) is
automatically discovered and registered into the ToolService.
"""

from __future__ import annotations

import importlib
import pkgutil
from typing import List

from ..base import ToolModule


def discover_builtin_tools() -> List[ToolModule]:
    """Auto-discover and instantiate all standalone ToolModule plugins in this package."""
    tools: List[ToolModule] = []
    for mod_info in sorted(pkgutil.iter_modules(__path__), key=lambda m: m.name):
        if mod_info.name.startswith("_"):
            continue
        module = importlib.import_module(f"{__name__}.{mod_info.name}")
        if hasattr(module, "create_tool"):
            tool = module.create_tool()
            if isinstance(tool, ToolModule):
                tools.append(tool)
        elif hasattr(module, "create_tools"):
            for tool in module.create_tools():
                if isinstance(tool, ToolModule):
                    tools.append(tool)
    tools.sort(key=lambda t: (t.order, t.name))
    return tools
