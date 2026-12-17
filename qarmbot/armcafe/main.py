#!/usr/bin/env python3
"""QarmBot ArmCafe cloud coffee machine MCP driver entry point."""

from __future__ import annotations

import sys
from pathlib import Path

_REPO_ROOT = str(Path(__file__).resolve().parents[2])
if _REPO_ROOT not in sys.path:
    sys.path.insert(0, _REPO_ROOT)

from common import logsafe

logsafe.install()

from common.vendor_runtime import run_driver
from qarmbot.armcafe.coffee_plugin import CoffeePlugin


def build_plugins(config: dict, namespace: str, ros2):
    return [CoffeePlugin(config, namespace=namespace, ros2=ros2)]


def main() -> None:
    run_driver(
        __file__,
        "qarmbot-armcafe-driver",
        "qarmbot-armcafe",
        build_plugins,
    )


if __name__ == "__main__":
    main()
