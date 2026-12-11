#!/usr/bin/env python3
"""Elite Robots ArmCafe dual-channel MCP driver entry point."""

from __future__ import annotations

import sys
from pathlib import Path

_REPO_ROOT = str(Path(__file__).resolve().parents[2])
if _REPO_ROOT not in sys.path:
    sys.path.insert(0, _REPO_ROOT)

from common import logsafe

logsafe.install()

from common.vendor_runtime import run_driver
from elite_robots.armcafe.arm_plugin import ArmPlugin
from elite_robots.armcafe.coffee_plugin import CoffeePlugin
from elite_robots.armcafe.ownership import ArmOwnership


def build_plugins(config: dict, namespace: str, ros2):
    ownership = ArmOwnership()
    coffee = CoffeePlugin(config, namespace=namespace, ros2=ros2, ownership=ownership)
    arm = ArmPlugin(
        config,
        namespace=namespace,
        ros2=ros2,
        ownership=ownership,
        coffee_busy_check=coffee.is_machine_busy,
    )
    return [coffee, arm]


def main() -> None:
    run_driver(
        __file__,
        "elite-robots-armcafe-driver",
        "elite-robots-armcafe",
        build_plugins,
    )


if __name__ == "__main__":
    main()
