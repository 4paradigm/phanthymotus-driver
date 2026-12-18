#!/usr/bin/env python3
"""QarmBot ArmCafe cloud coffee machine MCP driver entry point."""

from __future__ import annotations

import sys
import threading
from pathlib import Path

_REPO_ROOT = str(Path(__file__).resolve().parents[2])
if _REPO_ROOT not in sys.path:
    sys.path.insert(0, _REPO_ROOT)

from common import logsafe

logsafe.install()

from common.vendor_runtime import run_driver
from qarmbot.armcafe.coffee_plugin import CoffeePlugin, validate_acp_config


def main() -> None:
    try:
        validate_acp_config()
    except ValueError as exc:
        raise SystemExit(f"ArmCafe startup failed: {exc}") from None
    refresh = threading.Event()

    def build_plugins(config: dict, namespace: str, ros2):
        return [CoffeePlugin(config, namespace=namespace, ros2=ros2, tools_changed=refresh.set)]

    run_driver(
        __file__,
        "qarmbot-armcafe-driver",
        "qarmbot-armcafe",
        build_plugins,
        listen_host="127.0.0.1",
        registration_refresh=refresh,
    )


if __name__ == "__main__":
    main()
