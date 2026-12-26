#!/usr/bin/env python3
"""Franka entry point using the shared Driver runtime."""

import os
import re
from urllib.parse import urlsplit
from urllib.request import getproxies_environment, proxy_bypass_environment

from common.vendor_runtime import run_driver
from device import build_plugins


def _bypass_core_proxy():
    """Keep FR3 registration and ACP direct for the configured Core endpoint."""
    proxies = getproxies_environment()
    if not (proxies.get("https") or proxies.get("http")):
        return
    try:
        core = urlsplit(os.environ.get("AGENT_CORE_URL", "https://localhost:15678"))
        if core.scheme not in ("http", "https") or not core.hostname or core.port == 0:
            return
    except ValueError:
        return
    # Preserve IPv6 brackets and explicit ports. Never copy credentials,
    # wildcards or extra comma-separated rules into the process environment.
    target = core.netloc
    if not re.fullmatch(r"[a-zA-Z0-9_.:\[\]-]+", target) or target.startswith("."):
        return
    if not proxy_bypass_environment(target, proxies):
        existing = proxies.get("no", "")
        os.environ["no_proxy"] = f"{existing},{target}" if existing else target


if __name__ == "__main__":
    _bypass_core_proxy()
    run_driver(
        __file__,
        driver_id="franka-fr3-driver",
        server_name="franka-fr3",
        build_plugins=build_plugins,
    )
