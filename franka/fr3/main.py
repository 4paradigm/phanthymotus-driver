#!/usr/bin/env python3
"""Franka entry point using the shared Driver runtime."""

import os

from common.vendor_runtime import run_driver
from device import build_plugins


if __name__ == "__main__":
    # Core is mapped to loopback in the FR3 service. Keep local ACP callbacks
    # direct even when the container inherits an HTTPS proxy.
    bypass = os.environ.get("no_proxy", os.environ.get("NO_PROXY", ""))
    if bypass != "*":
        local = "phanthy-motus,localhost,127.0.0.1,[::1]"
        os.environ["no_proxy"] = f"{bypass},{local}" if bypass else local

    run_driver(
        __file__,
        driver_id="franka-fr3-driver",
        server_name="franka-fr3",
        build_plugins=build_plugins,
    )
