#!/usr/bin/env python3
"""Dobot CRA MCP entry point."""

import os

from common import logsafe

# Install before importing the SDK, which configures its logger at import time.
logsafe.install()

from common.vendor_runtime import run_driver
from device import build_plugins


if __name__ == "__main__":
    # Even read-only gripper requests create a master on the cabinet bus.
    # Use the same local Agent Core boundary for diagnostics and motion.
    local_gripper = any(os.getenv(key) == "1" for key in (
        "DOBOT_GRIPPER_READ_ENABLED", "DOBOT_GRIPPER_MOTION_ENABLED"))
    run_driver(
        __file__,
        driver_id="dobot-cra-driver",
        server_name="dobot-cra",
        build_plugins=build_plugins,
        listen_host="127.0.0.1" if local_gripper else "",
        block_browser=local_gripper,
    )
