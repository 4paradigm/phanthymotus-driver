#!/usr/bin/env python3
"""Dobot CRA MCP entry point."""

import os

from common import logsafe

# Install before importing the SDK, which configures its logger at import time.
logsafe.install()

from common.vendor_runtime import run_driver
from device import build_plugins


if __name__ == "__main__":
    # An installation opting into direct gripper writes must use the local
    # Agent Core proxy. Do not expose unauthenticated motion to the LAN/browser.
    local_motion = os.getenv("DOBOT_GRIPPER_MOTION_ENABLED") == "1"
    run_driver(
        __file__,
        driver_id="dobot-cra-driver",
        server_name="dobot-cra",
        build_plugins=build_plugins,
        listen_host="127.0.0.1" if local_motion else "",
        block_browser=local_motion,
    )
