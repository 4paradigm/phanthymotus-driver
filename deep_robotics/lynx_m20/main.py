#!/usr/bin/env python3
"""云深处山猫 M20 MCP Driver 入口。"""

import os

from common.vendor_runtime import run_driver
from device import build_plugins

if __name__ == "__main__":
    listen_host = "127.0.0.1" if os.environ.get("M20_READ_ONLY") == "1" else ""
    run_driver(__file__, "deep-robotics-lynx-m20-driver", "deep-robotics-lynx-m20-device-bundle",
               build_plugins, listen_host=listen_host)
