#!/usr/bin/env python3
"""云深处山猫 M20 MCP Driver 入口。"""

import os

from common.vendor_runtime import run_driver
from deep_robotics.lynx_m20.device import build_plugins
from deep_robotics.lynx_m20.domain_bridge import PROFILE_VARS

if __name__ == "__main__":
    # The parent uses the regular vendor DDS transport. Only the spawned Core
    # worker selects the mounted loopback profile.
    for variable in PROFILE_VARS:
        os.environ.pop(variable, None)
    os.environ.update(RMW_IMPLEMENTATION="rmw_fastrtps_cpp", ROS_LOCALHOST_ONLY="0", SKIP_DEFAULT_XML="1")
    run_driver(__file__, "deep-robotics-lynx-m20-driver", "deep-robotics-lynx-m20-device-bundle", build_plugins)
