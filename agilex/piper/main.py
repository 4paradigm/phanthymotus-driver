#!/usr/bin/env python3
"""Run from repository root: PYTHONPATH=. python3 agilex/piper/main.py."""
import os

from common.vendor_runtime import load_config, run_driver
from agilex.piper.device import build_plugins

def main():
    config = load_config(__file__)
    raw_teleop = config.get("teleop_control")
    if raw_teleop is not None and not isinstance(raw_teleop, dict):
        raise ValueError("teleop_control config must be a mapping")
    teleop = raw_teleop or {}
    enabled = teleop.get("enabled", True)
    if type(enabled) is not bool:
        raise ValueError("teleop_control.enabled must be a boolean")
    suffix = ""
    if enabled:
        from agilex.piper.teleop_control import teleop_side
        side = teleop_side(teleop)
        if side != "any":
            if not config.get("can_interface") or not (os.environ.get("ROS_NAMESPACE") or config.get("ros_namespace")):
                raise ValueError("Set a dedicated CAN interface and ROS namespace for each teleop side")
            teleop["deadman_side"] = side
            suffix = "-" + side
            config["name"] = f"{config.get('name', 'PiPER')} ({side})"
    run_driver(__file__, "agilex-piper-driver" + suffix, "agilex-piper" + suffix,
               build_plugins, config=config)


if __name__ == "__main__":
    main()
