"""Motus MCP entry point for the PrimeBot Q1 Explorer."""
import os
from pathlib import Path

import yaml

from common.vendor_runtime import run_driver
from battery import BatteryCard
from camera_rgb import CameraRgbCard


def build_plugins(config, namespace, ros):
    camera_config = config.get("camera_rgb", {})
    if os.environ.get("CONFIG_PATH"):
        # An older custom bundle config may omit the camera section or newer keys.
        with Path(__file__).with_name("config.yaml").open(encoding="utf-8") as file:
            camera_config = {**yaml.safe_load(file)["camera_rgb"], **camera_config}
    return [
        BatteryCard(namespace, ros, config["ros"]["robot_domain_id"]),
        CameraRgbCard(namespace, ros, camera_config),
    ]


if __name__ == "__main__":
    run_driver(__file__, "primebot-q1-driver", "primebot-q1-device-bundle", build_plugins)
