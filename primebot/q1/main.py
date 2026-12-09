"""Motus MCP entry point for the PrimeBot Q1 Explorer."""
import os
from pathlib import Path

import yaml

from common.vendor_runtime import run_driver
from battery import BatteryCard
from camera_rgb import CameraRgbCard
from mic import MicCard
from preset_postures import PresetPosturesCard
from vendor_link import VendorLink


def build_plugins(config, namespace, ros):
    # One process on the Q1's vendor DDS network serves battery and postures.
    # The microphone publishes straight to the core domain.
    link = VendorLink(config["ros"]["robot_domain_id"])
    camera_config = config.get("camera_rgb", {})
    if os.environ.get("CONFIG_PATH"):
        with Path(__file__).with_name("config.yaml").open(encoding="utf-8") as file:
            camera_config = {**yaml.safe_load(file)["camera_rgb"], **camera_config}
    return [
        BatteryCard(namespace, ros, link),
        PresetPosturesCard(link),
        MicCard.from_ros(namespace, ros, config.get("mic", {})),
        CameraRgbCard(namespace, ros, camera_config),
    ]


if __name__ == "__main__":
    run_driver(__file__, "primebot-q1-driver", "primebot-q1-device-bundle", build_plugins)
