#!/usr/bin/env python3
"""云深处山猫 M20 MCP Driver 入口。"""

import os
import socket
from ipaddress import IPv4Address
from pathlib import Path
from tempfile import TemporaryDirectory

from common.vendor_runtime import load_config, run_driver
from device import build_plugins


def configure_robot_dds(config, directory):
    profile = os.environ.get("FASTDDS_DEFAULT_PROFILES_FILE") or os.environ.get("FASTRTPS_DEFAULT_PROFILES_FILE")
    if profile:
        profile = Path(profile).resolve()
        if not profile.is_file():
            raise ValueError(f"Missing robot Fast DDS profile: {profile}")
        core_profile = os.environ.get("M20_CORE_FASTDDS_PROFILE")
        if core_profile and profile == Path(core_profile).resolve():
            raise ValueError("The robot and Agent Core require separate Fast DDS profiles")
        os.environ.pop("FASTDDS_DEFAULT_PROFILES_FILE", None)
        os.environ["FASTRTPS_DEFAULT_PROFILES_FILE"] = str(profile)
        return

    server = config.get("basic_server", {})
    host = server.get("host", "10.21.31.103")
    configured_address = config.get("ros", {}).get("robot_dds_address")
    try:
        with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as probe:
            if configured_address:
                probe.bind((str(IPv4Address(configured_address)), 0))
            else:
                # UDP connect asks the kernel for a source address without sending a packet.
                probe.connect((host, int(server.get("tcp_port", 30001))))
            address = IPv4Address(probe.getsockname()[0])
    except (OSError, ValueError) as exc:
        raise ValueError(f"Cannot select the robot DDS address for {host}: {exc}") from exc
    if address.is_loopback or address.is_unspecified or address.is_multicast:
        raise ValueError(f"Robot DDS requires a non-loopback unicast IPv4 address, got {address}")

    template = Path(__file__).with_name("fastdds-pro.xml.in").read_text(encoding="utf-8")
    profile = directory / "robot-fastdds.xml"
    profile.write_text(template.replace("@ROBOT_IPV4@", str(address)), encoding="utf-8")
    os.environ["FASTRTPS_DEFAULT_PROFILES_FILE"] = str(profile)
    print(f"[ros2] M20 robot Fast DDS address {address}", flush=True)


def main():
    config = load_config(__file__)
    variant = os.environ.get("M20_MODEL_VARIANT", config.get("model_variant", "standard"))
    with TemporaryDirectory(prefix="lynx-m20-") as scratch:
        if str(variant).lower() == "pro" or os.environ.get("M20_CORE_FASTDDS_PROFILE"):
            configure_robot_dds(config, Path(scratch))
        run_driver(__file__, "deep-robotics-lynx-m20-driver", "deep-robotics-lynx-m20-device-bundle", build_plugins)


if __name__ == "__main__":
    main()
