#!/usr/bin/env python3
"""云深处山猫 M20 MCP Driver 入口。"""

import os
import socket
from ipaddress import IPv4Address
from pathlib import Path
from tempfile import TemporaryDirectory

from common.vendor_runtime import load_config, run_driver
from device import build_plugins, resolve_model_variant


def configure_robot_dds(config, directory):
    profile = os.environ.pop("FASTDDS_DEFAULT_PROFILES_FILE", None) or os.getenv("FASTRTPS_DEFAULT_PROFILES_FILE")
    if profile:
        profile = Path(profile).resolve()
        if not profile.is_file() or profile == Path(os.getenv("M20_CORE_FASTDDS_PROFILE", "")).resolve():
            raise ValueError(f"Expected a separate robot Fast DDS profile file, got {profile}")
        os.environ["FASTRTPS_DEFAULT_PROFILES_FILE"] = str(profile)
        return
    server = config.get("basic_server", {})
    try:
        with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as probe:
            if address := config.get("ros", {}).get("robot_dds_address"):
                probe.bind((str(IPv4Address(address)), 0))
            else:  # Select the route without sending a packet.
                probe.connect((server.get("host", "10.21.31.103"), int(server.get("tcp_port", 30001))))
            address = IPv4Address(probe.getsockname()[0])
    except (OSError, ValueError) as exc:
        raise ValueError(f"Cannot select the robot DDS address: {exc}") from exc
    if address.is_loopback or address.is_unspecified or address.is_multicast:
        raise ValueError(f"Expected a unicast robot interface, got {address}")
    template = Path(__file__).with_name("fastdds-robot.xml.in").read_text(encoding="utf-8")
    profile = directory / "robot-fastdds.xml"
    profile.write_text(template.replace("@ROBOT_IPV4@", str(address)), encoding="utf-8")
    os.environ["FASTRTPS_DEFAULT_PROFILES_FILE"] = str(profile)


def main():
    config = load_config(__file__)
    isolated = os.getenv("M20_CORE_FASTDDS_PROFILE")
    with TemporaryDirectory(prefix="lynx-m20-") as scratch:
        if isolated or resolve_model_variant(config) == "pro":
            configure_robot_dds(config, Path(scratch))
        if isolated:
            ros = config.setdefault("ros", {})
            ros["bridge_domain_id"] = ros.get("core_domain_id", 42)
            ros["core_domain_id"] = None  # Only the child owns a Core context.
        run_driver(__file__, "deep-robotics-lynx-m20-driver", "deep-robotics-lynx-m20-device-bundle",
                   build_plugins, config=config)


if __name__ == "__main__":
    main()
