#!/usr/bin/env python3
"""M20 entry: the body and Core must use different FastDDS processes."""
import ipaddress
import os
import socket
import tempfile
from pathlib import Path

from common.vendor_runtime import load_config, run_driver
from deep_robotics.lynx_m20.device import build_plugins, resolve_model_variant

ROBOT_NETWORKS = (ipaddress.IPv4Network("10.21.31.0/24"),
                  ipaddress.IPv4Network("10.21.33.0/24"))


def configure_body_dds(path, config):
    """Select the actual body-facing address before any DDS participant exists."""
    server = config.get("basic_server", {})
    host = ipaddress.IPv4Address(server.get("host", "10.21.31.103"))
    network = next((net for net in ROBOT_NETWORKS if host in net), None)
    if network is None or host in (network.network_address, network.broadcast_address):
        raise RuntimeError("Unsupported M20 robot subnet")
    try:
        with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as sock:
            if configured := config.get("ros", {}).get("robot_dds_address"):
                sock.bind((str(ipaddress.IPv4Address(configured)), 0))
            else:  # UDP connect selects the route without sending a packet.
                sock.connect((str(host), int(server.get("tcp_port", 30001))))
            address = ipaddress.IPv4Address(sock.getsockname()[0])
    except (OSError, ValueError) as exc:
        raise ValueError(f"Cannot select the robot DDS address: {exc}") from exc
    if address not in network or address in (network.network_address, network.broadcast_address):
        raise RuntimeError("M20 robot route is unavailable; refusing unrestricted DDS")
    # GOS publishes LiDAR locally. Keep loopback alongside the validated body interface.
    template = Path(__file__).with_name("fastdds-robot.xml.in").read_text(encoding="utf-8")
    path.write_text(template.replace("@ROBOT_IPV4@", str(address)), encoding="utf-8")
    for key in ("FASTDDS_DEFAULT_PROFILES_FILE", "FASTDDS_BUILTIN_TRANSPORTS",
                "ROS_DISCOVERY_SERVER", "ROS_SUPER_CLIENT"):
        os.environ.pop(key, None)
    os.environ["FASTRTPS_DEFAULT_PROFILES_FILE"] = str(path)


def apply_auto_charge_profile(config):
    """The legacy positive-test profile now matches the shipped Pro defaults."""
    profile = os.environ.get("M20_AUTO_CHARGE_PROFILE", "").strip()
    if not profile:
        return
    if profile != "positive-test" or resolve_model_variant(config) != "pro" or "CONFIG_PATH" in os.environ:
        raise ValueError("M20_AUTO_CHARGE_PROFILE supports only positive-test on Pro with bundled config")
    config.setdefault("auto_charge", {}).update(enabled=True, current_sign=1)


def main():
    config = load_config(__file__)
    apply_auto_charge_profile(config)
    name = str(config.get("name", ""))
    if resolve_model_variant(config) == "pro" and name and not name.endswith(" Pro"):
        config["name"] = f"{name} Pro"
    ros = config.get("ros", {})
    if int(ros.get("robot_domain_id", 0)) != 0 or ros.get("core_domain_id") is not None:
        # A Core context here would carry the robot-facing profile.
        raise ValueError("M20 requires robot_domain_id 0 and core_domain_id null")
    os.environ["RMW_IMPLEMENTATION"] = "rmw_fastrtps_cpp"
    os.environ["ROS_LOCALHOST_ONLY"] = "0"
    with tempfile.TemporaryDirectory(prefix="lynx-m20-") as scratch:
        configure_body_dds(Path(scratch) / "robot-dds.xml", config)
        run_driver(__file__, "deep-robotics-lynx-m20-driver",
                   "deep-robotics-lynx-m20-device-bundle", build_plugins, config=config)


if __name__ == "__main__":
    main()
