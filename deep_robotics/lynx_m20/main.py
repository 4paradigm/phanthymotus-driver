#!/usr/bin/env python3
"""M20 entry: the body and Core must use different FastDDS processes."""
import ipaddress
import os
import socket
import tempfile
from pathlib import Path

from common.vendor_runtime import load_config, run_driver
from device import build_plugins, resolve_model_variant

ROBOT_NETWORKS = (ipaddress.IPv4Network("10.21.31.0/24"),
                  ipaddress.IPv4Network("10.21.33.0/24"))


def configure_body_dds(path, config):
    """Select the actual body-facing address before any DDS participant exists."""
    server = config.get("basic_server", {})
    host = ipaddress.IPv4Address(server.get("host", "10.21.31.103"))
    network = next((net for net in ROBOT_NETWORKS if host in net), None)
    if network is None or host in (network.network_address, network.broadcast_address):
        raise RuntimeError("Unsupported M20 robot subnet")
    # UDP connect asks the kernel for its route; it sends no datagram.
    with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as sock:
        sock.connect((str(host), int(server.get("tcp_port", 30001))))
        address = ipaddress.IPv4Address(sock.getsockname()[0])
    if address not in network or address in (network.network_address, network.broadcast_address):
        raise RuntimeError("M20 robot route is unavailable; refusing unrestricted DDS")
    path.write_text(f"""<dds xmlns="http://www.eprosima.com"><profiles>
  <transport_descriptors><transport_descriptor>
    <transport_id>m20_robot_udp</transport_id><type>UDPv4</type>
    <interfaceWhiteList><address>{address}</address></interfaceWhiteList>
  </transport_descriptor></transport_descriptors>
  <participant profile_name="m20_robot" is_default_profile="true"><rtps>
    <userTransports><transport_id>m20_robot_udp</transport_id></userTransports>
    <useBuiltinTransports>false</useBuiltinTransports>
  </rtps></participant>
</profiles></dds>""", encoding="utf-8")
    for key in ("FASTDDS_DEFAULT_PROFILES_FILE", "FASTDDS_BUILTIN_TRANSPORTS",
                "ROS_DISCOVERY_SERVER", "ROS_SUPER_CLIENT"):
        os.environ.pop(key, None)
    os.environ["FASTRTPS_DEFAULT_PROFILES_FILE"] = str(path)


def main():
    config = load_config(__file__)
    resolve_model_variant(config)
    ros = config.get("ros", {})
    if int(ros.get("robot_domain_id", 0)) != 0 or ros.get("core_domain_id") is not None:
        # A Core context here would carry the robot-facing profile.
        raise ValueError("M20 requires robot_domain_id 0 and core_domain_id null")
    os.environ["RMW_IMPLEMENTATION"] = "rmw_fastrtps_cpp"
    os.environ["ROS_LOCALHOST_ONLY"] = "0"
    with tempfile.TemporaryDirectory(prefix="lynx-m20-") as scratch:
        configure_body_dds(Path(scratch) / "robot-dds.xml", config)
        run_driver(__file__, "deep-robotics-lynx-m20-driver",
                   "deep-robotics-lynx-m20-device-bundle", build_plugins)


if __name__ == "__main__":
    main()
