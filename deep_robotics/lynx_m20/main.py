#!/usr/bin/env python3
"""M20 entry: the body and Core must use different FastDDS processes."""
import ipaddress
import os
import socket
import tempfile
import xml.etree.ElementTree as ET
from pathlib import Path

from common.vendor_runtime import load_config, run_driver
from device import build_plugins, resolve_model_variant

CORE_PROFILE = "/opt/phanthy-motus/dds-local.xml"
ROBOT_NETWORKS = (ipaddress.IPv4Network("10.21.31.0/24"),
                  ipaddress.IPv4Network("10.21.33.0/24"))


def validate_core_profile(path):
    """Fail closed if the fleet's loopback profile is missing or not isolated."""
    try:
        root = ET.parse(path).getroot()
        profiles = root.find("{*}profiles")
        participants = profiles.findall("{*}participant")
        if len(participants) != 1 or participants[0].get("is_default_profile") != "true":
            raise ValueError("expected one default participant")
        rtps = participants[0].find("{*}rtps")
        descriptors = profiles.findall("{*}transport_descriptors/{*}transport_descriptor")
        if len(descriptors) != 1 or rtps.findtext("{*}useBuiltinTransports", "").strip() != "false":
            raise ValueError("unexpected transport or enabled built-in transports")
        descriptor = descriptors[0]
        transport_id = descriptor.findtext("{*}transport_id", "").strip()
        selected = [item.text.strip() for item in rtps.findall("{*}userTransports/{*}transport_id")]
        addresses = [item.text.strip() for item in descriptor.findall("{*}interfaceWhiteList/{*}address")]
        if (not transport_id or selected != [transport_id] or
                descriptor.findtext("{*}type", "").strip() != "UDPv4" or
                addresses != ["127.0.0.1"]):
            raise ValueError("Core must select one loopback-only UDPv4 transport")
    except (OSError, ET.ParseError, AttributeError, ValueError) as exc:
        raise RuntimeError("Invalid or missing Agent Core loopback FastDDS profile") from exc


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
    if int(ros.get("robot_domain_id", 0)) != 0 or int(ros.get("core_domain_id", 42)) != 42:
        raise ValueError("M20 requires robot domain 0 and Core domain 42")
    core_profile = Path(os.environ.get("M20_CORE_FASTDDS_PROFILE", CORE_PROFILE))
    validate_core_profile(core_profile)
    os.environ["M20_CORE_FASTDDS_PROFILE"] = str(core_profile.resolve())
    os.environ["RMW_IMPLEMENTATION"] = "rmw_fastrtps_cpp"
    os.environ["ROS_LOCALHOST_ONLY"] = "0"
    with tempfile.TemporaryDirectory(prefix="lynx-m20-") as scratch:
        configure_body_dds(Path(scratch) / "robot-dds.xml", config)
        # Like the existing process-isolated vendor driver, the parent has
        # no domain-42 participant; only the spawned bridge uses loopback.
        run_driver(__file__, "deep-robotics-lynx-m20-driver",
                   "deep-robotics-lynx-m20-device-bundle", build_plugins,
                   core_domain_override=None)


if __name__ == "__main__":
    main()
