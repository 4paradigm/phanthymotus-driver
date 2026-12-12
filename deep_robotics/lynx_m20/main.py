#!/usr/bin/env python3
"""云深处山猫 M20 MCP Driver 入口。"""

import ipaddress
import os
import socket
import tempfile
from pathlib import Path

from common.vendor_runtime import load_config, run_driver
from device import build_plugins


def configure_body_dds(path, config):
    """Select the actual robot route before creating any DDS participant."""
    server = config.get("basic_server", {})
    host = ipaddress.IPv4Address(server.get("host", "10.21.31.103"))
    network = ipaddress.IPv4Network(f"{host}/24", strict=False)
    if network not in (ipaddress.IPv4Network("10.21.31.0/24"),
                       ipaddress.IPv4Network("10.21.33.0/24")):
        raise RuntimeError("Unsupported M20 robot subnet")
    # UDP connect selects the route without sending packets.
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
    os.environ.pop("FASTDDS_DEFAULT_PROFILES_FILE", None)
    os.environ.pop("FASTDDS_BUILTIN_TRANSPORTS", None)
    os.environ["FASTRTPS_DEFAULT_PROFILES_FILE"] = str(path)


def main():
    with tempfile.TemporaryDirectory(prefix="lynx-m20-") as scratch:
        core_profile = os.environ.get("M20_CORE_FASTDDS_PROFILE")
        if core_profile:
            if not Path(core_profile).is_file():
                raise RuntimeError("Missing Agent Core FastDDS profile")
            configure_body_dds(Path(scratch) / "robot-dds.xml", load_config(__file__))
        options = {"core_domain_override": None} if core_profile else {}
        run_driver(__file__, "deep-robotics-lynx-m20-driver", "deep-robotics-lynx-m20-device-bundle", build_plugins, **options)


if __name__ == "__main__":
    main()
