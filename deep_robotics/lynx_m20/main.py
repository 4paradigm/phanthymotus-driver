#!/usr/bin/env python3
"""云深处山猫 M20 MCP Driver 入口。"""

import os
import socket
import tempfile
from pathlib import Path

from common.vendor_runtime import load_config, run_driver
from device import build_plugins


def configure_body_dds(path):
    server = load_config(__file__).get("basic_server", {})
    with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as sock:
        sock.connect((server.get("host", "10.21.31.103"), server.get("tcp_port", 30001)))
        address = sock.getsockname()[0]
    locators = "".join(
        f"<locator><udpv4><address>{ip}</address></udpv4></locator>"
        for ip in dict.fromkeys(("127.0.0.1", address))
    )
    path.write_text(f'''<dds xmlns="http://www.eprosima.com"><profiles>
  <transport_descriptors><transport_descriptor>
    <transport_id>m20_robot_udp</transport_id><type>UDPv4</type>
    <interfaceWhiteList><address>127.0.0.1</address><address>{address}</address></interfaceWhiteList>
    <sendBufferSize>8388608</sendBufferSize><receiveBufferSize>8388608</receiveBufferSize>
  </transport_descriptor></transport_descriptors>
  <participant profile_name="m20_robot" is_default_profile="true"><rtps>
    <defaultUnicastLocatorList>{locators}</defaultUnicastLocatorList>
    <builtin>
      <metatrafficUnicastLocatorList>{locators}</metatrafficUnicastLocatorList>
      <metatrafficMulticastLocatorList>
        <locator><udpv4><address>239.255.0.1</address></udpv4></locator>
      </metatrafficMulticastLocatorList>
    </builtin>
    <userTransports><transport_id>m20_robot_udp</transport_id></userTransports>
    <useBuiltinTransports>false</useBuiltinTransports>
  </rtps></participant>
</profiles></dds>''', encoding="utf-8")
    os.environ.pop("FASTDDS_DEFAULT_PROFILES_FILE", None)
    os.environ.pop("FASTDDS_BUILTIN_TRANSPORTS", None)
    os.environ["FASTRTPS_DEFAULT_PROFILES_FILE"] = str(path)


if __name__ == "__main__":
    with tempfile.TemporaryDirectory(prefix="lynx-m20-") as scratch:
        if os.environ.get("M20_CORE_FASTDDS_PROFILE"):
            configure_body_dds(Path(scratch) / "robot-dds.xml")
        run_driver(__file__, "deep-robotics-lynx-m20-driver", "deep-robotics-lynx-m20-device-bundle", build_plugins)
