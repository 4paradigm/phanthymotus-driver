"""Select the Q1 SDK transport inside the vendor reader process."""
import json
import os
import subprocess
import tempfile
import xml.etree.ElementTree as ET
from contextlib import contextmanager
from ipaddress import IPv4Address
from pathlib import Path


FASTRTPS_NS = "http://www.eprosima.com/XMLSchemas/fastRTPS_Profiles"


def wired_address(robot_ip):
    peer = str(IPv4Address(robot_ip))
    result = subprocess.check_output(
        ["ip", "-j", "-4", "route", "get", peer], text=True, timeout=5
    )
    route, = json.loads(result)
    interface = route["dev"]
    # The same bundle can run on the Q1 itself, where its Ethernet IP is local.
    if route.get("type") == "local" and interface == "lo":
        return None

    netdev = Path("/sys/class/net") / interface
    if (route.get("type", "unicast") != "unicast" or "gateway" in route
            or not (netdev / "device").exists()
            or (netdev / "wireless").exists() or (netdev / "phy80211").exists()
            or (netdev / "type").read_text().strip() != "1"
            or (netdev / "carrier").read_text().strip() != "1"):
        raise RuntimeError(f"No direct Ethernet route to Q1 {peer} (selected {interface})")
    local_address = str(IPv4Address(route["prefsrc"]))
    print(f"[q1] SDK peer {peer} via {interface} ({local_address})", flush=True)
    return local_address


def write_wired_profile(default_profile, local_address, output):
    namespace = {"dds": FASTRTPS_NS}
    ET.register_namespace("", FASTRTPS_NS)
    tree = ET.parse(default_profile)
    transport = tree.find(
        "dds:transport_descriptors/dds:transport_descriptor[dds:transport_id='aimdk_udp_transport']",
        namespace,
    )
    if transport is None:
        raise ValueError("Q1 SDK profile is missing aimdk_udp_transport")
    whitelist = transport.find("dds:interfaceWhiteList", namespace)
    if whitelist is None:
        whitelist = ET.SubElement(transport, f"{{{FASTRTPS_NS}}}interfaceWhiteList")
    else:
        whitelist.clear()
    ET.SubElement(whitelist, f"{{{FASTRTPS_NS}}}address").text = local_address
    tree.write(output, encoding="utf-8", xml_declaration=True)


@contextmanager
def vendor_profile(default_profile):
    override = os.environ.get("Q1_FASTDDS_PROFILE")
    if override:
        yield override
        return

    peer = os.environ.get("Q1_ROBOT_IP")
    local_address = wired_address(peer) if peer else None
    if local_address is None:
        yield str(default_profile)
        return

    # Humble's Fast DDS resolves this path with realpath() before opening the XML.
    with tempfile.TemporaryDirectory(prefix="q1-dds-") as directory:
        profile_path = Path(directory) / "fastdds.xml"
        write_wired_profile(default_profile, local_address, profile_path)
        yield str(profile_path)
