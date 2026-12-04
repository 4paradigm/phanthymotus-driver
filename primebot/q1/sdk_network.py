"""Set up Q1 SDK transport in isolated vendor worker processes."""
import json
import os
import subprocess
import tempfile
import xml.etree.ElementTree as ET
from contextlib import contextmanager
from ipaddress import IPv4Address
from pathlib import Path


FASTRTPS_NS = "http://www.eprosima.com/XMLSchemas/fastRTPS_Profiles"


def is_wired_port(interface):
    netdev = Path("/sys/class/net") / interface
    return ((netdev / "device").exists()
            and not (netdev / "wireless").exists() and not (netdev / "phy80211").exists()
            and not (netdev / "master").exists() and not any(netdev.glob("upper_*"))
            and (netdev / "type").read_text().strip() == "1"
            and (netdev / "carrier").read_text().strip() == "1")


def wired_endpoint(robot_ip):
    peer = str(IPv4Address(robot_ip))
    result = subprocess.check_output(
        ["ip", "-j", "-4", "route", "get", peer], text=True, timeout=5
    )
    route, = json.loads(result)
    interface = route["dev"]
    # The same bundle can run on the Q1 itself, where its Ethernet IP is local.
    if route.get("type") == "local" and interface == "lo":
        return None

    if (route.get("type", "unicast") != "unicast" or "gateway" in route
            or not is_wired_port(interface)):
        raise RuntimeError(f"No direct Ethernet route to Q1 {peer} (selected {interface})")
    local_address = str(IPv4Address(route["prefsrc"]))
    print(f"[q1] SDK peer {peer} via {interface} ({local_address})", flush=True)
    return interface, local_address


def wired_address(robot_ip):
    endpoint = wired_endpoint(robot_ip)
    return endpoint[1] if endpoint is not None else None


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


@contextmanager
def vendor_node(name, domain):
    """Keep the selected Fast DDS profile alive for this worker's ROS participant."""
    from ament_index_python.packages import get_package_share_directory
    import rclpy

    default = Path(get_package_share_directory("aimdk_msgs")) / "config/fastdds_profiles.xml"
    with vendor_profile(default) as profile:
        for key in ("FASTRTPS_DEFAULT_PROFILES_FILE", "FASTDDS_DEFAULT_PROFILES_FILE"):
            os.environ[key] = profile
        if os.environ.get("Q1_ROBOT_IP"):
            os.environ["ROS_LOCALHOST_ONLY"] = "0"
        rclpy.init(domain_id=domain)
        try:
            node = rclpy.create_node(name, start_parameter_services=False)
            try:
                yield node
            finally:
                node.destroy_node()
        finally:
            rclpy.try_shutdown()
