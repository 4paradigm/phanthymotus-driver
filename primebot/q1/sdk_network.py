"""Bind the Q1 SDK's Fast DDS transport to the wired link the host already has.

The driver never configures the host network. On an external Orin the wired
port facing the Q1 is set up once, as a NetworkManager profile (see README);
here we only find which local address the kernel uses to reach the Q1 and
pin the vendor profile's UDP transport to it.
"""
try:
    import fcntl
except ModuleNotFoundError:  # pragma: no cover - Windows development hosts
    fcntl = None
import os
import socket
import struct
import tempfile
import xml.etree.ElementTree as ET
from contextlib import contextmanager
from ipaddress import IPv4Address, IPv4Network
from pathlib import Path


FASTRTPS_NS = "http://www.eprosima.com/XMLSchemas/fastRTPS_Profiles"
SIOCGIFADDR = 0x8915
SIOCGIFNETMASK = 0x891B


def is_wired_port(interface):
    netdev = Path("/sys/class/net") / interface
    return ((netdev / "device").exists()
            and not (netdev / "wireless").exists() and not (netdev / "phy80211").exists()
            and not (netdev / "master").exists() and not any(netdev.glob("upper_*"))
            and (netdev / "type").read_text().strip() == "1"
            and (netdev / "carrier").read_text().strip() == "1")


def source_address(peer):
    """The local IPv4 the kernel would use to reach *peer*. A UDP connect sends nothing."""
    with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as probe:
        probe.connect((peer, 9))
        return probe.getsockname()[0]


def interface_addresses():
    """{interface: (address, netmask)} for every interface with an IPv4 address."""
    if fcntl is None:
        raise OSError("interface address discovery requires POSIX fcntl")
    found = {}
    with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as sock:
        for _, name in socket.if_nameindex():
            packed = struct.pack("256s", name.encode()[:15])
            try:
                address = socket.inet_ntoa(fcntl.ioctl(sock.fileno(), SIOCGIFADDR, packed)[20:24])
                netmask = socket.inet_ntoa(fcntl.ioctl(sock.fileno(), SIOCGIFNETMASK, packed)[20:24])
            except OSError:
                continue
            found[name] = (address, netmask)
    return found


def wired_endpoint(robot_ip):
    """(interface, local address) of the direct wired link to the Q1, or None on the Q1 itself.

    Raises RuntimeError when the Q1 is not reachable over a directly attached
    Ethernet port: no route, a route through a gateway, or a wireless port.
    """
    peer = str(IPv4Address(robot_ip))
    try:
        local = source_address(peer)
    except OSError as exc:
        raise RuntimeError(f"No route to Q1 {peer}: {exc}") from exc
    if local == peer:
        return None  # The bundle runs on the Q1 and the SDK address is its own.
    for interface, (address, netmask) in interface_addresses().items():
        if address != local:
            continue
        on_link = IPv4Address(peer) in IPv4Network(f"{address}/{netmask}", strict=False)
        if on_link and is_wired_port(interface):
            print(f"[q1] SDK peer {peer} via {interface} ({local})", flush=True)
            return interface, local
        raise RuntimeError(f"No direct Ethernet link to Q1 {peer} (kernel selects {interface}, {local})")
    raise RuntimeError(f"No interface owns {local}, the source address for Q1 {peer}")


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
    endpoint = wired_endpoint(peer) if peer else None
    if endpoint is None:
        yield str(default_profile)
        return

    # Humble's Fast DDS resolves this path with realpath() before opening the XML.
    with tempfile.TemporaryDirectory(prefix="q1-dds-") as directory:
        profile_path = Path(directory) / "fastdds.xml"
        write_wired_profile(default_profile, endpoint[1], profile_path)
        yield str(profile_path)


@contextmanager
def configure_robot_dds():
    """Select the direct-wired vendor profile for this process.

    Fast DDS profiles are process-wide, so every caller must be a dedicated
    worker process on the robot network — never the driver process that talks
    to Core on domain 42. The yielded scope must outlive rclpy.init() and the
    node, because a generated profile lives in a temporary directory.
    """
    from ament_index_python.packages import get_package_share_directory

    default = Path(get_package_share_directory("aimdk_msgs")) / "config/fastdds_profiles.xml"
    with vendor_profile(default) as profile:
        for key in ("FASTRTPS_DEFAULT_PROFILES_FILE", "FASTDDS_DEFAULT_PROFILES_FILE"):
            os.environ[key] = profile
        # A wired robot link is not localhost; a stale ROS_LOCALHOST_ONLY=1 in
        # the environment would silently hide every vendor topic.
        if os.environ.get("Q1_ROBOT_IP"):
            os.environ["ROS_LOCALHOST_ONLY"] = "0"
        yield profile


@contextmanager
def vendor_node(name, domain):
    """A ROS node on the robot network, under the wired vendor profile."""
    import rclpy

    with configure_robot_dds():
        rclpy.init(domain_id=domain)
        try:
            node = rclpy.create_node(name, start_parameter_services=False)
            try:
                yield node
            finally:
                node.destroy_node()
        finally:
            rclpy.try_shutdown()
