"""Independent Q1 TTS Driver exposing the G1-compatible actuator."""
import json
import os
import signal
import subprocess
import tempfile
import threading
import xml.etree.ElementTree as ET
from contextlib import contextmanager
from http.server import ThreadingHTTPServer
from ipaddress import IPv4Address
from pathlib import Path

from common.vendor_runtime import DualDomainROS2, DriverBundle, load_config, make_handler, start_registration
from tts import NativeTtsCard

DRIVER_ID = "primebot-q1-native-tts-driver"
SERVER_NAME = "primebot-q1-native-tts-bundle"
FASTRTPS_NS = "http://www.eprosima.com/XMLSchemas/fastRTPS_Profiles"


@contextmanager
def vendor_profile(default):
    peer = str(IPv4Address(os.environ.get("Q1_ROBOT_IP", "10.1.1.100")))
    route, = json.loads(subprocess.check_output(["ip", "-j", "-4", "route", "get", peer], text=True, timeout=5))
    if route.get("type") == "local" and route.get("dev") == "lo":
        yield str(default)  # The bundle runs on the Q1 itself.
        return
    if route.get("type", "unicast") != "unicast" or "gateway" in route or "dev" not in route:
        raise RuntimeError(f"No direct wired route to Q1 {peer} (route {route})")
    dev = Path("/sys/class/net") / route["dev"]
    wired = ((dev / "device").exists() and (dev / "type").read_text().strip() == "1"
             and (dev / "carrier").read_text().strip() == "1"
             and not any((dev / name).exists() for name in ("wireless", "phy80211", "master"))
             and not any(dev.glob("upper_*")))
    if not wired:
        raise RuntimeError(f"No direct wired route to Q1 {peer} (selected {route['dev']})")
    ET.register_namespace("", FASTRTPS_NS)
    tree = ET.parse(default)
    ns = {"d": FASTRTPS_NS}
    transport = tree.find("d:transport_descriptors/d:transport_descriptor[d:transport_id='aimdk_udp_transport']", ns)
    if transport is None:
        raise ValueError("Q1 SDK profile is missing aimdk_udp_transport")
    for white in transport.findall("d:interfaceWhiteList", ns):
        transport.remove(white)
    white = ET.SubElement(transport, f"{{{FASTRTPS_NS}}}interfaceWhiteList")
    ET.SubElement(white, f"{{{FASTRTPS_NS}}}address").text = str(IPv4Address(route["prefsrc"]))
    with tempfile.TemporaryDirectory(prefix="q1-dds-") as tmp:
        path = Path(tmp) / "fastdds.xml"
        tree.write(path, encoding="utf-8", xml_declaration=True)
        yield str(path)


def run():
    from ament_index_python.packages import get_package_share_directory
    from common import logsafe
    logsafe.install()
    config = load_config(__file__)
    port = config.get("mcp_port", 15795)
    if type(port) is not int or not 15700 <= port <= 15799:
        raise ValueError("MCP port must be an integer in 15700-15799")
    default = Path(get_package_share_directory("aimdk_msgs")) / "config/fastdds_profiles.xml"
    with vendor_profile(default) as profile:
        os.environ.update(FASTRTPS_DEFAULT_PROFILES_FILE=profile, FASTDDS_DEFAULT_PROFILES_FILE=profile,
                          ROS_LOCALHOST_ONLY="0")
        ros2 = DualDomainROS2(int(config.get("robot_domain_id", 0)), None)
        bundle = server = None

        try:
            ros2.start_spin()
            bundle = DriverBundle([NativeTtsCard(ros2)])
            server = ThreadingHTTPServer(("127.0.0.1", port), make_handler(lambda: bundle, SERVER_NAME, DRIVER_ID))
            for sig in (signal.SIGTERM, signal.SIGINT):
                signal.signal(sig, lambda *_: threading.Thread(target=server.shutdown, daemon=True).start())
            bundle.start_all()
            start_registration(server.server_port, config, DRIVER_ID, advertise_host="127.0.0.1")
            server.serve_forever()
        finally:
            if bundle:
                bundle.stop_all()
            if server:
                server.server_close()
            ros2.shutdown()


if __name__ == "__main__":
    run()
