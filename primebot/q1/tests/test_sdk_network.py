import io
import json
import os
import sys
import tempfile
import unittest
import xml.etree.ElementTree as ET
from pathlib import Path
from unittest.mock import patch

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from sdk_network import FASTRTPS_NS, vendor_profile, wired_address, write_wired_profile


class SDKNetworkTest(unittest.TestCase):
    def test_direct_ethernet_only(self):
        route = {"dev": "eno1", "prefsrc": "10.1.1.99"}
        with tempfile.TemporaryDirectory() as tmp:
            net = Path(tmp)
            iface = net / "eno1"
            (iface / "device").mkdir(parents=True)
            (iface / "type").write_text("1")
            (iface / "carrier").write_text("1")
            with patch("sdk_network.Path", return_value=net), patch("sdk_network.subprocess.check_output") as ip:
                ip.return_value = json.dumps([route])
                self.assertEqual(wired_address("10.1.1.100"), "10.1.1.99")
                ip.return_value = json.dumps([{**route, "gateway": "10.1.1.1"}])
                with self.assertRaisesRegex(RuntimeError, "No direct Ethernet"):
                    wired_address("10.1.1.100")
                ip.return_value = json.dumps([route])
                (iface / "wireless").mkdir()
                with self.assertRaisesRegex(RuntimeError, "No direct Ethernet"):
                    wired_address("10.1.1.100")

    def test_onboard_and_explicit_profile(self):
        with patch.dict(os.environ, {"Q1_ROBOT_IP": "10.1.1.100"}, clear=True):
            with patch("sdk_network.subprocess.check_output", return_value='[{"type":"local","dev":"lo"}]'):
                with vendor_profile("vendor.xml") as profile:
                    self.assertEqual(profile, "vendor.xml")
            os.environ["Q1_FASTDDS_PROFILE"] = "custom.xml"
            with patch("sdk_network.subprocess.check_output", side_effect=AssertionError("unexpected route lookup")):
                with vendor_profile("vendor.xml") as profile:
                    self.assertEqual(profile, "custom.xml")

    def test_profile_limits_only_vendor_udp(self):
        original = f"""<profiles xmlns="{FASTRTPS_NS}"><transport_descriptors>
          <transport_descriptor><transport_id>aimdk_udp_transport</transport_id>
            <type>UDPv4</type><sendBufferSize>20971520</sendBufferSize>
          </transport_descriptor></transport_descriptors>
          <participant profile_name="default" is_default_profile="true"/></profiles>"""
        output = io.BytesIO()
        write_wired_profile(io.StringIO(original), "10.1.1.99", output)
        root = ET.fromstring(output.getvalue())
        self.assertEqual(root.findtext(".//{*}interfaceWhiteList/{*}address"), "10.1.1.99")
        self.assertEqual(root.findtext(".//{*}sendBufferSize"), "20971520")
        self.assertEqual(root.find("{*}participant").get("is_default_profile"), "true")

        with patch.dict(os.environ, {"Q1_ROBOT_IP": "10.1.1.100"}, clear=True), \
                patch("sdk_network.wired_address", return_value="10.1.1.99"):
            with vendor_profile(io.StringIO(original)) as filename:
                # The Fast DDS XML loader opens the canonical filename, not the original handle.
                canonical = Path(os.path.realpath(filename, strict=True))
                self.assertEqual(ET.parse(canonical).findtext(".//{*}address"), "10.1.1.99")
            self.assertFalse(canonical.exists())


if __name__ == "__main__":
    unittest.main()
