import io
import os
import sys
import tempfile
import unittest
import xml.etree.ElementTree as ET
from pathlib import Path
from unittest.mock import patch

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from sdk_network import FASTRTPS_NS, vendor_profile, wired_endpoint, write_wired_profile


class SDKNetworkTest(unittest.TestCase):
    def _sysfs(self, tmp, wireless=False):
        iface = Path(tmp) / "eno1"
        (iface / "device").mkdir(parents=True)
        (iface / "type").write_text("1")
        (iface / "carrier").write_text("1")
        if wireless:
            (iface / "wireless").mkdir()
        return Path(tmp)

    def test_direct_ethernet_only(self):
        addresses = {"wlan0": ("10.100.128.5", "255.255.224.0"), "eno1": ("10.1.1.99", "255.255.255.0")}
        with tempfile.TemporaryDirectory() as tmp:
            net = self._sysfs(tmp)
            with patch("sdk_network.Path", return_value=net), \
                    patch("sdk_network.interface_addresses", return_value=addresses), \
                    patch("sdk_network.source_address", return_value="10.1.1.99") as source:
                self.assertEqual(wired_endpoint("10.1.1.100"), ("eno1", "10.1.1.99"))
                # Reached through a gateway: the kernel picks the Wi-Fi address.
                source.return_value = "10.100.128.5"
                with self.assertRaisesRegex(RuntimeError, "No direct Ethernet"):
                    wired_endpoint("10.1.1.100")
                source.side_effect = OSError(101, "Network is unreachable")
                with self.assertRaisesRegex(RuntimeError, "No route"):
                    wired_endpoint("10.1.1.100")
        with tempfile.TemporaryDirectory() as tmp:
            net = self._sysfs(tmp, wireless=True)
            with patch("sdk_network.Path", return_value=net), \
                    patch("sdk_network.interface_addresses", return_value=addresses), \
                    patch("sdk_network.source_address", return_value="10.1.1.99"):
                with self.assertRaisesRegex(RuntimeError, "No direct Ethernet"):
                    wired_endpoint("10.1.1.100")

    def test_onboard_and_explicit_profile(self):
        with patch.dict(os.environ, {"Q1_ROBOT_IP": "10.1.1.100"}, clear=True):
            # On the Q1 the controller address is local.
            with patch("sdk_network.source_address", return_value="10.1.1.100"):
                with vendor_profile("vendor.xml") as profile:
                    self.assertEqual(profile, "vendor.xml")
            os.environ["Q1_FASTDDS_PROFILE"] = "custom.xml"
            with patch("sdk_network.source_address", side_effect=AssertionError("unexpected lookup")):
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
                patch("sdk_network.wired_endpoint", return_value=("eno1", "10.1.1.99")):
            with vendor_profile(io.StringIO(original)) as filename:
                # The Fast DDS XML loader opens the canonical filename, not the original handle.
                canonical = Path(os.path.realpath(filename, strict=True))
                self.assertEqual(ET.parse(canonical).findtext(".//{*}address"), "10.1.1.99")
            self.assertFalse(canonical.exists())


if __name__ == "__main__":
    unittest.main()
