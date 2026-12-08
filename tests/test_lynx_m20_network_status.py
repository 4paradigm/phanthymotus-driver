import sys, unittest, pathlib
from unittest.mock import Mock,patch
from types import SimpleNamespace as N
DRIVER=pathlib.Path(__file__).resolve().parents[1]/"deep_robotics"/"lynx_m20"
sys.path.insert(0,str(DRIVER))
from network_status import build
import tempfile
from pathlib import Path
def test_conversion():
    from network_status import snapshot
    with tempfile.TemporaryDirectory() as d:
        p=Path(d);dev=p/"eth0";dev.mkdir();(dev/"operstate").write_text("up")
        (dev/"carrier").write_text("1")
        route=p/"route";route.write_text("Iface Destination Gateway Flags RefCnt Use Metric Mask\neth0 00000000 0100000A 0003 0 0 10 00000000\n")
        out=snapshot(p,route)
        assert out["interfaces"]["eth0"]["carrier"]==1
        assert out["default_ipv4_routes"][0]["gateway"]=="10.0.0.1"
        assert out["cellular_registered"] is None

class CardTest(unittest.TestCase):
    def test_conversion(self):test_conversion()
    def test_registration(self):
        self.assertIn('from network_status import build', (DRIVER/"device.py").read_text(encoding="utf-8"))
        self.assertIn('name: network_status,', (DRIVER/"driver.yaml").read_text(encoding="utf-8"))
        self.assertIn('network_status.py', (DRIVER/"Dockerfile").read_text(encoding="utf-8"))
        self.assertIn('network_status:', (DRIVER/"config.yaml").read_text(encoding="utf-8"))

    def test_query_no_boot_side_effect(self):
        card=build(None,"test",{})
        card.start()
        self.assertEqual("error",card.dispatch("query",{})["state"])
        self.assertEqual("idle",card.dispatch("stop",{})["state"])
