import sys, unittest, pathlib
from unittest.mock import Mock,patch
from types import SimpleNamespace as N
DRIVER=pathlib.Path(__file__).resolve().parents[1]/"deep_robotics"/"lynx_m20"
sys.path.insert(0,str(DRIVER))
from fan import build
import tempfile
from pathlib import Path
def test_conversion():
    from fan import snapshot
    with tempfile.TemporaryDirectory() as d:
        p=Path(d);dev=p/"hwmon0";dev.mkdir()
        (dev/"name").write_text("pwmfan");(dev/"fan1_input").write_text("1234");(dev/"pwm1").write_text("80")
        out=snapshot(p)
        assert out["devices"][0]["rpm"]["fan1_input"]==1234
        assert out["devices"][0]["pwm_raw"]["pwm1"]==80 and not out["control_supported"]
        assert not snapshot(p/"missing")["available"]

class CardTest(unittest.TestCase):
    def test_conversion(self):test_conversion()
    def test_registration(self):
        self.assertIn('from fan import build', (DRIVER/"device.py").read_text(encoding="utf-8"))
        self.assertIn('name: fan,', (DRIVER/"driver.yaml").read_text(encoding="utf-8"))
        self.assertIn('fan.py', (DRIVER/"Dockerfile").read_text(encoding="utf-8"))
        self.assertIn('fan:', (DRIVER/"config.yaml").read_text(encoding="utf-8"))

    def test_disabled(self):
        self.assertEqual("error",build(None,"test",{}).dispatch("query",{})["state"])
