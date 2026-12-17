import sys, unittest, pathlib
from unittest.mock import Mock,patch
from types import SimpleNamespace as N
DRIVER=pathlib.Path(__file__).resolve().parents[1]/"deep_robotics"/"lynx_m20"
sys.path.insert(0,str(DRIVER))
from thermal_camera import build

class CardTest(unittest.TestCase):
    def test_registration(self):
        self.assertIn('from thermal_camera import build', (DRIVER/"device.py").read_text(encoding="utf-8"))
        self.assertNotIn('name: thermal_camera,', (DRIVER/"driver.yaml").read_text(encoding="utf-8"))
        self.assertIn('thermal_camera.py', (DRIVER/"Dockerfile").read_text(encoding="utf-8"))
        self.assertIn('thermal_camera:', (DRIVER/"config.yaml").read_text(encoding="utf-8"))
        self.assertNotIn('thermometry.py', (DRIVER/"Dockerfile").read_text(encoding="utf-8"))
        self.assertNotIn('thermometry', (DRIVER/"device.py").read_text(encoding="utf-8"))

        import yaml
        config = yaml.safe_load((DRIVER / "config.yaml").read_text(encoding="utf-8"))
        self.assertEqual(201, config["thermal_camera"]["snapshot_channel_id"])
        self.assertEqual(202, config["thermal_camera"]["rtsp_channel_id"])

    def test_no_boot_capture(self):
        card=build(None,"test",{})
        card.client.request=Mock()
        card.start()
        self.assertEqual("error",card.dispatch("start",{})["state"])
        card.client.request.assert_not_called()
        self.assertEqual("idle",card.dispatch("stop",{})["state"])
