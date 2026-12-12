import sys, unittest, pathlib
from unittest.mock import Mock,patch
from types import SimpleNamespace as N
DRIVER=pathlib.Path(__file__).resolve().parents[1]/"deep_robotics"/"lynx_m20"
sys.path.insert(0,str(DRIVER))
from inspection_camera import build
def test_conversion():
    from rtsp_camera import Frames,MAX_FRAME
    p=Frames()
    assert p.feed(b"junk\xff")==[]
    assert p.feed(b"\xd8abc")==[]
    assert p.feed(b"\xff\xd9\xff\xd8x\xff\xd9")==[b"\xff\xd8abc\xff\xd9",b"\xff\xd8x\xff\xd9"]
    assert p.feed(b"\xff\xd8"+b"x"*(MAX_FRAME+1))==[] and len(p.buf)==0

class CardTest(unittest.TestCase):
    def test_conversion(self):test_conversion()
    def test_registration(self):
        self.assertIn('from inspection_camera import build', (DRIVER/"device.py").read_text(encoding="utf-8"))
        self.assertNotIn('name: inspection_camera,', (DRIVER/"driver.yaml").read_text(encoding="utf-8"))
        self.assertIn('inspection_camera.py', (DRIVER/"Dockerfile").read_text(encoding="utf-8"))
        self.assertIn('inspection_camera:', (DRIVER/"config.yaml").read_text(encoding="utf-8"))

    def test_no_boot_capture(self):
        card=build(None,"test",{})
        with patch("rtsp_camera.subprocess.Popen") as spawn:
            card.start()
            self.assertEqual("error",card.dispatch("start",{})["state"])
            spawn.assert_not_called()
        self.assertEqual("idle",card.dispatch("stop",{})["state"])
