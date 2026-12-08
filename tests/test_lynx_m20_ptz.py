import sys, unittest, pathlib
from unittest.mock import Mock,patch
from types import SimpleNamespace as N
DRIVER=pathlib.Path(__file__).resolve().parents[1]/"deep_robotics"/"lynx_m20"
sys.path.insert(0,str(DRIVER))
from ptz import build
def test_conversion():
    from ptz import parse_status,path
    raw=b'<PTZStatus xmlns="http://www.isapi.org/ver20/XMLSchema"><AbsoluteHigh><azimuth>30</azimuth><elevation>4</elevation><absoluteZoom>10</absoluteZoom></AbsoluteHigh></PTZStatus>'
    assert parse_status(raw)["raw_status"]=={"azimuth":30.,"elevation":4.,"absoluteZoom":10.}
    assert path({"channel_id":1})=="/ISAPI/PTZCtrl/channels/1/status"
    try:parse_status(b"<ResponseStatus><statusCode>4</statusCode></ResponseStatus>")
    except ValueError:pass
    else:raise AssertionError("error response accepted")

class CardTest(unittest.TestCase):
    def test_conversion(self):test_conversion()
    def test_registration(self):
        self.assertIn('from ptz import build', (DRIVER/"device.py").read_text(encoding="utf-8"))
        self.assertIn('name: ptz,', (DRIVER/"driver.yaml").read_text(encoding="utf-8"))
        self.assertIn('ptz.py', (DRIVER/"Dockerfile").read_text(encoding="utf-8"))
        self.assertIn('ptz:', (DRIVER/"config.yaml").read_text(encoding="utf-8"))

    def test_disabled(self):
        self.assertEqual("error",build(None,"test",{}).dispatch("query",{})["state"])
