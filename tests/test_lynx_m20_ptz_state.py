import sys,unittest
from pathlib import Path
from unittest.mock import Mock
DRIVER=Path(__file__).resolve().parents[1]/"deep_robotics"/"lynx_m20"
sys.path.insert(0,str(DRIVER))
from ptz_state import build,parse_status,PTZState
RAW=b"<PTZStatus><AbsoluteHigh><azimuth>30</azimuth><elevation>4</elevation><absoluteZoom>10</absoluteZoom></AbsoluteHigh></PTZStatus>"
class StateTest(unittest.TestCase):
    def test_raw_only(self):
        s=parse_status(RAW)
        self.assertEqual({"azimuth":30.,"elevation":4.,"absoluteZoom":10.},s["raw_status"])
        self.assertIsNone(s["pan_deg"])
        self.assertIsNone(s["moving"])
    def test_query_read_only(self):
        c=Mock();c.request.return_value=RAW
        p=PTZState({"enabled":True,"channel_id":1},c)
        self.assertEqual("sensor",p.get_tool()["type"])
        self.assertEqual("ptz_state",p.get_tool()["name"])
        self.assertEqual("fresh",p.dispatch("query",{})["data_status"])
        c.request.assert_called_once_with("/ISAPI/PTZCtrl/channels/1/status")
        c.request.side_effect=OSError()
        self.assertEqual("unavailable",p.dispatch("info",{})["data_status"])
    def test_error_and_duplicate_fields(self):
        for raw in (b"<bad",b"<ResponseStatus/>",b"<PTZStatus><azimuth>1</azimuth><azimuth>2</azimuth></PTZStatus>"):
            with self.assertRaises(ValueError):parse_status(raw)
    def test_disabled_no_network(self):
        c=Mock();p=PTZState({},c)
        self.assertEqual("error",p.dispatch("query",{})["state"])
        c.request.assert_not_called()
