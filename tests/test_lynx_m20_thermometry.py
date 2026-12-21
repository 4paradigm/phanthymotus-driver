import sys, unittest, pathlib
from unittest.mock import Mock,patch
from types import SimpleNamespace as N
DRIVER=pathlib.Path(__file__).resolve().parents[1]/"deep_robotics"/"lynx_m20"
sys.path.insert(0,str(DRIVER))
from thermometry import build
import json
def test_conversion():
    from thermometry import parse,path
    raw=json.dumps({"ThermometryRulesTemperatureInfoList":{"ThermometryRulesTemperatureInfo":[{"id":2,"minTemperature":10.1,"averageTemperature":20.2,"maxTemperature":30.3,"isFreezedata":False}]}}).encode()
    assert parse(raw)["rules"][0]["max_c"]==30.3
    assert path({"channel_id":2,"scene_id":1})=="/ISAPI/Thermal/channels/2/thermometry/1/rulesTemperatureInfo?format=json"
    try:parse(b'{"statusCode":4}')
    except KeyError:pass
    else:raise AssertionError("error treated as temperature")

class CardTest(unittest.TestCase):
    def test_conversion(self):test_conversion()
    def test_registration(self):
        self.assertIn('from thermometry import build', (DRIVER/"device.py").read_text(encoding="utf-8"))
        self.assertNotIn('name: thermometry,', (DRIVER/"driver.yaml").read_text(encoding="utf-8"))
        self.assertIn('thermometry.py', (DRIVER/"Dockerfile").read_text(encoding="utf-8"))
        self.assertIn('thermometry:', (DRIVER/"config.yaml").read_text(encoding="utf-8"))
        self.assertNotIn('host_health', (DRIVER/"device.py").read_text(encoding="utf-8"))
        self.assertNotIn('host_health', (DRIVER/"Dockerfile").read_text(encoding="utf-8"))
        self.assertNotIn('host_health', (DRIVER/"config.yaml").read_text(encoding="utf-8"))
        self.assertNotIn('host_health', (DRIVER/"driver.yaml").read_text(encoding="utf-8"))

    def test_query_disabled(self):
        self.assertEqual("error",build(None,"test",{}).dispatch("query",{})["state"])

    def test_unverified_start_does_not_start_device_io(self):
        client=Mock()
        card=build(None,"test",{"enabled":True,"channel_id":2,"scene_id":1})
        card.client=client
        self.assertEqual("error",card.dispatch("start",{})["state"])
        self.assertEqual("idle",card.dispatch("info",{})["state"])
        client.request.assert_not_called()
        client.request_response.assert_not_called()

    def test_tool_keeps_both_compatible_output_topics(self):
        card = build(None, "test", {"enabled": True})
        self.assertEqual("thermometry", card.get_tool()["name"])
        self.assertEqual(
            [
                {"topic": "/test/lynx_m20/thermometry/matrix", "format": "data/json"},
                {"topic": "/test/lynx_m20/thermometry", "format": "data/json"},
            ],
            card.get_tool()["topic_out"],
        )
