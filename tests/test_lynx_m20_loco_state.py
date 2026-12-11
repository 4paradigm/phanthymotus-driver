import json
import pathlib
import sys
import threading
import unittest
from unittest.mock import Mock, patch

ROOT = pathlib.Path(__file__).resolve().parents[1]
DRIVER = ROOT / "deep_robotics" / "lynx_m20"
sys.path[:0] = [str(ROOT), str(DRIVER)]
from loco_state import motion_sample
from device import M20Nodes, M20StatePlugin


class String:
    data = ""


def raw(speed=0.0, stamp=None):
    return {"header":{"frame_id":0,"stamp":stamp or {"sec":0,"nanosec":0}},
            "data":{"vel_x":speed,"vel_y":0.0,"vel_yaw":0.003290539,"height":0.0812,
                    "motion_state":{"state":0},"gait_state":{"gait":0}}}


class LocoStateTests(unittest.TestCase):
    def setUp(self):
        self.nodes = object.__new__(M20Nodes)
        self.nodes.lock = threading.Lock()
        self.nodes.values = {}
        self.nodes._motion_received_mono = None
        self.nodes._last_motion_state = None
        self.nodes._last_gait = None
        self.nodes.native = Mock()
        self.nodes.publish_motion_event = Mock()
        self.nodes.streams = {"motion_info":{"robot_topic":"/MOTION_INFO","topic":"/host/lynx_m20/loco_state","format":"data/json"}}
        self.nodes.rtsp_streams = {}
        self.pub = Mock()
        self.cb = self.nodes._callback("motion_info", self.pub, as_json=True, string_type=String)
        self.plugin = M20StatePlugin(self.nodes)

    def query(self, action="info"):
        return self.plugin.dispatch(action, {"_tool_name":"loco_state"})

    def feed(self, data, mono=100.0, wall=1234.5):
        with patch("device.time.monotonic",return_value=mono), patch("device.time.time",return_value=wall), patch("device.jsonable",return_value=data):
            self.cb(object())
        return json.loads(self.pub.publish.call_args.args[0].data)

    def test_normalize_zero_stamp_and_zero_values(self):
        sample = motion_sample(raw(),1234500)
        self.assertEqual(sample["motion_state"],0)
        self.assertEqual(sample["gait_state"],0)
        self.assertEqual(sample["vel_x"],0.0)
        self.assertFalse(sample["source_stamp_present"])
        self.assertEqual(sample["received_at_ms"],1234500)

    def test_missing_and_nonfinite_never_faked(self):
        s=motion_sample({"data":{"vel_x":float("nan"),"vel_y":True,"motion_state":{"state":"1"}}},10)
        self.assertIsNone(s["vel_x"]); self.assertIsNone(s["vel_y"])
        self.assertIsNone(s["motion_state"]);self.assertIsNone(s["height"])
        json.dumps(s,allow_nan=False)

    def test_source_stamp_distinct_from_receipt(self):
        s=motion_sample(raw(stamp={"sec":10,"nanosec":20}),1234500)
        self.assertTrue(s["source_stamp_present"])
        self.assertEqual((s["source_stamp_sec"],s["source_stamp_nanosec"]),(10,20))
        self.assertEqual(s["received_at_ms"],1234500)

    def test_waiting_before_first_sample(self):
        info=self.query()
        self.assertEqual(info["data_status"],"waiting_for_data")
        self.assertIsNone(info["sample"]);self.assertFalse(info["ready"])

    def test_repeated_zero_stamp_updates_and_preserves_internal_feedback(self):
        self.feed(raw(0.1))
        out=self.feed(raw(0.2),mono=100.05,wall=1234.55)
        self.assertEqual(out["vel_x"],0.2)
        self.assertFalse(out["source_stamp_present"])
        self.assertEqual(self.pub.publish.call_count,2)
        self.assertEqual(self.nodes.motion_summary()["vel_x"],0.2)
        self.assertEqual(self.nodes.values["motion_info"]["header"],raw()["header"])
        self.assertEqual(self.nodes.publish_motion_event.call_count,2)

    def test_freshness_uses_monotonic_time(self):
        out=self.feed(raw())
        with patch("device.time.monotonic",return_value=100.25):
            info=self.query("loco_state")
            self.assertEqual(info["data_status"],"fresh")
            self.assertEqual(info["sample"],out)
            self.assertTrue(info["ready"])
            self.assertEqual(info["age_ms"],250)
        with patch("device.time.monotonic",return_value=101.01):
            info=self.query()
            self.assertEqual(info["data_status"],"stale")
            self.assertIsNone(info["sample"]);self.assertFalse(info["ready"])

    def test_invalid_sample_distinct_from_waiting(self):
        self.feed({"header":{},"data":{}})
        with patch("device.time.monotonic",return_value=100.1):
            info=self.query()
            self.assertEqual(info["data_status"],"invalid")
            self.assertFalse(info["ready"]);self.assertIsNone(info["sample"])

    def test_only_one_public_motion_state_and_authoritative_topic(self):
        tools={t["name"]:t for t in self.plugin.get_tools()}
        self.assertIn("loco_state",tools)
        for name in ("motion_info","native_motion_status","native_basic_status"):
            self.assertNotIn(name,tools)
        self.assertEqual(tools["loco_state"]["topic_out"],self.query()["topic_out"])
        self.assertEqual(tools["loco_state"]["type"],"sensor")
        self.assertIn("native_device_status",tools)
        self.nodes.native.request.assert_not_called()

    def test_card_lifecycle_does_not_interrupt_shared_feedback(self):
        self.assertEqual(self.query("start")["state"],"running")
        self.assertEqual(self.query("stop")["state"],"idle")
        self.feed(raw())
        with patch("device.time.monotonic",return_value=100.1):
            self.assertTrue(self.query()["ready"])
        self.nodes.native.request.assert_not_called()

    def test_registration_keeps_one_subscription_and_other_cards(self):
        source=(DRIVER/"device.py").read_text(encoding="utf-8")
        self.assertEqual(source.count('("motion_info", MotionInfo, "/MOTION_INFO"'),1)
        self.assertNotIn('tool("native_motion_status"',source)
        self.assertNotIn('tool("native_basic_status"',source)
        manifest=(DRIVER/"driver.yaml").read_text(encoding="utf-8")
        self.assertEqual(manifest.count("name: loco_state,"),1)
        for name in ("motion_info","native_motion_status","native_basic_status"):
            self.assertNotIn("name: "+name+",",manifest)
        for name in ("motion_events","motion","imu","joints","native_device_status"):
            self.assertIn("name: "+name+",",manifest)
        self.assertIn("loco_state.py",(DRIVER/"Dockerfile").read_text(encoding="utf-8"))
