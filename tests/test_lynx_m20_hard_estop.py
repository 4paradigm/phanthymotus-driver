"""Hard E-stop raw-code and freshness contract (no physical operation)."""
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import Mock
import sys
import unittest

ROOT = Path(__file__).resolve().parents[1]
DRIVER = ROOT / "deep_robotics" / "lynx_m20"
sys.path[:0] = [str(ROOT), str(DRIVER)]
from hard_estop import HardEstopStatus
from device import M20Nodes, M20StatePlugin


class HardEstopTests(unittest.TestCase):
    def test_no_sample_is_unknown(self):
        s = HardEstopStatus().snapshot()
        self.assertEqual("waiting", s["sample_status"])
        self.assertIsNone(s["value"])
        self.assertIsNone(s["estop_engaged"])

    def test_raw_codes_never_claim_semantics(self):
        clock = Mock(return_value=10)
        s = HardEstopStatus(clock=clock)
        for code in (0, 1, 2, -1):
            r = s.update(code)
            self.assertEqual("fresh", r["sample_status"])
            self.assertEqual(code, r["value"])
            self.assertIsNone(r["estop_engaged"])
            self.assertFalse(r["meaning_verified"])

    def test_invalid_and_stale_do_not_retain_active_raw_value(self):
        clock = Mock(return_value=10)
        s = HardEstopStatus(clock=clock)
        s.update(1)
        clock.return_value = 13.1
        self.assertEqual("stale", s.snapshot()["sample_status"])
        self.assertIsNone(s.snapshot()["value"])
        for v in [True, None, 1.5, 2**31]:
            self.assertEqual("invalid", s.update(v)["sample_status"])
            self.assertIsNone(s.snapshot()["value"])

    def test_existing_subscription_and_card_info(self):
        import threading, json
        nodes = object.__new__(M20Nodes)
        nodes.lock = threading.Lock()
        nodes.values = {}
        nodes.hard_estop = HardEstopStatus()
        nodes.streams = {"hard_estop": {"topic": "/robot/lynx_m20/hard_estop", "robot_topic": "/HES_STATUS", "format": "data/json"}}
        nodes.rtsp_streams = {}
        nodes.native = Mock()
        pub = Mock()
        cb = nodes._callback("hard_estop", pub, as_json=True, string_type=SimpleNamespace)
        class Msg:
            value = 1
            def get_fields_and_field_types(self):
                return {"value": "int32"}
        cb(Msg())
        payload = json.loads(pub.publish.call_args.args[0].data)
        self.assertEqual(1, payload["value"])
        self.assertIsNone(payload["estop_engaged"])
        info = M20StatePlugin(nodes).dispatch("info", {"_tool_name": "hard_estop"})
        self.assertEqual("fresh", info["sample_status"])
        self.assertEqual([{"topic": "/robot/lynx_m20/hard_estop", "format": "data/json"}], info["topic_out"])
        self.assertTrue(info["shared_sampling"])
        self.assertEqual("idle", M20StatePlugin(nodes).dispatch("stop", {"_tool_name": "hard_estop"})["state"])
        self.assertEqual(1, nodes.hard_estop.snapshot()["value"])
        nodes.hard_estop.received -= 4
        self.assertIsNone(nodes.snapshot()["hard_estop"]["value"])
        self.assertEqual("stale", nodes.snapshot()["hard_estop"]["sample_status"])
