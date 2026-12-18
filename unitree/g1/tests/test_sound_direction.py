"""G1 sound_direction: vendor ASR JSON -> robot-frame speaker direction.

Pins parsing, the 0-180 mapping, index dedupe, expiry to no_event, and the
drops for a missing/out-of-range angle and low confidence. The plugin is
checked with ROS and the Unitree SDK stubbed out.

Run:  python3 -m unittest discover -s unitree/g1/tests -t .
"""

import json
import sys
import types
import unittest
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))

import sound_direction_card as sd  # noqa: E402


class Clock:
    def __init__(self):
        self.now = 100.0

    def __call__(self):
        return self.now


def asr(index=1, angle=90, text="你好", confidence=0.95, **extra):
    data = {"index": index, "timestamp": 29319303490, "text": text, "angle": angle,
            "speaker_id": 0, "sense": "unknown", "confidence": confidence,
            "language": "zh-CN", "is_final": True, **extra}
    return json.dumps({k: v for k, v in data.items() if v is not ...})


def tracker(**kw):
    clock = Clock()
    return sd.SoundDirectionTracker(clock=clock, wall_clock=lambda: 1_700_000_000.5, **kw), clock


class MappingTest(unittest.TestCase):
    def test_zero_right(self):
        self.assertEqual(sd.map_angle(0, "zero_right"), -90.0)
        self.assertEqual(sd.map_angle(90, "zero_right"), 0.0)
        self.assertEqual(sd.map_angle(180, "zero_right"), 90.0)

    def test_zero_left(self):
        self.assertEqual(sd.map_angle(0, "zero_left"), 90.0)
        self.assertEqual(sd.map_angle(180, "zero_left"), -90.0)

    def test_side(self):
        self.assertEqual(sd.side_of(0.0), "center")
        self.assertEqual(sd.side_of(60.0), "left")
        self.assertEqual(sd.side_of(-60.0), "right")

    def test_bad_config_is_loud(self):
        for kw in ({"mapping": "front"}, {"stale_after_s": 0}, {"min_confidence": 2}):
            with self.assertRaises(ValueError):
                sd.SoundDirectionTracker(**kw)


class TrackerTest(unittest.TestCase):
    def test_parse_fresh(self):
        t, _ = tracker()
        out = t.feed(asr(angle=150))
        self.assertEqual(out["state"], "fresh")
        self.assertEqual(out["angle_deg"], 60.0)
        self.assertEqual(out["angle_convention"], "robot_front_0_left_positive_ccw")
        self.assertEqual(out["side"], "left")
        self.assertTrue(out["front_back_ambiguous"])
        self.assertEqual((out["audio_window_start_us"], out["audio_window_end_us"]), (0, 0))
        self.assertEqual((out["text"], out["confidence"], out["index"]), ("你好", 0.95, 1))
        self.assertEqual(out["timestamp_ms"], 1_700_000_000_500)
        self.assertEqual(t.current(), out)

    def test_duplicate_index_is_dropped(self):
        t, _ = tracker()
        self.assertIsNotNone(t.feed(asr(index=7)))
        self.assertIsNone(t.feed(asr(index=7)))
        self.assertIsNotNone(t.feed(asr(index=8)))
        self.assertEqual(t.counts["duplicate"], 1)

    def test_expiry_reports_no_event_once(self):
        t, clock = tracker(stale_after_s=3.0)
        t.feed(asr())
        clock.now += 2.9
        self.assertIsNone(t.expire())
        clock.now += 0.2
        self.assertEqual(t.expire(), {"state": "no_event"})
        self.assertIsNone(t.expire())
        self.assertEqual(t.current(), {"state": "no_event"})

    def test_missing_or_out_of_range_angle_is_dropped(self):
        t, _ = tracker()
        for i, angle in enumerate((..., -1, 181, 90.5, "90", True, None)):
            self.assertIsNone(t.feed(asr(index=i, angle=angle)), angle)
        self.assertEqual(t.counts["invalid_angle"], 7)
        self.assertEqual(t.current(), {"state": "no_event"})

    def test_low_confidence_is_dropped(self):
        t, _ = tracker(min_confidence=0.6)
        self.assertIsNone(t.feed(asr(index=1, confidence=0.5)))
        self.assertIsNone(t.feed(asr(index=2, confidence=...)))
        self.assertIsNotNone(t.feed(asr(index=3, confidence=0.6)))
        self.assertEqual(t.counts["low_confidence"], 2)

    def test_malformed_json_is_counted(self):
        t, _ = tracker()
        for raw in ("not json", "[1]", None):
            self.assertIsNone(t.feed(raw))
        self.assertEqual(t.counts["malformed"], 3)

    def test_play_state_is_not_an_asr_result(self):
        t, _ = tracker()
        self.assertIsNone(t.feed('{"play_state":1}'))
        self.assertIsNone(t.feed('{"play_state":0}'))
        self.assertEqual((t.counts["play_state"], t.counts["invalid_angle"]), (2, 0))
        self.assertIn("wake-up mode", t.info()["message"])

    def test_info_hints_wake_mode_until_a_message_arrives(self):
        t, clock = tracker()
        self.assertIn("wake-up mode", t.info()["message"])
        t.feed(asr())
        clock.now += 1.25
        info = t.info()
        self.assertNotIn("message", info)
        self.assertEqual(info["sound_direction"]["age_ms"], 1250)
        self.assertEqual(info["parameters"]["mapping"], "zero_right")


class FakeNode:
    def __init__(self, name):
        self.timers, self.published = [], []

    def create_publisher(self, *a, **kw):
        return types.SimpleNamespace(publish=lambda msg: self.published.append(json.loads(msg.data)))

    def create_timer(self, period, cb):
        self.timers.append(cb)


class FakeSubscriber:
    last = None

    def __init__(self, topic, kind):
        self.topic = topic
        FakeSubscriber.last = self

    def Init(self, cb, depth):
        self.cb = cb


def _stub_modules():
    String = type("String", (), {"data": ""})
    modules = {
        "rclpy": types.ModuleType("rclpy"),
        "rclpy.node": types.SimpleNamespace(Node=FakeNode),
        "std_msgs": types.ModuleType("std_msgs"),
        "std_msgs.msg": types.SimpleNamespace(String=String),
        "device": types.SimpleNamespace(_LOW_LAT_QOS=None),
        "unitree_sdk2py": types.ModuleType("unitree_sdk2py"),
        "unitree_sdk2py.core": types.ModuleType("unitree_sdk2py.core"),
        "unitree_sdk2py.core.channel": types.SimpleNamespace(ChannelSubscriber=FakeSubscriber),
        "unitree_sdk2py.idl": types.ModuleType("unitree_sdk2py.idl"),
        "unitree_sdk2py.idl.std_msgs": types.ModuleType("unitree_sdk2py.idl.std_msgs"),
        "unitree_sdk2py.idl.std_msgs.msg": types.ModuleType("unitree_sdk2py.idl.std_msgs.msg"),
        "unitree_sdk2py.idl.std_msgs.msg.dds_": types.SimpleNamespace(String_=object),
    }
    return modules


class PluginTest(unittest.TestCase):
    def setUp(self):
        saved = {name: sys.modules.get(name) for name in _stub_modules()}
        sys.modules.update(_stub_modules())
        self.addCleanup(lambda: [sys.modules.pop(n) if m is None else sys.modules.__setitem__(n, m)
                                 for n, m in saved.items()])
        self.executor = types.SimpleNamespace(nodes=[], add_node=lambda n: self.executor.nodes.append(n))
        self.plugin = sd.SoundDirectionPlugin({"mapping": "zero_left"}, "g1", self.executor)
        self.node = self.executor.nodes[0]

    def test_tool_and_lifecycle(self):
        tool = self.plugin.get_tool()
        self.assertEqual((tool["name"], tool["type"]), ("sound_direction", "sensor"))
        self.assertEqual(tool["topic_out"], [{"topic": "/g1/sound_direction",
                                              "format": "sensor/sound-direction"}])
        self.assertEqual(FakeSubscriber.last.topic, "rt/audio_msg")
        self.assertEqual(self.plugin.dispatch("start", {})["state"], "running")
        self.assertEqual(self.plugin.dispatch("stop", {}), {"state": "idle"})
        self.assertEqual(self.plugin.dispatch("info", {})["state"], "running")
        self.assertIsNone(self.plugin.dispatch("turn", {}))

    def test_dds_message_publishes_fresh_direction(self):
        # The bundled SDK's String_ dataclass names its field `data`.
        idl = (ROOT / "unitree_sdk2py/idl/std_msgs/msg/dds_/_String_.py").read_text()
        self.assertIn("    data: str", idl)
        FakeSubscriber.last.cb(types.SimpleNamespace(data=asr(angle=0)))
        self.assertEqual(self.node.published[-1]["angle_deg"], 90.0)
        self.assertEqual(self.node.published[-1]["side"], "left")


if __name__ == "__main__":
    unittest.main()
