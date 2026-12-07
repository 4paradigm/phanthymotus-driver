import sys
import unittest
from pathlib import Path

import tempfile

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from direction import native_angle


class DirectionTests(unittest.TestCase):
    def test_firmware_events_only(self):
        self.assertEqual(native_angle(b"[Wakeup] type=0 doa=0 beam=1 kw=x trigger=voice response=true"), 0)
        self.assertEqual(native_angle(b"[Wakeup] custom wake: word='x', action='x', doa=274, event_id=e"), 274)
        self.assertIsNone(native_angle(b"[Wakeup] type=0 doa=360 beam=1 kw=x trigger=voice"))
        self.assertIsNone(native_angle(b"local action: doa=74, event_id=e"))

    def test_canvas_tool_discovery_and_output(self):
        from types import ModuleType, SimpleNamespace
        from unittest.mock import MagicMock, patch
        from common.vendor_runtime import DriverBundle
        from direction import DirectionCard

        modules = {name: ModuleType(name) for name in
                   ("rclpy", "rclpy.node", "rclpy.qos", "std_msgs", "std_msgs.msg")}
        modules["rclpy.node"].Node = MagicMock()
        modules["rclpy.qos"].qos_profile_sensor_data = object()
        modules["std_msgs.msg"].String = SimpleNamespace
        with patch.dict(sys.modules, modules):
            card = DirectionCard({}, "primebot_q1", MagicMock())
        bundle = DriverBundle([card])
        definition, = bundle.get_all_tools()
        self.assertEqual(definition["inputSchema"]["properties"], {})
        self.assertNotIn("configSchema", definition)
        self.assertIsNone(bundle.dispatch("sound_direction", {"action": "mark_left"}))
        self.assertEqual(definition["name"], "sound_direction")
        self.assertEqual(definition["topic_out"],
                         [{"topic": "/primebot_q1/sound_side", "format": "data/json"}])
        self.assertEqual(bundle.dispatch("sound_direction", {"action": "info"})["state"], "idle")
        with tempfile.TemporaryDirectory() as tmp, patch("direction.LOG", Path(tmp) / "agent.log"):
            path = Path(tmp) / "agent.log"
            line = b"[Wakeup] type=0 doa=90 beam=1 trigger=voice"
            path.write_bytes(line + b"\n")
            card.start()
            card._tick()
            self.assertIsNone(card.last_event)
            with path.open("ab") as stream:
                stream.write(line + b"\n")
            card._tick()
            self.assertEqual(card.last_event[1], 90)
            card.stop()
