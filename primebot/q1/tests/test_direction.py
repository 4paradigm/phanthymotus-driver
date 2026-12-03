import sys
import unittest
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from direction import DelayFrames, classify
from mic import INPUT_SAMPLES


class DirectionTests(unittest.TestCase):
    def test_fragmented_capture_ignores_playback_reference(self):
        tone = np.random.default_rng(4).integers(-10000, 10000, INPUT_SAMPLES)
        channels = [tone[::-1], -tone] + [np.roll(tone, i) for i in range(6)]
        data = np.stack(channels, axis=1).astype("<i2").tobytes()
        frames = DelayFrames()
        self.assertEqual(list(frames.feed(data[:13])), [])
        signature, = frames.feed(data[13:])
        np.testing.assert_array_equal(signature, np.arange(1, 6))
        refs = {"left": signature, "right": -signature}
        self.assertEqual(classify(signature, refs), "left")
        self.assertEqual(classify(-signature, refs), "right")
        self.assertEqual(classify(signature * 0, refs), "unknown")
        self.assertEqual(classify(signature, {}), "unknown")
        self.assertEqual(list(frames.feed(bytes(len(data)))), [None])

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
