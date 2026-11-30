"""Read-only debug bundle boundaries; no ROS, DDS or hardware connection."""
import sys
import unittest
from pathlib import Path
from unittest.mock import Mock, patch

sys.path.insert(0, str(Path(__file__).resolve().parents[3]))
sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from common.vendor_runtime import DriverBundle
from deploy.motion_state_debug import TelemetrySource, build_plugins


class DebugBundleTests(unittest.TestCase):
    def test_only_sensor_is_discoverable_and_actuator_dispatch_is_unreachable(self):
        presets = Mock()
        # DriverBundle detects get_tools via hasattr; avoid a loose Mock here.
        sensor = Mock(spec=["get_tool", "dispatch", "start", "stop"])
        sensor.get_tool.return_value = {"name": "motion_state", "type": "sensor"}
        with patch("deploy.motion_state_debug.PresetPosturesCard", return_value=presets), \
                patch("deploy.motion_state_debug.MotionStateCard", return_value=sensor):
            bundle = DriverBundle(build_plugins({"ros": {"robot_domain_id": 0}}, "debug_q1", object()))
        self.assertEqual(bundle.get_all_tools(), [{"name": "motion_state", "type": "sensor"}])
        for action in ("wave", "stand_up", "lie_face_up", "store_default"):
            self.assertIsNone(bundle.dispatch("preset_postures", {"action": action}))
        self.assertIsNone(bundle.dispatch("loco", {"action": "move"}))
        presets.dispatch.assert_not_called()
        sensor.dispatch.assert_not_called()
        bundle.dispatch("motion_state", {"action": "info"})
        sensor.dispatch.assert_called_once_with("info", {"_tool_name": "motion_state"})

    def test_hidden_source_owns_worker_cleanup_without_action_calls(self):
        presets = Mock(spec=["start", "close"])
        source = TelemetrySource(presets)
        self.assertEqual(source.get_tools(), [])
        source.start()
        source.stop()
        self.assertEqual([call[0] for call in presets.mock_calls], ["start", "close"])


if __name__ == "__main__":
    unittest.main()
