from pathlib import Path
from types import SimpleNamespace
from unittest.mock import Mock, patch
import json
import sys
import unittest

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "deep_robotics/lynx_m20"))
import device

class LocalizationTest(unittest.TestCase):
    def test_observed_zero_code_does_not_claim_position_validity(self):
        native = Mock()
        native.cached_observation.return_value = ({"Location": 0, "Confidence": float("nan")}, 1)
        plugin = device.M20StatePlugin(SimpleNamespace(native=native, streams={}, rtsp_streams={}))
        result = plugin.dispatch("localization_status", {"_tool_name": "localization_status"})
        self.assertEqual("observed", result["state"])
        self.assertEqual(0, result["status_code_raw"])
        self.assertIsNone(result["confidence_raw"])
        self.assertIsNone(result["valid_position"])

    def test_a_stale_sample_does_not_expose_a_current_value(self):
        native = Mock()
        native.cached_observation.return_value = ({"Location": 1, "Confidence": 0.9}, 4)
        plugin = device.M20StatePlugin(SimpleNamespace(native=native, streams={}, rtsp_streams={}))
        self.assertEqual("stale", plugin.dispatch(
            "localization_status", {"_tool_name": "localization_status"})["state"])

    def test_native_cache_keeps_the_observation_age(self):
        import basic_server
        native = basic_server.BasicServerClient({})
        payload = {"PatrolDevice": {"Type": 1002, "Command": 7,
                                   "Items": {"LocationStatus": {"Location": 1}}}}
        with patch.object(basic_server.time, "monotonic", side_effect=[10, 12]):
            native._remember(payload)
            self.assertEqual(({"Location": 1}, 2), native.cached_observation(7, "LocationStatus"))
