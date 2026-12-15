from pathlib import Path
from types import SimpleNamespace
from unittest.mock import Mock, patch
import json
import sys
import unittest

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "deep_robotics/lynx_m20"))
import device

class ChargeObservationTest(unittest.TestCase):
    def test_zero_is_a_real_observation(self):
        with patch.object(device.time, "monotonic", return_value=10):
            data = device._charge_observation({"state": 0, "error_code": 0}, 9)
        self.assertEqual("observed", data["state"])
        self.assertEqual((0, False), (data["vendor_state_raw"], data["fault_reported"]))

    def test_missing_and_stale_data_are_distinct(self):
        self.assertEqual("unavailable", device._charge_observation({}, None)["state"])
        with patch.object(device.time, "monotonic", return_value=10):
            out = device._charge_observation({"state": 0, "error_code": 0}, 5)
        self.assertEqual("stale", out["state"])
        self.assertNotIn("vendor_state_raw", out)

    def test_nonzero_real_error_is_preserved(self):
        with patch.object(device.time, "monotonic", return_value=10):
            out = device._charge_observation({"state": 2, "error_code": 12}, 10)
        self.assertEqual(12, out["vendor_error_code"])
        self.assertTrue(out["fault_reported"])
