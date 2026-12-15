from pathlib import Path
from types import SimpleNamespace
from unittest.mock import Mock, patch
import json
import sys
import unittest

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "deep_robotics/lynx_m20"))
import device

class BatteryReadoutTest(unittest.TestCase):
    def test_units_valid_zero_and_empty_slot_are_distinct(self):
        sample = {"data": [{"battery_level": 0, "voltage": 7384, "current": -184,
                            "remaining_capacity": 0, "battery_serialnum": [1, 2]},
                           {"battery_level": 0, "voltage": 0}]}
        slots = device._battery_readout(sample)["slots"]
        self.assertEqual((0, 73.84, -1.84, 0.0),
                         tuple(slots[0][k] for k in ("soc_percent", "voltage_v", "current_a", "remaining_ah")))
        self.assertNotIn("battery_serialnum", slots[0])
        self.assertEqual("unavailable", slots[1]["state"])
        self.assertIsNone(slots[1]["soc_percent"])

    def test_invalid_soc_is_not_clamped(self):
        output = device._battery_readout({"data": [{"battery_level": 255, "voltage": 5000}]})
        self.assertEqual("unavailable", output["state"])
        self.assertIsNone(output["slots"][0]["soc_percent"])
