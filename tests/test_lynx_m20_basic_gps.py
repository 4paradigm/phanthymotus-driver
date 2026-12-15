from pathlib import Path
from types import SimpleNamespace
from unittest.mock import Mock
import json
import sys
import unittest

DRIVER = Path(__file__).resolve().parents[1] / "deep_robotics/lynx_m20"
sys.path.insert(0, str(DRIVER))
import device

class GpsReadoutTests(unittest.TestCase):
    def setUp(self):
        self.nodes = object.__new__(device.M20Nodes)
        self.nodes.config = {"gps_verified_fix_qualities": [2]}

    def readout(self, quality, latitude=0.0, longitude=0.0):
        sample = {"data": {"fixquality": quality, "numsatellites": 6, "latitude": latitude,
                           "longitude": longitude}}
        return self.nodes._with_gps_readout(sample)

    def test_verified_fix_can_report_zero_coordinates(self):
        result = self.readout(2)
        self.assertEqual("fixed", result["gps_readout"]["state"])
        self.assertEqual({"latitude": 0.0, "longitude": 0.0},
                         result["gps_readout"]["coordinates_deg"])

    def test_no_fix_and_unverified_quality_withhold_coordinates(self):
        for quality, state in ((0, "no_fix"), (1, "unverified_fix"), (True, "unknown")):
            with self.subTest(quality=quality):
                result = self.readout(quality)["gps_readout"]
                self.assertEqual(state, result["state"])
                self.assertIsNone(result["coordinates_deg"])

    def test_nonfinite_coordinates_are_never_published_as_a_fix(self):
        result = self.readout(2, latitude=float("inf"))
        self.assertEqual("invalid_coordinates", result["gps_readout"]["state"])
        self.assertIsNone(result["data"]["latitude"])
        json.dumps(result, allow_nan=False)

    def test_default_configuration_treats_positive_codes_as_unverified(self):
        self.nodes.config = {}
        self.assertEqual("unverified_fix", self.readout(2)["gps_readout"]["state"])
