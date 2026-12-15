from pathlib import Path
from types import SimpleNamespace
from unittest.mock import Mock, patch
import json
import sys
import unittest

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "deep_robotics/lynx_m20"))
import device

class ImuReadoutTest(unittest.TestCase):
    def test_valid_zero_and_unit_orientation_survive(self):
        sample = {"orientation": {"x": 0, "y": 0, "z": 0, "w": 1},
                  "linear_acceleration": {"x": 0, "y": 0, "z": 9.8}}
        data = device._imu_readout(sample)["imu_readout"]
        self.assertEqual(1, data["orientation"]["w"])
        self.assertEqual(0, data["linear_acceleration"]["x"])

    def test_missing_covariance_channel_and_bad_orientation_are_unknown(self):
        sample = {"orientation": {"x": 0, "y": 0, "z": 0, "w": 0},
                  "angular_velocity_covariance": [-1],
                  "angular_velocity": {"x": 0, "y": 0, "z": 0}}
        data = device._imu_readout(sample)["imu_readout"]
        self.assertIsNone(data["orientation"])
        self.assertIsNone(data["angular_velocity"])

    def test_nonfinite_values_do_not_serialize_as_nan(self):
        sample = {"linear_acceleration": {"x": float("nan"), "y": 0, "z": 0}}
        output = device._imu_readout(sample)
        self.assertIsNone(output["imu_readout"]["linear_acceleration"])
        json.dumps(output, allow_nan=False)
