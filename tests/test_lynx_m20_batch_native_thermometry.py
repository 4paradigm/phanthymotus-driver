from pathlib import Path
from types import SimpleNamespace
from unittest.mock import Mock, patch
import json
import sys
import unittest

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "deep_robotics/lynx_m20"))
import device

import thermometry


class TemperatureTests(unittest.TestCase):
    def row(self, **values):
        return {"ThermometryRulesTemperatureInfoList": {"ThermometryRulesTemperatureInfo": [
            {"id": 1, "minTemperature": 0.0, "averageTemperature": 3.0,
             "maxTemperature": 6.0, **values}
        ]}}

    def test_zero_celsius_is_a_valid_reading(self):
        data = thermometry.rule_temperatures(self.row())
        self.assertEqual({"rule_id": 1, "min_c": 0.0, "mean_c": 3.0, "max_c": 6.0}, data[0])

    def test_nonfinite_or_inverted_temperatures_are_rejected(self):
        for values in ({"averageTemperature": float("nan")}, {"maxTemperature": -1.0}):
            with self.subTest(values=values), self.assertRaises(ValueError):
                thermometry.rule_temperatures(self.row(**values))

    def test_unverified_units_and_plain_http_do_not_send_requests(self):
        for cfg in ({"endpoint": "https://example.invalid"},
                    {"endpoint": "http://example.invalid", "celsius_verified": True}):
            with patch.object(thermometry, "build_opener") as opener:
                plugin = thermometry.Thermometry(cfg)
                self.assertEqual("unavailable", plugin.dispatch("query", {})["state"])
                opener.assert_not_called()

    def test_frozen_measurement_is_not_reported_as_temperature(self):
        data = thermometry.rule_temperatures(self.row(isFreezeData=True))
        self.assertEqual({"rule_id": 1, "state": "frozen"}, data[0])
