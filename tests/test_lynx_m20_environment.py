import json
import sys
import unittest
from pathlib import Path

DRIVER = Path(__file__).resolve().parents[1] / "deep_robotics" / "lynx_m20"
sys.path.insert(0, str(DRIVER))

from gas_sensor import GasSensorPlugin, UNITS, MAGIC, decode_frame


def packet():
    rows = [
        {"name": name, "unit": unit, "value": "20.91" if name == "O2" else "0",
         "alarmStatus": "0", "magnification": "10"}
        for name, unit in UNITS.items()
    ]
    payload = json.dumps(rows).encode()
    return MAGIC + len(payload).to_bytes(2, "big") + payload


class GasSensorContractTests(unittest.TestCase):
    def test_decoder_returns_only_six_verified_concentrations(self):
        sample = decode_frame(packet())
        self.assertEqual(set(sample), {"co", "h2s", "o2", "ex", "co2", "nox"})
        self.assertEqual(sample["o2"], 20.91)

    def test_info_contains_six_values_units_and_minimal_runtime_metadata(self):
        info = GasSensorPlugin(None, "test", {}).dispatch("query", {})
        expected = {
            "co", "h2s", "o2", "ex", "co2", "nox",
            "co_unit", "h2s_unit", "o2_unit", "ex_unit", "co2_unit", "nox_unit",
            "state", "fresh", "age_s", "topic_out",
        }
        self.assertEqual(set(info), expected)
        self.assertEqual(info["co_unit"], "PPM")
        self.assertEqual(info["o2_unit"], "%VOL")
        self.assertEqual(info["state"], "idle")
        self.assertFalse(info["fresh"])

    def test_unverified_alarm_environment_and_device_fields_are_not_exposed(self):
        info = GasSensorPlugin(None, "test", {}).dispatch("query", {})
        excluded = {
            "co_alarm", "h2s_alarm", "o2_alarm", "ex_alarm", "co2_alarm", "nox_alarm",
            "temperature_c", "humidity_pct", "pressure_pa", "instrument_fault",
            "calibration_status_raw", "alarm_active", "alarm_semantics_verified",
            "exclusive_registration_authorized", "rejected_frames", "last_error", "received_at",
        }
        self.assertTrue(excluded.isdisjoint(info))


if __name__ == "__main__":
    unittest.main()
