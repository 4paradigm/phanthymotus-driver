"""GPS contract: read-only GNSS, never invent a fix."""
import json
import sys
import unittest
from pathlib import Path
from types import SimpleNamespace as NS
from unittest.mock import Mock

ROOT = Path(__file__).resolve().parents[1]
DRIVER = ROOT / "deep_robotics/lynx_m20"
sys.path[:0] = [str(ROOT), str(DRIVER)]
from gps import GPSStatus, project_gps
from device import M20Nodes, M20StatePlugin


def raw(**changes):
    d = dict(latitude=0., longitude=0., speed=0., course=0., fixquality=0,
             numsatellites=0, altitude=0., pdop=0., hdop=0., vdop=0.,
             totalmessages=0, currentmessage=0, visiblesatellites=0)
    d.update(changes)
    return {"header": {"frame_id": 0, "stamp": {"sec": 0, "nanosec": 0}}, "data": d}


class GPSContractTests(unittest.TestCase):
    def test_historical_no_fix(self):
        sample = project_gps(raw(), 100)
        self.assertEqual("no_fix", sample["fix_status"])
        self.assertIsNone(sample["latitude_deg"])
        self.assertIsNone(sample["longitude_deg"])
        self.assertEqual(0, sample["satellites_used"])
        self.assertEqual(0, sample["fix_quality_raw"])
        self.assertFalse(sample["fix_valid"])

    def test_unverified_positive_fix(self):
        sample = project_gps(raw(fixquality=1, numsatellites=7, latitude=19., longitude=109.), 100)
        self.assertEqual("unverified_fix", sample["fix_status"])
        self.assertIsNone(sample["latitude_deg"])
        self.assertEqual(19., sample["raw"]["data"]["latitude"])

    def test_explicit_verified_code_and_coordinates(self):
        sample = project_gps(raw(fixquality=1, numsatellites=7, latitude=19., longitude=109.,
                                 speed=3.6, altitude=12.), 100, (1,))
        self.assertTrue(sample["fix_valid"])
        self.assertEqual((19., 109., 1., 12.), (sample["latitude_deg"], sample["longitude_deg"],
                                                sample["speed_m_s"], sample["altitude_m"]))

    def test_bad_fields_never_publish_nonfinite(self):
        for changes in ({"latitude": float("nan")}, {"longitude": 181.},
                        {"fixquality": True}, {"numsatellites": -1}):
            d = dict(fixquality=1, numsatellites=6, latitude=19., longitude=109.)
            d.update(changes)
            sample = project_gps(raw(**d), 100, (1,))
            self.assertEqual("invalid", sample["fix_status"])
            self.assertIsNone(sample["latitude_deg"])
            json.dumps(sample, allow_nan=False)

    def test_cache_waiting_fresh_stale(self):
        clock = Mock(return_value=1.)
        status = GPSStatus(clock=clock)
        self.assertEqual("waiting", status.snapshot()["data_status"])
        status.update(raw())
        self.assertEqual("fresh", status.snapshot()["data_status"])
        self.assertEqual("no_fix", status.snapshot()["sample"]["fix_status"])
        clock.return_value=4.01
        result=status.snapshot()
        self.assertEqual("stale", result["data_status"])
        self.assertIsNone(result["sample"])

    def test_registered_stream_query(self):
        nodes = object.__new__(M20Nodes)
        nodes.gps_status = GPSStatus()
        nodes.streams = {"gps": {"topic": "/robot/lynx_m20/gps", "robot_topic": "/GPS", "format": "data/json"}}
        pub = Mock()
        from unittest.mock import patch
        with patch("device.jsonable", return_value=raw()):
            nodes._callback("gps", pub, as_json=True, string_type=NS)(object())
        sample = json.loads(pub.publish.call_args.args[0].data)
        self.assertEqual("no_fix", sample["fix_status"])
        plugin = M20StatePlugin(nodes)
        result = plugin.dispatch("info", {"_tool_name": "gps"})
        self.assertEqual("fresh", result["data_status"])
        self.assertFalse(result["sample"]["fix_valid"])
        self.assertEqual("data/json", result["topic_out"][0]["format"])
        self.assertEqual("idle", plugin.dispatch("stop", {"_tool_name": "gps"})["state"])
