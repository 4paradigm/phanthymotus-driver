from pathlib import Path
from types import SimpleNamespace
from unittest.mock import Mock, patch
import json
import sys
import threading
import unittest

DRIVER = Path(__file__).resolve().parents[1] / "deep_robotics/lynx_m20"
sys.path.insert(0, str(DRIVER))
import device
from common.vendor_runtime import DriverBundle


class GpsReadoutTests(unittest.TestCase):
    def setUp(self):
        self.nodes = object.__new__(device.M20Nodes)
        self.nodes.gps_verified_fix_qualities = frozenset({2})
        self.nodes.lock, self.nodes.values, self.nodes._received_at = threading.Lock(), {}, {}
        self.nodes.core = SimpleNamespace(errors=lambda: {})
        self.nodes.streams = {"gps": {"robot_topic": "/GPS", "topic": "/host/lynx_m20/gps",
                                      "format": "data/json"}}
        self.nodes.rtsp_streams, self.nodes.state_output = {}, []
        self.bundle = DriverBundle([device.M20StatePlugin(self.nodes)])
        self.publisher = Mock()
        self.receive = self.nodes._callback("gps", self.publisher, as_json=True,
                                            string_type=SimpleNamespace)

    def readout(self, quality, latitude=0.0, longitude=0.0, satellites=6):
        sample = {"header": {"id": 3},
                  "data": {"fixquality": quality, "numsatellites": satellites,
                           "latitude": latitude, "longitude": longitude}}
        self.receive(sample)
        return json.loads(self.publisher.publish.call_args.args[0].data)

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

    def test_verified_quality_without_satellites_does_not_publish_a_fix(self):
        for count in (0, -1, None, True):
            with self.subTest(count=count):
                readout = self.readout(2, satellites=count)["gps_readout"]
                self.assertEqual("inconsistent_fix", readout["state"])
                self.assertIsNone(readout["coordinates_deg"])

    def test_default_configuration_treats_positive_codes_as_unverified(self):
        self.nodes.gps_verified_fix_qualities = frozenset()
        self.assertEqual("unverified_fix", self.readout(2)["gps_readout"]["state"])

    def test_query_matches_the_stream_and_withholds_stale_coordinates(self):
        tool = next(card for card in self.bundle.get_all_tools() if card["name"] == "gps")
        self.assertIn("query", tool["inputSchema"]["x-action-params"])
        with patch.object(device.time, "monotonic", return_value=10):
            waiting = self.bundle.dispatch("gps", {"action": "query"})
            self.assertEqual("waiting", waiting["data_status"]["state"])
            self.assertIsNone(waiting["gps_readout"])
            published = self.readout(2, latitude=19.2, longitude=110.1)
            fresh = self.bundle.dispatch("gps", {"action": "query"})
            self.assertEqual("fresh", fresh["data_status"]["state"])
            self.assertEqual(published["gps_readout"], fresh["gps_readout"])
            self.assertEqual(published["header"], fresh["sample_header"])
        with patch.object(device.time, "monotonic", return_value=13):
            stale = self.bundle.dispatch("gps", {"action": "query"})
        self.assertEqual("last_known", stale["data_status"]["state"])
        self.assertIsNone(stale["gps_readout"])
        self.assertIsNone(stale["sample_header"])
