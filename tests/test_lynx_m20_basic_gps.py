import json
import sys
import threading
import unittest
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import Mock, patch

from common.vendor_runtime import DriverBundle

DRIVER = Path(__file__).resolve().parents[1] / "deep_robotics/lynx_m20"
with patch.object(sys, "path", [str(DRIVER), *sys.path]):
    from deep_robotics.lynx_m20 import device


class GpsReadoutTests(unittest.TestCase):
    def setUp(self):
        self.nodes = object.__new__(device.M20Nodes)
        self.nodes.gps_verified_fix_qualities = frozenset({2})
        self.nodes.lock, self.nodes.values, self.nodes._received_at = threading.Lock(), {}, {}
        self.nodes.core = SimpleNamespace(errors=lambda: {})
        self.nodes.streams = {
            "gps": {"robot_topic": "/GPS", "topic": "/host/lynx_m20/gps", "format": "data/json"}
        }
        self.nodes.rtsp_streams, self.nodes.state_output = {}, []
        self.bundle = DriverBundle([device.M20StatePlugin(self.nodes)])
        self.publisher = Mock()
        self.receive = self.nodes._callback(
            "gps", self.publisher, as_json=True, string_type=SimpleNamespace
        )

    def readout(self, quality, latitude=0.0, longitude=0.0, satellites=6):
        sample = {
            "header": {"id": 3},
            "data": {
                "fixquality": quality,
                "numsatellites": satellites,
                "latitude": latitude,
                "longitude": longitude,
            },
        }
        self.receive(sample)
        return json.loads(self.publisher.publish.call_args.args[0].data)

    def test_verified_fix_can_report_zero_coordinates(self):
        result = self.readout(2)
        self.assertEqual("fixed", result["gps_readout"]["state"])
        self.assertEqual(
            {"latitude": 0.0, "longitude": 0.0}, result["gps_readout"]["coordinates_deg"]
        )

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

    def test_malformed_allowlist_never_partially_enables_coordinates(self):
        for codes in (2, "2", None, [2, 0], [2, True], [2, 1.0], [2, 2**31]):
            with self.subTest(codes=codes):
                self.nodes.gps_verified_fix_qualities = device._verified_fix_qualities(codes)
                self.assertEqual("unverified_fix", self.readout(2)["gps_readout"]["state"])
        self.assertEqual(frozenset({2, 3}), device._verified_fix_qualities([2, 2, 3]))

    def test_visible_satellites_do_not_replace_participating_satellites(self):
        self.receive(
            SimpleNamespace(
                data=SimpleNamespace(
                    fixquality=2, latitude=25, longitude=118, numsatellites=0, visiblesatellites=11
                )
            )
        )
        result = self.bundle.dispatch("gps", {"action": "query"})["gps_readout"]
        self.assertEqual(11, result["visible_satellite_count"])
        self.assertEqual(0, result["satellite_count"])
        self.assertEqual("inconsistent_fix", result["state"])
        self.assertIsNone(result["coordinates_deg"])

    def test_valid_fix_is_replaced_immediately_on_signal_loss(self):
        self.readout(2, latitude=90, longitude=-180)
        self.assertEqual("fixed", self.bundle.dispatch("gps", {})["gps_readout"]["state"])
        self.readout(0, latitude=90, longitude=-180)
        result = self.bundle.dispatch("gps", {})["gps_readout"]
        self.assertEqual("no_fix", result["state"])
        self.assertIsNone(result["coordinates_deg"])

    def test_out_of_range_values_and_boolean_coordinates_are_rejected(self):
        for lat, lon in ((90.1, 0), (0, -180.1), (True, 0), (0, False), (float("nan"), 1)):
            with self.subTest(latitude=lat, longitude=lon):
                result = self.readout(2, latitude=lat, longitude=lon)["gps_readout"]
                self.assertEqual("invalid_coordinates", result["state"])
                self.assertIsNone(result["coordinates_deg"])
        self.assertIsNone(self.readout(2, satellites=2**31)["gps_readout"]["coordinates_deg"])
        self.assertEqual("unknown", self.readout(2**31)["gps_readout"]["state"])

    def test_status_and_summary_withhold_unavailable_readouts_and_recover(self):
        self.nodes.native = Mock()
        self.nodes.native.snapshot.return_value = {}
        self.nodes.core = Mock()
        self.nodes.core.errors.return_value = {}
        invoke = self.bundle.dispatch
        stream = self.nodes.streams["gps"]
        with patch.object(device.time, "monotonic", return_value=1):
            self.assertEqual("waiting", invoke("gps", {"action": "info"})["data_status"]["state"])
            self.readout(2)
            original = invoke("gps", {"action": "query"})["gps_readout"]
            self.assertIsNotNone(original)
            self.assertEqual(stream["topic"], invoke("gps", {})["topic"])
            self.nodes.core.errors.return_value = {stream["topic"]: "worker_exited"}
            failed = invoke("gps", {"action": "query"})
            self.assertEqual("publish_error", failed["data_status"]["state"])
            self.assertEqual("worker_exited", failed["data_status"]["error"])
            self.assertIsNone(failed["gps_readout"])
            self.assertIsNone(self.nodes.snapshot()["gps"]["gps_readout"])
            self.nodes.core.errors.return_value = {}
            self.assertEqual(original, self.nodes.snapshot()["gps"]["gps_readout"])
        with patch.object(device.time, "monotonic", return_value=4):
            self.assertIsNone(self.nodes.snapshot()["gps"]["gps_readout"])
            self.readout(2)
            self.assertEqual("fresh", invoke("gps", {"action": "info"})["data_status"]["state"])

    def test_action_schema_and_lifecycle_leave_shared_subscription_active(self):
        card = next(item for item in self.bundle.get_all_tools() if item["name"] == "gps")
        actions = card["inputSchema"]["x-action-params"]
        self.assertEqual({"info", "start", "stop", "query"}, set(actions))
        for action in ("start", "info"):
            self.assertEqual(
                card["topic_out"], self.bundle.dispatch("gps", {"action": action})["topic_out"]
            )
        self.assertEqual("idle", self.bundle.dispatch("gps", {"action": "stop"})["state"])
        self.readout(2)
        self.assertIsNotNone(self.bundle.dispatch("gps", {"action": "query"})["gps_readout"])
        with self.assertRaises(ValueError):
            self.bundle.dispatch("gps", {"action": "typo"})
