from __future__ import annotations

import json
import queue
import sys
import threading
import unittest
from contextlib import ExitStack
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import Mock, patch

from common.vendor_runtime import DriverBundle

DRIVER = Path(__file__).resolve().parents[1] / "deep_robotics/lynx_m20"
with patch.object(sys, "path", [str(DRIVER), *sys.path]):
    from deep_robotics.lynx_m20 import basic_server, device


class _FakeQueue(queue.Queue):
    def close(self):
        pass

    def cancel_join_thread(self):
        pass


class GpsReadoutAndMonitorTests(unittest.TestCase):
    def setUp(self):
        stack = ExitStack()
        self.addCleanup(stack.close)
        self.clock = stack.enter_context(patch("time.monotonic", return_value=100.0))
        stack.enter_context(
            patch.dict(
                sys.modules,
                {
                    "drdds.msg": Mock(),
                    "nav_msgs.msg": Mock(Odometry=type("Odometry", (), {})),
                    "sensor_msgs.msg": Mock(PointCloud2=object),
                    "std_msgs.msg": Mock(String=SimpleNamespace, UInt8MultiArray=object),
                    "rclpy.node": Mock(),
                    "rclpy.qos": Mock(QoSProfile=SimpleNamespace),
                    "rclpy.qos_event": Mock(SubscriptionEventCallbacks=SimpleNamespace),
                    "rclpy.serialization": Mock(
                        serialize_message=lambda msg: json.loads(msg.data, parse_constant=self.fail)
                    ),
                },
            )
        )
        context = SimpleNamespace(
            Queue=_FakeQueue,
            Event=threading.Event,
            RawValue=lambda _, value: SimpleNamespace(value=value),
        )
        with (
            patch("multiprocessing.get_context", return_value=context),
            patch("threading.Thread"),
            patch.object(Path, "is_file", return_value=True),
        ):
            self.nodes = device.M20Nodes({"gps_verified_fix_qualities": [2]}, "host", Mock())
        self.writers = self.nodes.robot.get_publishers_info_by_topic
        self.connected = [SimpleNamespace(endpoint_gid=b"\x01")]
        self.writers.return_value = self.connected
        self.receive = {
            call.args[1]: call.args[2]
            for call in self.nodes.robot.create_subscription.call_args_list
        }
        self.queues = {
            topic.removeprefix("/host/lynx_m20/"): pending
            for pending, topic, *_ in self.nodes.core._lanes
        }
        self.bundle = DriverBundle([device.M20StatePlugin(self.nodes)])

    def send_dds_gps(self, quality, latitude=0.0, longitude=0.0, satellites=6, visible=None):
        data = {
            "fixquality": quality,
            "numsatellites": satellites,
            "latitude": latitude,
            "longitude": longitude,
        }
        if visible is not None:
            data["visiblesatellites"] = visible
        self.receive["/GPS"]({"header": {"id": 3}, "data": data})
        return self.queues["gps"].get_nowait()

    def monitor_frame(self):
        self.nodes._publish_gps_monitor()
        return self.queues["monitor/gps"].get_nowait()

    def test_port0_preserves_raw_payload_and_port1_exposes_monitor(self):
        card = next(item for item in self.bundle.get_all_tools() if item["name"] == "gps")
        expected_ports = [
            {"topic": "/host/lynx_m20/gps", "format": "data/json"},
            {"topic": "/host/lynx_m20/monitor/gps", "format": "data/json"},
        ]
        self.assertEqual(expected_ports, card["topic_out"])
        for action in ("info", "start", "query"):
            self.assertEqual(expected_ports, self.bundle.dispatch("gps", {"action": action})["topic_out"])

        raw = self.send_dds_gps(2, latitude=31.1, longitude=120.2)
        self.assertNotIn("gps_readout", raw)
        self.assertEqual(
            {"fixquality": 2, "numsatellites": 6, "latitude": 31.1, "longitude": 120.2},
            raw["data"],
        )

        mon = self.monitor_frame()
        self.assertEqual("received", mon["data_status"])
        self.assertEqual("/GPS", mon["source"])
        self.assertEqual(1, mon["publisher_count"])
        self.assertEqual("fixed", mon["gps_readout"]["state"])
        self.assertEqual({"latitude": 31.1, "longitude": 120.2}, mon["gps_readout"]["coordinates_deg"])

    def test_verified_fix_can_report_zero_coordinates(self):
        self.send_dds_gps(2, latitude=0.0, longitude=0.0)
        result = self.bundle.dispatch("gps", {"action": "query"})
        self.assertEqual("fixed", result["gps_readout"]["state"])
        self.assertEqual({"latitude": 0.0, "longitude": 0.0}, result["gps_readout"]["coordinates_deg"])

    def test_no_fix_unverified_inconsistent_and_invalid_coordinates_withheld(self):
        for quality, state in ((0, "no_fix"), (1, "unverified_fix"), (True, "unknown"), (-1, "unknown"), (2**31, "unknown")):
            with self.subTest(quality=quality):
                self.send_dds_gps(quality, latitude=31.1, longitude=120.2)
                mon = self.monitor_frame()
                self.assertEqual(state, mon["gps_readout"]["state"])
                self.assertIsNone(mon["gps_readout"]["coordinates_deg"])
                self.assertIsNone(mon["sample"]["data"]["latitude"])
                self.assertIsNone(mon["sample"]["data"]["longitude"])

        for lat, lon in ((90.1, 0), (0, -180.1), (True, 0), (0, False), (float("nan"), 1), (float("inf"), 0)):
            with self.subTest(latitude=lat, longitude=lon):
                raw = self.send_dds_gps(2, latitude=lat, longitude=lon)
                json.dumps(raw, allow_nan=False)
                readout = self.bundle.dispatch("gps", {"action": "query"})["gps_readout"]
                self.assertEqual("invalid_coordinates", readout["state"])
                self.assertIsNone(readout["coordinates_deg"])

        for count in (0, -1, None, True, 2**31):
            with self.subTest(satellites=count):
                self.send_dds_gps(2, latitude=25.0, longitude=118.0, satellites=count, visible=11)
                readout = self.bundle.dispatch("gps", {"action": "query"})["gps_readout"]
                self.assertEqual("inconsistent_fix", readout["state"])
                self.assertEqual(11, readout["visible_satellite_count"])
                self.assertIsNone(readout["coordinates_deg"])

    def test_malformed_allowlist_and_default_empty_allowlist_fail_closed(self):
        for codes in ([], 2, "2", None, [2, 0], [2, True], [2, 1.0], [2, 2**31]):
            with self.subTest(codes=codes):
                self.nodes.gps_verified_fix_qualities = device._verified_fix_qualities(codes)
                self.send_dds_gps(2, latitude=31.1, longitude=120.2)
                self.assertEqual("unverified_fix", self.bundle.dispatch("gps", {"action": "query"})["gps_readout"]["state"])
        self.assertEqual(frozenset({2, 3}), device._verified_fix_qualities([2, 2, 3]))

    def test_valid_fix_is_replaced_immediately_on_signal_loss(self):
        self.send_dds_gps(2, latitude=90, longitude=-180)
        self.assertEqual("fixed", self.bundle.dispatch("gps", {})["gps_readout"]["state"])
        self.send_dds_gps(0, latitude=90, longitude=-180)
        mon = self.monitor_frame()
        self.assertEqual("no_fix", mon["gps_readout"]["state"])
        self.assertIsNone(mon["gps_readout"]["coordinates_deg"])
        self.assertIsNone(mon["sample"]["data"]["latitude"])
        self.assertIsNone(mon["sample"]["data"]["longitude"])

    def test_query_is_read_only_and_never_locks_during_graph_query(self):
        def no_writers(_topic):
            self.assertFalse(self.nodes.lock.locked())
            return []

        self.send_dds_gps(2, latitude=19.2, longitude=110.1)
        self.writers.side_effect = no_writers
        before = self.nodes.snapshot()
        for action in ("info", "query"):
            result = self.bundle.dispatch("gps", {"action": action})
            self.assertEqual("no_publisher", result["data_status"])
        self.assertEqual(before, self.nodes.snapshot())

    def test_replaced_publisher_and_liveliness_loss_invalidate_dds_until_new_sample(self):
        self.send_dds_gps(2, latitude=19.2, longitude=110.1)
        self.assertEqual("received", self.nodes.gps_observation()["data_status"])

        # Same publisher count (1), different endpoint_gid -> waiting_for_sample.
        self.writers.return_value = [SimpleNamespace(endpoint_gid=b"\x02")]
        obs = self.nodes.gps_observation()
        self.assertEqual("waiting_for_sample", obs["data_status"])
        self.assertIsNone(obs["gps_readout"])
        self.assertIsNone(self.monitor_frame()["sample"])

        # Recover with a new sample from the replacement publisher.
        self.send_dds_gps(2, latitude=20.0, longitude=111.0)
        self.assertEqual("received", self.nodes.gps_observation()["data_status"])

        # Liveliness loss (even followed by rejoin) invalidates until a fresh DDS sample arrives.
        sub = next(c for c in self.nodes.robot.create_subscription.call_args_list if c.args[1] == "/GPS")
        for delta in (-1, 1):
            sub.kwargs["event_callbacks"].liveliness(SimpleNamespace(alive_count_change=delta))
        obs = self.nodes.gps_observation()
        self.assertEqual("waiting_for_sample", obs["data_status"])
        self.assertIsNone(obs["gps_readout"])
        self.send_dds_gps(2, latitude=20.1, longitude=111.1)
        self.assertEqual("received", self.nodes.gps_observation()["data_status"])

    def test_native_1002_5_fallback_precedence_partial_reports_and_disconnect_clear(self):
        self.writers.return_value = []
        gps = {
            "FixQuality": 2,
            "NumSatellites": 8,
            "VisibleSatellites": 12,
            "Latitude": 31.1,
            "Longitude": 120.2,
            "Altitude": float("inf"),
        }
        frames = basic_server.encode_frame(1, 100, 100)
        for items in ({"GPS": gps}, {"GPS": {}}, {"ErrorCode": 57347}):
            frames += basic_server.encode_frame(2, 1002, 5, items)
        self.nodes.native._tcp = Mock(recv=Mock(side_effect=[frames]))
        self.nodes.native.request(100, 100)

        self.assertTrue(self.queues["gps"].empty())
        mon = self.monitor_frame()
        self.assertEqual(("received", "basic_server:1002:5"), (mon["data_status"], mon["source"]))
        self.assertEqual("fixed", mon["gps_readout"]["state"])
        self.assertEqual({"latitude": 31.1, "longitude": 120.2}, mon["gps_readout"]["coordinates_deg"])
        self.assertIsNone(mon["sample"]["data"]["altitude"])

        # Non-empty native report replaces the frame whole without merging old coordinates.
        self.clock.return_value += 1.0
        self.nodes.native._remember({"PatrolDevice": {"Type": 1002, "Command": 5, "Items": {"GPS": {"FixQuality": 0}}}})
        mon = self.monitor_frame()
        self.assertEqual("no_fix", mon["gps_readout"]["state"])
        self.assertIsNone(mon["gps_readout"]["coordinates_deg"])
        self.assertIsNone(mon["sample"]["data"]["latitude"])
        self.assertNotIn("longitude", self.nodes.gps_observation()["sample"]["data"])

        # Older native report cannot override a newly disconnected DDS sample.
        self.clock.return_value += 1.0
        self.writers.return_value = self.connected
        self.send_dds_gps(2, latitude=32.0, longitude=121.0)
        self.clock.return_value += 1.0
        self.writers.return_value = []
        obs = self.nodes.gps_observation()
        self.assertEqual(("no_publisher", None, None), (obs["data_status"], obs["source"], obs["gps_readout"]))

        # A newer native report takes over cleanly while DDS is absent.
        self.nodes.native._remember(
            {
                "PatrolDevice": {
                    "Type": 1002,
                    "Command": 5,
                    "Items": {"GPS": {"FixQuality": 2, "NumSatellites": 7, "Latitude": 32.5, "Longitude": 121.5}},
                }
            }
        )
        obs = self.nodes.gps_observation()
        self.assertEqual(("received", "basic_server:1002:5"), (obs["data_status"], obs["source"]))
        self.assertEqual({"latitude": 32.5, "longitude": 121.5}, obs["gps_readout"]["coordinates_deg"])

        # TCP disconnect immediately clears cached native reports.
        self.nodes.native._close_tcp()
        obs = self.nodes.gps_observation()
        self.assertEqual(("no_publisher", None), (obs["data_status"], obs["gps_readout"]))

    def test_stale_publish_error_monitor_isolation_and_lifecycle(self):
        self.send_dds_gps(2, latitude=19.2, longitude=110.1)
        self.assertEqual("fixed", self.nodes.snapshot()["gps"]["gps_readout"]["state"])

        # Publish error withholds readout in query, monitor, and aggregate snapshot.
        self.nodes.core.errors = Mock(return_value={"/host/lynx_m20/gps": "worker_exited"})
        failed = self.bundle.dispatch("gps", {"action": "query"})
        self.assertEqual(("publish_error", "worker_exited"), (failed["data_status"], failed["error"]))
        self.assertIsNone(failed["gps_readout"])
        self.assertIsNone(self.monitor_frame()["gps_readout"])
        self.assertIsNone(self.nodes.snapshot()["gps"]["gps_readout"])

        # Recover when error clears; expire past 5 s window -> stale with null readout & sample.
        self.nodes.core.errors.return_value = {}
        self.assertEqual("fixed", self.nodes.snapshot()["gps"]["gps_readout"]["state"])
        self.clock.return_value += 6.0
        stale = self.bundle.dispatch("gps", {"action": "query"})
        self.assertEqual("stale", stale["data_status"])
        self.assertIsNone(stale["gps_readout"])
        self.assertIsNone(stale["sample"])
        self.assertIsNone(self.monitor_frame()["sample"])
        self.assertIsNone(self.nodes.snapshot()["gps"]["gps_readout"])

        # Monitor/graph failures never break Port 0 raw DDS delivery.
        self.writers.side_effect = RuntimeError("graph error")
        raw = self.send_dds_gps(2, latitude=22.2, longitude=113.3)
        self.assertEqual(22.2, raw["data"]["latitude"])
        self.writers.side_effect = None

        # Action schema, lifecycle, close() timer cancellation, and unknown action rejection.
        card = next(item for item in self.bundle.get_all_tools() if item["name"] == "gps")
        self.assertEqual({"info", "start", "stop", "query"}, set(card["inputSchema"]["x-action-params"]))
        self.assertEqual("idle", self.bundle.dispatch("gps", {"action": "stop"})["state"])
        with self.assertRaises(ValueError):
            self.bundle.dispatch("gps", {"action": "typo"})
        self.nodes.close(stop_motion=False)
        self.nodes._gps_monitor_timer.cancel.assert_called_once()


if __name__ == "__main__":
    unittest.main()
