"""Tests for the read-only Lynx M20 Pro localization_status sensor card."""

from __future__ import annotations

import json
import sys
import unittest
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import Mock, patch

from common.vendor_runtime import DriverBundle
from deep_robotics.lynx_m20.localization_status import (
    LocalizationStatusMonitor,
    M20LocalizationStatusPlugin,
)

DRIVER = Path(__file__).resolve().parents[1] / "deep_robotics/lynx_m20"
with patch.object(sys, "path", [str(DRIVER), *sys.path]):
    import basic_server
    from basic_server import BasicServerClient


class LocalizationMonitorTests(unittest.TestCase):
    def test_matching_error_filters_sentinels_and_nonfinite_values(self):
        mon = LocalizationStatusMonitor(stale_after_s=3.0)
        mon.observe_matching_error(
            SimpleNamespace(data=[0.12, float("nan"), 3.4028235e38, 0.24, float("inf")]),
            now=10.0,
        )
        snap = mon.snapshot(11.0)
        self.assertEqual("fresh", snap["state"])
        self.assertTrue(snap["fresh"])
        self.assertEqual(0.18, snap["matching_error_mean"])
        self.assertEqual(0.24, snap["matching_error_max"])
        self.assertEqual(2, snap["matching_error_count"])
        self.assertIsNone(snap["valid_position"])
        self.assertFalse(snap["semantics_verified"])
        self.assertEqual(3, snap["sources"]["matching_error"]["filtered_sentinels"])

        # All-sentinel array must report invalid rather than a valid measurement.
        mon.observe_matching_error(SimpleNamespace(data=[3.4028235e38, float("nan")]), now=12.0)
        bad = mon.snapshot(12.5)
        self.assertEqual("invalid", bad["state"])
        self.assertIsNone(bad["matching_error_mean"])

    def test_accumulate_code_preserves_raw_int_and_rejects_bool_and_stale(self):
        mon = LocalizationStatusMonitor(stale_after_s=3.0)
        mon.observe_accumulate_status(SimpleNamespace(data=0), now=20.0)
        snap = mon.snapshot(21.0)
        self.assertEqual("fresh", snap["state"])
        self.assertEqual(0, snap["accumulate_status_code"])
        self.assertIsNone(snap["valid_position"])

        stale = mon.snapshot(23.5)
        self.assertEqual("stale", stale["state"])
        self.assertFalse(stale["fresh"])
        self.assertIsNone(stale["accumulate_status_code"])

        mon.observe_accumulate_status(SimpleNamespace(data=True), now=24.0)
        invalid = mon.snapshot(24.5)
        self.assertEqual("invalid", invalid["state"])
        self.assertIsNone(invalid["accumulate_status_code"])

    def test_native_cached_report_freshness_error_code_and_disconnect_reset(self):
        clock = [50.0]
        native = BasicServerClient({})
        mon = LocalizationStatusMonitor(stale_after_s=3.0)
        payload = {
            "PatrolDevice": {
                "Type": 1002,
                "Command": 7,
                "Items": {"ErrorCode": 0, "LocationStatus": {"Location": 0, "Confidence": float("nan")}},
            }
        }
        with patch.object(basic_server.time, "monotonic", side_effect=lambda: clock[0]):
            native._remember(payload)
            clock[0] = 51.0
            fresh = mon.snapshot(clock[0], native_client=native)
            self.assertEqual("fresh", fresh["state"])
            self.assertEqual(0, fresh["native_status_code_raw"])
            self.assertIsNone(fresh["native_confidence_raw"])
            self.assertIsNone(fresh["valid_position"])

            clock[0] = 54.0
            stale = mon.snapshot(clock[0], native_client=native)
            self.assertEqual("stale", stale["state"])
            self.assertIsNone(stale["native_status_code_raw"])

            # Non-zero ErrorCode must not supply location code.
            clock[0] = 55.0
            native._remember(
                {
                    "PatrolDevice": {
                        "Type": 1002,
                        "Command": 7,
                        "Items": {"ErrorCode": 4, "LocationStatus": {"Location": 1, "Confidence": 0.9}},
                    }
                }
            )
            bad = mon.snapshot(55.5, native_client=native)
            self.assertEqual("invalid", bad["state"])
            self.assertIsNone(bad["native_status_code_raw"])

            # Disconnect clears both latest and timestamp caches.
            native._close_tcp()
            self.assertEqual({}, native.snapshot()["reports"])
            after_dc = mon.snapshot(56.0, native_client=native)
            self.assertEqual("waiting", after_dc["state"])


class LocalizationPluginTests(unittest.TestCase):
    def _fake_ros_modules(self, *, with_vendor_type: bool = False):
        drdds = SimpleNamespace()
        if with_vendor_type:
            drdds.LocationStatus = type("LocationStatus", (), {})
        return {
            "std_msgs.msg": SimpleNamespace(
                String=lambda: SimpleNamespace(data=""),
                Float64MultiArray=type("Float64MultiArray", (), {}),
                Int32=type("Int32", (), {}),
            ),
            "rclpy.clock": SimpleNamespace(Clock=Mock(), ClockType=SimpleNamespace(STEADY_TIME=1)),
            "rclpy.qos": SimpleNamespace(
                QoSProfile=Mock(),
                ReliabilityPolicy=SimpleNamespace(BEST_EFFORT=1),
                DurabilityPolicy=SimpleNamespace(VOLATILE=1),
            ),
            "drdds.msg": drdds,
        }

    def test_lifecycle_streaming_and_cleanup_without_vendor_location_type(self):
        clock = [100.0]
        publisher = Mock()
        subs: dict[str, object] = {}
        timers: list = []

        def fake_sub(_msg_type, topic, cb, _qos):
            token = Mock(topic=topic)
            subs[topic] = cb
            return token

        def fake_timer(_period, cb, **_kw):
            token = Mock()
            timers.append((token, cb))
            return token

        robot = Mock(create_subscription=Mock(side_effect=fake_sub), create_timer=Mock(side_effect=fake_timer))
        core = Mock(create_publisher=Mock(return_value=publisher))
        native = BasicServerClient({})
        nodes = SimpleNamespace(robot=robot, core=core, native=native)
        plugin = M20LocalizationStatusPlugin(nodes, {}, "lynx_m20", monotonic=lambda: clock[0])
        modules = self._fake_ros_modules(with_vendor_type=False)
        with patch.dict(sys.modules, modules):
            plugin.prepare_publisher()
            plugin.start()
            bundle = DriverBundle([plugin])

            tool_def = bundle.get_all_tools()[0]
            self.assertEqual("localization_status", tool_def["name"])
            self.assertEqual("sensor", tool_def["type"])
            self.assertEqual(
                [{"topic": "/lynx_m20/lynx_m20/localization_status", "format": "data/json"}],
                tool_def["topic_out"],
            )
            self.assertEqual(2, len(subs))
            self.assertEqual("ready", bundle.dispatch("localization_status", {"action": "info"})["state"])
            self.assertEqual(
                "unavailable",
                bundle.dispatch("localization_status", {"action": "query"})["sources"]["vendor_ros_status"]["state"],
            )

            self.assertEqual("running", bundle.dispatch("localization_status", {"action": "start"})["state"])
            subs["/LOCATION_STATUS/MATCHING_ERROR"](SimpleNamespace(data=[0.05, 0.15]))
            subs["/accumulate_cloud/status_code"](SimpleNamespace(data=2))
            _, timer_cb = timers[0]
            timer_cb()
            self.assertEqual(1, publisher.publish.call_count)
            published = json.loads(publisher.publish.call_args.args[0].data)
            self.assertEqual("fresh", published["state"])
            self.assertEqual(0.1, published["matching_error_mean"])
            self.assertEqual(2, published["accumulate_status_code"])
            self.assertIsNone(published["valid_position"])
            # Unchanged snapshot does not re-publish duplicate frame.
            timer_cb()
            self.assertEqual(1, publisher.publish.call_count)

            # Stale transition clears values and publishes update.
            clock[0] = 104.0
            timer_cb()
            self.assertEqual(2, publisher.publish.call_count)
            stale_pub = json.loads(publisher.publish.call_args.args[0].data)
            self.assertEqual("stale", stale_pub["state"])
            self.assertIsNone(stale_pub["matching_error_mean"])
            self.assertIsNone(stale_pub["accumulate_status_code"])

            self.assertEqual("idle", bundle.dispatch("localization_status", {"action": "stop"})["state"])
            with self.assertRaises(ValueError):
                bundle.dispatch("localization_status", {"action": "unknown"})

            plugin.stop()
            robot.destroy_timer.assert_called_once()
            self.assertEqual(2, robot.destroy_subscription.call_count)

    def test_optional_vendor_location_status_subscribed_when_type_present(self):
        clock = [10.0]
        subs: dict[str, object] = {}

        def fake_sub(_msg_type, topic, cb, _qos):
            subs[topic] = cb
            return Mock(topic=topic)

        robot = Mock(create_subscription=Mock(side_effect=fake_sub), create_timer=Mock())
        core = Mock(create_publisher=Mock())
        nodes = SimpleNamespace(robot=robot, core=core, native=None)
        plugin = M20LocalizationStatusPlugin(nodes, {}, "lynx_m20", monotonic=lambda: clock[0])
        with patch.dict(sys.modules, self._fake_ros_modules(with_vendor_type=True)):
            plugin.prepare_publisher()
            plugin.start()
            self.assertIn("/LOCATION_STATUS", subs)
            subs["/LOCATION_STATUS"](SimpleNamespace(status=1, confidence=0.85))
            snap = plugin.dispatch("query", {})
            self.assertEqual("fresh", snap["sources"]["vendor_ros_status"]["state"])
            self.assertEqual({"status": 1, "confidence": 0.85}, snap["sources"]["vendor_ros_status"]["fields"])


if __name__ == "__main__":
    unittest.main()
