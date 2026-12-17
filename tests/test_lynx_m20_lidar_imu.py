"""Offline unit and lifecycle tests for the Lynx M20 dual-LiDAR built-in IMU card."""

from __future__ import annotations

import importlib.util
import json
import sys
import types
import unittest
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import Mock, patch

from common.vendor_runtime import DriverBundle, load_config
from deep_robotics.lynx_m20.lidar_imu import (
    DEFAULT_TOPICS,
    LidarImuMonitor,
    decode_imu_sample,
)
from deep_robotics.lynx_m20.lidar_imu_plugin import M20LidarImuPlugin

DRIVER = Path(__file__).resolve().parents[1] / "deep_robotics" / "lynx_m20"


def make_imu(
    *,
    frame_id: str = "rslidar_imu",
    sec: int = 10,
    nanosec: int = 500,
    quat=(0.0, 0.0, 0.0, 1.0),
    quat_cov=(0.0,) * 9,
    gyro=(0.01, -0.02, 0.0),
    gyro_cov=(0.0,) * 9,
    acc=(0.0, 0.0, 9.81),
    acc_cov=(0.0,) * 9,
):
    return SimpleNamespace(
        header=SimpleNamespace(frame_id=frame_id, stamp=SimpleNamespace(sec=sec, nanosec=nanosec)),
        orientation=None if quat is None else SimpleNamespace(x=quat[0], y=quat[1], z=quat[2], w=quat[3]),
        orientation_covariance=quat_cov,
        angular_velocity=None if gyro is None else SimpleNamespace(x=gyro[0], y=gyro[1], z=gyro[2]),
        angular_velocity_covariance=gyro_cov,
        linear_acceleration=None if acc is None else SimpleNamespace(x=acc[0], y=acc[1], z=acc[2]),
        linear_acceleration_covariance=acc_cov,
    )


def fake_ros_modules() -> dict[str, object]:
    std_msg = types.ModuleType("std_msgs.msg")
    std_msg.String = SimpleNamespace
    sensor_msg = types.ModuleType("sensor_msgs.msg")
    sensor_msg.Imu = type("Imu", (), {})
    rclpy_clock = types.ModuleType("rclpy.clock")
    rclpy_clock.Clock = SimpleNamespace
    rclpy_clock.ClockType = SimpleNamespace(STEADY_TIME="STEADY_TIME")
    rclpy_qos = types.ModuleType("rclpy.qos")
    rclpy_qos.QoSProfile = SimpleNamespace
    rclpy_qos.ReliabilityPolicy = SimpleNamespace(BEST_EFFORT="BEST_EFFORT", RELIABLE="RELIABLE")
    rclpy_qos.DurabilityPolicy = SimpleNamespace(VOLATILE="VOLATILE", TRANSIENT_LOCAL="TRANSIENT_LOCAL")
    rclpy_qos_event = types.ModuleType("rclpy.qos_event")
    rclpy_qos_event.SubscriptionEventCallbacks = SimpleNamespace
    return {
        "std_msgs.msg": std_msg,
        "sensor_msgs.msg": sensor_msg,
        "rclpy.clock": rclpy_clock,
        "rclpy.qos": rclpy_qos,
        "rclpy.qos_event": rclpy_qos_event,
    }


class FakeClock:
    def __init__(self, mono: float = 100.0, wall: float = 1760000000.0):
        self.mono = mono
        self.wall = wall

    def monotonic(self) -> float:
        return self.mono

    def wall_time(self) -> float:
        return self.wall

    def advance(self, seconds: float) -> None:
        self.mono += seconds
        self.wall += seconds


class DecodeAndMonitorTests(unittest.TestCase):
    def test_decodes_9axis_and_6axis_imu_and_preserves_valid_zeros(self):
        full = decode_imu_sample(make_imu(gyro=(0.0, 0.0, 0.0), acc=(0.0, 0.0, 0.0)))
        self.assertEqual("valid", full["data_quality"])
        self.assertEqual({"x": 0.0, "y": 0.0, "z": 0.0, "w": 1.0}, full["orientation"])
        self.assertEqual({"x": 0.0, "y": 0.0, "z": 0.0}, full["angular_velocity"])
        self.assertEqual({"x": 0.0, "y": 0.0, "z": 0.0}, full["linear_acceleration"])
        self.assertEqual({"frame_id": "rslidar_imu", "stamp": {"sec": 10, "nanosec": 500}}, full["source_header"])
        self.assertEqual({}, full["field_issues"])

        # RoboSense 6-axis LiDAR IMU sets orientation_covariance[0] = -1 and zero quaternion.
        six_axis = decode_imu_sample(
            make_imu(quat=(0.0, 0.0, 0.0, 0.0), quat_cov=(-1.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0))
        )
        self.assertEqual("valid", six_axis["data_quality"])
        self.assertIsNone(six_axis["orientation"])
        self.assertFalse(six_axis["orientation_available"])
        self.assertEqual(["orientation"], six_axis["unavailable_groups"])
        self.assertEqual({}, six_axis["field_issues"])
        self.assertEqual(9.81, six_axis["linear_acceleration"]["z"])

        # Zero source stamp normalizes to None instead of epoch 0.
        zero_stamp = decode_imu_sample(make_imu(sec=0, nanosec=0, frame_id=""))
        self.assertEqual({"frame_id": None, "stamp": None}, zero_stamp["source_header"])

    def test_rejects_non_unit_quaternion_nonfinite_and_bool_components_independently(self):
        bad_quat = decode_imu_sample(make_imu(quat=(0.0, 0.0, 0.0, 0.0)))
        self.assertEqual("partial", bad_quat["data_quality"])
        self.assertIsNone(bad_quat["orientation"])
        self.assertEqual("non_unit_quaternion", bad_quat["field_issues"]["orientation"])
        self.assertIsNotNone(bad_quat["angular_velocity"])
        self.assertIsNotNone(bad_quat["linear_acceleration"])

        nan_gyro = decode_imu_sample(make_imu(gyro=(float("nan"), 0.0, 0.0), acc=(True, 0.0, 9.81)))
        self.assertEqual("partial", nan_gyro["data_quality"])
        self.assertIsNone(nan_gyro["angular_velocity"])
        self.assertIsNone(nan_gyro["linear_acceleration"])
        self.assertEqual("invalid_value", nan_gyro["field_issues"]["angular_velocity"])
        self.assertEqual("invalid_value", nan_gyro["field_issues"]["linear_acceleration"])
        self.assertIsNotNone(nan_gyro["orientation"])

        all_bad = decode_imu_sample(make_imu(quat=(2.0, 0.0, 0.0, 0.0), gyro=None, acc=(float("inf"), 0.0, 0.0)))
        self.assertEqual("invalid", all_bad["data_quality"])
        self.assertIsNone(all_bad["orientation"])
        self.assertIsNone(all_bad["angular_velocity"])
        self.assertIsNone(all_bad["linear_acceleration"])

    def test_monitor_tracks_channels_independently_and_withholds_stale_or_disconnected(self):
        monitor = LidarImuMonitor({"stale_after_s": 3.0}, DEFAULT_TOPICS)
        w1 = frozenset({b"\x01"})
        w2 = frozenset({b"\x02"})
        monitor.observe("imu201", make_imu(frame_id="lidar_201"), 10.0, 1000.0, w1)

        tel = monitor.canvas_telemetry(11.0, {"imu201": w1, "imu202": frozenset()})
        self.assertEqual("received", tel["state"])
        self.assertTrue(tel["fresh"])
        self.assertFalse(tel["all_fresh"])
        self.assertEqual("received", tel["imu201_status"])
        self.assertEqual(9.81, tel["imu201_acc_z"])
        self.assertEqual("lidar_201", tel["imu201_frame_id"])
        self.assertEqual("no_publisher", tel["imu202_status"])
        self.assertIsNone(tel["imu202_acc_z"])
        self.assertNotIn("topic_out", tel)
        self.assertNotIn("imu201_field_issues", tel)
        json.dumps(tel, allow_nan=False)

        # Second channel arrives -> both fresh.
        monitor.observe("imu202", make_imu(frame_id="lidar_202", acc=(0.1, 0.2, 9.7)), 11.5, 1001.5, w2)
        both = monitor.canvas_telemetry(12.0, {"imu201": w1, "imu202": w2})
        self.assertTrue(both["all_fresh"])
        self.assertEqual(9.7, both["imu202_acc_z"])

        # Advance past imu201 staleness while imu202 stays fresh.
        mixed = monitor.canvas_telemetry(13.5, {"imu201": w1, "imu202": w2})
        self.assertTrue(mixed["fresh"])
        self.assertFalse(mixed["all_fresh"])
        self.assertEqual("stale", mixed["imu201_status"])
        self.assertIsNone(mixed["imu201_acc_z"])
        self.assertEqual("received", mixed["imu202_status"])
        self.assertEqual(9.7, mixed["imu202_acc_z"])

        # Replaced writer GID invalidates imu202 immediately.
        replaced = monitor.canvas_telemetry(13.6, {"imu201": w1, "imu202": frozenset({b"\x99"})})
        self.assertEqual("waiting_for_sample", replaced["imu202_status"])
        self.assertIsNone(replaced["imu202_acc_z"])

    def test_invalid_monitor_settings_and_topics_rejected(self):
        for bad in ({"stale_after_s": 0}, {"stale_after_s": -1}, {"stale_after_s": True}, {"stale_after_s": float("nan")}):
            with self.subTest(bad=bad), self.assertRaises(ValueError):
                LidarImuMonitor(bad, DEFAULT_TOPICS)
        for bad_topics in (
            {"imu201": "/LIDAR/IMU201", "imu202": "/LIDAR/IMU201"},
            {"imu201": "LIDAR/IMU201", "imu202": "/LIDAR/IMU202"},
            {"imu201": "/", "imu202": "/LIDAR/IMU202"},
        ):
            with self.subTest(topics=bad_topics), self.assertRaises(ValueError):
                LidarImuMonitor({}, bad_topics)


class LidarImuPluginLifecycleTests(unittest.TestCase):
    def _build_plugin(self, config=None):
        clock = FakeClock()
        robot = Mock()
        core = Mock()
        published: list[dict] = []
        publisher = Mock()
        publisher.publish.side_effect = lambda msg: published.append(json.loads(msg.data))
        core.create_publisher.return_value = publisher
        writers_map = {
            "/LIDAR/IMU201": [SimpleNamespace(endpoint_gid=b"\x01")],
            "/LIDAR/IMU202": [SimpleNamespace(endpoint_gid=b"\x02")],
        }
        robot.get_publishers_info_by_topic.side_effect = lambda topic: writers_map[topic]
        nodes = SimpleNamespace(robot=robot, core=core)
        plugin = M20LidarImuPlugin(
            nodes,
            config or {},
            "lynx_m20",
            monotonic=clock.monotonic,
            wall_time=clock.wall_time,
        )
        return plugin, clock, robot, core, publisher, published, writers_map

    def test_qos_liveliness_publishing_staleness_and_read_only_queries(self):
        plugin, clock, robot, core, publisher, published, writers_map = self._build_plugin()
        with patch.dict(sys.modules, fake_ros_modules()):
            plugin.prepare_publisher()
            plugin.start()

            # Verify BEST_EFFORT + VOLATILE QoS on both /LIDAR/IMU201 and /LIDAR/IMU202.
            subs = {call.args[1]: call for call in robot.create_subscription.call_args_list}
            self.assertEqual({"/LIDAR/IMU201", "/LIDAR/IMU202"}, set(subs))
            for topic, call in subs.items():
                self.assertEqual("BEST_EFFORT", call.args[3].reliability)
                self.assertEqual("VOLATILE", call.args[3].durability)
                self.assertIsNotNone(call.kwargs["event_callbacks"].liveliness)

            tick = robot.create_timer.call_args.args[1]
            self.assertEqual(0.25, robot.create_timer.call_args.args[0])

            # Idle card does not publish to Canvas stream, while queries remain available.
            subs["/LIDAR/IMU201"].args[2](make_imu(frame_id="lidar_201"))
            tick()
            self.assertEqual([], published)
            info_idle = plugin.dispatch("info", {})
            self.assertEqual("ready", info_idle["state"])
            self.assertEqual("received", info_idle["channels"]["imu201"]["data_status"])
            self.assertEqual("waiting_for_sample", info_idle["channels"]["imu202"]["data_status"])

            # Start publishing -> emits flat telemetry on first tick, suppresses duplicate ticks.
            started = plugin.dispatch("start", {})
            self.assertEqual("running", started["state"])
            tick()
            tick()
            self.assertEqual(1, len(published))
            self.assertTrue(published[0]["imu201_fresh"])
            self.assertEqual(9.81, published[0]["imu201_acc_z"])
            self.assertNotIn("topic_out", published[0])

            # Liveliness loss invalidates imu201 immediately and publishes updated status.
            subs["/LIDAR/IMU201"].kwargs["event_callbacks"].liveliness(SimpleNamespace(alive_count_change=-1))
            tick()
            self.assertEqual(2, len(published))
            self.assertEqual("waiting_for_sample", published[-1]["imu201_status"])
            self.assertIsNone(published[-1]["imu201_acc_z"])

            # Fresh sample restores imu201; read-only query never holds lock during graph lookup.
            subs["/LIDAR/IMU201"].args[2](make_imu(frame_id="lidar_201", acc=(0.0, 0.0, 9.8)))

            def check_unlocked(topic):
                self.assertFalse(plugin._lock.locked())
                return writers_map[topic]

            robot.get_publishers_info_by_topic.side_effect = check_unlocked
            snap = plugin.dispatch("query", {})
            self.assertEqual("received", snap["channels"]["imu201"]["data_status"])
            self.assertEqual(9.8, snap["channels"]["imu201"]["linear_acceleration"]["z"])

            # Stop canvas publishing -> returns idle without destroying shared bridge or subscriptions.
            self.assertEqual("idle", plugin.dispatch("stop", {})["state"])
            subs["/LIDAR/IMU202"].args[2](make_imu(frame_id="lidar_202"))
            tick()
            self.assertEqual(2, len(published))
            core.destroy_node.assert_not_called()

            # Unknown action raises ValueError.
            with self.assertRaises(ValueError):
                plugin.dispatch("calibrate", {})

            # Bundle shutdown cleans up subscriptions and timer.
            plugin.stop()
            robot.destroy_timer.assert_called_once()
            self.assertEqual(2, robot.destroy_subscription.call_count)
            core.destroy_node.assert_not_called()

    def test_start_rolls_back_subscriptions_on_timer_failure_and_publish_error_recovers(self):
        plugin, _clock, robot, _core, publisher, published, _writers = self._build_plugin()
        robot.create_timer.side_effect = RuntimeError("timer failed")
        with patch.dict(sys.modules, fake_ros_modules()):
            with self.assertRaises(RuntimeError):
                plugin.start()
        self.assertEqual(2, robot.destroy_subscription.call_count)

        # Publish error is recorded and cleared on next successful publish.
        plugin2, _clock2, robot2, _core2, publisher2, published2, _writers2 = self._build_plugin()
        publisher2.publish.side_effect = [RuntimeError("bridge full"), lambda msg: published2.append(json.loads(msg.data))]
        with patch.dict(sys.modules, fake_ros_modules()):
            plugin2.prepare_publisher()
            plugin2.start()
            plugin2.dispatch("start", {})
            tick = robot2.create_timer.call_args.args[1]
            tick()
            self.assertEqual("RuntimeError", plugin2.dispatch("info", {})["last_publish_error"])
            publisher2.publish.side_effect = lambda msg: published2.append(json.loads(msg.data))
            tick()
            self.assertIsNone(plugin2.dispatch("info", {})["last_publish_error"])
            self.assertEqual(1, plugin2.dispatch("info", {})["published_messages"])

    def test_registration_in_build_plugins_and_config_validation(self):
        spec = importlib.util.spec_from_file_location("lidar_imu_test_device", DRIVER / "device.py")
        device = importlib.util.module_from_spec(spec)
        assert spec.loader is not None
        with patch.object(sys, "path", [str(DRIVER), *sys.path]):
            spec.loader.exec_module(device)

        with patch.dict("os.environ", {"CONFIG_PATH": str(DRIVER / "config.yaml")}):
            config = load_config(str(DRIVER / "main.py"))
        self.assertIs(config["lidar_imu"]["enabled"], True)
        self.assertEqual("/LIDAR/IMU201", config["topics"]["lidar_imu201"])
        self.assertEqual("/LIDAR/IMU202", config["topics"]["lidar_imu202"])

        def make_nodes(cfg, _namespace, _ros2):
            return SimpleNamespace(
                is_pro=cfg.get("model_variant") == "pro",
                streams={},
                rtsp_streams={},
                motion_event_topic="/test/events",
                core=Mock(),
                robot=Mock(),
                close=Mock(),
                state_output=[],
            )

        for variant, extra, expected in (
            ("standard", {"enabled": True}, True),
            ("pro", None, True),
            ("standard", {"enabled": False}, False),
        ):
            cfg = {**config, "model_variant": variant, "battery": {"enabled": False}}
            if extra is None:
                cfg["lidar_imu"] = None
            else:
                cfg["lidar_imu"] = extra
            with (
                patch.dict("os.environ", {"M20_MODEL_VARIANT": variant}),
                patch.object(device, "M20Nodes", side_effect=make_nodes),
                patch.dict(sys.modules, fake_ros_modules()),
            ):
                bundle = DriverBundle(device.build_plugins(cfg, "test", Mock()))
            names = {tool["name"] for tool in bundle.get_all_tools()}
            self.assertEqual(expected, "lidar_imu" in names)

        with (
            patch.dict("os.environ", {"M20_MODEL_VARIANT": "standard"}),
            patch.object(device, "M20Nodes", side_effect=make_nodes),
        ):
            with self.assertRaises(ValueError):
                device.build_plugins({**config, "battery": {"enabled": False}, "lidar_imu": "invalid"}, "test", Mock())

        for bad_interval in (0, -1, 10, True, float("nan")):
            with self.subTest(interval=bad_interval), self.assertRaises(ValueError):
                M20LidarImuPlugin(SimpleNamespace(robot=Mock(), core=Mock()), {"lidar_imu": {"publish_interval_s": bad_interval}}, "test")


if __name__ == "__main__":
    unittest.main()
