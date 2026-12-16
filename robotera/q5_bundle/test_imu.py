"""Offline contract and regression tests for the Q5 read-only RealSense camera IMU card."""

from __future__ import annotations

import json
import threading
import unittest
from unittest import mock

import imu
import q5_bus_bridge
import q5_sdk_client


def _make_imu_msg(*, frame_id="", sec=100, nanosec=500_000_000, accel=None, gyro=None):
    stamp = type("Stamp", (), {"sec": sec, "nanosec": nanosec})()
    header = type("Header", (), {"stamp": stamp, "frame_id": frame_id})()
    attrs = {"header": header}
    if accel is not None:
        attrs["linear_acceleration"] = type("Vec3", (), {"x": accel[0], "y": accel[1], "z": accel[2]})()
    if gyro is not None:
        attrs["angular_velocity"] = type("Vec3", (), {"x": gyro[0], "y": gyro[1], "z": gyro[2]})()
    return type("Imu", (), attrs)()


class Q5CameraImuTests(unittest.TestCase):
    def test_distinct_accel_and_gyro_frames_are_preserved_without_mixing(self):
        client = q5_sdk_client.Q5SdkClient()
        client._on_imu_accel(_make_imu_msg(
            frame_id="camera_accel_optical_frame",
            sec=100, nanosec=100_000_000,
            accel=(0.12, -9.78, 0.34),
        ))
        client._on_imu_gyro(_make_imu_msg(
            frame_id="camera_gyro_optical_frame",
            sec=100, nanosec=250_000_000,
            gyro=(0.01, -0.02, 0.03),
        ))

        data = imu.build(client.sensor_snapshot("imu"))

        self.assertTrue(data["available"])
        self.assertTrue(data["fresh"])
        self.assertFalse(data["stale"])
        # Distinct optical frames must not be collapsed into one misleading frame_id.
        self.assertIsNone(data["frame_id"])
        self.assertEqual(data["accel_frame_id"], "camera_accel_optical_frame")
        self.assertEqual(data["gyro_frame_id"], "camera_gyro_optical_frame")
        self.assertEqual(data["streams"]["linear_acceleration"]["frame_id"], "camera_accel_optical_frame")
        self.assertEqual(data["streams"]["linear_acceleration"]["message_timestamp_ms"], 100100)
        self.assertEqual(data["streams"]["angular_velocity"]["frame_id"], "camera_gyro_optical_frame")
        self.assertEqual(data["streams"]["angular_velocity"]["message_timestamp_ms"], 100250)
        self.assertEqual(data["linear_acceleration_m_s2"], [0.12, -9.78, 0.34])
        self.assertEqual(data["angular_velocity_rad_s"], [0.01, -0.02, 0.03])
        self.assertIsNone(data["orientation_xyzw"])
        self.assertIsNone(data["euler_rpy_rad"])
        self.assertNotIn("message", data)
        json.dumps(data, allow_nan=False)

    def test_shared_frame_id_is_exposed_when_both_vectors_match(self):
        client = q5_sdk_client.Q5SdkClient()
        client._on_imu_accel(_make_imu_msg(frame_id="camera_imu_optical_frame", accel=(0.0, -9.8, 0.0)))
        client._on_imu_gyro(_make_imu_msg(frame_id="camera_imu_optical_frame", gyro=(0.0, 0.0, 0.0)))

        data = imu.build(client.sensor_snapshot("imu"))
        self.assertEqual(data["frame_id"], "camera_imu_optical_frame")

    def test_expired_accel_is_not_masked_by_fresh_gyro_updates(self):
        client = q5_sdk_client.Q5SdkClient()
        client._on_imu_accel(_make_imu_msg(
            frame_id="camera_accel_optical_frame",
            accel=(0.1, -9.8, 0.2),
        ))
        client._on_imu_gyro(_make_imu_msg(
            frame_id="camera_gyro_optical_frame",
            gyro=(0.01, 0.02, 0.03),
        ))
        # Advance the accel receive time past STALE_THRESHOLD_MS while gyro stays live.
        stale_seconds = (q5_sdk_client.STALE_THRESHOLD_MS / 1000.0) + 1.5
        client._imu_streams["linear_acceleration"]["received_monotonic"] -= stale_seconds

        snap = client.sensor_snapshot("imu")
        data = imu.build(snap)

        self.assertTrue(data["available"])
        self.assertFalse(data["fresh"])
        self.assertTrue(data["stale"])
        # Single live gyro stream must not populate top-level frame_id for the whole IMU payload.
        self.assertIsNone(data["frame_id"])
        self.assertFalse(data["streams"]["linear_acceleration"]["fresh"])
        self.assertTrue(data["streams"]["linear_acceleration"]["stale"])
        self.assertIsNone(data["linear_acceleration_m_s2"])
        self.assertTrue(data["streams"]["angular_velocity"]["fresh"])
        self.assertFalse(data["streams"]["angular_velocity"]["stale"])
        self.assertEqual(data["angular_velocity_rad_s"], [0.01, 0.02, 0.03])
        self.assertIsNone(data["orientation_xyzw"])
        self.assertIsNone(data["euler_rpy_rad"])
        self.assertIn("linear_acceleration", data["message"])
        json.dumps(data, allow_nan=False)

    def test_empty_and_non_finite_readings_are_handled_safely(self):
        empty = imu.build({"available": False, "fresh": False, "age_ms": None})
        self.assertFalse(empty["available"])
        self.assertFalse(empty["fresh"])
        self.assertIsNone(empty["linear_acceleration_m_s2"])
        self.assertIsNone(empty["angular_velocity_rad_s"])
        self.assertIsNone(empty["orientation_xyzw"])
        self.assertIsNone(empty["euler_rpy_rad"])
        self.assertIn("未收到相机 IMU 消息", empty["message"])

        nan_snap = imu.snapshot_from_streams({
            "linear_acceleration": {
                "value": {"x": 0.0, "y": -9.8, "z": 0.0},
                "frame_id": "iio:device0:accel_3d",
                "received_at_ms": 1000,
                "message_timestamp_ms": 1000,
                "received_monotonic": 10.0,
                "source_topic": imu.IIO_SOURCE_TOPICS["linear_acceleration"],
            },
            "angular_velocity": {
                "value": {"x": float("nan"), "y": 0.0, "z": 0.0},
                "frame_id": "iio:device1:gyro_3d",
                "received_at_ms": 1000,
                "message_timestamp_ms": 1000,
                "received_monotonic": 10.0,
                "source_topic": imu.IIO_SOURCE_TOPICS["angular_velocity"],
            },
        }, now_monotonic=10.1)
        data = imu.build(nan_snap)
        self.assertEqual(data["linear_acceleration_m_s2"], [0.0, -9.8, 0.0])
        self.assertIsNone(data["angular_velocity_rad_s"])
        json.dumps(data, allow_nan=False)

    def test_iio_fallback_parsing_and_ros_priority(self):
        line = json.dumps({
            "ts_ms": 1797405000000,
            "accel": [-0.1079, -9.3654, 2.2948],
            "accel_frame_id": "iio:device0:accel_3d",
            "gyro": [0.0017, 0.0, 0.0017],
            "gyro_frame_id": "iio:device1:gyro_3d",
        })
        parsed = imu.parse_iio_sample(line, received_at_ms=1797405000010, received_monotonic=50.0)
        self.assertIsNotNone(parsed)
        iio_snap = imu.snapshot_from_streams(parsed, now_monotonic=50.05)
        data = imu.build(iio_snap)
        self.assertTrue(data["available"])
        self.assertTrue(data["fresh"])
        self.assertIsNone(data["frame_id"])
        self.assertEqual(data["accel_frame_id"], "iio:device0:accel_3d")
        self.assertEqual(data["gyro_frame_id"], "iio:device1:gyro_3d")
        self.assertEqual(data["linear_acceleration_m_s2"], [-0.1079, -9.3654, 2.2948])
        self.assertEqual(data["angular_velocity_rad_s"], [0.0017, 0.0, 0.0017])
        self.assertEqual(data["source_topics"], [
            "sysfs:/sys/bus/iio/devices/accel_3d",
            "sysfs:/sys/bus/iio/devices/gyro_3d",
        ])

        # Plugin prefers live ROS2 over IIO fallback, and falls back to IIO when ROS2 is absent.
        client = q5_sdk_client.Q5SdkClient()
        plugin = imu.make_plugin({}, "q5_host", None, client)
        plugin._iio_reader = type("FakeIio", (), {"snapshot": lambda self: iio_snap})()
        fallback_data = plugin.dispatch("info", {})["data"]
        self.assertEqual(fallback_data["accel_frame_id"], "iio:device0:accel_3d")

        client._on_imu_accel(_make_imu_msg(frame_id="camera_accel_optical_frame", accel=(0.0, -9.81, 0.0)))
        client._on_imu_gyro(_make_imu_msg(frame_id="camera_gyro_optical_frame", gyro=(0.0, 0.0, 0.0)))
        ros_data = plugin.dispatch("info", {})["data"]
        self.assertEqual(ros_data["accel_frame_id"], "camera_accel_optical_frame")

    def test_partial_ros_merges_per_vector_with_live_iio_in_both_directions(self):
        iio_parsed = imu.parse_iio_sample(json.dumps({
            "ts_ms": 1797405000000,
            "accel": [-0.1, -9.3, 2.2],
            "accel_frame_id": "iio:device0:accel_3d",
            "gyro": [0.01, -0.02, 0.03],
            "gyro_frame_id": "iio:device1:gyro_3d",
        }), received_at_ms=1797405000010, received_monotonic=50.0)
        iio_snap = imu.snapshot_from_streams(iio_parsed, now_monotonic=50.05)

        # Case 1: Fresh ROS accel + absent/stale ROS gyro -> keeps ROS accel and uses live IIO gyro.
        client_a = q5_sdk_client.Q5SdkClient()
        client_a._on_imu_accel(_make_imu_msg(
            frame_id="camera_accel_optical_frame", sec=200, nanosec=0, accel=(0.0, -9.81, 0.0),
        ))
        plugin_a = imu.make_plugin({}, "q5_host", None, client_a)
        plugin_a._iio_reader = type("FakeIio", (), {"snapshot": lambda self: iio_snap})()
        data_a = plugin_a.dispatch("info", {})["data"]
        self.assertTrue(data_a["fresh"])
        self.assertFalse(data_a["stale"])
        self.assertIsNone(data_a["frame_id"])
        self.assertEqual(data_a["linear_acceleration_m_s2"], [0.0, -9.81, 0.0])
        self.assertEqual(data_a["accel_frame_id"], "camera_accel_optical_frame")
        self.assertEqual(data_a["streams"]["linear_acceleration"]["source_topic"], "/camera/camera/accel/sample")
        self.assertEqual(data_a["angular_velocity_rad_s"], [0.01, -0.02, 0.03])
        self.assertEqual(data_a["gyro_frame_id"], "iio:device1:gyro_3d")
        self.assertEqual(data_a["streams"]["angular_velocity"]["source_topic"], "sysfs:/sys/bus/iio/devices/gyro_3d")

        # Case 2 (converse): Fresh ROS gyro + stale ROS accel -> uses live IIO accel and keeps ROS gyro.
        client_b = q5_sdk_client.Q5SdkClient()
        client_b._on_imu_accel(_make_imu_msg(
            frame_id="camera_accel_optical_frame", sec=100, nanosec=0, accel=(9.9, 9.9, 9.9),
        ))
        client_b._imu_streams["linear_acceleration"]["received_monotonic"] -= (
            q5_sdk_client.STALE_THRESHOLD_MS / 1000.0 + 2.0
        )
        client_b._on_imu_gyro(_make_imu_msg(
            frame_id="camera_gyro_optical_frame", sec=200, nanosec=0, gyro=(0.5, -0.5, 0.1),
        ))
        plugin_b = imu.make_plugin({}, "q5_host", None, client_b)
        plugin_b._iio_reader = type("FakeIio", (), {"snapshot": lambda self: iio_snap})()
        data_b = plugin_b.dispatch("info", {})["data"]
        self.assertTrue(data_b["fresh"])
        self.assertFalse(data_b["stale"])
        self.assertEqual(data_b["linear_acceleration_m_s2"], [-0.1, -9.3, 2.2])
        self.assertEqual(data_b["accel_frame_id"], "iio:device0:accel_3d")
        self.assertEqual(data_b["streams"]["linear_acceleration"]["source_topic"], "sysfs:/sys/bus/iio/devices/accel_3d")
        self.assertEqual(data_b["angular_velocity_rad_s"], [0.5, -0.5, 0.1])
        self.assertEqual(data_b["gyro_frame_id"], "camera_gyro_optical_frame")
        self.assertEqual(data_b["streams"]["angular_velocity"]["source_topic"], "/camera/camera/gyro/sample")

    def test_iio_parser_rejects_malformed_non_object_non_finite_and_out_of_range_inputs(self):
        for bad_line in (
            "",
            "{not-json",
            "[]",
            '"just a string"',
            "123",
            "null",
            '{"accel": [1, 2], "gyro": [true, 0, 0]}',
            '{"accel": [NaN, 0, 0], "gyro": [Infinity, 0, 0]}',
            '{"accel": [999.0, 0.0, 0.0], "gyro": [0.0, 250.0, 0.0]}',
        ):
            self.assertIsNone(imu.parse_iio_sample(bad_line), bad_line)

        # One valid vector + one out-of-range vector keeps only the valid vector.
        partial = imu.parse_iio_sample(
            '{"accel": [0.0, -9.8, 0.0], "gyro": [0.0, 0.0, 500.0]}',
            received_at_ms=1000, received_monotonic=10.0,
        )
        self.assertIn("linear_acceleration", partial)
        self.assertNotIn("angular_velocity", partial)

    def test_iio_ssh_requires_pinned_known_hosts_and_strict_checking(self):
        missing = imu._resolve_iio_target({
            "iio_fallback": {
                "enabled": True, "host": "192.168.8.100", "user": "developer",
                "password": "pw", "port": 2222, "known_hosts": "/nonexistent/ssh_known_hosts",
            },
        })
        self.assertIsNone(missing)

        valid = imu._resolve_iio_target({
            "iio_fallback": {
                "enabled": True, "host": "192.168.8.100", "user": "developer",
                "password": "pw", "port": 2222,
            },
        })
        self.assertIsNotNone(valid)
        cmd = imu._RemoteIioReader(valid)._build_ssh_command()
        self.assertIn("StrictHostKeyChecking=yes", cmd)
        self.assertNotIn("StrictHostKeyChecking=no", cmd)
        self.assertIn("GlobalKnownHostsFile=/dev/null", cmd)
        self.assertTrue(any(arg.startswith("UserKnownHostsFile=") and arg.endswith("ssh_known_hosts") for arg in cmd))

    def test_iio_reader_process_lifecycle_start_read_and_stop(self):
        target = imu._resolve_iio_target({
            "iio_fallback": {
                "enabled": True, "host": "192.168.8.100", "user": "developer",
                "password": "pw", "port": 2222,
            },
        })
        self.assertIsNotNone(target)
        sample_delivered = threading.Event()
        release_stream = threading.Event()
        terminated = threading.Event()

        def _fake_stdout():
            yield json.dumps({
                "ts_ms": 1797408000000,
                "accel": [0.0, -9.8, 0.0],
                "accel_frame_id": "iio:device0:accel_3d",
                "gyro": [0.001, 0.0, 0.0],
                "gyro_frame_id": "iio:device1:gyro_3d",
            }) + "\n"
            sample_delivered.set()
            release_stream.wait(timeout=2.0)

        class _FakeProc:
            def __init__(self):
                self.stdout = _fake_stdout()
                self._code = None

            def terminate(self):
                self._code = 0
                terminated.set()
                release_stream.set()

            def wait(self, timeout=None):
                del timeout
                return 0

            def poll(self):
                return self._code

            def kill(self):
                self.terminate()

        reader = imu._RemoteIioReader(target)
        with mock.patch("imu.subprocess.Popen", return_value=_FakeProc()):
            reader.start()
            self.assertTrue(sample_delivered.wait(timeout=2.0))
            snap = reader.snapshot()
            self.assertTrue(snap["available"])
            self.assertTrue(snap["fresh"])
            self.assertEqual(snap["streams"]["linear_acceleration"]["frame_id"], "iio:device0:accel_3d")
            reader.stop()
        self.assertTrue(terminated.is_set())

    def test_plugin_lifecycle_and_bus_bridge_registration(self):
        client = q5_sdk_client.Q5SdkClient()
        plugin = imu.make_plugin({}, "q5_host", None, client)
        tool = plugin.get_tool()

        self.assertEqual(tool["name"], "imu")
        self.assertEqual(tool["type"], "sensor")
        self.assertEqual(tool["inputSchema"]["properties"]["action"]["enum"], ["info", "start", "stop"])
        self.assertEqual(tool["topic_out"], [{"topic": "/q5_host/q5/imu", "format": "data/json"}])
        self.assertEqual(q5_bus_bridge.select_sensor_tools([tool]), {"imu": ["/q5_host/q5/imu"]})
        self.assertEqual(imu.HZ, q5_bus_bridge.DEFAULT_POLL_HZ)

        # Always-on sensor: start/stop are lifecycle no-ops and never stop fallback acquisition.
        fake_iio = type("FakeIio", (), {
            "started": 0,
            "stopped": 0,
            "start": lambda self: setattr(self, "started", self.started + 1),
            "stop": lambda self: setattr(self, "stopped", self.stopped + 1),
            "snapshot": lambda self: imu.snapshot_from_streams(
                imu.parse_iio_sample(
                    '{"ts_ms": 1797408000000, "accel": [0.0, -9.8, 0.0], "gyro": [0.0, 0.0, 0.0]}',
                    received_at_ms=1797408000000, received_monotonic=100.0,
                ),
                now_monotonic=100.05,
            ),
        })()
        plugin._iio_reader = fake_iio

        self.assertEqual(plugin.dispatch("start", {}), {"state": "running"})
        self.assertEqual(fake_iio.started, 1)
        info = plugin.dispatch("info", {})
        self.assertEqual(info["state"], "running")
        self.assertTrue(info["data"]["fresh"])

        # MCP stop must return idle while leaving fallback acquisition and info live.
        self.assertEqual(plugin.dispatch("stop", {}), {"state": "idle"})
        self.assertEqual(fake_iio.stopped, 0)
        after_stop = plugin.dispatch("info", {})
        self.assertEqual(after_stop["state"], "running")
        self.assertTrue(after_stop["data"]["fresh"])
        self.assertEqual(after_stop["data"]["linear_acceleration_m_s2"], [0.0, -9.8, 0.0])

        # Process-lifetime stop() (called by Q5Bundle.stop_all on container exit) does stop the reader.
        self.assertEqual(plugin.stop(), {"state": "idle"})
        self.assertEqual(fake_iio.stopped, 1)
        self.assertIsNone(plugin.dispatch("unknown", {}))


if __name__ == "__main__":
    unittest.main()
