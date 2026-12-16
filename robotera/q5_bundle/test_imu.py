"""Offline contract and regression tests for the Q5 read-only RealSense camera IMU card."""

from __future__ import annotations

import json
import unittest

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

    def test_plugin_lifecycle_and_bus_bridge_registration(self):
        client = q5_sdk_client.Q5SdkClient()
        plugin = imu.make_plugin({}, "q5_host", None, client)
        tool = plugin.get_tool()

        self.assertEqual(tool["name"], "imu")
        self.assertEqual(tool["type"], "sensor")
        self.assertEqual(tool["inputSchema"]["properties"]["action"]["enum"], ["info", "start", "stop"])
        self.assertEqual(tool["topic_out"], [{"topic": "/q5_host/q5/imu", "format": "data/json"}])
        self.assertEqual(q5_bus_bridge.select_sensor_tools([tool]), {"imu": ["/q5_host/q5/imu"]})

        # Always-on sensor returns running for start even without a local ROS publisher.
        self.assertEqual(plugin.dispatch("start", {}), {"state": "running"})
        info = plugin.dispatch("info", {})
        self.assertEqual(info["state"], "running")
        self.assertFalse(info["data"]["available"])
        self.assertEqual(plugin.dispatch("stop", {}), {"state": "idle"})
        self.assertEqual(plugin.dispatch("info", {})["state"], "idle")
        self.assertIsNone(plugin.dispatch("unknown", {}))


if __name__ == "__main__":
    unittest.main()
