"""Offline contract and regression tests for the Q5 read-only RealSense camera IMU card."""

from __future__ import annotations

import json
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

        snap = client.sensor_snapshot("imu")
        self.assertNotIn("linear_acceleration", snap)
        self.assertNotIn("angular_velocity", snap)
        data = imu.build(snap)

        self.assertTrue(data["available"])
        self.assertTrue(data["fresh"])
        self.assertFalse(data["stale"])
        self.assertIsNone(data["frame_id"])
        self.assertEqual(data["accel_frame_id"], "camera_accel_optical_frame")
        self.assertEqual(data["gyro_frame_id"], "camera_gyro_optical_frame")
        self.assertEqual(data["streams"]["linear_acceleration"]["frame_id"], "camera_accel_optical_frame")
        self.assertEqual(data["streams"]["linear_acceleration"]["message_timestamp_ms"], 100100)
        self.assertEqual(data["streams"]["angular_velocity"]["frame_id"], "camera_gyro_optical_frame")
        self.assertEqual(data["streams"]["angular_velocity"]["message_timestamp_ms"], 100250)
        self.assertEqual(data["linear_acceleration_m_s2"], [0.12, -9.78, 0.34])
        self.assertEqual(data["angular_velocity_rad_s"], [0.01, -0.02, 0.03])
        self.assertEqual(data["source_topics"], [
            "/camera/camera/accel/sample",
            "/camera/camera/gyro/sample",
        ])
        self.assertNotIn("source_topic", data)
        self.assertIsNone(data["orientation_xyzw"])
        self.assertIsNone(data["euler_rpy_rad"])
        self.assertNotIn("message", data)
        json.dumps(data, allow_nan=False)

    def test_shared_frame_id_is_exposed_when_both_vectors_match(self):
        client = q5_sdk_client.Q5SdkClient()
        client._on_imu_accel(_make_imu_msg(frame_id="camera_imu_optical_frame", accel=(0.0, -9.8, 0.0)))
        client._on_imu_gyro(_make_imu_msg(frame_id="camera_imu_optical_frame", gyro=(0.0, 0.0, 0.0)))

        data = imu.build(client.sensor_snapshot("imu"))
        self.assertTrue(data["fresh"])
        self.assertEqual(data["frame_id"], "camera_imu_optical_frame")

    def test_partial_single_vector_keeps_top_level_fresh_false_and_frame_id_none(self):
        client = q5_sdk_client.Q5SdkClient()
        client._on_imu_gyro(_make_imu_msg(
            frame_id="camera_gyro_optical_frame",
            gyro=(0.01, -0.02, 0.03),
        ))

        snap = client.sensor_snapshot("imu")
        self.assertTrue(snap["available"])
        self.assertFalse(snap["fresh"])
        self.assertFalse(snap["stale"])

        data = imu.build(snap)
        self.assertTrue(data["available"])
        self.assertFalse(data["fresh"])
        self.assertFalse(data["stale"])
        self.assertIsNone(data["frame_id"])
        self.assertIsNone(data["accel_frame_id"])
        self.assertEqual(data["gyro_frame_id"], "camera_gyro_optical_frame")
        self.assertIsNone(data["linear_acceleration_m_s2"])
        self.assertEqual(data["angular_velocity_rad_s"], [0.01, -0.02, 0.03])
        self.assertTrue(data["streams"]["angular_velocity"]["fresh"])
        self.assertFalse(data["streams"]["linear_acceleration"]["available"])
        self.assertIn("等待加速度计", data["message"])
        json.dumps(data, allow_nan=False)

    def test_independent_stream_ages_and_expiry_via_monotonic_clock(self):
        now = [100.0]
        wall = [1700000000.0]
        client = q5_sdk_client.Q5SdkClient()
        with mock.patch("q5_sdk_client.time.monotonic", side_effect=lambda: now[0]), \
                mock.patch("q5_sdk_client.time.time", side_effect=lambda: wall[0]):
            client._on_imu_accel(_make_imu_msg(
                frame_id="camera_accel_optical_frame",
                accel=(0.1, -9.8, 0.2),
            ))
            now[0] = 100.5
            wall[0] = 1700000000.5
            client._on_imu_gyro(_make_imu_msg(
                frame_id="camera_gyro_optical_frame",
                gyro=(0.01, 0.02, 0.03),
            ))
            now[0] = 100.75
            wall[0] = 1700000000.75

            live_snap = client.sensor_snapshot("imu")
            self.assertTrue(live_snap["fresh"])
            self.assertEqual(live_snap["streams"]["linear_acceleration"]["age_ms"], 750)
            self.assertEqual(live_snap["streams"]["angular_velocity"]["age_ms"], 250)
            self.assertEqual(live_snap["age_ms"], 750)
            # Top-level received_at_ms must match the oldest stream that produced age_ms.
            self.assertEqual(live_snap["received_at_ms"], 1700000000000)

            # Advance past IMU_STALE_THRESHOLD_MS for accel while gyro keeps updating.
            delta_s = (q5_sdk_client.IMU_STALE_THRESHOLD_MS / 1000.0) + 0.5
            now[0] = 100.0 + delta_s
            wall[0] = 1700000000.0 + delta_s
            client._on_imu_gyro(_make_imu_msg(
                frame_id="camera_gyro_optical_frame",
                gyro=(0.04, 0.05, 0.06),
            ))

            snap = client.sensor_snapshot("imu")
            data = imu.build(snap)

        self.assertTrue(snap["available"])
        self.assertFalse(snap["fresh"])
        self.assertTrue(snap["stale"])
        self.assertEqual(snap["received_at_ms"], 1700000000000)
        self.assertEqual(data["received_at_ms"], 1700000000000)
        self.assertTrue(data["available"])
        self.assertFalse(data["fresh"])
        self.assertTrue(data["stale"])
        self.assertIsNone(data["frame_id"])
        self.assertFalse(data["streams"]["linear_acceleration"]["fresh"])
        self.assertTrue(data["streams"]["linear_acceleration"]["stale"])
        self.assertIsNone(data["linear_acceleration_m_s2"])
        self.assertTrue(data["streams"]["angular_velocity"]["fresh"])
        self.assertFalse(data["streams"]["angular_velocity"]["stale"])
        self.assertEqual(data["streams"]["angular_velocity"]["age_ms"], 0)
        self.assertEqual(data["angular_velocity_rad_s"], [0.04, 0.05, 0.06])
        self.assertIsNone(data["orientation_xyzw"])
        self.assertIsNone(data["euler_rpy_rad"])
        self.assertIn("linear_acceleration", data["message"])
        json.dumps(data, allow_nan=False)

    def test_empty_and_non_finite_vectors_are_rejected_at_client_source(self):
        client = q5_sdk_client.Q5SdkClient()
        empty = imu.build(client.sensor_snapshot("imu"))
        self.assertFalse(empty["available"])
        self.assertFalse(empty["fresh"])
        self.assertIsNone(empty["linear_acceleration_m_s2"])
        self.assertIsNone(empty["angular_velocity_rad_s"])
        self.assertIsNone(empty["orientation_xyzw"])
        self.assertIsNone(empty["euler_rpy_rad"])
        self.assertIn("未收到相机 IMU 消息", empty["message"])

        client._on_imu_accel(_make_imu_msg(frame_id="camera_accel_optical_frame", accel=(0.0, -9.8, 0.0)))
        client._on_imu_gyro(_make_imu_msg(frame_id="camera_gyro_optical_frame", gyro=(float("nan"), 0.0, 0.0)))
        client._on_imu_gyro(_make_imu_msg(frame_id="camera_gyro_optical_frame", gyro=(0.0, float("inf"), 0.0)))

        snap = client.sensor_snapshot("imu")
        # Client verdict itself must reject non-finite vectors and match imu.build().
        self.assertTrue(snap["available"])
        self.assertFalse(snap["fresh"])
        self.assertFalse(snap["streams"]["angular_velocity"]["available"])
        self.assertFalse(snap["streams"]["angular_velocity"]["fresh"])
        self.assertIsNone(snap["streams"]["angular_velocity"]["value"])

        data = imu.build(snap)
        self.assertEqual(data["available"], snap["available"])
        self.assertEqual(data["fresh"], snap["fresh"])
        self.assertEqual(data["linear_acceleration_m_s2"], [0.0, -9.8, 0.0])
        self.assertIsNone(data["angular_velocity_rad_s"])
        json.dumps(data, allow_nan=False)

        # A valid stream that later emits NaN must immediately stop reporting the old vector as fresh.
        client._on_imu_gyro(_make_imu_msg(frame_id="camera_gyro_optical_frame", gyro=(0.01, 0.02, 0.03)))
        self.assertTrue(client.sensor_snapshot("imu")["fresh"])
        client._on_imu_gyro(_make_imu_msg(frame_id="camera_gyro_optical_frame", gyro=(float("nan"), 0.0, 0.0)))
        after_nan = client.sensor_snapshot("imu")
        self.assertFalse(after_nan["fresh"])
        self.assertFalse(after_nan["streams"]["angular_velocity"]["fresh"])
        self.assertIsNone(after_nan["streams"]["angular_velocity"]["value"])
        after_nan_data = imu.build(after_nan)
        self.assertFalse(after_nan_data["fresh"])
        self.assertIsNone(after_nan_data["angular_velocity_rad_s"])
        json.dumps(after_nan_data, allow_nan=False)

    def test_build_rejects_malformed_or_non_fresh_vectors(self):
        snap = {
            "available": True,
            "fresh": True,
            "stale": False,
            "age_ms": 0,
            "received_at_ms": 1,
            "streams": {
                "linear_acceleration": {
                    "available": True, "fresh": True, "stale": False, "age_ms": 0,
                    "value": {"x": "bad", "y": 1.0, "z": 2.0},
                },
                "angular_velocity": {
                    "available": True, "fresh": False, "stale": True, "age_ms": 9000,
                    "value": {"x": float("nan"), "y": 0.0, "z": 0.0},
                },
            },
        }
        data = imu.build(snap)
        self.assertIsNone(data["linear_acceleration_m_s2"])
        self.assertIsNone(data["angular_velocity_rad_s"])
        json.dumps(data, allow_nan=False)

        snap["streams"]["angular_velocity"].update(
            {"fresh": True, "stale": False, "value": {"x": 1.0, "y": float("inf"), "z": 0.0}})
        data = imu.build(snap)
        self.assertIsNone(data["angular_velocity_rad_s"])
        json.dumps(data, allow_nan=False)

    def test_tick_swallows_publish_errors(self):
        client = q5_sdk_client.Q5SdkClient()
        plugin = imu.make_plugin({}, "q5_host", None, client)

        class _Pub:
            def __init__(self):
                self.sent = []
                self.fail = False

            def publish(self, msg):
                if self.fail:
                    raise RuntimeError("publisher invalidated")
                self.sent.append(msg.data)

        class _Msg:
            data = ""

        pub = _Pub()
        plugin._pub = pub
        with mock.patch.object(imu, "String", create=True, side_effect=lambda: _Msg()), \
                mock.patch("builtins.print") as log:
            plugin._tick()
            self.assertEqual(len(pub.sent), 1)

            # Exceptions from _pub.publish() must not escape the timer callback, and logs are throttled.
            pub.fail = True
            for _ in range(105):
                plugin._tick()
            self.assertEqual(len(pub.sent), 1)
            self.assertEqual(log.call_count, 2)  # logged on errors #1 and #100 only

            # A successful publish resets the failure streak so a later error logs again.
            pub.fail = False
            plugin._tick()
            self.assertEqual(len(pub.sent), 2)

            plugin._client = None  # makes _data() raise inside the timer callback
            plugin._tick()
            self.assertEqual(len(pub.sent), 2)
            self.assertEqual(log.call_count, 3)

    def test_plugin_lifecycle_and_bus_bridge_registration(self):
        client = q5_sdk_client.Q5SdkClient()
        client._on_imu_accel(_make_imu_msg(frame_id="camera_accel_optical_frame", accel=(0.0, -9.8, 0.0)))
        client._on_imu_gyro(_make_imu_msg(frame_id="camera_gyro_optical_frame", gyro=(0.0, 0.0, 0.0)))

        plugin = imu.make_plugin({}, "q5_host", None, client)
        tool = plugin.get_tool()

        self.assertEqual(tool["name"], "imu")
        self.assertEqual(tool["type"], "sensor")
        self.assertEqual(tool["inputSchema"]["properties"]["action"]["enum"], ["info", "start", "stop"])
        self.assertEqual(tool["topic_out"], [{"topic": "/q5_host/q5/imu", "format": "data/json"}])
        self.assertEqual(q5_bus_bridge.select_sensor_tools([tool]), {"imu": ["/q5_host/q5/imu"]})
        self.assertEqual(imu.HZ, q5_bus_bridge.DEFAULT_POLL_HZ)

        # Always-on sensor: start/stop are lifecycle no-ops and keep info live for q5_bus_bridge.
        self.assertEqual(plugin.dispatch("start", {}), {"state": "running"})
        self.assertEqual(plugin.dispatch("stop", {}), {"state": "idle"})
        info = plugin.dispatch("info", {})
        self.assertEqual(info["state"], "running")
        self.assertTrue(info["data"]["fresh"])
        self.assertEqual(info["data"]["linear_acceleration_m_s2"], [0.0, -9.8, 0.0])
        self.assertIsNone(plugin.dispatch("unknown", {}))


if __name__ == "__main__":
    unittest.main()
