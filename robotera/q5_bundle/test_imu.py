"""Tests for the Q5 IMU card."""

from __future__ import annotations

import math
import unittest

import imu


FULL = {
    "available": True,
    "fresh": True,
    "stale": False,
    "age_ms": 12,
    "received_at_ms": 1700000000000,
    "message_timestamp_ms": 1699999999990,
    "linear_acceleration": {"x": 0.0, "y": 0.0, "z": 9.81},
    "angular_velocity": {"x": 0.0, "y": 0.0, "z": 0.5},
}


class _Client:
    def __init__(self, snap):
        self._snap = snap
        self.asked = []

    def sensor_snapshot(self, name):
        self.asked.append(name)
        return dict(self._snap)


class Q5ImuBuildTests(unittest.TestCase):
    def test_full_snapshot_reports_both_vectors_and_norms(self):
        data = imu.build(dict(FULL))
        self.assertTrue(data["available"])
        self.assertTrue(data["fresh"])
        self.assertEqual(data["linear_acceleration"], {"x": 0.0, "y": 0.0, "z": 9.81})
        self.assertEqual(data["angular_velocity"], {"x": 0.0, "y": 0.0, "z": 0.5})
        self.assertAlmostEqual(data["accel_norm_mps2"], 9.81, places=6)
        self.assertAlmostEqual(data["gyro_norm_radps"], 0.5, places=6)
        self.assertNotIn("message", data)

    def test_unavailable_snapshot_says_so_and_invents_nothing(self):
        data = imu.build({"available": False, "fresh": False, "age_ms": None})
        self.assertEqual(data["message"], "未收到 IMU 消息")
        self.assertIsNone(data["linear_acceleration"])
        self.assertIsNone(data["angular_velocity"])
        self.assertIsNone(data["accel_norm_mps2"])

    def test_partial_snapshot_names_the_missing_half(self):
        accel_only = dict(FULL)
        accel_only.pop("angular_velocity")
        data = imu.build(accel_only)
        self.assertIsNone(data["angular_velocity"])
        self.assertEqual(data["message"], "仅收到线加速度，角速度未上报")

        gyro_only = dict(FULL)
        gyro_only.pop("linear_acceleration")
        data = imu.build(gyro_only)
        self.assertIsNone(data["linear_acceleration"])
        self.assertEqual(data["message"], "仅收到角速度，线加速度未上报")

    def test_stale_snapshot_is_flagged(self):
        stale = dict(FULL, fresh=False, stale=True, age_ms=9000)
        data = imu.build(stale)
        self.assertTrue(data["stale"])
        self.assertEqual(data["message"], "IMU 消息已过期")

    def test_non_finite_component_rejects_the_whole_vector(self):
        broken = dict(FULL, linear_acceleration={"x": float("nan"), "y": 0.0, "z": 9.81})
        data = imu.build(broken)
        self.assertIsNone(data["linear_acceleration"])
        self.assertIsNone(data["accel_norm_mps2"])
        # The healthy half must survive a broken sibling.
        self.assertEqual(data["angular_velocity"], {"x": 0.0, "y": 0.0, "z": 0.5})

    def test_vector_with_a_missing_axis_is_not_half_published(self):
        partial = dict(FULL, angular_velocity={"x": 0.1, "z": 0.2})
        data = imu.build(partial)
        self.assertIsNone(data["angular_velocity"])

    def test_magnitude_matches_the_three_four_five_triangle(self):
        snap = dict(FULL, linear_acceleration={"x": 3.0, "y": 4.0, "z": 0.0})
        self.assertAlmostEqual(imu.build(snap)["accel_norm_mps2"], 5.0, places=6)

    def test_source_topics_are_declared(self):
        data = imu.build(dict(FULL))
        self.assertEqual(data["source_topics"], list(imu.SOURCE_TOPICS))


class Q5ImuToolTests(unittest.TestCase):
    def test_tool_declaration_matches_the_sensor_contract(self):
        plugin = imu.make_plugin({}, "q5", None, _Client(FULL))
        tool = plugin.get_tool()
        self.assertEqual(tool["name"], "imu")
        self.assertEqual(tool["type"], "sensor")
        self.assertFalse(tool["multiInstance"])
        self.assertEqual(tool["inputSchema"]["required"], ["action"])
        self.assertEqual(set(tool["inputSchema"]["properties"]["action"]["enum"]),
                         {"info", "start", "stop"})
        self.assertEqual(tool["topic_out"],
                         [{"topic": "/q5/q5/imu", "format": "data/json"}])

    def test_info_returns_the_published_payload(self):
        client = _Client(FULL)
        plugin = imu.make_plugin({}, "q5", None, client)
        result = plugin.dispatch("info", {})
        self.assertEqual(client.asked[-1], "imu")
        self.assertAlmostEqual(result["data"]["accel_norm_mps2"], 9.81, places=6)
        self.assertIn("state", result)

    def test_unknown_action_is_not_claimed(self):
        plugin = imu.make_plugin({}, "q5", None, _Client(FULL))
        self.assertIsNone(plugin.dispatch("move", {}))

    def test_bad_publish_rate_falls_back_to_the_default(self):
        for bad in (0, -5.0, float("nan"), "fast", None):
            plugin = imu.make_plugin({"publish_rate_hz": bad}, "q5", None, _Client(FULL))
            self.assertEqual(plugin._hz, imu.HZ, msg=f"rate={bad!r}")


if __name__ == "__main__":
    unittest.main()
