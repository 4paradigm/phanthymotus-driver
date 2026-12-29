"""Unit tests for Adam Pro read-only kinematic leg odometry (data/json + state/odom)."""

from __future__ import annotations

import json
from itertools import count
import math
import sys
import types
import unittest
from pathlib import Path
from unittest import mock

REPO_ROOT = Path(__file__).resolve().parents[2]
ADAM_DIR = Path(__file__).resolve().parent
for p in (str(REPO_ROOT), str(ADAM_DIR)):
    if p not in sys.path:
        sys.path.insert(0, p)

from common import odom
import leg_odometry


class LegKinematicsTests(unittest.TestCase):
    def test_zero_pose_legs_are_left_right_symmetric_and_below_pelvis(self):
        zeros = [0.0] * 12
        left = leg_odometry.foot_position_body("left", zeros)
        right = leg_odometry.foot_position_body("right", zeros)
        self.assertAlmostEqual(left[0], right[0], places=5)
        self.assertAlmostEqual(left[1], -right[1], places=5)
        self.assertGreater(left[1], 0.08)
        self.assertAlmostEqual(left[2], right[2], places=5)
        self.assertLess(left[2], -0.75)
        self.assertGreater(left[2], -1.05)

    def test_stationary_pose_produces_flat_json_and_valid_motus_odom(self):
        est = leg_odometry.AdamLegOdometry(rate_hz=10.0)
        q = [0.0] * 12
        quat = (1.0, 0.0, 0.0, 0.0)
        gyro = (0.0, 0.0, 0.0)

        self.assertTrue(est.update(q, quat, gyro, 1.00, 1000))
        flat1, odom1 = est.build_samples(now_s=1.00)
        self.assertIsNone(flat1["linear_vel_m_s_x"])
        self.assertIsNone(odom.axis(odom1, "vx"))
        self.assertAlmostEqual(0.0, odom.axis(odom1, "wz"), places=4)

        self.assertTrue(est.update(q, quat, gyro, 1.02, 1020))
        flat2, odom2 = est.build_samples(now_s=1.02)
        self.assertAlmostEqual(0.0, flat2["linear_vel_m_s_x"], places=4)
        self.assertAlmostEqual(0.0, odom.axis(odom2, "vx"), places=4)
        self.assertAlmostEqual(0.0, odom.axis(odom2, "vy"), places=4)
        self.assertEqual("both", flat2["contact_stance"])
        self.assertEqual("both", odom2["contact"]["stance"])
        self.assertEqual("motus.odom/1", odom2["schema"])
        self.assertEqual("body", odom2["frame"])
        self.assertAlmostEqual(0.0, flat2["pose_m_x"], places=4)
        self.assertAlmostEqual(0.0, flat2["distance_m"], places=4)
        # Flat JSON stream must have scalar values only (for dashboard tile grid like imu).
        for key, value in flat2.items():
            self.assertNotIsInstance(value, (dict, list), f"nested field: {key}")

    def test_swing_foot_is_not_chosen_as_stance_foot(self):
        est = leg_odometry.AdamLegOdometry(rate_hz=10.0)
        quat = (1.0, 0.0, 0.0, 0.0)
        gyro = (0.0, 0.0, 0.0)

        # Left leg stays anchored; right leg swings forward rapidly at near-ground height.
        q0 = [0.0] * 12
        q1 = [0.0] * 12
        q1[6] = -0.20
        est.update(q0, quat, gyro, 1.00, 1000)
        est.update(q1, quat, gyro, 1.05, 1050)
        flat, odom_s = est.build_samples(now_s=1.05)
        self.assertEqual("left", flat["contact_stance"])
        self.assertEqual("left", odom_s["contact"]["stance"])
        self.assertAlmostEqual(0.0, flat["pose_m_x"], places=4)
        self.assertAlmostEqual(0.0, odom.axis(odom_s, "vx"), places=4)

    def test_backward_stance_push_advances_body_forward(self):
        est = leg_odometry.AdamLegOdometry(rate_hz=10.0)
        quat = (1.0, 0.0, 0.0, 0.0)
        gyro = (0.0, 0.0, 0.0)

        q0 = [0.0] * 12
        q1 = [0.0] * 12
        q1[0] = 0.08
        q1[6] = 0.08

        p0 = leg_odometry.foot_position_body("left", q0)
        p1 = leg_odometry.foot_position_body("left", q1)
        expected_dx = p0[0] - p1[0]
        self.assertGreater(abs(expected_dx), 0.02)

        est.update(q0, quat, gyro, 1.00, 1000)
        est.update(q1, quat, gyro, 1.10, 1100)
        flat, odom_s = est.build_samples(now_s=1.10)
        self.assertAlmostEqual(expected_dx, flat["pose_m_x"], places=3)
        self.assertAlmostEqual(expected_dx, odom_s["pose"]["x"], places=3)
        self.assertAlmostEqual(expected_dx / 0.10, odom.axis(odom_s, "vx"), places=2)

    def test_invalid_imu_quaternion_is_rejected_without_spurious_yaw_jump(self):
        est = leg_odometry.AdamLegOdometry(rate_hz=10.0)
        q = [0.0] * 12
        q90 = (math.sqrt(0.5), 0.0, 0.0, math.sqrt(0.5))
        self.assertTrue(est.update(q, q90, (0.0, 0.0, 0.0), 1.00, 1000))
        flat1, _ = est.build_samples(now_s=1.00)
        self.assertAlmostEqual(0.0, flat1["yaw_rad"], places=4)

        self.assertFalse(est.update(q, (0.0, 0.0, 0.0, 0.0), (0.0, 0.0, 0.0), 1.02, 1020))
        self.assertFalse(est.update(q, (5.0, 0.0, 0.0, 0.0), (0.0, 0.0, 0.0), 1.04, 1040))
        self.assertIsNone(est.build_samples(now_s=1.04))

    def test_stale_or_unchanged_stream_stops_publishing_old_pose(self):
        est = leg_odometry.AdamLegOdometry(rate_hz=10.0)
        q = [0.0] * 12
        quat = (1.0, 0.0, 0.0, 0.0)

        self.assertTrue(est.update(q, quat, (0.0, 0.0, 0.0), 1.00, 1000))
        self.assertIsNotNone(est.build_samples(now_s=1.01))
        self.assertIsNone(est.build_samples(now_s=1.10))

        self.assertTrue(est.update(q, quat, (0.0, 0.0, 0.0), 1.20, 1200))
        self.assertIsNone(est.build_samples(now_s=2.00))

    def test_gap_over_max_dt_resets_reference_without_velocity_spike(self):
        est = leg_odometry.AdamLegOdometry(rate_hz=10.0)
        quat = (1.0, 0.0, 0.0, 0.0)
        q0 = [0.0] * 12
        q1 = [0.0] * 12
        q1[0] = 0.05
        q1[6] = 0.05

        est.update(q0, quat, (0.0, 0.0, 0.1), 1.00, 1000)
        est.update(q1, quat, (0.0, 0.0, 0.1), 1.05, 1050)
        flat1, _ = est.build_samples(now_s=1.05)
        self.assertNotEqual(0.0, flat1["pose_m_x"])

        est.update(q0, quat, (0.0, 0.0, 0.0), 3.05, 3050)
        flat2, odom2 = est.build_samples(now_s=3.05)
        self.assertIsNone(flat2["linear_vel_m_s_x"])
        self.assertIsNone(odom.axis(odom2, "vx"))

        bad_q = [float("nan")] + [0.0] * 11
        self.assertFalse(est.update(bad_q, quat, (0.0, 0.0, 0.0), 3.07, 3070))

    def test_slow_walk_at_250hz_accumulates_distance_consistently(self):
        odom_est = leg_odometry.AdamLegOdometry()
        q = [0.0] * 12
        t = 100.0
        odom_est.update(q, (1.0, 0.0, 0.0, 0.0), (0.0, 0.0, 0.0), t, int(t * 1000))
        for i in range(1, 101):
            t += 0.004
            q_step = list(q)
            q_step[0] = 0.0007 * i
            q_step[6] = 0.0007 * i
            odom_est.update(q_step, (1.0, 0.0, 0.0, 0.0), (0.0, 0.0, 0.0), t, int(t * 1000))
        flat, odom_s = odom_est.build_samples(now_s=t)
        straight = math.hypot(flat["pose_m_x"], flat["pose_m_y"])
        self.assertGreater(straight, 0.02)
        self.assertGreaterEqual(flat["distance_m"] + leg_odometry.DISTANCE_DEADBAND_M, straight)
        self.assertEqual(flat["distance_m"], odom_s["vendor"]["distance_m"])

    def test_stationary_submillimeter_jitter_does_not_accumulate_distance(self):
        est = leg_odometry.AdamLegOdometry(rate_hz=10.0)
        quat = (1.0, 0.0, 0.0, 0.0)
        gyro = (0.0, 0.0, 0.0)
        for i in range(50):
            q = [0.0002 if i % 2 == 0 else -0.0002] * 12
            est.update(q, quat, gyro, 1.0 + i * 0.004, 1000 + i * 4)
        flat, odom_s = est.build_samples(now_s=1.25)
        self.assertEqual(0.0, flat["distance_m"])
        self.assertEqual(0.0, odom_s["vendor"]["distance_m"])

    def test_odom_interface_passes_common_odom_validation(self):
        iface = leg_odometry.odom_interface(10.0)
        parsed = odom.parse_interface(iface)
        self.assertTrue(parsed.usable_for_control)
        self.assertEqual(10.0, parsed.rate_hz)
        self.assertEqual("unbounded", parsed.pose_drift)
        self.assertEqual({"stamp_source": "received"}, parsed.timing)

    def test_state_plugin_publishes_dual_streams_and_gates_integration_when_stopped(self):
        import device

        class _DummyPub:
            def __init__(self):
                self.messages = []

            def publish(self, msg):
                self.messages.append(msg)

        class _DummyExecutor:
            def add_node(self, node):
                pass

            def remove_node(self, node):
                pass

        class _DummyString:
            def __init__(self):
                self.data = ""

        ticks = count(1)

        def _make_state(hip_pitch: float = 0.0, wz: float = 0.0):
            motors = [types.SimpleNamespace(q=0.0) for _ in range(31)]
            motors[0].q = hip_pitch
            motors[6].q = hip_pitch
            return types.SimpleNamespace(
                tick=next(ticks),
                motor_state=motors,
                imu_state=types.SimpleNamespace(
                    quaternion=[1.0, 0.0, 0.0, 0.0],
                    gyroscope=[0.0, 0.0, wz],
                ),
            )

        with (
            mock.patch.object(device.Node, "__init__", lambda self, *a, **kw: None),
            mock.patch.object(device._StatePublisherNode, "create_publisher", lambda self, mt, topic, qos: _DummyPub(), create=True),
            mock.patch.object(device._StatePublisherNode, "create_timer", lambda self, interval, cb: (interval, cb), create=True),
            mock.patch.object(device._StatePublisherNode, "destroy_node", lambda self: None, create=True),
            mock.patch.object(device, "_reliable_qos", return_value=None),
            mock.patch.object(device, "String", _DummyString),
        ):
            plugin = device.StatePlugin(
                {"publish_rate_hz": 50},
                "adam",
                _DummyExecutor(),
                variant="pro",
                leg_odometry_config={"enabled": True, "publish_rate_hz": 10},
            )
            tools = {t["name"]: t for t in plugin.get_tools()}
            self.assertIn("leg_odometry", tools)
            expected_topics = [
                {"topic": "/adam/state/leg_odometry", "format": "data/json"},
                {"topic": "/adam/state/odom", "format": "state/odom"},
            ]
            self.assertEqual(expected_topics, tools["leg_odometry"]["topic_out"])
            # Pure read-only data stream card like imu: no reset or custom action schema
            self.assertEqual({"type": "object", "properties": {}}, tools["leg_odometry"]["inputSchema"])

            plugin.start()
            self.assertTrue(plugin._running)
            self.assertTrue(plugin._node._active)

            # Establish initial baseline while running
            plugin._node.update_state(_make_state(0.0, wz=0.2))
            plugin._node._publish_leg_odom()
            pub_json = plugin._node._pub_leg_odom_json
            pub_odom = plugin._node._pub_leg_odom
            self.assertEqual(1, len(pub_json.messages))
            self.assertEqual(1, len(pub_odom.messages))
            first_json = json.loads(pub_json.messages[0].data)
            first_odom = json.loads(pub_odom.messages[0].data)
            self.assertAlmostEqual(0.2, first_json["angular_vel_rad_s_z"], places=4)
            self.assertEqual("motus.odom/1", first_odom["schema"])
            self.assertAlmostEqual(0.2, odom.axis(first_odom, "wz"), places=4)

            # Without fresh update, next publish tick emits nothing
            plugin._node._publish_leg_odom()
            self.assertEqual(1, len(pub_json.messages))
            self.assertEqual(1, len(pub_odom.messages))

            # Stopping leg_odometry must NOT stop shared StatePlugin sensors
            stop_res = plugin.dispatch("stop", {"_tool_name": "leg_odometry"})
            self.assertEqual("idle", stop_res["state"])
            self.assertTrue(plugin._running)
            self.assertTrue(plugin._node._active)
            self.assertFalse(plugin._node._leg_odom_active)

            # Feed significant movement while stopped (well within MAX_DT_S)
            plugin._node.update_state(_make_state(0.15, wz=1.5))
            plugin._node.update_state(_make_state(0.30, wz=1.5))
            plugin._node._publish_leg_odom()
            self.assertEqual(1, len(pub_json.messages))
            self.assertEqual(1, len(pub_odom.messages))

            # Restart leg_odometry and verify odom_interface + zero leaked movement
            start_res = plugin.dispatch("start", {"_tool_name": "leg_odometry"})
            self.assertEqual("running", start_res["state"])
            self.assertEqual(expected_topics, start_res["topic_out"])
            parsed_start_iface = odom.parse_interface(start_res["odom_interface"])
            self.assertTrue(parsed_start_iface.usable_for_control)

            plugin._node.update_state(_make_state(0.30, wz=0.0))
            plugin._node._publish_leg_odom()
            self.assertEqual(2, len(pub_json.messages))
            self.assertEqual(2, len(pub_odom.messages))
            resumed_json = json.loads(pub_json.messages[1].data)
            resumed_odom = json.loads(pub_odom.messages[1].data)
            self.assertEqual(0.0, resumed_json["pose_m_x"])
            self.assertEqual(0.0, resumed_json["pose_m_y"])
            self.assertEqual(0.0, resumed_json["distance_m"])
            self.assertIsNone(resumed_json["linear_vel_m_s_x"])
            self.assertIsNone(odom.axis(resumed_odom, "vx"))
            self.assertAlmostEqual(0.0, odom.axis(resumed_odom, "wz"), places=4)

            info_res = plugin.dispatch("info", {"_tool_name": "leg_odometry"})
            self.assertEqual("running", info_res["state"])
            self.assertEqual(expected_topics, info_res["topic_out"])
            odom.parse_interface(info_res["odom_interface"])
            plugin.stop()


if __name__ == "__main__":
    unittest.main()
