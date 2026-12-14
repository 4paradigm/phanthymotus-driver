"""Offline unit tests for TRON2 action_states card + check_tron2_record.py invariant compatibility."""

from __future__ import annotations

import array
import asyncio
import json
import math
from pathlib import Path
import sys
import time
import unittest
import zlib

DRIVER = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(DRIVER.parents[1]))
sys.path.insert(0, str(DRIVER))

import action_states
from action_states import (
    ACTION_STATE_TOPICS,
    EXPECTED_18D,
    GRIPPER_CONVENTION,
    TOPIC_ACTION_EEF,
    TOPIC_ACTION_JOINTS,
    TOPIC_STATE_EEF,
    TOPIC_STATE_JOINTS,
    Tron2ActionStates,
    pack_18d,
    raw_gripper_to_norm,
    reorder_ros_joints_to_16,
)
from arm_servo import CONTROL_JOINT_NAMES
from depth_camera import DEPTH_BYTES, validate_depth_zlib
from device import Adapter


LEGACY_16_NAMES = [
    'abad_L_Joint', 'hip_L_Joint', 'yaw_L_Joint', 'knee_L_Joint',
    'wrist_yaw_L_Joint', 'wrist_pitch_L_Joint', 'wrist_roll_L_Joint',
    'abad_R_Joint', 'hip_R_Joint', 'yaw_R_Joint', 'knee_R_Joint',
    'wrist_yaw_R_Joint', 'wrist_pitch_R_Joint', 'wrist_roll_R_Joint',
    'head_pitch_Joint', 'head_yaw_Joint',
]


def _fake_telemetry(q_offset: float = 0.0, cmd_offset: float = 0.05, left_g_raw: float = 20.0, right_g_raw: float = 80.0):
    now_ns = time.time_ns()
    q_state = [round(0.01 * i + q_offset, 4) for i in range(16)]
    q_cmd = [round(v + cmd_offset, 4) for v in q_state]
    return {
        'bridge_ts_ns': now_ns,
        'joint_states': {
            'recv_ns': now_ns,
            'name': list(LEGACY_16_NAMES),
            'position': q_state,
            'velocity': [0.0] * 16,
            'effort': [0.1] * 16,
        },
        'joint_command': {
            'recv_ns': now_ns,
            'name': list(LEGACY_16_NAMES),
            'position': q_cmd,
        },
        'gripper_state': {
            'recv_ns': now_ns,
            'name': ['left_gripper', 'right_gripper'],
            'position': [left_g_raw, right_g_raw],
        },
        'gripper_command': {
            'recv_ns': now_ns,
            'name': ['left_gripper', 'right_gripper'],
            'position': [left_g_raw, right_g_raw],
        },
        'left_ee_pose': {'recv_ns': now_ns, 'pose': [0.47, 0.37, -0.27, 0.0, 0.0, 0.0, 1.0]},
        'right_ee_pose': {'recv_ns': now_ns, 'pose': [0.47, -0.37, -0.27, 0.0, 0.0, 0.0, 1.0]},
        'left_ee_pose_cmd': {'recv_ns': now_ns, 'pose': [0.48, 0.37, -0.27, 0.0, 0.0, 0.0, 1.0]},
        'right_ee_pose_cmd': {'recv_ns': now_ns, 'pose': [0.47, -0.37, -0.27, 0.0, 0.0, 0.0, 1.0]},
    }


class _FakeBridge:
    def __init__(self) -> None:
        self.connected = True
        self.telemetry = _fake_telemetry()
        self.acquired: dict[str, bool] = {}

    def acquire(self, cid: str, *, need_stream: bool = False) -> None:
        self.acquired[cid] = need_stream

    def release(self, cid: str) -> None:
        self.acquired.pop(cid, None)

    def get_latest_telemetry(self, *, max_age_s: float = 2.0):
        return self.telemetry

    def close(self) -> None:
        pass


class _FakeEef:
    def __init__(self) -> None:
        self.snap = {
            'motion_active': False,
            'phase': 'idle',
            'target_poses': {},
            'target_openings': {},
        }

    def runtime_snapshot(self):
        return dict(self.snap)


class ActionStatesTests(unittest.TestCase):
    def test_expected_18d_matches_arm_servo_control_joint_names_exactly(self):
        self.assertEqual(EXPECTED_18D, CONTROL_JOINT_NAMES)
        self.assertEqual(len(EXPECTED_18D), 18)
        self.assertEqual(EXPECTED_18D[7], 'left_gripper')
        self.assertEqual(EXPECTED_18D[15], 'right_gripper')

    def test_gripper_convention_is_opening_0_closed_1_open_never_inverted(self):
        self.assertEqual(GRIPPER_CONVENTION, 'opening_0_closed_1_open')
        self.assertAlmostEqual(raw_gripper_to_norm(0.0), 0.0, places=6)
        self.assertAlmostEqual(raw_gripper_to_norm(50.0), 0.5, places=6)
        self.assertAlmostEqual(raw_gripper_to_norm(100.0), 1.0, places=6)
        # Reordering shuffled legacy names preserves exact 16-axis SDK index.
        shuffled_names = list(reversed(LEGACY_16_NAMES))
        shuffled_vals = [float(15 - i) for i in range(16)]
        q16 = reorder_ros_joints_to_16(shuffled_names, shuffled_vals)
        self.assertEqual(q16, [float(i) for i in range(16)])
        v18 = pack_18d(q16, 0.25, 0.75)
        self.assertEqual(len(v18), 18)
        self.assertEqual(v18[7], 0.25)
        self.assertEqual(v18[15], 0.75)

    def test_paired_4_topic_publish_and_eef_runtime_phase_linking(self):
        bridge = _FakeBridge()
        eef_fake = _FakeEef()
        published: list[tuple[str, dict]] = []
        card = Tron2ActionStates(lambda t, d: published.append((t, d)), bridge, eef_controller=eef_fake)

        # Idle frame MUST still be published (never drop idle frames).
        sample_idle = card.tick()
        self.assertIsNotNone(sample_idle)
        self.assertEqual([t for t, _ in published], [
            TOPIC_STATE_JOINTS, TOPIC_ACTION_JOINTS, TOPIC_STATE_EEF, TOPIC_ACTION_EEF,
        ])
        sj, aj, se, ae = (d for _, d in published)
        self.assertEqual(sj['schema'], 'motus.control/1')
        self.assertEqual(sj['dof'], 18)
        self.assertEqual(sj['joint_names'], list(EXPECTED_18D))
        self.assertEqual(sj['gripper_convention'], 'opening_0_closed_1_open')
        self.assertFalse(sj['motion_active'])
        self.assertEqual(sj['phase'], 'idle')
        self.assertAlmostEqual(sj['values'][7], 0.20, places=4)
        self.assertAlmostEqual(sj['values'][15], 0.80, places=4)

        self.assertEqual(aj['schema'], 'motus.control/1')
        self.assertEqual(aj['names'], list(EXPECTED_18D))
        self.assertEqual(aj['seq'], 1)
        self.assertFalse(aj['motion_active'])
        self.assertEqual(se['schema'], 'motus.eef/1')
        self.assertEqual(se['frame'], 'base_Link')
        self.assertEqual(se['left']['tcp_frame'], 'MoveP_left_TCP')
        self.assertEqual(se['right']['tcp_frame'], 'MoveP_right_TCP')
        self.assertEqual(ae['schema'], 'motus.eef/1')

        # Active RUA moving phase overrides authoritative targets and marks motion_active=True.
        published.clear()
        eef_fake.snap = {
            'motion_active': True,
            'phase': 'moving',
            'target_poses': {'right': [0.55, -0.30, -0.20, 0.0, 0.0, 0.0, 1.0]},
            'target_openings': {'right': 0.95},
        }
        card.tick()
        sj2, aj2, se2, ae2 = (d for _, d in published)
        self.assertTrue(sj2['motion_active'])
        self.assertEqual(sj2['phase'], 'moving')
        self.assertTrue(aj2['motion_active'])
        self.assertEqual(aj2['action_source'], 'tron2_rua_movep_ik')
        self.assertAlmostEqual(aj2['values'][15], 0.95, places=4)
        self.assertEqual(ae2['action_source'], 'tron2_rua_eef')
        self.assertAlmostEqual(ae2['right']['pose'][0], 0.55, places=4)
        self.assertAlmostEqual(ae2['right']['gripper'], 0.95, places=4)

        # I6 regression: fresh joint_command + gripper-only RUA override must NOT be mislabeled as movep_ik.
        published.clear()
        eef_fake.snap = {
            'motion_active': True,
            'phase': 'moving',
            'target_poses': {},
            'target_openings': {'right': 0.95},
        }
        card.tick()
        _, aj3, _, ae3 = (d for _, d in published)
        self.assertEqual(aj3['action_source'], 'tron2_ros2_joint_command+rua_gripper')
        self.assertEqual(ae3['action_source'], 'tron2_ros2_ee_pose_cmd+rua_gripper')

    def test_daemon_thread_default_15hz_and_repeated_start_no_deadlock(self):
        bridge = _FakeBridge()
        published = []
        card = Tron2ActionStates(lambda t, d: published.append((t, d)), bridge)
        self.assertEqual(card._publish_hz, 15.0)
        info1 = card.start()
        # B1 regression: repeated start() must NEVER deadlock on non-reentrant lock.
        info2 = card.start()
        self.assertEqual(info1['state'], 'running')
        self.assertEqual(info2['state'], 'running')
        self.assertIn('action_states', bridge.acquired)
        self.assertFalse(bridge.acquired['action_states'])  # telemetry-only lease
        time.sleep(0.22)
        stopped = card.stop()
        self.assertEqual(stopped['state'], 'idle')
        self.assertNotIn('action_states', bridge.acquired)
        self.assertGreaterEqual(len(published), 8)  # >= 2 full 4-topic ticks at 15 Hz
        self.assertEqual(len(published) % 4, 0)

    def test_per_key_staleness_and_missing_gripper_drop_tick(self):
        # B3 regression: stale recv_ns on any required key drops the entire tick.
        for stale_key in ('joint_states', 'gripper_state', 'left_ee_pose', 'right_ee_pose'):
            bridge = _FakeBridge()
            tel = _fake_telemetry()
            tel[stale_key]['recv_ns'] = time.time_ns() - 5_000_000_000  # 5s stale
            bridge.telemetry = tel
            card = Tron2ActionStates(lambda *a: None, bridge)
            self.assertIsNone(card.build_sample(), f'expected drop when {stale_key} is stale')

        # B3 regression: bridge clock +4s ahead of local wall clock; a key 4s older than
        # bridge_ts_ns (even if equal to local wall clock!) MUST still be rejected as stale.
        bridge = _FakeBridge()
        tel = _fake_telemetry()
        local_ns = time.time_ns()
        bridge_ahead_ns = local_ns + 4_000_000_000  # bridge clock is +4s ahead of local
        tel['bridge_ts_ns'] = bridge_ahead_ns
        for k in ('joint_states', 'gripper_state', 'left_ee_pose', 'right_ee_pose'):
            tel[k]['recv_ns'] = bridge_ahead_ns - 50_000_000  # fresh on bridge clock
        tel['right_ee_pose']['recv_ns'] = local_ns  # 4s stale on bridge clock!
        bridge.telemetry = tel
        card = Tron2ActionStates(lambda *a: None, bridge)
        self.assertIsNone(card.build_sample())

        # B3: obs_stamp_ms preserves oldest required recv_ns (never overwritten with wall time).
        bridge = _FakeBridge()
        tel = _fake_telemetry()
        older_ns = tel['bridge_ts_ns'] - 400_000_000  # 400ms ago on bridge clock (still fresh)
        tel['left_ee_pose']['recv_ns'] = older_ns
        bridge.telemetry = tel
        card = Tron2ActionStates(lambda *a: None, bridge)
        sj, aj, se, ae = card.build_sample()
        self.assertEqual(sj['stamp_ms'], older_ns // 1_000_000)
        self.assertEqual(aj['obs_stamp_ms'], older_ns // 1_000_000)

        # I6 regression: missing/invalid gripper_state drops tick (never defaults to 0.0 closed).
        bridge = _FakeBridge()
        tel = _fake_telemetry()
        tel['gripper_state']['position'] = []
        bridge.telemetry = tel
        card = Tron2ActionStates(lambda *a: None, bridge)
        self.assertIsNone(card.build_sample())

        # I6: accurate action_source when joint_command is stale/missing but RUA overrides gripper.
        bridge = _FakeBridge()
        tel = _fake_telemetry()
        tel['joint_command'] = None
        bridge.telemetry = tel
        eef_fake = _FakeEef()
        eef_fake.snap = {'motion_active': True, 'phase': 'moving', 'target_poses': {}, 'target_openings': {'right': 0.5}}
        card = Tron2ActionStates(lambda *a: None, bridge, eef_controller=eef_fake)
        _, aj, _, ae = card.build_sample()
        self.assertEqual(aj['action_source'], 'tron2_ros2_state_hold+rua_gripper')
        self.assertEqual(ae['action_source'], 'tron2_ros2_ee_pose_cmd+rua_gripper')

    def test_concurrent_async_stop_and_start_serialized_preserves_new_lease(self):
        """I5 regression: concurrent call_async('stop') + call_async('start') never releases new lease."""
        bridge = _FakeBridge()
        card = Tron2ActionStates(lambda *a: None, bridge)

        async def _run():
            await card.call_async('start')
            self.assertIn('action_states', bridge.acquired)
            stop_task = asyncio.create_task(card.call_async('stop'))
            start_task = asyncio.create_task(card.call_async('start'))
            await asyncio.gather(stop_task, start_task)
            self.assertEqual(card.info()['state'], 'running')
            self.assertIn('action_states', bridge.acquired)
            await card.call_async('stop')
            self.assertEqual(card.info()['state'], 'idle')
            self.assertNotIn('action_states', bridge.acquired)

        asyncio.run(_run())

    def test_check_tron2_record_invariants_compatibility(self):
        """Verify all 10 topics, formats, 18D schema, and 614,400B depth satisfy check_tron2_record.py."""
        settings = {
            'enabled_cards': [
                'camera', 'camera_left', 'camera_right',
                'camera_depth', 'camera_left_depth', 'camera_right_depth',
                'action_states',
            ],
            'url': 'ws://127.0.0.1:5000',
            'serial': '',
            'poll_interval_seconds': 0.5,
            'response_timeout_seconds': 5,
            'stale_after_seconds': 5,
            'bridge': {'host': '127.0.0.1', 'port': 19400, 'enabled': False},
        }
        adapter = Adapter(lambda *a: None, settings)
        all_topics = {}
        for t in adapter.tools():
            for out in t.get('topic_out', []):
                all_topics[out['topic']] = out['format']

        expected_10 = {
            '/limx_tron2/camera': 'image/jpeg',
            '/limx_tron2/camera_left': 'image/jpeg',
            '/limx_tron2/camera_right': 'image/jpeg',
            '/limx_tron2/camera_depth': 'image/depth-zlib',
            '/limx_tron2/camera_left_depth': 'image/depth-zlib',
            '/limx_tron2/camera_right_depth': 'image/depth-zlib',
            '/limx_tron2/action_states/state/joints': 'state/joint',
            '/limx_tron2/action_states/action/joints': 'control/joint',
            '/limx_tron2/action_states/state/eef': 'state/eef',
            '/limx_tron2/action_states/action/eef': 'control/eef_pose',
        }
        self.assertEqual(all_topics, expected_10)

        # Verify JSON serialization (allow_nan=False) & depth payload invariants.
        bridge = _FakeBridge()
        card = Tron2ActionStates(lambda *a: None, bridge)
        sj, aj, se, ae = card.build_sample()
        for doc in (sj, aj, se, ae):
            encoded = json.dumps(doc, allow_nan=False)
            parsed = json.loads(encoded)
            self.assertEqual(parsed['gripper_convention'], 'opening_0_closed_1_open')
        for jdoc in (sj, aj):
            self.assertEqual(jdoc['joint_names'], list(EXPECTED_18D))
            self.assertEqual(jdoc['dof'], 18)
            self.assertEqual(len(jdoc['values']), 18)
            self.assertTrue(all(isinstance(v, (int, float)) and math.isfinite(v) for v in jdoc['values']))
        arr = array.array('H', [1000] * (640 * 480))
        if sys.byteorder != 'little':
            arr.byteswap()
        z = zlib.compress(arr.tobytes(), level=1)
        self.assertTrue(validate_depth_zlib(z))
        self.assertEqual(len(zlib.decompress(z)), DEPTH_BYTES)


if __name__ == '__main__':
    unittest.main()
