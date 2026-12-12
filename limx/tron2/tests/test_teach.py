"""Offline tests for TRON2 teach card (Dobot CRA contract + TRON2 16-axis/gripper runtime)."""

from __future__ import annotations

import asyncio
import json
import math
import os
import tempfile
import time
import unittest
from contextlib import contextmanager
from pathlib import Path
from unittest.mock import AsyncMock, patch

import teaching
from device import Adapter
from main import load_settings
from skeleton import JOINT_NAMES
from state import configuration
from teach_store import (
    TrajectoryStore,
    atomic_json,
    check_grippers,
    check_joints,
    resample_raw_samples,
)
from teaching import TeachPlugin
from vendor import MoveError


def base_q() -> list[float]:
    return [0.0] * 14 + [0.05, -0.05]


def make_settings(data_dir: str, enabled: list[str] | None = None) -> dict:
    return {
        'serial': 'DACH_TRON2_TEST',
        'url': 'ws://127.0.0.1:5000',
        'poll_interval_seconds': 0.5,
        'response_timeout_seconds': 2,
        'stale_after_seconds': 5,
        'enabled_cards': list(enabled) if enabled is not None else [
            'joints', 'battery', 'arm_control', 'pose', 'move_head',
            'gripper', 'loco_servo_arm', 'teach',
        ],
        'home_file': '/tmp/tron2-teach-test-home.json',
        'loco_servo_arm': {'enabled': True, 'expected_hz': 30, 'dry_run': False},
        'teach': {
            'enabled': True,
            'data_dir': data_dir,
            'max_recording_s': 20,
            'sample_ms': 20,
            'poll_interval_seconds': 0.01,
            'max_gap_ms': 500,
            'drag_start_timeout_s': 1.0,
            'drag_exit_timeout_s': 1.0,
        },
        'camera_urls': {},
    }


class FakeWS:
    def __init__(self):
        self.closed = False


class FakeReader:
    """In-memory mock of RobotReader supporting DACH 16-joint feedback, ServoJ, and grippers."""

    def __init__(self, *, serial: str = 'DACH_TRON2_TEST', mode: str = 'upper_limb'):
        self.serial = serial
        self.configuration = configuration(serial) if mode == 'upper_limb' else {'state': 'identified', 'mode': mode}
        self.connected = True
        self.ws = FakeWS()
        self.move_pending = None
        self.head_pending = None
        self.gripper_pending = {}
        self._pose_servo = None
        self.last_error = None
        self.last_round_trip = 0.005
        self.info_at = time.monotonic()
        self.joints_at = time.monotonic()
        self.settings = {'poll_interval_seconds': 0.5, 'response_timeout_seconds': 2, 'stale_after_seconds': 5}

        self.q = base_q()
        self.dq = [0.0] * 16
        self.stamp = 100.0
        self.age = 0.005
        self.frozen = False
        self.robot_status_available = True
        self.status_data = {
            'working_mode': 'developer_mode',
            'working_mode_valid': True,
            'collision_enable': True,
            'collision_enable_valid': True,
            'compliant_enable': False,
            'compliant_enable_valid': True,
            'motor': 'OK',
        }
        self.left_opening = 10
        self.right_opening = 20
        self.teach_leases = 0
        self.servo_sent: list[list[float]] = []
        self.gripper_sent: list[tuple[float, float]] = []
        self.servo_follow = True
        self.servo_error: Exception | None = None

    def advance_q(self, q: list[float], *, dq: list[float] | None = None) -> None:
        self.q = list(q)
        if dq is not None:
            self.dq = list(dq)
        self.stamp += 0.02
        self.joints_at = time.monotonic()

    def sample(self, name: str) -> dict:
        if name == 'robot_status':
            return {
                'accid': self.serial,
                'available': self.connected and self.robot_status_available,
                'connected': self.connected,
                'sample_status': 'recently_received' if self.connected else 'disconnected',
                'received_at': time.time(),
                'reception_age_seconds': self.age,
                'data': dict(self.status_data) if (self.connected and self.robot_status_available) else None,
            }
        if name == 'battery_state':
            return {
                'accid': self.serial, 'available': self.connected, 'connected': self.connected,
                'sample_status': 'recently_received', 'received_at': time.time(),
                'reception_age_seconds': self.age, 'data': {'percentage': 80},
            }
        if not self.frozen:
            self.stamp += 0.01
        return {
            'accid': self.serial,
            'available': self.connected and self.age <= 5.0,
            'connected': self.connected,
            'sample_status': 'recently_received' if self.connected else 'disconnected',
            'received_at': time.time(),
            'reception_age_seconds': self.age,
            'measurement_time_verified': False,
            'data': {
                'q': list(self.q),
                'dq': list(self.dq),
                'tau': [0.0] * 16,
                'names': list(JOINT_NAMES),
                'robot_timestamp': self.stamp,
            } if self.connected else None,
        }

    @contextmanager
    def pose_feedback(self):
        self.teach_leases += 1
        try:
            yield
        finally:
            self.teach_leases -= 1

    @contextmanager
    def teach_feedback(self, interval_seconds=0.05):
        _ = interval_seconds
        self.teach_leases += 1
        try:
            yield
        finally:
            self.teach_leases -= 1

    @contextmanager
    def pose_servo(self, job):
        if self._pose_servo is not None or self.move_pending or self.head_pending:
            raise MoveError('Another motion transport is active', False)
        token = {'job': job, 'ws': self.ws, 'serial': self.serial, 'error': None}
        self._pose_servo = token
        try:
            yield token
        finally:
            if self._pose_servo is token:
                self._pose_servo = None

    async def send_arm_servoj(self, q: list[float], token: dict) -> None:
        if token is not self._pose_servo or token.get('error'):
            raise MoveError((token or {}).get('error') or 'ServoJ owner changed', False, 'trajectory_vendor_fault')
        check_joints(q)
        if self.servo_error is not None:
            raise self.servo_error
        self.servo_sent.append(list(q))
        if self.servo_follow:
            self.q = list(q)
            self.stamp += 0.01

    async def send_arm_grippers(self, openings: tuple[float, float], token: dict) -> dict:
        if token is not self._pose_servo or token.get('error'):
            raise MoveError('Gripper stream owner changed', False)
        check_grippers(list(openings))
        self.gripper_sent.append((float(openings[0]), float(openings[1])))
        self.left_opening = int(openings[0] * 100)
        self.right_opening = int(openings[1] * 100)
        return {'result': 'success'}

    async def read_gripper(self) -> dict:
        return {
            'result': 'success',
            'timestamp': int(time.time() * 1000),
            'left_opening': self.left_opening,
            'left_speed': 0,
            'left_force': 0,
            'right_opening': self.right_opening,
            'right_speed': 0,
            'right_force': 0,
        }


class FakeDragController:
    def __init__(self, reader: FakeReader):
        self.reader = reader
        self.enter_calls = 0
        self.exit_calls = 0

    async def enter_drag(self) -> None:
        self.enter_calls += 1
        self.reader.status_data['compliant_enable'] = True

    async def exit_drag(self) -> None:
        self.exit_calls += 1
        self.reader.status_data['compliant_enable'] = False


class StoreTests(unittest.TestCase):
    def setUp(self):
        self.tmp = tempfile.TemporaryDirectory()
        self.store = TrajectoryStore(Path(self.tmp.name) / 'teach-data')

    def tearDown(self):
        self.tmp.cleanup()

    def test_store_normalization_atomic_uniqueness_and_recovery(self):
        # NFC normalization and safe SHA-256 hashed directories (no path traversal)
        rec = self.store.create('  ../货架 巡检_01  ', robot_serial='DACH_1', sample_ms=20)
        self.assertEqual(rec['name'], '../货架 巡检_01')
        self.assertTrue(self.store.exists('../货架 巡检_01'))
        with self.assertRaisesRegex(ValueError, 'already exists'):
            self.store.create('../货架 巡检_01', robot_serial='DACH_1', sample_ms=20)
        for bad in ('', '   ', 'a' * 81, 'bad\nname', 123, None):
            with self.assertRaises(ValueError):
                self.store.normalize(bad)

        # Restart recovery marks orphaned 'recording' takes as 'incomplete'
        restarted = TrajectoryStore(Path(self.tmp.name) / 'teach-data')
        restarted.recover()
        loaded = restarted.load('../货架 巡检_01')
        self.assertEqual(loaded['state'], 'incomplete')
        self.assertEqual(loaded['end_reason'], 'interrupted')
        self.assertIn('restarted', loaded['reason'])

    def test_checksum_tamper_and_joint_limit_rejection(self):
        rec = self.store.create('wave_take', robot_serial='DACH_1', sample_ms=20)
        q0 = base_q()
        q1 = list(q0)
        q1[0] += 0.2
        raw = [
            {'time_ms': 0.0, 'joints_rad': q0, 'grippers': [0.1, 0.2]},
            {'time_ms': 40.0, 'joints_rad': q1, 'grippers': [0.5, 0.6]},
        ]
        pts = resample_raw_samples(raw, sample_ms=20)
        self.assertEqual(len(pts), 3)
        self.assertAlmostEqual(pts[1]['joints_rad'][0], 0.1, places=5)
        rec['state'] = 'recorded'
        rec['end_reason'] = 'stop_trajectory'
        self.store.save_samples(rec, pts, sample_ms=20)

        # Valid playback loads cleanly; mismatched serial rejected
        self.store.playback('wave_take', robot_serial='DACH_1')
        with self.assertRaisesRegex(ValueError, 'different TRON2'):
            self.store.playback('wave_take', robot_serial='DACH_OTHER')

        # Tamper samples.json -> checksum mismatch
        samples_path = self.store._directory('wave_take') / 'samples.json'
        data = json.loads(samples_path.read_text(encoding='utf-8'))
        data['points'][0]['joints_rad'][0] = 0.05
        atomic_json(samples_path, data)
        with self.assertRaisesRegex(ValueError, 'checksum mismatch'):
            self.store.samples('wave_take')

        # Out-of-limit / NaN joint angles rejected
        bad_q = list(q0)
        bad_q[0] = 99.0
        with self.assertRaises(ValueError):
            check_joints(bad_q)
        bad_q[0] = math.nan
        with self.assertRaises(ValueError):
            check_joints(bad_q)

        # Symlink refusal
        link_dir = self.store._directory('symlink_take')
        link_dir.parent.mkdir(parents=True, exist_ok=True)
        os.symlink(self.tmp.name, link_dir)
        with self.assertRaisesRegex(ValueError, 'symlink'):
            self.store.exists('symlink_take')


class TeachRuntimeTests(unittest.IsolatedAsyncioTestCase):
    async def asyncSetUp(self):
        self.tmp = tempfile.TemporaryDirectory()
        self.reader = FakeReader()
        self.settings = make_settings(str(Path(self.tmp.name) / 'teach-data'))
        self.adapter = Adapter(lambda *args: None, self.settings, reader=self.reader)
        self.acp_events: list[tuple[str, str, str, dict]] = []

        async def capture_acp(tool_name, action_id, status, result):
            self.acp_events.append((tool_name, action_id, status, dict(result)))
            return True

        self.adapter._report_completion = AsyncMock(side_effect=capture_acp)
        self.teach: TeachPlugin = self.adapter.teach

        self._patches = [
            patch.object(teaching, 'SERVO_PERIOD_S', 0.005),
            patch.object(teaching, 'SERVO_RAMP_S', 0.04),
            patch.object(teaching, 'STABILITY_SECONDS', 0.02),
            patch.object(teaching, 'DRAG_EXIT_DEBOUNCE_S', 0.015),
            patch.object(teaching, 'GRIPPER_POLL_INTERVAL_S', 0.01),
            patch.object(teaching, 'SERVO_SETTLE_S', 2.0),
        ]
        for p in self._patches:
            p.start()

    async def asyncTearDown(self):
        await self.teach.close()
        for p in reversed(self._patches):
            p.stop()
        self.tmp.cleanup()

    async def wait_acp(self, action_id: str, timeout: float = 3.0) -> tuple[str, dict]:
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            for _, aid, status, result in self.acp_events:
                if aid == action_id:
                    return status, result
            await asyncio.sleep(0.01)
        self.fail(f'Timed out waiting for ACP event {action_id}; got {self.acp_events}')

    async def wait_auto_acp(self, prefix: str, timeout: float = 3.0) -> tuple[str, str, dict]:
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            for _, aid, status, result in self.acp_events:
                if aid.startswith(prefix):
                    return aid, status, result
            await asyncio.sleep(0.01)
        self.fail(f'Timed out waiting for unsolicited ACP {prefix}; got {self.acp_events}')

    def seed_recording(self, name: str = 'demo', *, duration_ms: int = 200,
                       delta: float = 0.2, with_grippers: bool = True) -> dict:
        rec = self.teach.store.create(name, robot_serial=self.reader.serial, sample_ms=20,
                                      include_gripper=with_grippers)
        q_start = base_q()
        steps = duration_ms // 20
        pts = []
        for i in range(steps + 1):
            frac = i / steps
            q = list(q_start)
            q[0] = delta * frac
            q[14] = q_start[14] + 0.05 * frac
            g = [0.1 + 0.7 * frac, 0.2 + 0.5 * frac] if with_grippers else None
            pts.append({'time_ms': i * 20, 'joints_rad': q, 'grippers': g})
        rec['state'] = 'recorded'
        rec['end_reason'] = 'stop_trajectory'
        return self.teach.store.save_samples(rec, pts, sample_ms=20)

    def test_tool_contract_and_disabled_exclusion(self):
        tools = {t['name']: t for t in self.adapter.tools()}
        self.assertIn('teach', tools)
        schema = tools['teach']['inputSchema']
        self.assertTrue(schema['x-is-dangerous'])
        self.assertEqual(schema['x-resource'], ['arm_l', 'arm_r', 'head', 'gripper_l', 'gripper_r'])
        self.assertEqual(schema['x-hooks']['on_interrupt_motion'],
                         {'action': 'stop_motion', 'params': {'confirm_move': True}})
        self.assertEqual(set(schema['x-completion']['actions']), set(teaching.ASYNC_ACTIONS))
        self.assertNotIn('default', schema['properties']['confirm_move'])

        # Disabled teach does not appear in tools()
        disabled = Adapter(lambda *a: None, make_settings(self.tmp.name, enabled=['joints', 'battery']), reader=self.reader)
        self.assertNotIn('teach', {t['name'] for t in disabled.tools()})

    async def test_confirm_move_required_and_sync_info_list(self):
        info = await self.adapter.execute_tool('teach', {'action': 'info'})
        self.assertTrue(info['read_only'])
        self.assertFalse(info['motion_sent'])

        listed = await self.adapter.execute_tool('teach', {'action': 'list_trajectories'})
        self.assertEqual(listed['trajectories'], [])

        for act, extra in [
            ('start_trajectory', {'name': 'a'}),
            ('stop_trajectory', {}),
            ('delete_trajectory', {'name': 'a'}),
            ('play', {'name': 'a'}),
            ('pause', {}),
            ('resume', {}),
            ('stop_motion', {}),
        ]:
            for bad_confirm in (None, False, 'true', 1):
                args = {'action': act, **extra}
                if bad_confirm is not None:
                    args['confirm_move'] = bad_confirm
                with self.assertRaisesRegex(ValueError, 'confirm_move=true'):
                    await self.adapter.execute_tool('teach', args)

    async def test_drag_recording_stop_and_list_and_delete(self):
        self.teach.drag_controller = FakeDragController(self.reader)
        res = await self.adapter.execute_tool('teach', {
            'action': 'start_trajectory', 'name': 'pick_cup', 'confirm_move': True,
        })
        self.assertEqual(res['state'], 'running')
        status, payload = await self.wait_acp(res['action_id'])
        self.assertEqual(status, 'completed')
        self.assertEqual(payload['drag'], 'entered')
        self.assertTrue(self.teach.is_busy())

        # Cannot delete while recording
        with self.assertRaisesRegex(ValueError, 'stop the teaching operation'):
            await self.adapter.execute_tool('teach', {
                'action': 'delete_trajectory', 'name': 'pick_cup', 'confirm_move': True,
            })

        # Simulate operator moving arm + gripper in drag mode
        for step in range(1, 6):
            q = base_q()
            q[0] = 0.04 * step
            self.reader.left_opening = 10 + step * 10
            self.reader.advance_q(q)
            await asyncio.sleep(0.015)

        stop_res = await self.adapter.execute_tool('teach', {'action': 'stop_trajectory', 'confirm_move': True})
        stop_status, stop_payload = await self.wait_acp(stop_res['action_id'])
        self.assertEqual(stop_status, 'completed')
        self.assertEqual(stop_payload['state'], 'recorded')
        self.assertEqual(stop_payload['end_reason'], 'stop_trajectory')
        self.assertGreaterEqual(stop_payload['point_count'], 2)
        self.assertFalse(self.teach.is_busy())
        self.assertEqual(self.reader.teach_leases, 0)

        # Ensure only one terminal ACP report (no duplicate unsolicited callback)
        auto_events = [e for e in self.acp_events if 'recording_' in e[1]]
        self.assertEqual(auto_events, [])

        listed = await self.adapter.execute_tool('teach', {'action': 'list_trajectories'})
        self.assertEqual([t['name'] for t in listed['trajectories']], ['pick_cup'])

        deleted = await self.adapter.execute_tool('teach', {
            'action': 'delete_trajectory', 'name': 'pick_cup', 'confirm_move': True,
        })
        self.assertEqual(deleted['state'], 'deleted')

    async def test_external_drag_exit_auto_saves_and_notifies_acp(self):
        # Manual drag switch (no drag_controller)
        async def operator_drag():
            await asyncio.sleep(0.03)
            self.reader.status_data['compliant_enable'] = True
            for step in range(1, 5):
                q = base_q()
                q[1] = 0.03 * step
                self.reader.advance_q(q)
                await asyncio.sleep(0.015)
            # Operator leaves drag on their own
            self.reader.status_data['compliant_enable'] = False

        op_task = asyncio.create_task(operator_drag())
        start_res = await self.adapter.execute_tool('teach', {
            'action': 'start_trajectory', 'name': 'manual_take', 'confirm_move': True,
        })
        st, _ = await self.wait_acp(start_res['action_id'])
        self.assertEqual(st, 'completed')

        aid, auto_status, auto_payload = await self.wait_auto_acp('tron2_teach_recording_drag_exited_')
        await op_task
        self.assertEqual(auto_status, 'completed')
        self.assertEqual(auto_payload['state'], 'recorded')
        self.assertEqual(auto_payload['end_reason'], 'drag_exited')
        self.assertIn('note', auto_payload)
        self.assertFalse(self.teach.is_busy())

        # Follow-up stop_trajectory returns the already-saved result without error
        follow = await self.adapter.execute_tool('teach', {'action': 'stop_trajectory', 'confirm_move': True})
        f_status, f_payload = await self.wait_acp(follow['action_id'])
        self.assertEqual(f_status, 'completed')
        self.assertEqual(f_payload['end_reason'], 'drag_exited')

    async def test_recording_fault_irrevocably_marks_incomplete(self):
        self.teach.drag_controller = FakeDragController(self.reader)
        start_res = await self.adapter.execute_tool('teach', {
            'action': 'start_trajectory', 'name': 'fault_take', 'confirm_move': True,
        })
        await self.wait_acp(start_res['action_id'])

        q = base_q()
        q[0] = 0.05
        self.reader.advance_q(q)
        await asyncio.sleep(0.02)

        # Trigger motor fault during recording
        self.reader.status_data['motor'] = 'FAULT'
        _, auto_status, auto_payload = await self.wait_auto_acp('tron2_teach_recording_interrupted_')
        self.assertEqual(auto_status, 'error')
        self.assertEqual(auto_payload['state'], 'incomplete')
        self.assertIn('电机', auto_payload['reason'])

        # Calling stop_trajectory afterward must NOT turn incomplete into recorded
        self.reader.status_data['motor'] = 'OK'
        self.reader.status_data['compliant_enable'] = False
        self.teach._blocked_reason = None
        stop_res = await self.adapter.execute_tool('teach', {'action': 'stop_trajectory', 'confirm_move': True})
        stop_st, _ = await self.wait_acp(stop_res['action_id'])
        self.assertEqual(stop_st, 'error')
        self.assertEqual(self.teach.store.load('fault_take')['state'], 'incomplete')

    async def test_zero_sample_failed_recording_discards_name(self):
        self.teach.drag_start_timeout_s = 0.08
        start_res = await self.adapter.execute_tool('teach', {
            'action': 'start_trajectory', 'name': 'never_dragged', 'confirm_move': True,
        })
        st, _ = await self.wait_acp(start_res['action_id'])
        self.assertEqual(st, 'error')
        self.assertFalse(self.teach.store.exists('never_dragged'))

    async def test_play_safety_gates_reject_before_motion(self):
        self.seed_recording('safe_check')

        # 1. collision_enable=False
        self.reader.status_data['collision_enable'] = False
        with self.assertRaisesRegex(MoveError, '安全就绪'):
            await self.adapter.execute_tool('teach', {'action': 'play', 'name': 'safe_check', 'confirm_move': True})
        self.reader.status_data['collision_enable'] = True

        # 2. compliant_enable=True (still in drag)
        self.reader.status_data['compliant_enable'] = True
        with self.assertRaisesRegex(MoveError, '安全就绪'):
            await self.adapter.execute_tool('teach', {'action': 'play', 'name': 'safe_check', 'confirm_move': True})
        self.reader.status_data['compliant_enable'] = False

        # 3. motor != OK
        self.reader.status_data['motor'] = 'ERR'
        with self.assertRaisesRegex(MoveError, '电机状态异常'):
            await self.adapter.execute_tool('teach', {'action': 'play', 'name': 'safe_check', 'confirm_move': True})
        self.reader.status_data['motor'] = 'OK'

        # 4. Wrong configuration (WF instead of DACH)
        self.reader.configuration = {'state': 'identified', 'mode': 'wheel_foot'}
        with self.assertRaisesRegex(MoveError, 'DACH'):
            await self.adapter.execute_tool('teach', {'action': 'play', 'name': 'safe_check', 'confirm_move': True})
        self.reader.configuration = configuration(self.reader.serial)

        self.assertEqual(self.reader.servo_sent, [])

    async def test_bidirectional_mutual_exclusion_with_other_cards(self):
        self.seed_recording('mutex_take')

        # Other card active blocks teach
        self.adapter.motion.active = {'state': 'moving', 'action_id': 'arm_1'}
        with self.assertRaisesRegex(MoveError, '占用上肢'):
            await self.adapter.execute_tool('teach', {'action': 'play', 'name': 'mutex_take', 'confirm_move': True})
        self.adapter.motion.active = None

        # Teach holding ownership (paused_at_start) blocks arm_control, move_head, gripper, and loco_servo_arm
        p_res = await self.adapter.execute_tool('teach', {
            'action': 'play', 'name': 'mutex_take', 'pause_at_start': 'true', 'confirm_move': True,
        })
        st, payload = await self.wait_acp(p_res['action_id'])
        self.assertEqual(st, 'cancelled')
        self.assertEqual(payload['reason'], 'paused_at_start')
        self.assertTrue(self.teach.is_busy())

        with self.assertRaises(MoveError):
            await self.adapter.motion.ensure_available()
        with self.assertRaises(MoveError):
            await self.adapter.head.ensure_available()
        with self.assertRaisesRegex(ValueError, '示教卡正在占用'):
            self.adapter.arm_servo._conflict()
        self.assertFalse(self.adapter.grippers['gripper_left'].info()['can_accept_motion'])

        # Clean release via stop_motion
        s_res = await self.adapter.execute_tool('teach', {'action': 'stop_motion', 'confirm_move': True})
        s_st, _ = await self.wait_acp(s_res['action_id'])
        self.assertEqual(s_st, 'completed')
        self.assertFalse(self.teach.is_busy())

    async def test_play_approach_gripper_sync_and_return_to_start(self):
        self.seed_recording('full_run', duration_ms=120, delta=0.2, with_grippers=True)
        # Start far from recorded start pose -> forces approach transition
        away = base_q()
        away[0] = -0.15
        self.reader.advance_q(away)

        res = await self.adapter.execute_tool('teach', {
            'action': 'play',
            'name': 'full_run',
            'speed': '1x',
            'approach_speed': 'fast',
            'return_to_start': 'true',
            'confirm_move': True,
        })
        st, payload = await self.wait_acp(res['action_id'], timeout=5.0)
        self.assertEqual(st, 'completed', payload)
        self.assertTrue(payload['moved_to_start'])
        self.assertTrue(payload['returned_to_start'])
        self.assertGreater(len(self.reader.servo_sent), 5)
        self.assertGreater(len(self.reader.gripper_sent), 1)
        # Final pose returned to recorded start pose
        self.assertAlmostEqual(self.reader.q[0], 0.0, places=2)
        self.assertFalse(self.teach.is_busy())

    async def test_pause_resume_and_drift_guard(self):
        self.seed_recording('pause_take', duration_ms=800, delta=0.35, with_grippers=False)
        play_res = await self.adapter.execute_tool('teach', {
            'action': 'play', 'name': 'pause_take', 'speed': '0.5x', 'confirm_move': True,
        })
        await asyncio.sleep(0.05)

        pause_res = await self.adapter.execute_tool('teach', {'action': 'pause', 'confirm_move': True})
        p_st, p_payload = await self.wait_acp(pause_res['action_id'])
        play_st, play_payload = await self.wait_acp(play_res['action_id'])
        self.assertEqual(p_st, 'completed', p_payload)
        self.assertEqual(play_st, 'cancelled')
        self.assertEqual(play_payload['reason'], 'paused')
        self.assertTrue(self.teach.is_busy())

        # Manual arm displacement > 1 deg must block resume and retain paused context
        paused_q = list(self.reader.q)
        drifted = list(paused_q)
        drifted[0] += math.radians(5.0)
        self.reader.advance_q(drifted)
        bad_resume = await self.adapter.execute_tool('teach', {'action': 'resume', 'confirm_move': True})
        br_st, br_payload = await self.wait_acp(bad_resume['action_id'])
        self.assertEqual(br_st, 'error')
        self.assertIn('moved away', br_payload['reason'])
        self.assertTrue(self.teach.is_busy())

        # Restore to paused pose -> resume completes the rest of the trajectory
        self.reader.advance_q(paused_q)
        good_resume = await self.adapter.execute_tool('teach', {'action': 'resume', 'confirm_move': True})
        gr_st, gr_payload = await self.wait_acp(good_resume['action_id'], timeout=5.0)
        self.assertEqual(gr_st, 'completed', gr_payload)
        self.assertAlmostEqual(self.reader.q[0], 0.35, places=2)
        self.assertFalse(self.teach.is_busy())

    async def test_tracking_error_aborts_honestly(self):
        self.seed_recording('track_fail', duration_ms=400, delta=0.4, with_grippers=False)
        # Freeze robot arm so actual position diverges > 8 deg beyond the tracking lag window
        self.reader.servo_follow = False

        with patch.object(teaching, 'SERVO_TRACKING_WINDOW_S', 0.03):
            res = await self.adapter.execute_tool('teach', {
                'action': 'play', 'name': 'track_fail', 'speed': '2x', 'confirm_move': True,
            })
            st, payload = await self.wait_acp(res['action_id'], timeout=5.0)
        self.assertEqual(st, 'error')
        self.assertEqual(payload['error_code'], 'teach_tracking')
        self.assertTrue(payload.get('motion_may_continue'))
        self.assertFalse(self.teach.is_busy())

    async def test_disconnect_during_playback_aborts_honestly(self):
        self.seed_recording('disc_take', duration_ms=800, delta=0.3, with_grippers=False)
        play_res = await self.adapter.execute_tool('teach', {
            'action': 'play', 'name': 'disc_take', 'speed': '0.5x', 'confirm_move': True,
        })
        await asyncio.sleep(0.03)
        self.reader.connected = False
        st, payload = await self.wait_acp(play_res['action_id'], timeout=3.0)
        self.assertEqual(st, 'error')
        self.assertEqual(payload['error_code'], 'teach_disconnected')
        self.assertTrue(payload.get('motion_may_continue'))
        self.assertFalse(self.teach.is_busy())

    async def test_rpc_tools_list_and_error_echo(self):
        class FakeRequest:
            def __init__(self, body):
                self._body = body

            async def json(self):
                return self._body

        list_resp = await self.adapter.rpc(FakeRequest({'jsonrpc': '2.0', 'id': 1, 'method': 'tools/list', 'params': {}}))
        list_body = json.loads(list_resp.text)
        names = [t['name'] for t in list_body['result']['tools']]
        self.assertIn('teach', names)

        err_resp = await self.adapter.rpc(FakeRequest({
            'jsonrpc': '2.0', 'id': 2, 'method': 'tools/call',
            'params': {'name': 'teach', 'arguments': {'action': 'play', 'name': 'missing'}},
        }))
        err_body = json.loads(err_resp.text)
        self.assertTrue(err_body['result']['isError'])
        payload = json.loads(err_body['result']['content'][0]['text'])
        self.assertIn('teach', payload)
        self.assertFalse(payload['motion_sent'])

    async def test_disconnect_and_stop_motion_abort_cleanly(self):
        self.seed_recording('stop_take', duration_ms=1000, delta=0.3, with_grippers=False)
        play_res = await self.adapter.execute_tool('teach', {
            'action': 'play', 'name': 'stop_take', 'speed': '0.25x', 'confirm_move': True,
        })
        await asyncio.sleep(0.04)

        stop_res = await self.adapter.execute_tool('teach', {'action': 'stop_motion', 'confirm_move': True})
        s_st, s_payload = await self.wait_acp(stop_res['action_id'])
        play_st, _ = await self.wait_acp(play_res['action_id'])
        self.assertEqual(s_st, 'completed')
        self.assertTrue(s_payload['physical_stop_verified'])
        self.assertEqual(play_st, 'cancelled')
        self.assertFalse(self.teach.is_busy())

    async def test_config_load_settings_recognizes_teach_plugin(self):
        with patch.dict(os.environ, {'TRON2_SERIAL': '', 'TRON2_ROBOT_URL': 'ws://127.0.0.1:5000'}):
            cfg = load_settings()
        self.assertIn('teach', cfg['enabled_cards'])
        self.assertIn('teach', cfg)


if __name__ == '__main__':
    unittest.main()
