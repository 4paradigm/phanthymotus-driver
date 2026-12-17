"""Offline tests for the single-card TRON2 driver EEF actuator; no robot or ROS required."""
import asyncio
from contextlib import contextmanager
import json
import math
from pathlib import Path
import sys
import tempfile
import time
import unittest
from unittest.mock import AsyncMock, patch

import aiohttp
from aiohttp import web

DRIVER = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(DRIVER.parents[1]))
sys.path.insert(0, str(DRIVER))

from common.control import rotation
import device
import eef
from eef import (
    EefController,
    FRAME,
    LINEAR_STEP_M,
    ANGULAR_STEP_RAD,
    MAX_GAP_M,
    TIP_FRAMES,
    axes_in_reference,
    canonical_pose,
    parse_vendor_openings,
    parse_vendor_poses,
    rotate,
    tool as eef_tool,
    translate,
    validate_arguments,
)
from gripper import MAX_OPENING, MAX_OPENING_MM
import main as tron2_main
from state import configuration
from vendor import MOVE_P_BOUNDS, MoveError, RobotReader


def _settings(**overrides):
    base = {
        'serial': 'DACH_TRON2A_TEST',
        'url': 'ws://10.192.1.2:5000',
        'poll_interval_seconds': 0.5,
        'response_timeout_seconds': 5,
        'stale_after_seconds': 5,
        'enabled_cards': ['joints', 'eef', 'loco_servo_arm', 'arm_control', 'gripper'],
        'loco_servo_arm': {},
        'home_file': '/tmp/nonexistent-tron2-home.json',
    }
    base.update(overrides)
    return base


class FakeReader:
    """In-memory TRON2 WebSocket reader simulating MoveP and 2fclaw feedback."""

    def __init__(self, left_pose=None, right_pose=None, left_raw=47.0, right_raw=47.0):
        self.settings = _settings()
        self.configuration = configuration('DACH_TRON2A_TEST')
        self.connected = True
        self.serial = 'DACH_TRON2A_TEST'
        self.ws = object()
        self.move_pending = None
        self.head_pending = None
        self.gripper_pending = {}
        self.eef_pending = {}
        self._pose_servo = None
        self.lease_count = 0
        self.last_error = None
        self.last_round_trip = 0.01
        self.info_at = time.monotonic()

        # Public xyzw internal state for test clarity.
        self.poses = {
            'left': canonical_pose(left_pose or [0.40, 0.25, 0.05, 0.0, 0.0, 0.0, 1.0]),
            'right': canonical_pose(right_pose or [0.40, -0.25, 0.05, 0.0, 0.0, 0.0, 1.0]),
        }
        self.openings_raw = {'left': float(left_raw), 'right': float(right_raw)}
        self.movep_calls = []
        self.gripper_calls = []
        self.robot_status = {
            'working_mode': 'developer_mode',
            'working_mode_valid': True,
            'collision_enable': True,
            'collision_enable_valid': True,
            'compliant_enable': False,
            'compliant_enable_valid': True,
            'motor': 'OK',
        }
        # Behavior hooks for fault injection.
        self.block_arm = None
        self.fail_remote_once = False
        self.object_stop_raw = None
        self.drift_peer_on_read = None
        self.on_movep = None

    def sample(self, name):
        if name == 'robot_status':
            return {
                'schema_version': 1, 'accid': self.serial, 'read_only': True,
                'connected': self.connected, 'available': self.connected,
                'sample_status': 'recently_received' if self.connected else 'offline',
                'received_at': time.time(), 'reception_age_seconds': 0.01,
                'measurement_time_verified': False, 'data': dict(self.robot_status),
            }
        return {
            'schema_version': 1, 'accid': self.serial, 'read_only': True,
            'connected': self.connected, 'available': self.connected,
            'sample_status': 'recently_received' if self.connected else 'offline',
            'received_at': time.time(), 'reception_age_seconds': 0.01,
            'measurement_time_verified': False,
            'data': {'q': [0.0] * 16, 'dq': [0.0] * 16, 'tau': [0.0] * 16, 'names': []},
        }

    @contextmanager
    def pose_feedback(self):
        self.lease_count += 1
        try:
            yield
        finally:
            self.lease_count -= 1

    @contextmanager
    def pose_servo(self, job):
        if self._pose_servo is not None:
            raise MoveError('Another motion transport is active', False)
        token = {'job': job, 'ws': self.ws, 'serial': self.serial, 'error': None}
        self._pose_servo = token
        try:
            yield token
        finally:
            if self._pose_servo is token:
                self._pose_servo = None

    async def read_move_pose(self):
        if not self.connected:
            raise MoveError('EEF WebSocket unavailable', False)
        if self.drift_peer_on_read is not None:
            side, offset = self.drift_peer_on_read
            self.poses[side] = [self.poses[side][0] + offset, *self.poses[side][1:]]
        out = {'result': 'success', 'timestamp': int(time.time() * 1000)}
        for side in ('left', 'right'):
            p = self.poses[side]
            out[side + '_position'] = list(p[:3])
            # Vendor wire order is wxyz.
            out[side + '_quat'] = [p[6], p[3], p[4], p[5]]
        return out

    async def send_move_p(self, left, right, duration, token):
        assert token is self._pose_servo
        if self.fail_remote_once:
            self.fail_remote_once = False
            raise MoveError('Vendor rejected EEF request: fail_remote', True, 'movep_remote_rejected')
        self.movep_calls.append((list(left), list(right), duration))
        if self.on_movep:
            await self.on_movep(left, right, duration)
        if self.block_arm != 'left':
            self.poses['left'] = canonical_pose(left)
        if self.block_arm != 'right':
            self.poses['right'] = canonical_pose(right)
        return {'status': 'accepted', 'motion_sent': True, 'arrival_verified': False}

    async def read_gripper(self):
        if not self.connected:
            raise MoveError('机器人未连接，未发送夹爪指令', False)
        return {
            'result': 'success',
            'timestamp': int(time.time() * 1000),
            'left_opening': self.openings_raw['left'],
            'left_speed': 0,
            'left_force': 0,
            'right_opening': self.openings_raw['right'],
            'right_speed': 0,
            'right_force': 0,
        }

    async def send_gripper(self, data):
        self.gripper_calls.append(dict(data))
        for side in ('left', 'right'):
            key = side + '_opening'
            if key in data:
                target_raw = float(data[key])
                if self.object_stop_raw is not None and target_raw < self.object_stop_raw:
                    self.openings_raw[side] = float(self.object_stop_raw)
                else:
                    self.openings_raw[side] = target_raw
        return {'result': 'success'}


def _fast_timing():
    return patch.multiple(
        eef,
        MOVE_TIME_S=0.01,
        POSE_POLL_S=0.005,
        GRIPPER_POLL_S=0.005,
        SETTLED_S=0.015,
        START_GRACE_S=0.04,
        SETTLE_TIMEOUT_S=0.15,
        GRIPPER_SETTLE_TIMEOUT_S=0.15,
        HOLD_TIMEOUT_S=0.06,
        CANCEL_WAIT_S=0.3,
    )


class GeometryAndSchemaTests(unittest.TestCase):
    def test_translate_ray_clips_preserving_direction(self):
        lower, upper = zip(*MOVE_P_BOUNDS['right'])
        start = [0.70, -0.20, 0.0]
        # +0.10 in x hits 0.732 at fraction 0.32; y should advance 0.32 * (-0.10) = -0.032.
        goal, clipped = translate(start, [0.10, -0.10, 0.0], lower, upper)
        self.assertTrue(clipped)
        self.assertAlmostEqual(goal[0], 0.732, places=6)
        self.assertAlmostEqual(goal[1], -0.232, places=6)
        self.assertAlmostEqual(goal[2], 0.0, places=6)

        # Start outside workspace can move back inside.
        goal_in, clipped_in = translate([0.20, -0.20, 0.0], [0.10, 0.0, 0.0], lower, upper)
        self.assertFalse(clipped_in)
        self.assertAlmostEqual(goal_in[0], 0.30, places=6)

        # Both start and goal outside raises.
        with self.assertRaises(ValueError):
            translate([0.20, -0.20, 0.0], [0.01, 0.0, 0.0], lower, upper)

    def test_rotate_and_axes_in_reference(self):
        q0 = [0.0, 0.0, 0.0, 1.0]
        # +90 deg about base Z maps TCP +X -> base +Y and TCP +Y -> base -X.
        q1 = rotate(q0, [0.0, 0.0, math.pi / 2.0])
        axes = axes_in_reference(q1)
        self.assertAlmostEqual(axes['x'][0], 0.0, places=5)
        self.assertAlmostEqual(axes['x'][1], 1.0, places=5)
        self.assertAlmostEqual(axes['y'][0], -1.0, places=5)
        self.assertAlmostEqual(axes['z'][2], 1.0, places=5)

    def test_parse_vendor_poses_converts_wxyz_to_xyzw(self):
        # 90 deg about Z: w=cos(pi/4), z=sin(pi/4)
        c = math.sqrt(0.5)
        poses = parse_vendor_poses({
            'result': 'success',
            'left_position': [0.4, 0.2, 0.0],
            'left_quat': [c, 0.0, 0.0, c],   # wxyz
            'right_position': [0.4, -0.2, 0.0],
            'right_quat': [1.0, 0.0, 0.0, 0.0],
        })
        self.assertAlmostEqual(poses['left'][5], c, places=6)  # qz
        self.assertAlmostEqual(poses['left'][6], c, places=6)  # qw
        self.assertAlmostEqual(poses['right'][6], 1.0, places=6)

    def test_schema_contract_and_settings_validation(self):
        schema = eef_tool(device.metadata_properties())
        self.assertEqual(schema['name'], 'eef')
        self.assertEqual(schema['type'], 'actuator')
        self.assertFalse(schema['multiInstance'])
        self.assertNotIn('topic_in', schema)
        self.assertNotIn('topic_out', schema)
        inp = schema['inputSchema']
        self.assertEqual(set(inp['x-action-params']), {'info', 'move_by', 'move_to', 'set_gripper', 'cancel'})
        self.assertTrue(inp['x-action-params']['info']['readOnly'])
        self.assertEqual(inp['x-action-params']['move_by']['required'], ['arm'])
        self.assertEqual(inp['x-action-params']['move_to']['required'], ['arm'])
        self.assertEqual(inp['x-action-params']['set_gripper']['required'], ['arm'])
        self.assertEqual(inp['x-hooks'], {
            'on_interrupt_motion': {'action': 'cancel'},
            'on_interrupt_all': {'action': 'cancel'},
        })
        self.assertEqual(inp['x-completion'], {
            'actions': ['move_by', 'move_to', 'set_gripper'],
            'timeout': eef.EEF_ACP_TIMEOUT,
        })
        self.assertTrue(inp['x-is-dangerous'])
        self.assertEqual(inp['x-resource'], ['arm_l', 'arm_r', 'gripper_l', 'gripper_r'])

        # load_settings accepts eef-only config cleanly.
        with tempfile.TemporaryDirectory() as tmp:
            cfg = Path(tmp) / 'config.yaml'
            cfg.write_text(
                'mcp_port: 15791\n'
                'robot:\n  url: ws://10.192.1.2:5000\n  serial: ""\n'
                'plugins:\n  eef: {enabled: true}\n'
            )
            with patch.dict('os.environ', {'CONFIG_PATH': str(cfg)}):
                loaded = tron2_main.load_settings()
            self.assertEqual(loaded['enabled_cards'], ['eef'])

    def test_argument_validation_rejects_invalid_inputs(self):
        self.assertEqual(validate_arguments({'action': 'info'})['action'], 'info')
        self.assertEqual(validate_arguments({'action': 'move_by', 'arm': 'left', 'dx_m': 0.02})['status'], 'validated')
        self.assertEqual(validate_arguments({'action': 'move_to', 'arm': 'right', 'opening_m': 0.04})['status'], 'validated')
        self.assertEqual(validate_arguments({'action': 'set_gripper', 'arm': 'left', 'opening_mm': 25})['status'], 'validated')
        self.assertEqual(validate_arguments({'action': 'set_gripper', 'arm': 'right', 'opening_m': 0.07})['status'], 'validated')

        bad_cases = [
            {'action': 'unknown'},
            {'action': 'info', 'dx_m': 0.01},
            {'action': 'cancel', 'arm': 'left'},
            {'action': 'move_by', 'arm': 'center', 'dx_m': 0.01},
            {'action': 'move_by', 'arm': 'left'},
            {'action': 'move_by', 'arm': 'left', 'dx_m': float('nan')},
            {'action': 'move_by', 'arm': 'left', 'dx_m': True},
            {'action': 'move_by', 'arm': 'left', 'x_m': 0.4},
            {'action': 'move_by', 'arm': 'left', 'opening_mm': 20},
            {'action': 'set_gripper', 'arm': 'left'},
            {'action': 'set_gripper', 'arm': 'left', 'opening_mm': 20, 'opening_m': 0.02},
            {'action': 'set_gripper', 'arm': 'left', 'opening_mm': -1},
            {'action': 'set_gripper', 'arm': 'left', 'opening_mm': 90},
            {'action': 'set_gripper', 'arm': 'left', 'opening_mm': 20, 'dx_m': 0.01},
            {'action': 'move_to', 'arm': 'left'},
            {'action': 'move_to', 'arm': 'left', 'dx_m': 0.01},
            {'action': 'move_to', 'arm': 'left', 'opening_mm': 20},
            {'action': 'move_to', 'arm': 'left', 'x_m': 0.4, 'y_m': 0.2},  # incomplete pose
            {'action': 'move_to', 'arm': 'left', 'x_m': 0.4, 'y_m': 0.2, 'z_m': 0.0,
             'qx': 1.0, 'qy': 1.0, 'qz': 0.0, 'qw': 0.0},  # non-unit quat
            {'action': 'move_to', 'arm': 'left', 'x_m': 0.99, 'y_m': 0.2, 'z_m': 0.0,
             'qx': 0.0, 'qy': 0.0, 'qz': 0.0, 'qw': 1.0},  # out of bounds
            {'action': 'move_to', 'arm': 'right', 'opening_m': -0.01},
            {'action': 'move_to', 'arm': 'right', 'opening_m': 0.09},
        ]
        for args in bad_cases:
            with self.subTest(args=args), self.assertRaises(ValueError):
                validate_arguments(args)


class EefExecutionTests(unittest.IsolatedAsyncioTestCase):
    def _make_adapter(self, **reader_kwargs):
        reader = FakeReader(**reader_kwargs)
        adapter = device.Adapter(lambda topic, data: None, _settings(), reader=reader)
        completions = []

        async def _capture_completion(action_id, status, result):
            completions.append((action_id, status, result))
            return True

        adapter.eef.report = _capture_completion
        self._completions = completions
        return adapter, reader

    async def _run_and_await_completion(self, adapter, args):
        """Dispatch an async eef motion action, verify immediate accepted, and return ACP result."""
        accepted = await adapter.execute_tool('eef', args)
        self.assertEqual(accepted['status'], 'accepted')
        self.assertTrue(accepted['action_id'].startswith('tron2_eef_'))
        self.assertEqual(accepted['completion_protocol'], 'acp')
        self.assertFalse(accepted['arrival_verified'])
        self.assertIsNotNone(adapter.eef.task)
        await adapter.eef.task
        self.assertTrue(self._completions)
        action_id, status, result = self._completions[-1]
        self.assertEqual(action_id, accepted['action_id'])
        self.assertEqual(result['status'], status)
        return accepted, status, result

    async def test_lifecycle_and_readonly_info(self):
        adapter, reader = self._make_adapter()
        start_res = await adapter.execute_tool('eef', {'action': 'start', '_trace_id': 't1'})
        self.assertEqual(start_res['state'], 'ready')
        self.assertFalse(start_res['motion_sent'])
        self.assertTrue(start_res['lifecycle_only'])

        info = await adapter.execute_tool('eef', {'action': 'info', 'instance_id': 'c1'})
        self.assertTrue(info['available'])
        self.assertTrue(info['read_only'])
        self.assertFalse(info['motion_sent'])
        self.assertEqual(info['frame'], FRAME)
        self.assertEqual(info['tip_frames'], TIP_FRAMES)
        self.assertAlmostEqual(info['arms']['right']['eef']['position_m'][1], -0.25, places=5)
        self.assertIn('axes_in_reference', info['arms']['right']['eef'])
        self.assertAlmostEqual(info['arms']['right']['gripper']['opening_mm'], 42.5, places=1)
        self.assertEqual(reader.movep_calls, [])
        self.assertEqual(reader.gripper_calls, [])

        stop_res = await adapter.execute_tool('eef', {'action': 'stop'})
        self.assertEqual(stop_res['state'], 'idle')
        self.assertFalse(stop_res['motion_sent'])

        # Offline info never crashes.
        reader.connected = False
        offline = await adapter.execute_tool('eef', {'action': 'info'})
        self.assertFalse(offline['available'])
        self.assertEqual(offline['state'], 'offline')

    async def test_move_by_segmented_translation_holds_peer_arm(self):
        adapter, reader = self._make_adapter()
        initial_left = list(reader.poses['left'])
        with _fast_timing():
            _, status, res = await self._run_and_await_completion(adapter, {
                'action': 'move_by', 'arm': 'right', 'dx_m': 0.08, 'dz_m': 0.0,
            })
        self.assertEqual(status, 'completed')
        self.assertTrue(res['motion_sent'])
        self.assertTrue(res['arrival_verified'])
        self.assertTrue(res['target_reached'])
        self.assertTrue(res['displacement_observed'])
        self.assertFalse(res['clipped'])
        self.assertEqual(res['segments_sent'], 4)
        self.assertEqual(len(reader.movep_calls), 4)
        prev_x = 0.40
        for left_cmd, right_cmd, _ in reader.movep_calls:
            self.assertEqual(left_cmd, initial_left)
            self.assertLessEqual(right_cmd[0] - prev_x, LINEAR_STEP_M + 1e-6)
            prev_x = right_cmd[0]
        self.assertAlmostEqual(res['actual']['eef']['position_m'][0], 0.48, places=5)
        self.assertAlmostEqual(res['measured_translation_m'][0], 0.08, places=5)
        self.assertLess(res['position_error_m'], 1e-4)
        self.assertEqual(adapter.eef.runtime_snapshot()['phase'], 'idle')
        self.assertFalse(adapter.eef.runtime_snapshot()['motion_active'])

    async def test_move_by_rotation_and_workspace_clipping(self):
        adapter, reader = self._make_adapter(right_pose=[0.72, -0.25, 0.05, 0.0, 0.0, 0.0, 1.0])
        with _fast_timing():
            _, status, res = await self._run_and_await_completion(adapter, {
                'action': 'move_by', 'arm': 'right', 'dx_m': 0.10, 'rz_rad': 0.35,
            })
        self.assertEqual(status, 'completed')
        self.assertTrue(res['clipped'])
        self.assertTrue(res['target_reached'])
        self.assertGreaterEqual(res['segments_sent'], 3)
        self.assertAlmostEqual(res['actual']['eef']['position_m'][0], 0.732, places=5)
        self.assertLess(res['angle_error_rad'], 1e-3)

    async def test_move_to_pose_and_gripper_and_gripper_only(self):
        adapter, reader = self._make_adapter()
        with _fast_timing():
            _, status_g, res_g = await self._run_and_await_completion(adapter, {
                'action': 'move_to', 'arm': 'left', 'opening_m': 0.085,
            })
        self.assertEqual(status_g, 'completed')
        self.assertTrue(res_g['target_reached'])
        self.assertEqual(reader.movep_calls, [])
        self.assertEqual(len(reader.gripper_calls), 1)
        self.assertAlmostEqual(res_g['actual']['gripper']['opening_mm'], 85.0, places=1)

        with _fast_timing():
            _, status_both, res_both = await self._run_and_await_completion(adapter, {
                'action': 'move_to', 'arm': 'right',
                'x_m': 0.45, 'y_m': -0.25, 'z_m': 0.05,
                'qx': 0.0, 'qy': 0.0, 'qz': 0.0, 'qw': 1.0,
                'opening_m': 0.02,
            })
        self.assertEqual(status_both, 'completed')
        self.assertTrue(res_both['target_reached'])
        self.assertEqual(len(reader.movep_calls), 3)
        self.assertEqual(len(reader.gripper_calls), 2)
        self.assertAlmostEqual(res_both['actual']['eef']['position_m'][0], 0.45, places=5)
        self.assertAlmostEqual(res_both['actual']['gripper']['opening_mm'], 20.0, places=1)

    async def test_set_gripper_opening_mm_and_object_stop(self):
        adapter, reader = self._make_adapter(left_raw=94.0)
        reader.object_stop_raw = 30.0  # ~27.1 mm
        with _fast_timing():
            _, status, res = await self._run_and_await_completion(adapter, {
                'action': 'set_gripper', 'arm': 'left', 'opening_mm': 20.0,
            })
        self.assertEqual(status, 'completed')
        self.assertEqual(res['action'], 'set_gripper')
        self.assertEqual(reader.movep_calls, [])
        self.assertEqual(len(reader.gripper_calls), 1)
        self.assertEqual(reader.gripper_calls[0]['left_speed'], eef.GRIPPER_SPEED)
        self.assertAlmostEqual(res['requested_opening_mm'], 20.0, places=1)
        self.assertGreater(res['actual']['gripper']['opening_mm'], 25.0)
        self.assertFalse(res['target_reached'])

        reader.object_stop_raw = None
        with _fast_timing():
            _, status_open, res_open = await self._run_and_await_completion(adapter, {
                'action': 'set_gripper', 'arm': 'left', 'opening_mm': 75.0,
            })
        self.assertEqual(status_open, 'completed')
        self.assertTrue(res_open['target_reached'])
        self.assertAlmostEqual(res_open['actual']['gripper']['opening_mm'], 75.0, places=1)

    async def test_closing_gripper_stopped_on_object_keeps_grip_and_reports_short(self):
        adapter, reader = self._make_adapter(right_raw=94.0)
        reader.object_stop_raw = 35.0
        with _fast_timing():
            _, status, res = await self._run_and_await_completion(adapter, {
                'action': 'move_to', 'arm': 'right', 'opening_m': 0.0,
            })
        self.assertEqual(status, 'completed')
        self.assertTrue(res['displacement_observed'])
        self.assertFalse(res['target_reached'])
        self.assertGreater(res['opening_error_mm'], 25.0)
        self.assertEqual(len(reader.gripper_calls), 1)

    async def test_fail_remote_retries_once_and_succeeds(self):
        adapter, reader = self._make_adapter()
        reader.fail_remote_once = True
        with _fast_timing():
            _, status, res = await self._run_and_await_completion(adapter, {
                'action': 'move_by', 'arm': 'right', 'dx_m': 0.02,
            })
        self.assertEqual(status, 'completed')
        self.assertTrue(res['target_reached'])
        self.assertEqual(res['segments_sent'], 1)

    async def test_blocked_arm_reports_no_motion_observed(self):
        adapter, reader = self._make_adapter()
        reader.block_arm = 'right'
        with _fast_timing():
            _, status, res = await self._run_and_await_completion(adapter, {
                'action': 'move_by', 'arm': 'right', 'dx_m': 0.04,
            })
        self.assertEqual(status, 'error')
        self.assertEqual(res['detail_status'], 'no_motion_observed')
        self.assertTrue(res['motion_sent'])
        self.assertFalse(res['arrival_verified'])
        self.assertFalse(res['target_reached'])
        self.assertFalse(res['displacement_observed'])

    async def test_unselected_peer_drift_aborts_with_error(self):
        adapter, reader = self._make_adapter()
        reader.drift_peer_on_read = ('left', 0.03)
        with _fast_timing():
            _, status, res = await self._run_and_await_completion(adapter, {
                'action': 'move_by', 'arm': 'right', 'dx_m': 0.09,
            })
        self.assertEqual(status, 'error')
        self.assertFalse(res['arrival_verified'])
        self.assertIn('Unselected left TCP moved', res['reason'])

    async def test_moderate_tracking_residual_still_completes_cleanly(self):
        adapter, reader = self._make_adapter()
        orig_send = reader.send_move_p

        async def _send_with_residual(left, right, duration, token):
            res = await orig_send(left, right, duration, token)
            reader.poses['right'][0] -= 0.008
            return res

        reader.send_move_p = _send_with_residual
        with _fast_timing():
            _, status, res = await self._run_and_await_completion(adapter, {
                'action': 'move_by', 'arm': 'right', 'dx_m': 0.03,
            })
        self.assertEqual(status, 'completed')
        self.assertTrue(res['target_reached'])
        self.assertNotIn('reason', res)
        # A persistent 8 mm tracking loss should be cancelled, not merely tolerated.
        self.assertAlmostEqual(reader.movep_calls[-1][1][0], .438)
        self.assertAlmostEqual(res['target']['eef']['position_m'][0], .430)
        self.assertAlmostEqual(res['position_error_m'], 0., places=4)

    async def test_bounded_jitter_at_settle_timeout_completes_without_outcome_unknown(self):
        adapter, reader = self._make_adapter()
        orig_read = reader.read_move_pose
        tick = {'n': 0}

        async def _jittery_read():
            out = await orig_read()
            if reader.movep_calls:
                tick['n'] += 1
                delta = 0.005 if (tick['n'] % 2 == 0) else -0.005
                out['right_position'] = [out['right_position'][0] + delta, *out['right_position'][1:]]
            return out

        reader.read_move_pose = _jittery_read
        with _fast_timing():
            _, status, res = await self._run_and_await_completion(adapter, {
                'action': 'move_by', 'arm': 'right', 'dx_m': 0.03,
            })
        self.assertEqual(status, 'completed')
        self.assertTrue(res['displacement_observed'])

    async def test_cancel_aborts_mid_move_and_delivers_cancelled_completion(self):
        adapter, reader = self._make_adapter()
        first_sent = asyncio.Event()

        async def _hook(left, right, duration):
            first_sent.set()

        reader.on_movep = _hook
        with _fast_timing():
            accepted = await adapter.execute_tool('eef', {
                'action': 'move_by', 'arm': 'right', 'dx_m': 0.30,  # 15 segments
            })
            self.assertEqual(accepted['status'], 'accepted')
            await asyncio.wait_for(first_sent.wait(), 1.0)
            # While active, a second move_by is rejected with eef_busy and motion_sent=False.
            with self.assertRaises(MoveError) as busy_ctx:
                await adapter.execute_tool('eef', {'action': 'move_by', 'arm': 'left', 'dx_m': 0.01})
            self.assertEqual(busy_ctx.exception.code, 'eef_busy')
            self.assertFalse(busy_ctx.exception.motion_sent)

            cancel_res = await adapter.execute_tool('eef', {'action': 'cancel'})
            await adapter.eef.task

        self.assertTrue(cancel_res['cancelled'])
        self.assertEqual(cancel_res['action_id'], accepted['action_id'])
        action_id, status, move_res = self._completions[-1]
        self.assertEqual(action_id, accepted['action_id'])
        self.assertEqual(status, 'cancelled')
        self.assertFalse(move_res['arrival_verified'])
        self.assertLess(move_res['segments_sent'], 15)

    async def test_mutual_exclusion_and_arm_servo_preemption(self):
        adapter, reader = self._make_adapter()
        adapter.arm_servo.preempt = AsyncMock()
        with _fast_timing():
            _, status, res = await self._run_and_await_completion(adapter, {
                'action': 'move_by', 'arm': 'right', 'dx_m': 0.01,
            })
        self.assertEqual(status, 'completed')
        adapter.arm_servo.preempt.assert_awaited_once()

        # When arm_control is active, eef rejects with motion_sent=False.
        adapter.motion.active = {'action_id': 'a1', 'action': 'move', 'state': 'moving'}
        with self.assertRaises(MoveError) as ctx:
            await adapter.execute_tool('eef', {'action': 'move_by', 'arm': 'right', 'dx_m': 0.01})
        self.assertFalse(ctx.exception.motion_sent)
        adapter.motion.active = None

        # When eef is active, arm_servo._conflict(), motion.ensure_available(), and second eef move all block.
        adapter.eef.active = {'action_id': 'tron2_eef_x', 'action': 'move_by', 'arm': 'right', 'state': 'moving'}
        with self.assertRaises(ValueError):
            adapter.arm_servo._conflict()
        with self.assertRaises(MoveError):
            await adapter.motion.ensure_available()
        with self.assertRaises(MoveError) as ctx2:
            await adapter.execute_tool('eef', {'action': 'move_by', 'arm': 'left', 'dx_m': 0.01})
        self.assertEqual(ctx2.exception.code, 'eef_busy')
        adapter.eef.active = None

    async def test_mcp_rpc_returns_accepted_and_json_only_acp_completion(self):
        adapter, reader = self._make_adapter()
        fake_vc = AsyncMock()
        adapter.vision_capture = fake_vc

        app = web.Application()
        app.router.add_post('/mcp', adapter.rpc)
        runner = web.AppRunner(app)
        await runner.setup()
        site = web.TCPSite(runner, '127.0.0.1', 0)
        await site.start()
        port = site._server.sockets[0].getsockname()[1]
        try:
            async with aiohttp.ClientSession(trust_env=False) as session:
                with _fast_timing():
                    async with session.post(f'http://127.0.0.1:{port}/mcp', json={
                        'jsonrpc': '2.0', 'id': 1, 'method': 'tools/call',
                        'params': {'name': 'eef', 'arguments': {
                            'action': 'move_by', 'arm': 'right', 'dx_m': 0.02,
                            'capture_cameras': ['head', 'right_wrist'],
                        }},
                    }) as resp:
                        body = await resp.json()
                    await adapter.eef.task
                self.assertFalse(body['result']['isError'])
                # Immediate response is JSON-only accepted (no inline images, no sync blocking).
                self.assertEqual(len(body['result']['content']), 1)
                payload = json.loads(body['result']['content'][0]['text'])
                self.assertIsInstance(payload, dict)
                self.assertEqual(payload['status'], 'accepted')
                self.assertTrue(payload['action_id'].startswith('tron2_eef_'))
                self.assertEqual(payload['completion_protocol'], 'acp')

                # Terminal ACP completion is JSON-only and never invokes vision_capture.
                fake_vc.call.assert_not_awaited()
                action_id, status, completion = self._completions[-1]
                self.assertEqual(action_id, payload['action_id'])
                self.assertEqual(status, 'completed')
                self.assertTrue(completion['arrival_verified'])
                self.assertTrue(completion['motion_sent'])
                self.assertIn('actual', completion)
                self.assertIn('arms', completion)
                self.assertNotIn('_mcp_images', completion)
                self.assertIn('capture_cameras_note', completion)

                # Invalid request returns isError=True, motion_sent=False.
                async with session.post(f'http://127.0.0.1:{port}/mcp', json={
                    'jsonrpc': '2.0', 'id': 2, 'method': 'tools/call',
                    'params': {'name': 'eef', 'arguments': {'action': 'move_by', 'arm': 'right'}},
                }) as resp:
                    err_body = await resp.json()
                self.assertTrue(err_body['result']['isError'])
                err_payload = json.loads(err_body['result']['content'][0]['text'])
                self.assertFalse(err_payload['motion_sent'])
        finally:
            await runner.cleanup()

    async def test_closed_loop_final_refinement_converges_short_stop(self):
        adapter, reader = self._make_adapter()
        call_idx = {'n': 0}
        orig_send = reader.send_move_p

        async def _short_then_exact(left, right, duration, token):
            call_idx['n'] += 1
            if call_idx['n'] == 1:
                short_right = [right[0] - 0.008, *right[1:]]
                return await orig_send(left, short_right, duration, token)
            return await orig_send(left, right, duration, token)

        reader.send_move_p = _short_then_exact
        with _fast_timing():
            _, status, res = await self._run_and_await_completion(adapter, {
                'action': 'move_by', 'arm': 'right', 'dx_m': 0.015,
            })
        self.assertEqual(status, 'completed')
        self.assertTrue(res['target_reached'])
        # A transient loss disappears on retry: unwind the bias, retaining the original goal.
        self.assertEqual(res['segments_sent'], 3)
        self.assertEqual([round(call[1][0], 3) for call in reader.movep_calls], [.407, .423, .415])
        self.assertLess(res['position_error_m'], 0.002)

    async def test_cancel_during_feedback_read_sends_zero_motion(self):
        """B2 regression: cancelling while awaiting initial feedback sends no MoveP or gripper command."""
        adapter, reader = self._make_adapter()
        in_read = asyncio.Event()
        release_read = asyncio.Event()
        orig_read = reader.read_move_pose

        async def _slow_read():
            in_read.set()
            await release_read.wait()
            return await orig_read()

        reader.read_move_pose = _slow_read
        with _fast_timing():
            accepted = await adapter.execute_tool('eef', {
                'action': 'move_by', 'arm': 'right', 'dx_m': 0.05, 'opening_delta_m': 0.01,
            })
            await asyncio.wait_for(in_read.wait(), 1.0)
            cancel_task = asyncio.create_task(adapter.execute_tool('eef', {'action': 'cancel'}))
            await asyncio.sleep(0.01)
            release_read.set()
            await cancel_task
            await adapter.eef.task
        self.assertEqual(reader.movep_calls, [])
        self.assertEqual(reader.gripper_calls, [])
        _, status, res = self._completions[-1]
        self.assertEqual(status, 'cancelled')
        self.assertFalse(res['motion_sent'])

    async def test_slow_acp_reporting_rejects_concurrent_move_immediately(self):
        """B6 regression: concurrent move during slow ACP HTTP retry returns eef_busy immediately."""
        adapter, reader = self._make_adapter()
        in_report = asyncio.Event()
        release_report = asyncio.Event()

        async def _slow_report(action_id, status, result):
            in_report.set()
            await release_report.wait()
            self._completions.append((action_id, status, result))
            return True

        adapter.eef.report = _slow_report
        with _fast_timing():
            await adapter.execute_tool('eef', {'action': 'move_by', 'arm': 'right', 'dx_m': 0.01})
            await asyncio.wait_for(in_report.wait(), 1.0)
            t0 = time.monotonic()
            with self.assertRaises(MoveError) as ctx:
                await adapter.execute_tool('eef', {'action': 'move_by', 'arm': 'left', 'dx_m': 0.01})
            elapsed = time.monotonic() - t0
            self.assertEqual(ctx.exception.code, 'eef_busy')
            self.assertFalse(ctx.exception.motion_sent)
            self.assertLess(elapsed, 0.2)
            release_report.set()
            await adapter.eef.task

    async def test_cancel_while_unsettled_reports_outcome_unknown(self):
        """I1 regression: cancelling while TCP is still actively drifting reports outcome_unknown."""
        adapter, reader = self._make_adapter()
        first_sent = asyncio.Event()
        orig_read = reader.read_move_pose
        drift = {'n': 0}

        async def _drifting_read():
            out = await orig_read()
            if reader.movep_calls:
                drift['n'] += 1
                # Drift by 25mm per read (> TIMEOUT_BOUNDED_POS_M=15mm) so window is NOT bounded.
                out['right_position'] = [out['right_position'][0] + 0.025 * drift['n'], *out['right_position'][1:]]
            return out

        async def _hook(left, right, duration):
            first_sent.set()

        reader.on_movep = _hook
        reader.read_move_pose = _drifting_read
        with _fast_timing():
            await adapter.execute_tool('eef', {'action': 'move_by', 'arm': 'right', 'dx_m': 0.20})
            await asyncio.wait_for(first_sent.wait(), 1.0)
            await adapter.execute_tool('eef', {'action': 'cancel'})
            await adapter.eef.task
        _, status, res = self._completions[-1]
        self.assertEqual(status, 'error')
        self.assertEqual(res['detail_status'], 'outcome_unknown')
        self.assertFalse(res['arrival_verified'])
        # I1 regression: outcome_unknown MUST retain blocked motion ownership, rejecting subsequent moves.
        self.assertIsNotNone(adapter.eef.active)
        self.assertEqual(adapter.eef.active['state'], 'blocked_requires_operator_check')
        with self.assertRaises(MoveError) as blocked_ctx:
            await adapter.execute_tool('eef', {'action': 'move_by', 'arm': 'left', 'dx_m': 0.01})
        self.assertEqual(blocked_ctx.exception.code, 'eef_busy')
        self.assertFalse(blocked_ctx.exception.motion_sent)
        # I1 regression: cancel() while blocked_requires_operator_check must report blocked state, not ready.
        cancel_blocked = await adapter.execute_tool('eef', {'action': 'cancel'})
        self.assertEqual(cancel_blocked['state'], 'blocked_requires_operator_check')
        self.assertFalse(cancel_blocked['cancelled'])
        self.assertFalse(cancel_blocked['motion_sent'])

    async def test_pure_pose_cancel_during_settle_reports_cancelled_not_completed(self):
        """B2/I1 regression: cancelling a pure-pose move during _wait_pose_settled reports cancelled."""
        adapter, reader = self._make_adapter()
        in_settle = asyncio.Event()
        orig_read = reader.read_move_pose

        async def _read_hook():
            if reader.movep_calls:
                in_settle.set()
            return await orig_read()

        reader.read_move_pose = _read_hook
        with _fast_timing():
            await adapter.execute_tool('eef', {'action': 'move_by', 'arm': 'right', 'dx_m': 0.01})
            await asyncio.wait_for(in_settle.wait(), 1.0)
            await adapter.execute_tool('eef', {'action': 'cancel'})
            await adapter.eef.task
        _, status, res = self._completions[-1]
        self.assertEqual(status, 'cancelled')
        self.assertEqual(res['detail_status'], 'cancelled')
        self.assertFalse(res['arrival_verified'])
        self.assertIsNone(adapter.eef.active)


class VendorMovePWireTests(unittest.IsolatedAsyncioTestCase):
    async def test_robot_reader_read_and_send_movep_wire_format(self):
        reader = RobotReader({
            'serial': 'DACH_TRON2A_TEST',
            'url': 'ws://10.192.1.2:5000',
            'poll_interval_seconds': 0.5,
            'response_timeout_seconds': 2,
            'stale_after_seconds': 5,
        })
        reader.accept_info({
            'accid': 'DACH_TRON2A_TEST',
            'data': {
                'working_mode': 'developer_mode', 'working_mode_valid': True,
                'collision_enable': True, 'collision_enable_valid': True,
                'compliant_enable': False, 'compliant_enable_valid': True,
                'motor': 'OK',
            },
        })
        sent_frames = []

        class FakeWS:
            closed = False

            async def send_json(self, payload):
                sent_frames.append(payload)
                title = payload['title']
                guid = payload['guid']
                if title == 'request_get_move_pose':
                    reply = {
                        'title': 'response_get_move_pose', 'accid': 'DACH_TRON2A_TEST', 'guid': guid,
                        'data': {
                            'result': 'success', 'timestamp': 1000,
                            'left_position': [0.4, 0.2, 0.0], 'left_quat': [1.0, 0.0, 0.0, 0.0],
                            'right_position': [0.4, -0.2, 0.0], 'right_quat': [1.0, 0.0, 0.0, 0.0],
                        },
                    }
                else:
                    reply = {
                        'title': 'response_movep', 'accid': 'DACH_TRON2A_TEST', 'guid': guid,
                        'data': {'result': 'success'},
                    }
                msg = aiohttp.WSMessage(aiohttp.WSMsgType.TEXT, json.dumps(reply), None)
                self._next = msg

            async def receive(self):
                return self._next

        ws = FakeWS()
        reader.ws = ws

        # Test read_move_pose
        read_task = asyncio.create_task(reader.read_move_pose())
        await asyncio.sleep(0)
        await reader.receive(ws, time.monotonic() + 1)
        pose_reply = await read_task
        self.assertEqual(pose_reply['result'], 'success')
        self.assertEqual(sent_frames[0]['title'], 'request_get_move_pose')

        # Test send_move_p converts xyzw -> wxyz in pos[3..6] and pos[10..13].
        c = math.sqrt(0.5)
        left_xyzw = [0.40, 0.20, 0.05, 0.0, 0.0, c, c]
        right_xyzw = [0.45, -0.20, 0.05, 0.0, 0.0, 0.0, 1.0]
        with reader.pose_servo({'motion_tool': 'eef'}) as token:
            send_task = asyncio.create_task(reader.send_move_p(left_xyzw, right_xyzw, 0.2, token))
            await asyncio.sleep(0)
            await reader.receive(ws, time.monotonic() + 1)
            ack = await send_task
        self.assertEqual(ack['status'], 'accepted')
        movep_payload = sent_frames[1]
        self.assertEqual(movep_payload['title'], 'request_movep')
        self.assertEqual(movep_payload['data']['time'], 0.2)
        pos = movep_payload['data']['pos']
        self.assertEqual(len(pos), 14)
        # Left wxyz: [0.40, 0.20, 0.05, qw=c, qx=0, qy=0, qz=c]
        self.assertAlmostEqual(pos[3], c, places=6)
        self.assertAlmostEqual(pos[6], c, places=6)
        # Right wxyz: [0.45, -0.20, 0.05, qw=1, qx=0, qy=0, qz=0]
        self.assertAlmostEqual(pos[10], 1.0, places=6)
        self.assertAlmostEqual(pos[13], 0.0, places=6)


if __name__ == '__main__':
    unittest.main()
