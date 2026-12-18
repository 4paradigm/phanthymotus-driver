"""Verify reset against real gripper ownership and feedback, without sending arm motion."""
import asyncio
import json
from pathlib import Path
import sys
import tempfile
import time
from types import SimpleNamespace
import unittest
from unittest.mock import AsyncMock, patch

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from device import Adapter
from gripper import raw_from_mm
from reset import DEFAULT_NATURAL_HOME_Q
from state import joint_state
from test_gripper import sample
from test_sensors import info, joints, settings
from vendor import MoveError, RobotReader
from workbench import WORKBENCH_READY_Q


class ResetGripperTests(unittest.IsolatedAsyncioTestCase):
    def setUp(self):
        home = tempfile.TemporaryDirectory()
        self.addCleanup(home.cleanup)
        cfg = settings(enabled_cards=['arm_control', 'gripper', 'loco_servo_arm'],
                       home_file=str(Path(home.name) / 'missing.json'))
        self.reader = RobotReader(cfg)
        self.reader.accept_info(info())
        self.reader.ws = SimpleNamespace(closed=False, send_json=AsyncMock())
        self.feedback(WORKBENCH_READY_Q)
        self.adapter = Adapter(None, cfg, reader=self.reader)
        self.adapter.arm_servo.preempt = AsyncMock()
        self.arm = self.adapter.motion.dispatch_stages = AsyncMock(return_value={'state': 'moving'})
        self.adapter.motion.dispatch = AsyncMock(return_value={})
        self.report = AsyncMock(return_value=True)
        for owner in self.adapter.grippers.values():
            owner.report = self.report
            self.addAsyncCleanup(owner.close)
        self.left = self.adapter.grippers['gripper_left']
        self.state = sample(40, right_opening=93, left_speed=0, right_speed=0)
        self.reader.read_gripper = AsyncMock(side_effect=self.read_state)
        self.reader.send_gripper = AsyncMock(side_effect=self.open_gripper)
        fast = patch.multiple('gripper', POLL_SECONDS=.002, STABILITY_SECONDS=.004, TIMEOUT=.5)
        fast.start()
        self.addCleanup(fast.stop)

    def feedback(self, q):
        self.reader.joints = joint_state(joints(q=list(q) + [0., 0.]))
        self.reader.joints_at = time.monotonic()
        self.reader.joints_received = time.time()

    def read_state(self):
        self.adapter.arm_servo.preempt.assert_awaited()
        self.state['timestamp'] += 1
        return self.state.copy()

    def open_gripper(self, data):
        self.state.update({k: v for k, v in data.items() if k.endswith('_opening')})
        return {'result': 'success'}

    async def reset(self, **kwargs):
        return await self.adapter.execute_tool('arm_control', dict(action='reset', **kwargs))

    def assert_no_arm(self):
        self.adapter.motion.dispatch.assert_not_awaited()
        self.arm.assert_not_awaited()

    async def test_schema_and_strict_reset_only_flags(self):
        schema = next(t['inputSchema'] for t in self.adapter.tools() if t['name'] == 'arm_control')
        flags = {'high_retract', 'release_gripper'}
        self.assertEqual(set(schema['x-action-params']['reset']['params']), flags)
        for key in flags:
            self.assertEqual(schema['properties'][key]['type'], 'boolean')
            self.assertIs(schema['properties'][key]['default'], False)
            for bad in (0, 1, 'true', None):
                with self.subTest(key=key, bad=bad), self.assertRaises(ValueError):
                    await self.reset(**{key: bad})
            for action in ('info', 'raise_to_workbench', 'move'):
                with self.subTest(key=key, action=action), self.assertRaises(ValueError):
                    args = {'action': action, key: False}
                    if action == 'move':
                        args.update(joint=list(WORKBENCH_READY_Q), time=4.)
                    self.adapter.call('arm_control', args)
        self.reader.read_gripper.assert_not_awaited()
        self.assert_no_arm()

    async def test_reset_to_work_has_its_own_head_flag_and_rejects_invalid_inputs_before_preempt(self):
        schema = self.adapter._arm_control_tool()['inputSchema']
        flags = ['high_retract', 'release_gripper', 'reset_head']
        self.assertEqual(schema['x-action-params']['reset_to_work']['params'], flags)
        self.assertIs(schema['properties']['reset_head']['default'], True)
        for key in flags:
            for value in (0, 1, 'false', None):
                with self.subTest(key=key, value=value), self.assertRaises(ValueError):
                    await self.adapter.execute_tool('arm_control', {'action': 'reset_to_work', key: value})
        for action in ('reset', 'raise_to_workbench', 'info'):
            with self.assertRaises(ValueError):
                await self.adapter.execute_tool('arm_control', {'action': action, 'reset_head': False})
        self.reader.configuration.update(mode='wheel_foot')
        with self.assertRaises(ValueError):
            await self.adapter.execute_tool('arm_control', {'action': 'reset_to_work'})
        self.adapter.arm_servo.preempt.assert_not_awaited()
        self.reader.read_gripper.assert_not_awaited()
        self.assert_no_arm()

    async def test_reset_to_work_checks_grasp_and_replans_after_verified_release(self):
        request = {'action': 'reset_to_work'}
        with patch.object(self.adapter.reset, 'call', side_effect=AssertionError('must not load home')):
            with self.assertRaises(MoveError) as caught:
                await self.adapter.execute_tool('arm_control', request)
            self.assertEqual(caught.exception.code, 'gripper_holding_object')
            self.reader.send_gripper.assert_not_awaited()
            self.assert_no_arm()

            def released(*args):
                self.feedback(DEFAULT_NATURAL_HOME_Q)
                return True

            self.report.side_effect = released
            await self.adapter.execute_tool('arm_control', dict(request, release_gripper=True))
        self.reader.send_gripper.assert_awaited_once()
        action, stages, details = self.arm.await_args.args
        self.assertEqual(action, 'reset_to_work')
        self.assertEqual([s['label'] for s in stages], ['workbench_intermediate', 'rua_work_ready'])
        self.assertIs(details['reset_head'], True)
        self.assertEqual(details['head_target_deg'], [-50., 0.])

    async def test_reset_to_work_without_head_dispatches_even_one_arm_stage_through_acp(self):
        self.state.update(left_opening=1)
        await self.adapter.execute_tool('arm_control', {'action': 'reset_to_work', 'reset_head': False})
        self.adapter.motion.dispatch.assert_not_awaited()
        action, stages, details = self.arm.await_args.args
        self.assertEqual(action, 'reset_to_work')
        self.assertEqual([s['label'] for s in stages], ['rua_work_ready'])
        self.assertIs(details['reset_head'], False)
        self.assertNotIn('head_target_deg', details)

    async def test_either_side_holding_raw_boundaries_blocks_without_writes(self):
        for left, right in ((10, 93), (1, 75), (40, 45)):
            self.state.update(left_opening=left, right_opening=right)
            with self.subTest(left=left, right=right):
                with self.assertRaises(MoveError) as caught:
                    await self.reset()
                self.assertEqual(caught.exception.code, 'gripper_holding_object')
                self.assertIs(caught.exception.motion_sent, False)
                self.assertIn('release_gripper', str(caught.exception))
        self.reader.send_gripper.assert_not_awaited()
        self.assert_no_arm()

    async def test_holding_error_reaches_mcp_without_gripper_card(self):
        self.adapter.enabled.remove('gripper')
        request = dict(jsonrpc='2.0', id=1, method='tools/call',
                       params=dict(name='arm_control', arguments={'action': 'reset'}))
        response = await self.adapter.rpc(SimpleNamespace(json=AsyncMock(return_value=request)))
        result = json.loads(response.body)['result']
        self.assertTrue(result['isError'])
        error = json.loads(result['content'][0]['text'])
        self.assertEqual(error['error_code'], 'gripper_holding_object')
        self.assertIs(error['motion_sent'], False)
        self.assertIn('release_gripper', error['error'])
        self.reader.send_gripper.assert_not_awaited()
        self.assert_no_arm()

    async def test_clear_grippers_allow_forced_retract_without_opening(self):
        self.state.update(left_opening=1, right_opening=93)
        await self.reset(high_retract=True)
        self.reader.send_gripper.assert_not_awaited()
        action, stages, details = self.arm.await_args.args
        self.assertEqual(action, 'reset')
        self.assertTrue(details['routed_via_high_retract'])
        self.assertEqual([s['label'] for s in stages], ['workbench_high_retract', 'workbench_intermediate', 'home'])

    async def test_legacy_reader_allows_plain_reset_but_release_requires_valid_state(self):
        self.reader.ws = SimpleNamespace(closed=False)
        self.reader.read_gripper = RobotReader.read_gripper.__get__(self.reader)
        await self.reset()
        self.arm.assert_awaited_once()
        self.arm.reset_mock()
        with self.assertRaises(ValueError):
            await self.reset(release_gripper=True)
        self.reader.ws.send_json = AsyncMock()
        for missing in (None, {}, sample(left_opening=True)):
            self.reader.read_gripper = AsyncMock(return_value=missing)
            with self.subTest(missing=missing), self.assertRaises(ValueError):
                await self.reset(release_gripper=True)
        self.reader.send_gripper.assert_not_awaited()
        self.assert_no_arm()

    async def test_empty_gripper_placeholders_require_arm_only_transport(self):
        placeholders = ({'result': 'success'}, {'reading': None})
        self.reader.ws = SimpleNamespace(closed=False)
        for raw in placeholders:
            self.reader.read_gripper = AsyncMock(return_value=raw)
            with self.subTest(plain=raw):
                await self.reset()
                self.arm.assert_awaited_once()
                self.arm.reset_mock()
            with self.subTest(release=raw), self.assertRaises(ValueError):
                await self.reset(release_gripper=True)
        invalid = ({'result': 'success', 'left_opening': 1}, {'result': 'fail'}, self.state)
        for rpc in (False, True):
            self.reader.ws.send_json = AsyncMock() if rpc else None
            for raw in (invalid + placeholders if rpc else invalid):
                self.reader.read_gripper = AsyncMock(return_value=raw)
                with self.subTest(rpc=rpc, raw=raw), self.assertRaises(ValueError):
                    await self.reset()
        self.reader.send_gripper.assert_not_awaited()
        self.assert_no_arm()

    async def test_reconnected_reader_cannot_use_old_clearance(self):
        def reconnect():
            self.reader.ws = SimpleNamespace(closed=False, send_json=AsyncMock())
            return sample(1, right_opening=93)

        self.reader.read_gripper.side_effect = reconnect
        with self.assertRaises(ValueError):
            await self.reset()
        self.reader.send_gripper.assert_not_awaited()
        self.assert_no_arm()

    async def test_vendor_fault_not_treated_as_unconfigured(self):
        self.reader.read_gripper.side_effect = MoveError('motor fault', False, 'vendor_rejected')
        with self.assertRaises(MoveError):
            await self.reset()
        self.reader.send_gripper.assert_not_awaited()
        self.assert_no_arm()

    async def test_both_sides_release_in_order_after_feedback_and_report(self):
        self.state.update(right_opening=75)
        events = []

        def send(data):
            events.append('left' if 'left_opening' in data else 'right')
            return self.open_gripper(data)

        def report(action_id, status, result):
            events.append(status + ':' + result['side'])
            return True

        self.reader.send_gripper.side_effect = send
        self.report.side_effect = report
        self.arm.side_effect = lambda *args: events.append('arm') or {}
        await self.reset(release_gripper=True)
        self.assertEqual(events, ['left', 'completed:left', 'right', 'completed:right', 'arm'])
        for side, call in zip(('left', 'right'), self.reader.send_gripper.await_args_list):
            self.assertEqual(call.args[0], {side + '_opening': raw_from_mm(80), side + '_speed': 50, side + '_force': 20})
            owner = self.adapter.grippers['gripper_' + side]
            self.assertIsNone(owner.active)
            self.assertTrue(owner.last['target_opening_verified'])
            self.assertGreaterEqual(owner.last['verified_samples'], 3)
        self.arm.assert_awaited_once()

    async def test_ack_alone_never_releases_arm_or_uses_old_success(self):
        self.left.last = dict(action_id='old', status='completed', target_opening_verified=True)
        self.reader.send_gripper.side_effect = None  # ACK but the measured opening never changes.
        with patch('gripper.TIMEOUT', .03), self.assertRaises(ValueError):
            await self.reset(release_gripper=True)
        self.reader.send_gripper.assert_awaited_once()
        self.assertEqual(self.left.last['status'], 'error')
        self.assertFalse(self.left.last['target_opening_verified'])
        self.assert_no_arm()

    async def test_undelivered_completion_keeps_arm_blocked(self):
        self.report.return_value = False
        with self.assertRaises(ValueError):
            await self.reset(release_gripper=True)
        self.assertTrue(self.left.last['target_opening_verified'])
        self.assertIsNotNone(self.left.active)
        self.assert_no_arm()

    async def test_timeout_does_not_cancel_in_flight_release(self):
        gate = asyncio.Event()

        async def pending(*args):
            await gate.wait()
            return True

        self.report.side_effect = pending
        with patch('device.GRIPPER_ACP_TIMEOUT', .1), self.assertRaises(ValueError):
            await self.reset(release_gripper=True)
        self.report.assert_awaited_once()
        self.assertFalse(self.left.task.done())
        gate.set()
        await asyncio.wait_for(self.left.task, 1)
        self.assert_no_arm()

    async def test_completion_from_different_action_cannot_unlock_reset(self):
        dispatch = self.left.dispatch

        async def wrong_id(*args):
            reply = await dispatch(*args)
            return dict(reply, action_id='mismatched')

        self.left.dispatch = wrong_id
        with self.assertRaises(ValueError):
            await self.reset(release_gripper=True)
        await self.left.task
        self.assertEqual(self.left.last['status'], 'completed')
        self.assert_no_arm()

    async def test_stop_during_release_prevents_next_side_and_arm(self):
        self.state.update(right_opening=45)

        def stop(*args):
            self.adapter.call('arm_control', {'action': 'stop'})
            return True

        self.report.side_effect = stop
        with self.assertRaises(ValueError):
            await self.reset(release_gripper=True)
        self.reader.send_gripper.assert_awaited_once()
        self.assert_no_arm()

    async def test_replan_after_single_release(self):
        self.state.update(left_opening=1, right_opening=40)

        def moved(*args):
            self.feedback(DEFAULT_NATURAL_HOME_Q)
            return True

        self.report.side_effect = moved
        await self.reset(release_gripper=True)
        self.reader.send_gripper.assert_awaited_once()
        self.assertIn('right_opening', self.reader.send_gripper.await_args.args[0])
        self.arm.assert_not_awaited()
        self.adapter.motion.dispatch.assert_awaited_once()
