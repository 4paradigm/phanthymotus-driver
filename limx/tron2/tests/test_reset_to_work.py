"""Offline RUA reset through Adapter and the real MoveJ/MoveH completion owners."""
import asyncio
import math
from pathlib import Path
import sys
import time
from types import SimpleNamespace
import unittest
from unittest.mock import AsyncMock, patch

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from device import Adapter
from head import arguments
from reset import DEFAULT_NATURAL_HOME_Q
from state import joint_state
from test_sensors import info, joints, settings
from vendor import MoveError, RobotReader
from workbench import RUA_WORK_READY_Q, WORKBENCH_INTERMEDIATE_Q, WORKBENCH_READY_Q


class ResetToWorkTests(unittest.IsolatedAsyncioTestCase):
    def setUp(self):
        cfg = settings(enabled_cards=['arm_control', 'move_head', 'gripper'])
        self.reader = RobotReader(cfg)
        self.reader.accept_info(info())
        self.reader.ws = SimpleNamespace(closed=False, send_json=self.send)
        self.reader.read_gripper = AsyncMock(return_value={})
        self.reader.head_control_status = AsyncMock(return_value={'vr_head_follow': False})
        self.adapter = Adapter(None, cfg, reader=self.reader)
        self.arm = self.adapter.motion
        self.adapter._report_completion = AsyncMock(return_value=True)
        self.addAsyncCleanup(self.arm.close)
        self.addAsyncCleanup(self.adapter.head.close)
        self.q = [*WORKBENCH_READY_Q, 0., .1]
        self.sent = []
        self.reject = None
        self.freeze_head = self.drift_arm = False
        self.reader.sample = self.sample
        # Shorten nominal times, not the required post-ACK sample count or angle limits.
        for p in (patch('workbench.duration_for_change', return_value=.1),
                  patch('head.arguments', side_effect=lambda args: arguments(dict(args, time=.1))),
                  patch.multiple('completion', STABILITY_SECONDS=.04, ARRIVAL_GRACE=.4)):
            p.start()
            self.addCleanup(p.stop)

    def sample(self, name):
        if name == 'joint_state':
            self.reader.joints_at = time.monotonic()
            self.reader.joints_received = time.time()
            self.reader.joints = joint_state(joints(q=list(self.q), timestamp=self.reader.joints_at))
        return RobotReader.sample(self.reader, name)

    async def send(self, packet):
        cmd, target = packet['title'], packet['data']['joint']
        job = self.arm.active
        self.sent.append((cmd, job['action_id'], job['completed_stages'], target))
        if cmd == 'request_movej':
            guid, ack = self.reader.move_pending
            self.q[:14] = target
        else:
            self.assertEqual(cmd, 'request_moveh')
            guid, ack = self.reader.head_pending
            if not self.freeze_head:
                self.q[14:] = target
            if self.drift_arm:
                self.q[0] += .1
        self.assertEqual(packet['guid'], guid)
        ack.set_result({'result': 'failure' if cmd == self.reject else 'success'})

    async def start(self, **kwargs):
        return await self.adapter.execute_tool('arm_control', dict(action='reset_to_work', **kwargs))

    async def terminal(self, admitted, status):
        await asyncio.wait_for(asyncio.shield(self.arm.task), 3)
        self.adapter._report_completion.assert_awaited_once()
        tool, action_id, actual, result = self.adapter._report_completion.await_args.args
        self.assertEqual((tool, action_id, actual), ('arm_control', admitted['action_id'], status))
        self.assertEqual(result['action'], 'reset_to_work')
        self.assertIs(result['arrival_verified'], status == 'completed')
        self.assertIsNone(self.adapter.head.task)
        if status == 'error':
            self.assertEqual(self.arm.active['state'], 'blocked_requires_operator_check')
        else:
            self.assertIsNone(self.arm.active)
        return result

    async def test_one_arm_then_head_single_acp_and_exclusive_owner(self):
        accepted = await self.start()
        self.assertEqual(accepted['stages_total'], 2)
        self.assertAlmostEqual(accepted['time'], .2)
        self.assertFalse(accepted['arrival_verified'])
        self.adapter._report_completion.assert_not_called()
        with self.assertRaises(MoveError):
            await self.adapter.execute_tool('move_head', dict(pitch_deg=0, yaw_deg=0))
        result = await self.terminal(accepted, 'completed')
        self.assertEqual(result['completed_stages'], 2)
        self.assertTrue(result['head_target_verified'])
        self.assertAlmostEqual(result['reported_pitch_deg'], -50.)
        self.assertEqual(result['reported_yaw_deg'], 0.)
        key = accepted['action_id']
        self.assertEqual(self.sent, [('request_movej', key, 0, list(RUA_WORK_READY_Q)),
                                     ('request_moveh', key, 1, [math.radians(50), 0.])])

    async def test_moveh_yaw_first_accepted_then_verified_on_2_7_16(self):
        self.reader.info['sw_version'] = 'robot-tron2-r-2.7.16.20261030202447'

        async def send(packet):
            if packet['title'] != 'request_moveh':
                return await self.send(packet)
            yaw, pitch = packet['data']['joint']
            self.assertEqual([yaw, pitch], [0., math.radians(50)])
            self.q[14:] = [pitch, yaw]  # Joint feedback is still pitch first.
            self.reader.head_pending[1].set_result({'result': 'accepted'})

        self.reader.ws.send_json = send
        result = await self.terminal(await self.start(), 'completed')
        self.assertEqual(result['completed_stages'], 2)
        self.assertTrue(result['head_target_verified'])
        self.assertAlmostEqual(result['reported_pitch_deg'], -50.)
        self.assertEqual(result['reported_yaw_deg'], 0.)

    async def test_two_arm_stages_verify_before_head(self):
        self.q[:14] = DEFAULT_NATURAL_HOME_Q
        accepted = await self.start()
        result = await self.terminal(accepted, 'completed')
        self.assertEqual(result['completed_stages'], 3)
        self.assertEqual([item[3] for item in self.sent], [list(WORKBENCH_INTERMEDIATE_Q),
                                                            list(RUA_WORK_READY_Q), [math.radians(50), 0.]])
        self.assertEqual([(k, n) for _, k, n, _ in self.sent], [(accepted['action_id'], i) for i in range(3)])

    async def test_without_head_does_not_probe_or_command_it(self):
        with patch.object(self.adapter.head, 'feedback', side_effect=AssertionError):
            accepted = await self.start(reset_head=False)
            result = await self.terminal(accepted, 'completed')
        self.assertEqual(result['stages_total'], 1)
        self.assertNotIn('head_target_deg', result)
        self.reader.head_control_status.assert_not_awaited()
        self.assertEqual([m[0] for m in self.sent], ['request_movej'])

    async def test_vr_conflict_blocks_before_arms(self):
        self.reader.head_control_status.side_effect = MoveError('VR enabled', False)
        with self.assertRaisesRegex(MoveError, 'VR enabled'):
            await self.start()
        self.assertEqual(self.sent, [])
        self.assertIsNone(self.arm.active)
        self.adapter._report_completion.assert_not_called()

    async def test_rejected_arm_does_not_start_head(self):
        self.reject = 'request_movej'
        with self.assertRaises(MoveError):
            await self.start()
        self.assertEqual([m[0] for m in self.sent], ['request_movej'])

    async def test_head_out_of_range_rejects_before_any_motion(self):
        self.q[14] = math.pi
        with self.assertRaises(MoveError):
            await self.start()
        self.assertEqual(self.sent, [])
        self.assertIsNone(self.arm.active)

    async def test_configuration_change_during_final_mode_check_blocks_head(self):
        async def change_configuration():
            if self.reader.head_control_status.await_count == 2:
                self.reader.configuration['state'] = 'pending'
            return {'vr_head_follow': False}

        self.reader.head_control_status.side_effect = change_configuration
        await self.terminal(await self.start(), 'error')
        self.assertEqual([m[0] for m in self.sent], ['request_movej'])

    async def test_stop_during_last_arm_blocks_head(self):
        accepted = await self.start()
        stop = await self.adapter.execute_tool('arm_control', {'action': 'stop'})
        self.assertTrue(stop['cancel_requested'])
        await self.terminal(accepted, 'error')
        self.assertEqual([m[0] for m in self.sent], ['request_movej'])

    async def test_stop_during_final_vr_probe_blocks_moveh(self):
        checking, release = asyncio.Event(), asyncio.Event()

        async def probe():
            if self.reader.head_control_status.await_count == 2:
                checking.set()
                await release.wait()
            return {'vr_head_follow': False}

        self.reader.head_control_status.side_effect = probe
        accepted = await self.start()
        await asyncio.wait_for(checking.wait(), 2)
        stop = await self.adapter.execute_tool('arm_control', {'action': 'stop'})
        release.set()
        self.assertTrue(stop['cancel_requested'])
        await self.terminal(accepted, 'error')
        self.assertEqual([m[0] for m in self.sent], ['request_movej'])

    async def test_head_ack_is_not_arrival(self):
        self.freeze_head = True
        result = await self.terminal(await self.start(), 'error')
        self.assertEqual(result['error_code'], 'target_not_reached')
        self.assertEqual(result['completed_stages'], 1)
        self.assertEqual([m[0] for m in self.sent], ['request_movej', 'request_moveh'])

    async def test_head_rejected_no_retry(self):
        self.reject = 'request_moveh'
        result = await self.terminal(await self.start(), 'error')
        self.assertEqual(result['error_code'], 'vendor_rejected')
        self.assertEqual([m[0] for m in self.sent], ['request_movej', 'request_moveh'])

    async def test_arm_drift_during_head_motion_cannot_complete(self):
        self.drift_arm = True
        result = await self.terminal(await self.start(), 'error')
        self.assertEqual(result['completed_stages'], 1)
        self.assertIn('posture', result['error'])
