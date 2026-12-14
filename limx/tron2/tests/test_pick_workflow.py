"""Offline pick-place scheduling tests. No network, ROS or real robot."""
import asyncio
import json
import sys
import threading
import time
import unittest
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import AsyncMock, Mock, patch

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
import pick_place as pick

OBSERVE = dict(action='observe', confirm_motion=True)
BY = dict(action='grab_by', confirm_motion=True, start_point_x=0, start_point_y=0, delta_x=40, delta_y=0)
TO = dict(action='grab_to', confirm_motion=True, start_point_x=0, start_point_y=0,
          target_point_x=.3, target_point_y=-.1)
START = dict(action='start', input_topics=[item['topic'] for item in pick.TOPIC_IN])


class WorkflowTests(unittest.IsolatedAsyncioTestCase):
    async def asyncSetUp(self):
        self.rgb, self.depth = Mock(epoch=1, generation=1), Mock(epoch=1, generation=1)
        self.rgb.info.return_value = self.depth.info.return_value = {'available': True}
        self.depth.camera_meta.return_value = {'serial': 'private'}
        self.reader = SimpleNamespace(connected=True, ws=SimpleNamespace(closed=False),
                                      configuration={'mode': 'upper_limb'})
        self.report = AsyncMock(return_value=True)
        self.adapter = SimpleNamespace(reader=self.reader, publisher=object(), cameras={'camera_left': self.rgb},
                                       depth_cameras={'camera_left_depth': self.depth},
                                       _report_completion=self.report, pick_busy_reason=Mock(return_value=None))
        self.inputs = Mock()
        self.inputs.identity.return_value = 'private'
        self.inputs.info.return_value = {'fresh': True}
        self.inputs.snapshot = AsyncMock(side_effect=self.capture)
        self.config = Mock(return_value={'secret': 'private'})
        self.commands = []
        self.motion = SimpleNamespace(motion_sent=False, motion_blocked=False, recovery_required=False,
                                      holding_object_possible=False, verify_observation=AsyncMock(),
                                      observe=AsyncMock(side_effect=self.observe), transfer=AsyncMock(side_effect=self.transfer))
        self.loop_thread = threading.get_ident()
        self.plan = Mock(return_value=[('grasp', 'close'), ('release', 'open')])
        self.patches = patch.multiple(pick, ObservationInputs=Mock(return_value=self.inputs),
                                      Motion=Mock(side_effect=self.new_motion), load_config=self.config,
                                      align_depth=self.align, plan_transfer=self.plan)
        self.patches.start()
        self.addCleanup(self.patches.stop)
        self.card = pick.PickPlacePlugin(self.adapter)
        self.addAsyncCleanup(self.card.close)
        self.call = self.card.dispatch
        self.assertEqual((await self.call(START))['state'], 'ready')

    def new_motion(self, reader, cfg, cancel):
        self.motion.motion_sent = False
        self.cancel = cancel
        return self.motion

    async def observe(self):
        self.motion.before_send()
        self.motion.motion_sent = True
        self.commands.append('observe')
        self.settled = time.time()
        return dict(tcp=[0] * 7, right_tcp=[0] * 7, q=[0] * 14)

    async def capture(self, after, cancel):
        self.assertGreaterEqual(after, self.settled)
        self.assertIs(cancel, self.cancel)
        return dict(rgb=b'private', depth=b'private', rgb_size=(4, 3), objects=[{'name': 'cup'}],
                    synchronization={'rgb_timestamp': time.time()})

    def align(self, depth, size, cfg):
        self.assertNotEqual(threading.get_ident(), self.loop_thread)
        return b'private'

    async def transfer(self, obs, steps):
        await self.motion.verify_observation(obs)
        self.motion.before_send()
        self.motion.motion_sent = True
        self.commands.extend(command for _, command in steps)

    async def finish(self, args, status='completed'):
        count = self.report.await_count
        ack = await self.call(args)
        self.assertEqual(ack['state'], 'running', ack)
        await self.card.task
        self.assertEqual(self.report.await_count, count + 1)
        name, action_id, actual, result = self.report.await_args.args
        self.assertEqual((name, action_id, actual), ('vision_pick_and_drop', ack['action_id'], status))
        self.assertIs(result['ok'], status == 'completed')
        self.assertNotIn('private', json.dumps([result, await self.call({'action': 'info'})]))
        return result

    async def reject(self, args):
        count = self.report.await_count
        result = await self.call(args)
        self.assertEqual(result['state'], 'error', result)
        self.assertIs(result['motion_sent'], False)
        self.assertNotIn('action_id', result)
        self.assertEqual(self.report.await_count, count)
        return result

    async def test_discovery_confirmation_and_independent_cancel(self):
        tool = self.card.tool()
        self.assertEqual(tool['type'], 'actuator')
        schema = tool['inputSchema']
        self.assertIs(schema['x-is-dangerous'], True)
        self.assertIn('arm_l', schema['x-resource'])
        self.assertEqual(schema['x-completion']['actions'], ['observe', 'grab_to', 'grab_by'])
        self.assertEqual(schema['x-action-params']['cancel']['params'], [])
        for hook in ('on_interrupt_motion', 'on_interrupt_all'):
            self.assertEqual(schema['x-hooks'][hook], {'action': 'cancel'})
        for args in (OBSERVE, TO, BY):
            for value in (1, 1.0, 'true', False, None):
                result = await self.reject(dict(args, confirm_motion=value))
                self.assertEqual(result['code'], 'CONFIRMATION_REQUIRED')
        await self.reject(dict(OBSERVE, arm='right'))
        await self.reject(dict(BY, target_point_x=1))
        await self.reject(BY)
        self.assertEqual((await self.call({'action': 'cancel'}))['state'], 'idle')
        self.assertFalse(self.commands)

    async def test_start_without_profile_and_refuse_unready(self):
        self.config.side_effect = ValueError('Missing calibration')
        info = await self.call(START)
        self.assertEqual(info['state'], 'ready')
        self.assertEqual(info['config_error'], 'Missing calibration')
        await self.reject(OBSERVE)
        self.config.side_effect = None
        self.adapter.pick_busy_reason.return_value = 'Servo active'
        await self.reject(OBSERVE)
        self.adapter.pick_busy_reason.return_value = None
        self.reader.connected = False
        await self.reject(OBSERVE)
        self.reader.connected = True
        self.reader.configuration['mode'] = 'wheel_foot'
        await self.reject(OBSERVE)
        self.reader.configuration['mode'] = 'upper_limb'
        self.depth.camera_meta.return_value = None
        await self.reject(OBSERVE)
        self.depth.camera_meta.return_value = {}
        self.inputs.require_ready.side_effect = ValueError('stale')
        await self.reject(OBSERVE)
        self.assertFalse(self.commands)

    async def test_single_use_photo_and_matching_id(self):
        observed = await self.finish(OBSERVE)
        self.assertEqual(observed['objects'], [{'name': 'cup'}])
        self.motion.verify_observation.assert_awaited_once()
        await self.reject(dict(TO, observation_id='stale'))
        used = await self.finish(dict(TO, observation_id=observed['observation_id']))
        self.assertEqual(used['observation_id'], observed['observation_id'])
        self.assertTrue(used['observation_required'])
        self.assertFalse(used['grasp_checked'])
        await self.reject(BY)
        fresh = await self.finish(OBSERVE)
        self.assertNotEqual(fresh['observation_id'], observed['observation_id'])
        await self.finish(BY)
        self.assertEqual(self.commands, ['observe', 'close', 'open'] * 2)
        self.assertEqual(len({c.args[1] for c in self.report.await_args_list}), 4)

    async def test_expiry_rebinding_and_drift_invalidate(self):
        await self.finish(OBSERVE)
        self.card.observation['expires'] = time.monotonic()
        await self.reject(BY)
        await self.finish(OBSERVE)
        self.reader.ws = SimpleNamespace(closed=False)
        await self.reject(BY)
        await self.finish(OBSERVE)
        self.rgb.generation += 1
        await self.reject(BY)
        await self.finish(OBSERVE)
        self.depth.generation += 1
        await self.reject(BY)
        await self.finish(OBSERVE)
        self.config.return_value = {'changed': True}
        await self.reject(BY)
        await self.finish(OBSERVE)
        self.motion.verify_observation.side_effect = ValueError('private')
        self.assertFalse((await self.finish(BY, 'error'))['motion_sent'])
        await self.reject(BY)
        self.assertNotIn('close', self.commands)

    async def test_revalidate_after_admission_and_again_before_first_send(self):
        ack = await self.call(OBSERVE)
        self.inputs.identity.return_value = 'changed'
        await self.card.task
        self.assertEqual(self.report.await_args.args[1:3], (ack['action_id'], 'error'))
        self.assertFalse(self.commands)
        await self.finish(OBSERVE)
        self.motion.verify_observation.side_effect = lambda _: setattr(self.depth, 'generation', 5)
        self.assertFalse((await self.finish(BY, 'error'))['motion_sent'])
        self.assertEqual(self.commands, ['observe'])

    async def test_cancel_before_worker_and_close(self):
        ack = await self.call(OBSERVE)
        await self.reject(OBSERVE)
        await self.reject(START)
        await self.call({'action': 'cancel'})
        await self.card.close()
        self.assertEqual(self.report.await_args.args[1:3], (ack['action_id'], 'cancelled'))
        self.report.assert_awaited_once()
        await self.reject(OBSERVE)
        self.assertFalse(self.commands)

    async def test_cancel_holding_never_releases_or_resets_lock(self):
        await self.finish(OBSERVE)
        started = asyncio.Event()

        async def holding(obs, steps):
            self.motion.motion_sent = self.motion.holding_object_possible = True
            self.commands.append('close')
            started.set()
            await self.cancel.wait()
            raise asyncio.CancelledError

        self.motion.transfer.side_effect = holding
        await self.call(BY)
        await asyncio.wait_for(started.wait(), 1)
        self.assertTrue((await self.call({'action': 'info'}))['holding_object_possible'])
        for action in ('cancel', 'info', 'stop'):
            immediate = await self.call({'action': action})
            self.assertTrue(immediate['holding_object_possible'] and immediate['recovery_required'])
            self.assertFalse(immediate['grasp_verified'])
        self.assertEqual(self.report.await_count, 1)  # Only observe has reported.
        await self.card.task
        self.assertEqual(self.report.await_count, 2)
        _, _, status, result = self.report.await_args.args
        self.assertEqual(status, 'cancelled')
        self.assertTrue(result['holding_object_possible'] and result['recovery_required'])
        self.assertFalse(result['grasp_verified'])
        await self.call({'action': 'stop'})
        await self.reject(START)
        await self.reject(OBSERVE)
        self.assertIsNotNone(self.card.active)
        self.assertEqual(self.commands, ['observe', 'close'])

    async def test_failed_delivery_retains_owner_and_drops_photo(self):
        self.report.side_effect = OSError('private')
        await self.finish(OBSERVE)
        self.assertTrue(self.card.blocked)
        self.assertIsNone(self.card.observation)
        await self.reject(BY)
        self.report.assert_awaited_once()
