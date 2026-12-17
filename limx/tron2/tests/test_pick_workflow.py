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
from pick_place.press_button import PressButtonPlugin
from test_pick_geometry import profile

RECOVER = dict(action='recover', confirm_recovery=True)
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
        self.inputs = Mock(side='left', epoch=1, handles=['active'])
        self.inputs.identity.return_value = 'private'
        self.inputs.info.return_value = {'fresh': True}
        self.inputs.snapshot = AsyncMock(side_effect=self.capture)
        self.config = Mock(return_value={'arm': 'left', 'secret': 'private'})
        self.commands = []
        self.motion = SimpleNamespace(motion_sent=False, motion_blocked=False, settle_cancel=AsyncMock(),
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
        self.assertEqual(schema['x-action-params']['recover']['params'], ['confirm_recovery'])
        props = schema['properties']
        self.assertIn('recover', props['action']['enum'])
        self.assertIs(props['confirm_recovery']['const'], True)
        self.assertEqual(props['observation_id']['maxLength'], 128)
        for axis in ('delta_x', 'delta_y'):
            self.assertEqual((props[axis]['minimum'], props[axis]['maximum']), (-1500, 1500))
        for args in (dict(BY, delta_y=-1501), dict(BY, observation_id='x' * 129)):
            self.assertEqual((await self.reject(args))['code'], 'INVALID_ARGUMENTS')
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

    async def test_config_is_instance_only_and_not_a_model_action(self):
        common = {'observation_q', 'table_z_m', 'table_z_min_m', 'speed', 'force'}
        for card, extra in [(self.card, {'grasp_offset_m', 'approach_m', 'lift_m', 'open_mm', 'close_mm'}),
                            (PressButtonPlugin(self.adapter), {'press_offset_m', 'press_close_mm'})]:
            tool = card.tool()
            schema, action = tool['configSchema'], tool['inputSchema']
            self.assertEqual(schema['type'], 'object')
            self.assertIs(schema['additionalProperties'], False)
            self.assertNotIn('required', schema)
            self.assertNotIn('config', action['properties']['action']['enum'])
            self.assertNotIn('config', action['x-action-params'])
            self.assertEqual(set(schema['properties']), common | extra)
            for key, field in schema['properties'].items():
                self.assertEqual(field['scope'], 'instance')
                self.assertEqual(field['type'], 'string' if key == 'observation_q' else 'number')
                self.assertNotIn('default', field)
                self.assertTrue(field['title'] and field['description'])
                self.assertEqual(field.get('advanced', False), key in {
                    'speed', 'force', 'approach_m', 'lift_m', 'open_mm', 'close_mm', 'press_close_mm'})
            for key in ('arm', 'accid', 'firmware', 'camera_serial', 'T_tcp_from_color', 'depth_scale_m',
                        'rgb_intrinsics', 'depth_intrinsics', 'depth_to_color', 'accepted_for_robot_motion',
                        'unknown', 'camera_info'):
                result = await card.dispatch({'action': 'config', key: None})
                self.assertEqual((result['state'], result['code']), ('error', 'INVALID_CONFIG'))
            for attr, value, code in [('active', {}, 'ACTION_IN_PROGRESS'), ('blocked', True, 'MOTION_BLOCKED'),
                                      ('closed', True, 'MOTION_BLOCKED')]:
                with patch.object(card, attr, value):
                    result = await card.dispatch(dict(action='config', speed=50))
                    self.assertEqual(result['code'], code)
            self.assertFalse(card.overrides or self.commands)

    async def test_offline_config_replay_validates_without_robot(self):
        self.config.reset_mock()
        q = profile()['observation_q']
        with patch('pick_place.geometry._read_profile', side_effect=ValueError('not mounted')):
            await self.call({'action': 'stop'})
            replay = dict(action='config', observation_q=', '.join(map(str, q)), speed=20, force=30,
                          instance_id='card', _trace_id='trace')
            result = await self.call(replay)
            self.assertEqual(result, dict(ok=True, state='idle', motion_sent=False,
                                          config=dict(observation_q=q, speed=20, force=30)))
            self.assertTrue(all(type(a) is float for a in result['config']['observation_q']))
            self.assertEqual(await self.call(dict(action='config', observation_q=q)), result)
            for bad in [dict(speed=True), dict(force=101), dict(speed='2'), dict(open_mm=float('nan')),
                        dict(lift_m=float('inf')), dict(table_z_m=-1), dict(table_z_min_m=.51),
                        dict(table_z_m=.1, table_z_min_m=.104), dict(observation_q=q[:-1]),
                        dict(observation_q='0,1'), dict(observation_q=[True, *q[1:]]),
                        dict(observation_q=[99, *q[1:]]), dict(observation_q=[*q, 0]),
                        dict(observation_q=[float('nan'), *q[1:]]), dict(press_offset_m=0)]:
                self.assertEqual((await self.reject(dict(action='config', **bad)))['code'], 'INVALID_CONFIG')
            self.assertEqual(self.card.overrides, result['config'])
            cleared = await self.call(dict(action='config', observation_q='  ', force=None, speed=''))
            self.assertEqual(cleared['config'], {})
        self.config.assert_not_called()
        self.assertFalse(self.commands)

    async def test_config_change_alone_invalidates_this_photo(self):
        with patch('pick_place.geometry._read_profile', return_value=profile()):
            update = dict(action='config', open_mm=50, close_mm=10)
            self.assertEqual((await self.call(update))['state'], 'ready')
            await self.finish(OBSERVE)
            obs = self.card.observation
            await self.call(update)
            for bad in (dict(close_mm=47), dict(grasp_offset_m=-.06), dict(table_z_m=-.021)):
                result = await self.reject(dict(action='config', speed=30, **bad))
                self.assertEqual(result['code'], 'INVALID_CONFIG')
            self.assertIs(self.card.observation, obs)
            self.assertEqual(self.card.overrides, dict(open_mm=50, close_mm=10))
            await self.call(dict(action='config', speed=30))
            self.assertIsNone(self.card.observation)
            self.assertEqual((await self.reject(BY))['code'], 'OBSERVATION_REQUIRED')
            self.assertEqual(self.commands, ['observe'])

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
        self.config.return_value = {'arm': 'left', 'changed': True}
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
        self.motion.verify_observation.side_effect = lambda _: setattr(self.inputs, 'side', 'right')
        self.assertFalse((await self.finish(BY, 'error'))['motion_sent'])
        self.assertEqual(self.commands, ['observe'])

    async def test_consumed_photo_ignores_stream_jitter_but_not_lost_admission(self):
        def jitter(_):
            self.inputs.identity.return_value = object()
            self.depth.generation += 1

        for action in (TO, BY):
            await self.finish(OBSERVE)
            self.motion.verify_observation.side_effect = jitter
            await self.finish(action)
            self.motion.verify_observation.side_effect = None

        for obj, attr, value in ((self.inputs, 'handles', []), (self.inputs, 'epoch', 2),
                                 (self.reader.ws, 'closed', True), (self.reader, 'connected', False),
                                 (self.config, 'return_value', {'arm': 'left', 'changed': True})):
            with self.subTest(attr=attr):
                await self.finish(OBSERVE)
                count = len(self.commands)
                old = getattr(obj, attr)
                self.motion.verify_observation.side_effect = lambda _: setattr(obj, attr, value)
                self.assertFalse((await self.finish(BY, 'error'))['motion_sent'])
                self.assertEqual(len(self.commands), count)
                setattr(obj, attr, old)
                self.motion.verify_observation.side_effect = None

    async def test_cancel_before_worker_and_close(self):
        ack = await self.call(OBSERVE)
        await self.reject(OBSERVE)
        await self.reject(START)
        await self.reject(RECOVER)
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
            self.motion.motion_sent = self.motion.holding_object_possible = self.motion.motion_blocked = True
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

    async def test_canvas_metadata_only_on_lifecycle(self):
        fields = dict(input_topics=START['input_topics'], input_topic=START['input_topics'][0],
                      camera_info={'serial': 'untrusted'})
        for action in ('start', 'info', 'stop'):
            result = await self.call(dict(action=action, **fields))
            self.assertNotEqual(result['state'], 'error')
            self.assertNotIn('untrusted', json.dumps(result))
        self.assertNotIn('camera_info', self.inputs.start.call_args.args[0])
        reader, resolve = self.config.call_args.args
        self.assertIs(reader, self.reader)
        self.assertIs(resolve('left'), self.depth.camera_meta.return_value)
        for args in (OBSERVE, TO, BY, RECOVER, dict(action='cancel')):
            for k, v in fields.items():
                self.assertEqual((await self.reject(dict(args, **{k: v})))['code'], 'INVALID_ARGUMENTS')

    async def test_recover_requires_confirmation_and_fresh_read_only_check(self):
        await self.reject(RECOVER)
        self.report.return_value = False
        await self.finish(OBSERVE)
        owner = self.card.active
        await self.call(dict(action='stop'))
        for value in (1, 'true', False, None):
            await self.reject(dict(RECOVER, confirm_recovery=value))
        await self.reject(dict(action='recover'))
        self.config.side_effect = ValueError('No camera or profile')
        self.adapter.pick_busy_reason.return_value = 'No ACP'
        with patch('pick_place.Motion') as constructor:
            constructor.side_effect = ValueError('Different robot')
            await self.reject(RECOVER)
            constructor.side_effect = None
            verify = constructor.return_value.verify_stopped = AsyncMock(side_effect=ValueError('Moving'))
            await self.reject(RECOVER)
            self.assertTrue(self.card.blocked)
            self.assertIs(self.card.active, owner)
            verify.side_effect = None
            result = await self.call(RECOVER)
            self.assertEqual(constructor.call_args.args[:2], (self.reader, owner['binding'][0]))
            self.assertFalse(constructor.call_args.args[2].is_set())
            self.assertEqual(verify.await_count, 2)
        self.assertEqual(result['state'], 'idle')
        self.assertNotIn('action_id', result)
        self.assertTrue(result['ok'] and result['observation_required'])
        self.assertFalse(result['motion_sent'] or result['recovery_required'] or result['grasp_verified'])
        self.assertIsNone(self.card.active)
        self.assertIsNone(self.card.observation)
        self.report.assert_awaited_once()
        self.assertEqual(self.commands, ['observe'])

    async def test_recovery_cannot_bypass_cancel_stop_or_close(self):
        self.report.return_value = False
        await self.finish(OBSERVE)
        for action in ('cancel', 'stop', 'close'):
            entered, release = asyncio.Event(), asyncio.Event()

            async def waiting():
                entered.set()
                await release.wait()

            with patch('pick_place.Motion') as constructor:
                constructor.return_value.verify_stopped = waiting
                recovery = asyncio.create_task(self.call(RECOVER))
                await asyncio.wait_for(entered.wait(), 1)
                await self.reject(RECOVER)
                await self.reject(OBSERVE)
                if action == 'close':
                    await self.card.close()
                else:
                    await self.call(dict(action=action))
                self.assertTrue(constructor.call_args.args[2].is_set())
                release.set()
                self.assertEqual((await recovery)['state'], 'error')
                self.assertTrue(self.card.blocked)
                self.assertIsNotNone(self.card.active)
        await self.reject(RECOVER)
        self.report.assert_awaited_once()

    async def cancel_during_motion(self):
        async def moving():
            self.motion.motion_sent = self.motion.motion_blocked = True
            await self.call(dict(action='cancel'))
            raise asyncio.CancelledError

        self.motion.observe.side_effect = moving
        return await self.finish(OBSERVE, 'cancelled')

    async def test_cancel_unlock_requires_settle_and_acp_success(self):
        async def settled():
            self.motion.motion_blocked = False

        async def report(*args):
            self.assertIsNotNone(self.card.active)
            self.assertEqual(self.card.active['state'], 'reporting')
            await self.reject(RECOVER)
            await self.reject(OBSERVE)
            return True

        self.motion.settle_cancel.side_effect = settled
        self.report.side_effect = report
        result = await self.cancel_during_motion()
        self.assertFalse(result['recovery_required'])
        self.motion.settle_cancel.assert_awaited_once()
        self.assertIsNone(self.card.active)
        self.report.side_effect = None
        self.report.return_value = False
        await self.cancel_during_motion()
        self.assertTrue(self.card.blocked)
        await self.reject(OBSERVE)

    async def test_unknown_ack_or_settle_failure_retains_owner(self):
        self.motion.settle_cancel.side_effect = ValueError('ACK unknown')
        result = await self.cancel_during_motion()
        self.assertTrue(result['recovery_required'] and self.card.blocked)
        await self.reject(OBSERVE)

    async def test_deadline_is_not_normal_cancellation(self):
        async def timeout():
            self.motion.motion_sent = self.motion.motion_blocked = True
            await self.cancel.wait()
            raise asyncio.CancelledError

        self.motion.observe.side_effect = timeout
        with patch('pick_place.ACP_TIMEOUT', 60):
            result = await self.finish(OBSERVE, 'error')
        self.assertTrue(result['recovery_required'] and self.card.blocked)
        self.motion.settle_cancel.assert_not_awaited()

    async def test_peer_fault_after_first_send_stops_remaining_steps(self):
        async def moving():
            await self.observe()
            self.inputs.identity.return_value = 'moving camera'
            self.motion.before_send()  # No stationary image requirement during motion.
            self.commands.append('second')
            self.adapter.pick_busy_reason.return_value = 'Peer fault'
            self.motion.before_send()
            self.commands.append('unexpected')

        self.motion.observe.side_effect = moving
        result = await self.finish(OBSERVE, 'error')
        self.assertTrue(result['motion_sent'])
        self.assertEqual(self.commands, ['observe', 'second'])
