"""Adapter integration on one asyncio loop. No robot, DDS or network."""
import asyncio
import json
import os
from pathlib import Path
import ssl
import time
from types import SimpleNamespace
import unittest
from unittest.mock import AsyncMock, MagicMock, Mock, patch

import yaml
from test_sensors import info, settings
from device import Adapter

ROOT = Path(__file__).resolve().parents[1]
PICK = 'vision_pick_and_drop'


class PickAdapterTests(unittest.IsolatedAsyncioTestCase):
    def setUp(self):
        env = patch.dict(os.environ, AGENT_CORE_URL='https://core.invalid', TRON2_BRIDGE_HOST='')
        env.start()
        self.addCleanup(env.stop)
        self.session = MagicMock(closed=False)
        self.bus = []
        plugins = yaml.safe_load((ROOT / 'config.yaml').read_text())['plugins']
        cards = [k for k, v in plugins.items() if v['enabled']]
        self.a = Adapter(self.bus.append, settings(enabled_cards=cards, serial=''), session=self.session)
        self.a.core_ssl = ssl.SSLContext(ssl.PROTOCOL_TLS_CLIENT)

    def test_strict_tool_schemas_declare_core_metadata(self):
        metadata = {'instance_id', '_trace_id'}
        for tool in self.a.tools():
            schema = tool['inputSchema']
            if schema.get('additionalProperties') is False:
                with self.subTest(tool=tool['name']):
                    self.assertLessEqual(metadata, schema['properties'].keys())
                    self.assertTrue(metadata.isdisjoint(schema.get('required', [])))

    async def test_catalog_and_depth_lifecycle_are_read_only(self):
        a = self.a
        cards = yaml.safe_load((ROOT / 'driver.yaml').read_text())['cards']
        tools = {t['name']: t for t in a.tools()}
        self.assertEqual(len(a.tools()), len(cards))
        self.assertEqual({k: v['type'] for k, v in tools.items()}, {c['name']: c['type'] for c in cards})
        self.assertEqual(tools[PICK]['type'], 'actuator')
        self.assertFalse(a.health_data()['read_only'])
        self.assertIs(a.publisher, self.bus)
        for side in ('left', 'right'):
            name = 'camera_' + side + '_depth'
            expected = [{'topic': '/limx_tron2/' + name, 'format': 'image/depth-zlib'}]
            self.assertEqual(tools[name]['topic_out'], expected)
            self.assertEqual((await a.execute_tool(name, {}))['topic_out'], expected)
            with self.assertRaises(ValueError):
                await a.execute_tool(name, {'action': 'start'})
            self.assertEqual((await a.execute_tool(name, {'action': 'stop'}))['state'], 'idle')
        self.assertFalse(self.bus)
        self.assertFalse(self.session.mock_calls)
        a.enabled.remove(PICK)
        with self.assertRaisesRegex(ValueError, 'Unknown tool'):
            await a.execute_tool(PICK, {'action': 'observe', 'confirm_motion': True})

    async def test_three_inputs_lifecycle_and_mcp_rejections(self):
        a = self.a
        ports = next(t for t in a.tools() if t['name'] == PICK)['topic_in']
        self.assertEqual({p['format'] for p in ports}, {'image/depth-zlib', 'image/jpeg', 'data/json'})
        args = {'action': 'start', 'input_topics': [p['topic'] for p in ports]}
        with patch('pick_place.ObservationInputs') as inputs, patch('pick_place.load_config', return_value={}):
            result = await a.execute_tool(PICK, args)
            inputs.assert_called_once_with(self.bus, require_objects=True)
            inputs.return_value.start.assert_called_once_with(args)
            self.assertEqual(result['topic_in'], ports)
            await a.execute_tool(PICK, {'action': 'stop'})
            inputs.return_value.stop.assert_called_once()
        for args in ({'action': 'observe'}, {'action': 'info', '_trace_id': 'x' * 129},
                     {'action': 'config', 'accepted_for_robot_motion': True}):
            request = SimpleNamespace(json=AsyncMock(return_value={'jsonrpc': '2.0', 'id': 1,
                'method': 'tools/call', 'params': {'name': PICK, 'arguments': args}}))
            result = json.loads((await a.rpc(request)).text)['result']
            self.assertTrue(result['isError'])
            self.assertIs(json.loads(result['content'][0]['text'])['motion_sent'], False)
        self.assertIsNone(a.pick_place.active)

    async def test_pick_fault_blocks_every_motor_path_but_not_stop(self):
        a = self.a
        a.enabled.extend(a.grippers)
        a.pick_place.active = {'state': 'blocked_requires_operator_check', 'cancel': asyncio.Event()}
        a.arm_servo.preempt = AsyncMock()
        for name, args in [
                ('arm_control', dict(action='move', joint=[0.] * 14)), ('pose', dict(pose='wave')),
                ('move_head', dict(pitch_deg=0, yaw_deg=0)), ('loco_leg', dict(action='stand_up')),
                ('gripper', dict(side='left', opening_mm=50, speed=50, force=30)),
                ('gripper_left', dict(action='close', speed=10, force=30)),
                ('gripper_right', dict(action='recover')), ('head_visual_follow', dict(action='follow')),
                ('head_visual_follow', dict(action='not_follow', non_follow_action='reset'))]:
            with self.subTest(name=name, args=args), self.assertRaisesRegex(ValueError, 'Vision'):
                await a.execute_tool(name, args)
        a.arm_servo.preempt.assert_not_awaited()
        self.assertIn(a.pick_place, a.head.peers)
        self.assertIn(a.pick_place, a.motion.peers)
        for owner in a.grippers.values():
            self.assertIs(owner.peer.active, a.pick_place.active)
        a.arm_servo.publisher = Mock()
        with self.assertRaisesRegex(ValueError, '视觉抓放'):
            await a.execute_tool('loco_servo_arm', {'action': 'start', 'input_topic': '/ctrl'})
        a.arm_servo.running = a.arm_servo.paused = True
        with self.assertRaisesRegex(ValueError, '视觉抓放'):
            await a.execute_tool('loco_servo_arm', {'action': 'resume'})
        await a.execute_tool('loco_servo_arm', {'action': 'stop'})
        await a.execute_tool(PICK, {'action': 'cancel'})
        self.assertTrue(a.pick_place.active['cancel'].is_set())

    async def test_busy_through_preemption_and_follow_preparation_even_on_cancel(self):
        a = self.a
        entered, release, preparing = asyncio.Event(), asyncio.Event(), asyncio.Event()

        async def preempt():
            entered.set()
            await release.wait()

        async def follow(_):
            preparing.set()
            await asyncio.Event().wait()

        a.follow_runtime = SimpleNamespace(call=follow, info=lambda: {'state': 'paused'})
        a.arm_servo.preempt = preempt
        task = asyncio.create_task(a.execute_tool('head_visual_follow', {'action': 'follow'}))
        try:
            await asyncio.wait_for(entered.wait(), 1)
            self.assertTrue(a.pick_busy_reason())
            release.set()
            await asyncio.wait_for(preparing.wait(), 1)
            self.assertTrue(a.pick_busy_reason())
        finally:
            task.cancel()
            await asyncio.gather(task, return_exceptions=True)
        self.assertIsNone(a.pick_busy_reason())
        a.follow_runtime.info = lambda: {'state': 'resetting'}
        self.assertTrue(a.pick_busy_reason())

    async def test_pause_joins_old_stream_before_resume_or_pick(self):
        a = self.a
        servo = a.arm_servo
        servo.running = True
        servo._feedback = Mock()
        started, joining, release = asyncio.Event(), asyncio.Event(), asyncio.Event()

        async def writer():
            started.set()
            try:
                await asyncio.Event().wait()
            finally:
                joining.set()
                await release.wait()

        self.assertTrue(a.pick_busy_reason())
        servo.output_task = asyncio.create_task(writer())
        await asyncio.wait_for(started.wait(), 1)
        pause = asyncio.create_task(servo.call({'action': 'pause'}))
        await asyncio.wait_for(joining.wait(), 1)
        resume = asyncio.create_task(servo.call({'action': 'resume'}))
        try:
            await asyncio.sleep(0)
            self.assertFalse(resume.done())
            self.assertTrue(servo.paused)
            self.assertTrue(a.pick_busy_reason())
        finally:
            release.set()
            await asyncio.gather(pause, resume)
            await servo.close()
        self.assertIsNone(a.pick_busy_reason())

    def test_owners_and_pending_commands_block_admission_not_own_guard(self):
        a = self.a
        self.assertIsNone(a.pick_busy_reason())
        for owner in (a.motion, a.head, *a.grippers.values()):
            with patch.object(owner, 'active', {'state': 'reporting'}):
                self.assertTrue(a.pick_busy_reason())
        for key in ('waiting', 'recovering', 'pose_step', 'handover_cancel'):
            with patch.object(a.grippers['gripper_right'], key, True):
                self.assertTrue(a.pick_busy_reason())
        a.reader.move_pending = ('guid', object())
        self.assertTrue(a.pick_busy_reason())
        a.pick_place.active = {'state': 'observing'}
        a.reader._pose_servo = {'job': {'motion_tool': PICK}}
        self.assertIsNone(a.pick_busy_reason())
        a.reader._pose_servo = {'job': {'motion_tool': 'pose'}}
        self.assertTrue(a.pick_busy_reason())

    async def test_tls_required_on_admission_and_rechecked_at_callback(self):
        a = self.a
        ctx = a.core_ssl
        self.assertIsNone(a.pick_busy_reason())
        response = self.session.post.return_value.__aenter__.return_value
        response.status = 200
        response.json = AsyncMock(return_value={'ok': True, 'action_id': 'id'})
        self.assertTrue(await a._report_completion(PICK, 'id', 'completed', {}))
        self.assertIs(self.session.post.call_args.kwargs['ssl'], ctx)
        self.assertFalse(self.session.post.call_args.kwargs['allow_redirects'])
        self.session.reset_mock()
        for url in ('http://core.invalid', 'https:///missing', 'https://user@core.invalid'):
            with patch.dict(os.environ, AGENT_CORE_URL=url):
                self.assertIn('HTTPS', a.pick_busy_reason())
                self.assertFalse(await a._report_completion(PICK, 'id', 'completed', {}))
        ctx.check_hostname = False
        for invalid in (ctx, True, False, None):
            a.core_ssl = invalid
            self.assertIn('HTTPS', a.pick_busy_reason())
            self.assertFalse(await a._report_completion(PICK, 'id', 'completed', {}))
        a.core_ssl = ssl.SSLContext(ssl.PROTOCOL_TLS_CLIENT)
        self.session.closed = True
        self.assertIn('HTTPS', a.pick_busy_reason())
        self.assertFalse(await a._report_completion(PICK, 'id', 'completed', {}))
        self.session.post.assert_not_called()

    async def test_pick_requires_explicit_matching_ack_without_changing_legacy_acp(self):
        response = self.session.post.return_value.__aenter__.return_value
        response.status = 200
        with patch('device.asyncio.sleep', new=AsyncMock()):
            for body in ({'ok': True, 'action_id': 'other'}, {'ok': True}):
                response.json = AsyncMock(return_value=body)
                self.assertFalse(await self.a._report_completion(PICK, 'id', 'completed', {}))
        self.a.core_ssl = True
        self.assertTrue(await self.a._report_completion('arm_control', 'id', 'completed', {}))

    async def test_relearned_robot_cannot_reuse_observation_even_with_same_inputs(self):
        a = self.a
        a.reader.accept_info(info())
        a.reader.ws = SimpleNamespace(closed=False)
        a.pick_place.observation = dict(ws=a.reader.ws, binding='same', expires=time.monotonic() + 30, result={})
        a.reader.disconnect('offline')
        a.reader.accept_info(info('DACH_TRON2A_ANOTHER'))
        a.reader.ws = SimpleNamespace(closed=False)
        with patch.object(a.pick_place, '_binding', return_value='same'), patch('pick_place.load_config', return_value={}):
            self.assertTrue((await a.execute_tool(PICK, {'action': 'info'}))['observation_required'])
        self.assertIsNone(a.pick_place.observation)
