"""Real ControlSink + fake DDS/WebSocket; no robot motion or ROS required."""
import asyncio
from contextlib import contextmanager
import json
import math
import time
from types import SimpleNamespace
import unittest
from unittest.mock import AsyncMock, patch

from arm_servo import (
    ArmServoPlugin, Limiter, build_descriptor, MAX_VELOCITY, MAX_ACCELERATION,
    CONTROL_JOINT_NAMES, STATE_TOPIC,
    DEFAULT_MAX_OBS_AGE_MS, MAX_CONFIGURABLE_OBS_AGE_MS,
)
from common.control import parse_descriptor
from reset import ARM_NAMES
from skeleton import JOINT_NAMES
from state import configuration
from vendor import RobotReader, MoveError


def q0():
    return [0.] * 14 + [.12, -.2]


class Reader:
    def __init__(self):
        self.configuration = configuration('DACH_TRON2A_TEST')
        self.move_pending = self.head_pending = self._pose_servo = None
        self.sent = []
        self.gripper_sent = []
        self.q = q0()
        self.frozen = False
        self.age = .001
        self.stamp = 1.
        self.lease = 0
        self.connected = True

    def sample(self, name):
        base = {'accid': 'DACH_TRON2A_TEST', 'available': True, 'connected': True,
            'sample_status': 'recently_received', 'received_at': time.time(),
            'reception_age_seconds': self.age, 'measurement_time_verified': False}
        if name == 'robot_status':
            base['data'] = {'working_mode': 'developer_mode', 'working_mode_valid': True,
                'collision_enable_valid': True, 'collision_enable': True,
                'compliant_enable_valid': True, 'compliant_enable': False, 'motor': 'OK'}
        else:
            if not self.frozen:
                self.stamp += .001
            base['data'] = {'q': list(self.q), 'dq': [0.] * 16, 'tau': [0.] * 16,
                'names': list(JOINT_NAMES), 'robot_timestamp': self.stamp}
        return base

    @contextmanager
    def pose_feedback(self, interval=.1):
        self.lease += 1
        try:
            yield
        finally:
            self.lease -= 1

    @contextmanager
    def pose_servo(self, job):
        if self._pose_servo is not None:
            raise MoveError('busy', False)
        token = {'job': job, 'error': None}
        self._pose_servo = token
        try:
            yield token
        finally:
            self._pose_servo = None

    async def send_arm_servoj(self, q, token):
        assert self._pose_servo is token
        self.sent.append(list(q))
        self.q = list(q)

    async def send_arm_grippers(self, openings, token, *, force):
        assert self._pose_servo is token
        self.gripper_sent.append(tuple(openings))
        return {'result': 'success'}


class Bus:
    def has_topic(self, topic):
        return False

    def subscribe_json(self, topic, callback):
        self.callback = callback
        return object()

    def unsubscribe(self, subscription):
        self.removed = True


def plugin(dry=False):
    a = SimpleNamespace(reader=Reader(), motion=SimpleNamespace(active=None),
        head=SimpleNamespace(active=None), follow_runtime=None)
    p = ArmServoPlugin(a, {'dry_run': dry})
    p.publisher = Bus()
    return p


def message(seq=1, ttl=150, offset=.01):
    q = q0()
    q[0] = offset
    return {'schema': 'motus.control/1', 'seq': seq, 'stamp_ms': int(time.time()*1000),
        'obs_stamp_ms': int(time.time()*1000), 'ttl_ms': ttl, 'source': 'test',
        'priority': 50, 'mode': 'joint_position', 'dof': 18,
        'values': q[:7] + [.2] + q[7:14] + [.8] + q[14:]}


async def feed(p, msg):
    p.publisher.callback(json.dumps(msg))
    await asyncio.sleep(.015)


class ContractTests(unittest.TestCase):
    def test_descriptor_and_card_follow_r1_structure(self):
        d = parse_descriptor(build_descriptor())
        self.assertEqual(d.dof, 18)
        self.assertEqual(list(d.joint_names), list(CONTROL_JOINT_NAMES))
        t = plugin().get_tool()
        self.assertFalse(t['multiInstance'])
        self.assertEqual(t['topic_in'][0]['format'], 'control/joint')
        self.assertEqual(t['topic_out'], [{
            'topic': STATE_TOPIC,
            'format': 'state/joint',
            'desc': '18 维本体状态（左臂7+左夹爪1+右臂7+右夹爪1+头部2），与控制指令同序同单位',
        }])
        self.assertEqual(STATE_TOPIC, '/limx_tron2/servo/state')
        self.assertEqual(DEFAULT_MAX_OBS_AGE_MS, 300)
        self.assertEqual(MAX_CONFIGURABLE_OBS_AGE_MS, 5000)
        self.assertEqual(d.max_obs_age_ms, 300)
        self.assertEqual(set(t['inputSchema']['x-action-params']), {'pause', 'resume', 'config'})
        self.assertEqual(t['inputSchema']['x-action-params']['config']['params'],
                         ['dry_run', 'max_obs_age_ms', 'gripper_force', 'expected_hz'])
        for name, required in [('gripper_force', {'type': 'integer', 'minimum': 1, 'maximum': 100, 'default': 50}),
                               ('expected_hz', {'type': 'number', 'exclusiveMinimum': 0, 'maximum': 50, 'default': 30})]:
            for schema in ('inputSchema', 'configSchema'):
                self.assertLessEqual(required.items(), t[schema]['properties'][name].items())
        configured = ArmServoPlugin(plugin().adapter, {'gripper_force': 100, 'expected_hz': 12.5})
        self.assertEqual((configured.gripper_force, configured.descriptor.expected_hz), (100, 12.5))
        self.assertEqual(t['configSchema']['properties']['max_obs_age_ms']['default'], 300)
        self.assertEqual(t['configSchema']['properties']['max_obs_age_ms']['maximum'], 5000)
        self.assertIsNone(build_descriptor()['force_torque'])

    def test_max_obs_age_ms_validation_in_descriptor_and_init(self):
        self.assertEqual(build_descriptor(30, 3000)['rate']['max_obs_age_ms'], 3000)
        self.assertEqual(build_descriptor(30, 3000.0)['rate']['max_obs_age_ms'], 3000)
        self.assertEqual(build_descriptor(30, 1)['rate']['max_obs_age_ms'], 1)
        self.assertEqual(build_descriptor(30, 5000)['rate']['max_obs_age_ms'], 5000)
        adapter = SimpleNamespace(reader=Reader(), motion=SimpleNamespace(active=None),
            head=SimpleNamespace(active=None), follow_runtime=None)
        self.assertEqual(ArmServoPlugin(adapter, {'max_obs_age_ms': 3000}).max_obs_age_ms, 3000)
        self.assertEqual(ArmServoPlugin(adapter).max_obs_age_ms, 300)
        for bad in (True, False, 0, -1, -300, 0.5, 1500.5, float('nan'), float('inf'), float('-inf'), 5001, '300', None):
            with self.subTest(bad=bad):
                with self.assertRaises(ValueError):
                    build_descriptor(30, bad)
                with self.assertRaises(ValueError):
                    ArmServoPlugin(adapter, {'max_obs_age_ms': bad})

    def test_first_target_and_reversal_slew_are_bounded(self):
        limiter = Limiter([0.] * 16)
        previous, velocity = 0., 0.
        for n in range(600):
            target = [.2 if n < 300 else -.2] * 16
            q = limiter.step(target, 1/300)
            v = (q[0]-previous)*300
            self.assertLessEqual(abs(v), MAX_VELOCITY+1e-8)
            self.assertLessEqual(abs(v-velocity), MAX_ACCELERATION/300+1e-8)
            previous, velocity = q[0], v
        with self.assertRaises(ValueError):
            limiter.step([0.]*16, .1)
        with self.assertRaises(ValueError):
            Limiter([99.]*16)


class RuntimeTests(unittest.IsolatedAsyncioTestCase):
    async def asyncSetUp(self):
        self.p = plugin()

    async def asyncTearDown(self):
        await self.p.close()

    async def start(self):
        return await self.p.call({'action': 'start', 'input_topic': '/test/control'})

    async def test_preempt_reports_only_a_new_pause(self):
        self.assertIs(await self.p.preempt(), False)
        await self.start()
        self.assertIs(await self.p.preempt(), True)
        self.assertTrue(self.p.paused)
        self.assertIs(await self.p.preempt(), False)
        await self.p.call({'action': 'resume'})
        self.assertIs(await self.p.preempt(), True)

    async def test_start_stop_inert_and_restartable(self):
        with self.assertRaises(ValueError):
            await self.p.call({'action': 'start'})
        self.assertEqual((await self.start())['state'], 'ready')
        await asyncio.sleep(.025)
        self.assertEqual(self.p.reader.sent, [])
        self.assertEqual((await self.p.call({'action': 'stop'}))['state'], 'idle')
        await self.start()
        self.assertEqual(self.p.reader.sent, [])

    async def test_valid_stream_controls_head_and_cancels_on_pause(self):
        await self.start()
        m = message();m['values'][16] += .01;m['values'][17] -= .01
        await feed(self.p, m)
        self.assertGreater(len(self.p.reader.sent), 0)
        self.assertGreater(self.p.reader.sent[-1][14], q0()[14])
        self.assertLess(self.p.reader.sent[-1][15], q0()[15])
        self.assertLess(self.p.reader.sent[0][0], .001)
        await self.p.preempt()
        count = len(self.p.reader.sent)
        await feed(self.p, message(2))
        self.assertEqual(len(self.p.reader.sent), count)
        self.assertIsNone(self.p.reader._pose_servo)
        self.assertEqual(self.p.reader.lease, 0)
        await self.p.call({'action': 'resume'})
        await feed(self.p, message(3))
        self.assertGreater(len(self.p.reader.sent), count)

    async def test_bad_contract_expiry_and_sequence_never_replay(self):
        await self.start()
        for patch in ({'dof': 10}, {'mode': 'twist'}, {'stamp_ms': 1}, {'gripper': .5}, {'values': [99.]*14}):
            m = message();m.update(patch)
            await feed(self.p, m)
        self.assertEqual(self.p.reader.sent, [])
        await feed(self.p, message(10))
        self.assertGreater(len(self.p.reader.sent), 0)
        await feed(self.p, message(9))
        self.assertEqual(self.p.last_outcome['verdict'], 'dropped')
        await asyncio.sleep(.22)
        n = len(self.p.reader.sent)
        await asyncio.sleep(.04)
        self.assertEqual(len(self.p.reader.sent), n)
        self.assertIsNone(self.p.reader._pose_servo)

    async def test_constructed_under_lower_configuration_never_sends(self):
        self.p.reader.configuration = configuration('WF_TRON2A_TEST')
        await self.start()  # Wiring only, not a motor operation.
        await feed(self.p, message())
        self.assertEqual(self.p.reader.sent, [])
        self.assertEqual(self.p.last_outcome['verdict'], 'rejected')

    async def test_stale_feedback_and_owner_conflict(self):
        self.p.adapter.motion.active = {'state': 'moving'}
        with self.assertRaises(ValueError):
            await self.start()
        self.p.adapter.motion.active = None
        await self.start()
        self.p.reader.age = 1.
        await feed(self.p, message())
        self.assertEqual(self.p.reader.sent, [])

    async def test_dry_run_receives_but_never_sends(self):
        await self.p.close()
        self.p = plugin(True)
        await self.start()
        await feed(self.p, message())
        self.assertEqual(self.p.applied, 1)
        self.assertEqual(self.p.reader.sent, [])

    async def test_vendor_failure_stops_without_retry(self):
        await self.start()
        await feed(self.p, message())
        self.p.reader._pose_servo['error'] = 'vendor failed'
        await asyncio.sleep(.02)
        self.assertTrue(self.p.paused)
        count = len(self.p.reader.sent)
        await feed(self.p, message(2))
        self.assertEqual(len(self.p.reader.sent), count)
        self.assertIsNone(self.p.reader._pose_servo)

    async def test_stop_waits_for_inflight_writer(self):
        await self.start()
        begun = asyncio.Event()
        async def blocked(q, token):
            begun.set()
            await asyncio.sleep(10)
        self.p.reader.send_arm_servoj = blocked
        self.p.publisher.callback(json.dumps(message()))
        await asyncio.wait_for(begun.wait(), 1)
        await self.p.preempt()
        self.assertIsNone(self.p.reader._pose_servo)
        self.assertEqual(self.p.reader.lease, 0)

    async def test_invalid_force_or_hz_never_partially_applies_or_pauses(self):
        await self.start()
        for name, invalid in [('gripper_force', (None, True, 0, 101, 1.0, 15.5, '20', math.nan, math.inf)),
                              ('expected_hz', (None, True, 0, -1, 50.1, '15', 5e-324, math.nan, math.inf))]:
            for value in invalid:
                with self.subTest(name=name, value=value):
                    options = {'expected_hz': 15, 'gripper_force': 20, 'dry_run': True, 'max_obs_age_ms': 900}
                    options[name] = value
                    with self.assertRaises(ValueError):
                        ArmServoPlugin(self.p.adapter, options)
                    with self.assertRaises(ValueError):
                        await self.p.call({'action': 'config', **options})
                    self.assertFalse(self.p.paused or self.p.dry_run)
                    self.assertEqual((self.p.gripper_force, self.p.expected_hz, self.p.max_obs_age_ms), (50, 30, 300))

        with patch('arm_servo.parse_descriptor', side_effect=ValueError('invalid descriptor')):
            with self.assertRaisesRegex(ValueError, 'invalid descriptor'):
                await self.p.call({'action': 'config', 'expected_hz': 15, 'gripper_force': 10})
        self.assertFalse(self.p.paused)
        self.assertEqual((self.p.expected_hz, self.p.gripper_force), (30, 50))

    async def test_expected_hz_changes_real_sink_step_without_resetting_history(self):
        await self.start()
        sink = self.p.sink
        now = 1000
        with patch.object(sink, '_clock', lambda: now):
            sink.submit(message(1, offset=0))
            now += 67
            first = sink.submit(message(2, offset=.025))
            self.assertEqual(first.verdict.value, 'clamped')
            self.assertAlmostEqual(first.values[0], .5 / 30)
            info = await self.p.call({'action': 'config', 'expected_hz': 15})
            self.assertTrue(info['paused'])
            self.assertIs(self.p.sink, sink)
            self.assertEqual(info['counters'], {'applied': 1, 'clamped': 1})
            self.assertAlmostEqual(info['control_interface']['limits']['max_delta_per_step'][0], .5 / 15)
            self.assertAlmostEqual(sink.descriptor.max_delta_per_step[7], 2 / 15)
            await self.p.call({'action': 'resume'})
            now += 67
            wanted = first.values[0] + .025
            self.assertEqual(sink.submit(message(2, offset=wanted)).verdict.value, 'dropped')
            result = sink.submit(message(3, offset=wanted))
            self.assertEqual(result.verdict.value, 'applied')
            self.assertAlmostEqual(result.values[0], wanted)
            now += 67
            limited = sink.submit(message(4, offset=wanted + .05))
            self.assertEqual(limited.verdict.value, 'clamped')
            self.assertAlmostEqual(limited.values[0], wanted + .5 / 15)

    async def test_config_dry_run_pauses_and_old_subscription_cannot_restart(self):
        await self.start()
        old = self.p.publisher.callback
        await feed(self.p, message())
        await self.p.call({'action': 'config', 'dry_run': True})
        self.assertTrue(self.p.paused)
        self.assertIsNone(self.p.reader._pose_servo)
        await self.p.call({'action': 'stop'})
        await self.start()
        before = self.p.applied
        old(json.dumps(message(999)))
        await asyncio.sleep(.01)
        self.assertEqual(self.p.applied, before)

    async def test_official_layout_routes_both_grippers_and_pause_stops_both(self):
        await self.start()
        await feed(self.p, message())
        self.assertEqual(self.p.reader.gripper_sent, [(.2, .8)])
        self.assertEqual(len(self.p.reader.sent[-1]), 16)
        await self.p.call({'action': 'pause'})
        counts = (len(self.p.reader.sent), len(self.p.reader.gripper_sent))
        await feed(self.p, message(2))
        self.assertEqual(counts, (len(self.p.reader.sent), len(self.p.reader.gripper_sent)))
        self.assertIsNone(self.p.gripper_task)

    async def test_gripper_ack_wait_never_blocks_joint_loop_and_is_joined(self):
        await self.start()
        begun = asyncio.Event()
        async def delayed(openings, token, *, force):
            begun.set()
            await asyncio.sleep(10)
        self.p.reader.send_arm_grippers = delayed
        await feed(self.p, message())
        await asyncio.wait_for(begun.wait(), 1)
        before = len(self.p.reader.sent)
        await asyncio.sleep(.025)
        self.assertGreater(len(self.p.reader.sent), before)
        await self.p.preempt()
        self.assertIsNone(self.p.gripper_task)
        self.assertIsNone(self.p.reader._pose_servo)

    async def test_invalid_gripper_range_and_legacy_16_rejected_before_any_output(self):
        await self.start()
        for value in (-.1, 1.1, True, float('nan')):
            m = message(); m['values'][7] = value
            await feed(self.p, m)
        m = message(); m.update(dof=16, values=q0())
        await feed(self.p, m)
        self.assertEqual(self.p.reader.sent, [])
        self.assertEqual(self.p.reader.gripper_sent, [])

    async def test_gripper_failure_pauses_entire_card_without_retry(self):
        await self.start()
        self.p.reader.send_arm_grippers = AsyncMock(side_effect=MoveError('vendor rejected', True))
        await feed(self.p, message())
        self.assertTrue(self.p.paused)
        count = len(self.p.reader.sent)
        await feed(self.p, message(2))
        self.assertEqual(len(self.p.reader.sent), count)
        self.p.reader.send_arm_grippers.assert_awaited_once()

    async def test_gripper_ack_backpressure_keeps_only_latest_target(self):
        await self.start()
        release = asyncio.Event()
        sent = []
        async def delayed(openings, token, *, force):
            sent.append(tuple(openings))
            await release.wait()
        self.p.reader.send_arm_grippers = delayed
        await feed(self.p, message())
        m = message(2); m['values'][7], m['values'][15] = .21, .79
        await feed(self.p, m)
        m = message(3); m['values'][7], m['values'][15] = .22, .78
        await feed(self.p, m)
        self.assertEqual(sent, [(.2, .8)])
        release.set()
        deadline = time.monotonic() + .15
        while len(sent) < 2 and time.monotonic() < deadline:
            await asyncio.sleep(.005)
        self.assertEqual(sent, [(.2, .8), (.22, .78)])

    async def test_gripper_dry_run_is_inert_and_busy_owner_blocks_start(self):
        self.p.dry_run = True
        await self.start()
        await feed(self.p, message())
        self.assertEqual(self.p.reader.sent, [])
        self.assertEqual(self.p.reader.gripper_sent, [])
        await self.p.close()
        self.p.adapter.grippers = {'left': SimpleNamespace(active={}, recovering=True, pose_step=None, waiting=None)}
        with self.assertRaises(ValueError):
            await self.start()


class AdapterTests(unittest.IsolatedAsyncioTestCase):
    async def test_arm_preemption_receipt_is_local_to_admission_and_acp(self):
        from device import Adapter
        from reset import DEFAULT_NATURAL_HOME_Q, HomeFileMissingError
        from workbench import WORKBENCH_READY_Q

        reader = Reader()
        reader.ws, reader.serial = SimpleNamespace(closed=False), 'DACH_TRON2A_TEST'
        reader.read_gripper = AsyncMock(return_value={})
        adapter = Adapter(None, {'enabled_cards': ['arm_control', 'loco_servo_arm']}, reader=reader)
        adapter.reset.load = unittest.mock.Mock(side_effect=HomeFileMissingError)
        servo = adapter.arm_servo
        servo.publisher = Bus()
        self.addAsyncCleanup(servo.close)
        self.addAsyncCleanup(adapter.motion.close)
        report = adapter.motion.report = AsyncMock(return_value=True)

        async def send(target, duration):
            reader.q[:14] = target
            return {'status': 'accepted', 'message': 'vendor ACK', 'motion_sent': True}

        reader.send_movej = send
        adapter.motion.wait_for_arrival = AsyncMock(side_effect=lambda job: {'arrival_verified': True})

        async def check(action, paused, expected='completed', **kwargs):
            report.reset_mock()
            accepted = await adapter.execute_tool('arm_control', dict(action=action, **kwargs))
            await adapter.motion.task
            report.assert_awaited_once()
            key, status, result = report.await_args.args
            self.assertEqual(key, accepted['action_id'])
            self.assertEqual(status, expected)
            self.assertEqual(accepted['message'], 'vendor ACK')
            for receipt in (accepted, result):
                if paused:
                    self.assertIs(receipt['servo_paused'], True)
                    self.assertEqual(receipt['servo_pause_hint'],
                        "loco_servo_arm was paused by arm_control; call loco_servo_arm(action='resume') "
                        'before resuming VLA streaming')
                else:
                    self.assertNotIn('servo_paused', receipt)
                    self.assertNotIn('servo_pause_hint', receipt)
            self.assertEqual(servo.paused, servo.running)
            return result

        await check('move', False, joint=[0.] * 14)
        await servo.call({'action': 'start', 'input_topic': '/test/control'})
        await check('move', True, joint=list(DEFAULT_NATURAL_HOME_Q))
        await check('move', False, joint=list(DEFAULT_NATURAL_HOME_Q))
        await servo.call({'action': 'resume'})
        self.assertEqual((await check('reset', True))['stages_total'], 1)
        await servo.call({'action': 'resume'})
        await check('raise_to_workbench', True)
        self.assertEqual(reader.q[:14], list(WORKBENCH_READY_Q))
        await servo.call({'action': 'resume'})
        reader.read_gripper.return_value = {'result': 'success'}  # Arm-only transport.
        self.assertEqual((await check('reset', True))['stages_total'], 2)
        await servo.call({'action': 'resume'})
        reader.read_gripper.return_value = dict(result='success', left_opening=94, right_opening=94,
                                                left_speed=0, right_speed=0, left_force=0, right_force=0)
        await check('reset_to_work', True, reset_head=False)
        await servo.call({'action': 'resume'})
        adapter.motion.wait_for_arrival.side_effect = ValueError('feedback lost')
        failed = await check('move', True, expected='error', joint=[0.] * 14)
        self.assertEqual(failed['error'], 'feedback lost')

    async def test_public_mcp_lifecycle_and_declared_config(self):
        from device import Adapter
        a = Adapter(lambda *args: None, {'enabled_cards': ['loco_servo_arm'],
            'poll_interval_seconds': .5, 'response_timeout_seconds': 5,
            'stale_after_seconds': 5, 'serial': ''})
        a.arm_servo.publisher = Bus()
        async def rpc(method, params):
            request = SimpleNamespace(json=AsyncMock(return_value={
                'jsonrpc': '2.0', 'id': 1, 'method': method, 'params': params}))
            response = await a.rpc(request)
            return json.loads(response.body)['result']
        async def call(**args):
            result = await rpc('tools/call', {'name': 'loco_servo_arm', 'arguments': args})
            return result['isError'], json.loads(result['content'][0]['text'])
        try:
            tools = (await rpc('tools/list', {}))['tools']
            card = next(t for t in tools if t['name'] == 'loco_servo_arm')
            schema = card['inputSchema']
            self.assertIn('config', schema['properties']['action']['enum'])
            self.assertEqual(schema['properties']['dry_run']['type'], 'boolean')
            self.assertEqual(schema['properties']['max_obs_age_ms']['type'], 'integer')
            self.assertEqual(schema['properties']['max_obs_age_ms']['default'], 300)
            self.assertEqual(schema['properties']['max_obs_age_ms']['maximum'], 5000)
            self.assertEqual(schema['x-action-params']['config']['params'],
                             ['dry_run', 'max_obs_age_ms', 'gripper_force', 'expected_hz'])
            self.assertEqual(card['topic_out'][0]['topic'], STATE_TOPIC)
            self.assertEqual(card['topic_out'][0]['format'], 'state/joint')
            error, result = await call(action='start', input_topic='/test/public_servo')
            self.assertFalse(error); self.assertEqual(result['state'], 'ready')
            error, result = await call(action='info')
            self.assertFalse(error); self.assertEqual(result['state'], 'ready')
            self.assertEqual(result['max_obs_age_ms'], 300)
            self.assertEqual(result['state_topic'], STATE_TOPIC)
            self.assertEqual(result['topic_out'], [{'topic': STATE_TOPIC, 'format': 'state/joint'}])
            error, result = await call(action='config')
            self.assertTrue(error)
            for value in (None, 'true', 1):
                error, result = await call(action='config', dry_run=value)
                self.assertTrue(error)
                self.assertFalse(a.arm_servo.dry_run)
            for value in (None, True, False, 0, -5, 5001, '3000'):
                error, result = await call(action='config', max_obs_age_ms=value)
                self.assertTrue(error)
                self.assertEqual(a.arm_servo.max_obs_age_ms, 300)
            # Atomic validation: invalid max_obs_age_ms must not mutate dry_run or pause.
            error, result = await call(action='config', dry_run=True, max_obs_age_ms=0)
            self.assertTrue(error)
            self.assertFalse(a.arm_servo.dry_run)
            self.assertEqual(a.arm_servo.max_obs_age_ms, 300)
            self.assertFalse(a.arm_servo.paused)
            error, result = await call(action='config', gripper_force=1, expected_hz=15, max_obs_age_ms=5000)
            self.assertFalse(error)
            self.assertEqual((result['gripper_force'], result['expected_hz']), (1, 15))
            self.assertEqual(result['control_interface']['rate']['expected_hz'], 15)
            self.assertEqual(result['max_obs_age_ms'], 5000)
            self.assertEqual(result['control_interface']['rate']['max_obs_age_ms'], 5000)
            self.assertTrue(result['paused']); self.assertEqual(result['state'], 'ready')
            error, result = await call(action='config', dry_run=True)
            self.assertFalse(error); self.assertTrue(result['dry_run'])
            self.assertTrue(result['paused']); self.assertEqual(result['state'], 'ready')
            error, result = await call(action='start', input_topic='/test/public_servo')
            self.assertFalse(error); self.assertEqual(result['state'], 'ready')
            self.assertTrue(result['paused'])  # Repeated start never resumes a paused stream.
            error, result = await call(action='stop')
            self.assertFalse(error); self.assertEqual(result['state'], 'idle')
            self.assertFalse(result['paused'])
            self.assertEqual(a.reader.gripper_pending, {})
        finally:
            await a.arm_servo.close()

    async def test_real_adapter_discovery_and_manual_action_handover(self):
        from device import Adapter
        a = Adapter(lambda *args: None, {'enabled_cards': ['loco_servo_arm', 'arm_control', 'joints'],
            'poll_interval_seconds': .5, 'response_timeout_seconds': 5,
            'stale_after_seconds': 5, 'serial': ''})
        self.assertIn('loco_servo_arm', {t['name'] for t in a.tools()})
        self.assertEqual((await a.execute_tool('loco_servo_arm', {'action': 'info'}))['state'], 'idle')
        a.arm_servo.preempt = AsyncMock()
        a.motion.dispatch = AsyncMock(return_value={'status': 'accepted'})
        result = await a.execute_tool('arm_control', {'action': 'move', 'joint': [0.]*14, 'time': 1})
        self.assertEqual(result['status'], 'accepted')
        a.arm_servo.preempt.assert_awaited_once()
        a.arm_servo.preempt.reset_mock()
        a.enabled.append('head_visual_follow')
        a.follow_runtime = SimpleNamespace(call=AsyncMock(return_value={'state': 'paused'}))
        await a.execute_tool('head_visual_follow', {'action': 'start'})
        a.arm_servo.preempt.assert_not_awaited()
        a.enabled.append('gripper')
        a.grippers['gripper_left'].dispatch = AsyncMock(return_value={'status': 'accepted'})
        await a.execute_tool('gripper', {'side': 'left', 'opening_mm': 20, 'speed': 50, 'force': 50})
        a.arm_servo.preempt.assert_awaited_once()
        await a.arm_servo.close()


class VendorTests(unittest.IsolatedAsyncioTestCase):
    async def test_real_packet_preserves_head_requires_owner_and_lower_refused(self):
        r = RobotReader({'serial': '', 'poll_interval_seconds': .5,
            'stale_after_seconds': 5, 'response_timeout_seconds': 5})
        r.configuration = configuration('DACH_TRON2A_TEST')
        r.connected = True;r.serial = 'DACH_TRON2A_TEST'
        r.ws = SimpleNamespace(closed=False, send_json=AsyncMock())
        r.sample = Reader().sample
        with r.pose_servo({}) as token:
            await r.send_arm_servoj(q0(), token)
            packet = r.ws.send_json.call_args.args[0]
            self.assertEqual(packet['title'], 'request_servoj')
            self.assertEqual(packet['data'], {'q': q0(), 'filter_ratio': 1.0})
            r.configuration = configuration('WF_TRON2A_TEST')
            with self.assertRaises(MoveError):
                await r.send_arm_servoj(q0(), token)
        self.assertEqual(r.ws.send_json.await_count, 1)

    async def test_paired_gripper_transport_requires_same_owner_and_exact_normalized_units(self):
        card, socket = real_transport_plugin()
        r = card.reader
        with r.pose_servo({'motion_tool': 'test'}) as token:
            await r.send_arm_grippers((0., 1.), token)
            self.assertEqual(socket.packets[-1]['data'], {'left_opening': 0, 'right_opening': 100,
                'left_speed': 100, 'right_speed': 100, 'left_force': 50, 'right_force': 50})
            for force in (True, 0, 101, 20., 1.1, None, '50', math.inf, math.nan):
                with self.assertRaises(MoveError):
                    await r.send_arm_grippers((0., 1.), token, force=force)
            for values in ((-1., 0.), (0., 101.), (True, 0.), (0.,)):
                with self.assertRaises(MoveError):
                    await r.send_arm_grippers(values, token)
            r.configuration = configuration('WF_TRON2A_TEST')
            with self.assertRaises(MoveError):
                await r.send_arm_grippers((.1, .2), token)
        with self.assertRaises(MoveError):
            await r.send_arm_grippers((.1, .2), token)
        self.assertEqual(len(socket.packets), 1)



"""Synthetic commands -> real card/sink/interpolator/transport -> captured WS.

No policy, no robot socket. The optional DDS test uses a private ROS context
inside a network-isolated container, never the live robot namespace.
"""
import asyncio
import json
import math
import os
import time
from types import SimpleNamespace
import unittest

from arm_servo import ArmServoPlugin, SERVO_LOWER, SERVO_UPPER
from state import configuration
from vendor import RobotReader



class CapturedSocket:
    closed = False

    def __init__(self, feedback):
        self.feedback = feedback
        self.packets = []

    async def send_json(self, packet):
        # Deep-copy the actual encoded request and simulate matching encoder feedback.
        saved = json.loads(json.dumps(packet, allow_nan=False))
        self.packets.append(saved)
        if saved['title'] == 'request_servoj':
            self.feedback.q = list(saved['data']['q'])
        else:
            expected, future = self.reader.gripper_pending[saved['guid']]
            assert expected == 'response_set_limx_2fclaw_cmd'
            future.set_result({'result': 'success'})


def real_transport_plugin():
    feedback = Reader()
    reader = RobotReader({'serial': '', 'poll_interval_seconds': .5,
        'stale_after_seconds': 5, 'response_timeout_seconds': 5})
    reader.connected = True
    reader.serial = 'DACH_TRON2A_TEST'
    reader.configuration = configuration(reader.serial)
    reader.ws = CapturedSocket(feedback)
    reader.ws.reader = reader
    reader.sample = feedback.sample
    adapter = SimpleNamespace(reader=reader, motion=SimpleNamespace(active=None),
        head=SimpleNamespace(active=None), follow_runtime=None)
    card = ArmServoPlugin(adapter)
    card.publisher = Bus()
    return card, reader.ws


def target(seq=1):
    m = message(seq=seq, ttl=180)
    for index, delta in ((0, .01), (8, -.01), (16, .01), (17, -.01)):
        m['values'][index] += delta
    return m


class PacketPathTests(unittest.IsolatedAsyncioTestCase):
    async def asyncSetUp(self):
        self.card, self.socket = real_transport_plugin()
        await self.card.call({'action': 'start', 'input_topic': '/test/servo_packets'})

    async def asyncTearDown(self):
        await self.card.close()

    async def publish(self, value):
        self.card.publisher.callback(json.dumps(value))
        for _ in range(20):
            await asyncio.sleep(.005)
            if self.socket.packets:
                return

    async def test_force_change_pauses_flushes_and_applies_to_next_command(self):
        await feed(self.card, message())
        same = await self.card.call({'action': 'config', 'gripper_force': 50, 'expected_hz': 30})
        self.assertFalse(same['paused'])
        changed = await self.card.call({'action': 'config', 'gripper_force': 12})
        self.assertTrue(changed['paused'])
        self.assertIsNone(self.card.output_task)
        self.assertIsNone(self.card.gripper_task)
        self.assertIsNone(self.card.target)
        self.assertIsNone(self.card.gripper_target)
        await self.card.call({'action': 'resume'})
        await feed(self.card, message(2))
        packets = [p['data'] for p in self.socket.packets if p['title'] == 'request_set_limx_2fclaw_cmd']
        self.assertEqual([(p['left_force'], p['right_force']) for p in packets], [(50, 50), (12, 12)])

    async def test_receive_to_real_vendor_packet_and_joint_order(self):
        await self.publish(target())
        self.assertGreater(len(self.socket.packets), 0)
        await asyncio.sleep(.015)
        # Let an in-flight send finish before comparing submission counters.
        self.card._clear()
        await asyncio.wait_for(asyncio.shield(self.card.output_task), 1)
        grippers = [p for p in self.socket.packets if p['title'] == 'request_set_limx_2fclaw_cmd']
        self.assertEqual(len(grippers), 1)
        self.assertEqual(grippers[0]['data'], {'left_opening': 20, 'right_opening': 80,
            'left_speed': 100, 'right_speed': 100, 'left_force': 50, 'right_force': 50})
        servo_packets = [p for p in self.socket.packets if p['title'] == 'request_servoj']
        for packet in servo_packets:
            self.assertEqual(set(packet), {'title', 'accid', 'guid', 'timestamp', 'data'})
            self.assertEqual(packet['title'], 'request_servoj')
            self.assertEqual(packet['accid'], 'DACH_TRON2A_TEST')
            self.assertIsInstance(packet['timestamp'], int)
            self.assertTrue(packet['guid'])
            self.assertEqual(set(packet['data']), {'q', 'filter_ratio'})
            self.assertEqual(packet['data']['filter_ratio'], 1.0)
            q = packet['data']['q']
            self.assertEqual(len(q), 16)
            self.assertTrue(all(math.isfinite(v) and lo <= v <= hi
                for v, lo, hi in zip(q, SERVO_LOWER, SERVO_UPPER)))
            self.assertGreater(q[0], q0()[0])
            self.assertLess(q[7], q0()[7])
            self.assertGreater(q[14], q0()[14])
            self.assertLess(q[15], q0()[15])
            for i in set(range(16)) - {0, 7, 14, 15}:
                self.assertAlmostEqual(q[i], q0()[i], places=12)
        self.assertEqual(self.card.info()['commands_submitted'], len(servo_packets))
        self.assertEqual(self.card.info()['gripper_commands_acknowledged'], 1)
        self.assertFalse(self.card.info()['vendor_acknowledged'])
        self.assertFalse(self.card.info()['arrival_verified'])

    async def test_rejected_input_cannot_reach_real_sender(self):
        for patch in ({'mode': 'twist'}, {'dof': 14}, {'stamp_ms': 1},
                      {'values': [99.] * 16}, {'values': [float('nan')] * 16}):
            m = target();m.update(patch)
            self.card.publisher.callback(json.dumps(m))
            await asyncio.sleep(.01)
            self.assertEqual(self.socket.packets, [])
        self.assertEqual(self.card.commands, 0)

    async def test_expiry_and_pause_cancel_actual_packet_output(self):
        await self.publish(target())
        self.assertGreater(len(self.socket.packets), 0)
        await asyncio.sleep(.25)
        count = len(self.socket.packets)
        await asyncio.sleep(.025)
        self.assertEqual(len(self.socket.packets), count)
        self.assertIsNone(self.card.reader._pose_servo)
        await self.card.call({'action': 'pause'})
        self.card.publisher.callback(json.dumps(target(2)))
        await asyncio.sleep(.02)
        self.assertEqual(len(self.socket.packets), count)


@unittest.skipUnless(os.environ.get('TRON2_TEST_PRIVATE_DDS') == '1',
                     'requires explicitly isolated ROS/DDS test container')
class PrivateDdsPacketTests(unittest.IsolatedAsyncioTestCase):
    async def test_real_dds_to_captured_vendor_output(self):
        from ros2 import JsonPublisher
        # Separate network and IPC namespaces are mandatory in the runner.
        self.assertEqual(os.environ.get('ROS_DOMAIN_ID'), '213')
        topic = '/tron2_private_test/servo_command'
        card, socket = real_transport_plugin()
        bus = JsonPublisher([topic])
        card.publisher = bus
        try:
            await card.call({'action': 'start', 'input_topic': topic})
            deadline = time.monotonic() + 4
            while bus.publishers[topic].get_subscription_count() < 1 and time.monotonic() < deadline:
                await asyncio.sleep(.02)
            self.assertGreater(bus.publishers[topic].get_subscription_count(), 0)
            for seq in range(1, 9):
                bus.publish(topic, target(seq))
                await asyncio.sleep(.04)
            self.assertGreater(card.applied, 0)
            self.assertGreater(len(socket.packets), 0)
            q = [p for p in socket.packets if p['title'] == 'request_servoj'][-1]['data']['q']
            self.assertEqual(len(q), 16)
            self.assertGreater(q[0], q0()[0]);self.assertLess(q[7], q0()[7])
            self.assertGreater(q[14], q0()[14]);self.assertLess(q[15], q0()[15])
            await card.call({'action': 'pause'})
            count = len(socket.packets)
            bus.publish(topic, target(9))
            await asyncio.sleep(.04)
            self.assertEqual(len(socket.packets), count)
            print('DDS_PACKET_PROOF '+json.dumps({'received_targets': card.applied,
                'captured_servoj_packets': count, 'dof': len(q),
                'joint_directions_verified': ['left_arm', 'right_arm', 'head_pitch', 'head_yaw'],
                'robot_network_opened': False, 'pause_prevents_output': True}))
        finally:
            await card.close()
            bus.close()


class StateBus(Bus):
    def __init__(self, topics=(STATE_TOPIC,)):
        self.topics = topics
        self.published = []

    def has_topic(self, topic):
        return topic in self.topics

    def publish(self, topic, data):
        self.published.append((topic, json.loads(json.dumps(data, allow_nan=False))))


class StateReader(Reader):
    def __init__(self):
        super().__init__()
        self.joint_rx = None
        self.joint_available = True
        self.gripper_reply = {
            'result': 'success',
            'left_opening': 25, 'left_speed': 0, 'left_force': 50,
            'right_opening': 75, 'right_speed': 0, 'right_force': 50,
            'timestamp': 123456,
        }
        self.gripper_error = None
        self.gripper_delay = 0.0

    def sample(self, name):
        base = super().sample(name)
        if name == 'joint_state':
            base['available'] = self.joint_available
            if self.joint_rx is not None:
                base['received_at'] = self.joint_rx
        return base

    async def read_gripper(self):
        if self.gripper_delay:
            await asyncio.sleep(self.gripper_delay)
        if self.gripper_error is not None:
            raise self.gripper_error
        return dict(self.gripper_reply)


class StateAndObsAgeTests(unittest.IsolatedAsyncioTestCase):
    async def asyncSetUp(self):
        self.reader = StateReader()
        self.adapter = SimpleNamespace(reader=self.reader, motion=SimpleNamespace(active=None),
            head=SimpleNamespace(active=None), follow_runtime=None)
        self.card = ArmServoPlugin(self.adapter, {'dry_run': False})
        self.bus = StateBus()
        self.card.publisher = self.bus

    async def asyncTearDown(self):
        await self.card.close()

    async def test_missing_has_topic_keeps_state_task_alive_without_polling(self):
        self.card.publisher = SimpleNamespace(publish=self.bus.publish,
            subscribe_json=self.bus.subscribe_json, unsubscribe=self.bus.unsubscribe)
        await self.card.call({'action': 'start', 'input_topic': '/test/control'})
        await asyncio.sleep(0)
        self.assertFalse(self.card.state_task.done())
        self.assertEqual(self.reader.lease, 0)
        self.assertEqual(self.card.state_skipped, 1)
        self.assertFalse(self.bus.published)

    async def test_state_task_creation_failure_unsubscribes_and_cancels_watchdog(self):
        import inspect
        create = asyncio.create_task
        tasks = []

        def fail_second(coro):
            if tasks:
                self.assertIs(self.card.watchdog_task, tasks[0])
                tasks.append(coro)
                raise RuntimeError('cannot create state task')
            tasks.append(create(coro))
            return tasks[0]

        with patch('arm_servo.asyncio.create_task', fail_second):
            with self.assertRaisesRegex(RuntimeError, 'cannot create state task'):
                await self.card.call({'action': 'start', 'input_topic': '/test/control'})
        self.assertTrue(self.bus.removed)
        self.assertFalse(self.card.running)
        self.assertIsNone(self.card.subscription)
        self.assertIsNone(self.card.watchdog_task)
        self.assertIsNone(self.card.state_task)
        self.assertTrue(tasks[0].cancelled())
        self.assertEqual(inspect.getcoroutinestate(tasks[1]), inspect.CORO_CLOSED)

    async def test_state_poll_lease_does_not_change_other_owners_or_idle_period(self):
        card, socket = real_transport_plugin()
        card.publisher = self.bus
        card.reader.read_gripper = self.reader.read_gripper
        try:
            await card.call({'action': 'start', 'input_topic': '/test/control'})
            await asyncio.sleep(0)
            self.assertEqual(card.reader.joint_poll_interval(), .25)
            self.assertTrue(self.bus.published)
            self.assertFalse(socket.packets)
            self.assertIsNone(card.last_outcome)
            await feed(card, message())
            self.assertEqual(card.reader.joint_poll_interval(), .1)
            with card.reader.pose_feedback():
                await card.call({'action': 'pause'})
                self.assertEqual(card.reader.joint_poll_interval(), .1)
            self.assertEqual(card.reader.joint_poll_interval(), .25)
        finally:
            await card.close()
        self.assertEqual(card.reader.joint_poll_interval(), .5)

    async def test_state_publish_period_tracks_target_without_renewing_lease(self):
        now, stamps = 0., []
        self.reader.read_gripper = AsyncMock(wraps=self.reader.read_gripper)

        async def advance(delay):
            nonlocal now
            now += delay
            self.card.target = q0() if .3 <= now < .5 else None
            self.card.running = now < .8

        self.bus.publish = lambda *_: stamps.append(round(now * 1000))
        self.card.running = True
        with patch('arm_servo.time', monotonic=lambda: now), patch('arm_servo.asyncio', sleep=advance), \
                patch.object(self.reader, 'pose_feedback', wraps=self.reader.pose_feedback) as lease:
            await self.card._state_loop()
        lease.assert_called_once_with(.25)
        self.assertEqual(stamps, [0, 250, 350, 450, 700])
        self.assertEqual(self.reader.read_gripper.await_count, len(stamps))

    async def test_state_checks_topic_and_profile_before_rpc_and_samples_once_after_it(self):
        self.card.publisher = StateBus(topics=())
        self.assertFalse(self.card._can_publish_state())
        self.reader.read_gripper = AsyncMock(return_value=self.reader.gripper_reply)
        self.reader.configuration = configuration('WF_TRON2A_TEST')
        with self.assertRaises(ValueError):
            await self.card._collect_state_payload()
        self.reader.read_gripper.assert_not_awaited()
        self.reader.configuration = configuration('DACH_TRON2A_TEST')

        def stale_by_reply():
            self.reader.age = .351
            return self.reader.gripper_reply

        self.reader.read_gripper.side_effect = stale_by_reply
        with patch.object(self.reader, 'sample', wraps=self.reader.sample) as sample:
            with self.assertRaisesRegex(ValueError, '新鲜'):
                await self.card._collect_state_payload()
        sample.assert_called_once_with('joint_state')

    async def test_state_payload_order_gripper_inverse_and_oldest_stamp(self):
        self.reader.q = [round(0.01 * (i + 1), 3) for i in range(16)]
        self.reader.gripper_reply.update(left_opening=20, right_opening=80)
        # Joint older than gripper -> stamp_ms equals joint reception ms.
        self.reader.joint_rx = 1700000001.100
        with patch('gripper.time.time', return_value=1700000001.250):
            payload = await self.card._collect_state_payload()
        self.assertEqual(payload['schema'], 'motus.control/1')
        self.assertEqual(payload['kind'], 'joint_state')
        self.assertEqual(payload['dof'], 18)
        self.assertEqual(payload['joint_names'], list(CONTROL_JOINT_NAMES))
        self.assertEqual(len(payload['values']), 18)
        self.assertEqual(payload['values'][:7], self.reader.q[:7])
        self.assertAlmostEqual(payload['values'][7], 0.20, places=6)
        self.assertEqual(payload['values'][8:15], self.reader.q[7:14])
        self.assertAlmostEqual(payload['values'][15], 0.80, places=6)
        self.assertEqual(payload['values'][16:18], self.reader.q[14:16])
        self.assertEqual(payload['stamp_ms'], 1700000001100)
        self.assertIsInstance(payload['stamp_ms'], int)

        # Gripper older than joint -> stamp_ms equals gripper reception ms (never "now").
        self.reader.joint_rx = 1700000001.500
        self.reader.gripper_reply.update(left_opening=0, right_opening=100)
        with patch('gripper.time.time', return_value=1700000001.200):
            payload = await self.card._collect_state_payload()
        self.assertAlmostEqual(payload['values'][7], 0.0, places=6)
        self.assertAlmostEqual(payload['values'][15], 1.0, places=6)
        self.assertEqual(payload['stamp_ms'], 1700000001200)

    async def test_state_loop_publishes_while_idle_paused_dry_run_and_stops_cleanly(self):
        self.card.dry_run = True
        await self.card.call({'action': 'start', 'input_topic': '/test/control'})
        deadline = time.monotonic() + 1.0
        while self.card.state_published < 1 and time.monotonic() < deadline:
            await asyncio.sleep(.01)
        self.assertGreaterEqual(self.card.state_published, 1)
        self.assertEqual(self.reader.lease, 1)
        self.assertIsNone(self.reader._pose_servo)
        self.assertEqual(self.reader.sent, [])
        self.assertEqual(self.reader.gripper_sent, [])
        topic, payload = self.bus.published[-1]
        self.assertEqual(topic, STATE_TOPIC)
        self.assertEqual(payload['dof'], 18)
        self.assertEqual(payload['joint_names'], list(CONTROL_JOINT_NAMES))
        self.assertAlmostEqual(payload['values'][7], 0.25, places=6)
        self.assertAlmostEqual(payload['values'][15], 0.75, places=6)
        self.assertIsNone(self.card.info()['state_last_error'])
        self.assertEqual(self.card.info()['state_published'], self.card.state_published)

        # Pausing must keep publishing proprioception for VLA.
        await self.card.call({'action': 'pause'})
        self.assertTrue(self.card.paused)
        before_pause = self.card.state_published
        deadline = time.monotonic() + 1.0
        while self.card.state_published <= before_pause and time.monotonic() < deadline:
            await asyncio.sleep(.01)
        self.assertGreater(self.card.state_published, before_pause)

        # Stopping cancels the state loop cleanly; no further publishes occur.
        await self.card.call({'action': 'stop'})
        self.assertIsNone(self.card.state_task)
        self.assertEqual(self.reader.lease, 0)
        count = len(self.bus.published)
        await asyncio.sleep(.08)
        self.assertEqual(len(self.bus.published), count)

    async def test_state_loop_fail_honest_never_fabricates_when_channel_missing_or_stale(self):
        await self.card.call({'action': 'start', 'input_topic': '/test/control'})
        await self.card.call({'action': 'stop'})
        self.bus.published.clear()
        self.card.state_published = 0
        self.card.state_skipped = 0

        async def next_skip():
            before = self.card.state_skipped
            deadline = time.monotonic() + 1
            while self.card.state_skipped == before and time.monotonic() < deadline:
                await asyncio.sleep(.01)
            self.assertGreater(self.card.state_skipped, before)

        # 1. Stale joint feedback -> skip, do not publish.
        self.reader.age = 1.0
        await self.card.call({'action': 'start', 'input_topic': '/test/control'})
        await next_skip()
        self.assertEqual(self.bus.published, [])
        self.assertEqual(self.card.info()['state_published'], 0)
        self.assertGreater(self.card.info()['state_skipped'], 0)
        self.assertTrue(self.card.info()['state_last_error'])

        # 2. Fresh joint, failing gripper RPC -> skip, do not fabricate 0.0 gripper!
        self.reader.age = .001
        self.reader.gripper_error = MoveError('gripper read timeout', False)
        await next_skip()
        self.assertEqual(self.bus.published, [])
        self.assertIn('timeout', self.card.info()['state_last_error'])

        # 3. Vendor gripper error payload / invalid opening -> skip.
        self.reader.gripper_error = None
        self.reader.gripper_reply = {'result': 'fail'}
        await next_skip()
        self.assertEqual(self.bus.published, [])
        self.assertTrue(self.card.info()['state_last_error'])

        # 4. Non-upper_limb configuration -> skip.
        self.reader.gripper_reply = {
            'result': 'success',
            'left_opening': 50, 'left_speed': 0, 'left_force': 50,
            'right_opening': 50, 'right_speed': 0, 'right_force': 50,
        }
        self.reader.configuration = configuration('WF_TRON2A_TEST')
        await next_skip()
        self.assertEqual(self.bus.published, [])
        self.assertTrue(self.card.info()['state_last_error'])

        # 5. Recovery to fresh DACH + valid gripper resumes clean publishing & clears error.
        self.reader.configuration = configuration('DACH_TRON2A_TEST')
        deadline = time.monotonic() + 1.0
        while self.card.state_published < 1 and time.monotonic() < deadline:
            await asyncio.sleep(.01)
        self.assertGreaterEqual(self.card.state_published, 1)
        self.assertIsNone(self.card.info()['state_last_error'])
        self.assertFalse(self.card.paused)

    async def test_15hz_chunk_then_watchdog_releases_writer(self):
        from functools import partial
        from common.control import ControlSink

        now = 1000  # Drive the sink clock, not the host scheduler, across the 200 ms boundary.
        await self.card.call({'action': 'config', 'max_obs_age_ms': 1500})
        with patch('arm_servo.ControlSink', partial(ControlSink, clock=lambda: now)):
            await self.card.call({'action': 'start', 'input_topic': '/test/control'})
        obs = int(time.time() * 1000) - 500
        for seq in range(1, 6):
            now += 67
            cmd = message(seq=seq, ttl=500, offset=.001 * seq)
            cmd['obs_stamp_ms'] = obs
            self.bus.callback(json.dumps(cmd))
            await asyncio.sleep(0)  # Drain the ROS mailbox.
            self.assertEqual(self.card.applied, seq, self.card.last_outcome)
        self.assertIsNotNone(self.reader._pose_servo, self.card.error)
        now += 199
        self.assertIsNone(self.card.sink.tick())
        now += 1
        self.assertIn('watchdog', self.card.sink.tick().reason)
        self.assertIsNone(self.card.target)
        await asyncio.wait_for(self.card.output_task, 1)
        self.assertIsNone(self.reader._pose_servo)
        self.assertEqual(self.reader.lease, 1)  # State only, no writer.

    async def test_slow_gripper_state_read_never_blocks_servoj_loop(self):
        self.reader.gripper_delay = .25
        await self.card.call({'action': 'start', 'input_topic': '/test/control'})
        await feed(self.card, message(seq=1, ttl=200))
        before = len(self.reader.sent)
        await asyncio.sleep(.03)
        self.assertGreater(len(self.reader.sent), before)

    async def test_max_obs_age_ms_gates_remote_chunked_vla_and_preserves_counters(self):
        await self.card.call({'action': 'start', 'input_topic': '/test/control'})
        old_obs_msg = message(seq=1, ttl=200)
        old_obs_msg['obs_stamp_ms'] = int(time.time() * 1000) - 1500
        # Default 300 ms rejects 1500 ms observation age.
        await feed(self.card, old_obs_msg)
        self.assertEqual(self.reader.sent, [])
        self.assertEqual(self.card.last_outcome['verdict'], 'dropped')
        self.assertIn('limit 300 ms', self.card.last_outcome['reason'])

        self.assertEqual(self.card.info()['counters'], {'dropped': 1})
        prev_sink = self.card.sink
        info = await self.card.call({'action': 'config', 'max_obs_age_ms': 3000})
        self.assertTrue(self.card.paused)
        self.assertEqual(info['max_obs_age_ms'], 3000)
        self.assertEqual(info['control_interface']['rate']['max_obs_age_ms'], 3000)
        self.assertEqual(info['counters'], {'dropped': 1})
        self.assertIs(self.card.sink, prev_sink)
        self.assertEqual(self.card.descriptor.max_obs_age_ms, 3000)

        # Resume and feed the same 1500 ms obs_age command -> now accepted!
        await self.card.call({'action': 'resume'})
        old_obs_msg2 = message(seq=2, ttl=200)
        old_obs_msg2['obs_stamp_ms'] = int(time.time() * 1000) - 1500
        await feed(self.card, old_obs_msg2)
        self.assertGreater(len(self.reader.sent), 0)
        self.assertEqual(self.card.last_outcome['verdict'], 'applied')

        # Observation older than configured 3000 ms is still dropped.
        too_old = message(seq=3, ttl=200)
        too_old['obs_stamp_ms'] = int(time.time() * 1000) - 3500
        await feed(self.card, too_old)
        self.assertEqual(self.card.last_outcome['verdict'], 'dropped')
        self.assertIn('limit 3000 ms', self.card.last_outcome['reason'])

        info = await self.card.call({'action': 'config', 'dry_run': True})
        self.assertTrue(info['paused'])
        self.assertEqual(info['counters'], {'dropped': 2, 'applied': 1})
        sent = len(self.reader.sent)
        await self.card.call({'action': 'resume'})
        await feed(self.card, message(seq=4))
        self.assertEqual(self.card.info()['counters']['applied'], 2)
        self.assertEqual(len(self.reader.sent), sent)

    async def test_config_yaml_and_main_json_topics_registration(self):
        import tempfile
        from pathlib import Path
        import yaml
        import main as tron2_main
        from device import Adapter

        # Default config.yaml preserves max_obs_age_ms == 300 and main registers STATE_TOPIC.
        default_settings = tron2_main.load_settings()
        self.assertEqual(default_settings['loco_servo_arm'].get('max_obs_age_ms', 300), 300)
        self.assertIn(STATE_TOPIC, tron2_main.json_topics(default_settings['enabled_cards']))
        self.assertNotIn(STATE_TOPIC, tron2_main.json_topics(['joints', 'battery']))

        # Custom config.yaml with max_obs_age_ms=3000 flows into Adapter & ArmServoPlugin.
        config = yaml.safe_load((Path(tron2_main.__file__).with_name('config.yaml')).read_text())
        config['plugins']['loco_servo_arm']['max_obs_age_ms'] = 3000
        with tempfile.TemporaryDirectory() as temp:
            path = Path(temp) / 'config.yaml'
            path.write_text(yaml.safe_dump(config))
            with patch.dict(os.environ, CONFIG_PATH=str(path)):
                loaded = tron2_main.load_settings()
        adapter = Adapter(lambda *args: None, loaded)
        self.assertEqual(adapter.arm_servo.max_obs_age_ms, 3000)
        self.assertEqual(adapter.arm_servo.descriptor.max_obs_age_ms, 3000)
        self.assertEqual(adapter.arm_servo.info()['control_interface']['rate']['max_obs_age_ms'], 3000)


if __name__ == '__main__':
    unittest.main()
