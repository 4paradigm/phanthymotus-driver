"""以模拟时钟、真实画布包装层和模拟原厂接口回放 Y1 速度流。"""
import asyncio
import json
import math
import sys
import threading
import unittest
from types import SimpleNamespace
from unittest.mock import Mock, patch

from canvas_lifecycle import CanvasCard
from cards import LocoStatePlugin, MotionGate
from common.odom import build_sample
from common.vendor_runtime import DriverBundle
from external_ros import SnapshotBackend
from firmware_rpc import FirmwareError
from base_servo import BaseServoPlugin, OWNER
from native_backend import NativeBackend


class ServoTests(unittest.TestCase):
    @property
    def ms(self):
        return self._ms

    @ms.setter
    def ms(self, value):
        self._ms = value
        # call() mocks the receiver thread. Simulate healthy spins as this rig
        # advances time, even in the absence of commands. Never revive a fault.
        rx = self.card.receiver
        if rx and isinstance(rx.thread, Mock) and not rx.closing.is_set() and rx.error is None:
            rx.heartbeat = self.clock.monotonic()

    def setUp(self):
        self._ms = -1000
        self.clock = SimpleNamespace(sleep=Mock(), monotonic=lambda: (self.ms + 1_000_000) / 1000,
                                     time=lambda: (self.ms + 1_000_000_000) / 1000)
        for name in ('loco_stream', 'loco_receiver', 'native_backend', 'common.control.sink'):
            self.enter(patch(name + '.time', self.clock))
        self.node = Mock()
        self.ros = SimpleNamespace(ctx_core=object(), executor_core=Mock())
        self.enter(patch.dict(sys.modules, {
            'rclpy.executors': SimpleNamespace(SingleThreadedExecutor=Mock()),
            'rclpy.node': SimpleNamespace(Node=Mock(return_value=self.node)),
            'rclpy.qos': SimpleNamespace(qos_profile_sensor_data=object()),
            'std_msgs.msg': SimpleNamespace(String=object())}))
        self.gate, self.worker, self.rpc = MotionGate(), Mock(), Mock()
        self.status = dict(mode='CHASSIS_MODE_AUTONOMOUS', moving=False, estop=False,
                           fault=False, timestamp='1798103713472487935')
        self.writes = []
        self.rpc.call.side_effect = self.factory_call
        backend = NativeBackend(Mock(), self.rpc, Mock())
        backend.spatial.idle = Mock()
        self.backend = backend
        self.worker.call.side_effect = lambda method, **kw: backend.call(method, kw)
        drive = dict(max_linear_speed_mps=.8, max_angular_speed_rad_s=1.)
        self.card = BaseServoPlugin({}, drive, 'test', self.ros, self.worker, self.gate)
        self.bundle = DriverBundle([CanvasCard(self.card)])
        self.bundle.start_all()

    def enter(self, patcher):
        self.addCleanup(patcher.stop)
        return patcher.start()

    def factory_call(self, board, device, operation, args=None, **kwargs):
        if device.endswith('.Mapper'):
            return {'value': {'state': 'MAPPING_STATE_IDLE'}}
        if device.endswith('.EStopControl'):
            return {'value': {'is_active': False}}
        if device.endswith('.PowerManager'):
            return {'value': {'charging': False}}
        if operation == 'ObserveStatus':
            return {'current': self.status}
        if operation not in ('Drive', 'Stop'):
            raise AssertionError(operation)
        self.writes.append((self.ms, operation, args))
        return {}

    def call(self, action, **kwargs):
        with patch('threading.Thread') as thread:
            thread.side_effect = lambda *a, **kw: Mock(**{'is_alive.return_value': False})
            return self.bundle.dispatch('base_servo', {'action': action, **kwargs})

    def simulate_profile(self, **limits):
        # 仅离线模拟带标定下限或独立横移限速的驱动，不能经画布或 MCP 写入。
        from loco_settings import _fixed_profile
        self.enter(patch('loco_settings._fixed_profile',
                         lambda preset, drive: {**_fixed_profile(preset, drive), **limits}))

    def activate(self, dry=False, **kwargs):
        self.assertEqual('idle', self.call('config', dry_run=dry, **kwargs)['state'])
        self.assertEqual('ready', self.call('start', input_topic='/test/cmd')['state'])
        if not dry:
            self.assertTrue(self.call('resume', confirm_motion=True)['armed'])
        self.ms = 0

    def send(self, seq=1, x=.30, y=0, w=0, age=0, **kwargs):
        now = 1_000_000_000 + self.ms
        msg = dict(schema='motus.control/1', mode='twist', dof=6, source='navi', seq=seq,
                   priority=50, values=[x, y, 0, 0, 0, w], stamp_ms=now,
                   obs_stamp_ms=now-age, ttl_ms=200)
        msg.update(kwargs)
        data = SimpleNamespace(data=json.dumps(msg))
        self.card._receive(data, self.card.stream)
        return data

    def test_unwired_start_is_rejected_before_configuration_or_admission(self):
        for dry in (True, False):
            self.call('config', dry_run=dry)
            for wiring in ({}, {'input_topic': ''}, {'input_topic': '   '},
                           {'input_topics': []}, {'input_topics': ['']}):
                with self.subTest(dry_run=dry, wiring=wiring):
                    result = self.call('start', instance_id='one', speed_preset='fast', **wiring)
                    self.assertEqual('error', result['state'])
                    self.assertIn('input_topic is required', result['error'])
                    self.assertIn('control/velocity', result['error'])
                    info = self.call('info')
                    self.assertEqual('idle', info['state'])
                    self.assertEqual('normal', info['speed_preset'])
                    self.assertFalse(info['input_topic'])
                    self.assertNotIn('topic', info['topic_in'][0])
                    self.assertFalse(info['awaiting_confirmation'])
                    self.assertEqual('error', self.call('resume', confirm_motion=True)['state'])
        self.node.create_subscription.assert_not_called()
        self.worker.call.assert_not_called()
        self.assertIsNone(self.gate.owner)

    def test_only_explicit_unambiguous_wiring_can_subscribe(self):
        for wiring in ({'input_topics': ['/one', '/two']},
                       {'input_topics': '/not_a_list'},
                       {'input_topic': '/one', 'input_topics': ['/two']}):
            self.assertEqual('error', self.call('start', **wiring)['state'])
        self.node.create_subscription.assert_not_called()
        info = self.call('start', input_topic='/one', input_topics=['/one'])
        self.assertEqual('/one', info['input_topic'])
        self.assertEqual('/one', self.node.create_subscription.call_args_list[0].args[1])
        self.call('pause')
        self.assertEqual('/one', self.call('info')['input_topic'])
        self.call('stop')
        self.assertFalse(self.call('info')['input_topic'])
        self.assertNotIn('topic', self.call('info')['topic_in'][0])
        self.node.create_subscription.reset_mock()
        self.assertEqual('error', self.call('start')['state'])
        self.node.create_subscription.assert_not_called()

    def test_clean_start_and_manual_confirmation_through_canvas(self):
        self.assertEqual('idle', self.call('info')['state'])
        self.call('config', dry_run=False)
        waiting = self.call('start', input_topic='/custom/cmd', instance_id='one')
        self.assertTrue(waiting['awaiting_confirmation'])
        self.assertFalse(waiting['armed'])
        self.assertEqual('error', self.call('start', input_topic='/custom/cmd')['state'])
        for bad in (False, 1, 'true', None):
            self.assertEqual('error', self.call('resume', input_topic='/custom/cmd', confirm_motion=bad)['state'])
        self.node.create_subscription.assert_not_called()
        self.worker.call.assert_not_called()
        self.assertIsNone(self.gate.owner)
        self.assertEqual('paused', self.call('pause')['state'])
        self.assertEqual('paused', self.call('config', dry_run=False)['state'])
        armed = self.call('resume', input_topic='/custom/cmd')
        self.assertTrue(armed['armed'])
        self.assertEqual('/custom/cmd', armed['topic_in'][0]['topic'])
        self.assertEqual(OWNER, self.gate.owner)
        self.assertEqual('ready', self.call('config', dry_run=False)['state'])
        self.assertEqual('paused', self.call('config', dry_run=True)['state'])
        self.assertFalse(self.call('info')['armed'])
        self.assertIsNone(self.gate.owner)
        self.assertEqual('idle', self.call('stop', instance_id='one')['state'])
        self.assertIsNone(self.gate.owner)
        self.assertFalse(self.writes)

    def test_canvas_resume_uses_saved_settings_and_checks_wiring_each_time(self):
        topic = '/actucore/navi/cmd'
        saved = dict(dry_run=False, speed_preset='slow', rotate_only=True)
        self.call('config', **saved)
        waiting = self.call('start', input_topic=topic, instance_id='card-1')
        self.assertTrue(waiting['awaiting_confirmation'])
        self.assertFalse(self.call('config', **saved)['armed'])
        for args in ({}, {'input_topic': '/other'}, {'input_topic': topic, 'instance_id': 'old'}):
            self.assertEqual('error', self.call('resume', **args)['state'])
        for key in saved:
            with self.subTest(key=key):
                self.assertEqual('error', self.call('resume', input_topic=topic, **{key: saved[key]})['state'])
        self.worker.call.assert_not_called()
        self.assertIsNone(self.gate.owner)
        # Core 的单实例执行按钮仅附带接线话题，不附带配置和卡片 ID。
        armed = self.call('resume', input_topic=topic)
        self.assertTrue(armed['armed'])
        self.assertEqual((.15, .15, 1., True),
                         (armed['vx_limit'], armed['vy_limit'], armed['wz_limit'], armed['rotate_only']))
        self.assertFalse(self.writes)
        self.assertEqual('paused', self.call('pause', input_topic=topic)['state'])
        self.assertFalse(self.call('config', **saved)['armed'])
        self.status['estop'] = True
        self.assertIn('stationary_healthy_autonomous_chassis', self.call('resume', input_topic=topic)['error'])
        self.assertIsNone(self.gate.owner)
        self.assertFalse(self.writes)
        self.call('stop')
        self.status['estop'] = False
        self.assertIn('input_topic is required', self.call('start', instance_id='card-1')['error'])
        self.assertEqual('error', self.call('resume', input_topic=topic)['state'])
        self.assertTrue(self.call('start', input_topic=topic)['awaiting_confirmation'])
        self.assertIn('wired canvas', self.call('resume', input_topic=topic)['error'])
        self.assertIsNone(self.gate.owner)

    def parked_canvas(self, *, mapper='MAPPING_STATE_IDLE', estop=False, charging=False, on_drive=None,
                      start=True):
        topic = '/actucore/navi/cmd'
        self.call('config', dry_run=False)
        self.status.update(mode='CHASSIS_MODE_PARKED', timestamp='1798102922054992611')

        def factory(board, service, operation, args=None, **kwargs):
            if service.endswith('.Mapper'):
                return {'value': {'state': mapper}}
            if service.endswith('.EStopControl'):
                return {'value': {'is_active': estop}}
            if service.endswith('.PowerManager'):
                return {'value': {'charging': charging}}
            response = self.factory_call(board, service, operation, args, **kwargs)
            if operation == 'Drive' and len(self.writes) == 1:
                if on_drive:
                    on_drive()
                else:
                    self.status.update(mode='CHASSIS_MODE_AUTONOMOUS', timestamp='1798103713472487935')
            return response

        self.rpc.call.side_effect = factory
        if start:
            self.assertTrue(self.call('start', instance_id='one', input_topic=topic)['awaiting_confirmation'])
        self.worker.call.assert_not_called()
        return topic

    def test_parked_resume_rejects_mismatched_wiring_before_admission(self):
        topic = self.parked_canvas()
        for args, reason in (
                (dict(input_topic='/other/cmd', instance_id='one'), 'base_servo_resume_topic_mismatch'),
                (dict(input_topic=topic, instance_id='old'), 'base_servo_resume_instance_mismatch')):
            for confirmation in ({}, {'confirm_motion': True}):
                with self.subTest(args=args, confirmation=confirmation):
                    result = self.call('resume', **args, **confirmation)
                    self.assertEqual(reason, result['error'])
                    self.assertFalse(self.call('info')['armed'])
        self.assert_parked_without_admission()

    def assert_parked_without_admission(self):
        self.worker.call.assert_not_called()
        self.node.create_subscription.assert_not_called()
        self.assertIsNone(self.gate.owner)
        self.assertEqual('CHASSIS_MODE_PARKED', self.status['mode'])
        self.assertFalse(self.writes)

    def test_wired_resume_exits_park_with_one_zero_before_subscribing(self):
        topic = self.parked_canvas()
        self.assertEqual('error', self.call('resume', input_topic=topic, confirm_motion=False)['state'])
        self.assertFalse(self.writes)
        armed = self.call('resume', input_topic=topic)
        self.assertTrue(armed['armed'])
        self.assertEqual('parked_to_autonomous', armed['mode_transition'])
        self.assertFalse(armed['mode_check_required'])
        self.assertEqual([(-1000, 'Drive', {'velocity': {'linear_x': 0., 'linear_y': 0., 'angular_z': 0.},
                                           'watchdog_timeout': 100_000_000})], self.writes)
        self.card._tick()
        self.assertEqual(0, self.call('info')['counts']['drive_calls'])
        self.assertEqual('paused', self.call('pause')['state'])
        self.assertEqual('already_autonomous', self.call('resume', input_topic=topic)['mode_transition'])
        self.assertEqual(1, len(self.writes))
        self.ms += 50
        self.send()
        self.card._tick()
        self.assertGreater(self.writes[-1][2]['velocity']['linear_x'], 0.)

    def test_no_takeover_of_free_drive_emergency_unknown_or_unhealthy_park(self):
        topic = self.parked_canvas()
        for change in (dict(mode='CHASSIS_MODE_FREE_DRIVE'), dict(mode='CHASSIS_MODE_ESTOPPED'),
                       dict(mode=None), dict(estop=True), dict(moving=True), dict(fault=True),
                       dict(timestamp='0'), dict(timestamp=None), dict(fault=None)):
            with self.subTest(change=change), patch.dict(self.status, change):
                self.assertEqual('error', self.call('resume', input_topic=topic)['state'])
                self.assertIsNone(self.gate.owner)
        self.assertFalse(self.writes)
        self.node.create_subscription.assert_not_called()

    def test_lost_unpark_response_keeps_gate_until_pause_rechecks_stationary(self):
        def lost():
            self.status.update(mode='CHASSIS_MODE_AUTONOMOUS', timestamp='1798103713472487935')
            raise TimeoutError('lost_reply')

        topic = self.parked_canvas(on_drive=lost)
        self.assertIn('lost_reply', self.call('resume', input_topic=topic)['error'])
        self.assertFalse(self.call('info')['armed'])
        self.assertTrue(self.call('info')['mode_check_required'])
        self.assertEqual(OWNER, self.gate.owner)
        self.assertEqual('error', self.call('resume', input_topic=topic)['state'])
        with self.assertRaisesRegex(RuntimeError, 'unpark_unconfirmed'):
            self.backend.call('chassis.drive', dict(vx=.1, vy=0., wz=0., watchdog_ms=100))
        self.status['moving'] = True
        self.assertEqual('error', self.call('pause')['state'])
        self.assertEqual(OWNER, self.gate.owner)
        self.status['moving'] = False
        self.assertTrue(self.call('pause')['terminal_confirmed'])
        self.assertEqual({'mode': 'CHASSIS_MODE_AUTONOMOUS', 'attempts': 1},
                         self.call('info')['mode_recheck'])
        self.assertIsNone(self.gate.owner)
        self.assertEqual(1, len(self.writes))
        self.node.create_subscription.assert_not_called()

    def test_failed_mode_readback_is_not_retried_or_armed(self):
        topic = self.parked_canvas(on_drive=lambda: self.status.update(mode='CHASSIS_MODE_AUTONOMOUS'))
        with patch('native_backend.time.sleep', create=True):
            self.assertIn('autonomous_mode_unconfirmed', self.call('resume', input_topic=topic)['error'])
        self.assertEqual('error', self.call('pause')['state'])
        self.assertTrue(self.call('info')['mode_check_required'])
        self.status['timestamp'] = '1798103713472487935'
        self.assertTrue(self.call('stop')['terminal_confirmed'])
        self.assertEqual(1, len(self.writes))
        self.node.create_subscription.assert_not_called()

    def test_old_park_snapshot_cannot_resolve_uncertain_write_or_handover(self):
        def timeout():
            raise TimeoutError('no_reply')
        topic = self.parked_canvas(on_drive=timeout)
        self.assertEqual('error', self.call('resume', input_topic=topic)['state'])
        with self.assertRaisesRegex(ValueError, 'stop_unconfirmed'):
            self.gate.claim_explicit('other', 'base_drive.move')
        self.rpc.call.reset_mock()
        failed = self.call('pause')
        self.assertIn('chassis_timestamp_unchanged', failed['error'])
        self.assertFalse(failed['terminal_confirmed'])
        self.assertEqual(['ObserveStatus'] * 3, [c.args[2] for c in self.rpc.call.call_args_list])
        self.assertEqual(OWNER, self.gate.owner)
        self.status['timestamp'] = '1798103713472487935'
        self.assertTrue(self.call('pause')['terminal_confirmed'])
        self.assertEqual(1, len(self.writes))

    def test_definitive_firmware_refusal_can_confirm_unchanged_park_without_retry(self):
        def refused():
            raise FirmwareError('refused')
        topic = self.parked_canvas(on_drive=refused)
        self.assertIn('refused', self.call('resume', input_topic=topic)['error'])
        self.rpc.call.reset_mock()
        self.assertTrue(self.call('pause')['terminal_confirmed'])
        self.assertEqual(['ObserveStatus'], [c.args[2] for c in self.rpc.call.call_args_list])
        self.assertIsNone(self.gate.owner)
        self.assertEqual(1, len(self.writes))

    def test_recheck_waits_for_delayed_parked_status_without_resending_drive(self):
        def lost():
            raise TimeoutError('no_reply')
        topic = self.parked_canvas(on_drive=lost)
        self.assertEqual('error', self.call('resume', input_topic=topic)['state'])
        self.rpc.call.reset_mock()
        fresh = dict(self.status, timestamp='1798103713472487935')
        self.rpc.call.side_effect = [{'current': self.status}, {'current': fresh}]
        self.assertTrue(self.call('stop')['terminal_confirmed'])
        self.assertEqual(['ObserveStatus'] * 2, [c.args[2] for c in self.rpc.call.call_args_list])
        info = self.call('info')
        self.assertEqual({'mode': 'CHASSIS_MODE_PARKED', 'attempts': 2}, info['mode_recheck'])
        self.assertFalse(info['mode_check_required'])
        self.assertEqual('stationary_rechecked', info['mode_transition'])
        self.assertTrue(info['stop_confirmed'])
        self.assertIsNone(self.gate.owner)
        self.assertEqual(1, len(self.writes))
        self.node.create_subscription.assert_not_called()
        self.assertIsNone(self.call('start', input_topic=topic)['mode_recheck'])

    def test_unsafe_or_regressed_snapshot_ends_recheck_without_handover(self):
        def lost():
            raise TimeoutError('no_reply')
        topic = self.parked_canvas(on_drive=lost)
        self.assertEqual('error', self.call('resume', input_topic=topic)['state'])
        fresh = dict(self.status, timestamp='1798103713472487935')
        for changes in (dict(timestamp='1'), dict(timestamp=None), dict(estop=True),
                        dict(moving=True), dict(fault=True), dict(mode='CHASSIS_MODE_FREE_DRIVE')):
            with self.subTest(changes=changes):
                self.rpc.call.reset_mock()
                self.rpc.call.side_effect = [{'current': self.status}, {'current': dict(fresh, **changes)},
                                             {'current': fresh}]
                fail = self.call('pause')
                self.assertFalse(fail['terminal_confirmed'])
                self.assertEqual(2, self.rpc.call.call_count)
                self.assertTrue(self.call('info')['mode_check_required'])
                self.assertEqual(OWNER, self.gate.owner)
        self.assertEqual(1, len(self.writes))
        self.assertTrue(self.call('pause')['terminal_confirmed'])
        self.assertIsNone(self.gate.owner)

    def test_recheck_does_not_reuse_previous_stop_confirmation(self):
        self.activate()
        self.send()
        self.card._tick()
        self.assertTrue(self.call('pause')['terminal_confirmed'])
        self.assertTrue(self.call('info')['stop_confirmed'])
        self.status['mode'] = 'CHASSIS_MODE_PARKED'
        self.assertEqual('error', self.call('resume', confirm_motion=True)['state'])
        info = self.call('info')
        self.assertTrue(info['mode_check_required'])
        self.assertIsNone(info['stop_confirmed'])
        self.assertEqual('history', info['stream_scope'])
        self.assertEqual(OWNER, self.gate.owner)

    def test_new_autonomous_session_cannot_skip_interlocks_after_failed_prepare(self):
        topic = self.parked_canvas(charging=True)
        self.status.update(mode='CHASSIS_MODE_AUTONOMOUS')
        self.assertIn('blocked_charging', self.call('resume', input_topic=topic)['error'])
        self.assertIsNone(self.gate.owner)
        self.node.create_subscription.assert_not_called()
        self.assertFalse(self.writes)

    def test_park_request_is_session_bound_single_use_and_time_limited(self):
        self.parked_canvas()
        admit = dict(servo_session='a', confirm_motion=True, prepare_parked=True)
        commit = dict(servo_session='a', confirm_motion=True, watchdog_ms=100)
        for old in ({'confirm_motion': True}, dict(admit, prepare_parked=False)):
            with self.assertRaisesRegex(RuntimeError, 'autonomous_chassis'):
                self.backend.call('chassis.servo_admit', old)
        self.assertTrue(self.backend.call('chassis.servo_admit', admit)['parked'])
        for changes in ({'servo_session': 'other'}, {'confirm_motion': False}):
            with self.assertRaisesRegex(RuntimeError, 'stale_unpark'):
                self.backend.call('chassis.servo_unpark', {**commit, **changes})
        self.ms += 301
        with self.assertRaisesRegex(RuntimeError, 'stale_unpark'):
            self.backend.call('chassis.servo_unpark', commit)
        self.assertFalse(self.writes)
        self.assertTrue(self.backend.call('chassis.servo_admit', admit)['parked'])
        self.assertTrue(self.backend.call('chassis.servo_unpark', commit)['admitted'])
        with self.assertRaisesRegex(RuntimeError, 'stale_unpark'):
            self.backend.call('chassis.servo_unpark', commit)
        self.assertEqual(1, len(self.writes))

    def test_cancel_after_park_check_never_sends_mode_request(self):
        topic = self.parked_canvas()
        def cancel(method, **params):
            result = self.backend.call(method, params)
            self.card.cancel.set()
            return result
        self.worker.call.side_effect = cancel
        self.assertIn('cancelled', self.call('resume', input_topic=topic)['error'])
        self.assertEqual(1, self.worker.call.call_count)
        self.assertFalse(self.writes)
        self.assertIsNone(self.gate.owner)

    def test_park_preflight_fences_previous_owner_and_rechecks_mode_before_write(self):
        self.parked_canvas()
        with patch.dict(self.status, mode='CHASSIS_MODE_AUTONOMOUS'):
            self.backend.call('chassis.servo_admit', dict(servo_session='old', confirm_motion=True))
        self.backend.call('chassis.servo_admit', dict(servo_session='new', confirm_motion=True,
                                                      prepare_parked=True))
        stale = self.backend.call('chassis.drive', dict(servo_session='old', servo_seq=1, vx=.1, vy=0.,
                                                        wz=0., watchdog_ms=100, expires_wall_ms=1_000_000_000))
        self.assertEqual('stale_servo_session', stale['reason'])
        self.status['mode'] = 'CHASSIS_MODE_FREE_DRIVE'
        with self.assertRaisesRegex(RuntimeError, 'stationary_healthy'):
            self.backend.call('chassis.servo_unpark', dict(servo_session='new', confirm_motion=True,
                                                          watchdog_ms=100))
        self.assertFalse(self.writes)

    def test_stop_requested_during_zero_does_not_arm_or_subscribe(self):
        def cancelled():
            self.status.update(mode='CHASSIS_MODE_AUTONOMOUS', timestamp='1798103713472487935')
            self.card.cancel.set()
        topic = self.parked_canvas(on_drive=cancelled)
        self.assertIn('cancelled', self.call('resume', input_topic=topic)['error'])
        self.assertEqual(1, len(self.writes))
        self.assertIsNone(self.gate.owner)
        self.assertFalse(self.call('info')['armed'])
        self.node.create_subscription.assert_not_called()

    def test_mode_change_requires_health_before_and_after_zero(self):
        topic = self.parked_canvas(on_drive=lambda: self.status.update(fault=True))
        self.assertEqual('error', self.call('resume', input_topic=topic)['state'])
        self.assertEqual('error', self.call('pause')['state'])
        self.assertEqual(OWNER, self.gate.owner)
        self.assertEqual(1, len(self.writes))
        self.node.create_subscription.assert_not_called()
        self.status.update(fault=False, timestamp='1798103713472487935')
        self.assertEqual('paused', self.call('pause')['state'])

    def test_new_charging_signal_after_zero_prevents_this_and_next_resume(self):
        def switched():
            self.status.update(mode='CHASSIS_MODE_AUTONOMOUS', timestamp='1798103713472487935')
        topic = self.parked_canvas(on_drive=switched)
        normal = self.rpc.call.side_effect
        def charge(board, service, op, *args, **kwargs):
            if service.endswith('.PowerManager') and self.writes:
                return {'value': {'charging': True}}
            return normal(board, service, op, *args, **kwargs)
        self.rpc.call.side_effect = charge
        self.assertIn('blocked_charging', self.call('resume', input_topic=topic)['error'])
        self.assertTrue(self.call('pause')['terminal_confirmed'])
        self.assertIn('blocked_charging', self.call('resume', input_topic=topic)['error'])
        self.node.create_subscription.assert_not_called()
        self.assertEqual(1, len(self.writes))

    def test_unpark_requires_idle_mapper_system_estop_clear_and_no_charging(self):
        for changes in (dict(mapper='MAPPING_STATE_MAPPING'), dict(mapper=None), dict(estop=True),
                        dict(estop=None), dict(charging=True), dict(charging=None)):
            with self.subTest(changes=changes):
                self.worker.call.reset_mock()
                topic = self.parked_canvas(**changes)
                self.assertEqual('error', self.call('resume', input_topic=topic)['state'])
                self.assertFalse(self.writes)
                self.node.create_subscription.assert_not_called()
                self.assertTrue(self.call('stop')['terminal_confirmed'])

    def test_invalid_config_cannot_fall_back_to_real_mode(self):
        self.call('config', dry_run=False)
        self.assertEqual('error', self.call('config', confirm_motion=True)['state'])
        self.assertEqual('error', self.call('start', input_topic='/test/cmd')['state'])
        self.assertEqual('idle', self.call('config', dry_run=True)['state'])
        for topic in ('bad', '/bad/', '/bad//cmd', '/1bad', None):
            self.assertEqual('error', self.call('start', input_topic=topic)['state'])
        self.assertEqual('ready', self.call('start', input_topic='/test/cmd')['state'])
        self.worker.call.assert_not_called()

    def test_waiting_to_dry_run_starts_once_without_touching_chassis(self):
        self.call('config', dry_run=False)
        self.assertTrue(self.call('start', input_topic='/test/cmd')['awaiting_confirmation'])
        self.gate.claim('cruzr_move_1')
        self.assertEqual('ready', self.call('config', dry_run=True)['state'])
        self.ms = 0
        self.send()
        self.card._tick()
        self.assertFalse(self.call('config', dry_run=True)['changed'])
        info = self.call('info')
        self.assertFalse(info['armed'])
        self.assertFalse(info['awaiting_confirmation'])
        self.assertEqual(1, info['counts']['dry_run_frames'])
        self.assertEqual(2, self.node.create_subscription.call_count)
        self.assertEqual('paused', self.call('config', dry_run=False)['state'])
        self.assertFalse(self.call('info')['armed'])
        self.assertIsNone(self.card.receiver)
        self.assertEqual('cruzr_move_1', self.gate.owner)
        self.worker.call.assert_not_called()

    def test_waiting_then_explicit_pause_prevents_automatic_dry_run(self):
        self.call('config', dry_run=False)
        self.call('start', input_topic='/test/cmd')
        self.assertEqual('paused', self.call('pause')['state'])
        self.assertEqual('paused', self.call('config', dry_run=True)['state'])
        self.node.create_subscription.assert_not_called()
        self.worker.call.assert_not_called()

    def test_waiting_to_dry_run_rolls_back_partial_subscription(self):
        self.call('config', dry_run=False)
        self.call('start', input_topic='/test/cmd')
        self.node.create_subscription.side_effect = [Mock(), RuntimeError('ROS failed')]
        self.assertIn('ROS failed', self.call('config', dry_run=True)['error'])
        self.node.destroy_node.assert_called_once()
        self.assertIsNone(self.card.receiver)
        self.assertFalse(self.card.active)
        self.assertTrue(self.card.paused)
        self.assertIsNone(self.gate.owner)
        self.worker.call.assert_not_called()

    def test_moving_to_dry_run_still_stops_and_releases_before_pause(self):
        self.activate()
        self.send()
        self.card._tick()
        self.assertEqual('paused', self.call('config', dry_run=True)['state'])
        self.assertEqual(['Drive', 'Stop'], [op for _, op, _ in self.writes])
        self.assertTrue(self.call('info')['stop_confirmed'])
        self.assertIsNone(self.gate.owner)
        self.assertIsNone(self.card.receiver)

    def test_dry_run_never_claims_or_calls_worker_and_ignores_stale_odom(self):
        self.gate.claim('cruzr_move_1')
        self.activate(dry=True)
        self.send()
        self.card._tick()
        info = self.call('read')
        self.assertIsNone(info['measured'])
        self.assertEqual(1, info['counts']['dry_run_frames'])
        self.assertEqual(0, info['counts']['drive_calls'])
        self.assertAlmostEqual(.10, info['output'][0])
        sample = build_sample(stamp_ms=1_000_000_000, twist=[.02, None, None, None, None, -.3])
        def publish(**extra):
            self.card._odom(SimpleNamespace(data=json.dumps({**sample, **extra})), self.card.stream)
        publish(frame='world')
        publish(units={'angular': 'deg/s'})
        self.assertIsNone(self.call('info')['measured'])
        publish()
        self.assertEqual(.02, self.call('read')['measured']['vx'])
        self.assertIsNone(self.call('read')['measured']['vy'])
        self.ms += 501
        self.card._tick()
        self.assertIsNone(self.call('read')['measured'])
        self.call('pause')
        self.call('resume')
        self.call('stop')
        self.assertEqual('cruzr_move_1', self.gate.owner)
        self.worker.call.assert_not_called()

    def test_rotated_y1_odom_reaches_measured_in_body_axes(self):
        self.activate(dry=True)
        reader = SnapshotBackend(clock=lambda: 1000.)
        sample = {
            'header': {'stamp': {'sec': 100, 'nanosec': 100}, 'frame_id': 'odom'},
            'child_frame_id': 'base_link',
            'pose': {'pose': {'orientation': {'x': 0., 'y': 0., 'z': -math.sqrt(.5), 'w': math.sqrt(.5)}}},
            'twist': {'twist': {'linear': {'x': -.01, 'y': -.2}, 'angular': {'z': .12}}},
        }
        for step in (-200, -100, 0):
            source = 100_000_000_100 + step*10**6
            sample['header']['stamp'] = {'sec':source//10**9, 'nanosec':source%10**9}
            reader.clock = lambda: 1000. + step/1000
            with patch('external_ros.time.time_ns', return_value=10**15 + step*10**6):
                reader.receive('scan', {'header': sample['header']})
                reader.receive('odom', sample)
        worker = Mock()
        worker.call.side_effect = lambda method: ({} if method == 'chassis.status'
                                                  else asyncio.run(reader.dispatch(method, {})))
        state = LocoStatePlugin({'ros_twist_frame': 'odom'}, 'test', worker, None)
        with patch('cards.time') as clock:
            clock.time_ns.return_value = 10**15
            clock.monotonic.return_value = 1000.
            data = state._read()
        self.card._odom(SimpleNamespace(data=json.dumps(data)), self.card.stream)
        measured = self.call('info')['measured']
        self.assertAlmostEqual(measured['vx'], .20)
        self.assertAlmostEqual(measured['vy'], -.01)
        self.assertAlmostEqual(measured['wz'], .12)
        self.assertEqual(measured['stamp_source'], 'received')
        self.assertFalse(measured['clock_verified'])
        self.worker.call.assert_not_called()

    def test_skewed_odom_charges_queue_delay_through_state_and_servo(self):
        self.activate(dry=True)
        receipt = 1_798_192_800_000
        source = 1_777_322_907_311_000_000
        self._check_reader_stamp_and_feedback(receipt, source, delay=80)

    def test_odom_clock_one_second_behind_cannot_refresh_servo_feedback(self):
        self.activate(dry=True)
        receipt = 1_798_192_800_000
        self._check_reader_stamp_and_feedback(receipt, (receipt - 1000) * 10**6)

    def test_odom_clock_one_second_ahead_cannot_refresh_servo_feedback(self):
        self.activate(dry=True)
        receipt = 1_798_192_800_000
        self._check_reader_stamp_and_feedback(receipt, (receipt + 1000) * 10**6)

    def _check_reader_stamp_and_feedback(self, receipt, source, delay=None):
        reader = SnapshotBackend(clock=lambda: 1000. + self.ms / 1000)
        sample = {'header': {'frame_id': 'odom', 'stamp': {'sec': source//10**9, 'nanosec': source%10**9}},
                  'child_frame_id': 'base_link',
                  'pose': {'pose': {'orientation': {'x': 0., 'y': 0., 'z': 0., 'w': 1.}}},
                  'twist': {'twist': {'linear': {'x': .05, 'y': -.01}, 'angular': {'z': 0.}}}}
        for self.ms in (-200, -100, 0):
            stamp = source + self.ms * 10**6
            latest = stamp + (delay or 0)*10**6
            if self.ms:
                stamp = latest
            sample['header']['stamp'] = {'sec':stamp//10**9, 'nanosec':stamp%10**9}
            with patch('external_ros.time.time_ns', return_value=(receipt+self.ms)*10**6):
                reader.receive('pose', {'header': {'stamp':{'sec':latest//10**9, 'nanosec':latest%10**9}}})
                reader.receive('odom', sample)
        self.ms = 300
        worker = Mock()
        worker.call.side_effect = lambda method: ({} if method == 'chassis.status'
                                                  else asyncio.run(reader.dispatch(method, {})))
        state = LocoStatePlugin({}, 'test', worker, None)
        with patch('cards.time') as clock, patch('base_servo.wall_ms', side_effect=lambda: receipt+self.ms):
            clock.time_ns.return_value = (receipt+self.ms)*10**6
            clock.monotonic.return_value = 1000.3
            if delay is None:
                with self.assertRaisesRegex(ValueError, 'odom_stale_or_future'):
                    state._read()
                self.assertIsNone(self.call('info')['measured'])
                return
            result = state._read()
            self.assertEqual(receipt-delay, result['stamp_ms'])
            self.assertIn('stamp_reason', result['vendor'])
            msg = SimpleNamespace(data=json.dumps(result))
            self.card._odom(msg, self.card.stream)
            measured = self.call('info')['measured']
            self.assertEqual((.05, -.01, 0.), tuple(measured[k] for k in ('vx', 'vy', 'wz')))
            self.assertEqual('received', measured['stamp_source'])
            self.assertEqual(source, measured['source_stamp_ns'])
            self.assertEqual(receipt*10**6, measured['reader_receipt_ns'])
            self.assertFalse(measured['clock_verified'])
            self.ms = 500 - delay
            self.assertIsNotNone(self.call('info')['measured'])
            self.ms += 1
            self.card._odom(msg, self.card.stream)
            self.assertIsNone(self.call('info')['measured'])
        self.worker.call.assert_not_called()

    def test_reader_order_survives_wall_clock_step_without_extending_deadline(self):
        self.activate(dry=True)
        def receive(stamp, first, vx):
            msg = build_sample(stamp_ms=stamp, twist=[vx, None, None, None, None, None],
                               vendor={'timing': {'receipt_monotonic_s': first}})
            self.card._odom(SimpleNamespace(data=json.dumps(msg)), self.card.stream)
        with patch('base_servo.wall_ms') as wall:
            wall.return_value = 1_000_000_000
            receive(wall.return_value, 1000., .1)
            self.ms = 100
            wall.return_value -= 100
            receive(wall.return_value, 1000.1, .2)
            wall.return_value += 100
            receive(wall.return_value, 1000., .1)
            receive(wall.return_value, 1000.1, .3)
            receive(wall.return_value, 1000.2, .4)
            self.assertEqual(.2, self.call('info')['measured']['vx'])
            self.ms = 601
            self.assertIsNone(self.call('info')['measured'])
            receive(wall.return_value, 1000.1005, .5)
            self.assertIsNone(self.call('info')['measured'])

    def replay(self, age):
        self.activate(speed_preset='fast')
        for self.ms in range(0, 1000, 20):
            if self.ms % 100 == 0:
                self.send(self.ms // 100 + 1, age=age)
            self.card._tick()
        speeds = [args['velocity']['linear_x'] for _, name, args in self.writes if name == 'Drive']
        stops = sum(name == 'Stop' for _, name, _ in self.writes)
        return self.call('read'), speeds, stops

    def test_latency_stats_include_rejected_samples_and_reset_on_resume(self):
        self.activate(dry=True)
        self.send(age=70, stamp_ms=999_999_995)
        self.ms = 10
        self.card._tick()
        self.ms = 100
        self.send(2, age=510)
        self.card._tick()
        info = self.call('info')
        stats = info['latency_stats']
        self.assertEqual(1, info['counts']['rejected'])
        self.assertEqual(5, stats['receive_age_ms']['max'])
        self.assertEqual(10, stats['wait_ms']['max'])
        self.assertEqual(dict(count=2, p50=80, p95=510, p99=510, max=510),
                         stats['observation_age_ms'])
        self.assertIsNone(stats['rpc_ms']['p99'])
        self.assertEqual(0, stats['validated_interval_ms']['count'])
        self.assertEqual(stats, self.call('read')['latency_stats'])
        self.call('pause')
        self.assertEqual(0, self.call('resume')['latency_stats']['wait_ms']['count'])

    def test_latency_stats_keep_only_the_latest_window(self):
        self.activate(dry=True)
        for seq in range(1, 521):
            self.ms = seq * 100
            self.send(seq, x=0, age=520 - seq)
        stats = self.call('info')['latency_stats']
        self.assertEqual(512, stats['window_size'])
        self.assertEqual(dict(count=512, p50=255, p95=486, p99=506, max=511),
                         stats['observation_age_ms'])

    def test_300ms_healthy_lease_ramps_without_renewing_original_ttl(self):
        info, speeds, stops = self.replay(300)
        # 三次新帧发送间隔只有 60 ms，不能按接收间隔各增加 0.03。
        self.assertAlmostEqual(7 * .03 + 3 * .018, max(speeds))
        self.assertEqual(0, stops)
        self.assertEqual(10, info['counts']['applied'])
        self.assertEqual(len(speeds), info['counts']['accepted'])
        self.assertEqual(len(speeds), info['counts']['drive_calls'])
        self.assertGreater(len(speeds), 10)
        stats = info['latency_stats']
        self.assertEqual(9, stats['validated_interval_ms']['count'])
        # 每 100 ms 收帧，20 ms 轮询结合 50 ms 写入限频，部分帧延后校验。
        self.assertEqual(120, stats['validated_interval_ms']['p95'])
        self.assertEqual(40, stats['wait_ms']['max'])
        self.assertEqual(len(speeds) - 1, stats['drive_interval_ms']['count'])
        self.assertEqual(len(speeds), stats['rpc_ms']['count'])
        self.assertEqual(1_000_001_100, info['last_drive']['expires_wall_ms'])
        self.assertEqual(300, info['last_command']['observation_age_ms'])
        for self.ms in range(1000, 1200, 20):
            if self.ms % 100 == 0:
                self.send(self.ms // 100 + 1, age=300)
            self.card._tick()
        self.assertAlmostEqual(.30, self.card.stream.output[0])

    def test_short_send_interval_limits_growth_but_not_braking_or_zero(self):
        self.activate()
        self.send(1, x=.3, w=-.5)
        self.ms = 40
        self.card._tick()
        self.ms = 100
        self.send(2, x=.3, w=-.5)
        self.card._tick()
        self.assertAlmostEqual(.16, self.card.stream.output[0])
        self.assertAlmostEqual(-.16, self.card.stream.output[5])
        self.ms = 150
        self.card._tick()  # 看门狗续发不占用新帧加速度预算。
        self.ms = 200
        self.send(3, x=.3, w=-.5)
        self.ms = 240
        self.card._tick()
        self.assertAlmostEqual(.26, self.card.stream.output[0])
        self.ms = 300
        self.send(4, x=.18, w=0)
        self.card._tick()
        self.assertAlmostEqual(.18, self.card.stream.output[0])
        self.assertEqual(0, self.card.stream.output[5])

    def test_sustained_navi_stop_discards_pulses_and_uses_only_new_motion(self):
        self.activate()
        source = 'mcp__actucore__navi'
        for seq, x in enumerate([.3, 0, 0, .3, 0, .3, .01], 1):
            self.ms = (seq - 1) * 80
            self.send(seq, x=x, source=source)
            self.card._tick()
            if seq in (4, 6):
                info = self.call('info')
                self.assertEqual('awaiting_navi_restart', info['last_command']['reason'])
                self.assertEqual(0, info['lease_remaining_ms'])
                self.assertFalse(any(info['output']))
                self.assertTrue(info['stop_confirmed'])
                self.ms += 55
                self.card._tick()
                self.assertEqual(['Drive', 'Stop'], [op for _, op, _ in self.writes])
        self.assertEqual(['Drive', 'Stop', 'Drive'], [op for _, op, _ in self.writes])
        self.assertEqual(7, self.card.stream.last_drive['seq'])
        self.assertAlmostEqual(.01, self.card.stream.output[0])
        self.assertEqual(2, self.card.stream.counts['restart_wait_frames'])

    def test_restart_needs_same_source_adjacent_live_frames_and_new_observation(self):
        self.activate()
        for ms, seq, extra in [
            (0, 1, dict(x=0)), (100, 2, dict(x=0)), (200, 3, dict(ttl_ms=60)),
            (300, 4, {}), (400, 6, {}), (500, 7, dict(age=100)),
            (600, 8, dict(source='mcp__actucore__navi')),
            (700, 9, dict(source='mcp__actucore__navi', age=501)),
            (800, 10, dict(source='mcp__actucore__navi')),
        ]:
            self.ms = ms
            self.send(seq, **extra)
            self.card._tick()
            self.assertFalse(self.writes)
        self.ms = 900
        self.send(11, source='mcp__actucore__navi')
        self.card._tick()
        self.assertEqual(1, len(self.writes))
        self.assertAlmostEqual(.10, self.card.stream.output[0])

    def test_restart_cannot_use_observations_captured_before_navi_stop(self):
        self.activate()
        for seq, (ms, x, sent, obs) in enumerate([
            (0, 0, 0, 0), (100, 0, 100, 100), (120, .1, 35, 30),
            (145, .1, 85, 80), (190, .1, 170, 90), (210, .1, 210, 195)
        ], 1):
            self.ms = ms
            self.send(seq, x=x, stamp_ms=1_000_000_000+sent, obs_stamp_ms=1_000_000_000+obs)
            self.card._tick()
            self.assertFalse(self.writes)
        self.ms = 310
        self.send(7)
        self.card._tick()
        self.assertEqual(1, len(self.writes))

    def test_expired_zero_during_restart_blocks_both_delayed_motion_frames(self):
        self.activate()
        for ms, seq, x in [(0, 1, 0), (100, 2, 0), (200, 3, .3)]:
            self.ms = ms
            self.send(seq, x=x)
            self.card._tick()
        self.ms = 220
        self.send(6, x=0, age=501)
        self.card._tick()
        self.assertEqual('expired_zero', self.card.stream.stop_reason)
        # 另一来源撤销自己待发的指令，不能解除 Navi 的停车屏障。
        self.ms = 223
        self.send(1, x=.1, source='manual', priority=80)
        self.ms = 225
        self.send(2, x=0, source='manual', priority=80, age=501)
        self.card._tick()
        self.assertIsNone(self.card.stream.pending)
        self.send(1, x=.1, source='manual', priority=80)
        self.assertEqual('before_expired_zero', self.card.stream.last['reason'])
        for ms, seq, stamp in [(240, 4, 205), (260, 5, 210)]:
            self.ms = ms
            self.send(seq, stamp_ms=1_000_000_000 + stamp)
            self.card._tick()
            self.assertEqual('before_expired_zero', self.card.stream.last['reason'])
        self.assertFalse(self.writes)
        self.ms = 300
        self.send(7)
        self.card._tick()
        self.assertFalse(self.writes)

    def test_restart_wait_never_schedules_an_automatic_drive_or_survives_pause(self):
        self.activate()
        for seq, x in enumerate([0, 0, .3], 1):
            self.ms += 100
            self.send(seq, x=x)
            self.card._tick()
        self.assertEqual('paused', self.call('pause')['state'])
        self.ms += 300
        self.card._tick()
        self.assertFalse(self.writes)
        self.call('resume', confirm_motion=True)
        self.ms += 100
        self.card._tick()
        self.assertFalse(self.writes)

    def test_expired_stop_can_cancel_another_pending_source_while_stationary(self):
        self.activate()
        for seq in (1, 2):
            self.ms += 100
            self.send(seq, x=0)
            self.card._tick()
        self.ms += 60
        self.send(1, x=.1, source='manual', priority=80)
        self.ms += 10
        self.send(2, x=0, age=501, source='manual', priority=80)
        self.card._tick()
        self.assertEqual('expired_zero', self.card.stream.stop_reason)
        self.assertIsNone(self.card.stream.pending)
        self.assertFalse(self.writes)

    def test_renamed_source_without_echo_still_needs_two_fresh_commands(self):
        self.activate()
        for seq, x in enumerate((0, 0, .2, 0, .2, .01), 1):
            self.ms += 100
            self.send(seq, x=x, source='planner-v2', priority=4 if seq <= 2 else 9)
            self.card._tick()
            if seq < 6:
                self.assertFalse(self.writes)
                self.assertEqual(0, self.call('info')['lease_remaining_ms'])
        self.assertEqual(2, self.card.stream.counts['restart_wait_frames'])
        self.assertEqual(1, len(self.writes))
        self.assertAlmostEqual(.01, self.card.stream.output[0])

    def test_new_equal_priority_source_cannot_complete_previous_restart_probe(self):
        self.activate()
        for source, seq, x in (('a', 1, 0), ('a', 2, 0), ('a', 3, .2), ('b', 4, .2)):
            self.ms += 100
            self.send(seq, x=x, source=source, priority=7)
            self.card._tick()
            self.assertFalse(self.writes)
        self.ms += 100
        self.send(5, x=.02, source='b', priority=7)
        self.card._tick()
        self.assertAlmostEqual(.02, self.card.stream.output[0])

    def test_priority_takeover_needs_new_observation_and_live_holder(self):
        self.activate()
        for ms, source, seq, x, age, priority in [
            (0, 'a', 1, 0, 0, 5), (100, 'a', 2, 0, 0, 5),
            (200, 'b', 1, .2, 100, 9),  # 观测与停车同一时刻，不能接管。
            (300, 'b', 2, .2, 0, 9),    # 已经换源，首条新观测仍要等第二条。
            (400, 'b', 3, 0, 0, 9), (500, 'b', 4, 0, 0, 9),
            (900, 'c', 1, .2, 0, 10),   # 原来源已超时，按正常双帧恢复。
        ]:
            self.ms = ms
            self.send(seq, x=x, source=source, priority=priority, age=age)
            self.card._tick()
            self.assertFalse(self.writes)
        self.ms += 100
        self.send(2, x=.02, source='c', priority=10)
        self.card._tick()
        self.assertAlmostEqual(.02, self.card.stream.output[0])

    def test_renamed_source_expired_stop_cancels_restart_without_resetting_guard(self):
        self.activate()
        for seq, x, age in [(1, 0, 0), (2, 0, 0), (3, .2, 0), (4, 0, 501), (5, .2, 0)]:
            self.ms += 100
            self.send(seq, x=x, age=age, source='planner-v2')
            self.card._tick()
            if seq == 4:
                self.assertEqual('expired_zero', self.card.stream.stop_reason)
            self.assertFalse(self.writes)
        self.assertEqual(2, self.card.stream.counts['restart_wait_frames'])

    def test_sustained_navi_stop_does_not_buffer_other_sources(self):
        self.activate()
        for seq, x in enumerate([0, 0, .30], 1):
            self.ms += 100
            self.send(seq, x=x)
            self.card._tick()
        self.ms += 100
        self.send(1, x=-.02, source='manual', priority=80)
        self.card._tick()
        self.assertEqual(1, len(self.writes))
        self.assertAlmostEqual(-.02, self.card.stream.output[0])

    def test_420ms_cannot_bridge_a_gap_longer_than_remaining_observation(self):
        info, speeds, stops = self.replay(420)
        self.assertEqual((10, 10), (len(speeds), stops))
        self.assertAlmostEqual(.03, max(speeds))
        self.assertEqual('observation_expired', info['stop_reason'])
        self.assertEqual(100, info['hardware_watchdog_ms'])
        self.assertEqual(80, info['last_drive']['watchdog_ms'])
        self.assertTrue(info['stop_confirmed'])
        self.assertTrue(all(args['watchdog_timeout'] <= 80_000_000
                            for _, op, args in self.writes if op == 'Drive'))

    def test_490ms_expired_before_rpc_never_counts_as_applied(self):
        info, speeds, stops = self.replay(490)
        self.assertEqual(([], 0), (speeds, stops))
        self.assertEqual(10, info['counts']['validated'])
        self.assertEqual(10, info['counts']['expired'])
        self.assertEqual(0, info['counts']['applied'])
        self.assertEqual('insufficient_watchdog_budget', info['stop_reason'])

    def test_510ms_dropped_before_backend(self):
        info, speeds, stops = self.replay(510)
        self.assertEqual(([], 0), (speeds, stops))
        self.assertEqual(10, info['counts']['rejected'])
        self.assertEqual(0, info['counts']['validated'])

    def test_direction_and_combined_acceleration(self):
        self.activate(speed_preset='fast')
        for i in range(1, 33):
            self.ms += 50
            self.card._tick()
            self.ms += 50
            self.send(i, .6, -.6, 1.)
            self.card._tick()
            self.assertTrue(self.card.stream.last['vector_scaled'])
            x, y, *_, yaw = self.card.stream.output
            self.assertAlmostEqual(x, -y)
            self.assertAlmostEqual(min(.5, i * .03), math.hypot(x, y))
            self.assertAlmostEqual(min(1., i * .06), yaw)
        self.ms += 50
        self.card._tick()
        self.ms += 50
        self.send(33, 0, -.8)
        self.card._tick()
        self.assertAlmostEqual(-.5 / math.sqrt(2) - .03, self.card.stream.output[1])
        self.assertEqual(0, self.card.stream.output[0])

    def test_shared_sink_crosses_calibrated_floors_without_boosting_small_targets(self):
        self.simulate_profile(min_vx=.06, min_vy=.045, min_wz=.12, min_wz_moving=.15)
        self.activate(speed_preset='fast')
        stream = self.card.stream
        with patch.object(stream.sink, 'submit', wraps=stream.sink.submit) as submit, \
                patch.object(stream.sink, 'rebase', wraps=stream.sink.rebase) as rebase:
            self.send(1, x=.24, w=-.4)
            self.card._tick()
            self.assertEqual([.24, 0, 0, 0, 0, -.4], submit.call_args.args[0]['values'])
            self.assertTrue(stream.last['step_clamped'])
            self.assertEqual((.06, 0, 0, 0, 0, -.15), stream.output)
            rebase.assert_not_called()
        self.ms = 50
        self.send(2, x=0, y=-.18)
        self.card._tick()
        self.assertEqual((0, -.045, 0, 0, 0, 0), stream.output)
        self.ms = 100
        self.send(3, x=.01, y=0, w=.01)
        self.card._tick()
        self.assertEqual((.01, 0, 0, 0, 0, .01), stream.output)
        self.assertFalse(stream.last['step_clamped'])

    def test_fast_frames_use_receive_interval_and_keep_nominal_interface(self):
        self.activate(dry=True, speed_preset='fast')
        self.send(1, w=.4)
        self.card._tick()
        self.ms = 50
        self.send(2, w=.4)
        self.card._tick()
        self.assertAlmostEqual(.045, self.card.stream.output[0])
        self.assertAlmostEqual(.09, self.card.stream.output[5])
        self.ms = 150
        self.send(3, w=.4)
        self.card._tick()
        self.assertAlmostEqual(.075, self.card.stream.output[0])
        self.assertAlmostEqual(.15, self.card.stream.output[5])
        self.assertEqual(.03, self.call('info')['control_interface']['limits']['max_delta_per_step'][0])

    def test_diagonal_turn_with_asymmetric_floors_stays_in_translation_envelope(self):
        self.simulate_profile(min_vy=.05, linear_acceleration=.3)
        self.activate(dry=True)
        for i in range(1, 13):
            self.ms += 100
            self.send(i, x=.13, y=.27)
            self.card._tick()
        self.assertAlmostEqual(.13, self.card.stream.output[0])
        self.assertAlmostEqual(.27, self.card.stream.output[1])
        self.ms += 100
        self.send(13, x=.001, y=.299)
        self.card._tick()
        self.assertTrue(self.card.stream.last['vector_scaled'])
        # 逐轴限步会让 y 先到 .299，合速约 .3155。应只收回增长的 y。
        x, y = self.card.stream.output[:2]
        dx, dy = .001 - .13, .299 - .27
        self.assertAlmostEqual(.13 + .03 * dx / math.hypot(dx, dy), x)
        self.assertAlmostEqual(.30, math.hypot(x, y))
        self.assertGreater(y, .27)
        self.ms += 100
        self.send(14, x=.12, y=-.23)
        self.card._tick()
        # 下一拍从实际输出限步，若沿用修正前的 .299 则会误得 .249。
        self.assertAlmostEqual(y - .05, self.card.stream.output[1])
        self.ms += 100
        self.send(15, x=0, y=0)
        self.card._tick()
        self.assertFalse(any(self.card.stream.output))

    def test_oversized_translation_is_scaled_then_slew_limited_by_sink(self):
        self.activate(dry=True)
        stream = self.card.stream
        with patch.object(stream.sink, 'submit', wraps=stream.sink.submit) as submit:
            for seq in range(1, 13):
                self.ms = (seq - 1) * 100
                self.send(seq, x=.8)
                self.card._tick()
                self.assertAlmostEqual(.3, submit.call_args.args[0]['values'][0])
                self.assertAlmostEqual(min(seq * .10, .3), stream.output[0])
                self.assertTrue(stream.last['vector_scaled'])
                self.assertEqual(.8, stream.last['requested'][0])
        self.assertEqual(12, stream.counts['validated'])
        self.assertEqual(0, stream.counts['rejected'])
        self.worker.call.assert_not_called()

    def test_newer_reverse_request_replaces_pending_forward_and_still_obeys_step(self):
        self.activate()
        stream = self.card.stream
        self.send(1, x=.12)
        self.send(2, x=-.8)
        self.assertEqual(2, stream.pending[0]['seq'])
        self.assertEqual(1, stream.counts['coalesced'])
        self.card._tick()
        self.assertEqual(2, stream.last_drive['seq'])
        self.assertEqual(-.10, self.writes[-1][2]['velocity']['linear_x'])
        self.assertEqual({'axis': 'vx', 'requested': -.8, 'limit': .3, 'seq': 2,
                          'received_ms': 1_000_000_000}, self.call('info')['last_navi_limit_violation'])

    def test_turn_rejected_after_shared_step_does_not_renew_previous_drive(self):
        self.card.drive['max_angular_speed_rad_s'] = .2
        self.activate(speed_preset='fast')
        stream = self.card.stream
        for ms in range(0, 300, 50):
            self.ms = ms
            if ms % 100 == 0:
                self.send(ms // 100 + 1, x=0, w=.4)
            self.card._tick()
        self.assertAlmostEqual(.18, stream.output[5])
        deadline = stream.deadline
        self.ms = 300
        self.send(4, x=0, w=.4)
        self.card._tick()
        self.assertEqual('rejected', stream.last['verdict'])
        self.assertIn('wz at ', stream.last['reason'])
        self.assertEqual(3, stream.command_seq)
        self.assertEqual(deadline, stream.deadline)
        self.ms = 400
        self.card._tick()
        self.assertEqual('ttl_expired', stream.stop_reason)
        self.assertEqual('Stop', self.writes[-1][1])
        self.assertFalse(any(stream.output))
        self.ms = 500
        self.send(5, x=0, w=.4)
        self.card._tick()
        self.assertAlmostEqual(.06, stream.output[5])

    def test_lateral_hard_limit_still_rejects_whole_step_including_forward(self):
        self.simulate_profile(max_vy=.15, linear_acceleration=3.)
        self.activate()
        self.send(1, x=.05, y=-.25)
        self.card._tick()
        self.assertIn('vy at ', self.card.stream.last['reason'])
        self.assertEqual(1, self.card.stream.counts['rejected'])
        self.assertFalse(self.writes)

    def test_repeated_lateral_rejections_do_not_renew_the_first_limited_step(self):
        self.simulate_profile(max_vy=.11)
        self.activate()
        stream = self.card.stream
        self.send(1, x=0, y=.25)
        self.card._tick()
        self.assertAlmostEqual(.10, stream.output[1])
        self.assertTrue(stream.last['step_clamped'])
        deadline = stream.deadline
        for seq, ms in enumerate((50, 100, 150), start=2):
            self.ms = ms
            self.send(seq, x=0, y=.25)
            self.card._tick()
            self.assertIn('vy at ', stream.last['reason'])
            self.assertEqual(1, stream.command_seq)
            self.assertEqual(deadline, stream.deadline)
            self.assertAlmostEqual(.10, stream.output[1])
        self.assertEqual(3, stream.counts['rejected'])
        self.assertEqual(1, stream.counts['applied'])
        self.ms = 200
        self.card._tick()
        self.assertEqual('ttl_expired', stream.stop_reason)
        self.assertEqual('Stop', self.writes[-1][1])
        self.assertFalse(any(stream.output))

    def test_lower_preset_discards_old_frames_then_enforces_new_lateral_limit(self):
        self.activate()
        self.send(1, x=0, y=-.14)
        self.card._tick()
        self.ms = 50
        self.send(2, x=0, y=-.14)
        changed = self.call('config', speed_preset='slow')
        self.assertTrue(changed['armed'])
        self.assertTrue(changed['navi_restart_required'])
        stream = self.card.stream
        self.assertIsNone(stream.pending)
        self.assertEqual('config_changed', stream.stop_reason)
        self.ms = 100
        self.send(3, x=0, y=-.04, stamp_ms=1_000_000_045)
        self.assertEqual('before_base_servo_config', stream.last['reason'])
        self.send(4, x=0, y=-.21)
        self.card._tick()
        self.assertEqual(.15, self.call('info')['vy_limit'])
        self.assertTrue(stream.last['vector_scaled'])
        self.assertAlmostEqual(-.03, stream.output[1])
        self.assertEqual(['Drive', 'Stop', 'Drive'], [op for _, op, _ in self.writes])
        self.ms = 150
        self.card._tick()
        self.ms = 200
        self.send(5, x=0, y=-.06, control_interface=changed['control_interface'])
        self.card._tick()
        self.assertAlmostEqual(-.06, self.writes[-1][2]['velocity']['linear_y'])
        self.assertFalse(self.call('info')['navi_restart_required'])

    def test_oversized_input_does_not_arm_or_resume_a_paused_session(self):
        self.call('config', dry_run=False)
        self.assertTrue(self.call('start', input_topic='/test/cmd')['awaiting_confirmation'])
        self.send(1, x=.8)
        self.card._tick()
        self.assertFalse(self.writes)
        self.assertTrue(self.call('resume', confirm_motion=True)['armed'])
        self.call('pause')
        self.send(2, x=-.8)
        self.card._tick()
        self.assertFalse(self.call('info')['armed'])
        self.assertFalse(self.writes)

    def test_navi_periodic_echo_retains_mismatch_until_accepted_matching_frame(self):
        self.activate(dry=True)
        source = 'mcp__actucore__navi'
        stale = self.call('info')['control_interface']
        stale['dry_run'] = False
        stale['limits']['upper'][5] = .2
        stale['footprint'].pop('half_length')
        self.send(1, x=0, source=source, control_interface=stale)
        info = self.call('info')
        self.assertTrue(info['navi_restart_required'])
        self.assertEqual('mismatch', info['navi_contract']['state'])
        self.assertEqual(['dry_run', 'limits', 'footprint'], info['navi_contract']['fields'])
        self.call('pause')
        self.assertTrue(self.call('resume')['navi_restart_required'])
        self.ms += 100
        self.send(2, source=source)
        self.card._tick()
        current = self.call('info')['control_interface']
        self.ms += 100
        self.send(3, source=source, x=0, age=800, control_interface=current)
        self.assertTrue(self.call('info')['navi_restart_required'])
        self.ms += 100
        self.send(4, source=source, x=0, control_interface=current)
        state = self.call('info')
        self.assertFalse(state['navi_restart_required'])
        self.assertEqual('echo_matched', state['navi_contract']['state'])
        self.assertEqual('error', self.call('config', footprint_half_length=.31)['state'])
        self.assertFalse(self.call('info')['navi_restart_required'])
        self.worker.call.assert_not_called()

    def test_renamed_controller_warning_requires_its_own_matching_echo(self):
        self.card.drive['max_angular_speed_rad_s'] = .2
        self.activate(dry=True)
        current = self.call('info')['control_interface']
        self.send(0, x=0, source='a', control_interface=current)
        self.assertEqual('echo_matched', self.call('info')['navi_contract']['state'])
        for bad in (dict(source=''), dict(source='a', schema='other'), dict(source='a', mode='other')):
            self.ms += 100
            self.send(1, w=.5, **bad)
            self.card._tick()
            self.assertFalse(self.call('info')['navi_restart_required'])
        self.ms += 100
        self.send(2, w=.5, source='a')
        self.card._tick()
        self.assertEqual('outside_limits', self.call('info')['navi_contract']['state'])
        self.ms += 100
        self.send(1, x=0, source='b', control_interface=current)
        self.assertTrue(self.call('info')['navi_restart_required'])
        self.assertEqual('a', self.call('info')['navi_contract']['source'])
        self.ms += 100
        self.send(3, x=0, source='a', control_interface=current)
        self.assertEqual('echo_matched', self.call('info')['navi_contract']['state'])

    def test_navi_limit_warning_does_not_reject_or_clear_on_its_own_echo(self):
        self.card.drive['max_angular_speed_rad_s'] = .2
        self.activate()
        current = self.call('info')['control_interface']
        self.send(1, control_interface=current)
        self.ms += 10
        self.send(2, w=-.54, control_interface=current)
        self.card._tick()
        info = self.call('info')
        self.assertTrue(info['navi_restart_required'])
        self.assertEqual('outside_limits', info['navi_contract']['state'])
        self.assertEqual({'axis': 'wz', 'requested': -.54, 'limit': .2, 'seq': 2,
                          'received_ms': 1_000_000_010}, info['last_navi_limit_violation'])
        self.assertNotIn('已拒绝该帧', info['description'])
        self.assertEqual(2, info['last_drive']['seq'])
        self.assertAlmostEqual(-.10, info['output'][5])
        self.assertEqual(0, info['counts']['rejected'])
        self.ms += 30
        self.send(3, x=0)
        self.assertTrue(self.call('info')['navi_restart_required'])
        self.ms += 10
        self.send(4, x=0, control_interface=current)
        self.assertFalse(self.call('info')['navi_restart_required'])

    def test_switch_from_fast_to_normal_requires_confirmation_for_higher_acceleration(self):
        self.activate(speed_preset='fast')
        self.send(1)
        self.card._tick()
        changed = self.call('config', speed_preset='normal')
        self.assertEqual('paused', changed['state'])
        self.assertEqual(['limits'], changed['navi_contract']['fields'])
        self.assertEqual([.1, .1], changed['control_interface']['limits']['max_delta_per_step'][:2])
        self.assertEqual(['Drive', 'Stop'], [entry[1] for entry in self.writes])
        self.call('stop')
        self.assertTrue(self.call('start', input_topic='/test/cmd')['navi_restart_required'])
        self.assertEqual('error', self.call('resume', footprint_half_length=.43, confirm_motion=True)['state'])
        self.assertTrue(self.call('resume', confirm_motion=True)['navi_restart_required'])
        self.assertFalse(self.call('config', speed_preset='normal')['changed'])
        self.assertTrue(self.call('info')['navi_restart_required'])

    def test_zero_from_before_tuning_stops_without_confirming_current_limits(self):
        self.activate(dry=True)
        raw = self.call('info')['control_interface']
        self.ms += 5
        self.call('config', speed_preset='slow')
        self.ms += 5
        self.call('config', speed_preset='normal')
        self.ms += 5
        self.send(1, x=0, control_interface=raw, stamp_ms=1_000_000_000)
        info = self.call('info')
        self.assertEqual('zero', info['stop_reason'])
        self.assertTrue(info['navi_restart_required'])
        self.send(2, x=0, control_interface=raw)
        self.assertFalse(self.call('info')['navi_restart_required'])

    def test_negotiated_ttl_covers_slow_navi_but_never_exceeds_software_watchdog(self):
        self.activate(dry=True)
        self.send(1, ttl_ms=301)
        self.card._tick()
        self.assertIn('ttl_ms exceeds', self.card.stream.last['reason'])
        self.assertFalse(any(self.card.stream.output))
        self.send(2, ttl_ms=300)
        self.card._tick()
        self.assertEqual(300, self.card.stream.last['remaining_ms'])
        self.ms = 300
        self.card._tick()
        self.assertFalse(any(self.card.stream.output))

    def test_minimum_and_acceleration_cannot_be_changed_in_real_control(self):
        self.activate()
        self.send()
        self.card._tick()
        before = self.call('info')['control_interface']
        for key in ('min_vx', 'angular_acceleration', 'linear_acceleration', 'footprint_half_length'):
            result = self.call('config', speed_preset='fast', **{key: .06})
            self.assertEqual('error', result['state'])
            self.assertEqual(before, self.call('info')['control_interface'])
        self.assertEqual(['Drive'], [w[1] for w in self.writes])
        self.assertTrue(self.call('pause')['terminal_confirmed'])
        self.assertEqual('error', self.call('resume', confirm_motion=True)['state'])

    def test_rotation_only_clears_translation_and_restart_requires_new_input(self):
        self.activate(rotate_only=True)
        for i in range(1, 4):
            self.ms += 50
            self.card._tick()
            self.ms += 50
            self.send(i, -.3, .2, -.1)
            self.card._tick()
        self.assertEqual((0, 0, 0, 0, 0, -.1), self.card.stream.output)
        self.send(4, .2, .2, 0)
        self.card._tick()
        self.assertEqual('Stop', self.writes[-1][1])
        self.call('stop')
        self.call('config', rotate_only=False)
        self.call('start', input_topic='/test/cmd')
        self.call('resume', confirm_motion=True)
        self.card._tick()
        self.assertFalse(any(self.card.stream.output))

    def test_zero_is_immediate_before_latest_motion_and_not_replaced_by_invalid_zero(self):
        self.activate()
        self.send()
        self.card._tick()
        self.ms = 5
        self.send(2, x=-.1)
        self.send(3, x=0)
        self.send(4, x=0, frame='map')
        self.send(5, x=0, y=.3)
        self.card._tick()
        self.assertEqual(['Drive', 'Stop'], [op for _, op, _ in self.writes])
        self.ms = 100
        self.card._tick()
        self.assertAlmostEqual(.10, self.writes[-1][2]['velocity']['linear_y'])
        self.assertEqual(0, self.writes[-1][2]['velocity']['linear_x'])

    def test_stale_observation_stop_cancels_pending_and_fences_delayed_motion(self):
        self.activate()
        delayed = self.send(1, x=.1)
        self.ms = 1
        self.send(2, x=0, age=501)
        stream = self.card.stream
        self.assertIsNone(stream.pending)
        self.assertEqual('expired_zero', stream.stop_reason)
        self.assertEqual('dropped', stream.last['verdict'])
        self.assertEqual(1, stream.counts['expired'])
        self.assertEqual(0, stream.counts['validated'])
        self.assertIsNone(stream.sink.stats()['holder'])
        self.card._tick()
        self.ms = 15
        self.card._receive(delayed, stream)
        self.card._tick()
        self.assertEqual('before_expired_zero', stream.last['reason'])
        self.assertFalse(self.writes)
        self.send(3, x=.1)
        self.card._tick()
        self.assertEqual(['Drive'], [op for _, op, _ in self.writes])
        self.assertEqual(3, stream.last_drive['seq'])

    def test_expired_zero_brakes_active_drive_before_any_next_frame(self):
        self.activate()
        self.send(1)
        self.card._tick()
        self.ms = 20
        self.send(2)
        self.send(3, x=0, age=501)
        self.assertTrue(self.card.stream.brake)
        self.assertIsNone(self.card.stream.pending)
        self.ms = 55
        self.send(4)
        self.card._tick()
        info = self.call('info')
        self.assertEqual(['Drive', 'Stop'], [op for _, op, _ in self.writes])
        self.assertTrue(info['stop_confirmed'])
        self.assertEqual('expired_zero', info['stop_reason'])
        self.assertEqual(0, info['lease_remaining_ms'])
        self.ms = 60
        self.card._tick()
        self.assertEqual(4, self.card.stream.last_drive['seq'])

    def test_expired_zero_lease_stops_refresh_without_accepting_stale_frame(self):
        self.activate()
        self.send(1)
        self.card._tick()
        self.ms = 40
        self.send(2, x=0, stamp_ms=1_000_000_000, ttl_ms=30)
        self.card._tick()
        self.ms = 85
        self.card._tick()
        self.assertEqual(['Drive', 'Stop'], [op for _, op, _ in self.writes])
        self.assertEqual(1, self.card.stream.counts['rejected'])
        self.assertEqual(1, self.card.stream.counts['validated'])

    def test_foreign_malformed_or_older_stop_does_not_cancel_pending(self):
        self.activate()
        self.send(2)
        self.card._tick()
        self.ms = 10
        self.send(4)
        for fields in ({'seq': 3}, {'seq': 5, 'source': 'other'}, {'seq': True},
                       {'seq': 5, 'frame': 'map'}, {'seq': 5, 'priority': None},
                       {'seq': 5, 'obs_stamp_ms': None}):
            with self.subTest(fields=fields):
                self.send(x=0, age=501, **fields)
                self.assertFalse(self.card.stream.brake)
                self.assertEqual(4, self.card.stream.pending[0]['seq'])
        self.ms = 60
        self.card._tick()
        self.assertEqual(4, self.card.stream.last_drive['seq'])

    def test_invalid_frames_before_motion_do_not_reach_worker(self):
        self.activate()
        for i, changes in enumerate((
            {'frame': 'map'}, {'frame': None}, {'mode': 'joint_position'},
            {'dof': 3}, {'schema': 'motus.control/2'}, {'ttl_ms': 501},
            {'obs_stamp_ms': None}, {'obs_stamp_ms': 1_000_100_000},
            {'values': [0, 0, 1, 0, 0, 0]}, {'values': [0, 0, 0, .1, 0, 0]},
            {'values': [0, 0, 0, 0, -.1, 0]}, {'gripper': 1},
            {'values': [True] * 6}, {'values': [math.nan] * 6},
            {'seq': False}, {'ttl_ms': 0}, {'stamp_ms': 1_000_300_000},
        )):
            self.ms += 100
            self.send(**{'seq': i, **changes})
            self.card._tick()
        self.assertEqual(i + 1, self.card.stream.counts['rejected'])
        self.assertFalse(self.writes)
        json.dumps(self.call('info'), allow_nan=False)

    def test_replay_and_old_session_never_move(self):
        self.activate()
        self.send(2, -.3)
        self.card._tick()
        self.assertLess(self.card.stream.output[0], 0)
        self.ms += 10
        self.send(2, x=0)
        self.send(1)
        self.ms += 50
        self.card._tick()
        self.assertEqual(2, self.card.stream.counts['rejected'])
        self.assertEqual(1, self.card.stream.counts['applied'])
        old = self.card.stream
        queued = self.send(3)
        self.call('pause')
        self.ms += 100
        self.assertEqual('error', self.call('resume')['state'])
        self.call('resume', confirm_motion=True)
        self.card._receive(queued, old)
        self.card._receive(queued, self.card.stream)
        self.card._tick()
        self.assertEqual(1, self.card.stream.counts['received'])
        self.assertEqual(1, self.card.stream.counts['rejected'])
        self.assertIsNone(self.card.stream.last_drive)

    def test_pending_age_is_charged_and_same_command_never_increases_speed(self):
        self.activate()
        self.send()
        self.ms = 60
        self.card._tick()
        self.assertEqual(60, self.card.stream.last['wait_ms'])
        self.ms = 120
        self.card._tick()
        self.assertEqual(1, self.card.stream.counts['applied'])
        self.assertEqual(2, self.card.stream.counts['accepted'])
        self.assertAlmostEqual(.10, self.card.stream.output[0])
        self.ms = 200
        self.card._tick()
        self.assertEqual('Stop', self.writes[-1][1])
        self.assertEqual('ttl_expired', self.card.stream.stop_reason)

    def test_single_servo_binding_and_foreign_navigation(self):
        self.activate()
        self.assertEqual('cruzr_servo', self.gate.owner)
        with self.assertRaisesRegex(ValueError, 'base_servo_already_bound'):
            BaseServoPlugin({}, {}, 'test', self.ros, self.worker, self.gate)
        self.assertEqual(OWNER, self.gate.owner)
        self.call('pause')
        for other in ('cruzr_move_1', 'factory_navigation'):
            self.gate.claim(other)
            self.assertIn(other, self.call('resume', confirm_motion=True)['error'])
            self.assertEqual(other, self.gate.owner)
            self.gate.release(other)
        self.assertFalse(self.writes)

    def test_failed_admission_and_partial_subscription_never_brake(self):
        self.call('config', dry_run=False)
        self.call('start', input_topic='/test/cmd')
        self.status['estop'] = True
        self.assertEqual('error', self.call('resume', confirm_motion=True)['state'])
        self.status['estop'] = False
        self.node.create_subscription.side_effect = [Mock(), RuntimeError('ROS failed')]
        self.assertEqual('error', self.call('resume', confirm_motion=True)['state'])
        self.node.destroy_node.assert_called_once()
        self.assertIsNone(self.gate.owner)
        self.assertFalse(self.writes)

    def test_inactive_stream_is_marked_as_history_until_next_activation(self):
        self.assertEqual('none', self.call('info')['stream_scope'])
        self.activate()
        self.send()
        self.card._tick()
        current = self.call('info')
        self.assertEqual('current', current['stream_scope'])
        self.assertGreater(current['lease_remaining_ms'], 0)
        for action in ('pause', 'stop'):
            self.assertTrue(self.call(action)['terminal_confirmed'])
            history = self.call('read')
            self.assertEqual('history', history['stream_scope'])
            self.assertIn('上次会话记录', history['description'])
            self.assertEqual(current['last_drive'], history['last_drive'])
            self.assertEqual(current['last_command'], history['last_command'])
            self.assertEqual(1, history['counts']['applied'])
            self.assertEqual(0, history['lease_remaining_ms'])
            self.assertIsNone(history['output'])
            self.assertFalse(history['chassis_reserved'])
        waiting = self.call('start', input_topic='/test/cmd')
        self.assertEqual('none', waiting['stream_scope'])
        self.assertIsNone(waiting['last_command'])
        resumed = self.call('resume', confirm_motion=True)
        self.assertEqual('current', resumed['stream_scope'])
        self.assertEqual(0, resumed['counts']['applied'])
        self.assertIsNone(resumed['last_drive'])

    def test_stop_unconfirmed_retains_ownership_and_requires_retry(self):
        self.activate()
        self.send()
        self.card._tick()
        self.status['moving'] = True
        self.assertEqual('error', self.call('stop')['state'])
        self.assertEqual(OWNER, self.gate.owner)
        info = self.call('info')
        self.assertFalse(info['stop_confirmed'])
        self.assertTrue(info['chassis_reserved'])
        self.assertEqual('history', info['stream_scope'])
        self.assertEqual(0, info['lease_remaining_ms'])
        self.assertEqual('error', self.call('resume', confirm_motion=True)['state'])
        self.status['moving'] = False
        self.assertEqual('idle', self.call('stop')['state'])
        self.assertIsNone(self.gate.owner)

    def test_backend_expiry_and_blocked_drive_do_not_authorize_refresh_or_handover(self):
        self.activate()
        real = self.worker.call.side_effect
        entered, release = threading.Event(), threading.Event()

        def slow(method, **kw):
            if method == 'chassis.drive':
                entered.set()
                release.wait(2)
                return {'accepted': False, 'expired': True}
            return real(method, **kw)

        self.worker.call.side_effect = slow
        self.send()
        t = threading.Thread(target=self.card._tick)
        t.start()
        try:
            self.assertTrue(entered.wait(1))
            self.assertEqual('error', self.call('stop')['state'])
            self.assertEqual(OWNER, self.gate.owner)
            self.assertFalse(self.call('info')['armed'])
        finally:
            release.set()
            t.join(1)
        self.assertEqual(0, self.card.stream.counts['applied'])
        self.assertEqual(1, self.card.stream.counts['expired'])
        self.assertEqual('idle', self.call('stop')['state'])
        self.assertIsNone(self.gate.owner)

    def test_worker_stall_must_not_revive_expired_hardware_watchdog(self):
        self.activate()
        self.send()
        self.card._tick()
        self.ms = 80
        self.send(2)
        self.ms = 150
        self.card._tick()
        self.card._tick()
        self.assertEqual(['Drive', 'Stop'], [op for _, op, _ in self.writes])
        self.assertEqual('hardware_watchdog_expired', self.card.stream.stop_reason)
        self.send(3)
        self.card._tick()
        self.assertAlmostEqual(.10, self.writes[-1][2]['velocity']['linear_x'])

    def test_reordered_motion_does_not_replace_newer_pending_command(self):
        self.activate()
        self.send(1)
        self.card._tick()
        self.ms = 90
        self.card._tick()
        self.ms = 100
        self.send(3, x=.3)
        self.send(2, x=-.3)
        self.card._tick()
        self.assertEqual(2, len(self.writes))
        self.ms = 140
        self.card._tick()
        self.assertEqual(3, self.card.stream.last_drive['seq'])
        self.assertAlmostEqual(.20, self.writes[-1][2]['velocity']['linear_x'])
        self.assertEqual([0, 90, 140], [stamp for stamp, _, _ in self.writes])

    def test_backend_rejection_or_timeout_stays_paused_until_explicit_cleanup(self):
        for failure in ({'accepted': False, 'reason': 'denied'}, TimeoutError('timeout')):
            with self.subTest(failure=failure):
                self.activate()
                real = self.worker.call.side_effect
                def deny(method, **kw):
                    if method == 'chassis.drive':
                        if isinstance(failure, Exception):
                            raise failure
                        return failure
                    return real(method, **kw)
                self.worker.call.side_effect = deny
                self.send()
                self.card._run()
                info = self.call('info')
                self.assertFalse(info['armed'])
                self.assertEqual('error', info['state'])
                self.assertEqual(0, info['counts']['applied'])
                self.assertEqual(1, info['counts']['refused'] + info['counts']['rpc_errors'])
                self.assertIsNotNone(info['last_drive']['reason'])
                self.assertEqual(OWNER, self.gate.owner)
                self.worker.call.side_effect = real
                self.assertEqual('idle', self.call('stop')['state'])
                self.assertIsNone(self.gate.owner)

    def test_stopping_during_admission_prevents_any_output(self):
        self.call('config', dry_run=False)
        self.call('start', input_topic='/test/cmd')
        entered = threading.Event()
        results = []
        def slow_admission(method, **kw):
            self.assertEqual('chassis.servo_admit', method)
            entered.set()
            self.assertTrue(self.card.cancel.wait(1))
            return {'admitted': True, 'servo_session': kw['servo_session']}
        self.worker.call.side_effect = slow_admission
        t = threading.Thread(target=lambda: results.append(self.card.dispatch('resume', {'confirm_motion': True})))
        t.start()
        self.assertTrue(entered.wait(1))
        self.assertEqual('paused', self.card.dispatch('pause', {})['state'])
        t.join(1)
        self.assertEqual('error', results[0]['state'])
        self.assertEqual(1, self.worker.call.call_count)
        self.assertFalse(self.card.active)
        self.assertIsNone(self.card.receiver)
        self.assertIsNone(self.gate.owner)

    def test_yaw_and_sideslip_custom_limits_preserve_direction(self):
        self.simulate_profile(max_vy=.15, linear_acceleration=.5, wz_limit=.2)
        self.activate(speed_preset='fast')
        for i in range(12):
            self.ms += 50
            self.card._tick()
            self.ms += 50
            self.send(i, -.30, .15, .2)
            self.card._tick()
            x, y, *_, yaw = self.card.stream.output
            self.assertAlmostEqual(x, -2 * y)
            self.assertLessEqual(y, .15)
            self.assertLessEqual(yaw, .2)
        self.assertAlmostEqual(-.30, x)
        self.assertAlmostEqual(.15, y)
        self.assertAlmostEqual(.2, yaw)

    def test_first_echoed_descriptor_with_foreign_frame_fails_closed(self):
        self.activate()
        self.send(control_interface={'frame': 'world'})
        self.card._tick()
        self.assertFalse(self.writes)
        self.assertEqual('base_link_required', self.card.stream.last['reason'])

    def test_unconfirmed_or_old_worker_cannot_arm(self):
        self.call('config', dry_run=False)
        self.call('start', input_topic='/test/cmd')
        self.worker.call.side_effect = lambda *a, **kw: {'admitted': True}
        self.assertEqual('error', self.call('resume', confirm_motion=True)['state'])
        self.assertTrue(self.call('read')['awaiting_confirmation'])
        self.assertIsNone(self.gate.owner)
        self.node.create_subscription.assert_not_called()

    def test_queued_frame_from_before_watchdog_gap_is_not_replayed(self):
        self.activate()
        self.send()
        self.card._tick()
        self.ms = 60
        self.card._tick()
        self.ms = 120
        self.send(2, age=420)
        self.ms = 185
        self.card._tick()
        self.assertFalse(any(self.card.stream.output))
        self.assertEqual('hardware_watchdog_expired', self.card.stream.stop_reason)
        self.assertEqual(['Drive', 'Drive', 'Stop'], [op for _, op, _ in self.writes])

    def test_long_rpc_gap_discards_pending_pre_stop_motion_even_when_ttl_also_elapsed(self):
        self.activate()
        self.send()
        self.card._tick()
        self.ms = 80
        self.send(2, x=-.3)
        self.ms = 215
        self.card._tick()
        self.card._tick()
        self.assertEqual(['Drive', 'Stop'], [name for _, name, _ in self.writes])
        self.assertFalse(self.card.stream.pending)

    def test_report_configured_limits_without_lifting_small_commands(self):
        self.simulate_profile(max_vy=0, min_vx=.04, min_wz=.1)
        self.call('config', speed_preset='slow')
        info = self.call('start', input_topics=['/test/speed'])
        self.assertEqual('/test/speed', info['input'])
        self.assertEqual(.15, info['vx_limit'])
        self.assertEqual(0, info['vy_limit'])
        self.assertEqual(0, info['control_interface']['limits']['upper'][1])
        self.send(1, x=.01, y=.2, w=.02)
        self.card._tick()
        info = self.call('info')
        self.assertEqual((.01, 0, 0, 0, 0, .02), info['output'])
        self.assertEqual('navi', info['last']['source'])
        self.assertGreater(info['lease_remaining_ms'], 0)
        self.worker.call.assert_not_called()

    def test_live_tightening_stops_discards_old_frames_and_keeps_arbitration(self):
        self.activate()
        self.send(4)
        self.card._tick()
        original = self.card.session
        self.ms += 10
        old = self.send(5)
        self.assertIsNotNone(self.card.stream.pending)
        updated = self.call('config', speed_preset='slow')
        self.assertTrue(updated['changed'] and updated['armed'] and updated['navi_restart_required'])
        self.assertEqual(original, self.card.session)
        self.assertEqual(['Drive', 'Stop'], [e[1] for e in self.writes])
        self.assertIsNone(self.card.stream.pending)
        self.assertFalse(any(self.card.stream.output))
        self.ms += 100
        self.card._receive(old, self.card.stream)
        self.card._tick()
        self.assertEqual('before_base_servo_config', self.card.stream.last['reason'])
        self.send(4, x=.15)
        self.card._tick()
        self.assertIn('not newer', self.card.stream.last['reason'])
        self.assertEqual(2, len(self.writes))
        self.send(6, x=.15)
        self.card._tick()
        self.assertAlmostEqual(.03, self.card.stream.output[0])
        self.assertFalse(self.call('config', speed_preset='slow')['changed'])
        self.assertEqual(['Drive', 'Stop', 'Drive'], [e[1] for e in self.writes])
        for i in range(7, 17):
            self.ms += 50
            self.card._tick()
            self.ms += 50
            self.send(i, x=.15)
            self.card._tick()
        self.assertAlmostEqual(.15, self.card.stream.output[0])

    def test_live_increase_requires_new_confirmation_and_no_automatic_resume(self):
        self.activate()
        self.send(1)
        self.card._tick()
        reply = self.call('config', speed_preset='fast')
        self.assertEqual('paused', reply['state'])
        self.assertFalse(reply['armed'])
        self.assertIsNone(self.gate.owner)
        self.assertEqual(['Drive', 'Stop'], [e[1] for e in self.writes])
        self.assertEqual('error', self.call('resume', speed_preset='slow')['state'])
        self.assertEqual('fast', self.call('info')['speed_preset'])
        self.assertEqual('error', self.call('resume', speed_preset='unknown', confirm_motion=True)['state'])
        self.assertIsNone(self.gate.owner)
        self.assertEqual('error', self.call('resume', confirm_motion=True, speed_preset='slow',
                                           rotate_only=True, wz_limit=.12)['state'])
        self.assertEqual('fast', self.call('info')['speed_preset'])
        self.assertIsNone(self.gate.owner)
        self.call('config', speed_preset='slow', rotate_only=True)
        result = self.call('resume', confirm_motion=True)
        self.assertTrue(result['armed'])
        self.assertEqual(.15, result['vx_limit'])
        self.assertFalse(any(result['output']))
        self.ms += 100
        self.send(2, x=.1, w=.12)
        self.card._tick()
        self.assertEqual((0, 0, 0, 0, 0, .06), self.card.stream.output)
        self.assertEqual('paused', self.call('config', rotate_only=False)['state'])

    def test_dry_tuning_and_mode_transition_never_arm(self):
        self.activate(dry=True)
        self.send(1)
        self.card._tick()
        self.assertEqual('error', self.call('config', footprint_half_width=.41, turn_radius_m=.3)['state'])
        self.assertEqual({'half_width': .35, 'half_length': .35, 'source': 'estimate'},
                         self.call('info')['control_interface']['footprint'])
        still = self.call('config', speed_preset='fast')
        self.assertEqual('ready', still['state'])
        self.assertTrue(still['navi_restart_required'])
        self.assertEqual(.50, still['control_interface']['limits']['upper'][0])
        self.assertFalse(any(self.card.stream.output))
        self.ms += 100
        self.send(2, x=.03)
        self.card._tick()
        self.assertEqual((.03, 0), self.card.stream.output[:2])
        switched = self.call('config', dry_run=False)
        self.assertEqual('paused', switched['state'])
        self.assertFalse(switched['armed'])
        self.assertIsNone(self.card.receiver)
        self.assertEqual('error', self.call('resume')['state'])
        self.assertIsNone(self.gate.owner)
        self.worker.call.assert_not_called()

    def test_unconfirmed_stop_on_live_change_keeps_ownership_and_old_settings(self):
        self.activate()
        self.send(1)
        self.card._tick()
        self.status['moving'] = True
        self.assertEqual('error', self.call('config', speed_preset='slow')['state'])
        state = self.call('info')
        self.assertEqual('normal', state['speed_preset'])
        self.assertEqual(OWNER, state['owner'])
        self.assertFalse(state['armed'])
        self.assertFalse(state['stop_confirmed'])
        self.ms += 50
        self.send(2)
        self.card._tick()
        self.assertEqual(['Drive', 'Stop'], [e[1] for e in self.writes])
        self.status['moving'] = False
        self.assertEqual('paused', self.call('pause')['state'])
        self.assertIsNone(self.gate.owner)

    def test_blocked_change_never_releases_or_arms(self):
        self.activate()
        self.send(1)
        self.card._tick()
        with self.card.io:
            reply = self.call('config', speed_preset='slow')
        self.assertIn('busy_stop_unconfirmed', reply['error'])
        self.assertEqual(OWNER, self.gate.owner)
        self.assertFalse(self.card.active)
        self.assertEqual(.3, self.call('info')['vy_limit'])
        self.assertEqual('idle', self.call('stop')['state'])
        self.assertEqual('Stop', self.writes[-1][1])

    def test_queued_resume_cannot_confirm_changed_speed(self):
        self.activate()
        self.send(1)
        self.card._tick()
        self.assert_queued_resume_cancelled({'confirm_motion': True}, 'paused')

    def test_parked_queued_canvas_resume_cannot_unpark_after_config_change(self):
        topic = self.parked_canvas()
        self.assert_queued_resume_cancelled({'input_topic': topic}, 'ready')
        self.assert_parked_without_admission()

    def assert_queued_resume_cancelled(self, args, expected_state):
        original = self.card.lifecycle
        queued, proceed = threading.Event(), threading.Event()

        class TrackedLock:
            def __enter__(self):
                if threading.current_thread() is worker:
                    queued.set()
                    proceed.wait(2)
                original.acquire()

            def __exit__(self, *args):
                original.release()

        self.card.lifecycle = TrackedLock()
        results = []
        worker = threading.Thread(target=lambda: results.append(self.card.dispatch('resume', args)))
        worker.start()
        try:
            self.assertTrue(queued.wait(1))
            changed = self.call('config', speed_preset='fast')
            self.assertTrue(changed['changed'])
            self.assertEqual(expected_state, changed['state'])
        finally:
            proceed.set()
        worker.join(1)
        self.assertFalse(worker.is_alive())
        self.assertEqual('base_servo_start_cancelled', results[0]['error'])
        self.assertFalse(self.call('info')['armed'])
        self.assertIsNone(self.gate.owner)
