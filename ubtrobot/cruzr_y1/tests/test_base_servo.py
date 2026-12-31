"""Y1 base_servo migration and stop interlocks, without ROS or hardware."""
from concurrent.futures import ThreadPoolExecutor
import threading
import time
import unittest
from unittest.mock import Mock, patch

from base_servo import BaseServoPlugin
from cards import MotionGate
from native_backend import NativeBackend


class BaseServoMigrationTests(unittest.TestCase):
    def setUp(self):
        self.worker, self.gate = Mock(), MotionGate()
        # Existing deployments may have only the original three settings.
        config = {'enabled': True, 'expected_hz': 10, 'dry_run': True}
        self.card = BaseServoPlugin(config, {}, 'test', None, self.worker, self.gate)

    def test_legacy_start_request_cannot_arm_or_carry_confirmation_to_resume(self):
        tool = self.card.get_tool()
        self.assertEqual('base_servo', tool['name'])
        self.assertEqual('control/velocity', tool['topic_in'][0]['format'])
        self.assertTrue(tool['configSchema']['properties']['dry_run']['default'])
        for confirm in (True, False, None):
            with self.subTest(confirm=confirm), patch.object(self.card, '_subscribe') as subscribe:
                args = {'input_topic': '/legacy/velocity', 'dry_run': False}
                if confirm is not None:
                    args['confirm_motion'] = confirm
                self.assertEqual('error', self.card.dispatch('start', args)['state'])
                idle = self.card.dispatch('info', {})
                self.assertEqual('idle', idle['state'])
                self.assertTrue(idle['dry_run'])
                self.card.dispatch('config', {'dry_run': False})
                del args['dry_run']
                waiting = self.card.dispatch('start', args)
                self.assertTrue(waiting['awaiting_confirmation'])
                self.assertEqual('/legacy/velocity', waiting['input_topic'])
                self.assertFalse(waiting['armed'])
                self.assertEqual('error', self.card.dispatch('resume', {})['state'])
                self.assertEqual('idle', self.card.stop()['state'])
                self.card.dispatch('config', {'dry_run': True})
                self.assertIsNone(self.gate.owner)
                self.worker.call.assert_not_called()
                subscribe.assert_not_called()

    def test_denied_or_unavailable_admission_never_subscribes(self):
        self.card.dispatch('config', {'dry_run': False})
        self.card.dispatch('start', {'input_topic': '/test/cmd'})
        for reply in ({'admitted': False}, {}, TimeoutError('unavailable')):
            with self.subTest(reply=reply), patch.object(self.card, '_subscribe') as subscribe:
                self.worker.call.side_effect = [reply]
                out = self.card.dispatch('resume', {'confirm_motion': True})
                self.assertEqual('error', out['state'])
                self.assertIsNone(self.gate.owner)
                subscribe.assert_not_called()
        self.assertEqual(['chassis.servo_admit'] * 3,
                         [c.args[0] for c in self.worker.call.call_args_list])

    def arm(self):
        def admit(method, **params):
            subscribe.assert_not_called()
            self.assertEqual('chassis.servo_admit', method)
            return {'admitted': True, 'servo_session': params['servo_session']}

        self.worker.call.side_effect = admit
        self.card.dispatch('config', {'dry_run': False})
        self.card.dispatch('start', {'input_topic': '/test/cmd'})
        with patch.object(self.card, '_subscribe') as subscribe, patch('threading.Thread') as thread:
            thread.return_value.is_alive.return_value = False
            self.assertTrue(self.card.dispatch('resume', {'confirm_motion': True})['armed'])
            subscribe.assert_called_once()
        self.assertEqual('cruzr_servo', self.gate.owner)

    def test_unused_session_releases_without_braking_another_operation(self):
        self.arm()
        self.assertEqual('idle', self.card.stop()['state'])
        self.assertIsNone(self.gate.owner)
        self.worker.call.assert_called_once()

    def test_blocked_watchdog_stop_and_inflight_drive_keep_ownership_until_retry(self):
        for blocked, action in (('chassis.stop', 'pause'), ('chassis.stop', 'stop'),
                                ('chassis.drive', 'stop')):
            with self.subTest(blocked=blocked, action=action):
                self.arm()
                entered, release = threading.Event(), threading.Event()
                writes = []

                def call(method, **params):
                    writes.append(method)
                    if method == blocked:
                        entered.set()
                        release.wait(3)
                    return {'accepted': True, 'moving': False}

                self.worker.call.side_effect = call
                stream = self.card.stream

                def tick_once():
                    if blocked == 'chassis.stop':
                        self.card.stop_confirmed = False
                        stream.hardware_deadline = time.monotonic() * 1000 - 1
                    else:
                        now = time.time() * 1000
                        command = dict(schema='motus.control/1', mode='twist', dof=6,
                                       source='navi', priority=50, seq=1, values=[.03, 0, 0, 0, 0, 0],
                                       stamp_ms=now, obs_stamp_ms=now, ttl_ms=200)
                        stream.put(command, time.monotonic() * 1000, now)
                    self.card._tick()

                with ThreadPoolExecutor(max_workers=1) as pool:
                    tick = pool.submit(tick_once)
                    try:
                        self.assertTrue(entered.wait(1))
                        out = self.card.dispatch(action, {})
                        self.assertFalse(out['terminal_confirmed'])
                        self.assertEqual('error', out['state'])
                        self.assertEqual('cruzr_servo', self.gate.owner)
                        self.assertFalse(self.card.dispatch('info', {})['armed'])
                        self.assertEqual('error', self.card.dispatch('config', {'dry_run': True})['state'])
                    finally:
                        release.set()
                    tick.result(timeout=1)
                self.assertEqual('idle', self.card.stop()['state'])
                self.assertIsNone(self.gate.owner)
                self.card._tick()
                expected = ['chassis.drive'] if blocked == 'chassis.drive' else []
                self.assertEqual(expected + ['chassis.stop', 'chassis.status'], writes)


class NativeServoTests(unittest.TestCase):
    def test_native_admission_fails_closed_without_chassis_health_or_mode(self):
        good={'mode':'CHASSIS_MODE_AUTONOMOUS','moving':False,'estop':False,'fault':False}
        for changes in ({'mode':'CHASSIS_MODE_FREE_DRIVE'},{'mode':'unknown'}, {'moving':True},
                        {'estop':True},{'fault':True},{'fault':None}):
            rpc=Mock();b=NativeBackend(Mock(),rpc,Mock());b.spatial.idle=Mock()
            rpc.call.return_value={'current':{**good,**changes}}
            with self.subTest(changes=changes),self.assertRaises(RuntimeError):
                b.call('chassis.servo_admit',{'confirm_motion':True})
            self.assertFalse(any(x.args[2]=='Drive' for x in rpc.call.call_args_list))
        rpc.call.return_value={'current':good}
        self.assertTrue(b.call('chassis.servo_admit',{'confirm_motion':True})['admitted'])
        rpc.reset_mock()
        with self.assertRaises(ValueError):b.call('chassis.servo_admit',{})
        rpc.call.assert_not_called()

    def test_expired_command_is_not_sent_after_slow_factory_idle_check(self):
        rpc=Mock();b=NativeBackend(Mock(),rpc,Mock());b.spatial.idle=Mock()
        out=b.call('chassis.drive',{'vx':.1,'vy':0,'wz':0,'watchdog_ms':100,'expires_wall_ms':time.time()*1000-1})
        self.assertTrue(out['expired'])
        self.assertFalse(any(c.args[2]=='Drive' for c in rpc.call.call_args_list))

    def test_factory_navigation_refusal_does_not_brake_operator_on_cleanup(self):
        rpc=Mock();b=NativeBackend(Mock(),rpc,Mock())
        b.spatial.idle=Mock(side_effect=RuntimeError('factory_navigator_busy'))
        with self.assertRaises(RuntimeError):
            b.call('chassis.drive',{'vx':.1,'vy':0,'wz':0,'watchdog_ms':100})
        out=b.call('chassis.stop',{'if_driver_owned':True})
        self.assertTrue(out['not_driver_owned'])
        rpc.call.assert_not_called()
