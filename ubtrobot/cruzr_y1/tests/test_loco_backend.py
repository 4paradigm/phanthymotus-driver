"""模拟 Y1 的独立 worker，验证底盘写请求乱序、超时与交权。"""
import asyncio
from concurrent.futures import ThreadPoolExecutor
import threading
import time
import unittest
from unittest.mock import Mock, patch

from native_backend import NativeBackend


class LocoBackendTests(unittest.TestCase):
    def setUp(self):
        self.backend = NativeBackend(Mock(METHODS={}), Mock(), Mock())
        self.backend.spatial.idle = Mock()
        self.rpc = self.backend.rpc.call
        self.rpc.return_value = {'current': {'mode': 'CHASSIS_MODE_AUTONOMOUS',
                                             'moving': False, 'estop': False, 'fault': False}}
        self.first, self.second = 'a' * 32, 'b' * 32

    def admit(self, session):
        result = self.backend.call('chassis.servo_admit', {'confirm_motion': True, 'servo_session': session})
        self.assertTrue(result['admitted'])
        self.assertEqual(session, result['servo_session'])

    def drive(self, session, seq, **changes):
        params = dict(vx=.2, vy=0, wz=0, watchdog_ms=100, expires_wall_ms=time.time() * 1000 + 200)
        if session:
            params.update(servo_session=session, servo_seq=seq)
        return self.backend.call('chassis.drive', {**params, **changes})

    def stop(self, session, seq):
        return self.backend.call('chassis.stop', dict(servo_session=session, servo_seq=seq, if_driver_owned=True))

    def writes(self):
        return [c.args[2] for c in self.rpc.call_args_list if c.args[2] in ('Drive', 'Stop')]

    def test_valid_stop_fences_queued_drive_even_before_first_output(self):
        self.admit(self.first)
        self.assertTrue(self.stop(self.first, 2)['not_driver_owned'])
        self.assertEqual('stale_servo_seq', self.drive(self.first, 1)['reason'])
        self.assertTrue(self.drive(self.first, 3)['accepted'])
        for seq in (True, None, 3, 2, 3.1):
            self.assertEqual('stale_servo_seq', self.stop(self.first, seq)['reason'])
        self.assertTrue(self.stop(self.first, 4)['accepted'])
        self.assertTrue(self.drive(self.first, 5)['accepted'])
        self.assertEqual(['Drive', 'Stop', 'Drive'], self.writes())

    def test_old_session_cannot_drive_or_brake_after_handover(self):
        self.admit(self.first)
        self.drive(self.first, 1)
        self.stop(self.first, 2)
        self.admit(self.second)
        self.drive(self.second, 1)
        self.assertEqual('stale_servo_session', self.stop(self.first, 3)['reason'])
        self.assertEqual('stale_servo_session', self.drive(self.first, 4, expires_wall_ms=1)['reason'])
        self.assertFalse(self.backend.call('chassis.stop', {'if_driver_owned': True})['accepted'])
        self.assertFalse(self.drive(None, None)['accepted'])
        self.assertEqual(['Drive', 'Stop', 'Drive'], self.writes())

    def test_legacy_drive_can_take_over_after_stop_without_a_release_rpc(self):
        self.admit(self.first)
        self.drive(self.first, 1)
        self.stop(self.first, 2)
        self.assertTrue(self.drive(None, None)['accepted'])
        self.assertFalse(self.stop(self.first, 3)['accepted'])
        self.assertFalse(self.drive(self.first, 4)['accepted'])
        with self.assertRaisesRegex(RuntimeError, 'busy'):
            self.admit(self.second)
        self.assertEqual(['Drive', 'Stop', 'Drive'], self.writes())
        self.backend.call('chassis.stop', {'if_driver_owned': True})
        self.assertTrue(self.backend.call('chassis.servo_admit', {'confirm_motion': True})['admitted'])

    def test_legacy_takeover_checks_factory_idle_once_then_rechecks_after_300ms(self):
        idle = self.backend.spatial.idle
        with patch('native_backend.time') as clock:
            clock.monotonic.return_value = clock.time.return_value = 1.
            self.admit(self.first)
            self.assertTrue(self.drive(self.first, 1, expires_wall_ms=1200)['accepted'])
            self.assertTrue(self.stop(self.first, 2)['accepted'])
            idle.assert_called_once_with()
            idle.reset_mock()

            # base_drive has no servo session. Its first command needs a fresh
            # check even though servo admission happened less than 300 ms ago.
            takeover = 1.01
            for elapsed_ms in range(0, 271, 30):
                clock.monotonic.return_value = clock.time.return_value = takeover + elapsed_ms / 1000
                self.assertTrue(self.drive(None, None, expires_wall_ms=None)['accepted'])
                self.assertIsNone(self.backend._servo_session)
                idle.assert_called_once_with()
            clock.monotonic.return_value = clock.time.return_value = takeover + .320
            self.assertTrue(self.drive(None, None, expires_wall_ms=None)['accepted'])
            self.assertEqual(2, idle.call_count)
            self.assertEqual(['Drive', 'Stop'] + ['Drive'] * 11, self.writes())

    def test_uncertain_stop_retains_session_for_retry(self):
        self.admit(self.first)
        self.drive(self.first, 1)
        self.rpc.side_effect = TimeoutError
        with self.assertRaises(TimeoutError):
            self.stop(self.first, 2)
        self.rpc.side_effect = None
        with self.assertRaisesRegex(RuntimeError, 'busy'):
            self.admit(self.second)
        self.assertFalse(self.drive(None, None)['accepted'])
        self.assertTrue(self.stop(self.first, 3)['accepted'])
        self.admit(self.second)
        self.assertEqual(['Drive', 'Stop', 'Stop'], self.writes())

    def test_expiry_checked_after_factory_probe_and_before_drive(self):
        with patch('native_backend.time') as clock:
            clock.monotonic.return_value = clock.time.return_value = 1
            self.admit(self.first)
            with self.assertRaisesRegex(ValueError, 'expiry'):
                self.drive(self.first, 1, expires_wall_ms=None)
            receipt = self.drive(self.first, 2, expires_wall_ms=1050)
            self.assertEqual(50, receipt['watchdog_ms'])
            self.backend.spatial.idle.assert_called_once_with()
            self.assertEqual(50_000_000, self.rpc.call_args.args[3]['watchdog_timeout'])
            self.assertEqual(.05, self.rpc.call_args.kwargs['timeout'])
            clock.monotonic.return_value = clock.time.return_value = 1.4

            def slow_idle():
                clock.time.return_value = 1.44

            self.backend.spatial.idle.side_effect = slow_idle
            self.assertTrue(self.drive(self.first, 3, expires_wall_ms=1450)['expired'])
        self.assertEqual(['Drive', 'Stop'], self.writes())

    def test_stop_waits_for_inflight_drive_without_blocking_readers(self):
        self.admit(self.first)
        entered, release, stopping = threading.Event(), threading.Event(), threading.Event()

        def service(board, device, method, args=None, **kwargs):
            if method == 'Drive':
                entered.set()
                self.assertTrue(release.wait(2))
            return self.rpc.return_value

        def stop():
            stopping.set()
            return self.stop(self.first, 2)

        self.rpc.side_effect = service
        with ThreadPoolExecutor(max_workers=2) as pool:
            drive = pool.submit(self.drive, self.first, 1)
            try:
                self.assertTrue(entered.wait(1))
                brake = pool.submit(stop)
                self.assertTrue(stopping.wait(1))
                self.assertFalse(brake.done())
                self.assertEqual(['Drive'], self.writes())
                self.assertFalse(self.backend.call('chassis.status', {})['moving'])
            finally:
                release.set()
            self.assertTrue(drive.result(timeout=1)['accepted'])
            self.assertTrue(brake.result(timeout=1)['accepted'])
        self.assertEqual(['Drive', 'Stop'], self.writes())

    def test_delayed_admission_cannot_reopen_an_older_session(self):
        async def scenario():
            queued, release = asyncio.Event(), asyncio.Event()

            async def delayed(fn, *args):
                queued.set()
                await release.wait()
                return fn(*args)

            with patch('native_backend.asyncio.to_thread', delayed):
                pending = asyncio.create_task(self.backend.dispatch(
                    'chassis.servo_admit', dict(servo_session=self.first, confirm_motion=True)))
                await asyncio.wait_for(queued.wait(), 1)
                self.admit(self.second)
                release.set()
                self.assertFalse((await pending)['accepted'])
            self.assertTrue(self.drive(self.second, 1)['accepted'])
            self.assertEqual(['Drive'], self.writes())

        asyncio.run(scenario())
