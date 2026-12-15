import json
import time
import unittest

from mapping_keyboard import MappingKeyboard, stream_source
from test_controlled_spatial import Bundle, Client, wait


class FakeStream:
    def __init__(self, replies=None, *, close_err=None, send_err=None):
        self.replies = list(replies or [])
        self.close_err = close_err
        self.send_err = send_err
        self.sent = []
        self.closed = False

    def send(self, payload):
        self.sent.append(payload)
        if self.send_err:
            raise self.send_err
        if self.replies:
            return self.replies.pop(0)
        if payload.get('op') == 'stop':
            return {'ok': True, 'state': 'stopped', 'stationary': True}
        return {'ok': True, 'state': 'moving', 'seq': payload.get('seq', 0)}

    def close(self):
        self.closed = True
        if self.close_err:
            raise self.close_err


class MappingKeyboardTests(unittest.TestCase):
    def _make(self, *, bundle=None, client=None, stream=None, mapping=True, **kw):
        b = bundle or Bundle()
        b.mapping_active = mapping
        c = client or Client()
        st = stream or FakeStream()
        return MappingKeyboard(b, c, stream_factory=lambda *a, **k: st, **kw), b, c, st

    def test_stream_source_bridge_preserves_manual_keyboard_helpers(self):
        src = stream_source(bridge=True)
        self.assertIn('def receive(', src)
        self.assertIn('def dispatch_proxy(', src)
        self.assertIn('zlib.decompress', src)
        self.assertLess(len(src.encode('utf-8')), 120_000)

    def test_acquire_command_release_and_reacquire(self):
        mk, _, _, st = self._make()
        self.assertIn('idle', json.dumps(mk.status()))
        self.assertEqual(mk.release(lease_id='none')['state'], 'idle')

        res = mk.acquire()
        self.assertEqual(res['state'], 'ready')
        l1 = res['lease_id']
        for seq, (vx, vy, vyaw) in enumerate([(0.0, 0.0, 0.0), (0.1, 0.0, 0.0), (-0.1, 0.0, -0.2)], 1):
            self.assertEqual(mk.command(lease_id=l1, vx=vx, vy=vy, vyaw=vyaw, seq=seq)['state'], 'moving')

        # Replayed seq or wrong lease rejected.
        self.assertIn('lease', mk.command(lease_id='wrong', vx=0.1, vy=0.0, vyaw=0.0, seq=4)['error'])
        self.assertIn('lease', mk.command(lease_id=l1, vx=0.1, vy=0.0, vyaw=0.0, seq=3)['error'])

        # Reacquire invalidates old lease.
        l2 = mk.acquire()['lease_id']
        self.assertNotEqual(l1, l2)
        self.assertEqual(mk.command(lease_id=l1, vx=0.0, vy=0.0, vyaw=0.0, seq=1)['state'], 'error')
        self.assertEqual(mk.command(lease_id=l2, vx=0.0, vy=0.0, vyaw=0.0, seq=1)['state'], 'moving')

        self.assertEqual(mk.release(lease_id=l2)['state'], 'stopped')
        self.assertTrue(st.closed)

    def test_invalid_velocities_and_not_mapping_rejected(self):
        mk_off, _, _, _ = self._make(mapping=False)
        res = mk_off.acquire()
        self.assertEqual(res['state'], 'error')
        self.assertIn('mapping', res['error'])

        mk, _, _, _ = self._make()
        lease = mk.acquire()['lease_id']
        for i, (vx, vy, vyaw) in enumerate([
            (5.0, 0.0, 0.0), (0.0, 5.0, 0.0), (0.0, 0.0, 5.0),
            (float('nan'), 0.0, 0.0), (float('inf'), 0.0, 0.0),
        ], 1):
            with self.subTest(v=(vx, vy, vyaw)):
                self.assertEqual(mk.command(lease_id=lease, vx=vx, vy=vy, vyaw=vyaw, seq=i)['state'], 'error')
        mk.force_release()

    def test_lease_timeout_heartbeat_and_force_release(self):
        mk, _, _, st = self._make(lease_timeout_s=0.05)
        mk.acquire()
        wait(lambda: mk.status()['state'] == 'idle')
        self.assertTrue(st.closed)

        mk2, _, _, st2 = self._make(lease_timeout_s=0.12)
        lease = mk2.acquire()['lease_id']
        time.sleep(0.06)
        self.assertEqual(mk2.command(lease_id=lease, vx=0.0, vy=0.0, vyaw=0.0, seq=1)['state'], 'moving')
        time.sleep(0.06)
        self.assertEqual(mk2.command(lease_id=lease, vx=0.0, vy=0.0, vyaw=0.0, seq=2)['state'], 'moving')
        mk2.force_release()
        self.assertEqual(mk2.status()['state'], 'idle')
        self.assertTrue(st2.closed)

    def test_initial_error_reply_serializable_and_stop_fences(self):
        # Error-bearing initial stopped reply keeps last_error as a JSON-serializable string.
        mk, _, _, _ = self._make(stream=FakeStream(replies=[{'ok': True, 'state': 'stopped', 'error': 'watchdog_expired'}]))
        self.assertEqual(mk.acquire()['state'], 'error')
        status = mk.status()
        self.assertIsInstance(status['last_error'], str)
        self.assertIn('watchdog_expired', json.dumps(status))

        # Close failure still persists stop fence and releases tracker.
        st_close = FakeStream(replies=[{'ok': True, 'state': 'stopped'}, {'ok': False, 'error': 'lost_ack'}],
                              close_err=OSError('broken_pipe'))
        mk_c, b_c, _, _ = self._make(stream=st_close)
        lease = mk_c.acquire()['lease_id']
        self.assertEqual(mk_c.release(lease_id=lease)['state'], 'error')
        self.assertTrue(mk_c.has_pending_stop_fence())
        self.assertFalse(b_c.tracker.is_busy())

        # Unconfirmed stop stays blocked until explicitly cleared.
        st_unc = FakeStream(replies=[{'ok': True, 'state': 'stopped'}, {'ok': False, 'error': 'stop_unconfirmed'}])
        mk_u, _, _, _ = self._make(stream=st_unc)
        lease = mk_u.acquire()['lease_id']
        self.assertEqual(mk_u.release(lease_id=lease)['state'], 'error')
        self.assertTrue(mk_u.has_pending_stop_fence())
        self.assertEqual(mk_u.acquire()['state'], 'error')
        self.assertEqual(mk_u.clear_stop_fence()['state'], 'cleared')
        self.assertFalse(mk_u.has_pending_stop_fence())

        # Send exception during acquire fails closed.
        mk_e, _, _, _ = self._make(stream=FakeStream(send_err=OSError('ssh_eof')))
        self.assertEqual(mk_e.acquire()['state'], 'error')


class MappingCardCoexistenceTests(unittest.TestCase):
    def test_coexistence_with_tracker_arm_and_unresolved_chassis(self):
        b, c, st = Bundle(), Client(), FakeStream()
        b.mapping_active = True
        mk = MappingKeyboard(b, c, stream_factory=lambda *a, **k: st)

        # Non-base arm action allowed alongside keyboard.
        b.arm_busy = True
        lease = mk.acquire()['lease_id']
        self.assertTrue([invalid URL]_busy())
        self.assertEqual(mk.status()['lease_id'], lease)
        mk.force_release()
        self.assertFalse([invalid URL]_busy())

        # Busy base tracker or unresolved chassis blocks acquire.
        b.tracker.busy = True
        self.assertEqual(mk.acquire()['state'], 'error')
        b.tracker.busy = False
        b.chassis_unresolved = True
        self.assertEqual(mk.acquire()['state'], 'error')

        # Error on acquire releases tracker.
        b2 = Bundle()
        b2.mapping_active = True
        mk2 = MappingKeyboard(b2, Client(), stream_factory=lambda *a, **k: FakeStream(
            replies=[{'ok': True, 'state': 'stopped', 'error': 'estop'}]))
        mk2.acquire()
        self.assertFalse([invalid URL]_busy())


class ChassisGuardTests(unittest.TestCase):
    def test_chassis_guards_stop_and_record_error(self):
        for err in [
            'estop_button', 'bumper', 'driver_error', 'charging', 'software_estop',
            'mode_changed', 'mapping_exited', 'chassis_disabled', 'watchdog_expired',
            'mux_changed', 'stale_chassis_state',
        ]:
            with self.subTest(guard=err):
                b = Bundle()
                b.mapping_active = True
                st = FakeStream(replies=[{'ok': True, 'state': 'stopped'}, {'ok': True, 'state': 'stopped', 'error': err}])
                mk = MappingKeyboard(b, Client(), stream_factory=lambda *a, **k: st)
                lease = mk.acquire()['lease_id']
                self.assertEqual(mk.command(lease_id=lease, vx=0.1, vy=0.0, vyaw=0.0, seq=1)['state'], 'error')
                self.assertIn(err, mk.status()['last_error'])

    def test_unconfirmed_eof_and_malformed_replies_set_fence(self):
        for name, reply, send_err in [
            ('unconfirmed', {'ok': False, 'error': 'stop_unconfirmed'}, None),
            ('malformed', {'unexpected': True}, None),
            ('eof', None, EOFError('eof')),
        ]:
            with self.subTest(case=name):
                b = Bundle()
                b.mapping_active = True
                replies = [{'ok': True, 'state': 'stopped'}] + ([reply] if reply is not None else [])
                st = FakeStream(replies=replies)
                mk = MappingKeyboard(b, Client(), stream_factory=lambda *a, **k: st)
                lease = mk.acquire()['lease_id']
                if send_err:
                    st.send_err = send_err
                self.assertEqual(mk.command(lease_id=lease, vx=0.1, vy=0.0, vyaw=0.0, seq=1)['state'], 'error')
                self.assertTrue(mk.has_pending_stop_fence())


if __name__ == '__main__':
    unittest.main()
