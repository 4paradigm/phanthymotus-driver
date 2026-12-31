"""通过画布、伺服周期和模拟底盘核对 hold、Stop 请求及停车确认。"""
import json
import unittest
from unittest.mock import patch

import test_base_servo_stream as simulated


class StopStatsTests(unittest.TestCase):
    def setUp(self):
        self.sim = simulated.ServoTests()
        self.addCleanup(self.sim.doCleanups)
        self.sim.setUp()

    def test_one_log_per_attempt_including_unconfirmed_and_no_raw_input(self):
        s = self.sim
        s.activate()
        s.send()
        s.card._tick()
        s.status['moving'] = True
        with patch('builtins.print') as output:
            self.assertEqual('error', s.call('pause')['state'])
            s.status['moving'] = False
            self.assertTrue(s.call('pause')['terminal_confirmed'])
            s.call('stop')
        records = [json.loads(c.args[1]) for c in output.call_args_list if c.args[0] == '[base_servo.stop]']
        self.assertEqual([False, True], [e['confirmed'] for e in records])
        self.assertEqual(s.call('info')['stop_stats']['recent'], records)
        self.assertNotIn('servo_session', str(records))

    def test_broken_log_pipe_cannot_block_confirmed_stop(self):
        s = self.sim
        s.activate()
        s.send()
        s.card._tick()
        with patch('builtins.print', side_effect=BrokenPipeError):
            self.assertTrue(s.call('pause')['terminal_confirmed'])
        self.assertIsNone(s.gate.owner)

    def test_repeated_zero_and_pause_do_not_inflate_stop_calls(self):
        sim = self.sim
        sim.activate()
        sim.send()
        sim.card._tick()
        for seq in (2, 3, 4):
            sim.ms += 100
            sim.send(seq, x=0)
            sim.card._tick()
        sim.call('pause')
        info = sim.call('info')
        stats = info['stop_stats']
        self.assertEqual({'zero': 3, 'pause': 1}, stats['holds_by_reason'])
        self.assertEqual({'zero': 1}, stats['requests_by_reason'])
        self.assertEqual({'zero': 1}, stats['confirmed_by_reason'])
        self.assertEqual(1, info['counts']['stop_calls'])
        self.assertEqual(['Drive', 'Stop'], [op for _, op, _ in sim.writes])
        event, = stats['recent']
        self.assertEqual((2, 1, False), (event['seq'], event['drive_seq'], event['already_idle']))
        event['seq'] = -1
        self.assertEqual(2, sim.call('info')['stop_stats']['recent'][0]['seq'])

    def test_expiry_tracks_the_lease_not_a_newer_invalid_frame(self):
        sim = self.sim
        sim.activate()
        sim.send(1, age=30)
        sim.ms = 40
        sim.card._tick()
        sim.send(2, values=[.1] * 6)
        sim.ms = 201
        sim.card._tick()
        info = sim.call('info')
        self.assertEqual('rejected', info['last_command']['verdict'])
        event, = info['stop_stats']['recent']
        self.assertEqual('ttl_expired', event['reason'])
        self.assertEqual((1, 200, 40), (event['seq'], event['ttl_ms'], event['wait_ms']))
        self.assertEqual(1_000_000_201, event['stamp_ms'])
        self.assertEqual((201, 231), (event['command_age_ms'], event['observation_age_ms']))
        self.assertEqual(info['last_drive']['rpc_ms'], event['drive_rpc_ms'])

    def test_limited_and_disabled_axis_stops_are_distinct_from_requested_zero(self):
        sim = self.sim
        sim.activate(rotate_only=True)
        sim.send(1, x=0, w=-1)
        sim.card._tick()
        sim.ms = 50
        sim.card._tick()
        sim.ms = 100
        sim.send(2, x=0, w=1)
        sim.card._tick()
        self.assertEqual('zero', sim.call('info')['stop_reason'])
        sim.ms = 200
        sim.send(3, x=0, w=1)
        sim.card._tick()
        sim.ms = 250
        sim.send(4, x=.1)
        sim.card._tick()
        info = sim.call('info')
        self.assertEqual('zero', info['stop_reason'])
        self.assertEqual({'limited_zero': 1, 'masked_zero': 1}, info['stop_stats']['requests_by_reason'])

    def test_expired_zero_uses_its_own_sequence_without_renewing_lease(self):
        sim = self.sim
        sim.activate()
        sim.send(1)
        sim.card._tick()
        sim.ms = 25
        sim.send(2, x=0, age=501)
        sim.card._tick()
        info = sim.call('info')
        event, = info['stop_stats']['recent']
        self.assertEqual(('expired_zero', 2, 1), (event['reason'], event['seq'], event['drive_seq']))
        self.assertEqual(1, info['counts']['validated'])
        self.assertEqual(0, info['lease_remaining_ms'])

    def test_zero_arriving_during_stop_rpc_does_not_relabel_the_confirmation(self):
        sim = self.sim
        sim.activate()
        sim.send(1)
        sim.card._tick()

        def worker(method, **kwargs):
            if method == 'chassis.stop':
                sim.send(2, x=0)
            return sim.backend.call(method, kwargs)

        sim.worker.call.side_effect = worker
        sim.ms = 125
        sim.card._tick()
        info = sim.call('info')
        self.assertEqual('zero', info['stop_reason'])
        stats = info['stop_stats']
        self.assertEqual({'hardware_watchdog_expired': 1}, stats['confirmed_by_reason'])
        self.assertEqual(1, stats['recent'][0]['seq'])

    def test_retry_does_not_relabel_a_previously_unconfirmed_request(self):
        sim = self.sim
        sim.activate()
        sim.send()
        sim.card._tick()
        sim.status['moving'] = True
        self.assertEqual('error', sim.call('pause')['state'])
        sim.status['moving'] = False
        self.assertEqual('paused', sim.call('pause')['state'])
        stats = sim.call('info')['stop_stats']
        self.assertEqual({'pause': 2}, stats['requests_by_reason'])
        self.assertEqual({'pause': 1}, stats['confirmed_by_reason'])
        failed, retried = stats['recent']
        self.assertFalse(failed['confirmed'])
        self.assertTrue(retried['confirmed'])
        self.assertTrue(retried['already_idle'])
        self.assertEqual(['Drive', 'Stop'], [op for _, op, _ in sim.writes])

    def test_bounded_history_keeps_session_counts_and_excludes_caller_strings(self):
        sim = self.sim
        sim.activate()
        for i in range(10):
            sim.ms += 100
            sim.send(2 * i + 1)
            sim.card._tick()
            sim.ms += 50
            sim.send(2 * i + 2, x=0)
            sim.card._tick()
        sim.ms += 100
        sim.send(21)
        sim.card._tick()
        sim.card.pause_for_explicit_command('private-action')
        stats = sim.call('info')['stop_stats']
        self.assertEqual({'zero': 10, 'handover': 1}, stats['requests_by_reason'])
        self.assertEqual([8, 10, 12, 14, 16, 18, 20, 21], [e['seq'] for e in stats['recent']])
        self.assertNotIn('private-action', json.dumps(stats, allow_nan=False))
        self.assertEqual([], sim.call('resume', confirm_motion=True)['stop_stats']['recent'])

    def test_dry_run_never_claims_a_hardware_stop(self):
        sim = self.sim
        sim.activate(dry=True)
        sim.send(1, x=0)
        sim.card._tick()
        stats = sim.call('info')['stop_stats']
        self.assertEqual({'zero': 1}, stats['holds_by_reason'])
        self.assertEqual({}, stats['requests_by_reason'])
        self.assertEqual({}, stats['confirmed_by_reason'])
        self.assertEqual([], stats['recent'])
        self.assertEqual([], sim.writes)

    def test_oversized_sequence_is_omitted_only_in_the_history(self):
        sim = self.sim
        sim.activate()
        seq = 10 ** 1000
        sim.send(seq)
        sim.card._tick()
        sim.ms = 50
        sim.send(seq + 1, x=0)
        sim.card._tick()
        info = sim.call('info')
        self.assertEqual(seq, info['last_drive']['seq'])
        event, = info['stop_stats']['recent']
        self.assertIsNone(event['seq'])
        self.assertIsNone(event['drive_seq'])
        self.assertTrue(event['confirmed'])
