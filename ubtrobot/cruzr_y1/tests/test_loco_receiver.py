"""Interrupts and loss of the dedicated velocity receiver, without hardware."""
import threading
import unittest
from unittest.mock import Mock

import test_base_servo_stream as simulated
from base_servo import OWNER
from loco_receiver import ReceiverError, ServoReceiver


class ServoReceiverTests(unittest.TestCase):
    def setUp(self):
        s = self.sim = simulated.ServoTests()
        self.addCleanup(s.doCleanups)
        s.setUp()

    def test_spin_exception_stops_even_when_fresh_input_is_queued(self):
        s = self.sim
        s.activate()
        s.send()
        s.card._tick()
        s.ms += 50
        s.send(seq=2)
        rx = s.card.receiver
        s.ros.executor_core.add_node.assert_not_called()
        rx.executor.spin_once.side_effect = RuntimeError('broken wait set')
        rx._listen()
        s.card._run()
        info = s.call('info')
        self.assertFalse(info['armed'])
        self.assertTrue(info['stop_confirmed'])
        self.assertIn('broken wait set', info['receiver']['error'])
        self.assertEqual('error', info['state'])
        self.assertEqual('receiver_error', info['stop_reason'])
        self.assertEqual(0, info['input_queue']['pending'])
        self.assertEqual(['Drive', 'Stop'], [w[1] for w in s.writes])
        self.assertEqual(OWNER, s.gate.owner)
        self.assertEqual('error', s.call('resume', confirm_motion=True)['state'])
        s.send(seq=3)
        s.card._tick()
        self.assertEqual(2, len(s.writes))
        self.assertTrue(s.call('pause')['terminal_confirmed'])
        self.assertIsNone(s.gate.owner)
        s.node.destroy_node.assert_called_once()

    def test_executor_stall_is_independent_of_silence_and_cannot_refresh_velocity(self):
        s = self.sim
        s.activate()
        heartbeat = s.card.receiver.heartbeat
        s.ms += 10000
        s.card._tick()
        self.assertEqual(heartbeat + 10, s.card.receiver.heartbeat)
        self.assertEqual(0, s.card.receiver.status()['spin_age_ms'])
        self.assertTrue(s.call('info')['armed'])
        s.send()
        s.card._tick()
        s.ms += 50
        s.card.receiver.heartbeat -= .300
        s.card.receiver.check()
        s.card.receiver.heartbeat -= .001
        s.card._run()
        info = s.call('info')
        self.assertEqual('spin_stalled', info['receiver']['error'])
        self.assertEqual({'receiver_error': 1}, info['stop_stats']['confirmed_by_reason'])
        self.assertEqual(['Drive', 'Stop'], [w[1] for w in s.writes])

    def test_no_destruction_while_executor_busy_and_retry_closes_cleanly(self):
        from rclpy.executors import SingleThreadedExecutor

        s = self.sim
        rx = ServoReceiver(threading.Event())
        entered, release = threading.Event(), threading.Event()
        def spin(timeout_sec):
            if timeout_sec:
                entered.set()
                release.wait(3)
        executor = SingleThreadedExecutor.return_value
        executor.spin_once.side_effect = spin
        rx.start(s.ros.ctx_core, 'offline', [('/cmd', Mock())])
        try:
            self.assertTrue(entered.wait(1))
            with self.assertRaisesRegex(ReceiverError, 'stop_unconfirmed'):
                rx.close()
            s.node.destroy_node.assert_not_called()
            executor.remove_node.assert_not_called()
            executor.shutdown.assert_not_called()
        finally:
            release.set()
            rx.close()
        self.assertIsNone(rx.thread)
        executor.remove_node.assert_called_once_with(s.node)
        executor.shutdown.assert_called_once()
        s.node.destroy_node.assert_called_once()

    def test_pause_keeps_gate_if_receiver_shutdown_cannot_be_confirmed(self):
        s = self.sim
        s.activate()
        s.send()
        s.card._tick()
        rx = s.card.receiver
        rx.thread.is_alive.return_value = True
        self.assertIn('receiver_stop_unconfirmed', s.call('pause')['error'])
        self.assertEqual(OWNER, s.gate.owner)
        s.node.destroy_node.assert_not_called()
        self.assertFalse(s.call('info')['armed'])
        self.assertEqual('error', s.call('resume', confirm_motion=True)['state'])
        rx.thread.is_alive.return_value = False
        self.assertTrue(s.call('stop')['terminal_confirmed'])
        self.assertIsNone(s.gate.owner)
        self.assertEqual(['Drive', 'Stop'], [w[1] for w in s.writes])
