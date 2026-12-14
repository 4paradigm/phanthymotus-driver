"""Chest tray commands, real limit completion, cancellation and ownership."""
import unittest
from unittest.mock import Mock, patch

from canvas_lifecycle import CanvasCard
from cards import MotionGate
from chest_panel import ChestPanelPlugin
from native_backend import NativeBackend


class ChestPanelTests(unittest.TestCase):
    def backend(self, lower=False, upper=False):
        rpc = Mock()
        def call(board, service, method, args, **kwargs):
            if method == 'GetTriggered':
                return {'value': lower if 'lower' in args['device_id'] else upper}
            if method == 'GetStatus':
                return {'value': {'state': 'SERVO_STATE_MOVING', 'position': .01}}
            return {}
        rpc.call.side_effect = call
        backend = NativeBackend(Mock(), rpc, Mock())
        backend.skills.assert_factory_idle = Mock()
        return backend

    def admitted(self, worker=None):
        worker = worker or Mock()
        gate = MotionGate()
        card = ChestPanelPlugin(worker, gate)
        with patch('chest_panel.threading.Thread'):
            self.assertEqual('moving', card.dispatch('open', {'confirm_motion':True})['state'])
        return card, card.active, worker, gate

    def test_lifecycle_and_start_only_read(self):
        worker = Mock()
        card = CanvasCard(ChestPanelPlugin(worker, MotionGate()))
        self.assertEqual('idle', card.start()['state'])
        self.assertEqual('error', card.dispatch('open', {'confirm_motion':True})['state'])
        worker.call.assert_not_called()
        self.assertEqual('ready', card.dispatch('start', {})['state'])
        worker.call.assert_called_once_with('chest_panel.status')
        self.assertIn('close', card.get_tool()['inputSchema']['properties']['action']['enum'])

    def test_idle_stop_does_not_stop_factory_panel(self):
        worker = Mock()
        card = ChestPanelPlugin(worker, MotionGate())
        self.assertEqual('idle', card.dispatch('stop', {})['state'])
        worker.call.assert_not_called()
        backend = self.backend()
        backend.call('chest_panel.stop', {})
        backend.rpc.call.assert_not_called()

    def test_other_motion_owner_blocks_before_thread_or_worker(self):
        worker, gate = Mock(), MotionGate()
        gate.claim('navigation')
        with patch('chest_panel.threading.Thread') as thread:
            self.assertEqual('error', ChestPanelPlugin(worker, gate).dispatch('open', {'confirm_motion':True})['state'])
        worker.call.assert_not_called()
        thread.assert_not_called()
        self.assertEqual('navigation', gate.owner)

    def test_exact_factory_commands_and_driver_owned_stop(self):
        for action, position in [('open', .01), ('close', -.01)]:
            with self.subTest(action=action):
                backend = self.backend()
                backend.call('chest_panel.' + action, {})
                backend.skills.assert_factory_idle.assert_called_once()
                backend.rpc.call.assert_any_call('motion', 'rosanext.hardware.grpc.Servo', 'MoveTo',
                    {'device_id': 'servo_chest_plate', 'position': position}, timeout=1)
                backend.call('chest_panel.stop', {})
                backend.rpc.call.assert_called_with('motion', 'rosanext.hardware.grpc.Servo', 'Stop',
                    {'device_id': 'servo_chest_plate'}, timeout=1)

    def test_limits_define_state_not_commanded_servo_position(self):
        for lower, upper, expected in [(False, False, 'unknown'), (True, False, 'open_limit_reached'),
                                       (False, True, 'closed_limit_reached'), (True, True, 'fault')]:
            with self.subTest(expected=expected):
                out = self.backend(lower, upper).call('chest_panel.status', {})
                self.assertEqual(expected, out['panel_state'])
                self.assertFalse(out['physical_stop_confirmed'])
                self.assertFalse(out['fully_closed_confirmed'])

    def test_retained_firmware_schema_has_exact_panel_wire_types(self):
        from firmware_rpc import FirmwareRpc
        rpc = FirmwareRpc()
        try:
            service = rpc.pool.FindServiceByName('rosanext.hardware.grpc.Servo')
            method = service.methods_by_name['MoveTo']
            self.assertEqual(1, method.input_type.fields_by_name['device_id'].number)
            field = method.input_type.fields_by_name['position']
            self.assertEqual((2, field.TYPE_DOUBLE), (field.number, field.type))
            binary = rpc.pool.FindServiceByName('rosanext.hardware.grpc.BinarySensor')
            field = binary.methods_by_name['GetTriggered'].output_type.fields_by_name['value']
            self.assertEqual((1, field.TYPE_BOOL), (field.number, field.type))
        finally:
            rpc.close()

    def test_conflicting_or_missing_feedback_blocks_motion(self):
        backend = self.backend(True, True)
        with self.assertRaisesRegex(RuntimeError, 'conflicting_limits'):
            backend.call('chest_panel.close', {})
        self.assertFalse(any(c.args[2] == 'MoveTo' for c in backend.rpc.call.call_args_list))
        backend = self.backend()
        backend.rpc.call.return_value = {}
        backend.rpc.call.side_effect = None
        with self.assertRaisesRegex(RuntimeError, 'feedback_missing'):
            backend.call('chest_panel.open', {})

    def test_factory_busy_prevents_command(self):
        backend = self.backend()
        backend.skills.assert_factory_idle.side_effect = RuntimeError('factory_busy')
        with self.assertRaisesRegex(RuntimeError, 'factory_busy'):
            backend.call('chest_panel.open', {})
        backend.rpc.call.assert_not_called()

    def test_already_at_limit_does_not_move(self):
        backend = self.backend(True, False)
        self.assertTrue(backend.call('chest_panel.open', {})['already_at_limit'])
        self.assertFalse(any(c.args[2] == 'MoveTo' for c in backend.rpc.call.call_args_list))

    def test_normal_finish_releases_ownership_without_hardware_stop(self):
        backend = self.backend(True, False)
        backend._chest_owned = True
        backend.call('chest_panel.finish', {'target': 'open'})
        self.assertFalse(backend._chest_owned)
        self.assertFalse(any(c.args[2] == 'Stop' for c in backend.rpc.call.call_args_list))
        backend = self.backend()
        backend._chest_owned = True
        with self.assertRaisesRegex(RuntimeError, 'limit_lost'):
            backend.call('chest_panel.finish', {'target': 'close'})
        self.assertTrue(backend._chest_owned)

    def test_rpc_timeout_does_not_retry_and_preserves_stop_ownership(self):
        backend = self.backend()
        original = backend.rpc.call.side_effect
        def call(*args, **kwargs):
            if args[2] == 'MoveTo':
                raise TimeoutError()
            return original(*args, **kwargs)
        backend.rpc.call.side_effect = call
        with self.assertRaises(TimeoutError):
            backend.call('chest_panel.open', {})
        self.assertEqual(1, sum(c.args[2] == 'MoveTo' for c in backend.rpc.call.call_args_list))
        backend.call('chest_panel.stop', {})
        self.assertEqual('Stop', backend.rpc.call.call_args.args[2])

    @patch('chest_panel._acp_notify')
    def test_completion_requires_stable_limit_without_interrupting_factory(self, notify):
        card, task, worker, gate = self.admitted()
        feedback = iter([{'panel_state': s} for s in ('unknown', 'open_limit_reached', 'unknown', 'open_limit_reached', 'open_limit_reached')])
        worker.call.side_effect = lambda method, **kwargs: next(feedback) if method.endswith('.status') else {}
        with patch('chest_panel.time.monotonic', side_effect=[0, .1, .2, .3, .4, 1.5]):
            card._run(task)
        self.assertEqual('completed', card.latest['status'])
        worker.call.assert_called_with('chest_panel.finish', target='open')
        self.assertFalse(any(c.args[0] == 'chest_panel.stop' for c in worker.call.call_args_list))
        self.assertIsNone(gate.owner)
        self.assertIsNone(card.active)
        notify.assert_called_once()

    @patch('chest_panel._acp_notify')
    def test_timeout_stops_and_retains_gate_until_explicit_stop(self, notify):
        card, task, worker, gate = self.admitted()
        worker.call.return_value = {'panel_state': 'unknown'}
        with patch('chest_panel.time.monotonic', side_effect=[0, 9]):
            card._run(task)
        self.assertEqual('error', card.latest['status'])
        self.assertEqual(task['id'], gate.owner)
        worker.call.assert_called_with('chest_panel.stop')
        self.assertEqual('idle', card.dispatch('stop', {})['state'])
        self.assertIsNone(gate.owner)

    @patch('chest_panel._acp_notify')
    def test_close_completion_only_claims_limit_not_physical_closure(self, notify):
        card, task, worker, gate = self.admitted()
        task['target'] = 'close'
        worker.call.return_value = {'panel_state': 'closed_limit_reached', 'fully_closed_confirmed': False}
        with patch('chest_panel.time.monotonic', side_effect=[0, .1, 1.2]):
            card._run(task)
        result = card.latest['result']
        self.assertEqual('completed', card.latest['status'])
        self.assertEqual('factory_limit_stable_1s', result['completion_basis'])
        self.assertFalse(result['fully_closed_confirmed'])
        worker.call.assert_called_with('chest_panel.finish', target='close')

    @patch('chest_panel._acp_notify')
    def test_cancel_before_worker_start_never_sends_move(self, notify):
        card, task, worker, gate = self.admitted()
        worker.call.return_value = {'stop_acknowledged': True}
        card.dispatch('stop_motion', {})
        self.assertEqual('error', card.dispatch('close', {'confirm_motion':True})['state'])
        card._run(task)
        self.assertEqual('cancelled', card.latest['status'])
        worker.call.assert_called_once_with('chest_panel.stop')
        self.assertIsNone(gate.owner)

    @patch('chest_panel._acp_notify')
    def test_stop_failure_retains_gate_and_allows_stop_retry(self, notify):
        card, task, worker, gate = self.admitted()
        worker.call.side_effect = RuntimeError('stop_failed')
        self.assertEqual('error', card.dispatch('stop_motion', {})['state'])
        card._run(task)
        self.assertEqual('error', card.latest['status'])
        self.assertEqual(task['id'], gate.owner)
        worker.call.side_effect = None
        worker.call.return_value = {'stop_acknowledged': True}
        self.assertEqual('idle', card.dispatch('stop_motion', {})['state'])
        self.assertIsNone(gate.owner)
