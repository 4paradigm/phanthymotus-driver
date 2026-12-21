"""Arm joint control contracts against fake firmware; never move real hardware."""
import math
import threading
import unittest
from unittest.mock import Mock, patch

from arm_joint import ArmJointPlugin
from cards import MotionGate
from firmware_rpc import FirmwareRpc
from joint_contract import ARM_JOINT_IDS
from native_backend import NativeBackend

SERVICE = 'rosa.hardware.grpc.JointControlService'
LIFT_BOARD, ARM_BOARD = '192.168.1.4:52348', '192.168.1.112:50900'
OWNERS = {LIFT_BOARD: ['joint-torso-lift'], ARM_BOARD: ARM_JOINT_IDS}
IDLE = {'enabled': False, 'estop': False, 'fault': False, 'moving': False}


def registry(owners):
    return {'ok': {'value': [{'endpoints': [{'grpc': {'service_fqn': SERVICE, 'host': key.split(':')[0],
                                                       'port': int(key.split(':')[1])}} for key in owners]}]}}


def owned_board(owners, service, joint_id=None):
    keys = [key for key, ids in owners.items() if joint_id in ids]
    if len(keys) != 1:
        raise RuntimeError('native_service_missing_or_ambiguous: ' + service)
    return keys[0]


def firmware(owners=None):
    owners = OWNERS if owners is None else owners
    positions = {**{joint: 0. for joint in ARM_JOINT_IDS}, 'joint-torso-lift': .38}
    rpc, calls = Mock(), []
    rpc.discover.side_effect = lambda service, joint_id=None: owned_board(owners, service, joint_id)

    def call(board, service, method, args=None, timeout=3):
        calls.append((board, method))
        if method == 'GetJointIds':
            return {'ok': {'value': owners[board]}}
        if method == 'ObserveStates':
            return {'current': {'states': [{'joint_id': joint, 'position': positions[joint]} for joint in args['joint_ids']]}}
        if method == 'ObserveStatuses':
            return {'current': {'statuses': [{'joint_id': joint, **IDLE} for joint in args['joint_ids']]}}
        if method == 'SetTargets':
            for target in args['targets']:
                positions[target['joint_id']] = target['position']
        return {}
    rpc.call.side_effect = call
    rpc.calls = calls
    return rpc


def fake_worker(reach_target=True):
    worker, positions, log = Mock(), {joint: 0. for joint in ARM_JOINT_IDS}, []

    def call(method, **params):
        log.append((method, params))
        if method == 'arm_joint.states':
            return dict(positions)
        if method == 'arm_joint.statuses':
            return {joint: dict(IDLE) for joint in ARM_JOINT_IDS}
        if method == 'arm_joint.set_targets' and reach_target:
            for target in params['targets']:
                positions[target['joint_id']] = target['position']
        return {'accepted': True}
    worker.call.side_effect = call
    worker.log = log
    return worker


class ProviderSelectionTests(unittest.TestCase):
    def backend(self, owners=None):
        backend = NativeBackend(Mock(), firmware(owners), Mock())
        backend.skills.assert_factory_idle = Mock()
        return backend, backend.rpc

    def test_lift_and_arms_each_use_the_provider_that_owns_their_joint(self):
        backend, rpc = self.backend()
        self.assertEqual('joint-torso-lift', backend.call('lift.status', {})['native_joint_id'])
        self.assertEqual(ARM_JOINT_IDS, list(backend.call('arm_joint.states', {})))
        self.assertEqual([ARM_JOINT_IDS[0]], list(backend.call('arm_joint.statuses', {}))[:1])
        backend.call('lift.set_target', {'target_height': .1})
        backend.call('arm_joint.enable', {})
        backend.call('arm_joint.set_targets', {'targets': [{'joint_id': 'joint-l-wrist-pitch', 'position': .1}]})
        backend.call('arm_joint.hold', {})
        self.assertEqual([(LIFT_BOARD, 'ObserveStates'), (ARM_BOARD, 'ObserveStates'), (ARM_BOARD, 'ObserveStatuses'),
                          (LIFT_BOARD, 'SetTargets'), (ARM_BOARD, 'Enable'), (ARM_BOARD, 'SetTargets'),
                          (ARM_BOARD, 'ObserveStates'), (ARM_BOARD, 'SetTargets')],
                         [call for call in rpc.calls if call[1] != 'GetJointIds'])

    def test_container_mode_keeps_lift_and_reports_arms_as_unavailable(self):
        backend, rpc = self.backend({LIFT_BOARD: ['joint-torso-lift']})
        self.assertEqual('joint-torso-lift', backend.call('lift.status', {})['native_joint_id'])
        self.assertEqual({LIFT_BOARD}, {board for board, _ in rpc.calls})
        for method in ('arm_joint.states', 'arm_joint.set_targets', 'arm_joint.enable'):
            with self.subTest(method=method), self.assertRaisesRegex(RuntimeError, 'arm_joint_unavailable'):
                backend.call(method, {'targets': []})

    def test_invalid_targets_never_reach_the_firmware(self):
        backend, rpc = self.backend()
        invalid = ([], 'x', [{'joint_id': 'joint-x', 'position': 0}], [{'joint_id': ARM_JOINT_IDS[0]}],
                   [{'joint_id': ARM_JOINT_IDS[0], 'position': True}], [{'joint_id': ARM_JOINT_IDS[0], 'position': float('inf')}])
        for targets in invalid:
            with self.subTest(targets=targets), self.assertRaises(ValueError):
                backend.call('arm_joint.set_targets', {'targets': targets})
        self.assertFalse([call for call in rpc.calls if call[1] == 'SetTargets'])

    def test_discover_selects_by_owned_joint_and_keeps_single_provider_behaviour(self):
        rpc = FirmwareRpc.__new__(FirmwareRpc)
        rpc.lock, rpc.channels, rpc.closed, rpc.grpc = threading.RLock(), {}, False, Mock()
        rpc.call = lambda board, service, method, args=None, timeout=3: (
            registry(OWNERS) if board == 'registry' else {'ok': {'value': OWNERS[board]}})
        self.assertEqual(ARM_BOARD, rpc.discover(SERVICE, ARM_JOINT_IDS[0]))
        self.assertEqual(LIFT_BOARD, rpc.discover(SERVICE, 'joint-torso-lift'))
        for joint_id in (None, 'joint-x'):
            with self.subTest(joint_id=joint_id), self.assertRaisesRegex(RuntimeError, 'missing_or_ambiguous'):
                rpc.discover(SERVICE, joint_id)
        single = {LIFT_BOARD: ['joint-torso-lift']}
        rpc.channels.clear()
        rpc.call = lambda board, service, method, args=None, timeout=3: (
            registry(single) if board == 'registry' else {'ok': {'value': single[board]}})
        self.assertEqual(LIFT_BOARD, rpc.discover(SERVICE))
        self.assertEqual({LIFT_BOARD}, set(rpc.channels))

    def test_provider_outside_the_robot_subnet_is_refused(self):
        rpc = FirmwareRpc.__new__(FirmwareRpc)
        rpc.lock, rpc.channels, rpc.closed, rpc.grpc = threading.RLock(), {}, False, Mock()
        rpc.call = lambda *args, **kwargs: registry({'10.0.0.9:1': ARM_JOINT_IDS})
        with self.assertRaisesRegex(RuntimeError, 'outside_robot_subnet'):
            rpc.discover(SERVICE, ARM_JOINT_IDS[0])
        self.assertEqual({}, rpc.channels)


class ArmJointCardTests(unittest.TestCase):
    def request(self, **overrides):
        values = {'left': [0.] * 7, 'right': [0.] * 7, 'confirm_motion': True}
        values.update(overrides)
        return values

    def test_motion_is_rejected_without_confirmation_before_any_io(self):
        motions = (('set_positions', {'left': [10] + [0] * 6, 'right': [0] * 7}), ('enable', {}), ('disable', {}))
        for value in (None, False, 1, 'true'):
            for action, args in motions:
                worker, gate = fake_worker(), MotionGate()
                card = ArmJointPlugin({}, worker, gate)
                request = dict(args) if value is None else {**args, 'confirm_motion': value}
                with self.subTest(action=action, value=value), patch('arm_joint.threading.Thread') as thread:
                    result = card.dispatch(action, request)
                    self.assertEqual('error', result['state'])
                    self.assertIn('confirm_motion', result['error'])
                    thread.assert_not_called()
                worker.call.assert_not_called()
                self.assertIsNone(gate.owner)

    def test_invalid_angles_are_rejected_before_motion(self):
        worker, gate = fake_worker(), MotionGate()
        card = ArmJointPlugin({}, worker, gate)
        invalid = (('left', [0] * 6, '_must_have_7_angles'), ('right', [0] * 8, '_must_have_7_angles'),
                   ('left', [25] + [0] * 6, 'joint_step_exceeds_max_step_deg'), ('left', [float('nan')] + [0] * 6, 'finite'),
                   ('left', [True] + [0] * 6, 'finite'), ('left', [400] + [0] * 6, 'angle_out_of_physical_range'))
        for side, values, message in invalid:
            with self.subTest(side=side, values=values), patch('arm_joint.threading.Thread') as thread:
                result = card.dispatch('set_positions', self.request(**{side: values}))
                self.assertIn(message, result['error'])
                thread.assert_not_called()
        self.assertEqual([], [entry for entry in worker.log if entry[0] != 'arm_joint.states'])
        self.assertIsNone(gate.owner)

    def test_angles_accept_canvas_text_and_split_forms(self):
        card = ArmJointPlugin({}, fake_worker(), MotionGate())
        states = {joint: 0. for joint in ARM_JOINT_IDS}
        states.update({'joint-l-shoulder-pitch': math.radians(75.6), 'joint-l-shoulder-roll': math.radians(7.5)})
        forms = ('[75.6, 7.5, 0, 0, 0, 0, 5]', '75.6, 7.5, 0 0 0 0 5',
                 ['75.6', '7.5', '0', '0', '0', '0', '5'], [75.6, 7.5, 0, 0, 0, 0, 5])
        for form in forms:
            with self.subTest(form=form):
                targets = card._targets({'left': form, 'right': [0] * 7}, states)
                self.assertAlmostEqual(math.radians(5), targets[6]['position'])
                self.assertEqual('joint-l-wrist-pitch', targets[6]['joint_id'])
        for form in ('', '[1, 2]', 'a, b, c, d, e, f, g', '[1, 2, 3, 4, 5, 6]', None):
            with self.subTest(form=form), self.assertRaisesRegex(ValueError, '_must_have_7_angles'):
                card._targets({'left': form, 'right': [0] * 7}, states)

    def test_configured_step_limit_is_enforced_in_degrees(self):
        card = ArmJointPlugin({'max_step_deg': 5}, fake_worker(), MotionGate())
        with patch('arm_joint.threading.Thread') as thread:
            self.assertIn('joint_step_exceeds_max_step_deg', card.dispatch('set_positions', self.request(left=[6] + [0] * 6))['error'])
            thread.assert_not_called()
            self.assertEqual('moving', card.dispatch('set_positions', self.request(left=[5] + [0] * 6))['state'])
        for config in ({'max_step_deg': 0}, {'max_step_deg': 91}, {'settle_tolerance_deg': 0}, {'timeout_s': 0}, {'max_step_deg': 'x'}):
            with self.subTest(config=config), self.assertRaises(ValueError):
                ArmJointPlugin(config, fake_worker(), MotionGate())

    @patch('arm_joint._acp_notify')
    def test_degrees_map_to_radians_in_the_documented_joint_order(self, notify):
        worker, gate = fake_worker(), MotionGate()
        card = ArmJointPlugin({}, worker, gate)
        request = self.request(left=[10, 0, 0, 0, 0, 0, 0], right=[0, -10, 0, 0, 0, 0, 0])
        with patch('arm_joint.threading.Thread'):
            result = card.dispatch('set_positions', request)
        self.assertEqual('moving', result['state'])
        self.assertEqual(result['action_id'], gate.owner)
        with self.assertRaisesRegex(ValueError, 'busy'):
            gate.claim('other')
        card._move(result['action_id'], card._targets(request, worker.call('arm_joint.states')), threading.Event())
        sent = [entry for entry in worker.log if entry[0] == 'arm_joint.set_targets'][0][1]['targets']
        self.assertEqual({**{joint: 0. for joint in ARM_JOINT_IDS}, 'joint-l-shoulder-pitch': math.radians(10),
                          'joint-r-shoulder-roll': math.radians(-10)},
                         {target['joint_id']: target['position'] for target in sent})
        self.assertEqual(['arm_joint.enable', 'arm_joint.set_targets'],
                         [entry[0] for entry in worker.log if entry[0] != 'arm_joint.states'][:2])
        self.assertEqual('completed', card.latest['status'])
        self.assertIsNone(card.active)
        self.assertIsNone(gate.owner)
        self.assertEqual('completed', notify.call_args.args[1])

    @patch('arm_joint._acp_notify')
    def test_unreached_target_holds_and_keeps_ownership(self, notify):
        worker = fake_worker(reach_target=False)
        card = ArmJointPlugin({'timeout_s': 1}, worker, MotionGate())
        ident = 'cruzr_arm_joint_test'
        card.gate.claim(ident)
        card.active = ident
        with patch('arm_joint.time.sleep'):
            card._move(ident, [{'joint_id': ARM_JOINT_IDS[0], 'position': .1}], threading.Event())
        self.assertEqual('error', card.latest['status'])
        self.assertEqual('unknown', card.latest['result']['physical_outcome'])
        self.assertEqual(ident, card.gate.owner)
        self.assertEqual(ident, card.active)
        self.assertEqual('arm_joint.hold', worker.log[-1][0])
        self.assertEqual('error', notify.call_args.args[1])

    def test_stop_holds_the_current_position_without_confirmation(self):
        worker = fake_worker()
        card = ArmJointPlugin({}, worker, MotionGate())
        self.assertEqual({'state': 'idle'}, card.dispatch('stop', {}))
        worker.call.assert_not_called()
        card.active = 'cruzr_arm_joint_test'
        self.assertEqual('idle', card.dispatch('stop', {})['state'])
        self.assertTrue(card.cancelled.is_set())
        self.assertEqual([('arm_joint.hold', {})], worker.log)

    def test_enable_and_disable_call_the_matching_backend(self):
        worker = fake_worker()
        card = ArmJointPlugin({}, worker, MotionGate())
        self.assertEqual('enable', card.dispatch('enable', {'confirm_motion': True})['action'])
        self.assertEqual('disable', card.dispatch('disable', {'confirm_motion': True})['action'])
        self.assertEqual(['arm_joint.enable', 'arm_joint.disable'], [entry[0] for entry in worker.log])
        self.assertIn('unknown_action', card.dispatch('wave', {'confirm_motion': True})['error'])
        card.active = 'busy'
        self.assertIn('arm_joint_action_active', card.dispatch('enable', {'confirm_motion': True})['error'])

    def test_unavailable_provider_is_reported_as_an_error(self):
        worker = fake_worker()
        worker.call.side_effect = RuntimeError('arm_joint_unavailable: native_service_missing_or_ambiguous')
        card = ArmJointPlugin({}, worker, MotionGate())
        for action in ('start', 'info', 'action_status'):
            result = card.dispatch(action, {})
            self.assertEqual('error', result['state'])
            self.assertIn('arm_joint_unavailable', result['error'])

    def test_schema_declares_motion_confirmation_and_arm_resources(self):
        card = ArmJointPlugin({}, fake_worker(), MotionGate())
        schema = card.get_tool()
        self.assertEqual(('arm_joint', 'actuator'), (schema['name'], schema['type']))
        self.assertEqual(['arm_l', 'arm_r'], schema['inputSchema']['x-resource'])
        params = schema['inputSchema']['x-action-params']
        for action in ('set_positions', 'enable', 'disable'):
            self.assertIn('confirm_motion', params[action]['params'])
            self.assertIn('confirm_motion', params[action]['required'])
        for action in ('start', 'info', 'action_status', 'stop', 'cancel'):
            self.assertNotIn('confirm_motion', params[action]['params'])
        self.assertEqual(['left', 'right'], params['set_positions']['params'][:2])
        self.assertNotIn('default', schema['inputSchema']['properties']['confirm_motion'])


if __name__ == '__main__':
    unittest.main()
