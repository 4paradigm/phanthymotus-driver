"""Arm joint control contracts against fake firmware; never move real hardware."""
import math
import threading
import time
import unittest
from unittest.mock import Mock, patch

from arm_joint import ArmJointPlugin, PERIOD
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


def firmware(owners=None, estop=()):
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
            return {'current': {'statuses': [{'joint_id': joint, **IDLE, 'estop': joint in estop} for joint in args['joint_ids']]}}
        if method == 'SetTargets':
            for target in args['targets']:
                positions[target['joint_id']] = target['position']
        return {}
    rpc.call.side_effect = call
    rpc.calls = calls
    return rpc


def fake_worker(reach_target=True, estop=(), fault=(), slow=None, statuses=None, on_enable=None):
    worker, positions, log = Mock(), {joint: 0. for joint in ARM_JOINT_IDS}, []

    def call(method, **params):
        log.append((method, params))
        if method == 'arm_joint.states' and slow is not None and slow['block']:
            slow['entered'].set()
            slow['release'].wait(5)
        if method == 'arm_joint.states':
            return dict(positions)
        if method == 'arm_joint.statuses':
            report = {joint: {**IDLE, 'estop': joint in estop, 'fault': joint in fault} for joint in ARM_JOINT_IDS}
            return statuses(report) if statuses else report
        if method == 'arm_joint.enable' and on_enable:
            on_enable(positions)
        if method == 'arm_joint.set_targets' and reach_target:
            for target in params['targets']:
                positions[target['joint_id']] = target['position']
        return {'accepted': True}
    worker.call.side_effect = call
    worker.log = log
    worker.positions = positions
    return worker


def sent(worker):
    return [params['targets'] for method, params in worker.log if method == 'arm_joint.set_targets']


def desired(targets):
    return {target['joint_id']: target['position'] for target in targets}


class ProviderSelectionTests(unittest.TestCase):
    def backend(self, owners=None, **kwargs):
        backend = NativeBackend(Mock(), firmware(owners, **kwargs), Mock())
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
                         [call for call in rpc.calls if call[1] != 'GetJointIds'][:8])
        self.assertEqual(1, [board for board, method in rpc.calls if method == 'GetJointIds'].count(ARM_BOARD))

    def test_arm_motion_checks_factory_idle_but_hold_does_not(self):
        backend, _ = self.backend()
        backend.skills.assert_factory_idle.reset_mock()
        backend.call('arm_joint.hold', {})
        backend.skills.assert_factory_idle.assert_not_called()
        for method, params in (('arm_joint.enable', {}), ('arm_joint.disable', {}),
                               ('arm_joint.set_targets', {'targets': [{'joint_id': ARM_JOINT_IDS[0], 'position': .1}]})):
            backend.call(method, params)
        self.assertEqual(3, backend.skills.assert_factory_idle.call_count)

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

    def test_provider_is_cached_and_only_resolved_again_after_a_failed_exchange(self):
        backend, rpc = self.backend()
        backend.call('arm_joint.states', {})
        backend.call('arm_joint.states', {})
        self.assertEqual(1, rpc.discover.call_count)
        with self.assertRaises(ValueError):
            backend.call('arm_joint.set_targets', {'targets': []})
        self.assertEqual(1, rpc.discover.call_count)
        original = rpc.call.side_effect
        rpc.call.side_effect = lambda *args, **kwargs: (_ for _ in ()).throw(TimeoutError('unavailable'))
        with self.assertRaises(TimeoutError):
            backend.call('arm_joint.states', {})
        rpc.call.side_effect = original
        self.assertEqual(ARM_JOINT_IDS, list(backend.call('arm_joint.states', {})))
        self.assertEqual(2, rpc.discover.call_count)

    def test_estop_summary_covers_arm_joints_in_rosa_mode(self):
        backend, _ = self.backend()
        result = backend.call('estop.latest', {})
        for joint in ARM_JOINT_IDS:
            self.assertTrue(result['sources']['joint:' + joint]['available'])
            self.assertIs(False, result['sources']['joint:' + joint]['estop'])
        for side in ('left_arm', 'right_arm'):
            self.assertTrue(result['sources'][side]['available'])
            self.assertIs(False, result['sources'][side]['estop'])
            self.assertNotIn(side, result['unknown_sources'])
        tripped = NativeBackend(Mock(), firmware(estop=('joint-r-wrist-pitch',)), Mock()).call('estop.latest', {})
        self.assertIs(True, tripped['estop'])
        self.assertIs(True, tripped['sources']['right_arm']['estop'])
        self.assertIs(False, tripped['sources']['left_arm']['estop'])

    def test_container_mode_estop_summary_still_reports_arms_as_uncovered(self):
        backend, _ = self.backend({LIFT_BOARD: ['joint-torso-lift']})
        result = backend.call('estop.latest', {})
        self.assertTrue(result['sources']['joint:joint-torso-lift']['available'])
        for side in ('left_arm', 'right_arm'):
            self.assertFalse(result['sources'][side]['available'])
            self.assertIn(side, result['unknown_sources'])
        self.assertFalse(any(name.startswith('joint:joint-l-') for name in result['sources']))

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

    def test_unreachable_provider_does_not_hide_the_other_one(self):
        rpc = FirmwareRpc.__new__(FirmwareRpc)
        rpc.lock, rpc.channels, rpc.closed, rpc.grpc = threading.RLock(), {}, False, Mock()

        def call(board, service, method, args=None, timeout=3):
            if board == 'registry':
                return registry(OWNERS)
            if board == ARM_BOARD:
                raise TimeoutError('motion board restarting')
            return {'ok': {'value': OWNERS[board]}}
        rpc.call = call
        self.assertEqual(LIFT_BOARD, rpc.discover(SERVICE, 'joint-torso-lift'))
        with self.assertRaisesRegex(RuntimeError, 'missing_or_ambiguous'):
            rpc.discover(SERVICE, ARM_JOINT_IDS[0])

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
        self.assertEqual([], [entry for entry in worker.log if entry[0] not in ('arm_joint.states', 'arm_joint.statuses')])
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

    def test_configured_limits_are_enforced(self):
        card = ArmJointPlugin({'max_step_deg': 5}, fake_worker(), MotionGate())
        with patch('arm_joint.threading.Thread') as thread:
            self.assertIn('joint_step_exceeds_max_step_deg', card.dispatch('set_positions', self.request(left=[6] + [0] * 6))['error'])
            thread.assert_not_called()
            self.assertEqual('moving', card.dispatch('set_positions', self.request(left=[5] + [0] * 6))['state'])
        for config in ({'max_step_deg': 0}, {'max_step_deg': 91}, {'settle_tolerance_deg': 0}, {'timeout_s': 0},
                       {'max_step_deg': 'x'}, {'max_rate_deg_s': 0}, {'max_rate_deg_s': 4}, {'max_rate_deg_s': 181}):
            with self.subTest(config=config), self.assertRaises(ValueError):
                ArmJointPlugin(config, fake_worker(), MotionGate())

    @patch('arm_joint._acp_notify')
    @patch('arm_joint.time.sleep')
    def test_degrees_map_to_radians_in_the_documented_joint_order(self, sleep, notify):
        worker, gate = fake_worker(), MotionGate()
        card = ArmJointPlugin({}, worker, gate)
        request = self.request(left=[10, 0, 0, 0, 0, 0, 0], right=[0, -10, 0, 0, 0, 0, 0])
        with patch('arm_joint.threading.Thread'):
            result = card.dispatch('set_positions', request)
        self.assertEqual('moving', result['state'])
        self.assertEqual(result['action_id'], gate.owner)
        with self.assertRaisesRegex(ValueError, 'busy'):
            gate.claim('other')
        card.task._run(result['action_id'], desired(card._targets(request, worker.call('arm_joint.states'))), threading.Event())
        final = {target['joint_id']: target['position'] for target in sent(worker)[-1]}
        self.assertEqual({**{joint: 0. for joint in ARM_JOINT_IDS}, 'joint-l-shoulder-pitch': math.radians(10),
                          'joint-r-shoulder-roll': math.radians(-10)}, final)
        self.assertEqual(['arm_joint.enable', 'arm_joint.set_targets'],
                         [entry[0] for entry in worker.log if entry[0] not in ('arm_joint.states', 'arm_joint.statuses')][:2])
        self.assertEqual('completed', card.latest['status'])
        self.assertIsNone(card.active)
        self.assertIsNone(gate.owner)
        self.assertEqual('completed', notify.call_args.args[1])

    @patch('arm_joint._acp_notify')
    @patch('arm_joint.time.sleep')
    def test_motion_is_streamed_as_small_waypoints_to_limit_the_target_rate(self, sleep, notify):
        worker = fake_worker()
        card = ArmJointPlugin({}, worker, MotionGate())
        limit = math.radians(30) * PERIOD * 1.01
        card.task._run('cruzr_arm_joint_test',
                       desired(card._targets(self.request(left=[0] * 6 + [20]), worker.call('arm_joint.states'))),
                       threading.Event())
        waypoints = [targets[6]['position'] for targets in sent(worker)]
        self.assertEqual(math.ceil(math.radians(20) / math.radians(30) / PERIOD), len(waypoints))
        self.assertAlmostEqual(math.radians(20), waypoints[-1])
        self.assertEqual(waypoints, sorted(waypoints))
        previous = 0.
        for position in waypoints:
            self.assertLessEqual(position - previous, limit)
            previous = position
        self.assertEqual('completed', card.latest['status'])

    @patch('arm_joint._acp_notify')
    @patch('arm_joint.time.sleep')
    def test_step_limit_is_checked_again_from_the_real_starting_pose(self, sleep, notify):
        def drift(positions):
            positions['joint-l-wrist-pitch'] = math.radians(-15)
        worker = fake_worker(on_enable=drift)
        gate = MotionGate()
        card = ArmJointPlugin({}, worker, gate)
        with patch('arm_joint.threading.Thread'):
            result = card.dispatch('set_positions', self.request(left=[0] * 6 + [20]))
        self.assertEqual('moving', result['state'])
        card.task._run(result['action_id'], desired(card._targets(self.request(left=[0] * 6 + [20]), worker.call('arm_joint.states'))),
                       threading.Event())
        self.assertEqual('error', card.latest['status'])
        self.assertIn('joint_step_exceeds_max_step_deg:joint-l-wrist-pitch', card.latest['result']['error'])
        self.assertEqual([], sent(worker))
        self.assertEqual(result['action_id'], gate.owner)
        self.assertEqual(result['action_id'], card.active)

    @patch('arm_joint._acp_notify')
    @patch('arm_joint.time.sleep')
    def test_unreached_target_holds_until_stop_releases_ownership(self, sleep, notify):
        worker = fake_worker(reach_target=False)
        gate = MotionGate()
        card = ArmJointPlugin({'timeout_s': 1}, worker, gate)
        with patch('arm_joint.threading.Thread'):
            ident = card.dispatch('set_positions', self.request(left=[0] * 6 + [10]))['action_id']
        card.task._run(ident, desired(card._targets(self.request(left=[0] * 6 + [10]), worker.call('arm_joint.states'))),
                       threading.Event())
        self.assertEqual('error', card.latest['status'])
        self.assertEqual('unknown', card.latest['result']['physical_outcome'])
        self.assertEqual(ident, gate.owner)
        self.assertEqual(ident, card.active)
        self.assertIn('arm_joint_action_active', card.dispatch('set_positions', self.request())['error'])
        self.assertNotEqual('error', card.dispatch('stop', {})['state'])
        deadline = time.monotonic() + 3
        while card.active is not None and time.monotonic() < deadline:
            time.sleep(.02)
        self.assertIsNone(card.active)
        self.assertIsNone(gate.owner)
        self.assertEqual('cancelled', card.latest['status'])

    def test_estop_fault_or_unknown_status_on_any_joint_blocks_motion(self):
        def without_fault(report):
            return {joint: {key: value for key, value in status.items() if key != 'fault'} for joint, status in report.items()}
        def short(report):
            return {joint: status for joint, status in report.items() if joint != ARM_JOINT_IDS[-1]}
        cases = ({'estop': ('joint-r-elbow-yaw',)}, {'fault': ('joint-l-wrist-roll', 'joint-l-wrist-pitch')},
                 {'statuses': without_fault}, {'statuses': short})
        for case in cases:
            worker, gate = fake_worker(**case), MotionGate()
            card = ArmJointPlugin({}, worker, gate)
            with self.subTest(case=case), patch('arm_joint.threading.Thread') as thread:
                result = card.dispatch('set_positions', self.request(left=[0] * 6 + [10]))
                self.assertIn('arm_joint_estop_fault_or_unknown', result['error'])
                self.assertIn('arm_joint_estop_fault_or_unknown', card.dispatch('enable', {'confirm_motion': True})['error'])
                thread.assert_not_called()
            self.assertEqual([], sent(worker))
            self.assertNotIn('arm_joint.enable', [entry[0] for entry in worker.log])
            self.assertIsNone(gate.owner)
        worker = fake_worker(**cases[0])
        card = ArmJointPlugin({}, worker, MotionGate())
        self.assertEqual('disable', card.dispatch('disable', {'confirm_motion': True})['action'])

    def test_enable_and_disable_hold_the_motion_gate_only_while_calling(self):
        worker, gate, seen = fake_worker(), MotionGate(), []
        original = worker.call.side_effect
        worker.call.side_effect = lambda method, **params: (
            seen.append(gate.owner) if method in ('arm_joint.enable', 'arm_joint.disable') else None,
            original(method, **params))[1]
        card = ArmJointPlugin({}, worker, gate)
        self.assertEqual('enable', card.dispatch('enable', {'confirm_motion': True})['action'])
        self.assertEqual('disable', card.dispatch('disable', {'confirm_motion': True})['action'])
        self.assertEqual(2, len(seen))
        self.assertTrue(all(owner and owner.startswith('cruzr_arm_joint_') for owner in seen))
        self.assertIsNone(gate.owner)
        gate.claim('base_drive')
        self.assertIn('busy', card.dispatch('enable', {'confirm_motion': True})['error'])
        self.assertEqual(['arm_joint.statuses', 'arm_joint.enable', 'arm_joint.disable', 'arm_joint.statuses'],
                         [entry[0] for entry in worker.log])
        gate.release('base_drive')

    @patch('arm_joint._acp_notify')
    def test_stop_is_not_queued_behind_a_slow_firmware_call(self, notify):
        slow = {'block': True, 'entered': threading.Event(), 'release': threading.Event()}
        worker, gate = fake_worker(slow=slow), MotionGate()
        card = ArmJointPlugin({}, worker, gate)
        thread = threading.Thread(target=card.dispatch, args=('set_positions', self.request()))
        thread.start()
        self.assertTrue(slow['entered'].wait(2))
        began = time.monotonic()
        self.assertEqual({'state': 'idle'}, card.dispatch('stop', {}))
        self.assertLess(time.monotonic() - began, 1.)
        slow['release'].set()
        thread.join(2)

    def test_stop_holds_the_current_position_without_confirmation(self):
        worker = fake_worker()
        card = ArmJointPlugin({}, worker, MotionGate())
        self.assertEqual({'state': 'idle'}, card.dispatch('stop', {}))
        worker.call.assert_not_called()
        card.active, card.monitoring = 'cruzr_arm_joint_test', True
        with patch('arm_joint.threading.Thread') as thread:
            result = card.dispatch('stop', {})
            thread.assert_not_called()
        self.assertEqual('idle', result['state'])
        self.assertTrue(card.cancelled.is_set())
        self.assertEqual([('arm_joint.hold', {})], worker.log)

    def test_enable_and_disable_call_the_matching_backend(self):
        worker = fake_worker()
        card = ArmJointPlugin({}, worker, MotionGate())
        self.assertEqual('enable', card.dispatch('enable', {'confirm_motion': True})['action'])
        self.assertEqual('disable', card.dispatch('disable', {'confirm_motion': True})['action'])
        self.assertEqual(['arm_joint.statuses', 'arm_joint.enable', 'arm_joint.disable'], [entry[0] for entry in worker.log])
        self.assertIn('unknown_action', card.dispatch('wave', {'confirm_motion': True})['error'])
        card.active = 'busy'
        self.assertIn('arm_joint_action_active', card.dispatch('enable', {'confirm_motion': True})['error'])

    def test_start_and_info_report_degrees_and_radians(self):
        worker = fake_worker()
        worker.positions['joint-l-wrist-pitch'] = math.radians(5)
        card = ArmJointPlugin({}, worker, MotionGate())
        for action in ('start', 'info'):
            result = card.dispatch(action, {})
            self.assertIn('ready' if action == 'start' else 'idle', (result['state'],))
            self.assertAlmostEqual(5., result['positions_deg']['joint-l-wrist-pitch'])
            self.assertAlmostEqual(math.radians(5), result['positions_rad']['joint-l-wrist-pitch'])
            self.assertEqual(14, len(result['statuses']))
        self.assertAlmostEqual(30., card.dispatch('info', {})['max_rate_deg_s'])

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
