"""First-boot G12 handoff is one-shot and subordinate to every card/stop."""
import copy
import importlib.util
import json
import sys
import tempfile
import threading
import time
import types
from pathlib import Path
from unittest.mock import patch

import test_driver as fixtures
from test_controlled_spatial import Client
from controlled_spatial import SpatialStore
from boot_remote import BootRemote

def host_module(name):
    spec = importlib.util.spec_from_file_location(name, Path(__file__).resolve().parents[1]/'host'/f'{name}.py')
    value = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(value)
    return value

native = host_module('navigation_rpc')
controller = host_module('controller_boot')


class ControllerBootLoggingTests(fixtures.unittest.TestCase):
    def test_atomic_logging_is_installed_before_master_or_ros_startup(self):
        from unittest.mock import Mock
        events = []
        writer = types.SimpleNamespace(install=Mock(side_effect=lambda **kw: events.append(('logsafe', kw))))
        def master(*args, **kwargs):
            events.append(('master', None))
            raise RuntimeError('test_stop_before_ros')
        with patch.dict(sys.modules, {'logsafe': writer}), \
                patch.object(controller.signal, 'signal'), \
                patch.object(controller, 'wait_for_master', side_effect=master):
            with self.assertRaisesRegex(RuntimeError, 'test_stop_before_ros'):
                controller.run(63)
        self.assertEqual(events, [('logsafe', {'check_fd': False}), ('master', None)])

    def test_controller_payload_and_installer_include_canonical_writer(self):
        import base64
        import bootstrap
        remote = host_module('bootstrap_remote')
        files = bootstrap.payload_files()
        self.assertIn('logsafe.py', remote.OWNED['controller'])
        root = Path(__file__).resolve().parents[1]
        self.assertEqual(base64.b64decode(files['host/logsafe.py']),
                         (root.parents[1] / 'common/logsafe.py').read_bytes())
        # Exercise the installer's file-copy loop with its production CLI.
        installer = host_module('install_controller')
        with tempfile.TemporaryDirectory() as folder:
            folder = Path(folder)
            workspace = folder / 'workspace'
            (workspace / 'devel').mkdir(parents=True)
            (workspace / 'devel/setup.bash').touch()
            model = workspace / 'src/kuavo_assets/models/biped_s63/urdf/biped_s63.urdf'
            model.parent.mkdir(parents=True); model.touch()
            payload = folder / 'payload'
            payload.mkdir()
            for name in ('controller_boot.py', 'logsafe.py'):
                (payload / name).write_bytes(base64.b64decode(files['host/' + name]))
            target = folder / 'installed'
            with patch.object(installer, '__file__', str(payload / 'install_controller.py')), \
                    patch.object(installer, 'ROOT', target), \
                    patch.object(installer.os, 'geteuid', return_value=0), \
                    patch.object(installer.subprocess, 'run'), \
                    patch.object(installer.Path, 'write_text'), \
                    patch.object(sys, 'argv', ['install_controller.py', '--workspace', str(workspace),
                        '--master', 'http://127.0.0.1:11311', '--ros-ip', '127.0.0.1',
                        '--confirm-auto-initialize-and-pause']):
                installer.main()
            self.assertEqual((target / 'logsafe.py').read_bytes(), (payload / 'logsafe.py').read_bytes())
            self.assertEqual((target / 'controller_boot.py').read_bytes(), (payload / 'controller_boot.py').read_bytes())


class BootRemoteTests(fixtures.unittest.TestCase):
    setUpDriver = fixtures.DriverContractTests.setUp
    tearDownDriver = fixtures.DriverContractTests.tearDown

    def setUp(self):
        self.setUpDriver()
        self.temp = tempfile.TemporaryDirectory()
        self.old_store = self.bundle.spatial.store
        self.bundle.spatial.store = SpatialStore(self.temp.name+'/db')
        self.client = Client()
        self.node.create_subscription = lambda kind, topic, callback, depth: callback
        self.node.destroy_subscription = lambda subscription: None
        self.bundle.spatial.client = self.client
        self.remote = self.bundle.boot_remote
        self.input_ready_patch = patch.object(self.bundle.upper_bridge, 'wait_input_owner',
                                              side_effect=lambda owner, check: check())
        self.input_ready_patch.start()
        self.addCleanup(self.input_ready_patch.stop)
        self.read_unavailable = self.remote.attempt.__globals__['NavigationStateUnavailable']
        self.remote.enabled = True
        self.remote.status = {'state': 'waiting'}
        # The ordinary fixture disables automatic boot behavior; emulate the
        # Linux host identity only for this feature's explicitly enabled cases.
        self.host_identity = patch('boot_remote.Path.read_text',
            return_value='b3e4392d-0d0e-43a2-bbe3-1f6d8a81f24a')
        self.host_identity.start()
        self.addCleanup(self.host_identity.stop)
        self.boot = {'state': 'complete', 'boot_pause_confirmed': True,
            'initialization_requested': True, 'initialization_accepted': True,
            'launch_ownership': 'service', 'initial_control_mode': 3,
            'boot_id': 'e0f4fcc6-f92f-431b-b874-d927074f915b',
            'ready_age_s': 1., 'g12_owner': '/actual_sdk_converter', 'g12_age_s': .01, 'g12_neutral': True}
        self.feedback()
        self.ros.emit('/enable_control_state', False)
        original = self.client.native
        def native(operation, **kwargs):
            if operation == 'remote_ready':
                self.client.calls.append((operation, kwargs))
                self.client.feedback['agvState']['softwareEstop'] = False
                return {'success': True, 'stationary': True, 'software_estop': False, 'old_task_cancelled': True}
            return original(operation, **kwargs)
        self.native_patch = patch.object(self.client, 'native', side_effect=native)
        self.native_patch.start()

    def tearDown(self):
        self.native_patch.stop()
        self.tearDownDriver()
        self.old_store.close()
        self.temp.cleanup()

    def feedback(self, **values):
        self.boot.update(values)
        self.bundle.state._boot_update({'data': json.dumps(self.boot)})

    def test_first_boot_prepares_control_without_any_nonzero_or_joint_target(self):
        self.assertTrue(self.remote.attempt())
        self.assertEqual(self.remote.info()['state'], 'ready', self.remote.info())
        self.assertEqual([call[0] for call in self.client.calls], ['soft_stop', 'remote_ready'])
        self.assertEqual(self.client.calls[-1][1]['g12_owner'], '/actual_sdk_converter')
        self.assertEqual([s[:3] for s in self.ros.sent_services], [
            ('/enable_vel_control', 'std_srvs/SetBool', {'data': False}),
            ('/enable_control', 'std_srvs/SetBool', {'data': True}),
            ('/enable_vel_control', 'std_srvs/SetBool', {'data': True})])
        for topic, _, message in self.ros.published:
            self.assertEqual(topic, '/cmd_vel')
            self.assertTrue(all(value == 0 for group in message.values() for value in group.values()))
        self.assertFalse(self.bundle.state.motion_blocked)
        self.bundle.upper_bridge.ensure.assert_called_once()
        self.assertEqual(self.bundle._upper_route_key,
                         (self.bundle._stop_epoch, self.bundle.ros1.connection))
        self.assertEqual(self.bundle.upper_bridge.owner(), 'remote')

    def test_missing_velocity_bridge_never_enables_remote_control(self):
        self.bundle._upper_route_key = None
        self.bundle.upper_bridge.ensure.side_effect = RuntimeError('upper_velocity_bridge_not_ready')
        self.assertTrue(self.remote.attempt())
        self.assertEqual(self.remote.info()['state'], 'error')
        self.assertFalse(self.ros.sent_services)
        self.assertIsNone(self.bundle._upper_route_key)

    def test_boot_complete_before_enable_probe_waits_without_consuming_permit(self):
        with patch.object(self.bundle.state, 'confirmed_enable', side_effect=RuntimeError('probe pending')):
            self.assertFalse(self.remote.attempt())
        self.assertEqual(self.remote.info()['stage'], 'waiting_for_enable_verification')
        self.assertIsNone(self.bundle.spatial.store.state('boot_remote:' + self.boot['boot_id']))
        self.assertFalse(self.ros.sent_services)
        self.assertFalse(self.client.calls)
        self.assertTrue(self.remote.attempt())
        self.assertEqual(self.remote.info()['state'], 'ready')

    def test_stop_while_enable_probe_pending_never_resumes(self):
        with patch.object(self.bundle.state, 'confirmed_enable', side_effect=RuntimeError('probe pending')):
            self.assertFalse(self.remote.attempt())
        self.remote.cancel('software_pause_requested')
        self.assertTrue(self.remote.attempt())
        self.assertFalse(self.ros.sent_services)
        self.assertFalse(self.client.calls)

    def test_discovery_timeout_waits_without_consuming_permit_then_recovers(self):
        with patch.object(self.bundle.sensors, 'require_profile', side_effect=RuntimeError('rosapi timeout')):
            self.assertFalse(self.remote.attempt())
        self.assertEqual(self.remote.info()['stage'], 'waiting_for_robot_identity')
        self.assertIsNone(self.bundle.spatial.store.state('boot_remote:' + self.boot['boot_id']))
        self.assertFalse(self.ros.sent_services)
        self.assertTrue(self.remote.attempt())
        self.assertEqual(self.remote.info()['state'], 'ready')

    def test_stop_during_identity_wait_does_not_resume_when_discovery_recovers(self):
        with patch.object(self.bundle.sensors, 'require_profile', side_effect=RuntimeError('rosapi timeout')):
            self.assertFalse(self.remote.attempt())
        self.remote.cancel('software_pause_requested')
        self.assertTrue(self.remote.attempt())
        self.assertFalse(self.ros.sent_services)
        self.assertFalse(self.client.calls)

    def test_boot_waits_for_persisted_map_transition_to_be_proven_inactive(self):
        spatial = self.bundle.spatial
        transition = {'operation': 'load_map', 'stage': 'ChangeCartoMap',
                      'chassis_boot_id': '00000000-0000-0000-0000-000000000002'}
        spatial.store.state('pending', {'map_transition': transition})
        state = self.client.feedback['state']
        state.update(nodeStates=[], edgeStates=[], actionStates=[])

        with patch('builtins.print') as log, patch.object(
                self.client, 'observe', side_effect=self.read_unavailable(('agvState', 'state'), 'connection')):
            self.assertFalse(self.remote.attempt())
        entry = json.loads(log.call_args.args[0].split('map_reconciliation ', 1)[1])
        self.assertEqual(entry['stage'], 'observe_chassis_idle')
        self.assertEqual(entry['sample'], 1)
        self.assertEqual(entry['reason'], 'connection')
        self.assertEqual(entry['missing_feedback'], ['agvState', 'state'])
        self.assertGreaterEqual(entry['elapsed_s'], 0)
        self.assertEqual(self.remote.info()['stage'], 'waiting_for_previous_map_operation')
        self.assertEqual(spatial.store.state('pending')['map_transition'], transition)
        self.assertIsNone(spatial.store.state('boot_remote:' + self.boot['boot_id']))
        self.assertFalse(self.ros.sent_services)
        self.assertFalse(self.client.commands)

        spatial._mapping_cleanup_retry_at = 0.
        self.feedback(ready_age_s=self.remote.WINDOW_S + 10.)
        self.assertFalse(self.remote.attempt())
        self.assertIsNone(spatial.store.state('pending')['map_transition'])
        self.assertFalse(self.ros.sent_services)
        self.feedback()
        self.assertTrue(self.remote.attempt())
        self.assertEqual(self.remote.info()['state'], 'ready', self.remote.info())

    def test_boot_map_recovery_window_expires_without_control_writes(self):
        spatial = self.bundle.spatial
        transition = {'operation': 'load_map', 'stage': 'ChangeCartoMap',
                      'chassis_boot_id': '00000000-0000-0000-0000-000000000002'}
        spatial.store.state('pending', {'map_transition': transition})
        self.bundle.spatial.client.feedback['state']['driving'] = True
        self.assertFalse(self.remote.attempt())
        self.feedback(ready_age_s=self.remote.MAP_RECOVERY_WINDOW_S + 1.)
        self.assertTrue(self.remote.attempt())
        self.assertEqual(self.remote.info()['reason'], 'previous_map_operation_unconfirmed')
        self.assertEqual(spatial.store.state('pending')['map_transition'], transition)
        self.assertFalse(self.ros.sent_services)

    def test_enable_probe_pending_does_not_extend_boot_window(self):
        self.feedback(ready_age_s=61.)
        with patch.object(self.bundle.state, 'confirmed_enable', side_effect=RuntimeError('probe pending')):
            self.assertTrue(self.remote.attempt())
        self.assertEqual(self.remote.info()['state'], 'skipped')
        self.assertFalse(self.ros.sent_services)

    def test_native_release_failure_preserves_its_stage_and_error_code(self):
        original = self.client.native
        failure = {'success': False, 'stage': 'cancel_old_task',
                   'error_code': 'boot_remote_fresh_neutral_or_zero_output_unconfirmed',
                   'delivery_uncertain': False}
        def native(operation, **args):
            return failure if operation == 'remote_ready' else original(operation, **args)
        with patch.object(self.client, 'native', side_effect=native):
            self.remote.attempt()
        info = self.remote.info()
        self.assertEqual(info['error'], failure['error_code'])
        self.assertEqual(info['native_failure'], {k: failure[k] for k in
                         ('stage', 'error_code', 'delivery_uncertain')})
        self.assertFalse(self.bundle.state.confirmed_enable())

    def test_boot_zero_reaches_input_only_after_confirmed_hold_and_gate_ack(self):
        bridge = self.bundle.upper_bridge
        acknowledged = []
        original_twist = self.bundle.twist
        def gate(owner, check):
            check()
            self.assertEqual(self.client.calls[-1][0], 'soft_stop')
            self.assertFalse(self.ros.sent_services)
            self.assertEqual(owner, 'card')
            self.assertEqual(bridge.owner(), 'card')
            self.assertFalse(bridge.allowed())
            acknowledged.append(True)
        def zero(*args, **kwargs):
            self.assertTrue(acknowledged)
            self.assertEqual(bridge.owner(), 'card')
            self.assertFalse(bridge.allowed())
            return original_twist(*args, **kwargs)
        with patch.object(bridge, 'wait_input_owner', side_effect=gate), \
                patch.object(self.bundle, 'twist', side_effect=zero):
            self.remote.attempt()
        self.assertEqual(self.remote.info()['state'], 'ready', self.remote.info())

    def test_missing_input_gate_ack_never_enables_control_or_releases_chassis(self):
        with patch.object(self.bundle.upper_bridge, 'wait_input_owner',
                          side_effect=RuntimeError('upper_bridge_input_owner_unconfirmed')):
            self.remote.attempt()
        self.assertEqual(self.remote.info()['stage'], 'connect_zero_velocity_input')
        self.assertFalse(any(call[2].get('data') is True for call in self.ros.sent_services))
        self.assertNotIn('remote_ready', [call[0] for call in self.client.calls])

    def test_factory_soft_stop_output_suppression_keeps_velocity_disabled_until_release(self):
        original = self.client.native
        def native(operation, **args):
            if operation == 'remote_ready':
                self.assertIs(self.bundle.state.read('upper_velocity_enabled')[0], False)
                self.assertTrue(self.bundle.state.motion_blocked)
                self.assertFalse(self.bundle.upper_bridge.allowed())
                self.assertEqual(self.bundle.upper_bridge.owner(), 'card')
            return original(operation, **args)
        with patch.object(self.client, 'native', side_effect=native):
            self.remote.attempt()
        self.assertEqual(self.remote.info()['state'], 'ready', self.remote.info())
        self.assertIs(self.bundle.state.read('upper_velocity_enabled')[0], True)

    def test_new_boot_reconciles_persisted_boot_preparation_before_enable(self):
        self.bundle.spatial._preparation = {'owner': 'boot_remote_ready', 'delivery_uncertain': True}
        self.bundle.spatial._persist()
        original = self.client.native
        def native(operation, **args):
            result = original(operation, **args)
            if operation == 'soft_stop':
                self.assertFalse(self.ros.sent_services)
                result['older_release_fenced'] = True
            return result
        with patch.object(self.client, 'native', side_effect=native):
            self.assertTrue(self.remote.attempt())
        self.assertEqual(self.remote.info()['state'], 'ready', self.remote.info())
        self.assertIsNone(self.bundle.spatial._preparation)
        self.assertIsNone(self.bundle.spatial.store.state('pending')['chassis_preparation'])

    def test_old_boot_preparation_without_release_fence_never_enables(self):
        self.bundle.spatial._preparation = {'owner': 'boot_remote_ready', 'delivery_uncertain': True}
        self.remote.attempt()
        self.assertEqual(self.remote.info()['error'], 'boot_remote_previous_release_not_fenced')
        self.assertFalse(any(call[2].get('data') is True for call in self.ros.sent_services))

    def test_persisted_navigation_and_upper_handoff_share_native_stop_before_g12(self):
        spatial = self.bundle.spatial
        preparation = {'operation': 'upper_handoff', 'stage': 'native_upper_handoff',
                       'delivery_uncertain': True}
        spatial.store.state('pending', {'chassis_preparation': preparation,
                                        'navigation': {'action_id': 'old'}, 'uncertain': True})
        original = self.client.native

        def native(operation, **args):
            result = original(operation, **args)
            if operation == 'soft_stop':
                self.assertFalse(self.ros.sent_services)
                result['older_release_fenced'] = True
            return result

        with patch.object(self.client, 'native', side_effect=native):
            self.assertTrue(self.remote.attempt())
        self.assertEqual(self.remote.info()['state'], 'ready', self.remote.info())
        self.assertEqual([operation for operation, _ in self.client.calls], ['soft_stop', 'remote_ready'])
        self.assertIsNone(spatial.store.state('pending')['chassis_preparation'])
        self.assertIsNone(spatial.store.state('pending')['navigation'])
        self.assertFalse(spatial.store.state('pending')['uncertain'])

    def test_persisted_navigation_without_native_fence_never_enables(self):
        spatial = self.bundle.spatial
        spatial.store.state('pending', {'navigation': {'action_id': 'old'}, 'uncertain': True})
        self.assertTrue(self.remote.attempt())
        self.assertEqual(self.remote.info()['error'], 'boot_remote_previous_release_not_fenced')
        self.assertNotIn('remote_ready', [operation for operation, _ in self.client.calls])
        self.assertFalse(any(call[2].get('data') is True for call in self.ros.sent_services))

    def test_boot_preparation_does_not_override_other_unresolved_operations(self):
        spatial = self.bundle.spatial
        for field, value in (('_map_pending', {'operation': 'load_map'}), ('_keyboard_pending', True)):
            with self.subTest(field=field):
                spatial._preparation = {'owner': 'boot_remote_ready', 'delivery_uncertain': True}
                original = getattr(spatial, field)
                setattr(spatial, field, value)
                self.assertTrue(self.remote._unresolved_blocks_boot())
                setattr(spatial, field, original)
        spatial._preparation = {'owner': 'mode_transition', 'delivery_uncertain': True}
        self.assertTrue(self.remote._unresolved_blocks_boot())

    def test_consumed_boot_permit_does_not_replay_to_clear_preparation(self):
        self.bundle.spatial.store.claim_boot_remote(self.boot['boot_id'])
        self.bundle.spatial._preparation = {'owner': 'boot_remote_ready', 'delivery_uncertain': True}
        self.remote.attempt()
        self.assertEqual(self.remote.info()['reason'], 'boot_permit_already_consumed')
        self.assertFalse(self.client.calls)
        self.assertFalse(self.ros.sent_services)

    def test_transient_chassis_read_failure_retries_before_control_writes(self):
        original = self.client.observe
        calls = []
        def observe(**kwargs):
            calls.append(kwargs)
            if len(calls) == 1:
                self.assertFalse(self.ros.sent_services)
                self.assertFalse(self.client.calls)
                raise self.read_unavailable(('agvState', 'state'), 'connection')
            return original(**kwargs)
        with patch.object(self.client, 'observe', side_effect=observe), \
                patch.object(self.remote.closed, 'wait', return_value=False):
            self.remote.attempt()
        self.assertEqual(self.remote.info()['state'], 'ready')
        self.assertEqual(len(calls), 2)
        self.assertEqual([c[0] for c in self.client.calls], ['soft_stop', 'remote_ready'])

    def test_operator_stop_during_read_retry_prevents_enable(self):
        def interrupted_wait(_):
            self.remote.cancel('software_pause_requested')
        with patch.object(self.client, 'observe', side_effect=self.read_unavailable(('state',), 'connection')), \
                patch.object(self.remote.closed, 'wait', side_effect=interrupted_wait):
            self.remote.attempt()
        self.assertFalse(self.ros.sent_services)
        self.assertFalse(self.client.calls)
        self.assertNotEqual(self.remote.info()['state'], 'ready')

    def test_web_connection_failure_can_use_readonly_ros_preflight(self):
        observation = self.client.observe()
        with patch.object(self.client, 'observe', side_effect=self.read_unavailable(('state',), 'connection')), \
                patch.object(self.client, 'observe_remote_chassis', return_value=observation, create=True) as fallback:
            self.remote.attempt()
        fallback.assert_called_once()
        self.assertEqual(self.remote.info()['state'], 'ready')

    def test_ros_fallback_failure_never_enables(self):
        with patch.object(self.client, 'observe', side_effect=self.read_unavailable(('state',), 'connection')), \
                patch.object(self.client, 'observe_remote_chassis',
                             side_effect=RuntimeError('boot_remote_requires_healthy_idle_auto_chassis'), create=True):
            self.remote.attempt()
        self.assertEqual(self.remote.info()['state'], 'error')
        self.assertFalse(self.ros.sent_services)
        self.assertFalse(self.client.calls)

    def test_web_and_ssh_readiness_delays_retry_without_replaying_control(self):
        observation = self.client.observe()
        transport_error = self.remote.attempt.__globals__['ProvisionError']('ssh_operation_timeout')
        with patch.object(self.client, 'observe', side_effect=self.read_unavailable(('state',), 'connection')), \
                patch.object(self.client, 'observe_remote_chassis',
                             side_effect=[transport_error, observation], create=True) as fallback, \
                patch.object(self.remote.closed, 'wait', return_value=False):
            self.remote.attempt()
        self.assertEqual(fallback.call_count, 2)
        self.assertEqual(self.remote.info()['state'], 'ready')
        self.assertEqual([c[0] for c in self.client.calls], ['soft_stop', 'remote_ready'])

    def test_chassis_read_retry_is_bounded_and_sends_no_control(self):
        self.remote.CHASSIS_READ_WAIT_S = 0.
        with patch.object(self.client, 'observe', side_effect=self.read_unavailable(('state',), 'connection')):
            self.remote.attempt()
        self.assertEqual(self.remote.info()['state'], 'error')
        self.assertFalse(self.ros.sent_services)
        self.assertFalse(self.client.calls)

    def test_container_restart_and_repeated_calls_never_replay_consumed_permit(self):
        self.remote.attempt()
        before = list(self.ros.sent_services)
        second = BootRemote(self.bundle, True)
        second.attempt()
        self.remote.attempt()
        self.assertEqual(self.ros.sent_services, before)
        self.assertEqual(second.info()['reason'], 'boot_permit_already_consumed')
        other = SpatialStore(self.temp.name+'/db')
        try:
            self.assertFalse(other.claim_boot_remote(self.boot['boot_id']))
        finally:
            other.close()

    def test_restart_before_controller_feedback_cannot_enroll_again(self):
        with patch('boot_remote.Path.read_text', return_value='4b3729c5-d872-4b89-9ae6-46c9db12b408'):
            first = BootRemote(self.bundle, True)
            second = BootRemote(self.bundle, True)
        self.assertTrue(first.enrolled)
        self.assertFalse(second.enrolled)
        second.start()
        self.assertIsNone(second.thread)
        self.assertEqual(second.info()['reason'], 'driver_already_started_this_host_boot')

    def test_missing_host_boot_identity_disables_automatic_handoff(self):
        with patch('boot_remote.Path.read_text', side_effect=OSError('not available')):
            remote = BootRemote(self.bundle, True)
        remote.start()
        self.assertFalse(remote.enrolled)
        self.assertIsNone(remote.thread)

    def test_bridge_reconnect_while_waiting_never_enables_later(self):
        self.feedback(state='initializing', boot_pause_confirmed=False)
        self.assertFalse(self.remote.attempt())
        self.ros.connection = (True, 2)
        self.remote.attempt()
        self.assertEqual(self.remote.info()['reason'], 'control_connection_changed_no_automatic_retry')
        self.assertEqual(self.ros.sent_services, [])

    def test_internal_cancel_records_which_action_superseded_boot_owner(self):
        with self.bundle.tracker.lock:
            token = self.bundle._new_transition('boot_remote_ready')
            self.remote.token = token
        self.remote.cancel('motion_requested')
        self.assertTrue(token['cancelled'].is_set())
        self.assertEqual(token.get('cancel_reason'), 'motion_requested')

    def test_lifecycle_starts_preserve_ready_g12_and_servo_attaches_paused(self):
        self.remote.attempt()
        before = list(self.client.calls), list(self.ros.sent_services)
        for name in ('base_drive', 'controlled_spatial'):
            result = self.bundle.dispatch(name, {'action': 'start'})
            self.assertEqual(result['state'], 'ready', result)
            self.assertTrue(result['preparation_deferred'])
        with patch.dict(sys.modules, {'std_msgs.msg': fixtures.std}):
            result = self.bundle.dispatch('base_servo', {'action': 'start', 'input_topic': '/actucore/navi/cmd'})
        self.assertEqual(result['state'], 'ready', result)
        self.assertTrue(self.bundle.base_servo._paused)
        self.assertEqual((self.client.calls, self.ros.sent_services), before)

    def test_cancel_before_boot_feedback_is_persisted_when_boot_arrives(self):
        self.remote.cancel('stop_before_boot_feedback')
        self.remote.attempt()
        self.assertEqual(self.ros.sent_services, [])
        second = BootRemote(self.bundle, True)
        second.attempt()
        self.assertEqual(second.info()['reason'], 'boot_permit_already_consumed')

    def test_missing_old_external_failed_or_expired_permits_never_enable(self):
        for values in ({'boot_id': None}, {'launch_ownership': 'external'},
                       {'state': 'failed'}, {'ready_age_s': 61.}, {'ready_age_s': float('nan')}):
            with self.subTest(values=values):
                old = copy.deepcopy(self.boot)
                self.feedback(**values)
                self.remote.attempt()
                self.boot = old
        self.assertEqual(self.ros.sent_services, [])
        self.assertEqual(self.client.calls, [])

    def test_factory_mapping_manual_or_moving_state_has_no_control_side_effect(self):
        for field, value in (('isMapping', True), ('runningMode', 'MANUAL'), ('driving', True)):
            with self.subTest(field=field), tempfile.TemporaryDirectory() as folder:
                previous = self.bundle.spatial.store
                self.bundle.spatial.store = SpatialStore(folder+'/db')
                feedback = copy.deepcopy(self.client.feedback)
                try:
                    feedback['state' if field == 'driving' else 'agvState'][field] = value
                    with patch.object(self.client, 'observe', return_value=feedback):
                        BootRemote(self.bundle, True).attempt()
                    self.assertEqual(self.ros.sent_services, [])
                    self.assertEqual(self.client.calls, [])
                    self.assertIsNone(self.bundle._transition)
                finally:
                    self.bundle.spatial.store.close()
                    self.bundle.spatial.store = previous

    def test_stale_or_non_neutral_g12_skips_without_any_native_writes(self):
        self.feedback(g12_neutral=False)
        self.remote.attempt()
        self.assertEqual(self.client.calls, [])
        self.assertEqual(self.ros.sent_services, [])
        self.assertIsNone(self.bundle._transition)

    def test_all_readiness_dependencies_can_arrive_in_sequence_before_single_handoff(self):
        # Model the real boot ordering, rather than a fixture with everything
        # already ready: boot -> enable probe -> identity -> G12 -> fresh boot.
        for waiting in ('enable', 'identity', 'g12', 'boot_freshness'):
            with self.subTest(waiting=waiting):
                self.feedback(g12_owner=None if waiting == 'g12' else '/actual_sdk_converter')
                if waiting == 'boot_freshness':
                    self.bundle.state._controller_boot_at = time.monotonic()-2.
                target = self.bundle.state if waiting == 'enable' else self.bundle.sensors
                method = 'confirmed_enable' if waiting == 'enable' else 'require_profile'
                if waiting in ('enable', 'identity'):
                    with patch.object(target, method, side_effect=RuntimeError('not ready')):
                        self.assertFalse(self.remote.attempt())
                else:
                    self.assertFalse(self.remote.attempt())
                self.assertIsNone(self.bundle.spatial.store.state('boot_remote:' + self.boot['boot_id']))
                self.assertFalse(self.ros.sent_services)
                self.assertFalse(self.client.calls)
        self.feedback(g12_owner='/actual_sdk_converter', g12_neutral=True)
        self.assertTrue(self.remote.attempt())
        self.assertEqual(self.remote.info()['state'], 'ready')
        self.assertEqual([c[0] for c in self.client.calls], ['soft_stop', 'remote_ready'])

    def test_prewrite_probe_can_expire_during_bridge_handshake_then_recover(self):
        pending = [False]
        original = self.bundle.sensors.require_profile
        def profile():
            if pending[0]:raise RuntimeError('identity refresh in progress')
            return original()
        def ensure():pending[0] = True
        with patch.object(self.bundle.sensors, 'require_profile', side_effect=profile), \
                patch.object(self.bundle.upper_bridge, 'ensure', side_effect=ensure), \
                patch.object(self.remote.closed, 'wait', side_effect=lambda _: pending.__setitem__(0, False)):
            self.remote.attempt()
        self.assertEqual(self.remote.info()['state'], 'ready')

    def test_frozen_boot_age_cannot_extend_monotonic_wait_window(self):
        self.feedback(g12_neutral=False)
        self.assertFalse(self.remote.attempt())
        self.remote.deadline = time.monotonic()-1.
        self.assertTrue(self.remote.attempt())
        self.assertEqual(self.remote.info()['state'], 'skipped')
        self.assertFalse(self.ros.sent_services)

    def test_stop_after_bridge_setup_never_reaches_first_control_write(self):
        with patch.object(self.bundle.upper_bridge, 'ensure',
                          side_effect=lambda: self.remote.cancel('operator_stop')):
            self.remote.attempt()
        self.assertFalse(self.client.calls)
        self.assertFalse(self.ros.sent_services)

    def test_final_bridge_confirmation_failure_repauses_and_is_not_replayed(self):
        with patch.object(self.bundle.upper_bridge, 'wait_remote_ready',
                          side_effect=RuntimeError('upper_bridge_remote_ready_unconfirmed')):
            self.remote.attempt()
        result = self.remote.info()
        self.assertEqual(result['state'], 'error')
        self.assertEqual(result['stage'], 'confirm_remote_input_and_velocity_bridge')
        self.assertTrue(result['control_writes_attempted'])
        self.assertIs(self.ros.latched['/enable_control_state'], False)
        before = list(self.ros.sent_services)
        self.remote.attempt()
        self.assertEqual(self.ros.sent_services, before)

    def test_health_rejection_is_terminal_and_not_a_transport_retry(self):
        with patch.object(self.client, 'observe', side_effect=self.read_unavailable(('state',), 'connection')), \
                patch.object(self.client, 'observe_remote_chassis',
                    side_effect=RuntimeError('boot_remote_requires_healthy_idle_auto_chassis'), create=True) as fallback:
            self.remote.attempt()
        fallback.assert_called_once()
        self.assertFalse(self.ros.sent_services)

    def test_active_mapping_navigation_or_any_joint_reservation_blocks_boot_handoff(self):
        for kind in ('mapping', 'navigation', 'arm'):
            with self.subTest(kind=kind), tempfile.TemporaryDirectory() as folder:
                store = self.bundle.spatial.store
                self.bundle.spatial.store = SpatialStore(folder+'/db')
                try:
                    if kind == 'mapping':
                        self.bundle.spatial.store.state('mapping', {'phase': 'mapping'})
                    elif kind == 'navigation':
                        self.bundle.spatial._task = {'task_id': 'existing'}
                        self.bundle.tracker.begin('base', 'controlled_spatial', notify=False)
                    else:
                        self.bundle.tracker.begin('arms', 'arm', notify=False)
                    BootRemote(self.bundle, True).attempt()
                    self.assertEqual(self.ros.sent_services, [])
                    self.assertEqual(self.client.calls, [])
                finally:
                    self.bundle.spatial._task = None
                    self.bundle.tracker.cancel_all('test_end')
                    self.bundle.spatial.store.close()
                    self.bundle.spatial.store = store

    def test_lifecycle_starts_do_not_compete_with_or_cancel_first_boot_handoff(self):
        for name in ('base_drive', 'base_servo', 'controlled_spatial', 'head', 'arm', 'leg'):
            with self.subTest(name=name):
                self.remote.cancelled = False
                with patch.object(self.bundle.spatial, 'start_chassis', return_value={'state': 'ready'}):
                    self.bundle.dispatch(name, {'action': 'start'})
                self.assertFalse(self.remote.cancelled)

    def test_base_card_start_during_boot_waiting_only_reports_deferred_preparation(self):
        for name in ('base_drive', 'controlled_spatial'):
            result = self.bundle.dispatch(name, {'action': 'start'})
            self.assertEqual(result['state'], 'ready')
            self.assertTrue(result['preparation_deferred'])
        self.assertEqual(self.client.calls, [])
        self.assertEqual(self.ros.sent_services, [])

    def test_mode_change_or_neutral_loss_after_hold_repauses_without_release(self):
        def lose_neutral(*args, **kwargs):
            self.feedback(g12_neutral=False)
            return {'success': True, 'stationary': True, 'software_estop': True}
        with patch.object(self.client, 'native', side_effect=lose_neutral):
            self.remote.attempt()
        self.assertEqual(self.remote.info()['state'], 'error')
        self.assertFalse(any(s[0] == '/enable_control' and s[2]['data'] is True for s in self.ros.sent_services))
        self.assertTrue(self.bundle.state.motion_blocked)

    def test_stop_supersedes_inflight_handoff_before_enable(self):
        entered, release = threading.Event(), threading.Event()
        original = self.client.native
        def hold(operation, **kwargs):
            if operation == 'soft_stop' and not entered.is_set():
                entered.set()
                release.wait(2)
            return original(operation, **kwargs)
        with patch.object(self.client, 'native', side_effect=hold):
            worker = threading.Thread(target=self.remote.attempt)
            worker.start()
            self.assertTrue(entered.wait(1))
            stopped = threading.Thread(target=lambda: self.bundle.pause('operator_stop'))
            stopped.start()
            self.assertTrue(fixtures.wait_until(lambda: self.remote.cancelled))
            release.set()
            worker.join(3)
            stopped.join(3)
        self.assertFalse(worker.is_alive())
        self.assertFalse(stopped.is_alive())
        self.assertFalse(any(s[0] == '/enable_control' and s[2]['data'] is True for s in self.ros.sent_services))

    def test_servo_start_during_boot_preparation_only_attaches_paused(self):
        token, _, _ = self.bundle._begin_control('boot_remote_ready')
        self.remote.token = token
        self.remote.status = {'state': 'preparing'}
        try:
            with patch.dict(sys.modules, {'std_msgs.msg': fixtures.std}):
                result = self.bundle.dispatch('base_servo', {'action': 'start', 'input_topic': '/actucore/navi/cmd'})
            self.assertEqual(result['state'], 'ready', result)
            self.assertTrue(self.bundle.base_servo._paused)
            self.assertFalse(self.remote.cancelled)
            self.assertIs(self.bundle._transition, token)
            self.assertEqual(self.client.calls, [])
            self.assertEqual(self.ros.sent_services, [])
        finally:
            self.bundle._end_control(token)
            self.remote.token = None

    def test_mapping_request_cancels_boot_and_cannot_issue_map_or_mode_commands(self):
        entered, release = threading.Event(), threading.Event()
        original = self.client.native
        def hold(operation, **kwargs):
            if operation == 'soft_stop' and not entered.is_set():
                entered.set()
                release.wait(2)
            return original(operation, **kwargs)
        with patch.object(self.client, 'native', side_effect=hold):
            worker = threading.Thread(target=self.remote.attempt)
            worker.start()
            self.assertTrue(entered.wait(1))
            try:
                result = self.bundle.dispatch('controlled_spatial', {'action': 'start_mapping', 'map_name': 'new'})
                self.assertEqual(result['state'], 'error', result)
                self.assertTrue(self.remote.cancelled)
                self.assertEqual(self.client.commands, [])
            finally:
                release.set()
                worker.join(3)
        self.assertFalse(worker.is_alive())
        self.assertFalse(any(s[0] == '/enable_control' and s[2]['data'] is True for s in self.ros.sent_services))

    def test_final_release_failure_repauses_and_has_no_automatic_retry(self):
        original = self.client.native
        def fail(operation, **kwargs):
            if operation == 'remote_ready':
                raise RuntimeError('local_chassis_guard_failed')
            return original(operation, **kwargs)
        with patch.object(self.client, 'native', side_effect=fail):
            self.remote.attempt()
        self.assertEqual(self.remote.info()['state'], 'error')
        self.assertIs(self.ros.latched.get('/enable_control_state'), False)
        count = len(self.ros.sent_services)
        BootRemote(self.bundle, True).attempt()
        self.assertEqual(len(self.ros.sent_services), count)


class HandoffFailureMatrixTests(fixtures.unittest.TestCase):
    def test_each_control_write_failure_is_terminal_and_never_replayed(self):
        stages = (
            ('/enable_vel_control', False, 'disable_upper_velocity'),
            ('/enable_control', True, 'enable_initialized_controller'),
            ('/enable_vel_control', True, 'enable_upper_velocity'),
        )
        for service, value, stage in stages:
            with self.subTest(stage=stage):
                case = BootRemoteTests()
                case.setUp()
                try:
                    original = case.bundle.confirm_control
                    failed = [False]
                    def confirm(token, name, kind, args, *rest):
                        if name == service and args.get('data') is value and not failed[0]:
                            failed[0] = True
                            raise TimeoutError('accepted_but_feedback_unconfirmed')
                        return original(token, name, kind, args, *rest)
                    with patch.object(case.bundle, 'confirm_control', side_effect=confirm):
                        case.remote.attempt()
                    result = case.remote.info()
                    self.assertEqual(result['state'], 'error')
                    self.assertEqual(result['stage'], stage)
                    self.assertTrue(result['control_writes_attempted'])
                    self.assertIs(case.ros.latched['/enable_control_state'], False)
                    before = list(case.ros.sent_services), list(case.client.calls)
                    case.remote.attempt()
                    self.assertEqual((case.ros.sent_services, case.client.calls), before)
                finally:
                    try:
                        case.tearDown()
                    finally:
                        case.doCleanups()


class G12GuardTests(fixtures.unittest.TestCase):
    def message(self, owner='/sdk', axes=None, buttons=None, latching='0'):
        return types.SimpleNamespace(axes=axes if axes is not None else [0., 0., 1., 0., 0., 1., 0., 0.],
            buttons=buttons if buttons is not None else [0]*11,
            _connection_header={'callerid': owner, 'latching': latching})

    def test_both_guards_use_vendor_stick_mapping_and_reject_held_buttons(self):
        for check in (native.remote_joy_neutral, controller.g12_neutral):
            self.assertTrue(check(self.message(), '/sdk'))
            for axis in (0, 1, 3, 4, 6, 7):
                axes = list(self.message().axes)
                axes[axis] = .04
                self.assertFalse(check(self.message(axes=axes), '/sdk'))
            for button in range(11):
                buttons = [0]*11
                buttons[button] = 1
                self.assertFalse(check(self.message(buttons=buttons), '/sdk'))
            for message in (self.message(owner='/other'), self.message(latching='1'),
                            self.message(axes=[0]*7), self.message(buttons=[0]*8),
                            self.message(axes=[float('nan')]*8)):
                self.assertFalse(check(message, '/sdk'))

    def run_guard(self, repeats=True, output=.0, interruption=None, cross_master=False):
        clock, callbacks, closed = [10.], {}, []
        def subscribe(topic, _, callback, **kwargs):
            callbacks[topic] = callback
            return types.SimpleNamespace(unregister=lambda: closed.append(topic))
        def emit():
            callbacks['/joy'](self.message())
            callbacks['/move_base/base_cmd_vel'](types.SimpleNamespace(
                linear=types.SimpleNamespace(x=output, y=0., z=0.),
                angular=types.SimpleNamespace(x=0., y=0., z=0.),
                _connection_header={'callerid': '/nodelet_manager', 'latching': '1'}))
        def sleep(_):
            clock[0] += .05
            if repeats or len(closed) == 0 and clock[0] < 10.1:
                emit()
        upper_subscriptions = []
        def upper_subscribe(master, topic, kind, owner, callback):
            self.assertEqual(master, 'http://upper:11311')
            self.assertEqual(owner, '/sdk' if topic == '/joy' else '/nodelet_manager')
            subscription = subscribe(topic, kind, callback)
            subscription.failed = threading.Event()
            upper_subscriptions.append(subscription)
            return subscription
        rospy = types.SimpleNamespace(Subscriber=subscribe if not cross_master else None)
        master = 'http://upper:11311' if cross_master else None
        with patch.dict(sys.modules, {'sensor_msgs.msg': types.SimpleNamespace(Joy=object),
                                     'geometry_msgs.msg': types.SimpleNamespace(Twist=object),
                                     'std_msgs.msg': types.SimpleNamespace(Bool=object)}), \
                patch.object(native, 'UpperTopicObservation', side_effect=upper_subscribe), \
                patch.object(native.time, 'monotonic', side_effect=lambda: clock[0]), \
                patch.object(native.time, 'sleep', side_effect=sleep):
            if not repeats or output:
                with self.assertRaisesRegex(RuntimeError, 'neutral_or_zero_output_unconfirmed'):
                    native.remote_idle_guard(rospy, '/sdk', master)
                self.assertEqual(len(closed), 2)
                return
            check, close = native.remote_idle_guard(rospy, '/sdk', master)
            check()
            if cross_master:
                upper_subscriptions[-1].failed.set()
                with self.assertRaises(RuntimeError):
                    check()
                upper_subscriptions[-1].failed.clear()
            if interruption:
                if interruption == 'motion':
                    output = .01
                    emit()
                    with self.assertRaises(RuntimeError):
                        check()
                    output = 0.
                # A previous zero period or the last nonzero timestamp must
                # not qualify three new callbacks as 0.3s of quiet output.
                clock[0] += .4
                for _ in range(3):
                    clock[0] += .01
                    emit()
                with self.assertRaisesRegex(RuntimeError, 'neutral_or_zero_output_unconfirmed'):
                    check()
                for _ in range(7):
                    clock[0] += .05
                    emit()
                check()
            callbacks['/joy'](self.message(owner='/wrong'))
            with self.assertRaises(RuntimeError):
                check()
            emit()
            clock[0] += .31
            with self.assertRaises(RuntimeError):
                check()
            close()
            self.assertEqual(len(closed), 2)

    def test_disabled_upper_accepts_one_zero_but_live_enable_nonzero_or_disconnect_revokes_it(self):
        clock, callbacks, subscriptions = [10.], {}, []
        def subscribe(master, topic, kind, owner, callback):
            self.assertEqual(owner, '/nodelet_manager')
            callbacks[topic] = callback
            subscription = types.SimpleNamespace(failed=threading.Event(), unregister=lambda:None)
            subscriptions.append(subscription)
            return subscription
        def zero(value=0.):
            callbacks['/move_base/base_cmd_vel'](types.SimpleNamespace(
                linear=types.SimpleNamespace(x=value,y=0.,z=0.),
                angular=types.SimpleNamespace(x=0.,y=0.,z=0.),
                _connection_header={'callerid':'/nodelet_manager','latching':'1'}))
        def enable(value, owner='/nodelet_manager'):
            callbacks['/enable_vel_control_state'](types.SimpleNamespace(data=value,
                _connection_header={'callerid':owner,'latching':'1'}))
        def sleep(_):
            if clock[0] == 10.:
                zero(); enable(False)
            clock[0] += .05
        with patch.dict(sys.modules, {'sensor_msgs.msg':types.SimpleNamespace(Joy=object),
                'geometry_msgs.msg':types.SimpleNamespace(Twist=object),
                'std_msgs.msg':types.SimpleNamespace(Bool=object)}), \
                patch.object(native,'UpperTopicObservation',side_effect=subscribe), \
                patch.object(native.time,'monotonic',side_effect=lambda:clock[0]), \
                patch.object(native.time,'sleep',side_effect=sleep):
            check, close = native.remote_idle_guard(object(), None, 'http://upper:11311',
                require_joy=False, allow_disabled_output=True)
            clock[0] += 3.
            check()  # Disabled output is latched, not a heartbeat.
            for cause in ('enabled','wrong_owner','nonzero','disconnect'):
                with self.subTest(cause=cause):
                    if cause == 'enabled':enable(True)
                    elif cause == 'wrong_owner':enable(False,'/wrong')
                    elif cause == 'nonzero':zero(.1)
                    else:subscriptions[0].failed.set()
                    with self.assertRaisesRegex(RuntimeError,'zero_output_unconfirmed'):check()
                    subscriptions[0].failed.clear()
                    enable(False);zero();clock[0]+=.31
                    check()
            close()

    def test_disabled_output_with_required_joy_still_requires_fresh_neutral(self):
        clock, callbacks = [10.], {}
        def subscribe(topic, kind, callback, **kwargs):
            callbacks[topic] = callback
            return types.SimpleNamespace(unregister=lambda: None)
        def sleep(_):
            if clock[0] == 10.:
                callbacks['/move_base/base_cmd_vel'](types.SimpleNamespace(
                    linear=types.SimpleNamespace(x=0., y=0., z=0.),
                    angular=types.SimpleNamespace(x=0., y=0., z=0.),
                    _connection_header={'callerid': '/nodelet_manager'}))
                callbacks['/enable_vel_control_state'](types.SimpleNamespace(data=False,
                    _connection_header={'callerid': '/nodelet_manager'}))
            callbacks['/joy'](self.message(owner='/sdk'))
            clock[0] += .05
        ros = types.SimpleNamespace(Subscriber=subscribe)
        with patch.dict(sys.modules, {'sensor_msgs.msg': types.SimpleNamespace(Joy=object),
                                     'geometry_msgs.msg': types.SimpleNamespace(Twist=object),
                                     'std_msgs.msg': types.SimpleNamespace(Bool=object)}), \
                patch.object(native.time, 'monotonic', side_effect=lambda: clock[0]), \
                patch.object(native.time, 'sleep', side_effect=sleep):
            check, close = native.remote_idle_guard(ros, '/sdk', require_joy=True, allow_disabled_output=True)
            check()
            clock[0] += .31
            with self.assertRaisesRegex(RuntimeError, 'neutral_or_zero_output_unconfirmed'):
                check()
            callbacks['/joy'](self.message(owner='/sdk'))
            check()
            callbacks['/joy'](self.message(owner='/wrong'))
            with self.assertRaises(RuntimeError):
                check()
            close()

    def test_missing_disable_feedback_cannot_accept_a_single_zero(self):
        clock, callbacks = [10.], {}
        def subscribe(topic, kind, callback, **kwargs):
            callbacks[topic]=callback
            return types.SimpleNamespace(unregister=lambda:None)
        def sleep(_):
            if clock[0] == 10.:
                callbacks['/move_base/base_cmd_vel'](types.SimpleNamespace(
                    linear=types.SimpleNamespace(x=0.,y=0.,z=0.),
                    angular=types.SimpleNamespace(x=0.,y=0.,z=0.),
                    _connection_header={'callerid':'/nodelet_manager'}))
            clock[0]+=.05
        with patch.dict(sys.modules, {'sensor_msgs.msg':types.SimpleNamespace(Joy=object),
                'geometry_msgs.msg':types.SimpleNamespace(Twist=object),
                'std_msgs.msg':types.SimpleNamespace(Bool=object)}), \
                patch.object(native.time,'monotonic',side_effect=lambda:clock[0]), \
                patch.object(native.time,'sleep',side_effect=sleep):
            with self.assertRaisesRegex(RuntimeError,'zero_output_unconfirmed'):
                native.remote_idle_guard(types.SimpleNamespace(Subscriber=subscribe),None,
                    require_joy=False,allow_disabled_output=True)

    def test_final_guard_requires_continuous_zero_output_and_neutral_input(self):
        self.run_guard()

    def test_a_single_latched_zero_is_insufficient(self):
        self.run_guard(repeats=False)

    def test_nonzero_upper_output_is_never_released(self):
        self.run_guard(output=.01)

    def test_nonzero_then_rapid_zeros_require_a_new_continuous_quiet_period(self):
        self.run_guard(interruption='motion')

    def test_stale_zero_stream_cannot_reuse_its_previous_quiet_period(self):
        self.run_guard(interruption='gap')

    def test_cross_master_guard_retains_quiet_window_and_fails_on_stream_loss(self):
        self.run_guard(interruption='motion', cross_master=True)

    def test_g12_owner_is_verified_against_local_sdk_process_not_node_name(self):
        master = types.SimpleNamespace(lookupNode=lambda *a: (1, '', 'http://localhost:1'))
        proxy = types.SimpleNamespace(getPid=lambda *a: (1, '', 123))
        expected = '/sdk/src/humanoid-control/h12pro_controller_node/src/h12pro_node/h12ChannelToJoymsg.py'
        with patch.object(controller.xmlrpc.client, 'ServerProxy') as factory, \
                patch.object(controller.Path, 'read_bytes', return_value=('python3\0'+expected+'\0').encode()):
            factory.return_value.__enter__.return_value = proxy
            self.assertEqual(controller.g12_owner([[('/joy', ['/arbitrary_node_name'])], [], []], master, '/sdk'),
                             '/arbitrary_node_name')
            self.assertIsNone(controller.g12_owner([[('/joy', ['/a', '/b'])], [], []], master, '/sdk'))
        with patch.object(controller.xmlrpc.client, 'ServerProxy') as factory, \
                patch.object(controller.Path, 'read_bytes', return_value=b'python3\0/tmp/fake_h12.py\0'):
            factory.return_value.__enter__.return_value = proxy
            self.assertIsNone(controller.g12_owner([[('/joy', ['/sdk'])], [], []], master, '/sdk'))

    def test_catkin_g12_relay_requires_exact_template_and_allowlisted_source(self):
        master = types.SimpleNamespace(lookupNode=lambda *a: (1, '', 'http://localhost:1'))
        proxy = types.SimpleNamespace(getPid=lambda *a: (1, '', 123))
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            source = root/'src/humanoid-control/h12pro_controller_node/src/h12pro_node/ocs2_h12pro_node.py'
            relay = root/'devel/.private/h12pro_controller_node/lib/h12pro_controller_node/ocs2_h12pro_node.py'
            relay.parent.mkdir(parents=True)
            template = """python_script = TARGET
with open(python_script, 'r') as fh:
    context = {'__builtins__': __builtins__, '__doc__': None, '__file__': python_script,
               '__name__': __name__, '__package__': None}
    exec(compile(fh.read(), python_script, 'exec'), context)
"""
            for target, suffix, accepted in ((source, '', True),
                    (Path('/tmp/untrusted.py'), '', False), (source, '\nprint(123)', False)):
                relay.write_text(template.replace('TARGET', repr(str(target))) + suffix)
                with patch.object(controller.xmlrpc.client, 'ServerProxy') as factory, \
                        patch.object(controller.Path, 'read_bytes', return_value=('python3\0'+str(relay)+'\0').encode()):
                    factory.return_value.__enter__.return_value = proxy
                    actual = controller.g12_owner([[('/joy', ['/joy_node'])], [], []], master, directory)
                    self.assertEqual(actual, '/joy_node' if accepted else None)

    def test_controller_exit_is_persisted_as_terminal_failure_before_ros_publish(self):
        sequence = controller.BootSequence(63, lambda action: None)
        with tempfile.TemporaryDirectory() as directory, \
                patch.object(controller, 'STATUS_PATH', Path(directory)/'controller/status.json'):
            status = controller.record_controller_exit(sequence, 17)
            saved = json.loads(controller.STATUS_PATH.read_text())
        self.assertEqual(status['state'], 'failed')
        self.assertEqual(status['error'], 'controller_process_exited')
        self.assertEqual(status['controller_exit_code'], 17)
        self.assertEqual(saved, status)


if __name__ == '__main__':
    fixtures.unittest.main()
