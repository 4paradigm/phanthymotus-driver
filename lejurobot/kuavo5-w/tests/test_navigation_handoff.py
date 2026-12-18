"""Factory tracker/mux feedback gates; no hardware or ROS installation needed."""
import importlib.util
import itertools
from pathlib import Path
import sys
import types
import unittest
from unittest.mock import Mock, patch


def helper():
    spec = importlib.util.spec_from_file_location(
        'navigation_handoff_test', Path(__file__).resolve().parents[1] / 'host/navigation_rpc.py')
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


class TrackerFeedbackTests(unittest.TestCase):
    def setUp(self):
        self.module = helper()
        self.motion, self.speed, self.empty = 8, 0., False
        self.stamp = 101.
        self.connection = {'callerid': '/lqr_path_track', 'latching': '0'}
        self.owner, self.md5 = ['/lqr_path_track'], 'tracker-abi'
        self.response = types.SimpleNamespace(request_id=5, num_edge_remain=1, success=True)
        self.command = Mock(return_value=self.response)
        service = types.SimpleNamespace(_type='jaten_msgs/PathTrackRequestService', _md5sum='tracker-abi')
        def message():
            return types.SimpleNamespace(header=types.SimpleNamespace(), op=types.SimpleNamespace())
        def sample(topic, cls, timeout):
            if topic.endswith('/motion_state'):
                return types.SimpleNamespace(header=types.SimpleNamespace(
                    stamp=types.SimpleNamespace(to_sec=lambda: self.stamp)), motion_type=self.motion,
                    _connection_header=self.connection)
            vector = types.SimpleNamespace(x=self.speed, y=0., z=0.)
            return types.SimpleNamespace(linear=vector, angular=vector, _connection_header=self.connection)
        self.ros = types.SimpleNamespace(Time=types.SimpleNamespace(now=lambda: None),
            ServiceProxy=lambda *a: self.command, wait_for_message=sample)
        modules = {
            'rosgraph': types.SimpleNamespace(Master=lambda *a: types.SimpleNamespace(
                getSystemState=lambda: [[], [], [('/path_track_request_service', self.owner)]],
                lookupService=lambda n: n)),
            'rosservice': types.SimpleNamespace(get_service_headers=lambda *a: {
                'type': service._type, 'md5sum': self.md5}),
            'jaten_msgs.srv': types.SimpleNamespace(PathTrackRequestService=service),
            'jaten_msgs.msg': types.SimpleNamespace(PathTrackRequest=message, TrackEdge=types.SimpleNamespace,
                                                  MotionState=object),
            'geometry_msgs.msg': types.SimpleNamespace(Twist=object)}
        modules['nav_msgs.msg'] = types.SimpleNamespace(Odometry=object)
        p = patch.dict(sys.modules, modules)
        p.start(); self.addCleanup(p.stop)
        for replacement in (
                patch.object(self.module, 'ensure_tracker_map_ready'),
                patch.object(self.module.os, 'urandom', return_value=b'\x00\x05'),
                patch.object(self.module.time, 'monotonic', side_effect=itertools.count(0., .1))):
            replacement.start(); self.addCleanup(replacement.stop)

    def test_pause_requires_quiet_tracker_and_uses_correlated_request(self):
        self.module.tracker_command(self.ros, 3)
        message = self.command.call_args.kwargs['request']
        self.assertEqual((message.request_id, message.op.operation), (5, 3))
        self.assertEqual(message.edge_num, 0)
        self.assertEqual(len(message.edge_to_add), 1)
        self.assertFalse(self.command.call_args.kwargs['next_area'])

    def test_tracker_helper_never_accepts_add_or_delete_operations(self):
        for operation in (1, 2):
            with self.assertRaises(ValueError):
                self.module.tracker_command(self.ros, operation)
        self.command.assert_not_called()

    def test_cancel_uses_cancel_opcode_and_verifies_this_requests_empty_queue(self):
        self.response.success=False  # Already empty is idempotent with proof.
        with patch.object(self.module,'confirm_tracker_cancel') as confirmed:
            self.module.tracker_command(self.ros,5)
        self.assertEqual(self.command.call_args.kwargs['request'].op.operation,5)
        confirmed.assert_called_once_with(self.ros,object,5)

    def test_busy_cancel_gets_settlement_window_before_recovery_error(self):
        self.response.success=False;self.response.response_code=100728837
        with patch.object(self.module,'confirm_tracker_cancel',side_effect=RuntimeError('native_tracker_cancel_unconfirmed')) as settle:
            with self.assertRaisesRegex(RuntimeError,'native_tracker_cancel_in_progress'):
                self.module.tracker_command(self.ros,5)
        settle.assert_called_once_with(self.ros,object,5)

    def test_empty_tracker_can_be_held_without_pause_acceptance(self):
        self.response.num_edge_remain = 0
        self.response.success = False
        self.motion = 2
        with patch.object(self.module, 'confirm_software_stop') as held, \
                patch.object(self.module, 'confirm_stationary') as stationary:
            self.module.tracker_command(self.ros, 3)
        held.assert_called_once_with(self.ros, True)
        stationary.assert_called_once()

    def test_empty_finished_tracker_does_not_wait_for_unpublished_idle_velocity(self):
        self.response.num_edge_remain = 0
        self.motion = 2
        original = self.ros.wait_for_message
        def receive(topic, *args, **kwargs):
            if not topic.endswith('/motion_state'):
                raise AssertionError('finished tracker has no idle velocity stream')
            return original(topic, *args, **kwargs)
        self.ros.wait_for_message = receive
        with patch.object(self.module, 'confirm_software_stop'), \
                patch.object(self.module, 'confirm_stationary'):
            self.module.tracker_command(self.ros, 3)

    def test_empty_finished_tracker_still_requires_software_stop_and_stationarity(self):
        self.response.num_edge_remain = 0
        self.motion = 2
        for helper in ('confirm_software_stop', 'confirm_stationary'):
            with self.subTest(helper=helper), patch.object(self.module, 'confirm_software_stop'), \
                    patch.object(self.module, 'confirm_stationary'):
                with patch.object(self.module, helper, side_effect=RuntimeError('unconfirmed')):
                    with self.assertRaisesRegex(RuntimeError, 'unconfirmed'):
                        self.module.tracker_command(self.ros, 3)

    def test_service_success_does_not_replace_motion_feedback(self):
        self.motion = 1
        with self.assertRaisesRegex(RuntimeError, 'pause_unconfirmed'):
            self.module.tracker_command(self.ros, 3)

    def test_paused_flag_does_not_replace_zero_velocity_feedback(self):
        self.speed = .0168
        with self.assertRaisesRegex(RuntimeError, 'pause_unconfirmed'):
            self.module.tracker_command(self.ros, 3)

    def test_vendor_event_stamp_does_not_reject_new_nonlatched_feedback(self):
        self.stamp = 99.
        self.module.tracker_command(self.ros, 3)

    def test_retained_or_wrong_publisher_feedback_is_rejected(self):
        for connection in ({'callerid': '/lqr_path_track', 'latching': '1'},
                           {'callerid': '/other', 'latching': '0'}, {}):
            self.connection = connection
            with self.assertRaisesRegex(RuntimeError, 'pause_unconfirmed'):
                self.module.tracker_command(self.ros, 3)

    def test_wrong_request_id_cannot_acknowledge_pause(self):
        self.response.request_id = 6
        with self.assertRaisesRegex(RuntimeError, 'request_unconfirmed'):
            self.module.tracker_command(self.ros, 3)

    def test_resume_requires_fresh_nonpaused_motion(self):
        with self.assertRaisesRegex(RuntimeError, 'resume_unconfirmed'):
            self.module.tracker_command(self.ros, 4)

    def test_resume_accepts_tracking_or_factory_obstacle_stop(self):
        for state in (1, 3):
            with self.subTest(state=state):
                self.motion = state
                self.module.tracker_command(self.ros, 4)

    def test_wrong_service_owner_or_abi_is_never_called(self):
        for owner, md5 in ((['/another_node'], 'tracker-abi'), (['/lqr_path_track'], 'wrong')):
            self.owner, self.md5 = owner, md5
            with self.assertRaisesRegex(RuntimeError, 'identity_mismatch'):
                self.module.tracker_command(self.ros, 3)
        self.command.assert_not_called()


class EmptyHeldTrackerTests(unittest.TestCase):
    def setUp(self):
        self.module = helper()
        connection = {'callerid': '/lqr_path_track', 'latching': '0'}
        self.path = types.SimpleNamespace(num_edge_remain=0, edges_remain=[],
                                          _connection_header=connection.copy())
        self.motion = types.SimpleNamespace(motion_type=2, _connection_header=connection.copy())
        self.ros = types.SimpleNamespace(wait_for_message=Mock(
            side_effect=lambda topic, *a, **kw: self.path if topic.endswith('path_track_state') else self.motion))
        p = patch.dict(sys.modules, {'jaten_msgs.msg': types.SimpleNamespace(
            PathTrackState=object, MotionState=object)})
        p.start(); self.addCleanup(p.stop)
        self.held = patch.object(self.module, 'confirm_software_stop').start()
        self.stationary = patch.object(self.module, 'confirm_stationary').start()
        self.addCleanup(patch.stopall)

    def check(self):
        self.module.confirm_empty_held_tracker(self.ros, object)

    def test_empty_finished_feedback_requires_hold_and_fresh_rest(self):
        self.check()
        self.assertEqual(self.held.call_count, 2)
        self.stationary.assert_called_once_with(self.ros, object)
        self.assertEqual(self.ros.wait_for_message.call_count, 4)

    def test_pending_edges_or_unfinished_motion_are_rejected(self):
        for field, value in (( 'num_edge_remain', 1), ('edges_remain', [object()])):
            with self.subTest(field=field):
                setattr(self.path, field, value)
                with self.assertRaisesRegex(RuntimeError, 'not_empty'):
                    self.check()
                setattr(self.path, field, 0 if field == 'num_edge_remain' else [])
        self.motion.motion_type = 1
        with self.assertRaisesRegex(RuntimeError, 'not_empty'):
            self.check()

    def test_retained_or_untrusted_samples_are_rejected(self):
        for message in (self.path, self.motion):
            for connection in ({'callerid': '/other', 'latching': '0'},
                               {'callerid': '/lqr_path_track', 'latching': '1'}, {}):
                original = message._connection_header
                message._connection_header = connection
                with self.assertRaisesRegex(RuntimeError, 'not_empty'):
                    self.check()
                message._connection_header = original

    def test_new_task_during_stationarity_check_is_rejected(self):
        self.stationary.side_effect = lambda *a: setattr(self.path, 'num_edge_remain', 1)
        with self.assertRaisesRegex(RuntimeError, 'not_empty'):
            self.check()

    def test_missing_feedback_hold_or_motion_failure_stays_blocked(self):
        for target in (self.held, self.stationary, self.ros.wait_for_message):
            original = target.side_effect
            target.side_effect = RuntimeError('unconfirmed')
            with self.assertRaisesRegex(RuntimeError, 'unconfirmed'):
                self.check()
            target.side_effect = original


class MuxAcknowledgementTests(unittest.TestCase):
    def run_switch(self, acknowledgement):
        module = helper()
        callbacks = []
        subscriber = Mock()
        publisher = Mock()
        publisher.get_num_connections.return_value = 1
        def subscribe(topic, cls, callback, **kwargs):
            callbacks.append(callback)
            # Even an already matching retained value must not satisfy the gate.
            callback(types.SimpleNamespace(data='nav_mpc_path_track'))
            return subscriber
        def publish(message):
            if acknowledgement is not None:
                callbacks[0](types.SimpleNamespace(data=acknowledgement))
        publisher.publish.side_effect = publish
        ros = types.SimpleNamespace(Subscriber=subscribe, Publisher=Mock(return_value=publisher))
        with patch.dict(sys.modules, {'std_msgs.msg': types.SimpleNamespace(String=types.SimpleNamespace)}), \
             patch.object(module.time, 'monotonic', side_effect=itertools.count(0., 4.)):
            if acknowledgement == 'nav_mpc_path_track':
                module.select_navigation_source(ros)
            else:
                with self.assertRaisesRegex(RuntimeError, 'handoff_unconfirmed'):
                    module.select_navigation_source(ros)
        self.assertFalse(ros.Publisher.call_args.kwargs['latch'])
        publisher.publish.assert_called_once()
        subscriber.unregister.assert_called_once()
        publisher.unregister.assert_called_once()

    def test_new_matching_acknowledgement_succeeds(self):
        self.run_switch('nav_mpc_path_track')

    def test_retained_value_alone_does_not_confirm_switch(self):
        self.run_switch(None)

    def test_competing_source_does_not_confirm_switch(self):
        self.run_switch('nav_mpc_move_base')


class ReplacementPathTests(unittest.TestCase):
    def run_path(self, x=1., frame='map', latched='0', expect_success=False,
                 initial_timeouts=0, always_timeout=False):
        module = helper()
        path = types.SimpleNamespace(
            _connection_header={'callerid': '/lqr_path_track', 'latching': latched},
            header=types.SimpleNamespace(frame_id=frame),
            poses=[types.SimpleNamespace(pose=types.SimpleNamespace(
                position=types.SimpleNamespace(x=x, y=2.)))])
        class ROSException(Exception):
            pass
        samples = itertools.chain([ROSException('no path yet')] * initial_timeouts,
                                  itertools.repeat(ROSException('no path') if always_timeout else path))
        ros = types.SimpleNamespace(wait_for_message=Mock(side_effect=samples), ROSException=ROSException)
        with patch.dict(sys.modules, {'nav_msgs.msg': types.SimpleNamespace(Path=object)}), \
             patch.object(module.time, 'monotonic', side_effect=itertools.count(0., .1)):
            if expect_success:
                module.confirm_tracker_target(ros, {'x': 1., 'y': 2.})
                self.assertGreaterEqual(ros.wait_for_message.call_count, 3)
            else:
                with self.assertRaisesRegex(RuntimeError, 'target_unconfirmed'):
                    module.confirm_tracker_target(ros, {'x': 1., 'y': 2.})

    def test_matching_live_path_is_confirmed_across_several_samples(self):
        self.run_path(expect_success=True)

    def test_first_sample_timeout_does_not_shorten_planning_window(self):
        self.run_path(initial_timeouts=2, expect_success=True)

    def test_missing_path_exhausts_bounded_window_without_releasing(self):
        self.run_path(always_timeout=True)

    def test_old_path_to_another_goal_is_not_released(self):
        self.run_path(x=3.)

    def test_local_frame_path_is_not_confused_with_map_coordinates(self):
        self.run_path(frame='odom')

    def test_retained_path_does_not_confirm_replacement(self):
        self.run_path(latched='1')


class StationaryGuardTests(unittest.TestCase):
    def setUp(self):
        self.module = helper()
        class ROSException(Exception):
            pass
        self.ros = types.SimpleNamespace(ROSException=ROSException, wait_for_message=Mock())

    @staticmethod
    def odometry(stamp):
        vector = types.SimpleNamespace(x=0., y=0., z=0.)
        return types.SimpleNamespace(
            header=types.SimpleNamespace(stamp=types.SimpleNamespace(to_sec=lambda: stamp)),
            twist=types.SimpleNamespace(twist=types.SimpleNamespace(linear=vector, angular=vector)))

    def test_guard_is_rechecked_after_blocking_odometry_read(self):
        self.ros.wait_for_message.return_value = self.odometry(100.1)
        guard = Mock(side_effect=[None, RuntimeError('joystick_changed')])
        with patch.object(self.module.time, 'time', return_value=100.), \
             self.assertRaisesRegex(RuntimeError, 'joystick_changed'):
            self.module.confirm_stationary(self.ros, object, guard=guard)
        self.assertEqual(guard.call_count, 2)
        self.assertEqual(self.ros.wait_for_message.call_args.kwargs['timeout'], .1)

    def test_missing_odometry_keeps_checking_guard(self):
        self.ros.wait_for_message.side_effect = self.ros.ROSException('missing')
        guard = Mock(side_effect=[None, RuntimeError('neutral_feedback_stale')])
        with self.assertRaisesRegex(RuntimeError, 'neutral_feedback_stale'):
            self.module.confirm_stationary(self.ros, object, guard=guard)
        self.assertEqual(guard.call_count, 2)
        self.assertEqual(self.ros.wait_for_message.call_args.kwargs['timeout'], .1)

    def test_unguarded_timeout_still_propagates(self):
        self.ros.wait_for_message.side_effect = self.ros.ROSException('missing')
        with self.assertRaises(self.ros.ROSException):
            self.module.confirm_stationary(self.ros, object)
        self.assertEqual(self.ros.wait_for_message.call_args.kwargs['timeout'], 1.)

    def test_guarded_success_requires_distinct_stationary_samples(self):
        self.ros.wait_for_message.side_effect = [self.odometry(100.1), self.odometry(100.5)]
        guard = Mock()
        with patch.object(self.module.time, 'time', side_effect=[100., 100.2, 100.5]):
            self.module.confirm_stationary(self.ros, object, guard=guard)
        self.assertEqual(guard.call_count, 4)
        self.assertEqual(self.ros.wait_for_message.call_count, 2)


class PointNavigationBindingTests(unittest.TestCase):
    def setUp(self):
        import xml.etree.ElementTree as ET
        self.module = helper()
        self.direct = '/path_sequence_executor/dispatch_direct_move_target'
        self.key = '/leju_node/service_move_to_target_driver'
        self.marker = '/motus_kuavo/direct_navigation_binding'
        self.params = {self.key: '/path_sequence_executor/dispatch_move_target', '/run_id': 'boot-one'}
        self.pid = 10
        self.events = []
        self.names = {a: '/move_base/' + n for a, n in (
            ('navigate', 'move_to_target'), ('check', 'check_arrived'), ('cancel', 'set_dispatch_mode'))}
        self.types = {a: types.SimpleNamespace(_type='test/' + a, _md5sum=a) for a in self.names}
        self.direct_type = types.SimpleNamespace(_type='jaten_msgs/leju_MoveToTarget', _md5sum='direct')
        self.headers = {n: {'type': self.types[a]._type, 'md5sum': a} for a, n in self.names.items()}
        self.headers[self.direct] = {'type': self.direct_type._type, 'md5sum': 'direct'}
        self.owners = {n: ['/leju_node'] for n in self.names.values()}
        self.owners[self.direct] = ['/path_sequence_executor']
        def set_param(k, v):
            self.events.append(('param', k)); self.params[k] = v
        self.master = types.SimpleNamespace(lookupNode=lambda n: 'http://wrapper:' + str(self.pid),
            lookupService=lambda n: n, getParam=lambda n: self.params[n],
            hasParam=lambda n: n in self.params, setParam=set_param,
            getSystemState=lambda: [[], [], list(self.owners.items())])
        self.respawn = True
        self.shutdown_code = 1
        def shutdown(*args):
            self.events.append('shutdown')
            if self.respawn: self.pid += 1
            return self.shutdown_code, '', 0
        proxy = Mock()
        proxy.__enter__ = Mock(return_value=proxy)
        proxy.__exit__ = Mock(return_value=False)
        proxy.getPid.side_effect = lambda *a: (1, '', self.pid)
        proxy.shutdown.side_effect = shutdown
        self.launch = ET.ElementTree(ET.fromstring('<launch><node name="leju_node" '
            'pkg="leju_mobile_base_msgs" type="leju_node" respawn="true"/></launch>'))
        patches = [patch.dict(sys.modules, {
            'rosgraph': types.SimpleNamespace(Master=lambda *a: self.master),
            'rosservice': types.SimpleNamespace(get_service_headers=lambda n, uri: self.headers[n]),
            'jaten_msgs.srv': types.SimpleNamespace(leju_MoveToTarget=self.direct_type),
            'nav_msgs.msg': types.SimpleNamespace(Odometry=object)}),
            patch('xmlrpc.client.ServerProxy', return_value=proxy),
            patch('xml.etree.ElementTree.parse', return_value=self.launch),
            patch.object(self.module, 'confirm_software_stop', side_effect=lambda *a, **k: self.events.append('held')),
            patch.object(self.module, 'confirm_stationary', side_effect=lambda *a: self.events.append('stationary')),
            patch.object(self.module.time, 'monotonic', side_effect=itertools.count(0, 1)),
            patch.object(self.module.time, 'sleep')]
        for p in patches: p.start(); self.addCleanup(p.stop)

    def call(self):
        self.module.ensure_point_navigation(object(), self.names, self.types)

    def test_binding_restarts_only_wrapper_while_held_and_keeps_wrapper_task_contract(self):
        self.call()
        self.assertEqual(self.events[:4], ['held', 'stationary', ('param', self.key), 'shutdown'])
        self.assertEqual(self.params[self.key], self.direct)
        self.assertEqual(self.params[self.marker]['pid'], 11)
        self.events.clear()
        self.call()
        self.assertEqual(self.events, [])  # No restart for the verified live process.

    def test_respawn_or_boot_change_invalidates_binding_marker(self):
        self.call()
        self.pid += 1
        self.events.clear()
        self.call()
        self.assertIn('shutdown', self.events)
        self.params['/run_id'] = 'boot-two'
        self.events.clear()
        self.call()
        self.assertIn('shutdown', self.events)

    def test_parameter_write_without_process_confirmation_is_insufficient(self):
        self.params[self.key] = self.direct
        self.call()
        self.assertIn('shutdown', self.events)

    def test_wrong_direct_abi_or_service_owner_never_restarts(self):
        for headers, owner in (({'type': 'wrong', 'md5sum': 'direct'}, ['/path_sequence_executor']),
                               (self.headers[self.direct], ['/unknown'])):
            self.headers[self.direct] = headers
            self.owners[self.direct] = owner
            with self.assertRaisesRegex(RuntimeError, 'direct_contract'):
                self.call()
            self.assertNotIn('shutdown', self.events)

    def test_unknown_binding_and_nonrespawning_wrapper_are_preserved(self):
        self.params[self.key] = '/custom_service'
        with self.assertRaisesRegex(RuntimeError, 'unrecognized_point_binding'): self.call()
        self.params[self.key] = '/path_sequence_executor/dispatch_move_target'
        self.launch.getroot()[0].set('respawn', 'false')
        with self.assertRaisesRegex(RuntimeError, 'respawn_required'): self.call()
        self.assertNotIn('shutdown', self.events)

    def test_respawn_failure_never_records_binding_success(self):
        self.respawn = False
        with self.assertRaisesRegex(RuntimeError, 'restart_unconfirmed'): self.call()
        self.assertNotIn(self.marker, self.params)

    def test_rejected_shutdown_restores_parameter(self):
        self.shutdown_code = -1
        with self.assertRaisesRegex(RuntimeError, 'restart_rejected'): self.call()
        self.assertEqual(self.params[self.key], '/path_sequence_executor/dispatch_move_target')
        self.assertNotIn(self.marker, self.params)

    def test_hold_failure_prevents_reconfiguration(self):
        with patch.object(self.module, 'confirm_software_stop', side_effect=RuntimeError('not_held')):
            with self.assertRaisesRegex(RuntimeError, 'not_held'): self.call()
        self.assertNotIn('shutdown', self.events)
        self.assertNotIn(self.marker, self.params)


if __name__ == '__main__':
    unittest.main()

class PlannerFallbackTests(unittest.TestCase):
    def test_supported_planner_is_reused_without_restart(self):
        module=helper()
        master=types.SimpleNamespace(getParam=lambda key:'navfn/NavfnROS')
        with patch.dict(sys.modules,{'rosgraph':types.SimpleNamespace(Master=lambda name:master),
                                     'nav_msgs.msg':types.SimpleNamespace(Odometry=object)}), \
                patch.object(module,'tracker_process_identity') as identity:
            module.ensure_native_planner(object())
            identity.assert_not_called()

    def test_mcr_is_replaced_in_private_copy_while_held(self):
        import tempfile
        module=helper();params={'/lqr_path_track/global_planner_plugin':'mcrp_global_planner/MCRPlanner',
                               '/lqr_path_track/startup_global_planner_yaml':'factory.yaml'}
        master=types.SimpleNamespace(getParam=params.__getitem__,setParam=params.__setitem__,
            getSystemState=lambda:[[],[],[('/move_base/make_plan',['/lqr_path_track'])]])
        proxy=Mock();proxy.__enter__=Mock(return_value=proxy);proxy.__exit__=Mock(return_value=False)
        proxy.shutdown.return_value=(1,'',0)
        with tempfile.TemporaryDirectory() as folder, \
                patch.dict(sys.modules,{'rosgraph':types.SimpleNamespace(Master=lambda name:master),
                                         'nav_msgs.msg':types.SimpleNamespace(Odometry=object)}), \
                patch('xmlrpc.client.ServerProxy',return_value=proxy), \
                patch.object(module,'tracker_process_identity',side_effect=[('old',1),('new',2)]), \
                patch.object(module,'confirm_software_stop') as held, \
                patch.object(module,'confirm_stationary') as stationary, \
                patch.object(module,'ensure_tracker_map_ready'):
            source=Path(folder)/'factory.yaml'
            contents='global_planner_plugin: "mcrp_global_planner/MCRPlanner"\nobstacle_range: 2.5\n'
            source.write_text(contents)
            directory=Path(folder)/'private'
            module.ensure_native_planner(object(),source,directory)
            self.assertEqual(source.read_text(),contents)
            self.assertIn('navfn/NavfnROS',(directory/'global_planner.yaml').read_text())
            self.assertIn('obstacle_range: 2.5',(directory/'global_planner.yaml').read_text())
            self.assertEqual(params['/lqr_path_track/global_planner_plugin'],'navfn/NavfnROS')
            self.assertEqual(held.call_count,2);self.assertEqual(stationary.call_count,2)
            proxy.shutdown.assert_called_once()


class TrackerMapInitializationTests(unittest.TestCase):
    def setUp(self):
        self.module=helper()
        class Timeout(Exception):pass
        self.timeout=Timeout
        self.stamp=types.SimpleNamespace(to_sec=lambda:100.)
        origin=types.SimpleNamespace(position=types.SimpleNamespace(x=0.,y=0.),
                                     orientation=types.SimpleNamespace(x=0.,y=0.,z=0.,w=1.))
        self.info=types.SimpleNamespace(width=2,height=1,resolution=.05,origin=origin)
        self.grid=types.SimpleNamespace(header=types.SimpleNamespace(frame_id='map',stamp=self.stamp),
            info=self.info,data=[0,100],_connection_header={'callerid':'/lqr_path_track','latching':'1'})
        self.raw=types.SimpleNamespace(header=self.grid.header,info=self.info,data=[0,100],
            _connection_header={'callerid':'/jmap_server_node','latching':'1'})
        self.motion=types.SimpleNamespace(_connection_header={'callerid':'/lqr_path_track','latching':'0'})
        self.motion_reads=0;self.fail_forever=False
        def read(topic,*args,**kwargs):
            if topic.endswith('/motion_state'):
                self.motion_reads+=1
                if self.motion_reads==1 or self.fail_forever:raise Timeout()
                return self.motion
            if topic=='/map':return self.raw
            if topic.endswith('/path_track_state'):return self.motion
            return self.grid
        self.publisher=Mock()
        self.ros=types.SimpleNamespace(ROSException=Timeout,wait_for_message=Mock(side_effect=read),
                                      Publisher=Mock(return_value=self.publisher))
        for replacement in [patch.dict(sys.modules,{'jaten_msgs.msg':types.SimpleNamespace(MotionState=object,PathTrackState=object),
                'nav_msgs.msg':types.SimpleNamespace(OccupancyGrid=object,Odometry=object)}),
                patch.object(self.module,'tracker_process_identity',return_value=('uri',1)),
                patch.object(self.module,'confirm_software_stop'),patch.object(self.module,'confirm_stationary'),
                patch.object(self.module.time,'sleep')]:
            replacement.start();self.addCleanup(replacement.stop)

    def test_live_tracker_does_not_publish_maps_or_request_stop(self):
        self.motion_reads=1
        self.module.ensure_tracker_map_ready(self.ros)
        self.ros.Publisher.assert_not_called()
        self.module.confirm_software_stop.assert_not_called()

    def test_waiting_local_layer_recovers_using_exact_vendor_map_while_held(self):
        self.module.ensure_tracker_map_ready(self.ros)
        self.assertEqual(self.publisher.publish.call_count,3)
        for call in self.publisher.publish.call_args_list:self.assertIs(call.args[0],self.grid)
        self.publisher.unregister.assert_called_once()
        self.assertEqual(self.module.confirm_software_stop.call_count,5)
        self.assertIn('/mpc_path_track/path_track_state',
                      [call.args[0] for call in self.ros.wait_for_message.call_args_list])

    def test_changed_or_foreign_map_never_gets_replayed(self):
        import copy
        for mutation in ('publisher','stamp','content'):
            with self.subTest(mutation=mutation):
                self.motion_reads=0
                original_grid,original_raw=copy.deepcopy(self.grid),copy.deepcopy(self.raw)
                if mutation=='publisher':self.grid._connection_header['callerid']='/other'
                elif mutation=='stamp':self.raw.header=types.SimpleNamespace(frame_id='map',stamp=object())
                else:self.raw.data=[0,0]
                with self.assertRaisesRegex(RuntimeError,'map_source_unconfirmed'):
                    self.module.ensure_tracker_map_ready(self.ros)
                self.ros.Publisher.assert_not_called()
                self.grid,self.raw=original_grid,original_raw

    def test_stop_loss_prevents_map_publication(self):
        self.module.confirm_software_stop.side_effect=RuntimeError('hold_lost')
        with self.assertRaisesRegex(RuntimeError,'hold_lost'):self.module.ensure_tracker_map_ready(self.ros)
        self.ros.Publisher.assert_not_called()

    def test_failed_recovery_closes_publisher_and_remains_an_error(self):
        self.fail_forever=True
        with self.assertRaisesRegex(RuntimeError,'map_initialization_unconfirmed'):
            self.module.ensure_tracker_map_ready(self.ros)
        self.publisher.unregister.assert_called_once()


class TrackerCancelProofTests(unittest.TestCase):
    def test_correlated_nonempty_queue_is_distinct_from_lost_or_stale_confirmation(self):
        module=helper()
        path=types.SimpleNamespace(_connection_header={'callerid':'/lqr_path_track','latching':'0'},
            last_request_id=42,last_request_op=types.SimpleNamespace(operation=5),num_edge_remain=1,edges_remain=[0])
        ros=types.SimpleNamespace(wait_for_message=Mock(return_value=path),ROSException=TimeoutError)
        with patch.dict(sys.modules,{'jaten_msgs.msg':types.SimpleNamespace(PathTrackState=object)}), \
                patch.object(module,'confirm_software_stop'),patch.object(module,'confirm_stationary') as stationary:
            for request_id,error in [(42,'cancel_queue_retained'),(41,'cancel_unconfirmed')]:
                with patch.object(module.time,'monotonic',side_effect=itertools.count(0.,.5)):
                    with self.assertRaisesRegex(RuntimeError,error):
                        module.confirm_tracker_cancel(ros,object,request_id)
            stationary.assert_not_called()

    def test_cancel_requires_its_own_empty_queue_and_held_stationary_chassis(self):
        module=helper()
        path=types.SimpleNamespace(_connection_header={'callerid':'/lqr_path_track','latching':'0'},
            last_request_id=42,last_request_op=types.SimpleNamespace(operation=5),num_edge_remain=0,edges_remain=[])
        ros=types.SimpleNamespace(wait_for_message=Mock(return_value=path),ROSException=TimeoutError)
        with patch.dict(sys.modules,{'jaten_msgs.msg':types.SimpleNamespace(PathTrackState=object)}), \
                patch.object(module,'confirm_software_stop') as held, \
                patch.object(module,'confirm_stationary') as stationary:
            module.confirm_tracker_cancel(ros,object,42)
            self.assertEqual(ros.wait_for_message.call_count,2)
            stationary.assert_called_once();self.assertEqual(held.call_count,2)
            for name,value in [('last_request_id',41),('num_edge_remain',1),('edges_remain',[0])]:
                previous=getattr(path,name);setattr(path,name,value)
                with patch.object(module.time,'monotonic',side_effect=itertools.count(0.,1.)):
                    with self.assertRaisesRegex(RuntimeError,'cancel_unconfirmed'):
                        module.confirm_tracker_cancel(ros,object,42)
                setattr(path,name,previous)


class AvoidanceCancelRecoveryTests(unittest.TestCase):
    def test_only_explicit_avoidance_rejection_after_producer_cancel_can_restart(self):
        module=helper();ros=object()
        for error,cancelled in [('native_tracker_cancel_unconfirmed',True),
                ('native_tracker_cancel_rejected_while_avoiding',False),
                ('native_tracker_cancel_queue_retained',False),('native_tracker_cancel_in_progress',False)]:
            with patch.object(module,'tracker_command',side_effect=RuntimeError(error)), \
                    patch.object(module,'tracker_process_identity') as identity:
                with self.assertRaisesRegex(RuntimeError,error):module.cancel_tracker_held(ros,{},cancelled)
                identity.assert_not_called()

    def test_held_avoidance_recovery_respawns_only_tracker_then_confirms_empty_queue(self):
        module=helper();ros=object();request={}
        proxy=Mock();proxy.__enter__=Mock(return_value=proxy);proxy.__exit__=Mock(return_value=False)
        proxy.shutdown.return_value=(1,'',0)
        master=types.SimpleNamespace(getSystemState=lambda:[[],[],[('/path_track_request_service',['/lqr_path_track'])]])
        with patch.dict(sys.modules,{'nav_msgs.msg':types.SimpleNamespace(Odometry=object),
                'rosgraph':types.SimpleNamespace(Master=lambda *a:master)}), \
                patch.object(module,'tracker_command',side_effect=[RuntimeError('native_tracker_cancel_queue_retained'),None]) as command, \
                patch.object(module,'confirm_software_stop') as held, \
                patch.object(module,'confirm_stationary') as stationary, \
                patch.object(module,'tracker_process_identity',side_effect=[('old',1),('new',2)]), \
                patch.object(module.os.path,'realpath',return_value='/opt/jaten/lib/lqr_path_track/lqr_path_track_node'), \
                patch('xmlrpc.client.ServerProxy',return_value=proxy), \
                patch.object(module,'confirm_tracker_cancel_runtime'), \
                patch.object(module,'ensure_tracker_map_ready') as ready:
            module.cancel_tracker_held(ros,request,True)
            self.assertEqual(command.call_count,2)
            proxy.shutdown.assert_called_once();ready.assert_called_once_with(ros)
            self.assertEqual(held.call_count,2);self.assertEqual(stationary.call_count,2)


class LazyTrackerMapDeliveryTests(unittest.TestCase):
    def test_late_subscriber_receives_map_and_cleanup_always_unregisters(self):
        import threading
        module=helper();delivered=threading.Event();active=[False];grid=object()
        pub=Mock();pub.publish.side_effect=lambda value:delivered.set() if active[0] else None
        ros=types.SimpleNamespace(Publisher=Mock(return_value=pub),Subscriber=Mock(return_value=Mock()))
        with patch.dict(sys.modules,{'nav_msgs.msg':types.SimpleNamespace(OccupancyGrid=object,Odometry=object)}), \
                patch.object(module,'confirm_software_stop'),patch.object(module,'confirm_stationary'), \
                patch.object(module,'tracker_map_snapshot',return_value=grid), \
                patch.object(module,'tracker_process_identity',return_value=('same',1)):
            with self.assertRaisesRegex(RuntimeError,'caller_failed'):
                with module.tracker_map_delivery(ros) as check:
                    self.assertFalse(delivered.is_set())
                    active[0]=True
                    self.assertTrue(delivered.wait(2))
                    check()
                    self.assertIs(pub.publish.call_args.args[0],grid)
                    raise RuntimeError('caller_failed')
        pub.unregister.assert_called_once()
        ros.Subscriber.return_value.unregister.assert_called_once()
        count=pub.publish.call_count
        self.assertTrue(delivered.wait(.3));self.assertEqual(pub.publish.call_count,count)

    def test_map_change_prevents_release_and_stops_publication(self):
        module=helper();pub=Mock();subscriber=Mock()
        grid=types.SimpleNamespace(header=types.SimpleNamespace(stamp=1))
        ros=types.SimpleNamespace(Publisher=lambda *a,**kw:pub,Subscriber=Mock(return_value=subscriber))
        with patch.dict(sys.modules,{'nav_msgs.msg':types.SimpleNamespace(OccupancyGrid=object,Odometry=object)}), \
                patch.object(module,'confirm_software_stop'),patch.object(module,'confirm_stationary'), \
                patch.object(module,'tracker_map_snapshot',return_value=grid), \
                patch.object(module,'tracker_process_identity',return_value=('same',1)):
            with module.tracker_map_delivery(ros) as check:
                callback=ros.Subscriber.call_args.args[2]
                callback(types.SimpleNamespace(_connection_header={'callerid':'/jmap_server_node'},
                                              header=types.SimpleNamespace(stamp=2)))
                with self.assertRaisesRegex(RuntimeError,'map_changed'):check()
        pub.unregister.assert_called_once();subscriber.unregister.assert_called_once()


class CancelledTrackerRuntimeTests(unittest.TestCase):
    def test_only_repeated_live_tracking_with_empty_paths_is_stale(self):
        module=helper();header={'callerid':'/lqr_path_track','latching':'0'}
        motion=types.SimpleNamespace(motion_type=1,_connection_header=header)
        path=types.SimpleNamespace(poses=[],_connection_header=header)
        ros=types.SimpleNamespace(wait_for_message=lambda topic,*a,**kw:motion if topic.endswith('motion_state') else path)
        with patch.dict(sys.modules,{'jaten_msgs.msg':types.SimpleNamespace(MotionState=object),
                                     'nav_msgs.msg':types.SimpleNamespace(Path=object)}):
            with self.assertRaisesRegex(RuntimeError,'fsm_stale'):module.confirm_tracker_cancel_runtime(ros)
            path.poses=[object()]
            with self.assertRaisesRegex(RuntimeError,'cancel_unconfirmed'):module.confirm_tracker_cancel_runtime(ros)
            motion.motion_type=2
            module.confirm_tracker_cancel_runtime(ros)
            motion._connection_header={'callerid':'/foreign','latching':'0'}
            with self.assertRaisesRegex(RuntimeError,'cancel_unconfirmed'):module.confirm_tracker_cancel_runtime(ros)

    def test_transient_finished_sample_does_not_hide_stale_cancel(self):
        module = helper()
        header = {'callerid': '/lqr_path_track', 'latching': '0'}
        states = iter((2, 1, 1))
        def sample(topic, *args, **kwargs):
            if topic.endswith('motion_state'):
                return types.SimpleNamespace(motion_type=next(states), _connection_header=header)
            return types.SimpleNamespace(poses=[], _connection_header=header)
        with patch.dict(sys.modules, {'jaten_msgs.msg': types.SimpleNamespace(MotionState=object),
                                      'nav_msgs.msg': types.SimpleNamespace(Path=object)}):
            with self.assertRaisesRegex(RuntimeError, 'fsm_stale'):
                module.confirm_tracker_cancel_runtime(types.SimpleNamespace(wait_for_message=sample))


class TrackerClearanceBaselineTests(unittest.TestCase):
    def run_baseline(self, effective=.1, duplicate=.5):
        module = helper()
        source = '/lqr_path_track/TebLocalPlannerROS/min_obstacle_dist'
        target = '/lqr_path_track/local_avoidance/planner/TebLocalPlannerROS/min_obstacle_dist'
        values = {'/lqr_path_track/planner/teb_plugin_name': 'teb_local_planner/TebLocalPlannerROS',
                  source: effective}
        if duplicate is not None:
            values[target] = duplicate
        master = types.SimpleNamespace(getParam=values.__getitem__, hasParam=lambda k: k in values,
                                       setParam=Mock(side_effect=values.__setitem__), getSystemState=lambda: [[], [], []])
        return module, source, target, values, master

    def test_lazy_and_initialized_planners_use_actual_clearance_without_changing_plugin(self):
        for duplicate in (None, .5, .1):
            module, source, target, values, master = self.run_baseline(duplicate=duplicate)
            with patch.dict(sys.modules, {'rosgraph': types.SimpleNamespace(Master=lambda *a: master),
                                         'nav_msgs.msg': types.SimpleNamespace(Odometry=object)}), \
                    patch.object(module, 'confirm_software_stop'), patch.object(module, 'confirm_stationary'), \
                    patch.object(module, 'tracker_process_identity', return_value=('same', 1)):
                module.ensure_tracker_clearance(object(), .2)
                module.ensure_tracker_clearance(object(), .2)
            self.assertEqual(values[source], .1)
            self.assertEqual(values[target], .1)
            self.assertEqual([c.args[0] for c in master.setParam.call_args_list].count(target),
                             0 if duplicate == .1 else 1)

    def test_custom_or_invalid_baseline_is_not_silently_reduced(self):
        for effective, duplicate, error in ((.3, .5, 'below_planner'),
                                            (float('nan'), .5, 'below_planner'),
                                            (.1, .4, 'unrecognized')):
            module, _, _, _, master = self.run_baseline(effective, duplicate)
            with patch.dict(sys.modules, {'rosgraph': types.SimpleNamespace(Master=lambda *a: master),
                                         'nav_msgs.msg': types.SimpleNamespace(Odometry=object)}):
                with self.assertRaisesRegex(RuntimeError, error):
                    module.ensure_tracker_clearance(object(), .2)
            master.setParam.assert_not_called()


class NativeGoalErrorGuardTests(unittest.TestCase):
    def test_only_new_factory_rejections_abort_path_confirmation(self):
        module = helper()
        ros = types.SimpleNamespace(Subscriber=Mock(return_value=Mock()))
        with patch.dict(sys.modules, {'jaten_msgs.msg': types.SimpleNamespace(ErrorState=object)}), \
                patch.object(module.time, 'time', return_value=100.):
            check, close = module.native_goal_error_guard(ros)
        callback = ros.Subscriber.call_args.args[2]
        def event(owner='/path_sequence_executor', stamp=101., code='0x03010103'):
            return types.SimpleNamespace(_connection_header={'callerid': owner}, status=1,
                header=types.SimpleNamespace(stamp=types.SimpleNamespace(to_sec=lambda: stamp)),
                fault_code=[code], fault_message=['avoid_distance too small vs local planner baseline min_obstacle_dist=0.500000'])
        callback(event(stamp=99.)); check()
        callback(event(owner='/obstacle_detector')); check()
        callback(event(code='0x12345678')); check()
        callback(event())
        with self.assertRaisesRegex(RuntimeError, 'clearance_rejected'):
            check()
        close(); ros.Subscriber.return_value.unregister.assert_called_once()

    def test_unstamped_latched_replay_is_ignored_but_subsequent_rejection_is_reported(self):
        module = helper()
        ros = types.SimpleNamespace(Subscriber=Mock(return_value=Mock()))
        with patch.dict(sys.modules, {'jaten_msgs.msg': types.SimpleNamespace(ErrorState=object)}):
            check, close = module.native_goal_error_guard(ros)
        callback = ros.Subscriber.call_args.args[2]
        message = types.SimpleNamespace(
            _connection_header={'callerid': '/path_sequence_executor', 'latching': '1'}, status=1,
            header=types.SimpleNamespace(stamp=types.SimpleNamespace(to_sec=lambda: 0.)),
            fault_code=['0x03010102'], fault_message=['global planning failed'])
        callback(message); check()
        callback(message)
        with self.assertRaisesRegex(RuntimeError, 'global_plan_failed'):
            check()
        close()


class WarmTrackerClearanceTests(unittest.TestCase):
    def test_cached_wrong_baseline_requires_one_held_restart_even_if_param_already_fixed(self):
        module, _, target, values, master = TrackerClearanceBaselineTests.run_baseline(self, duplicate=.1)
        master.getSystemState = lambda: [[], [], [('/lqr_path_track/TebLocalPlannerROS/set_parameters', ['/lqr_path_track'])]]
        process = [('old', 1)]
        def reset(*args):
            process[0] = ('new', 2)
        with patch.dict(sys.modules, {'rosgraph': types.SimpleNamespace(Master=lambda *a: master),
                                     'nav_msgs.msg': types.SimpleNamespace(Odometry=object)}),                 patch.object(module, 'confirm_software_stop'), patch.object(module, 'confirm_stationary'),                 patch.object(module, 'tracker_process_identity', side_effect=lambda: process[0]),                 patch.object(module, 'restart_tracker_held', side_effect=reset) as restart:
            module.ensure_tracker_clearance(object(), .2, {})
            module.ensure_tracker_clearance(object(), .2, {})
        restart.assert_called_once()
        self.assertEqual(values[target], .1)

class NavfnFootprintInflationTests(unittest.TestCase):
    def test_navfn_margin_covers_footprint_and_clearance_without_shrinking_footprint(self):
        module=helper();prefix='/lqr_path_track/global_costmap/'
        footprint='[[0.34,0.34],[0.34,-0.34],[-0.34,-0.34],[-0.34,0.34]]'
        params={prefix+'footprint':footprint,prefix+'footprint_padding':.01,
                prefix+'inflation_layer/inflation_radius':.15}
        service=prefix+'inflation_layer/set_parameters'
        master=types.SimpleNamespace(getParam=params.__getitem__,getSystemState=lambda:[[],[],[(service,['/lqr_path_track'])]])
        def configure(config):
            params[prefix+'inflation_layer/inflation_radius']=config.doubles[0].value
            return types.SimpleNamespace(config=config)
        ros=types.SimpleNamespace(ServiceProxy=Mock(return_value=Mock(side_effect=configure)))
        with patch.dict(sys.modules,{'rosgraph':types.SimpleNamespace(Master=lambda *a:master),
                'nav_msgs.msg':types.SimpleNamespace(Odometry=object),
                'dynamic_reconfigure.srv':types.SimpleNamespace(Reconfigure=object),
                'dynamic_reconfigure.msg':types.SimpleNamespace(Config=types.SimpleNamespace,DoubleParameter=types.SimpleNamespace)}), \
                patch.object(module,'confirm_software_stop'),patch.object(module,'confirm_stationary'), \
                patch.object(module,'tracker_process_identity',return_value=('same',1)):
            module.ensure_navfn_footprint_inflation(ros,.2)
            module.ensure_navfn_footprint_inflation(ros,.2)
            self.assertEqual(params[prefix+'inflation_layer/inflation_radius'],.7)
            self.assertEqual(params[prefix+'footprint'],footprint)
            ros.ServiceProxy.assert_called_once()
            params[prefix+'inflation_layer/inflation_radius']=.9
            module.ensure_navfn_footprint_inflation(ros,.2)
            self.assertEqual(params[prefix+'inflation_layer/inflation_radius'],.9)
            params[prefix+'footprint']='[[0.34000000357627869,0.34000000357627869],[0.34,-0.34000000357627869],[-0.34,-0.34],[-0.34000000357627869,0.34]]'
            module.ensure_navfn_footprint_inflation(ros,.2)
            for bad in ('[[.2,.2]]', [[.35, .34], [.34, -.34], [-.34, -.34], [-.34, .34]],
                        [[True, .34], [.34, -.34], [-.34, -.34], [-.34, .34]]):
                params[prefix+'footprint']=bad
                with self.assertRaisesRegex(RuntimeError,'footprint_unrecognized'):
                    module.ensure_navfn_footprint_inflation(ros,.2)
