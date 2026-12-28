"""Offline tests for the installed firmware adapters and canvas-only admission."""
import base64
import threading
import unittest
from unittest.mock import Mock, patch

from canvas_lifecycle import CanvasCard
from factory_ros import image_frame, joint_sample
from firmware_rpc import FirmwareError
from native_backend import NativeBackend, CHASSIS
from native_skills import NativeSkills


class NativeFactoryTests(unittest.TestCase):
    def test_runtime_boot_does_not_start_canvas_card_or_allow_motion(self):
        original = Mock()
        original.dispatch.return_value = {'state': 'ready'}
        card = CanvasCard(original)
        card.start()
        original.start.assert_not_called()
        original.dispatch.assert_not_called()
        self.assertEqual('error', card.dispatch('move', {'confirm_motion': True})['state'])
        self.assertEqual('ready', card.dispatch('start', {})['state'])
        card.dispatch('move', {'confirm_motion': True})
        original.dispatch.assert_called_with('move', {'confirm_motion': True})
        original.dispatch.return_value = {'state': 'idle'}
        card.dispatch('stop', {})
        self.assertEqual('error', card.dispatch('move', {'confirm_motion':True})['state'])

    def test_source_factory_fixed_strings_and_truncated_frames(self):
        def field(text):
            return {'data': base64.b64encode(text.encode()+b'\0'*10).decode(), 'size': len(text)}
        message = {'header': {'frame_id': field('optical'), 'stamp': {'sec': 12, 'nanosec': 3}},
                   'encoding': field('yuv422_yuy2'), 'width': 2, 'height': 1, 'step': 4,
                   'data': base64.b64encode(b'\x10\x80\x10\x80'+b'\0'*100).decode()}
        frame = image_frame(message, 'color')
        self.assertEqual('optical', frame['frame_id'])
        self.assertEqual('yuv422_yuy2', frame['encoding'])
        self.assertEqual(4, len(frame['data_bytes']))
        self.assertEqual(12_000_000_003, frame['timing']['stamp_ns'])
        message['data'] = ''
        with self.assertRaises(ValueError):
            image_frame(message, 'color')

    def test_factory_joints_keep_names_units_and_partial_arrays(self):
        result = joint_sample({'name': ['L_elbow_roll_joint', 'prismatic_joint'],
                               'position': [.1, .38], 'velocity': [.2], 'effort': [3, 4]})
        self.assertEqual('prismatic_joint', result['states'][1]['joint_id'])
        self.assertEqual(.38, result['states'][1]['position'])
        self.assertNotIn('velocity', result['states'][1])
        self.assertEqual(4, result['states'][1]['effort'])
        with self.assertRaises(ValueError):
            joint_sample({'name': ['joint'], 'position': []})

    def test_native_battery_never_uses_android_battery_or_guesses_units(self):
        rpc, factory = Mock(), Mock()
        rpc.call.return_value = {'value': {'level': 99, 'charging': True, 'voltage': 516}}
        backend = NativeBackend(Mock(), rpc, factory)
        result = backend.call('battery.latest', {})
        rpc.call.assert_called_once_with('navigation', 'rosanext.system.grpc.PowerManager', 'GetBatteryStatus')
        self.assertEqual(99, result['soc_percent'])
        self.assertEqual(516, result['raw']['voltage'])
        self.assertEqual('vendor_raw_unverified', result['units']['voltage'])
        factory.start.assert_not_called()

    def test_chassis_watchdog_uses_documented_nanoseconds_and_no_retry(self):
        rpc = Mock()
        backend = NativeBackend(Mock(), rpc, Mock())
        backend.spatial.idle = Mock()
        backend.call('chassis.drive', {'vx': .1, 'vy': 0, 'wz': .2, 'watchdog_ms': 100})
        rpc.call.assert_called_once_with('navigation', CHASSIS, 'Drive',
            {'velocity': {'linear_x': .1, 'linear_y': 0, 'angular_z': .2}, 'watchdog_timeout': 100_000_000})
        rpc.call.reset_mock();rpc.call.side_effect = TimeoutError('unknown_outcome')
        with self.assertRaises(TimeoutError):
            backend.call('chassis.stop', {})
        self.assertEqual(1, rpc.call.call_count)

    def test_factory_camera_start_stop_is_subscription_only(self):
        factory = Mock()
        backend = NativeBackend(Mock(), Mock(), factory)
        backend.call('camera.start', {'camera_id': 'camera-head-rgbd', 'stream_type': 'depth'})
        factory.start.assert_called_once_with('camera-head-rgbd', 'depth')
        backend.rpc.call.assert_not_called()
        backend.call('camera.stop_streams', {'camera_id': 'camera-head-rgbd', 'streams': ['depth']})
        factory.stop.assert_called_once_with('camera-head-rgbd', 'depth')

    def test_inherited_navigation_camera_stream_is_not_stopped(self):
        rpc = Mock()
        def call(board, service, method, args=None):
            if method == 'ListSupportedStreamProfiles':
                return {'ok': {'value': [{'stream_id': 'left', 'type': 'STREAM_TYPE_COLOR', 'viewpoint': 'VIEWPOINT_LEFT'}]}}
            if method == 'ObserveStatus':
                return {'current': {'state': 'CAMERA_STATE_STREAMING', 'active_streams': ['left']}}
            if method == 'ListCalibrations':return {'ok':{'value':[]}}
            return {}
        rpc.call.side_effect = call
        backend = NativeBackend(Mock(), rpc, Mock())
        backend.call('camera.start', {'camera_id': 'front', 'stream_type': 'color', 'viewpoint': 'left'})
        backend.call('camera.stop_streams', {'camera_id': 'front', 'streams': ['left']})
        self.assertFalse(any(c.args[2] in ('Open', 'Close', 'StopStreams', 'StartStreams') for c in rpc.call.call_args_list))

    def test_right_eye_admission_starts_pair_but_preserves_vendor_left(self):
        for inherited in ([], ['left']):
            rpc = Mock()
            def call(board, service, method, args=None):
                if method == 'ListSupportedStreamProfiles':
                    return {'ok':{'value':[{'stream_id':eye,'type':'STREAM_TYPE_COLOR',
                        'viewpoint':'VIEWPOINT_'+eye.upper()} for eye in ('left','right')]}}
                if method == 'ObserveStatus':
                    return {'current':{'state':'CAMERA_STATE_STREAMING','active_streams':inherited}}
                if method == 'ListCalibrations':return {'ok':{'value':[]}}
                return {}
            rpc.call.side_effect = call
            backend = NativeBackend(Mock(), rpc, Mock())
            result = backend.call('camera.start',{'camera_id':'camera-chassis-front-stereo',
                                                   'stream_type':'color','viewpoint':'right'})
            self.assertEqual(['right'],result['streams'])
            started = next(c.args[3]['stream_ids'] for c in rpc.call.call_args_list if c.args[2]=='StartStreams')
            self.assertEqual(sorted({'left','right'}-set(inherited)),started)
            backend.call('camera.stop_streams',{'camera_id':'camera-chassis-front-stereo','streams':['right']})
            stopped = next(c.args[3]['stream_ids'] for c in rpc.call.call_args_list if c.args[2]=='StopStreams')
            self.assertEqual(started,stopped)

    def test_native_workflow_uses_actual_spec_and_retains_unknown_submission(self):
        rpc = Mock()
        def call(board, service, method, args=None):
            if method == 'ListSkills':
                return {'ok': {'value': [{'package_id': 'atomic', 'metadata': {'skill_id': 'Navigation', 'version': 2}}]}}
            if method == 'InFlightWorkflowStatus':
                return {'current_none': {}}
            if method == 'CreateWorkflow':
                self.assertEqual('WORKFLOW_MODE_SINGLE_SKILL', args['input']['spec']['mode'])
                self.assertEqual('Navigation', args['input']['spec']['single_skill']['skill_ref']['skill_id'])
                return {'ok': {'id': 'created-by-driver'}}
            if method == 'StartWorkflow':
                raise TimeoutError('may_have_started')
        rpc.call.side_effect = call
        skills = NativeSkills(rpc)
        with self.assertRaises(TimeoutError):
            skills.call('skills.start', {'action_id': 'one', 'skill': 'Navigation', 'instruction': {'operation': 'navigateTo'}})
        self.assertEqual('unknown', skills.jobs['one']['state'])
        with self.assertRaises(RuntimeError):
            skills.call('skills.start', {'action_id': 'two', 'skill': 'Navigation', 'instruction': {}})
        self.assertEqual(1, sum(c.args[2] == 'StartWorkflow' for c in rpc.call.call_args_list))
        with self.assertRaises(ValueError):
            skills.call('skills.stop', {'action_id': 'operator-workflow'})

    def motion_rpc(self, **replies):
        """A scheduler whose answers can be replaced by method name; an exception is raised."""
        ids = iter(range(1, 100))
        def call(board, service, method, args=None):
            reply = replies.get(method)
            if callable(reply):
                reply = reply(args)
            if isinstance(reply, Exception):
                raise reply
            if reply is not None:
                return reply
            return {'ListSkills': {'ok': {'value': [{'package_id': 'atomic', 'metadata': {'skill_id': 'Motion'}}]}},
                    'InFlightWorkflowStatus': {'current_none': {}},
                    'CreateWorkflow': {'ok': {'id': 'w%d' % next(ids)}} if method == 'CreateWorkflow' else None,
                    }.get(method) or {}
        rpc = Mock()
        rpc.call.side_effect = call
        return rpc, replies

    def ask(self, skills, ident, task):
        return skills.call('skills.start', {'action_id': ident, 'skill': 'Motion', 'instruction': {'actionId': task}})

    def test_lost_outcome_blocks_everything_but_leaving_lead_through(self):
        for method in ('CreateWorkflow', 'StartWorkflow'):
            with self.subTest(method=method):
                rpc, replies = self.motion_rpc(**{method: TimeoutError('lost')})
                skills = NativeSkills(rpc)
                with self.assertRaises(TimeoutError):
                    self.ask(skills, 'right', 'lead_through_start_right_arm')
                self.assertEqual('unknown', skills.jobs['right']['state'])
                del replies[method]
                with self.assertRaisesRegex(RuntimeError, 'outcome_unknown'):
                    self.ask(skills, 'other', 'lead_through_start_left_arm')
                # The factory must still say that nothing is running.
                for busy in ({'current': {'state': 'WORKFLOW_STATE_INTERRUPTED'}}, {'stale': {}}):
                    replies['InFlightWorkflowStatus'] = busy
                    with self.assertRaisesRegex(RuntimeError, 'factory_workflow_busy'):
                        self.ask(skills, 'exit-' + next(iter(busy)), 'lead_through_stop_left_arm')
                del replies['InFlightWorkflowStatus']
                self.assertEqual('running', self.ask(skills, 'exit', 'lead_through_stop_left_arm')['state'])
                self.assertEqual('unknown', skills.jobs['right']['state'])

    def test_leaving_lead_through_waits_for_a_submission_in_progress(self):
        seen = []
        def start(args):
            with self.assertRaisesRegex(RuntimeError, 'workflow_active'):
                self.ask(skills, 'exit', 'lead_through_stop_left_arm')
            seen.append(args)
        rpc, _ = self.motion_rpc(StartWorkflow=start)
        skills = NativeSkills(rpc)
        self.ask(skills, 'one', 'lead_through_start_left_arm')
        self.assertEqual(1, len(seen))

    def test_only_the_schedulers_own_refusal_of_a_start_is_terminal(self):
        for reason, state in (('start_workflow_error', 'failed'), ('transport_error', 'unknown'), (None, 'unknown')):
            with self.subTest(reason=reason):
                rpc, _ = self.motion_rpc(StartWorkflow=FirmwareError('firmware_error', reason))
                skills = NativeSkills(rpc)
                with self.assertRaises(FirmwareError):
                    self.ask(skills, 'one', 'avatar/greetings')
                self.assertEqual(state, skills.jobs['one']['state'])

    def test_status_must_be_known_and_belong_to_the_workflow_asked_about(self):
        rpc, replies = self.motion_rpc()
        skills = NativeSkills(rpc)
        self.ask(skills, 'one', 'avatar/greetings')
        for status, error in (({'state': 'WORKFLOW_STATE_SUCCEEDED', 'workflow_id': 'w9'}, 'another_workflow'),
                              ({'state': 11, 'workflow_id': 'w1'}, 'workflow_state_unknown:11')):
            replies['ObserveWorkflowStatus'] = {'current': status}
            with self.assertRaisesRegex(RuntimeError, error):
                skills.call('skills.status', {'action_id': 'one'})
            self.assertEqual('running', skills.jobs['one']['state'])
        replies['ObserveWorkflowStatus'] = {'current': {'state': 'WORKFLOW_STATE_INTERRUPTED', 'workflow_id': 'w1'}}
        self.assertEqual('interrupted', skills.call('skills.status', {'action_id': 'one'})['state'])
        with self.assertRaisesRegex(RuntimeError, 'workflow_active'):
            self.ask(skills, 'two', 'avatar/greetings')

    def test_firmware_error_carries_its_reason_field(self):
        try:
            from firmware_rpc import FirmwareRpc
            rpc = FirmwareRpc({'discovered': '127.0.0.1:1'})
        except ImportError:
            self.skipTest('grpc is not installed')
        self.addCleanup(rpc.close)
        name = 'rosa.behavior.grpc.WorkflowScheduler'
        output = rpc.pool.FindServiceByName(name).methods_by_name['StartWorkflow'].output_type
        for reason in ('start_workflow_error', 'transport_error'):
            reply = rpc.factory.GetMessageClass(output)()
            setattr(reply.error, reason, 1)
            channel = Mock()
            channel.unary_unary.return_value = lambda request, timeout: reply
            rpc.channels['test'] = channel
            with self.assertRaises(FirmwareError) as caught:
                rpc.call('test', name, 'StartWorkflow', {'workflow_id': 'w1'})
            self.assertEqual(reason, caught.exception.reason)
        del rpc.channels['test']

    def test_canvas_stop_failure_keeps_admission_for_retry(self):
        original = Mock()
        original.dispatch.return_value = {'state': 'ready'}
        card = CanvasCard(original)
        card.dispatch('start', {})
        original.dispatch.return_value = {'state': 'error', 'error': 'stop_not_confirmed'}
        card.stop()
        self.assertTrue(card.started)
        original.dispatch.return_value = {'state': 'idle'}
        card.stop()
        self.assertFalse(card.started)

    def test_direct_lift_validates_bounds_and_requires_measured_feedback(self):
        rpc = Mock()
        def call(board, service, method, args=None):
            if method == 'GetJointIds':
                return {'ok': {'value': ['joint-torso-lift']}}
            if method == 'ObserveStates':
                return {'current': {'states': [{'joint_id': 'joint-torso-lift', 'position': .38}]}}
            return {}
        rpc.call.side_effect = call
        backend = NativeBackend(Mock(), rpc, Mock())
        self.assertEqual(.38, backend.call('lift.status', {})['position'])
        backend.call('lift.hold', {})
        targets = [c for c in rpc.call.call_args_list if c.args[2] == 'SetTargets']
        self.assertEqual(.38, targets[0].args[3]['targets'][0]['position'])
        rpc.call.reset_mock()
        with self.assertRaises(ValueError):
            backend.call('lift.set_target', {'target_height': .5})
        self.assertFalse(any(c.args[2] == 'SetTargets' for c in rpc.call.call_args_list))

    def test_direct_lift_completion_waits_for_stable_measured_position(self):
        from lift import LiftPlugin
        from cards import MotionGate
        done = threading.Event()
        class Worker:
            def __init__(self): self.calls = [];self.positions=iter([.0, .05, .1, .1, .1])
            def call(self, method, **args):
                self.calls.append((method, args))
                return {'position': next(self.positions)} if method == 'lift.status' else {}
        worker, gate = Worker(), MotionGate()
        plugin = LiftPlugin({'direct_min_position_m': -.4, 'direct_max_position_m': .43}, worker, gate)
        with patch('lift._acp_notify', side_effect=lambda *args: done.set()), patch('lift.time.sleep'):
            out = plugin.dispatch('set_position', {'position_m': .1, 'confirm_motion': True})
            self.assertTrue(done.wait(1))
        self.assertEqual('moving', out['state'])
        self.assertEqual('completed', plugin.latest['status'])
        self.assertIsNone(gate.owner)
        self.assertGreaterEqual(sum(m == 'lift.status' for m, _ in worker.calls), 5)

    def test_native_takeover_refuses_running_operator_workflow(self):
        rpc = Mock()
        rpc.call.return_value = {'current': {'state': 'WORKFLOW_STATE_RUNNING', 'workflow_id': 'operator-job'}}
        backend = NativeBackend(Mock(), rpc, Mock())
        with self.assertRaisesRegex(RuntimeError, 'factory_workflow_busy'):
            backend.call('chassis.drive', {'vx': .1, 'vy': 0, 'wz': 0, 'watchdog_ms': 100})
        self.assertFalse(any(c.args[2] in ('Drive', 'StopWorkflow', 'CreateWorkflow') for c in rpc.call.call_args_list))

    def test_unknown_camera_start_retains_only_driver_stream_for_cleanup(self):
        rpc = Mock()
        def call(board, service, method, args=None):
            if method == 'ListSupportedStreamProfiles':
                return {'ok': {'value': [{'stream_id': 'left', 'type': 'STREAM_TYPE_COLOR', 'viewpoint': 'VIEWPOINT_LEFT'}]}}
            if method == 'ObserveStatus':
                return {'current': {'state': 'CAMERA_STATE_CLOSED', 'active_streams': []}}
            if method == 'StartStreams':
                raise TimeoutError('may_have_started')
            return {}
        rpc.call.side_effect = call
        backend = NativeBackend(Mock(), rpc, Mock())
        with self.assertRaises(TimeoutError):
            backend.call('camera.start', {'camera_id': 'front', 'viewpoint': 'left'})
        backend.close()
        stops = [c for c in rpc.call.call_args_list if c.args[2] == 'StopStreams']
        self.assertEqual(['left'], stops[0].args[3]['stream_ids'])
        self.assertTrue(any(c.args[2] == 'Close' for c in rpc.call.call_args_list))

    def test_lift_cancel_recovers_feedback_after_unknown_outcome(self):
        from lift import LiftPlugin
        from cards import MotionGate
        gate, worker = MotionGate(), Mock()
        gate.claim('cruzr_lift_unknown')
        worker.call.return_value = {'position': .38}
        plugin = LiftPlugin({'direct_min_position_m': -.4, 'direct_max_position_m': .43}, worker, gate)
        plugin.active = 'cruzr_lift_unknown'
        plugin.latest = {'status': 'error'}
        done = threading.Event()
        with patch('lift._acp_notify', side_effect=lambda *args: done.set()), patch('lift.time.sleep'):
            result = plugin.dispatch('cancel', {})
            self.assertFalse(result['terminal_confirmed'])
            self.assertTrue(done.wait(1))
        self.assertEqual('cancelled', plugin.latest['status'])
        self.assertIsNone(gate.owner)
        self.assertIsNone(plugin.active)

    def test_native_motion_execute_enters_workflow_path(self):
        from cards import FactoryMotionPlugin, MotionGate
        card = FactoryMotionPlugin({}, Mock(), MotionGate())
        with patch('cards.threading.Thread') as thread:
            result = card.dispatch('posture', {'confirm_motion':True,'posture_preset':'greetings'})
        self.assertEqual('running', result['state'])
        thread.assert_called_once()
        self.assertEqual('avatar/greetings', thread.call_args.kwargs['args'][1]['actionId'])

    def test_stereo_first_eye_stop_defers_hardware_until_last_eye_leaves(self):
        rpc=Mock();backend=NativeBackend(Mock(),rpc,Mock())
        camera='camera-chassis-front-stereo'
        backend.requested_streams[camera]={'left','right'}
        backend.camera_streams[camera]={'left','right'}
        backend.opened_here.add(camera)
        out=backend.call('camera.stop_streams',{'camera_id':camera,'streams':['left']})
        self.assertTrue(out['hardware_stop_deferred']);rpc.call.assert_not_called()
        self.assertEqual({'right'},backend.requested_streams[camera])
        backend.call('camera.stop_streams',{'camera_id':camera,'streams':['right']})
        self.assertEqual('StopStreams',rpc.call.call_args_list[0].args[2])
        self.assertEqual(['left','right'],rpc.call.call_args_list[0].args[3]['stream_ids'])
        self.assertEqual('Close',rpc.call.call_args_list[1].args[2])
        self.assertFalse(backend.camera_streams[camera])

    def test_deferred_stereo_cleanup_never_stops_inherited_vendor_eye(self):
        rpc=Mock();backend=NativeBackend(Mock(),rpc,Mock())
        camera='camera-chassis-front-stereo'
        backend.requested_streams[camera]={'left','right'}
        backend.camera_streams[camera]={'right'}  # left was already running
        backend.call('camera.stop_streams',{'camera_id':camera,'streams':['left']})
        rpc.call.assert_not_called()
        backend.call('camera.stop_streams',{'camera_id':camera,'streams':['right']})
        self.assertEqual(['right'],rpc.call.call_args.args[3]['stream_ids'])
        self.assertFalse(any(c.args[2]=='Close' for c in rpc.call.call_args_list))

    def test_native_workflow_persist_rejection_is_terminal_without_workflow_id(self):
        rpc = Mock()
        def call(board, service, method, args=None):
            if method == 'ListSkills':
                return {'ok': {'value': [{'package_id': 'atomic', 'metadata': {'skill_id': 'Navigation', 'version': 2}}]}}
            if method == 'InFlightWorkflowStatus':
                return {'current_none': {}}
            if method == 'CreateWorkflow':
                raise FirmwareError('firmware_error: transport_error: TRANSPORT_ERROR_INTERNAL; failed to persist workflow')
            self.fail('a rejected CreateWorkflow must not submit or query a workflow')
        rpc.call.side_effect = call
        skills = NativeSkills(rpc)

        with self.assertRaisesRegex(RuntimeError, 'failed to persist workflow'):
            skills.call('skills.start', {'action_id': 'rejected', 'skill': 'Navigation', 'instruction': {'operation': 'navigateTo'}})

        status = skills.call('skills.status', {'action_id': 'rejected'})
        stopped = skills.call('skills.stop', {'action_id': 'rejected'})
        self.assertEqual('failed', status['state'])
        self.assertEqual('failed', stopped['state'])
        self.assertTrue(stopped['accepted'])
        self.assertIsNone(status['workflow_id'])

    def test_native_workflow_rejection_is_judged_by_type_not_message(self):
        """Only FirmwareRpc's own error type releases the gate.

        Any other failure carrying the same text is a transport failure whose
        request may still have arrived, so the reservation stays non-terminal.
        """
        rpc = Mock()
        def call(board, service, method, args=None):
            if method == 'ListSkills':
                return {'ok': {'value': [{'package_id': 'atomic', 'metadata': {'skill_id': 'Navigation', 'version': 2}}]}}
            if method == 'InFlightWorkflowStatus':
                return {'current_none': {}}
            if method == 'CreateWorkflow':
                raise RuntimeError('firmware_error: proxy rewrote the reply')
            self.fail('an unconfirmed CreateWorkflow must not submit or query a workflow')
        rpc.call.side_effect = call
        skills = NativeSkills(rpc)

        with self.assertRaisesRegex(RuntimeError, 'proxy rewrote the reply'):
            skills.call('skills.start', {'action_id': 'lookalike', 'skill': 'Navigation', 'instruction': {'operation': 'navigateTo'}})

        self.assertEqual('unknown', skills.jobs['lookalike']['state'])
        with self.assertRaisesRegex(RuntimeError, 'restarted'):
            skills.call('skills.status', {'action_id': 'lookalike'})
        with self.assertRaisesRegex(RuntimeError, 'restarted'):
            skills.call('skills.start', {'action_id': 'after', 'skill': 'Navigation', 'instruction': {}})

    def test_native_workflow_create_transport_timeout_remains_ambiguous(self):
        rpc = Mock()
        def call(board, service, method, args=None):
            if method == 'ListSkills':
                return {'ok': {'value': [{'package_id': 'atomic', 'metadata': {'skill_id': 'Navigation', 'version': 2}}]}}
            if method == 'InFlightWorkflowStatus':
                return {'current_none': {}}
            if method == 'CreateWorkflow':
                raise TimeoutError('response_lost_after_submit')
            self.fail('a CreateWorkflow transport timeout must not continue')
        rpc.call.side_effect = call
        skills = NativeSkills(rpc)

        with self.assertRaisesRegex(TimeoutError, 'response_lost_after_submit'):
            skills.call('skills.start', {'action_id': 'ambiguous', 'skill': 'Navigation', 'instruction': {'operation': 'navigateTo'}})

        self.assertEqual('unknown', skills.jobs['ambiguous']['state'])
        with self.assertRaisesRegex(RuntimeError, 'outcome_unknown'):
            skills.call('skills.status', {'action_id': 'ambiguous'})
        with self.assertRaisesRegex(RuntimeError, 'outcome_unknown'):
            skills.call('skills.start', {'action_id': 'retry', 'skill': 'Navigation', 'instruction': {}})
