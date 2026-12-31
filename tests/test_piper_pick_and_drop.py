"""Exercise the tabletop action through the Driver bundle with a fake arm."""
import tempfile
import sys
import math
from types import SimpleNamespace
import unittest
from unittest.mock import Mock, patch

from agilex.piper.moveit_planner import MoveItPlanner, positions_only
from agilex.piper.pick_inputs import PickInputs

from agilex.piper.device import build_plugins
from common.vendor_runtime import DriverBundle
from test_piper_intent import IntentDriver


class PickAndDropTests(unittest.TestCase):
    def setUp(self):
        temp = tempfile.TemporaryDirectory()
        self.addCleanup(temp.cleanup)
        config = {
            'data_dir': temp.name, 'can_interface': 'can_a',
            'intent_control': {'tcp_verified': True, 'tcp_offset_mm_deg': [0] * 6},
            'pick_and_drop': {
                'arm': 'left', 'can_interface': 'can_a', 'camera_topic': '/ext_camera/overhead/rgb',
                'image_size_px': [320, 240],
                'image_to_block_top_xy_mm': [1, 0, 100, 0, 1, -100, 0, 0, 1],
                'workspace_xy_mm': [100, 330, -100, 100], 'heights_mm': [50, 52, 200],
                'tool_rpy_deg': [180, 0, 90], 'block_grasp': [40, 20, .1, 30],
                'moveit': {'group': 'arm', 'planning_frame': 'base_link', 'tool_link': 'link6',
                           'touch_links': ['finger'], 'payload_size_mm': [20, 20, 20],
                           'payload_pose_mm_deg': [0, 0, 100, 0, 0, 0]},
            },
        }
        self.plugins = build_plugins(config, 'piper_test', None)
        self.runtime = self.plugins[0]
        self.card = next(p for p in self.plugins if p.get_tools()[0]['name'] == 'pick_and_drop')
        self.bundle = DriverBundle(self.plugins)
        self.runtime.factory = IntentDriver
        self.runtime.motion_enabled = True
        self.addCleanup(self.runtime.stop)
        self.addCleanup(self.card.stop)
        self.arm = self.runtime.connected()
        self.arm.get_gripper = Mock(return_value=SimpleNamespace(
            enabled=True, error_code=0, width_mm=20, effort_nm=.2))
        self.red = {'object_id': 'sample:red', 'color': 'red', 'center_px': [100, 100]}
        self.observation = {'input_topic': '/ext_camera/overhead/rgb', 'image_size_px': [320, 240],
                            'object': self.red, 'objects': [self.red]}
        self.card.scene.resolve_object = Mock(return_value=self.observation)
        self.card.inputs.verify = Mock()
        self.events = []
        self.joints = (0.,) * 6
        self.card.inputs.measured_joints = Mock(side_effect=lambda *args: self.joints)
        self.payloads = []

        def plan(start, goal, *, straight, payload):
            self.events.append(('plan', straight, payload is not None))
            self.payloads.append((start, goal))
            end = (start[0] + .1, *start[1:])
            return [(0., start), (.1, end)]

        def execute(runtime, trajectory):
            self.events.append('trajectory')
            self.joints = trajectory[-1][1]

        for mocked in (
            patch('agilex.piper.pick_and_drop.checked_state',
                  side_effect=lambda *a, **kw: SimpleNamespace(joints_deg=self.joints)),
            patch('agilex.piper.pick_and_drop.MoveItPlanner', return_value=SimpleNamespace(plan=plan, check_scene=lambda: None)),
            patch('agilex.piper.pick_and_drop.execute_trajectory', side_effect=execute),
        ):
            mocked.start()
            self.addCleanup(mocked.stop)

    def call(self, action, **kwargs):
        return self.bundle.dispatch('pick_and_drop', {'action': action, **kwargs})

    def preview(self, x=250, y=60):
        return self.call('preview_placement', object_id='sample:red', x_mm=x, y_mm=y)

    def test_base_xy_is_the_drop_target_and_execution_uses_preview(self):
        preview = self.preview()
        self.assertEqual(preview['pick_xy_mm'], (200., 0.))
        self.assertEqual(preview['drop_tcp_pose_mm_deg'], (250., 60., 52., 180., 0., 90.))
        self.assertEqual(preview['frame_id'], 'base_link')
        with patch.object(self.runtime, 'dispatch_sync',
                          side_effect=lambda action, args: self.events.append(args['width_mm'])) as dispatch:
            with self.assertRaisesRegex(ValueError, 'Confirm'):
                self.call('execute', preview_id=preview['preview_id'])
            dispatch.assert_not_called()
            result = self.call('execute', preview_id=preview['preview_id'], confirm_motion=True)
        self.assertEqual(result['state'], 'completed')
        self.assertEqual(self.events, [
            ('plan', False, False), ('plan', True, False),
            40., 'trajectory', 'trajectory', 20.,
            ('plan', True, True), ('plan', False, True), ('plan', True, True), ('plan', True, True),
            'trajectory', 'trajectory', 'trajectory', 40., 'trajectory'])
        self.assertEqual(self.payloads[2][0][0], .2)
        self.assertEqual(self.payloads[4][1][:3], (250., 60., 52.))
        self.assertFalse(self.runtime.gate.locked())

    def test_occupied_and_expired_targets_are_rejected(self):
        self.observation['objects'].append(
            {'object_id': 'sample:blue', 'color': 'blue', 'center_px': [150, 160]})
        with self.assertRaisesRegex(ValueError, 'too close'):
            self.preview()
        self.observation['objects'].pop()
        preview = self.preview()
        self.card.scene.resolve_object.side_effect = ValueError('The observation expired.')
        with patch.object(self.runtime, 'dispatch_sync') as dispatch:
            with self.assertRaisesRegex(ValueError, 'expired'):
                self.call('execute', preview_id=preview['preview_id'], confirm_motion=True)
            dispatch.assert_not_called()

    def test_failed_grasp_prevents_transfer(self):
        self.arm.get_gripper.return_value.effort_nm = 0
        preview = self.preview()
        with patch.object(self.runtime, 'dispatch_sync') as dispatch:
            with self.assertRaisesRegex(RuntimeError, 'grasp: .*did not confirm'):
                self.call('execute', preview_id=preview['preview_id'], confirm_motion=True)
        self.assertEqual(dispatch.call_count, 2)
        self.assertEqual(len(self.payloads), 2)
        self.assertFalse(self.runtime.gate.locked())

    def test_rectangular_grasp_uses_short_side_and_reports_yaw(self):
        self.runtime.config['pick_and_drop']['rectangle_grasp'] = [0, 5, .25]
        self.red['rectangle_px'] = [[65, 90], [135, 90], [135, 110], [65, 110]]
        preview = self.preview()
        self.assertEqual(preview['grasp_span_mm'], 20.)
        self.assertEqual(preview['grasp_mm'], 19.75)
        self.assertEqual(preview['tool_yaw_deg'], 90.)
        self.assertEqual(preview['pick_tcp_pose_mm_deg'][-1], 90.)
        self.assertEqual(preview['path_mode'], 'moveit')

    def test_rectangular_grasp_rejects_oversize_and_uncertain_outline(self):
        self.runtime.config['pick_and_drop']['rectangle_grasp'] = [0, 5, .25]
        self.red['rectangle_px'] = [[65, 80], [135, 80], [135, 120], [65, 120]]
        with self.assertRaisesRegex(ValueError, 'too wide'):
            self.preview()
        self.red['rectangle_px'] = None
        with self.assertRaisesRegex(ValueError, 'rectangular top'):
            self.preview()

    def test_place_planning_failure_does_not_release_the_object(self):
        planner = SimpleNamespace(check_scene=lambda: None, plan=Mock(side_effect=[
            [(0., self.joints), (.1, self.joints)],
            [(0., self.joints), (.1, self.joints)],
            RuntimeError('No collision-free plan'),
        ]))
        preview = self.preview()
        with patch('agilex.piper.pick_and_drop.MoveItPlanner', return_value=planner):
            with patch.object(self.runtime, 'dispatch_sync') as dispatch:
                with self.assertRaisesRegex(RuntimeError, 'plan_place: object may be held'):
                    self.call('execute', preview_id=preview['preview_id'], confirm_motion=True)
        self.assertEqual([call.args[1]['width_mm'] for call in dispatch.call_args_list], [40., 20.])
        self.assertIsNotNone(planner.plan.call_args.kwargs['payload'])

    def test_planner_trajectory_joint_order_is_normalized(self):
        names = [f'joint{i}' for i in range(6, 0, -1)]
        points = [SimpleNamespace(positions=[0.] * 6),
                  SimpleNamespace(positions=[0.] * 5 + [.02])]
        result = positions_only(SimpleNamespace(joint_names=names, points=points), [0.] * 6)
        self.assertGreater(result[-1][0], .05)
        self.assertGreater(result[-1][1][0], 0)
        self.assertEqual(result[-1][1][1:], (0.,) * 5)

    def test_retimed_path_rejects_a_collision_between_waypoints(self):
        service = SimpleNamespace(Request=lambda **kw: SimpleNamespace(**kw))
        planner = MoveItPlanner(None, {'group': 'arm'}, lambda: None)
        original = SimpleNamespace(joint_state=SimpleNamespace(position=[0.] * 6),
                                   attached_collision_objects=['payload'])
        checked = []

        def responses(_, name, requests):
            self.assertEqual(name, '/check_state_validity')
            for request in requests:
                self.assertEqual(request.robot_state.attached_collision_objects, ['payload'])
                checked.append(request.robot_state.joint_state.position[0])
                yield SimpleNamespace(valid=len(checked) != 2)

        planner._responses = responses
        zero = (0.,) * 6
        goal = (1., *zero[1:])
        with patch.dict(sys.modules, {'moveit_msgs.srv': SimpleNamespace(GetStateValidity=service)}):
            with self.assertRaisesRegex(RuntimeError, 'trajectory sample'):
                planner._validate_polyline([(0., zero), (1., goal)], original)
        self.assertEqual(checked[0], 0.)
        self.assertGreater(checked[1], 0.)
        self.assertLess(checked[1], math.radians(1))

    def test_empty_workspace_skips_required_scene_objects(self):
        for config in ({}, {'required_collision_objects': []}):
            with self.subTest(config=config):
                planner = MoveItPlanner(None, config, lambda: None)
                planner._call = Mock()
                planner.check_scene()
                planner._call.assert_not_called()

    def test_requested_arm_and_clockwise_placement_rotation(self):
        arguments = dict(object_id='sample:red', x_mm=250, y_mm=60, rotation_deg=90)
        with self.assertRaisesRegex(ValueError, 'configured for the left arm'):
            self.call('preview_placement', arm='right', **arguments)
        preview = self.call('preview_placement', arm='left', **arguments)
        self.assertEqual(preview['pick_tcp_pose_mm_deg'][-1], 90.)
        self.assertEqual(preview['drop_tcp_pose_mm_deg'][-1], 0.)
        with patch.object(self.runtime, 'dispatch_sync'):
            result = self.call('execute', preview_id=preview['preview_id'], confirm_motion=True)
        self.assertEqual(result['rotation_deg'], 90.)
        self.assertEqual(self.payloads[4][1][-1], 0.)

    def test_three_streams_are_matched_to_scene_object(self):
        runtime = SimpleNamespace(topic='/arm/piper/rgb', config={'pick_and_drop': {
            'camera_topic': '/overhead/rgb', 'depth_topic': '/overhead/depth'}}, ros2=None)
        inputs = PickInputs(runtime)
        with patch.object(inputs, '_subscribe') as subscribe:
            inputs.bind({'input_topics': ['/overhead/rgb/objects', '/overhead/depth', '/overhead/rgb', '/arm/piper/state/joints']})
        subscribe.assert_called_once_with(('/overhead/rgb', '/overhead/depth', '/overhead/rgb/objects', '/arm/piper/state/joints'))
        inputs.node = object()
        inputs.topics = subscribe.call_args.args[0]
        stamp = SimpleNamespace(sec=123, nanosec=0)
        header = SimpleNamespace(stamp=stamp)
        inputs.receive(inputs.node, 'rgb', SimpleNamespace(format='jpeg', header=header, data=b'rgb'))
        inputs.receive(inputs.node, 'depth', SimpleNamespace(
            format='16UC1; compressedDepth zlib', header=header, data=b'depth'))
        target = {'timestamp_ms': 123000, 'input_topic': '/overhead/rgb',
                  'image_size_px': [320, 240], 'object': {'bbox_px': [150, 110, 20, 20]}}
        inputs.receive(inputs.node, 'objects', SimpleNamespace(
            data='{"timestamp":123.1,"latency_ms":100,"objects":[{"position":[0.9,0.9]}]}'))
        with self.assertRaisesRegex(RuntimeError, 'VOP detection'):
            inputs.verify(target)
        inputs.receive(inputs.node, 'objects', SimpleNamespace(
            data='{"timestamp":123.1,"latency_ms":100,"objects":[{"position":[0,0]}]}'))
        self.assertAlmostEqual(inputs.verify(target)['vop_skew_ms'], 0.)
        target['timestamp_ms'] += 1
        with self.assertRaisesRegex(RuntimeError, 'RGB frame'):
            inputs.verify(target)

    def test_world_inputs_return_nearest_compressed_depth_frame(self):
        inputs = PickInputs(SimpleNamespace(), {'front': '/front/rgb'})
        inputs.node = object()
        inputs.topics = ('/front/rgb', '/front/depth')
        for channel, milliseconds, encoding, payload in (
                ('rgb', 100, 'jpeg', b'rgb'),
                ('depth', 0, '16UC1; compressedDepth zlib', b'farther'),
                ('depth', 120, '16UC1; compressedDepth zlib', b'nearest')):
            header = SimpleNamespace(stamp=SimpleNamespace(sec=123, nanosec=milliseconds * 1_000_000))
            inputs.receive(inputs.node, channel, SimpleNamespace(format=encoding, header=header, data=payload))
        inputs.receive(inputs.node, 'objects', SimpleNamespace(
            data='{"timestamp":123.1,"objects":[{"position":[0,0]}]}'))
        target = {'timestamp_ms': 123100, 'input_topic': '/front/rgb',
                  'image_size_px': [320, 240], 'object': {'bbox_px': [150, 110, 20, 20]}}
        matched = inputs.verify(target, include_depth=True)
        self.assertEqual(matched['depth_payload'], b'nearest')
        self.assertEqual(matched['depth_skew_ms'], 20)

    def test_canvas_joints_validate_units_order_and_freshness(self):
        import json
        inputs = PickInputs(SimpleNamespace())
        inputs.node = object()
        doc = {'format': 'sensor/skeleton', 'position_unit': 'rad', 'timestamp_ms': 1000,
               'joints': [{'name': f'joint{i}', 'q': math.radians(i)} for i in range(6, 0, -1)]}
        inputs.receive(inputs.node, 'joints', SimpleNamespace(data=json.dumps(doc)))
        with patch('agilex.piper.pick_inputs.time.time', return_value=1.1):
            self.assertEqual(tuple(map(round, inputs.measured_joints())), (1, 2, 3, 4, 5, 6))
        with patch('agilex.piper.pick_inputs.time.time', return_value=1.6):
            with self.assertRaisesRegex(RuntimeError, 'stale'):
                inputs.measured_joints()

    def test_disagreeing_joint_input_refuses_to_plan_or_move(self):
        preview = self.preview()
        self.card.inputs.measured_joints.side_effect = None
        self.card.inputs.measured_joints.return_value = (2., 0., 0., 0., 0., 0.)
        with patch.object(self.runtime, 'dispatch_sync') as dispatch:
            with self.assertRaisesRegex(RuntimeError, 'Canvas joints.*disagree'):
                self.call('execute', preview_id=preview['preview_id'], confirm_motion=True)
        dispatch.assert_not_called()
        self.assertEqual(self.payloads, [])

    def test_world_preview_and_execute_use_selected_arm(self):
        import json
        from pathlib import Path

        config = self.runtime.config['pick_and_drop']
        path = Path(self.runtime.data_dir) / 'dual_world.json'
        world_from_front = [[1, 0, 0, 0], [0, -1, 0, 0], [0, 0, -1, 500], [0, 0, 0, 1]]
        def base(x):
            return [[1, 0, 0, x], [0, 1, 0, 0], [0, 0, 1, 0], [0, 0, 0, 1]]
        path.write_text(json.dumps({
            'sources': {'front': '/piper_front/piper/camera/live',
                        'left_joints': '/piper_a/piper/state/joints', 'right_joints': '/piper_b/piper/state/joints'},
            'world_from_front': world_from_front,
            'world_from_base': {'left': base(-300), 'right': base(300)},
            'cameras': {'front': {'size': [320, 240], 'K': [[500, 0, 160], [0, 500, 120], [0, 0, 1]],
                                  'D': [0, 0, 0, 0, 0]}},
        }))
        from agilex.piper.world_pick import WorldProfile
        world_config = {
            **self.runtime.config,
            'pick_and_drop': {
                **config, 'world_profile': str(path), 'arm': 'left',
                'arms': {
                    side: {'can_interface': f'can_{suffix}', 'data_dir': str(path.parent / suffix),
                           'intent_control': self.runtime.config['intent_control'],
                           'moveit': {**config['moveit'], 'namespace': side}}
                    for side, suffix in (('left', 'a'), ('right', 'b'))
                },
            },
        }
        hardware_bundle = DriverBundle(build_plugins(world_config, 'piper_test', None))
        self.addCleanup(hardware_bundle.stop_all)
        definitions = {tool['name']: tool for tool in hardware_bundle.get_all_tools()}
        self.assertEqual(definitions['joints']['topic_out'][0]['topic'], '/piper_a/piper/state/joints')
        self.assertEqual(definitions['pick_other_joints']['topic_out'][0]['topic'], '/piper_b/piper/state/joints')
        self.assertEqual([port['format'] for port in definitions['pick_and_drop']['topic_in']],
                         ['image/jpeg', 'image/depth-zlib', 'data/json', 'sensor/skeleton', 'sensor/skeleton'])
        self.card.profile = WorldProfile(path)
        intrinsics = dict(width=320, height=240, fx=500, fy=500, ppx=160, ppy=120,
                          coeffs=[0] * 5, model='none')
        config.update(workspace_xy_mm=[-400, 400, -200, 200], block_top_world_z_mm=0.,
                      front_rgbd_calibration=dict(
                          version=2, depth_aligned_to='depth', depth_scale_m=.001,
                          serial_number='test-camera', session_id='commissioned',
                          rgb_intrinsics=intrinsics, depth_intrinsics=intrinsics,
                          depth_to_color=dict(rotation=[1, 0, 0, 0, 1, 0, 0, 0, 1], translation=[0, 0, .001])))
        import numpy as np
        alignment = patch('agilex.piper.world_pick.align_depth')
        align = alignment.start()
        self.addCleanup(alignment.stop)
        align.return_value = np.full((240, 320), 494, dtype='<u2')
        self.card.inputs.verify.return_value = {'depth_payload': b'test-depth'}
        self.observation['input_topic'] = '/piper_front/piper/camera/live'
        left = Mock()
        self.card.arms = {'left': left, 'right': self.runtime}
        preview = self.call('preview_placement', object_id='sample:red', arm='right', x_mm=250, y_mm=60)
        self.assertEqual(preview['frame_id'], 'world')
        self.assertAlmostEqual(preview['pick_xy_mm'][0], -59.4)
        self.assertAlmostEqual(preview['measured_block_top_z_mm'], 5.)
        self.assertAlmostEqual(preview['pick_tcp_pose_mm_deg'][2], 55.)
        self.card.inputs.verify.assert_called_with(self.observation, include_depth=True)
        align.assert_called_with(b'test-depth', config['front_rgbd_calibration'])
        align.return_value.fill(0)
        with self.assertRaisesRegex(ValueError, 'No reliable aligned depth'):
            self.call('preview_placement', object_id='sample:red', arm='right', x_mm=250, y_mm=60)
        align.return_value.fill(494)
        self.assertEqual(preview['drop_xy_mm'], (250., 60.))
        self.assertEqual(preview['base_tcp_poses_mm_deg']['drop_tcp_pose_mm_deg'][:3], (-50., 60., 52.))
        config['workspace_xy_mm'] = [-400, 700, -200, 200]
        preview = self.call('preview_placement', object_id='sample:red', arm='right', x_mm=250, y_mm=60)
        with patch.object(self.runtime, 'dispatch_sync') as dispatch:
            result = self.call('execute', preview_id=preview['preview_id'], confirm_motion=True)
        self.assertEqual(result['frame_id'], 'world')
        self.assertEqual(result['drop_xy_mm'], (250., 60.))
        self.assertEqual(self.payloads[4][1][:3], (-50., 60., 52.))
        self.assertEqual(dispatch.call_count, 3)
        left.connected.assert_not_called()
        self.assertTrue(all(call.args == ('right',) for call in self.card.inputs.measured_joints.call_args_list))
        self.card.arms = {}
