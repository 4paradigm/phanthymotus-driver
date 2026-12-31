"""Y1-specific conversion from the factory ROS planar twist to body axes."""
from copy import deepcopy
import math
import time
import unittest

from cards import LocoStatePlugin
from telemetry import source_timing
from test_adapters import MappingWorker


def sample(yaw=math.pi / 2):
    return {
        'source': 'ros-adapter', 'header': {'frame_id': 'odom'}, 'child_frame_id': 'base_link',
        'timing': source_timing({'source_stamp_ns': time.time_ns()}),
        'pose': {'pose': {'orientation': {'x': 0., 'y': 0., 'z': math.sin(yaw / 2),
                                          'w': math.cos(yaw / 2)}}},
        'twist': {'twist': {'linear': {'x': -.1, 'y': .2}, 'angular': {'z': -.3}}},
        'localization': {'source_state': 'running', 'header': {'frame_id': 'map'},
                         'pose': {'orientation': {'x': 0., 'y': 0., 'z': 0., 'w': 1.}}},
    }


def card_for(raw, frame=None):
    config = {} if frame is None else {'ros_twist_frame': frame}
    return LocoStatePlugin(config, 'test', MappingWorker({'chassis.odometry': raw}), None)


class Y1OdometryTests(unittest.TestCase):
    def test_deployed_config_selects_factory_odom_conversion(self):
        from pathlib import Path
        import yaml
        plugins = yaml.safe_load((Path(__file__).resolve().parents[1] / 'config.yaml').read_text())['plugins']
        worker = MappingWorker({'chassis.odometry': sample()})
        state = LocoStatePlugin(plugins['loco_state'], 'test', worker, None)
        feedback = state._read()
        self.assertAlmostEqual(.2, feedback['twist'][0])
        self.assertAlmostEqual(.1, feedback['twist'][1])

    def test_missing_frame_setting_matches_explicit_odom_on_rotated_chassis(self):
        raw = sample(-math.pi / 2)
        default = card_for(raw)._read()
        explicit = card_for(raw, 'odom')._read()
        self.assertEqual(default['twist'], explicit['twist'])
        self.assertAlmostEqual(default['twist'][0], -.2)
        self.assertAlmostEqual(default['twist'][1], -.1)
        self.assertEqual(default['vendor']['twist_conversion']['input_frame'], 'odom')

    def test_same_sample_heading_rotates_xy_once_preserving_vendor_and_display_pose(self):
        raw = sample()
        original = deepcopy(raw)
        card = card_for(raw)
        result = card._last = card._read()
        self.assertEqual(result['frame'], 'body')
        self.assertAlmostEqual(result['twist'][0], .2)
        self.assertAlmostEqual(result['twist'][1], .1)
        self.assertEqual(result['twist'][2:], [None, None, None, -.3])
        self.assertEqual(raw, original)
        self.assertEqual(result['vendor']['twist'], original['twist'])
        self.assertEqual(result['vendor']['pose'], original['pose'])
        # Fixture omits position, so normalized motus_slam/1 pose fails closed to None.
        self.assertIsNone(result['pose'])
        state = card.dispatch('info', {})
        self.assertEqual(state['ros_twist_frame'], 'odom')
        self.assertAlmostEqual(state['twist_conversion']['odom_yaw_used_rad'], math.pi / 2)
        self.assertEqual(state['display']['frame_id'], 'map')
        self.assertAlmostEqual(state['display']['yaw_rad'], 0.)
        self.assertAlmostEqual(state['display']['velocity_body_mps']['x'], .2)
        self.assertEqual(state['odom_clock']['stamp_source'], 'robot')
        self.assertEqual(state['odom_clock']['clock_status'], 'source_unverified')
        self.assertEqual(state['odom_clock']['stamp_skew_ms'],
                         raw['timing']['receipt_stamp_ns'] // 1_000_000 - result['stamp_ms'])
        self.assertFalse(state['source_timing']['clock_mapping']['verified'])

    def test_roundtrip_for_reverse_lateral_and_turning(self):
        for angle in (0., -.653, math.pi, -math.pi / 2, 2.456):
            raw = sample(angle)
            vx, vy = -.23, -.065
            c, s = math.cos(angle), math.sin(angle)
            raw['twist']['twist']['linear'] = {'x': vx*c - vy*s, 'y': vx*s + vy*c}
            with self.subTest(angle=angle):
                twist = card_for(raw)._read()['twist']
                self.assertAlmostEqual(vx, twist[0])
                self.assertAlmostEqual(vy, twist[1])

    def test_no_rotation_for_body_or_another_backend(self):
        for source, setting in [('ros-adapter', 'body'), ('sdk', None), ('sdk', 'odom')]:
            with self.subTest(source=source, setting=setting):
                result = card_for(dict(sample(), source=source), setting)._read()
                self.assertEqual(result['twist'], [-.1, .2, None, None, None, -.3])
                self.assertEqual(result['vendor']['twist_conversion']['input_frame'], 'body')
        with self.assertRaisesRegex(ValueError, 'ros_twist_frame'):
            card_for({}, 'guess')

    def test_bad_wheel_orientation_does_not_fall_back_to_slam_or_zero(self):
        for q in (None, {}, dict(x=0, y=0, z=0, w=0), dict(x=0, y=0, z=0, w=True),
                  dict(x=0, y=0, z=math.nan, w=1), dict(x=0, y=0, z=1, w=1),
                  dict(x=0, y=math.sqrt(.5), z=0, w=math.sqrt(.5))):
            raw = sample()
            raw['pose']['pose']['orientation'] = q
            with self.subTest(q=q), self.assertRaisesRegex(ValueError, 'odom_invalid_orientation'):
                card_for(raw)._read()

    def test_unexpected_frames_or_missing_planar_axis_cannot_generate_body_velocity(self):
        for changes in ({'header': {}}, {'header': {'frame_id': 'map'}}, {'child_frame_id': 'laser'}):
            with self.subTest(changes=changes), self.assertRaisesRegex(ValueError, 'odom_unexpected_frames'):
                card_for({**sample(), **changes})._read()
        for vy in (None, True, math.inf):
            raw = sample()
            raw['twist']['twist']['linear']['y'] = vy
            with self.subTest(vy=vy), self.assertRaisesRegex(ValueError, 'odom_incomplete_planar_velocity'):
                card_for(raw)._read()
