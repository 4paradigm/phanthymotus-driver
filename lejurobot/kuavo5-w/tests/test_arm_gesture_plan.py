"""Pure Kuavo gesture geometry checks. No ROS or robot connection is used."""
from __future__ import annotations

import copy
import hashlib
import math
from pathlib import Path
import sys
import unittest
import xml.etree.ElementTree as ET


DRIVER = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(DRIVER))

import arm_gesture as gestures
from kuavo_teleop.model import BODY_NAMES, HEAD_NAMES, PreviewModel, quaternion_matrix


class ArmGesturePlanTests(unittest.TestCase):
    def test_interpolation_is_monotone_speed_bounded_and_has_smooth_ends(self):
        ratio = gestures.motion_ratio
        self.assertEqual(gestures.PEAK_INTERPOLATION_RATE, 15/8)
        self.assertEqual((ratio(0.), ratio(.5), ratio(1.)), (0., .5, 1.))
        step = 1e-4
        # Position and rate are affine in the two coefficients, so their
        # extrema at a given phase occur at the corners of the allowed range.
        for pair in ((0., 0.), (4., 0.), (0., 4.), (4., 4.)):
            with self.subTest(coefficients=pair):
                self.assertEqual((ratio(0., *pair), ratio(1., *pair)), (0., 1.))
                for i in range(10000):
                    a, b = ratio(i * step, *pair), ratio((i + 1) * step, *pair)
                    rate = gestures.motion_rate((i + .5) * step, *pair)
                    self.assertGreaterEqual(b - a, -1e-12)
                    self.assertGreaterEqual(rate, 0.)
                    self.assertLessEqual(rate, gestures.PEAK_INTERPOLATION_RATE)
                    self.assertAlmostEqual(rate, (b - a) / step, places=6)
                for boundary, sign, accel in ((0., 1., pair[0]), (1., -1., -pair[1])):
                    self.assertEqual(gestures.motion_rate(boundary, *pair), 0.)
                    a, b, c = [ratio(boundary + sign * step * i, *pair) for i in range(3)]
                    self.assertAlmostEqual((c - 2*b + a) / step**2, accel, delta=.007)

    def setUp(self):
        self.urdf = (DRIVER / 'resource/kuavo5w_model.urdf').read_text()
        self.model = PreviewModel(urdf=self.urdf)
        self.snapshot = {
            'urdf': self.urdf, 'model_sha256': self.model.sha256, 'q': [0.] * 20,
            'joint_names': list(BODY_NAMES) + list(gestures.JOINT_NAMES) + list(HEAD_NAMES)}
        self.bounds = [self.model.limits[name] for name in gestures.JOINT_NAMES]

    def run_plan(self, action, **args):
        return gestures.plan(action, args, snapshot=self.snapshot, bounds=self.bounds)

    def replace_urdf(self, change):
        root = ET.fromstring(self.urdf)
        change(root)
        self.snapshot['urdf'] = ET.tostring(root, encoding='unicode')
        self.snapshot['model_sha256'] = hashlib.sha256(self.snapshot['urdf'].encode()).hexdigest()

    def test_all_actions_produce_finite_bounded_targets_and_explicit_validation_limits(self):
        before = copy.deepcopy(self.snapshot)
        for action in gestures.ACTIONS:
            with self.subTest(action=action):
                result = self.run_plan(action)
                self.assertEqual(result['action'], action)
                self.assertEqual(result['speed'], .3)
                self.assertEqual(result['runtime_urdf_sha256'], self.model.sha256)
                self.assertEqual(result['eef_frame'], 'base_link')
                self.assertFalse(result['collision_checked'])
                self.assertFalse(result['hardware_validated'])
                self.assertEqual(result['joint_names'], list(gestures.JOINT_NAMES))
                for waypoint in result['waypoints']:
                    self.assertEqual(len(waypoint['positions_rad']), 14)
                    self.assertGreaterEqual(waypoint['hold_s'], 0.)
                    self.assertLessEqual(waypoint['hold_s'], .2)
                    for value, (lower, upper) in zip(waypoint['positions_rad'], self.bounds):
                        self.assertTrue(math.isfinite(value))
                        self.assertLessEqual(lower, value)
                        self.assertLessEqual(value, upper)
                    for side in ('left', 'right'):
                        pose = waypoint['eef_base'][side]
                        self.assertEqual(len(pose), 7)
                        self.assertTrue(all(math.isfinite(value) for value in pose))
                        self.assertAlmostEqual(sum(value * value for value in pose[3:]), 1.)
        self.assertEqual(self.snapshot, before)

    def test_only_display_poses_and_final_targets_have_a_stable_arrival_hold(self):
        display_actions = {'salute', 'raise', 'high_five', 'arms_out', 'reset'}
        for action in gestures.ACTIONS:
            with self.subTest(action=action):
                points = self.run_plan(action, cycles=5)['waypoints']
                self.assertEqual(points[-1]['hold_s'], .2)
                for point in points[:-1]:
                    expected = .2 if point['label'] == action and action in display_actions else 0.
                    self.assertEqual(point['hold_s'], expected, point['label'])
                if action in ('welcome', 'shake_hands'):
                    self.assertEqual(sum(point['hold_s'] for point in points), .2)

    def test_elbow_reversals_match_angular_acceleration_without_altering_targets_or_holds(self):
        for action in ('welcome', 'shake_hands'):
            for side, cycles in (('left', 1), ('right', 2), ('both', 5)):
                with self.subTest(action=action, side=side, cycles=cycles):
                    speed = .73
                    points = self.run_plan(action, side=side, cycles=cycles, speed=speed)['waypoints']
                    original = copy.deepcopy(points)
                    poses = [self.snapshot['q'][4:18]] + [p['positions_rad'] for p in points]
                    deltas = [[b-a for a, b in zip(p, q)] for p, q in zip(poses, poses[1:])]
                    frames_per_rad = gestures.PEAK_INTERPOLATION_RATE / speed * 60
                    durations = [math.ceil(max(map(abs, d)) * frames_per_rad) / 60 for d in deltas]
                    profile = gestures.turnaround_accelerations(points, durations)
                    self.assertEqual(points, original)
                    self.assertEqual(len(profile), len(points))
                    self.assertEqual(profile[0], (0., 0.))
                    self.assertEqual(profile[-1], (0., 0.))
                    self.assertEqual(profile[1][0], 0.)
                    self.assertEqual(profile[-2][1], 0.)
                    for i in range(1, 2 * cycles):
                        end, start = profile[i][1], profile[i+1][0]
                        self.assertTrue(0 < end <= 4 and 0 < start <= 4)
                        for a, b in zip(deltas[i], deltas[i+1]):
                            self.assertAlmostEqual(-a * end / durations[i]**2,
                                                   b * start / durations[i+1]**2)

    def test_turnarounds_skip_non_swing_labels_holds_and_non_reversing_motion(self):
        original = self.run_plan('welcome', cycles=1)['waypoints']
        for change in ('custom', 'different_gesture', 'hold', 'shoulder', 'same_direction'):
            with self.subTest(change=change):
                points = copy.deepcopy(original)
                if change == 'custom':
                    points[1]['label'] = 'custom'
                elif change == 'different_gesture':
                    points[2]['label'] = 'shake_1_2'
                elif change == 'hold':
                    points[1]['hold_s'] = .2
                elif change == 'shoulder':
                    points[1]['positions_rad'][7] += .1
                else:
                    points[2]['positions_rad'][10] = points[1]['positions_rad'][10] + .1
                self.assertEqual(gestures.turnaround_accelerations(points, [1.] * 4), [(0., 0.)] * 4)

    def test_left_and_right_targets_have_mirrored_fk_positions_and_orientations(self):
        signs = (1., -1., 1.)
        for action in gestures.ACTIONS:
            if action == 'reset':
                continue
            left = self.run_plan(action, side='left', salute_side='left')
            right = self.run_plan(action, side='right', salute_side='right')
            for a, b in zip(left['waypoints'], right['waypoints']):
                with self.subTest(action=action, phase=a['label']):
                    self.assertEqual(a['label'], b['label'])
                    p, q = a['eef_base']['left'], b['eef_base']['right']
                    for x, y, sign in zip(p[:3], q[:3], signs):
                        self.assertAlmostEqual(y, sign * x, places=8)
                    rm, rn = quaternion_matrix(p[3:]), quaternion_matrix(q[3:])
                    for i in range(3):
                        for j in range(3):
                            self.assertAlmostEqual(rn[i][j], signs[i] * rm[i][j] * signs[j], places=8)

    def test_named_poses_match_the_intended_directions_in_kuavo_fk(self):
        _, points = self.model.forward('left', [0.] * 7)
        shoulder = points[0]
        target = {}
        for action in ('salute', 'raise', 'high_five', 'shake_hands', 'arms_out'):
            result = self.run_plan(action, side='left', salute_side='left')
            waypoint = next(p for p in result['waypoints'] if p['label'] == action)
            target[action] = waypoint['eef_base']['left']
        self.assertGreater(target['raise'][2] - shoulder[2], .45)
        self.assertGreater(target['salute'][2] - shoulder[2], .24)
        self.assertLess(abs(target['salute'][0] - shoulder[0]), .01)
        self.assertLess(target['salute'][1], shoulder[1])
        self.assertGreater(target['high_five'][0] - shoulder[0], .5)
        self.assertGreater(target['high_five'][2] - shoulder[2], .1)
        self.assertGreater(target['shake_hands'][0] - shoulder[0], .5)
        self.assertLess(target['shake_hands'][2], shoulder[2])
        self.assertGreater(target['arms_out'][1] - shoulder[1], .65)
        self.assertLess(abs(target['arms_out'][2] - shoulder[2]), .01)

    def test_welcome_moves_forearm_laterally_with_shoulders_and_wrists_fixed(self):
        for side, offset in (('left', 0), ('right', 7)):
            result = self.run_plan('welcome', side=side, cycles=3)
            waving = [p for p in result['waypoints'] if p['label'].startswith('wave_')]
            self.assertEqual(len(waving), 6)  # Two endpoints per cycle.
            fixed = result['waypoints'][0]['positions_rad'][offset:offset+7]
            for point in waving:
                q = point['positions_rad'][offset:offset+7]
                for index in (0, 1, 2, 4, 5, 6):
                    self.assertEqual(q[index], fixed[index])
            # Sample the whole elbow arc, rather than just its endpoint chord.
            a = waving[0]['positions_rad'][offset:offset+7]
            b = waving[1]['positions_rad'][offset:offset+7]
            positions = []
            for step in range(101):
                q = [x+(y-x)*step/100 for x, y in zip(a, b)]
                positions.append(self.model.forward(side, q)[0][:3])
            spans = [max(p[i] for p in positions)-min(p[i] for p in positions) for i in range(3)]
            self.assertLess(spans[0], .005)
            self.assertGreater(spans[1], .20)
            self.assertLess(spans[2], .02)

    def test_salute_has_level_upper_arm_and_returns_hand_toward_head_side(self):
        for side, offset, sign in (('left', 0, 1), ('right', 7, -1)):
            result = self.run_plan('salute', salute_side=side)
            target = next(p for p in result['waypoints'] if p['label'] == 'salute')
            pose, points = self.model.forward(side, target['positions_rad'][offset:offset+7])
            shoulder, elbow = points[0], points[3]
            upper = [x-y for x, y in zip(elbow, shoulder)]
            self.assertLess(abs(upper[2]), .025)
            self.assertGreater(sign*upper[1], .28)
            self.assertLess(abs(upper[0]), .01)
            self.assertLess(sign*pose[1], .25)
            self.assertGreater(sign*pose[1], .20)
            self.assertLess(abs(pose[0]-shoulder[0]), .01)
            self.assertGreater(pose[2]-shoulder[2], .30)
            # End-link distance to the neutral head yaw pivot still remains
            # positive. This checks the silhouette, not complete collisions.
            head_pivot = (.11075, 0., 1.40836)
            self.assertGreater(math.dist(pose[:3], head_pivot), .23)

    def test_unselected_arm_holds_measured_angles_and_normal_gestures_return_to_start(self):
        self.snapshot['q'][4:18] = [.1, .15, -.1, -.4, .1, .05, 0.,
                                    .1, -.15, .1, -.4, -.1, -.05, 0.]
        initial = self.snapshot['q'][4:18]
        for side, unselected in (('left', slice(7, 14)), ('right', slice(0, 7))):
            for action in ('salute', 'welcome', 'raise', 'shake_hands', 'high_five'):
                result = self.run_plan(action, side=side, salute_side=side)
                self.assertEqual(result['selected_sides'], [side])
                self.assertTrue(result['returns_to_start'])
                self.assertEqual(result['waypoints'][0]['label'], action)
                self.assertFalse({'prepare', 'recover', 'wave_center', 'handshake_center'} &
                                 {point['label'] for point in result['waypoints']})
                self.assertEqual(result['waypoints'][-1]['label'], 'return')
                self.assertEqual(result['waypoints'][-1]['positions_rad'], initial)
                for point in result['waypoints']:
                    self.assertEqual(point['positions_rad'][unselected], initial[unselected])

    def test_arms_out_holds_and_reset_returns_both_arms_to_kuavo_zero(self):
        out = self.run_plan('arms_out', side='both')
        self.assertTrue(out['holds_pose'])
        self.assertFalse(out['returns_to_start'])
        self.assertEqual(out['waypoints'][-1]['label'], 'arms_out')
        self.assertNotEqual(out['waypoints'][-1]['positions_rad'], [0.] * 14)
        reset = self.run_plan('reset', side='left')
        self.assertEqual(reset['selected_sides'], ['left', 'right'])
        self.assertEqual(reset['waypoints'][0]['positions_rad'], [0.] * 14)
        self.assertFalse(reset['holds_pose'])

    def test_runtime_joint_bounds_and_narrower_urdf_limits_are_enforced_without_clipping(self):
        self.bounds[0] = (-.5, .5)
        with self.assertRaisesRegex(ValueError, 'target_outside_runtime_limits:zarm_l1_joint'):
            self.run_plan('raise', side='left')
        self.bounds = [self.model.limits[name] for name in gestures.JOINT_NAMES]
        self.replace_urdf(lambda root: root.find("joint[@name='zarm_l2_joint']/limit").set('upper', '.2'))
        with self.assertRaisesRegex(ValueError, 'target_outside_runtime_limits:zarm_l2_joint'):
            self.run_plan('welcome', side='left')

    def test_arm_geometry_mismatch_is_rejected(self):
        for change in (
                lambda root: root.find("joint[@name='zarm_l2_joint']/axis").set('xyz', '0 1 0'),
                lambda root: root.find("joint[@name='zarm_l1_joint']/origin").set('xyz', '.01 .253 .227'),
                lambda root: root.find("joint[@name='zarm_r7_end_effector_joint']/origin").set('xyz', '0 0 -.19')):
            with self.subTest(change=change):
                self.replace_urdf(change)
                with self.assertRaisesRegex(ValueError, 'geometry_mismatch'):
                    self.run_plan('raise')

    def test_fk_uses_runtime_body_geometry_and_measured_body_posture(self):
        baseline = self.run_plan('welcome', side='left')
        self.snapshot['q'][:4] = [.1, -.1, .05, .3]
        self.replace_urdf(lambda root: root.find("joint[@name='waist_yaw_joint']/origin").set('xyz', '0 0 .1'))
        result = self.run_plan('welcome', side='left')
        runtime = PreviewModel(urdf=self.snapshot['urdf'])
        runtime.background_q = dict(zip(BODY_NAMES, self.snapshot['q'][:4]))
        self.assertNotEqual(result['waypoints'][0]['eef_base']['left'],
                            baseline['waypoints'][0]['eef_base']['left'])
        for waypoint in result['waypoints']:
            expected = runtime.forward('left', waypoint['positions_rad'][:7])[0]
            self.assertEqual(waypoint['eef_base']['left'], expected)

    def test_invalid_inputs_do_not_produce_a_plan(self):
        for args in ({'speed': True}, {'speed': .19}, {'speed': .81}, {'speed': float('nan')},
                     {'cycles': True}, {'cycles': 0}, {'cycles': 6}, {'cycles': '2'},
                     {'side': 'middle'}, {'side': []}, {'yaw': 20}):
            with self.subTest(args=args), self.assertRaises(ValueError):
                self.run_plan('welcome', **args)
        with self.assertRaisesRegex(ValueError, 'salute_requires_one_arm'):
            self.run_plan('salute', salute_side='both')
        with self.assertRaisesRegex(ValueError, 'unknown_arm_gesture'):
            self.run_plan('undefined')
        for snapshot in (None, {}, dict(self.snapshot, q=[0.] * 19),
                         dict(self.snapshot, q=[float('nan')] * 20),
                         dict(self.snapshot, joint_names=list(reversed(self.snapshot['joint_names']))),
                         dict(self.snapshot, model_sha256='wrong'), dict(self.snapshot, urdf='<invalid')):
            with self.subTest(snapshot=snapshot), self.assertRaises(ValueError):
                gestures.plan('raise', {}, snapshot=snapshot, bounds=self.bounds)
        for bounds in (None, self.bounds[:13], [(True, 1.)] * 14, [(0., 0.)] * 14,
                       [(float('nan'), 1.)] * 14):
            with self.subTest(bounds=bounds), self.assertRaises(ValueError):
                gestures.plan('raise', {}, snapshot=self.snapshot, bounds=bounds)

    def test_metadata_and_maximum_cycle_count_keep_a_bounded_waypoint_list(self):
        result = self.run_plan('welcome', side='both', cycles=5, speed=.2,
                               instance_id='card', _trace_id='trace', _tool_name='arm_gesture')
        self.assertEqual(result['speed'], .2)
        self.assertEqual(result['cycles'], 5)
        self.assertEqual(len(result['waypoints']), 12)
        previous, duration = self.snapshot['q'][4:18], 0.
        for waypoint in result['waypoints']:
            target = waypoint['positions_rad']
            distance = max(abs(a-b) for a, b in zip(previous, target))
            duration += math.ceil(distance * gestures.PEAK_INTERPOLATION_RATE / result['speed'] * 60) / 60
            duration += waypoint['hold_s']
            previous = target
        self.assertLess(duration, 105.)


if __name__ == '__main__':
    unittest.main()
