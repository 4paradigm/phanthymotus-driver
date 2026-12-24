"""Arm kinematics from the URDF: forward and inverse, with no hardware."""
import math
import unittest
from pathlib import Path

from carton_kinematics import (ARM, ArmModel, left_raw_to_symmetric_deg, mirror_signs,
                               right_raw_to_symmetric_deg, symmetric_deg_to_left_raw, symmetric_deg_to_right_raw)

URDF = (Path(__file__).resolve().parent.parent / 'resource' / 'cruzr_y1.urdf').read_text(encoding='utf-8')


class KinematicsTests(unittest.TestCase):
    def setUp(self):
        self.left = ArmModel(URDF, 'left')
        self.right = ArmModel(URDF, 'right')

    def test_the_chain_is_the_seven_arm_joints_after_the_lift(self):
        self.assertEqual(('prismatic_joint',) + ARM['left'], ('prismatic_joint',) + tuple(self.left.names))
        self.assertEqual(7, len(self.left.limits) - 1)
        self.assertTrue(all(low < 0 < high or low < high for low, high in self.left.limits))

    def test_forward_kinematics_places_the_wrist_in_front_of_the_shoulder(self):
        straight = [0.0] * 7
        position = self.left.position(straight, 0.0)
        self.assertGreater(position[0], 0.3)
        self.assertGreater(position[1], 0.0)
        lifted = self.left.position(straight, 0.3)
        self.assertAlmostEqual(position[2] + 0.3, lifted[2], places=6)
        self.assertAlmostEqual(position[0], lifted[0], places=6)

    def test_inverse_kinematics_round_trips_a_forward_position(self):
        seed = [0.3, -0.4, 0.2, -0.8, 0.1, 0.2, 0.3]
        target = self.left.position(seed, -0.1)
        solution = self.left.inverse(target, -0.1)
        self.assertIsNotNone(solution)
        reached = self.left.position(solution, -0.1)
        for a, b in zip(reached, target):
            self.assertAlmostEqual(a, b, places=3)
        for value, (low, high) in zip(solution, self.left.limits[1:]):
            self.assertTrue(low - 1e-9 <= value <= high + 1e-9)

    def test_both_arms_reach_a_point_in_front_of_the_robot(self):
        for model, y in ((self.left, 0.25), (self.right, -0.25)):
            target = (0.45, y, 0.35)
            solution = model.inverse(target, 0.0)
            self.assertIsNotNone(solution, (model.names[0], target))
            reached = model.position(solution, 0.0)
            for a, b in zip(reached, target):
                self.assertAlmostEqual(a, b, places=3)

    def test_an_unreachable_target_is_refused_not_forced(self):
        self.assertIsNone(self.left.inverse((3.0, 0.0, 0.0), 0.0, iterations=200))
        self.assertIsNone(self.left.inverse((0.5, 2.0, 0.0), 0.0, iterations=200))

    def test_mirror_signs_convert_between_raw_and_symmetric_angles(self):
        signs = mirror_signs(URDF)
        self.assertEqual(7, len(signs))
        self.assertTrue(all(sign in (-1.0, 1.0) for sign in signs))
        raw = [0.4, -0.3, 0.2, -1.0, 0.5, -0.2, 0.6]
        symmetric = left_raw_to_symmetric_deg(raw)
        for a, b in zip(symmetric_deg_to_left_raw(symmetric), raw):
            self.assertAlmostEqual(a, b, places=9)
        right_raw = symmetric_deg_to_right_raw(symmetric, signs)
        for value, expected in zip(right_raw_to_symmetric_deg(right_raw, signs), symmetric):
            self.assertAlmostEqual(expected, value, places=9)


if __name__ == '__main__':
    unittest.main()
