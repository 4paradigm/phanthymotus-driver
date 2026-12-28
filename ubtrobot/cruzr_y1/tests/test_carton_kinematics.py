"""Arm kinematics from the URDF: forward and inverse, with no hardware."""
import math
import unittest
from pathlib import Path

from carton_kinematics import (ARM, ArmModel, left_raw_to_symmetric_deg, mirror_signs, rotation_of,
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


# The pose the factory calls box handling preparation, in symmetric degrees as the arm card reports angles.
READY_DEG = (-90.33, -68.20, -126.89, -108.19, 17.10, -4.72, -40.28)


class OrientationTests(unittest.TestCase):
    """The wrist brought to a place with its orientation kept, as a clamp hanging from it needs."""

    def ready(self, side, signs):
        values = [math.radians(v) for v in READY_DEG]
        return values if side == 'left' else [v * s for v, s in zip(values, signs)]

    def test_the_wrist_is_brought_to_a_place_with_the_orientation_it_is_asked_for(self):
        # A carton 22 cm high on the floor: where a wrist goes for its clamp
        # to be above one of the carton's side walls, with the torso at -0.25 m.
        signs = mirror_signs(URDF)
        for side, turn in (('left', 1.0), ('right', -1.0)):
            with self.subTest(side=side):
                model = ArmModel(URDF, side)
                ready = self.ready(side, signs)
                wanted = rotation_of(model.forward(ready, 0.0))
                target = (0.695, turn * 0.281, 0.347)
                solution = model.inverse(target, -0.25, seed=ready, orientation=wanted)
                self.assertIsNotNone(solution)
                at = model.position(solution, -0.25)
                self.assertTrue(all(abs(a - b) < 0.001 for a, b in zip(at, target)), at)
                for have, want in zip(rotation_of(model.forward(solution, -0.25)), wanted):
                    self.assertTrue(all(abs(a - b) < 0.01 for a, b in zip(have, want)))

    def test_a_place_that_cannot_be_reached_with_that_orientation_is_refused(self):
        # The same place with the torso 5 cm higher: the arm cannot keep its
        # wrist turned as asked there, and says so instead of arriving turned.
        signs = mirror_signs(URDF)
        for side, turn in (('left', 1.0), ('right', -1.0)):
            with self.subTest(side=side):
                model = ArmModel(URDF, side)
                ready = self.ready(side, signs)
                wanted = rotation_of(model.forward(ready, 0.0))
                self.assertIsNone(model.inverse((0.695, turn * 0.281, 0.347), -0.20, seed=ready, orientation=wanted))

