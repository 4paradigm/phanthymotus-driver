"""The clamp on each wrist: where it holds, from its drawing and from the ready pose. No hardware."""
import math
import unittest
from pathlib import Path

import carton_gripper as gripper
from carton_kinematics import (ArmModel, mirror_signs, rotation_of, symmetric_deg_to_left_raw, symmetric_deg_to_right_raw,
                               turned_by)

URDF = (Path(__file__).resolve().parent.parent / 'resource' / 'cruzr_y1.urdf').read_text(encoding='utf-8')
# The pose the factory calls box handling preparation, in symmetric degrees as the arm card reports angles.
READY_DEG = (-90.33, -68.20, -126.89, -108.19, 17.10, -4.72, -40.28)
# The arms hanging at the robot's sides, as they are after it is switched on.
HANGING_DEG = (-75.6, -7.5, 0.0, 0.0, 0.0, 0.0, 0.0)


class ClampTests(unittest.TestCase):
    def setUp(self):
        signs = mirror_signs(URDF)
        self.sides = {}
        for side in ('left', 'right'):
            model = ArmModel(URDF, side)
            ready = (symmetric_deg_to_left_raw(READY_DEG) if side == 'left'
                     else symmetric_deg_to_right_raw(READY_DEG, signs))
            hanging = (symmetric_deg_to_left_raw(HANGING_DEG) if side == 'left'
                       else symmetric_deg_to_right_raw(HANGING_DEG, signs))
            self.sides[side] = (model, ready, hanging, gripper.in_wrist(model, ready))

    def test_in_the_ready_pose_a_clamp_holds_below_its_wrist_and_inboard_of_it(self):
        # As measured on the robot on 2026-12-24, and with the clamp's length
        # taken from the vendor wrist model and the drawing the day after: the
        # clamps hang below the wrists, trays up, about 2.5 cm inboard of them
        # and 15.4 cm in front, along the wrist's axis.
        for side, (model, ready, _, fixed) in self.sides.items():
            with self.subTest(side=side):
                wrist = model.position(ready, 0.0)
                held = gripper.hold_point(model, ready, 0.0, fixed)
                self.assertAlmostEqual(gripper.CLAMPING_LINE_M, abs(wrist[1] - held[1]), delta=0.001)
                self.assertAlmostEqual(gripper.PAD_M, wrist[2] - held[2], delta=0.001)
                self.assertAlmostEqual(gripper.AXIAL_M, held[0] - wrist[0], delta=0.001)
                # Inboard of the wrist, towards the robot's centre, whichever side it is on.
                self.assertEqual(math.copysign(1.0, wrist[1] - held[1]), math.copysign(1.0, wrist[1]))
                self.assertTrue(gripper.tray_level(gripper.axes_in_world(model, ready, 0.0, fixed)))

    def test_hanging_at_the_robot_s_side_both_trays_stand_upright_behind_the_wrists(self):
        # As in the photographs taken on 2026-12-24 of an arm hanging at the
        # robot's side: the tray does not lie flat but stands upright, beyond
        # the wrist, with the spring mechanism between it and the wrist.
        # The model also says that the back plate is underneath the left wrist
        # and above the right one, which comes of the two clamps being fixed
        # the same way round; whether they are is to be looked for on the
        # robot, so it is not laid down here.
        for side, (model, _, hanging, fixed) in self.sides.items():
            with self.subTest(side=side):
                axes = gripper.axes_in_world(model, hanging, 0.0, fixed)
                self.assertLess(axes[1][0], -0.9, 'towards the tray')
                self.assertGreater(abs(axes[2][2]), 0.9, 'the back plate lies flat')

    def test_the_clamp_stays_fixed_to_its_wrist_whatever_the_arm_does(self):
        for side, (model, ready, hanging, fixed) in self.sides.items():
            for step in range(1, 4):
                q = [a + (b - a) * step / 4 for a, b in zip(ready, hanging)]
                wrist = model.forward(q, 0.2 * step / 4)
                expected = turned_by(gripper.hold_in_wrist(fixed), rotation_of(wrist))
                held = gripper.hold_point(model, q, 0.2 * step / 4, fixed)
                for i in range(3):
                    self.assertAlmostEqual(wrist[i][3] + expected[i], held[i], delta=1e-9)

    def test_an_axial_offset_moves_the_clamping_line_along_the_wrist_s_axis(self):
        model, ready, _, fixed = self.sides['left']
        here = gripper.hold_point(model, ready, 0.0, fixed, axial_m=0.0)
        there = gripper.hold_point(model, ready, 0.0, fixed)
        # In the ready pose the left clamp's axis points forward.
        self.assertAlmostEqual(gripper.AXIAL_M, there[0] - here[0], delta=0.001)
        self.assertAlmostEqual(here[1], there[1], delta=0.001)
        self.assertAlmostEqual(here[2], there[2], delta=0.001)

    def test_the_opening_of_the_clamp_is_what_the_drawing_says(self):
        self.assertAlmostEqual(0.0926, gripper.PAD_M - gripper.FINGER_M, delta=0.0001)


if __name__ == '__main__':
    unittest.main()
