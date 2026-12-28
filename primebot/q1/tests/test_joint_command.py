import math
import unittest
from unittest.mock import patch

from joint_command import ACTION, LIMITS_DEG, TOOL, JointCommandCard
import waist


class SingleJointTest(unittest.TestCase):
    def setUp(self):
        self.card = JointCommandCard(None)
        self.args = {"name": "left_elbow_joint", "angle": 30, "confirm": True}

    def test_only_supported_upper_joints_are_advertised(self):
        definition = self.card.get_tool()
        self.assertEqual(definition["name"], TOOL)
        self.assertEqual(set(LIMITS_DEG), set(waist.UPPER_JOINTS))
        self.assertEqual(LIMITS_DEG["waist_roll_joint"], (-5, 5))

    def test_dispatch_sends_one_absolute_target_and_a_completion_label(self):
        with patch.object(self.card, "accept") as accept:
            self.card.dispatch(ACTION, self.args)
        action, values, tool, label = accept.call_args.args
        self.assertEqual((action, tool, label), (ACTION, TOOL, ACTION))
        self.assertEqual(values["name"], "left_elbow_joint")
        self.assertAlmostEqual(values["angle_rad"], math.pi / 6)

    def test_invalid_commands_never_reach_the_worker(self):
        with patch.object(self.card, "accept") as accept:
            for overrides in (
                {"confirm": 1}, {"name": "left_knee_joint"}, {"angle": True},
                {"angle": math.nan}, {"angle": 5, "unit": "rad"},
                {"name": "waist_roll_joint", "angle": 5.1}, {"hold_s": -1},
            ):
                with self.subTest(overrides=overrides):
                    self.assertFalse(self.card.dispatch(ACTION, {**self.args, **overrides})["accepted"])
            accept.assert_not_called()
