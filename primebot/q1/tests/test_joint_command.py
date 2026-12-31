import math
import unittest
from unittest.mock import Mock, patch

from joint_command import ACTION, CIRCLE, PREVIEW, LIMITS_DEG, TOOL, JointCommandCard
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

    def test_circle_requires_only_explicit_confirmation_and_uses_its_own_action(self):
        card = JointCommandCard(None, urdf_path="/installed.urdf")
        schema = card.get_tool()["inputSchema"]
        self.assertEqual(schema["x-action-params"][CIRCLE]["params"], ["radius_mm", "confirm"])
        self.assertEqual(schema["x-action-params"][PREVIEW]["params"], ["radius_mm"])
        self.assertNotIn("radius_mm", schema["x-action-params"][ACTION]["params"])
        self.assertEqual(schema["properties"]["radius_mm"]["default"], 6)
        self.assertEqual(schema["x-completion"]["actions"], [ACTION, CIRCLE])
        with patch.object(card, "accept") as accept:
            for value in (None, False, 1, "true"):
                self.assertFalse(card.dispatch(CIRCLE, {"confirm": value})["accepted"])
            accept.assert_not_called()
            card.dispatch(CIRCLE, {"confirm": True, "name": "waist_roll_joint", "angle": 5,
                                   "urdf_path": "ignored", "radius_m": .3})
            accept.assert_called_once_with(CIRCLE, {"urdf_path": "/installed.urdf", "radius_mm": 6}, TOOL, CIRCLE)
            card.dispatch(CIRCLE, {"confirm": True, "radius_mm": 100})
            accept.assert_called_with(CIRCLE, {"urdf_path": "/installed.urdf", "radius_mm": 100}, TOOL, CIRCLE)

    def test_radius_validation_is_shared_and_never_clamps_or_moves(self):
        with patch.object(self.card, "accept") as accept:
            for radius in (True, None, "100", -1, 0, 5.99, 100.01, math.nan, math.inf):
                for action in (PREVIEW, CIRCLE):
                    with self.subTest(radius=radius, action=action):
                        reply = self.card.dispatch(action, {"radius_mm": radius, "confirm": True})
                        self.assertFalse(reply["ok"])
                        self.assertIn("radius_mm", reply["error"])
            accept.assert_not_called()

    def test_circle_preview_checks_model_and_feedback_without_controlling_robot(self):
        from teleop_kinematics import Q1ArmKinematics

        q = [0.0] * 18 + [.022, -.219, .012, 1.047]
        link = Mock()
        read = Mock(return_value=(q, None, .01))
        card = JointCommandCard(link, read, "/missing/q1.urdf")
        self.assertFalse(card.dispatch(PREVIEW, {})["ok"])
        model = Q1ArmKinematics(None)
        model.from_urdf = True
        with patch("teleop_kinematics.Q1ArmKinematics", return_value=model):
            preview = card.dispatch(PREVIEW, {})
            self.assertEqual(preview["radius_m"], .006)
            self.assertEqual(preview["start_rad"], q[-4:])
            preview = card.dispatch(PREVIEW, {"radius_mm": 100})
            self.assertTrue(preview["ok"], preview)
            self.assertEqual(preview["radius_m"], .1)
            self.assertAlmostEqual(math.dist(preview["circle_start_m"], preview["center_m"]), .1, delta=.001)
            self.assertGreater(preview["duration_s"], preview["approach_s"] * 2)
            read.return_value = q, None, .45
            self.assertFalse(card.dispatch(PREVIEW, {})["ok"])
            read.return_value = q, None, .01
            q[-1] = 5.0
            self.assertFalse(card.dispatch(PREVIEW, {})["ok"])
        link.request.assert_not_called()
