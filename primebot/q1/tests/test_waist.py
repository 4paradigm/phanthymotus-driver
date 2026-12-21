"""Waist card contract and motion helpers; no ROS required."""
import math
import sys
import unittest
from pathlib import Path
from unittest.mock import Mock, patch

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
sys.path.insert(0, str(Path(__file__).resolve().parents[3]))
import joints
import waist
from acp import LocoAction, WaistAction
from loco import LocoCard, WaistCard

STAND = dict(zip(waist.UPPER_JOINTS, (-0.0198, -0.0002, 0.0172, 0.2251, -0.0035, 1.0187,
                                      0.0172, -0.2226, 0.0042, 1.0185)))


class Joint:
    def __init__(self, name, position):
        self.name, self.position = name, position


class FakeLink:
    def __init__(self, reply):
        self.reply, self.requests = reply, []

    def request(self, kind, payload, timeout):
        self.requests.append((kind, payload, timeout))
        return dict(self.reply)


class ParameterTest(unittest.TestCase):
    def test_defaults_and_limits(self):
        self.assertEqual(waist.turn_parameters({"yaw_deg": 30}),
                         {"yaw_deg": 30.0, "roll_deg": 0.0, "hold_s": 1.0, "duration_s": 1.5})
        self.assertEqual(waist.turn_parameters({"yaw_deg": -60, "roll_deg": 5, "hold_s": 0, "duration_s": 10}),
                         {"yaw_deg": -60.0, "roll_deg": 5.0, "hold_s": 0.0, "duration_s": 10.0})

    def test_rejects_out_of_range_zero_and_non_numbers(self):
        for args in ({"yaw_deg": 61}, {"roll_deg": -5.5}, {}, {"yaw_deg": 0, "roll_deg": 0},
                     {"yaw_deg": True}, {"yaw_deg": "30"}, {"yaw_deg": math.nan},
                     {"yaw_deg": 30, "hold_s": 11}, {"yaw_deg": 30, "duration_s": .4},
                     {"yaw_deg": 30, "hold_s": None}):
            with self.subTest(args=args), self.assertRaises(ValueError):
                waist.turn_parameters(args)

    def test_keep_must_be_a_boolean_and_is_only_passed_when_true(self):
        self.assertEqual(waist.turn_parameters({"yaw_deg": 30, "keep": True}),
                         {"yaw_deg": 30.0, "roll_deg": 0.0, "hold_s": 1.0, "duration_s": 1.5, "keep": True})
        self.assertNotIn("keep", waist.turn_parameters({"yaw_deg": 30, "keep": False}))
        for keep in ("true", 1, None):
            with self.subTest(keep=keep), self.assertRaises(ValueError):
                waist.turn_parameters({"yaw_deg": 30, "keep": keep})

    def test_relative_turns_add_to_the_held_angles_within_the_limits(self):
        held = {"yaw_deg": 30.0, "roll_deg": 0.0}
        self.assertEqual(waist.held_target(held, {"yaw_deg": 20.0, "roll_deg": -5.0}),
                         {"yaw_deg": 50.0, "roll_deg": -5.0})
        self.assertEqual(waist.held_target(held, {"yaw_deg": -90.0, "roll_deg": 0.0}),
                         {"yaw_deg": -60.0, "roll_deg": 0.0})
        for delta in ({"yaw_deg": 31.0, "roll_deg": 0.0}, {"yaw_deg": 0.0, "roll_deg": 5.5}):
            with self.subTest(delta=delta), self.assertRaisesRegex(ValueError, "累计"):
                waist.held_target(held, delta)

    def test_targets_are_radians_on_the_sdk_joint_names(self):
        # Both card angles are positive to the left; the roll joint leans right when positive.
        self.assertEqual(waist.waist_targets({"yaw_deg": 45, "roll_deg": -4}),
                         {"waist_yaw_joint": math.radians(45), "waist_roll_joint": math.radians(4)})
        self.assertEqual(waist.card_angles({"waist_yaw_joint": math.radians(-27.77),
                                            "waist_roll_joint": math.radians(7.51)}),
                         {"measured_yaw_deg": -27.77, "measured_roll_deg": -7.51})


class JointTableTest(unittest.TestCase):
    def test_upper_joints_are_the_ten_custom_upper_joints(self):
        names = set(waist.UPPER_JOINTS)
        self.assertEqual(len(waist.UPPER_JOINTS), 10)
        self.assertEqual(len(names), 10)
        self.assertTrue(names.issubset(joints.JOINT_NAMES))
        prefixes = ("waist_", "left_shoulder", "left_elbow", "right_shoulder", "right_elbow")
        self.assertEqual(names, {name for name in joints.JOINT_NAMES if name.startswith(prefixes)})


class ProfileTest(unittest.TestCase):
    def test_no_distance_takes_no_time(self):
        # A stop before the first frame must not keep the mode for duration_s.
        self.assertEqual(waist.transition_time(STAND, dict(STAND), 10), 0.0)

    def test_transition_never_exceeds_speed_limit(self):
        target = {**STAND, "waist_yaw_joint": math.radians(60)}
        span = waist.transition_time(STAND, target, .5)
        peak = math.pi / 2 * abs(target["waist_yaw_joint"] - STAND["waist_yaw_joint"]) / span
        self.assertAlmostEqual(peak, waist.MAX_SPEED_RAD_S)
        self.assertEqual(waist.transition_time(STAND, {**STAND, "waist_yaw_joint": .1}, 3), 3)

    def test_blend_moves_only_the_waist_and_ends_exactly(self):
        target = {**STAND, "waist_yaw_joint": .5, "waist_roll_joint": -.1}
        self.assertEqual(waist.blend(STAND, target, 0), STAND)
        self.assertEqual(waist.blend(STAND, target, 1), target)
        middle = waist.blend(STAND, target, .5)
        self.assertAlmostEqual(middle["waist_yaw_joint"], (STAND["waist_yaw_joint"] + .5) / 2)
        for name in waist.UPPER_JOINTS[2:]:
            self.assertEqual(middle[name], STAND[name])

    def test_upper_pose_needs_all_ten_finite_joints(self):
        joints = [Joint(name, value) for name, value in STAND.items()] + [Joint("left_knee_joint", .3)]
        self.assertEqual(waist.upper_pose(joints), STAND)
        self.assertIsNone(waist.upper_pose(joints[1:]))
        joints[0] = Joint(joints[0].name, math.inf)
        self.assertIsNone(waist.upper_pose(joints))


class CardTest(unittest.TestCase):
    def schema(self):
        tool, = WaistCard(FakeLink({})).get_tools()
        self.assertEqual((tool["name"], tool["type"]), ("waist", "actuator"))
        return tool["inputSchema"]

    def test_schema_declares_exclusion_completion_and_interrupts(self):
        schema = self.schema()
        self.assertIs(schema["x-is-dangerous"], True)
        self.assertEqual(schema["x-resource"], ["base", "waist", "arm_l", "arm_r"])
        self.assertEqual(schema["x-completion"]["actions"], ["turn", "center"])
        self.assertEqual(schema["x-hooks"]["on_interrupt_motion"], {"action": "stop_move"})
        self.assertEqual(schema["x-hooks"]["on_interrupt_all"], {"action": "stop_move"})
        self.assertEqual(set(schema["properties"]["action"]["enum"]),
                         {"turn", "center", "stop_move", "status", "info", "start", "stop"})
        self.assertEqual((schema["properties"]["yaw_deg"]["minimum"], schema["properties"]["yaw_deg"]["maximum"]),
                         (-60, 60))
        self.assertEqual((schema["properties"]["keep"]["type"], schema["properties"]["keep"]["default"]),
                         ("boolean", False))

    def test_only_turn_requires_explicit_confirmation(self):
        schema = self.schema()
        self.assertEqual(schema["properties"]["confirm"]["type"], "boolean")
        rule, = schema["allOf"]
        self.assertEqual(rule["if"]["properties"]["action"]["enum"], ["turn"])
        self.assertEqual(rule["then"]["required"], ["confirm"])
        self.assertIs(rule["then"]["properties"]["confirm"]["const"], True)

    def test_unconfirmed_turn_never_reaches_worker(self):
        link = Mock()
        card = WaistCard(link)
        for args in ({}, {"confirm": False}, {"confirm": "yes"}, {"confirm": 1}):
            with self.subTest(args=args):
                reply = card.dispatch("turn", {"yaw_deg": 20, **args})
                self.assertIs(reply["accepted"], False)
                self.assertIn("confirm=true", reply["error"])
        self.assertIn("confirm=true", card.dispatch("turn", {"yaw_deg": 90})["error"])
        link.request.assert_not_called()

    def test_accepted_turn_returns_a_waist_action_only_the_waist_card_reports(self):
        link = FakeLink({"accepted": True, "busy": True, "state": "preparing"})
        card = WaistCard(link)
        reply = card.dispatch("turn", {"confirm": True, "yaw_deg": 20, "_tool_name": "waist"})
        kind, (action, payload), timeout = link.requests[0]
        self.assertEqual((kind, action, timeout), ("locomotion", "turn_waist", 2))
        self.assertEqual(payload["_tool_name"], "waist")
        self.assertEqual(payload["yaw_deg"], 20.0)
        self.assertNotIn("confirm", payload)
        self.assertIsInstance(reply["action_id"], WaistAction)
        self.assertNotIsInstance(reply["action_id"], LocoAction)
        with patch.object(WaistAction, "notify_completion") as notify:
            LocoCard(link).response_sent(reply["action_id"])
            notify.assert_not_called()
            card.response_sent(reply["action_id"])
            notify.assert_called_once()
        reply["action_id"].completion[0].close()

    def test_center_needs_no_confirmation_and_gets_a_waist_action(self):
        link = FakeLink({"accepted": True, "busy": True, "state": "stopping"})
        reply = WaistCard(link).dispatch("center", {"_tool_name": "waist"})
        kind, (action, payload), _ = link.requests[0]
        self.assertEqual((kind, action, payload["_tool_name"]), ("locomotion", "center", "waist"))
        self.assertIsInstance(reply["action_id"], WaistAction)
        reply["action_id"].completion[0].close()
        idle = FakeLink({"accepted": False, "state": "idle", "message": "腰部没有处于保持状态"})
        self.assertNotIn("action_id", WaistCard(idle).dispatch("center", {"_tool_name": "waist"}))

    def test_rejected_turn_has_no_action_id(self):
        link = FakeLink({"error": "上一条指令仍在执行", "busy": True})
        reply = WaistCard(link).dispatch("turn", {"confirm": True, "yaw_deg": 20, "_tool_name": "waist"})
        self.assertNotIn("action_id", reply)

    def test_disabled_cards_report_their_own_message_without_internal_flag(self):
        link = Mock()
        link.request.return_value = {"error": "卡片已停用", "state": "idle", "disabled": True}
        for card, action, args in (
            (WaistCard(link), "turn", {"confirm": True, "_tool_name": "waist", "yaw_deg": 15}),
            (LocoCard(link), "move", {"_tool_name": "loco", "vx": 0.2, "duration": 1}),
        ):
            with self.subTest(card=card.PREFIX):
                reply = card.dispatch(action, args)
                self.assertEqual(reply, {"error": card.DISABLED_MESSAGE, "state": "idle"})

    def test_controls_go_to_the_shared_motion_worker(self):
        link = FakeLink({"state": "stopping"})
        card = WaistCard(link)
        card.dispatch("stop_move", {"_tool_name": "waist"})
        card.dispatch("status", {"_tool_name": "waist"})
        self.assertEqual([r[1] for r in link.requests],
                         [("stop_move", {"_tool_name": "waist"}), ("info", {"_tool_name": "waist"})])
        self.assertIsNone(card.dispatch("move", {"_tool_name": "waist"}))
        with self.assertRaises(ValueError):
            card.dispatch("turn", {"confirm": True, "yaw_deg": 90, "_tool_name": "waist"})
        self.assertEqual(len(link.requests), 2)


if __name__ == "__main__":
    unittest.main()
