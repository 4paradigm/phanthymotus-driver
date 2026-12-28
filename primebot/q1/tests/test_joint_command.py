"""Whole-body joint targets: SDK limits, the cosine profile, and the card's gates.

No ROS: joint_move.py and the card's validation run here directly, and the
worker's frame stream is exercised against a fake publisher.
"""
import math
import sys
import unittest
from pathlib import Path
from unittest.mock import Mock, patch

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
sys.path.insert(0, str(Path(__file__).resolve().parents[3]))
import joint_move
from acp import JointMoveAction
from joint_command import JointCommandCard
from loco import MotionCard


class LimitsTest(unittest.TestCase):
    def test_twenty_two_joints_match_the_read_only_model(self):
        import joints
        self.assertEqual(list(joint_move.JOINT_NAMES), joints.model_joint_names())
        self.assertEqual(len(joint_move.LIMITS), 22)
        for name, (low, high) in joint_move.LIMITS.items():
            with self.subTest(name=name):
                self.assertLess(low, high)

    def test_sdk_table_values_are_used(self):
        # Spot checks against the SDK 关节控制 limit table.
        self.assertEqual(joint_move.LIMITS["left_knee_joint"], (0.0, 2.4435))
        self.assertEqual(joint_move.LIMITS["waist_roll_joint"], (-0.2618, 0.2618))
        self.assertEqual(joint_move.LIMITS["right_shoulder_roll_joint"], (-2.7925, 0.0873))


class ParameterTest(unittest.TestCase):
    def test_degrees_are_the_default_and_converted(self):
        values = joint_move.move_parameters({"targets": {"left_knee_joint": 60}})
        self.assertAlmostEqual(values["targets"]["left_knee_joint"], math.pi / 3)
        self.assertEqual(values["unit"], "deg")
        self.assertEqual((values["hold_s"], values["duration_s"]), (1.0, 2.0))

    def test_radians_pass_through(self):
        values = joint_move.move_parameters({"targets": {"left_knee_joint": 1.0}, "unit": "rad"})
        self.assertEqual(values["targets"]["left_knee_joint"], 1.0)

    def test_rejects_unknown_joint_non_dict_and_empty(self):
        for args in ({"targets": {"not_a_joint": 0}},
                     {"targets": []},
                     {"targets": {}},
                     {"targets": "left_knee_joint"},
                     {}):
            with self.subTest(args=args), self.assertRaises(ValueError):
                joint_move.move_parameters(args)

    def test_rejects_out_of_limit_targets(self):
        # left_knee is 0..2.4435 rad = 0..140°; nothing below zero.
        for args in ({"targets": {"left_knee_joint": -1}},
                     {"targets": {"left_knee_joint": 141}},
                     {"targets": {"waist_roll_joint": 20}},
                     {"targets": {"left_knee_joint": -0.1}, "unit": "rad"},
                     {"targets": {"left_knee_joint": 2.5}, "unit": "rad"}):
            with self.subTest(args=args), self.assertRaises(ValueError):
                joint_move.move_parameters(args)

    def test_rejects_bad_numbers_and_bad_unit(self):
        for args in ({"targets": {"left_knee_joint": True}},
                     {"targets": {"left_knee_joint": "60"}},
                     {"targets": {"left_knee_joint": math.nan}},
                     {"targets": {"left_knee_joint": math.inf}},
                     {"targets": {"left_knee_joint": 60}, "unit": "grad"},
                     {"targets": {"left_knee_joint": 60}, "hold_s": 11},
                     {"targets": {"left_knee_joint": 60}, "duration_s": .4},
                     {"targets": {"left_knee_joint": 60}, "hold_s": None}):
            with self.subTest(args=args), self.assertRaises(ValueError):
                joint_move.move_parameters(args)


class ProfileTest(unittest.TestCase):
    def test_every_frame_stays_under_the_hal_step_cap(self):
        for travel, duration in ((0.05, .5), (1.0, 0.0), (1.0, 0.5), (2.4435, .5), (3.1416, 30.0)):
            start, target = {"j": 0.0}, {"j": travel}
            steps = joint_move.ramp_steps(start, target, duration)
            with self.subTest(travel=travel, duration=duration, steps=steps):
                self.assertLess(joint_move.max_frame_step(start, target, steps),
                                joint_move.MAX_STEP_RAD)

    def test_the_last_frame_is_the_target_exactly(self):
        start, target = {"j": 0.0}, {"j": 1.0}
        last = list(joint_move.frames_since(start, target, 250))[-1]
        self.assertEqual(last, {"j": 1.0})

    def test_the_shortest_allowed_move_still_respects_the_step_cap(self):
        # Worst case inside the API: the longest joint travel (hip pitch, 4.6 rad)
        # at the shortest duration. The frame count must keep every step under cap.
        start, target = {"j": -3.0543}, {"j": 1.5708}
        planned = joint_move.plan(start, target, 0.5)
        self.assertLess(joint_move.max_frame_step(start, target, planned["steps"]),
                        joint_move.MAX_STEP_RAD)
        self.assertGreaterEqual(planned["span_s"], 0.5)

    def test_no_travel_means_no_frames(self):
        pose = {"j": 0.3}
        self.assertEqual(joint_move.ramp_steps(pose, dict(pose), 2.0), 0)


class ReportTest(unittest.TestCase):
    def test_to_report_uses_the_cards_unit(self):
        self.assertEqual(joint_move.to_report({"j": math.pi / 2}, "deg"), {"j": 90.0})
        self.assertEqual(joint_move.to_report({"j": 0.5}, "rad"), {"j": 0.5})


class FakeLink:
    def __init__(self, reply):
        self.reply, self.requests = reply, []

    def request(self, kind, payload, timeout):
        self.requests.append((kind, payload, timeout))
        return dict(self.reply)


ACCEPTED = {"state": "preparing", "busy": True, "accepted": True}


class CardTest(unittest.TestCase):
    def card(self, reply=ACCEPTED):
        link = FakeLink(reply)
        card = JointCommandCard(link)
        return card, link

    def test_tool_is_an_actuator_with_the_expected_shape(self):
        card, _ = self.card()
        definition = card.get_tool()
        self.assertEqual(definition["type"], "actuator")
        self.assertTrue(definition["inputSchema"]["x-is-dangerous"])
        self.assertEqual(definition["inputSchema"]["x-completion"]["actions"], ["move_joints", "move_joint"])
        self.assertIn("低层运控", definition["description"])

    def test_move_requires_confirm(self):
        card, link = self.card()
        for confirm in (False, None, "true", 1):
            with self.subTest(confirm=confirm):
                reply = card.dispatch("move_joints", {"targets": {"left_knee_joint": 30},
                                                      "confirm": confirm})
                self.assertEqual(reply["state"], "idle")
                self.assertFalse(reply["accepted"])
                self.assertIn("confirm", reply["error"])
        self.assertEqual(link.requests, [])

    def test_validation_runs_before_the_worker(self):
        card, link = self.card()
        reply = card.dispatch("move_joints", {"targets": {"left_knee_joint": 400}, "confirm": True})
        self.assertEqual(reply["state"], "rejected")
        self.assertEqual(link.requests, [])

    def test_accepted_move_carries_radians_with_the_unit(self):
        card, link = self.card()
        reply = card.dispatch("move_joints", {"targets": {"left_knee_joint": 60},
                                              "hold_s": 0, "confirm": True})
        self.assertTrue(reply["accepted"])
        self.assertEqual(reply["position_unit"], "deg")
        self.assertIsInstance(reply["action_id"], JointMoveAction)
        kind, payload, _timeout = link.requests[0]
        self.assertEqual(kind, "locomotion")
        self.assertEqual(payload[0], "move_joints")
        self.assertAlmostEqual(payload[1]["targets"]["left_knee_joint"], math.pi / 3)
        self.assertEqual(payload[1]["hold_s"], 0.0)

    def test_single_joint_uses_the_shared_worker_with_one_target(self):
        card, link = self.card()
        reply = card.dispatch("move_joint", {"name": "left_elbow_joint", "angle": 30,
                                             "confirm": True})
        self.assertTrue(reply["accepted"])
        self.assertEqual(len(link.requests), 1)
        kind, (action, values), _timeout = link.requests[0]
        self.assertEqual((kind, action), ("locomotion", "move_joints"))
        self.assertEqual(values["targets"], {"left_elbow_joint": math.radians(30)})

    def test_single_joint_rejects_invalid_requests_without_contacting_worker(self):
        card, link = self.card()
        valid = {"name": "left_elbow_joint", "angle": 0.5, "unit": "rad", "confirm": True}
        for overrides in ({"name": "unknown"}, {"name": []}, {"angle": None}, {"angle": 9},
                          {"angle": True}, {"angle": float("inf")}, {"confirm": False}):
            with self.subTest(overrides=overrides):
                self.assertFalse(card.dispatch("move_joint", {**valid, **overrides})["accepted"])
        self.assertEqual(link.requests, [])

    def test_controls_forward_through_the_shared_link(self):
        card, link = self.card({"state": "idle"})
        for action in ("start", "stop", "stop_move", "status", "info"):
            with self.subTest(action=action):
                card.dispatch(action, {})
        self.assertEqual([request[0] for request in link.requests], ["locomotion"] * 5)
        self.assertTrue(all(request[1][1]["_tool_name"] == "joint_command" for request in link.requests))

    def test_disabled_card_reports_its_own_message(self):
        card, _ = self.card({"state": "idle", "disabled": True})
        reply = card.dispatch("stop_move", {})
        self.assertEqual(reply["error"], "关节直控卡已停用")


class LinkSessionGateTest(unittest.TestCase):
    """The vendor-link session must not queue a joint move behind a running motion."""

    def session(self):
        from vendor_link import LinkSession
        transport = Mock()
        sent = []
        motion = Mock()
        motion.state = {"busy": False, "held": None}
        return LinkSession(transport, sent.append, motion, None), motion, sent

    def test_joint_move_reaches_the_motion_worker_once(self):
        session, motion, sent = self.session()
        motion.handle.return_value = {"state": "preparing", "busy": True, "accepted": True}
        completion = Mock()
        session.handle("locomotion", "rid", ("move_joints", {"_completion": completion,
                                                            "_tool_name": "joint_command"}),
                       float("inf"))
        motion.handle.assert_called_once()
        self.assertNotIn("_completion", motion.handle.call_args.args[1])
        self.assertTrue(any(event[0] == "reply" and event[2]["accepted"] for event in sent))


class FrameTest(unittest.TestCase):
    """The frame payloads the worker builds, without ROS."""

    def pose(self, value=0.0):
        return {name: value for name in joint_move.JOINT_NAMES}

    def test_every_frame_carries_all_22_joints_in_canonical_order(self):
        frame = joint_move.frame_values(self.pose(), joint_move.STIFFNESS, joint_move.DAMPING)
        self.assertEqual([joint["name"] for joint in frame], list(joint_move.JOINT_NAMES))
        self.assertEqual(len(frame), 22)
        self.assertTrue(all(joint["stiffness"] == joint_move.STIFFNESS for joint in frame))

    def test_a_partial_pose_is_refused_rather_than_silently_dropped(self):
        broken = self.pose()
        del broken["left_knee_joint"]
        with self.assertRaises(ValueError):
            joint_move.frame_values(broken, 20.0, 3.0)

    def test_soft_shutdown_frame_drops_stiffness_and_keeps_damping(self):
        frame = joint_move.frame_values(self.pose(0.4), joint_move.SHUTDOWN_STIFFNESS,
                                       joint_move.SHUTDOWN_DAMPING)
        self.assertTrue(all(joint["stiffness"] == 0.0 and joint["damping"] == 5.0 for joint in frame))
        # The shutdown frame holds the last pose, not zeros.
        self.assertTrue(all(joint["position"] == 0.4 for joint in frame))

    def test_ramp_reaches_the_goal_with_bounded_frames(self):
        start = self.pose()
        goal = {**start, "left_elbow_joint": 0.9, "right_knee_joint": 1.2}
        planned = joint_move.plan(start, goal, 0.5)
        poses = list(joint_move.frames_since(start, goal, planned["steps"]))
        self.assertEqual(poses[-1], goal)
        previous = start
        for pose in poses:
            frame = joint_move.frame_values(pose, joint_move.STIFFNESS, joint_move.DAMPING)
            self.assertEqual(len(frame), 22)
            self.assertLess(joint_move.span_of(previous, pose), joint_move.MAX_STEP_RAD)
            previous = pose


class RateGuardTest(unittest.TestCase):
    def test_passes_a_fast_stream_and_flags_a_slow_one(self):
        guard = joint_move.RateGuard(minimum=150.0, steady_after_s=0.5)
        for tick in range(500):
            guard.note(tick / 500)          # 500 Hz for 1 s
        self.assertIsNone(guard.problem(1.0))

        slow = joint_move.RateGuard(minimum=150.0, steady_after_s=0.5)
        for tick in range(50):
            slow.note(tick / 50)            # 50 Hz for 1 s
        self.assertIn("Hz", slow.problem(1.0))

    def test_says_nothing_before_the_stream_settles(self):
        guard = joint_move.RateGuard(minimum=150.0, steady_after_s=0.5)
        guard.note(0.0)
        self.assertIsNone(guard.problem(0.1))


if __name__ == "__main__":
    unittest.main()
