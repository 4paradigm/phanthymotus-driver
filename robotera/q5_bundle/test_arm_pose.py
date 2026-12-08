"""Offline Q5 arm_pose regressions. Run directly with Python and NumPy."""

import json
import math
import time
from types import SimpleNamespace
import unittest
from unittest.mock import patch

import arm_pose


# A stationary Q5 snapshot in base_link; joints are expressed in radians.
START_JOINTS = {
    "ankle_joint": 0.2481422424,
    "knee_joint": -0.4573891461,
    "hip_joint": 0.3213024735,
    "waist_yaw_joint": 0.0001150485,
    "right_shoulder_pitch_joint": -0.0781706870,
    "right_shoulder_roll_joint": -0.0467979126,
    "right_arm_yaw_joint": 0.1118732020,
    "right_elbow_pitch_joint": -0.3030455410,
    "right_elbow_yaw_joint": -0.2271344960,
    "right_wrist_pitch_joint": 0.1002687961,
    "right_wrist_roll_joint": -0.0244573075,
}
START_POSITION = (0.0009118624, -0.1809196106, 0.7425525609)
START_ORIENTATION = (0.9950449254, -0.0542946966, 0.0829054502, 0.0080230100)
GOAL = (START_POSITION[0] + 0.02, *START_POSITION[1:])


class FakeClient:
    def sensor_snapshot(self, name):
        return {"available": True, "fresh": True, "state": 4} if name == "robot_status" else {}

    def snapshot(self):
        return {"fresh": True, "joints": START_JOINTS}


class FakeMpc:
    def __init__(self, *, running=False):
        self.running = running
        self.requests = []
        self.waypoints = []

    def request(self, command):
        self.requests.append(command)
        if command == "query":
            return SimpleNamespace(result=True, message=json.dumps({"status": int(self.running)}))
        self.running = command == "start"
        return SimpleNamespace(result=True, message="")

    def publish(self, baseline, channel, waypoint):
        self.waypoints.append((channel, waypoint))

    def feedback(self, index):
        def pose(position, orientation):
            return SimpleNamespace(
                header=SimpleNamespace(frame_id="base_link", stamp=SimpleNamespace(sec=index, nanosec=0)),
                pose=SimpleNamespace(
                    position=SimpleNamespace(**dict(zip("xyz", position))),
                    orientation=SimpleNamespace(**dict(zip("xyzw", orientation))),
                ),
            )

        right = self.waypoints[-1][1] if self.waypoints else arm_pose.Waypoint(START_POSITION, START_ORIENTATION)
        return SimpleNamespace(
            left_pose=pose((0.0, 0.18, 0.74), (0.0, 0.0, 0.0, 1.0)),
            right_pose=pose(right.position, right.orientation),
            head_pose=pose((0.0, 0.0, 1.4), (0.0, 0.0, 0.0, 1.0)),
        )


class ArmPoseTests(unittest.TestCase):
    def setUp(self):
        self.mpc = FakeMpc()
        self.client = FakeClient()

    def start_card(self, *, hardware_enable=False):
        card = arm_pose.make_plugin({"hardware_enable": hardware_enable}, "", object(), self.client)
        with patch.object(arm_pose, "_RosTransport", return_value=self.mpc) as transport:
            self.assertEqual(card.dispatch("start", {}), {"state": "ready"})
            self.assertEqual(card.dispatch("start", {}), {"state": "ready"})
        transport.assert_called_once()
        return card

    def run_move(self, card, target=GOAL, *, feedback_age=0.0, cancel=False):
        now = 1.0
        frame = 1

        def wait(seconds):
            nonlocal now, frame
            now += seconds
            frame += 1
            card._on_feedback(self.mpc.feedback(frame))
            if cancel and self.mpc.waypoints:
                card.dispatch("stop", {})
            return card._cancel.is_set()

        clock = SimpleNamespace(monotonic=lambda: now, sleep=wait)
        with (patch.object(arm_pose, "time", clock),
              patch.object(card._cancel, "wait", side_effect=wait),
              patch.object(arm_pose, "threading") as threads,
              patch.object(arm_pose, "notify") as notify):
            card._on_feedback(self.mpc.feedback(frame))
            now += feedback_age
            args = {"side": "right", "confirm": True, **dict(zip("xyz", target))}
            started = card.dispatch("move", args)
            self.assertEqual(started["state"], "moving")
            worker = threads.Thread.call_args.kwargs
            threads.Thread.return_value.start.assert_called_once()
            worker["target"](*worker["args"])
        notify.assert_called_once()
        action_id, status, result, tool = notify.call_args.args
        self.assertEqual((action_id, tool), (started["action_id"], "arm_pose"))
        self.assertEqual(card.dispatch("info", {})["state"], "idle")
        return status, result

    def test_public_start_schema_and_disabled_hardware(self):
        card = self.start_card()
        schema = card.get_tool()["inputSchema"]
        actions = {"start", "move", "stop", "info"}
        self.assertEqual(set(schema["properties"]["action"]["enum"]), actions)
        self.assertEqual(set(schema["x-action-params"]), actions)
        self.assertIs(schema["x-is-dangerous"], True)
        self.assertEqual(schema["properties"]["confirm"]["type"], "boolean")
        self.assertIn("confirm", schema["x-action-params"]["move"]["params"])
        for action in ("start", "stop", "info"):
            self.assertEqual(schema["x-action-params"][action]["params"], [])
        self.assertEqual(set(schema["x-resource"]), {"arm_l", "arm_r", "head"})
        self.assertEqual(schema["x-completion"]["actions"], ["move"])
        self.assertEqual(card.dispatch("info", {})["state"], "idle")
        reply = card.dispatch("move", {"side": "right", "confirm": True, **dict(zip("xyz", GOAL))})
        self.assertEqual(reply["error_code"], "ARM_POSE_DISABLED")
        self.assertFalse(self.mpc.requests or self.mpc.waypoints)

    def test_move_requires_explicit_boolean_confirmation_before_starting_worker(self):
        card = self.start_card(hardware_enable=True)
        args = {"side": "right", **dict(zip("xyz", GOAL))}
        with patch.object(arm_pose, "threading") as threads:
            for confirmation in ({}, {"confirm": False}, {"confirm": "true"}, {"confirm": 1}, {"confirm": None}):
                with self.subTest(confirmation=confirmation):
                    reply = card.dispatch("move", {**args, **confirmation})
                    self.assertEqual(reply["error_code"], "CONFIRM_REQUIRED")
            threads.Thread.assert_not_called()
            self.assertEqual(card.dispatch("info", {})["state"], "idle")
            self.assertEqual(card.dispatch("stop", {}), {"state": "idle"})
            self.assertFalse(self.mpc.requests or self.mpc.waypoints)
            reply = card.dispatch("move", {**args, "confirm": True})
            self.assertEqual(reply["state"], "moving")
            threads.Thread.return_value.start.assert_called_once()

    def test_rejects_invalid_arguments(self):
        card = self.start_card(hardware_enable=True)
        for invalid in ({"x": float("nan")}, {"z": True}, {"side": "head"}, {"extra": 1}):
            with self.subTest(invalid=invalid):
                args = {"side": "right", "confirm": True, **dict(zip("xyz", GOAL)), **invalid}
                self.assertEqual(card.dispatch("move", args)["error_code"], "BAD_ARGUMENT")
        self.assertFalse(self.mpc.requests or self.mpc.waypoints)

    def test_stale_feedback_and_unreachable_target_never_start_mpc(self):
        for target, age, error in ((GOAL, 0.6, "NOT_READY"), ((5.0, 0.0, 0.0), 0.0, "UNREACHABLE")):
            with self.subTest(error=error):
                status, result = self.run_move(self.start_card(hardware_enable=True), target, feedback_age=age)
                self.assertEqual((status, result["error_code"]), ("error", error))
                self.assertFalse(self.mpc.requests or self.mpc.waypoints)

    def test_real_preflight_respects_joint_and_cartesian_limits(self):
        card = self.start_card()
        chain = arm_pose.FlangeChain("right", START_JOINTS)
        points = card._plan("right_pose", self.mpc.feedback(1), START_POSITION, GOAL)
        self.assertEqual(points[-1].position, GOAL)
        previous_position, previous_joints = START_POSITION, chain.initial
        for point in points:
            self.assertLessEqual(math.dist(previous_position, point.position), 0.008 + 1e-9)
            for joint, previous, lower, upper, velocity in zip(
                    point.joints, previous_joints, chain.lower, chain.upper, chain.velocity):
                self.assertLessEqual(lower, joint)
                self.assertLessEqual(joint, upper)
                self.assertLessEqual(abs(joint - previous), min(0.15, velocity) / 10 + 1e-9)
            position, _, _ = chain.forward(point.joints)
            self.assertLessEqual(math.dist(position, point.position), 0.00002 + 1e-9)
            previous_position, previous_joints = point.position, point.joints
        with self.assertRaises(arm_pose.InvalidPath):
            chain.solve(GOAL, None, chain.initial, time.monotonic() + 2.0, max_delta=0.0001)

    def test_at_target_completes_without_touching_mpc(self):
        status, result = self.run_move(self.start_card(hardware_enable=True), START_POSITION)
        self.assertEqual((status, result["state"]), ("completed", "already_at_target"))
        self.assertFalse(self.mpc.requests or self.mpc.waypoints)

    def test_completes_against_existing_mpc_without_stopping_it(self):
        self.mpc.running = True
        status, result = self.run_move(self.start_card(hardware_enable=True))
        self.assertEqual((status, result["state"], result["frame_id"]), ("completed", "done", "base_link"))
        self.assertLessEqual(result["residual_m"], 0.01)
        self.assertEqual(self.mpc.requests, ["query"])
        self.assertTrue(self.mpc.running)
        self.assertTrue(self.mpc.waypoints)
        self.assertEqual({channel for channel, _ in self.mpc.waypoints}, {"right_pose"})

    def test_cancel_stops_only_mpc_started_by_card(self):
        for already_running, requests in ((False, ["query", "start", "query", "stop", "query"]),
                                           (True, ["query"])):
            with self.subTest(already_running=already_running):
                self.mpc = FakeMpc(running=already_running)
                status, result = self.run_move(self.start_card(hardware_enable=True), cancel=True)
                self.assertEqual((status, result["error_code"]), ("cancelled", "CANCELLED"))
                self.assertEqual(len(self.mpc.waypoints), 1)
                self.assertEqual(self.mpc.requests, requests)
                self.assertEqual(self.mpc.running, already_running)


if __name__ == "__main__":
    unittest.main()
