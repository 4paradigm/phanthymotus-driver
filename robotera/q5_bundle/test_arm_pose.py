"""Offline Q5 arm_pose regressions. Run directly with Python and NumPy."""

import json
import math
import time
from types import SimpleNamespace
import unittest
from unittest.mock import Mock, patch

import arm_pose


# A stationary Q5 snapshot in base_link; joints are expressed in radians.
START_JOINTS = {
    "neck_yaw_joint": 0.0,
    "neck_pitch_joint": 0.0,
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
START_JOINTS.update({name: 0.0 for name in arm_pose._arm_joint_names("left")})
START_POSITION = (0.0009118624, -0.1809196106, 0.7425525609)
START_ORIENTATION = (0.9950449254, -0.0542946966, 0.0829054502, 0.0080230100)
GOAL = (START_POSITION[0] + 0.02, *START_POSITION[1:])


class FakeClient:
    lifecycle_state = "active"
    fsm_state = 4
    fsm_age_ms = 0

    def sensor_snapshot(self, name):
        return ({"available": True, "fresh": True, "age_ms": self.fsm_age_ms, "state": self.fsm_state}
                if name == "robot_status" else {})

    def __init__(self, motion):
        self.motion = motion

    def snapshot(self):
        joints = dict(START_JOINTS)
        if self.motion.follow and self.motion.commands:
            joints.update(self.motion.commands[-1])
        joints.update(self.motion.joint_overrides)
        return {"fresh": True, "age_ms": 0, "joints": joints}


class FakeMotion:
    def __init__(self, *, running=False, follow=True):
        self.running = running
        self.follow = follow
        self.requests = []
        self.waypoints = []
        self.commands = []
        self.joint_overrides = {}
        self.head_position = (0.0, 0.0, 1.4)
        self.chain = arm_pose.FlangeChain("right", START_JOINTS)

    def query_mpc(self):
        self.requests.append("query")
        return SimpleNamespace(result=True, message=json.dumps({"status": int(self.running)}))

    def publish(self, positions):
        self.commands.append(positions)
        angles = [positions[name] for name in self.chain.names]
        position, rotation, _ = self.chain.forward(angles)
        point = arm_pose.Waypoint(tuple(position), (0.0, 0.0, 0.0, 1.0))
        self.waypoints.append(("right_pose", point))
        return True

    def feedback(self, index):
        def pose(position, orientation):
            return SimpleNamespace(
                header=SimpleNamespace(frame_id="base_link", stamp=SimpleNamespace(sec=index, nanosec=0)),
                pose=SimpleNamespace(
                    position=SimpleNamespace(**dict(zip("xyz", position))),
                    orientation=SimpleNamespace(**dict(zip("xyzw", orientation))),
                ),
            )

        right = arm_pose.Waypoint(START_POSITION, START_ORIENTATION)
        if self.follow and self.waypoints:
            right = self.waypoints[-1][1]
        return SimpleNamespace(
            left_pose=pose((0.0, 0.18, 0.74), (0.0, 0.0, 0.0, 1.0)),
            right_pose=pose(right.position, right.orientation),
            head_pose=pose(self.head_position, (0.0, 0.0, 0.0, 1.0)),
        )


class ArmPoseTests(unittest.TestCase):
    def setUp(self):
        self.mpc = FakeMotion()
        self.client = FakeClient(self.mpc)

    def start_card(self, *, hardware_enable=False, **config):
        card = arm_pose.make_plugin({"hardware_enable": hardware_enable, **config}, "", object(), self.client)
        with patch.object(arm_pose, "_RosTransport", return_value=self.mpc) as transport:
            self.assertEqual(card.dispatch("start", {}), {"state": "ready"})
            self.assertEqual(card.dispatch("start", {}), {"state": "ready"})
        transport.assert_called_once()
        self.client.motion = self.mpc
        self.mpc.query_motion_manager = lambda: self.client.lifecycle_state
        card._router.status = Mock(return_value={"active_owner": None, "ros_publisher_available": True,
                                                "endpoint_query_available": True, "other_publishers": [],
                                                "same_name_publisher_count": 1})
        card._router.publish = Mock(side_effect=self.mpc.publish)
        return card

    def run_move(self, card, target=GOAL, *, feedback_age=0.0, cancel=False, image_xy=None, offset_m=None):
        now = 1.0
        frame = 1

        def wait(seconds):
            nonlocal now, frame
            now += seconds
            frame += 1
            card._on_feedback(self.mpc.feedback(frame))
            if cancel and self.mpc.waypoints:
                self.assertEqual(card.dispatch("stop", {}), {"state": "idle"})
                self.assertEqual(card.dispatch("move", args)["error_code"], "BUSY")
            return card._cancel.is_set()

        clock = SimpleNamespace(monotonic=lambda: now, sleep=wait)
        with (patch.object(arm_pose, "time", clock),
              patch.object(card._cancel, "wait", side_effect=wait),
              patch.object(arm_pose, "threading") as threads,
              patch.object(arm_pose, "notify") as notify):
            card._on_feedback(self.mpc.feedback(frame))
            now += feedback_age
            args = {"side": "right"}
            if image_xy is None:
                args.update(zip("xyz", target))
                started = card.dispatch("move", args)
            else:
                # Canvas may submit hidden fields from the other actions.
                args.update(image_x=image_xy[0], image_y=image_xy[1], x=0, y=0, z=0)
                if offset_m is not None:
                    args["offset_m"] = offset_m
                started = card.dispatch("move_to_image", args)
            self.assertEqual(started["state"], "moving")
            worker = threads.Thread.call_args.kwargs
            threads.Thread.return_value.start.assert_called_once()
            worker["target"](*worker["args"], **worker["kwargs"])
        notify.assert_called_once()
        action_id, status, result, tool = notify.call_args.args
        self.assertEqual((action_id, tool), (started["action_id"], "arm_pose"))
        self.assertEqual(card.dispatch("info", {})["state"], "idle")
        return status, result

    def test_public_start_schema_and_disabled_hardware(self):
        card = self.start_card()
        schema = card.get_tool()["inputSchema"]
        actions = {"start", "move", "move_to_image", "pose", "stop", "info"}
        self.assertEqual(set(schema["properties"]["action"]["enum"]), actions)
        self.assertEqual(set(schema["x-action-params"]), actions)
        self.assertIs(schema["x-is-dangerous"], True)
        self.assertNotIn("confirm", schema["properties"])
        self.assertEqual(schema["x-action-params"]["move"]["params"], ["side", "x", "y", "z"])
        self.assertEqual(schema["x-action-params"]["move_to_image"]["params"],
                         ["side", "image_x", "image_y", "offset_m"])
        self.assertEqual(schema["allOf"][0]["then"]["required"], ["side", "image_x", "image_y"])
        self.assertEqual(schema["properties"]["offset_m"]["default"], 0.04)
        self.assertEqual(schema["x-action-params"]["pose"]["params"], [])
        self.assertIn("mounting face", card.get_tool()["description"])
        for action in ("start", "stop", "info"):
            self.assertEqual(schema["x-action-params"][action]["params"], [])
        self.assertEqual(schema["properties"]["image_x"]["maximum"], 1)
        self.assertEqual(set(schema["x-resource"]), {"arm_l", "arm_r", "waist", "leg"})
        self.assertEqual(schema["x-completion"]["actions"], ["move", "move_to_image"])
        self.assertEqual(card.dispatch("info", {})["state"], "idle")
        reply = card.dispatch("move", {"side": "right", **dict(zip("xyz", GOAL))})
        self.assertEqual(reply["error_code"], "ARM_POSE_DISABLED")
        self.assertFalse(self.mpc.requests or self.mpc.waypoints)

    def test_start_collects_camera_data_before_any_visual_action(self):
        card = arm_pose.make_plugin({}, "", object(), self.client)
        transport = SimpleNamespace(node=Mock())
        with (patch.object(arm_pose, "_RosTransport", return_value=transport),
              patch.object(arm_pose, "DepthCamera") as camera):
            self.assertEqual(card.start(), {"state": "ready"})
            self.assertEqual(card.start(), {"state": "ready"})
        camera.assert_called_once_with(transport.node, arm_pose.DEPTH_MAX_AGE_S, cancel_event=card._cancel)
        self.assertIs(card._camera, camera.return_value)

    def test_rejects_invalid_arguments(self):
        card = self.start_card(hardware_enable=True)
        for invalid in ({"x": float("nan")}, {"z": True}, {"side": "head"}, {"extra": 1}, {"confirm": False}):
            with self.subTest(invalid=invalid):
                args = {"side": "right", **dict(zip("xyz", GOAL)), **invalid}
                self.assertEqual(card.dispatch("move", args)["error_code"], "BAD_ARGUMENT")
        self.assertFalse(self.mpc.requests or self.mpc.waypoints)

    def test_move_and_image_require_active_motion_manager(self):
        for lifecycle_state in ("unconfigured", "inactive", "unknown"):
            self.client.lifecycle_state = lifecycle_state
            for image_xy in (None, (0.1, 0.2)):
                with self.subTest(lifecycle_state=lifecycle_state, image_xy=image_xy):
                    status, result = self.run_move(
                        self.start_card(hardware_enable=True),
                        image_xy=image_xy,
                    )
                    self.assertEqual((status, result["error_code"]), ("error", "LIFECYCLE_NOT_ACTIVE"))
                    self.assertFalse(self.mpc.requests or self.mpc.waypoints)

    def test_stale_feedback_and_unreachable_target_block_commands(self):
        for target, age, error in ((GOAL, 0.6, "NOT_READY"), ((5.0, 0.0, 0.0), 0.0, "UNREACHABLE")):
            with self.subTest(error=error):
                status, result = self.run_move(self.start_card(hardware_enable=True), target, feedback_age=age)
                self.assertEqual((status, result["error_code"]), ("error", error))
                self.assertFalse(self.mpc.commands)
                self.assertTrue(all(command == "query" for command in self.mpc.requests))

    def test_failed_ik_preflight_blocks_commands(self):
        card = self.start_card(hardware_enable=True)
        error = arm_pose.MotionError("TARGET_IK_FAILED", "No endpoint solution")
        with patch.object(card, "_plan", side_effect=error):
            status, result = self.run_move(card)
        self.assertEqual((status, result["error_code"]), ("error", "TARGET_IK_FAILED"))
        self.assertEqual(self.mpc.requests, ["query"])
        self.assertEqual(self.mpc.commands, [])

    def test_ik_timeout_reports_progress_and_start_state_without_commands(self):
        card = self.start_card(hardware_enable=True)
        solve = arm_pose.FlangeChain.solve
        attempted = []

        def timeout_on_second_waypoint(chain, target, seed, deadline, *, max_delta=None):
            attempted.append(target)
            if len(attempted) == 2:
                raise arm_pose.PlanningTimeout("Flange IK exceeded the preflight time budget")
            return solve(chain, target, seed, deadline, max_delta=max_delta)

        with patch.object(arm_pose.FlangeChain, "solve", timeout_on_second_waypoint):
            status, result = self.run_move(card)
        self.assertEqual((status, result["error_code"]), ("error", "PLANNING_TIMEOUT"))
        details = result["details"]
        self.assertEqual(details["published_frames"], 0)
        self.assertEqual(details["nominal_waypoint"], 2)
        self.assertEqual(details["solved_frames"], 1)
        self.assertEqual(details["last_solved_m"], attempted[0])
        self.assertEqual(details["next_setpoint_m"], attempted[1])
        self.assertEqual(details["start_joint_positions_rad"]["right_arm_yaw_joint"],
                         START_JOINTS["right_arm_yaw_joint"])
        card._router.publish.assert_not_called()

    def test_unsolved_target_diagnostic_reports_endpoint_status(self):
        card = self.start_card()
        chain = arm_pose.FlangeChain("right", START_JOINTS)
        failed = arm_pose.UnsolvedWaypoint(1, 2, chain.initial)
        deadline = time.monotonic() + 5.0
        self.assertEqual(card._explain_unsolved_target(chain, START_POSITION, failed, deadline).code,
                         "IK_PATH_UNRESOLVED")
        self.assertEqual(card._explain_unsolved_target(chain, (5.0, 0.0, 0.0), failed, deadline).code,
                         "TARGET_IK_FAILED")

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
            chain.solve(GOAL, chain.initial, time.monotonic() + 2.0, max_delta=0.0001)

    def test_image_moves_to_the_selected_surface_standoff(self):
        for image_x, goal_x, offset_m in ((-0.3, GOAL[0], None), (0.3, GOAL[0] + 0.01, 0.20)):
            with self.subTest(image_x=image_x, offset_m=offset_m):
                self.setUp()
                card = self.start_card(hardware_enable=True)
                expected = (goal_x, *GOAL[1:])
                rotation = arm_pose._quaternion_matrix(START_ORIENTATION)
                palm = tuple(p + 0.06 * axis for p, axis in zip(expected, rotation[:, 2]))
                origin = (-0.5, 0.0, 0.8)
                ray = tuple(p - c for p, c in zip(palm, origin))
                expected_offset = 0.04 if offset_m is None else offset_m
                scale = 1 + expected_offset / math.hypot(*ray)
                surface = dict(zip("xyz", (c + scale * delta for c, delta in zip(origin, ray))))
                camera_origin = dict(zip("xyz", origin))
                card._camera = Mock()
                card._camera.locate.return_value = {
                    "point": surface, "camera_origin": camera_origin, "pixel": {"u": 100, "v": 200},
                    "depth_m": 0.8, "depth_stamp_ns": 123,
                    "transform_source": "vendor_confirmed_coincident_mount",
                }
                status, result = self.run_move(card, image_xy=(image_x, 0.2), offset_m=offset_m)
                self.assertEqual((status, result["state"]), ("completed", "done"), result)
                card._camera.locate.assert_called_once_with(image_x, 0.2)
                self.assertEqual(result["surface_point"], surface)
                self.assertEqual(result["camera_origin"], camera_origin)
                self.assertEqual(result["offset_m"], expected_offset)
                self.assertLess(math.dist(result["palm_target"], palm), 1e-9)
                self.assertAlmostEqual(math.dist(result["palm_target"], tuple(surface.values())), expected_offset)
                self.assertGreater(result["palm_target"][2], surface["z"])
                self.assertLess(math.dist(result["wrist_target"], expected), 1e-9)
                self.assertLess(math.dist(result["wrist_reached"], expected), 0.00002)
                self.assertGreaterEqual(result["palm_clearance_estimate_m"], expected_offset - 0.01)
                self.assertEqual(result["depth_stamp_ns"], 123)

    def test_reachable_trajectory_adds_frames_to_respect_joint_speed(self):
        card = self.start_card(hardware_enable=True)
        target = (START_POSITION[0] + 0.03, *START_POSITION[1:])
        nominal = list(arm_pose.trajectory(START_POSITION, target, card._speed, card._rate, card._max_step))
        chain = arm_pose.FlangeChain("right", START_JOINTS)
        with self.assertRaises(arm_pose.StepRateExceeded):
            arm_pose.checked_points(chain, START_POSITION, START_ORIENTATION, nominal, card._rate,
                                    card._joint_speed, time.monotonic() + 2.0)
        plan = card._plan("right_pose", self.mpc.feedback(1), START_POSITION, target)
        self.assertGreater(len(plan), len(nominal))
        self.assertEqual(plan[-1].position, target)
        previous_joints = chain.initial
        previous_position = START_POSITION
        for point in plan:
            self.assertLessEqual(math.dist(previous_position, point.position), card._max_step + 1e-9)
            self.assertEqual(point.position[1:], START_POSITION[1:])
            self.assertLessEqual(max(abs(a - b) for a, b in zip(previous_joints, point.joints)),
                                 card._joint_speed / card._rate + 1e-9)
            previous_joints, previous_position = point.joints, point.position
        status, result = self.run_move(card, target)
        self.assertEqual((status, result["state"]), ("completed", "done"))

    def test_reachable_trajectory_that_needs_more_time_reports_action_timeout(self):
        card = self.start_card()
        target = (START_POSITION[0] + 0.03, *START_POSITION[1:])
        with self.assertRaises(arm_pose.MotionError) as failure:
            card._plan("right_pose", self.mpc.feedback(1), START_POSITION, target,
                       motion_deadline=time.monotonic() + 1.1)
        self.assertEqual(failure.exception.code, "ACTION_TIMEOUT")
        self.assertFalse(self.mpc.commands)

    def test_tracking_loss_reports_sent_points_and_actual_displacement(self):
        self.mpc = FakeMotion(follow=False)
        target = (*START_POSITION[:2], START_POSITION[2] + 0.03)
        status, result = self.run_move(self.start_card(hardware_enable=True), target)
        self.assertEqual((status, result["error_code"]), ("error", "TRACKING_LOST"))
        details = result["details"]
        self.assertGreater(details["published_frames"], 0)
        self.assertEqual(len(self.mpc.waypoints), details["published_frames"] + arm_pose.HOLD_REPETITIONS)
        last_motion_point = self.mpc.waypoints[details["published_frames"] - 1]
        self.assertLess(math.dist(details["last_published_m"], last_motion_point[1].position), 0.00002)
        self.assertEqual(details["start_m"], START_POSITION)
        self.assertEqual(details["actual_m"], START_POSITION)
        self.assertEqual(details["actual_displacement_m"], 0)
        self.assertTrue(details["next_setpoint_gap_m"] > details["max_setpoint_gap_m"]
                        or details["max_joint_gap_rad"] > details["joint_gap_limit_rad"])
        self.assertEqual(self.mpc.requests[-1], "query")
        self.assertFalse(self.mpc.running)

    def test_image_validation_and_hardware_gate(self):
        card = self.start_card()
        args = {"side": "right", "image_x": -0.2, "image_y": 0}
        for field, value, error in (
            ("image_x", -1.01, "BAD_ARGUMENT"),
            ("image_y", 1.01, "BAD_ARGUMENT"),
            ("image_y", float("nan"), "BAD_ARGUMENT"),
            ("image_x", True, "BAD_ARGUMENT"),
            ("offset_m", -0.20, "BAD_ARGUMENT"),
            ("offset_m", 0.0, "BAD_ARGUMENT"),
            ("offset_m", float("inf"), "BAD_ARGUMENT"),
            ("offset_m", "0.20", "BAD_ARGUMENT"),
            ("confirm", False, "BAD_ARGUMENT"),
        ):
            with self.subTest(field=field, value=value):
                self.assertEqual(card.dispatch("move_to_image", {**args, field: value})["error_code"], error)
        self.assertEqual(card.dispatch("move_to_image", args)["error_code"], "ARM_POSE_DISABLED")
        self.assertFalse(self.mpc.requests or self.mpc.waypoints)

    def test_image_localization_failure_publishes_no_frames(self):
        card = self.start_card(hardware_enable=True)
        card._camera = Mock()
        for code in ("DEPTH_INVALID", "CAMERA_TF_UNAVAILABLE"):
            with self.subTest(code=code):
                card._camera.locate.side_effect = arm_pose.CameraError(code, "Camera error")
                status, result = self.run_move(card, image_xy=(0.2, -0.1))
                self.assertEqual((status, result["error_code"]), ("error", code))
                card._router.publish.assert_not_called()

    def test_image_unreachable_or_cancelled_before_planning_publishes_no_frames(self):
        card = self.start_card(hardware_enable=True)
        card._camera = Mock()
        location = {"point": {"x": 5.0, "y": 0.0, "z": 0.0},
                    "camera_origin": {"x": 0.0, "y": 0.0, "z": 1.0}, "pixel": {"u": 1, "v": 2},
                    "depth_m": 5.0, "depth_stamp_ns": 123,
                    "transform_source": "vendor_confirmed_coincident_mount"}
        card._camera.locate.return_value = location
        status, result = self.run_move(card, image_xy=(0.2, -0.1))
        self.assertEqual((status, result["error_code"]), ("error", "UNREACHABLE"))
        self.assertEqual(result["surface_point"], location["point"])
        card._router.publish.assert_not_called()

        card._camera.locate.return_value = {**location, "point": {"x": 0.02, "y": 0.0, "z": 1.0}}
        status, result = self.run_move(card, image_xy=(0.2, -0.1), offset_m=0.20)
        self.assertEqual((status, result["error_code"]), ("error", "IMAGE_STANDOFF_UNAVAILABLE"))
        card._router.publish.assert_not_called()

        def cancel_locate(*coordinates):
            card.stop()
            return location

        card._camera.locate.side_effect = cancel_locate
        status, result = self.run_move(card, image_xy=(0.2, -0.1))
        self.assertEqual((status, result["error_code"]), ("cancelled", "CANCELLED"))
        card._camera.wake.assert_called_once()
        card._router.publish.assert_not_called()

    def test_pose_reports_both_wrist_mounting_faces_without_motion(self):
        card = self.start_card()
        card._on_feedback(self.mpc.feedback(1))
        result = card.dispatch("pose", {})
        self.assertEqual((result["state"], result["frame_id"]), ("ok", "base_link"))
        self.assertEqual(tuple(result["left"][axis] for axis in "xyz"), (0.0, 0.18, 0.74))
        self.assertEqual(tuple(result["right"][axis] for axis in "xyz"), START_POSITION)
        # The vendor virtual point sits HAND_EE_OFFSET_M along the flange +Z axis.
        for side, base in (("left", (0.0, 0.18, 0.74)), ("right", START_POSITION)):
            with self.subTest(side=side):
                virtual = tuple(result["points"]["hand_ee"][side][axis] for axis in "xyz")
                self.assertAlmostEqual(math.dist(virtual, base), arm_pose.HAND_EE_OFFSET_M)
        # The left chain of this fake has an identity orientation, so the offset is +Z.
        self.assertAlmostEqual(result["points"]["hand_ee"]["left"]["z"] - 0.74, arm_pose.HAND_EE_OFFSET_M)
        self.assertLess(result["feedback_age_s"], 0.5)
        self.assertFalse(self.mpc.requests or self.mpc.waypoints)

    def test_pose_reports_unavailable_without_fresh_feedback(self):
        card = self.start_card()
        self.assertEqual(card.dispatch("pose", {})["error_code"], "POSE_UNAVAILABLE")
        card._on_feedback(self.mpc.feedback(1))
        message, received_at, stamps = card._latest
        card._latest = (message, received_at - 10.0, stamps)
        result = card.dispatch("pose", {})
        self.assertEqual(result["error_code"], "POSE_UNAVAILABLE")
        self.assertGreater(result["feedback_age_s"], 0.5)
        self.assertEqual(card.dispatch("pose", {"extra": 1})["error_code"], "BAD_ARGUMENT")
        self.assertFalse(self.mpc.requests or self.mpc.waypoints)

    def test_at_target_completes_without_touching_mpc(self):
        status, result = self.run_move(self.start_card(hardware_enable=True), START_POSITION)
        self.assertEqual((status, result["state"]), ("completed", "already_at_target"))
        self.assertFalse(self.mpc.requests or self.mpc.waypoints)

    def test_running_mpc_blocks_direct_commands(self):
        self.mpc.running = True
        status, result = self.run_move(self.start_card(hardware_enable=True))
        self.assertEqual((status, result["error_code"]), ("error", "MPC_ACTIVE"))
        self.assertEqual(self.mpc.requests, ["query"])
        self.assertFalse(self.mpc.commands)

    def test_unknown_mpc_status_blocks_motion(self):
        card = self.start_card(hardware_enable=True)
        with patch.object(self.mpc, "query_mpc", return_value=SimpleNamespace(result=True, message="{}")):
            status, result = self.run_move(card)
        self.assertEqual((status, result["error_code"]), ("error", "MPC_UNAVAILABLE"))
        self.assertFalse(self.mpc.commands)

    def test_stale_or_incomplete_joint_feedback_blocks_motion(self):
        for overrides in ({"age_ms": 501}, {"joints": {}}):
            with self.subTest(overrides=overrides):
                card = self.start_card(hardware_enable=True)
                snapshot = {**self.client.snapshot(), **overrides}
                with patch.object(self.client, "snapshot", return_value=snapshot):
                    status, result = self.run_move(card)
                self.assertEqual((status, result["error_code"]), ("error", "NOT_READY"))
                self.assertFalse(self.mpc.commands)

    def test_move_publishes_only_target_arm_joint_positions(self):
        card = self.start_card(hardware_enable=True)
        status, result = self.run_move(card)
        self.assertEqual((status, result["state"], result["frame_id"]), ("completed", "done", "base_link"))
        self.assertTrue(self.mpc.commands)
        for command in self.mpc.commands:
            self.assertEqual(tuple(command), arm_pose._arm_joint_names("right"))
        self.assertEqual(set(self.mpc.requests), {"query"})

    def test_ready_fsm_blocks_motion(self):
        self.client.fsm_state = 3
        status, result = self.run_move(self.start_card(hardware_enable=True))
        self.assertEqual((status, result["error_code"]), ("error", "NOT_READY"))
        self.assertFalse(self.mpc.requests or self.mpc.commands)

    def test_stale_active_fsm_blocks_motion(self):
        self.client.fsm_age_ms = 2501
        status, result = self.run_move(self.start_card(hardware_enable=True))
        self.assertEqual((status, result["error_code"]), ("error", "NOT_READY"))
        self.assertFalse(self.mpc.commands)

    def test_motion_manager_leaving_active_blocks_next_frame(self):
        card = self.start_card(hardware_enable=True)
        publish = self.mpc.publish

        def deactivate(positions):
            self.client.lifecycle_state = "inactive"
            return publish(positions)

        card._router.publish.side_effect = deactivate
        status, result = self.run_move(card)
        self.assertEqual((status, result["error_code"]), ("error", "LIFECYCLE_NOT_ACTIVE"))
        self.assertEqual(len(self.mpc.commands), 1 + arm_pose.HOLD_REPETITIONS)

    def test_tracking_deadline_blocks_publication_even_after_feedback_recovers(self):
        card = self.start_card(hardware_enable=True)
        baseline = self.mpc.feedback(1)
        names = arm_pose._arm_joint_names("right")
        point = arm_pose.Waypoint(START_POSITION, START_ORIENTATION, tuple(START_JOINTS[name] for name in names))
        tracking = {"start_m": START_POSITION, "published_frames": 0}
        with (patch.object(arm_pose.time, "monotonic", side_effect=[1.0, 2.01]),
              patch.object(card, "_feedback", return_value=(baseline, 2.0, (1, 1, 1)))):
            with self.assertRaises(arm_pose.MotionError) as failure:
                card._send(baseline, "right_pose", names, {"knee_joint": START_JOINTS["knee_joint"]}, point,
                           tracking, deadline=3.0)
        self.assertEqual(failure.exception.code, "TRACKING_LOST")
        self.assertFalse(self.mpc.commands)

    def test_steady_state_joint_lag_does_not_stall_the_stream(self):
        card = self.start_card(hardware_enable=True)
        baseline = self.mpc.feedback(1)
        names = arm_pose._arm_joint_names("right")
        stationary = {name: START_JOINTS[name] for name in arm_pose.FIXED_BODY_JOINTS}
        # The robot tripped on max_joint_gap_rad=0.0150023 against the old 0.015
        # gate: one planned step plus a 2.3 urad steady-state error behind it.
        measured = {name: START_JOINTS[name] - 0.0000023 for name in names}
        point = arm_pose.Waypoint(START_POSITION, (),
                                  tuple(START_JOINTS[name] + 0.015 for name in names))
        tracking = {"start_m": START_POSITION, "published_frames": 0}
        published = []
        card._router.publish.side_effect = lambda positions: published.append(positions) or True
        with (patch.object(card, "_joint_feedback", return_value={**measured, **stationary}),
              patch.object(card, "_feedback", return_value=(baseline, time.monotonic(), (1, 1, 1)))):
            card._send(baseline, "right_pose", names, stationary, point, tracking,
                       deadline=time.monotonic() + 5.0)
        self.assertEqual(len(published), 1)
        self.assertEqual(set(published[0]), set(names))

    def test_idle_vendor_body_publisher_is_reported_but_not_blocking(self):
        # The Q5 stack keeps mpc_policy_node registered on the body command topic
        # while MPC is stopped; it sends nothing, so it must not block motion.
        card = self.start_card(hardware_enable=True)
        card._router.status.return_value["other_publishers"] = [
            {"node_name": "mpc_policy_node", "node_namespace": "/"}]
        status, result = self.run_move(card)
        self.assertEqual(status, "completed")
        self.assertTrue(self.mpc.commands)

    def test_idle_vendor_publisher_is_recorded_in_tracking_details(self):
        card = self.start_card(hardware_enable=True)
        card._router.status.return_value["other_publishers"] = [
            {"node_name": "mpc_policy_node", "node_namespace": "/"}]
        baseline = self.mpc.feedback(1)
        names = arm_pose._arm_joint_names("right")
        point = arm_pose.Waypoint(START_POSITION, START_ORIENTATION, tuple(START_JOINTS[name] for name in names))
        tracking = {"start_m": START_POSITION, "published_frames": 0}
        with (patch.object(arm_pose.time, "monotonic", side_effect=[1.0, 2.01]),
              patch.object(card, "_feedback", return_value=(baseline, 2.0, (1, 1, 1)))):
            with self.assertRaises(arm_pose.MotionError) as failure:
                card._send(baseline, "right_pose", names, {"knee_joint": START_JOINTS["knee_joint"]}, point,
                           tracking, deadline=3.0)
        self.assertEqual(failure.exception.code, "TRACKING_LOST")
        self.assertEqual(failure.exception.details["other_body_publishers"],
                         [{"node_name": "mpc_policy_node", "node_namespace": "/"}])
        self.assertFalse(self.mpc.commands)

    def test_missing_or_duplicate_body_publisher_blocks_motion(self):
        for count, error in ((0, "ROS_UNAVAILABLE"), (2, "COMMAND_IN_PROGRESS")):
            with self.subTest(count=count):
                card = self.start_card(hardware_enable=True)
                card._router.status.return_value["same_name_publisher_count"] = count
                status, result = self.run_move(card)
                self.assertEqual((status, result["error_code"]), ("error", error))
                self.assertFalse(self.mpc.commands)

    def test_config_cannot_raise_cartesian_or_joint_limits(self):
        card = arm_pose.make_plugin({"max_cartesian_step_m": 0.1, "max_cartesian_speed_m_s": 1.0,
                                     "max_joint_speed_rad_s": 1.0}, "", object(), self.client)
        self.assertEqual((card._max_step, card._speed, card._joint_speed), (0.008, 0.08, 0.15))

    def test_leg_joint_motion_aborts_the_move(self):
        card = self.start_card(hardware_enable=True)
        publish = self.mpc.publish

        def move_knee(positions):
            self.mpc.joint_overrides["knee_joint"] = START_JOINTS["knee_joint"] + 0.03
            return publish(positions)

        card._router.publish.side_effect = move_knee
        status, result = self.run_move(card)
        self.assertEqual((status, result["error_code"]), ("error", "NON_TARGET_MOVED"))
        self.assertEqual(result["details"]["non_target"], "knee_joint")
        self.assertEqual(result["details"]["published_frames"], 1)
        self.assertEqual(len(self.mpc.commands), 1 + arm_pose.HOLD_REPETITIONS)

    def test_head_motion_during_a_move_is_ignored(self):
        card = self.start_card(hardware_enable=True)
        publish = self.mpc.publish

        def move_head(positions):
            self.mpc.head_position = (0.03, 0.0, 1.4)
            return publish(positions)

        card._router.publish.side_effect = move_head
        status, result = self.run_move(card)
        self.assertEqual(status, "completed")
        self.assertEqual(self.mpc.head_position, (0.03, 0.0, 1.4))

    def test_mpc_activation_during_move_aborts_before_next_command(self):
        card = self.start_card(hardware_enable=True)
        publish = self.mpc.publish

        def activate_mpc(positions):
            self.mpc.running = True
            return publish(positions)

        card._router.publish.side_effect = activate_mpc
        status, result = self.run_move(card)
        self.assertEqual((status, result["error_code"]), ("error", "MPC_ACTIVE"))
        self.assertEqual(len(self.mpc.commands), 1 + arm_pose.HOLD_REPETITIONS)

    def test_direct_arm_owner_blocks_move_and_image(self):
        card = self.start_card(hardware_enable=True)
        router = self.client._q5_body_command_router
        self.assertTrue(router.acquire("arm_control"))
        for image_xy in (None, (0.1, 0.2)):
            with self.subTest(image_xy=image_xy):
                status, result = self.run_move(card, image_xy=image_xy)
                self.assertEqual((status, result["error_code"]), ("error", "COMMAND_IN_PROGRESS"))
                self.assertFalse(self.mpc.requests or self.mpc.waypoints)
                self.assertFalse(router.acquire("arm_gesture"))

    def test_cancel_stops_sending_and_releases_body_command_lease(self):
        card = self.start_card(hardware_enable=True)
        router = self.client._q5_body_command_router
        status, result = self.run_move(card, cancel=True)
        self.assertEqual((status, result["error_code"]), ("cancelled", "CANCELLED"))
        self.assertEqual(len(self.mpc.commands), 1 + arm_pose.HOLD_REPETITIONS)
        self.assertEqual(set(self.mpc.requests), {"query"})
        self.assertTrue(router.acquire("arm_gesture"))
        router.release("arm_gesture")

    def test_cancel_commands_the_measured_joint_positions_as_hold(self):
        card = self.start_card(hardware_enable=True)
        self.mpc.follow = False
        status, result = self.run_move(card, cancel=True)
        self.assertEqual((status, result["error_code"]), ("cancelled", "CANCELLED"))
        names = arm_pose._arm_joint_names("right")
        holds = self.mpc.commands[-arm_pose.HOLD_REPETITIONS:]
        self.assertEqual(len(holds), arm_pose.HOLD_REPETITIONS)
        for hold in holds:
            self.assertEqual(tuple(hold), names)
            for name in names:
                self.assertAlmostEqual(hold[name], START_JOINTS[name], places=9)

    def test_failed_move_also_commands_the_measured_joint_positions(self):
        self.mpc = FakeMotion(follow=False)
        target = (*START_POSITION[:2], START_POSITION[2] + 0.03)
        status, result = self.run_move(self.start_card(hardware_enable=True), target)
        self.assertEqual((status, result["error_code"]), ("error", "TRACKING_LOST"))
        names = arm_pose._arm_joint_names("right")
        holds = self.mpc.commands[-arm_pose.HOLD_REPETITIONS:]
        self.assertEqual(len(holds), arm_pose.HOLD_REPETITIONS)
        for hold in holds:
            self.assertEqual(tuple(hold), names)
            for name in names:
                self.assertAlmostEqual(hold[name], START_JOINTS[name], places=9)

    def test_no_hold_is_sent_when_nothing_was_commanded(self):
        self.mpc.follow = False
        self.client.fsm_state = 3
        status, result = self.run_move(self.start_card(hardware_enable=True))
        self.assertEqual((status, result["error_code"]), ("error", "NOT_READY"))
        self.assertEqual(self.mpc.commands, [])


if __name__ == "__main__":
    unittest.main()
