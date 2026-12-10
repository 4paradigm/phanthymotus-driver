"""Offline Q5 arm_pose regressions. Run directly with Python and NumPy."""

import json
import math
import struct
import threading
import time
from types import SimpleNamespace
import unittest
from unittest.mock import Mock, call, patch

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
        point = arm_pose.Waypoint(tuple(position), tuple(arm_pose.quaternion_from_matrix(rotation)))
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

    def start_card(self, *, hardware_enable=False):
        card = arm_pose.make_plugin({"hardware_enable": hardware_enable}, "", object(), self.client)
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

    def run_move(self, card, target=GOAL, *, feedback_age=0.0, cancel=False, direction=None, distance_m=None):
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
            if direction is None:
                args.update(zip("xyz", target))
                started = card.dispatch("move", args)
            else:
                # Canvas may submit hidden fields from the other actions.
                started = card.dispatch("jog", dict(args, direction=direction, distance_m=distance_m,
                                                    image_x=0, image_y=0, x=0, y=0, z=0))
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
        actions = {"start", "move", "jog", "locate_xy", "stop", "info"}
        self.assertEqual(set(schema["properties"]["action"]["enum"]), actions)
        self.assertEqual(set(schema["x-action-params"]), actions)
        self.assertIs(schema["x-is-dangerous"], True)
        self.assertNotIn("confirm", schema["properties"])
        self.assertEqual(schema["x-action-params"]["move"]["params"], ["side", "x", "y", "z"])
        self.assertEqual(schema["x-action-params"]["jog"]["params"], ["side", "direction", "distance_m"])
        self.assertEqual(schema["x-action-params"]["locate_xy"]["params"], ["image_x", "image_y"])
        for action in ("start", "stop", "info"):
            self.assertEqual(schema["x-action-params"][action]["params"], [])
        self.assertEqual(set(schema["x-resource"]), {"arm_l", "arm_r", "head", "waist", "leg", "base"})
        self.assertEqual(schema["x-completion"]["actions"], ["move", "jog"])
        self.assertEqual(card.dispatch("info", {})["state"], "idle")
        reply = card.dispatch("move", {"side": "right", **dict(zip("xyz", GOAL))})
        self.assertEqual(reply["error_code"], "ARM_POSE_DISABLED")
        self.assertFalse(self.mpc.requests or self.mpc.waypoints)

    def test_locate_xy_returns_a_base_link_point_without_motion(self):
        transport = arm_pose._RosTransport.__new__(arm_pose._RosTransport)
        transport.node = Mock()
        transport._camera_data = threading.Condition()
        transport._image_type = object()
        transport._depth_qos = object()
        transport._depth_subscription = object()
        transport._depth_subscribed_at = time.monotonic()
        stamp = SimpleNamespace(nanoseconds=123)
        header = SimpleNamespace(frame_id="color_optical_frame", stamp=stamp)
        depth = SimpleNamespace(header=header, width=2, height=2, encoding="16UC1",
                                step=6, is_bigendian=True, data=struct.pack(">6H", 0, 1000, 0, 1000, 2000, 0))
        info = SimpleNamespace(header=header, width=2, height=2, k=(2, 0, 0, 0, 2, 0, 0, 0, 1), d=[])
        transport._on_depth(depth)
        transport._on_camera_info(info)
        transform = SimpleNamespace(rotation=SimpleNamespace(x=0, y=0, z=0, w=1),
                                    translation=SimpleNamespace(x=2, y=3, z=4))
        transport._tf = Mock()
        transport._tf.lookup_transform.return_value = SimpleNamespace(transform=transform)
        card = arm_pose.make_plugin({"allow_camera_mount_estimate": True}, "", object(), self.client)
        with patch.object(arm_pose, "_RosTransport", return_value=transport):
            card.dispatch("start", {})
        class DisconnectedTF(LookupError):
            pass

        class ExtrapolatedTF(LookupError):
            pass

        class MissingTF(LookupError):
            pass

        modules = {
            "rclpy.duration": SimpleNamespace(Duration=lambda *, seconds: seconds),
            "rclpy.time": SimpleNamespace(Time=SimpleNamespace(from_msg=lambda msg: msg)),
            "tf2_ros": SimpleNamespace(TransformException=LookupError, ConnectivityException=DisconnectedTF,
                                       ExtrapolationException=ExtrapolatedTF, LookupException=MissingTF),
        }
        with patch.dict("sys.modules", modules):
            result = card.dispatch("locate_xy", {
                "image_x": 0, "image_y": 0, "side": "left", "x": 0.2,
            })
            self.assertEqual(result, {"state": "located", "frame_id": "base_link",
                                      "point": {"x": 3.0, "y": 4.0, "z": 6.0}, "depth_m": 2.0,
                                      "pixel": {"u": 1, "v": 1}, "depth_stamp_ns": 123,
                                      "transform_source": "tf"})
            transport._tf.lookup_transform.assert_called_once_with("base_link", "color_optical_frame", stamp)
            self.assertEqual(card.dispatch("locate_xy", {"image_x": -1, "image_y": -1})["error_code"],
                             "DEPTH_INVALID")
            transport._tf.lookup_transform.side_effect = LookupError
            self.assertEqual(card.dispatch("locate_xy", {"image_x": 1, "image_y": 1})["error_code"],
                             "CAMERA_TF_UNAVAILABLE")

            half_turn_component = math.sqrt(0.5)
            base_from_head = SimpleNamespace(
                rotation=SimpleNamespace(x=0, y=0, z=half_turn_component, w=half_turn_component),
                translation=transform.translation,
            )
            camera_from_optical = SimpleNamespace(
                rotation=transform.rotation, translation=SimpleNamespace(x=0, y=1, z=0),
            )
            transport._tf.lookup_transform.reset_mock()
            transport._tf.lookup_transform.side_effect = [
                DisconnectedTF(), ExtrapolatedTF("TF has not arrived"),
                SimpleNamespace(transform=base_from_head),
                MissingTF("camera_link not available"),
                SimpleNamespace(transform=camera_from_optical),
            ]
            estimate = card.dispatch("locate_xy", {"image_x": 0, "image_y": 0})
            self.assertEqual(estimate["state"], "estimated")
            self.assertEqual(estimate["transform_source"], "assumed_coincident_mount")
            for axis, expected in zip("xyz", (0.0, 4.0, 6.0)):
                self.assertAlmostEqual(estimate["point"][axis], expected)
            self.assertEqual(transport._tf.lookup_transform.call_args_list, [
                call("base_link", "color_optical_frame", stamp),
                call("base_link", "head_rs_link", stamp),
                call("base_link", "head_rs_link", stamp, timeout=0.5),
                call("camera_link", "color_optical_frame", stamp),
                call("camera_link", "color_optical_frame", stamp, timeout=0.5),
            ])
            fixed_config = {
                "allow_camera_mount_estimate": True,
                "depth_max_age_s": 1.5,
                "camera_link_from_optical": {
                    "optical_frame": "color_optical_frame",
                    "rotation_xyzw": [0, 0, 0, 1],
                    "translation_xyz_m": [0, 1, 0],
                },
            }
            fixed_card = arm_pose.make_plugin(fixed_config, "", object(), self.client)
            with patch.object(arm_pose, "_RosTransport", return_value=transport):
                fixed_card.dispatch("start", {})
            transport._tf.lookup_transform.reset_mock()
            transport._tf.lookup_transform.side_effect = [
                DisconnectedTF(), SimpleNamespace(transform=base_from_head),
            ]
            transport._depth = depth, time.monotonic() - 1.2
            fixed_result = fixed_card.dispatch("locate_xy", {"image_x": 0, "image_y": 0})
            self.assertEqual(fixed_result["state"], "estimated")
            self.assertEqual(fixed_result["transform_source"], "configured_camera_tf_assumed_coincident_mount")
            self.assertEqual(fixed_result["point"], estimate["point"])
            self.assertEqual(transport._tf.lookup_transform.call_args_list, [
                call("base_link", "color_optical_frame", stamp),
                call("base_link", "head_rs_link", stamp),
            ])
            transport._on_depth(depth)
            transport._tf.lookup_transform.side_effect = [DisconnectedTF(), LookupError("missing head transform")]
            error = card.dispatch("locate_xy", {"image_x": 0, "image_y": 0})
            self.assertEqual(error, {"state": "error", "error_code": "CAMERA_TF_UNAVAILABLE",
                                     "message": "Camera-to-base_link transform unavailable"})
            transport.node.get_logger.return_value.warning.assert_called_with(
                "TF base_link <- head_rs_link at depth stamp 123 ns: LookupError: missing head transform"
            )
            transport._depth = depth, time.monotonic() - 2
            with patch.object(transport._camera_data, "wait_for", side_effect=lambda check, timeout: check()) as wait:
                self.assertEqual(fixed_card.dispatch("locate_xy", {"image_x": 0, "image_y": 0})["error_code"],
                                 "DEPTH_UNAVAILABLE")
                self.assertEqual(wait.call_args.kwargs["timeout"], 2.0)
            self.assertIn("camera_info_received=True", transport.node.get_logger.return_value.warning.call_args.args[0])

            def deliver_fresh_depth(check, timeout):
                self.assertFalse(check())
                transport._on_depth(depth)
                return check()

            transport._tf.lookup_transform.side_effect = None
            with patch.object(transport._camera_data, "wait_for", side_effect=deliver_fresh_depth):
                result = card.dispatch("locate_xy", {"image_x": 0, "image_y": 0})
                self.assertEqual(result["state"], "located")

            # A long-running stall recreates only the depth subscription. Failed
            # retries share the same cooldown, keeping the original cache stale.
            transport._depth_subscribed_at = time.monotonic() - 120
            transport._depth = depth, transport._depth_subscribed_at
            previous_subscription = transport._depth_subscription
            with patch.object(transport._camera_data, "wait_for", side_effect=lambda check, timeout: check()):
                for _ in range(2):
                    result = card.dispatch("locate_xy", {"image_x": 0, "image_y": 0})
                    self.assertEqual(result["error_code"], "DEPTH_UNAVAILABLE")
            transport.node.destroy_subscription.assert_called_once_with(previous_subscription)
            transport.node.create_subscription.assert_called_once_with(
                transport._image_type, arm_pose.DEPTH_TOPIC, transport._on_depth, transport._depth_qos)
            with patch.object(transport._camera_data, "wait_for", side_effect=deliver_fresh_depth):
                result = card.dispatch("locate_xy", {"image_x": 0, "image_y": 0})
                self.assertEqual(result["state"], "located")
        self.assertEqual(card.dispatch("locate_xy", {"image_x": 0, "image_y": 2})["error_code"], "BAD_ARGUMENT")
        self.assertEqual(card.dispatch("locate_xy", {"image_x": 0, "image_y": 0, "name": "cup"})["error_code"],
                         "BAD_ARGUMENT")
        self.assertEqual(card.dispatch("info", {})["state"], "idle")

    def test_rejects_invalid_arguments(self):
        card = self.start_card(hardware_enable=True)
        for invalid in ({"x": float("nan")}, {"z": True}, {"side": "head"}, {"extra": 1}, {"confirm": False}):
            with self.subTest(invalid=invalid):
                args = {"side": "right", **dict(zip("xyz", GOAL)), **invalid}
                self.assertEqual(card.dispatch("move", args)["error_code"], "BAD_ARGUMENT")
        self.assertFalse(self.mpc.requests or self.mpc.waypoints)

    def test_move_and_jog_require_active_motion_manager(self):
        for lifecycle_state in ("unconfigured", "inactive", "unknown"):
            self.client.lifecycle_state = lifecycle_state
            for direction in (None, "up"):
                with self.subTest(lifecycle_state=lifecycle_state, direction=direction):
                    status, result = self.run_move(
                        self.start_card(hardware_enable=True), direction=direction, distance_m=0.03,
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

    def test_jog_moves_even_when_distance_is_below_absolute_move_tolerance(self):
        card = self.start_card(hardware_enable=True)
        status, result = self.run_move(card, direction="up", distance_m=0.005)
        expected = (*START_POSITION[:2], START_POSITION[2] + 0.005)
        self.assertEqual((status, result["state"], result["target"]), ("completed", "done", expected))
        self.assertLess(math.dist(self.mpc.waypoints[-1][1].position, expected), 0.00002)

    def test_reachable_trajectory_adds_frames_to_respect_joint_speed(self):
        card = self.start_card(hardware_enable=True)
        target = (START_POSITION[0] + 0.03, *START_POSITION[1:])
        nominal = list(arm_pose.trajectory(START_POSITION, target, card._speed, card._rate, card._max_step))
        chain = arm_pose.FlangeChain("right", START_JOINTS)
        with self.assertRaises(arm_pose.StepRateExceeded):
            arm_pose.checked_points(chain, START_POSITION, START_ORIENTATION, nominal, card._rate,
                                    card._joint_speed, time.monotonic() + 2.0, keep_orientation=False)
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
        status, result = self.run_move(self.start_card(hardware_enable=True), direction="up", distance_m=0.03)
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

    def test_jog_validation_and_hardware_gate(self):
        card = self.start_card()
        args = {"side": "right", "direction": "left", "distance_m": 0.01}
        for field, value, error in (
            ("distance_m", 0.0, "BAD_ARGUMENT"),
            ("distance_m", 0.051, "BAD_ARGUMENT"),
            ("distance_m", float("nan"), "BAD_ARGUMENT"),
            ("direction", "diagonal", "BAD_ARGUMENT"),
            ("confirm", False, "BAD_ARGUMENT"),
        ):
            with self.subTest(field=field, value=value):
                self.assertEqual(card.dispatch("jog", {**args, field: value})["error_code"], error)
        self.assertEqual(card.dispatch("jog", args)["error_code"], "ARM_POSE_DISABLED")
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

    def test_non_target_joint_motion_aborts_even_when_head_pose_is_unchanged(self):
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

    def test_head_displacement_reports_poses_and_frames(self):
        card = self.start_card(hardware_enable=True)
        publish = self.mpc.publish

        def move_head(positions):
            self.mpc.head_position = (0.03, 0.0, 1.4)
            return publish(positions)

        card._router.publish.side_effect = move_head
        status, result = self.run_move(card)
        self.assertEqual((status, result["error_code"]), ("error", "NON_TARGET_MOVED"))
        details = result["details"]
        self.assertEqual(details["non_target"], "head_pose")
        self.assertEqual(details["non_target_start_m"], (0.0, 0.0, 1.4))
        self.assertEqual(details["non_target_actual_m"], self.mpc.head_position)
        self.assertEqual(details["published_frames"], 1)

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

    def test_direct_arm_owner_blocks_pose_move_and_jog(self):
        card = self.start_card(hardware_enable=True)
        router = self.client._q5_body_command_router
        self.assertTrue(router.acquire("arm_control"))
        for direction in (None, "up"):
            with self.subTest(direction=direction):
                status, result = self.run_move(card, direction=direction, distance_m=0.01)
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
        status, result = self.run_move(self.start_card(hardware_enable=True), direction="up", distance_m=0.03)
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
