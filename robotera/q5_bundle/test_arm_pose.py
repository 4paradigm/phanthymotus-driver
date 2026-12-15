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
        # Recover the actual flange orientation (these fixtures start near a half turn about X).
        r = rotation
        x = math.sqrt(1 + r[0, 0] - r[1, 1] - r[2, 2]) / 2
        orientation = (x, (r[0, 1] + r[1, 0]) / (4*x), (r[0, 2] + r[2, 0]) / (4*x),
                       (r[2, 1] - r[1, 2]) / (4*x))
        point = arm_pose.Waypoint(tuple(position), orientation)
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


def make_camera():
    """Build a DepthCamera without ROS: only the cached depth/TF state is used."""
    camera = arm_pose.DepthCamera.__new__(arm_pose.DepthCamera)
    camera.node = Mock()
    camera._depth_max_age_s = arm_pose.DEPTH_MAX_AGE_S
    camera._cancel = threading.Event()
    camera._stopped = threading.Event()
    camera._camera_data = threading.Condition()
    camera._image_type = object()
    camera._depth_qos = object()
    camera._camera_group = object()
    camera._depth_frames = 0
    camera._info_received_at = None
    camera._depth_subscription = object()
    camera._depth_subscribed_at = time.monotonic()
    camera._depth = None
    camera._camera_info = None
    camera._tf = Mock()
    return camera


class CameraPointTests(unittest.TestCase):
    def test_object_depth_selection_uses_one_frame_and_rejects_missing_or_tied_depth(self):
        camera = make_camera()
        header = SimpleNamespace(frame_id="rgb", stamp=SimpleNamespace(nanoseconds=12))
        info = SimpleNamespace(header=header, width=4, height=1, k=(1, 0, 0, 0, 1, 0, 0, 0, 1), d=[])
        depth = SimpleNamespace(header=header, width=4, height=1, step=8, encoding="16UC1",
                                is_bigendian=False, data=struct.pack("<4H", 1700, 500, 500, 0))
        camera._on_depth(depth)
        camera._on_camera_info(info)
        modules = {"rclpy.time": SimpleNamespace(Time=SimpleNamespace(from_msg=lambda msg: msg)),
                   "tf2_ros": SimpleNamespace(ExtrapolationException=LookupError)}
        far, near, tied, missing = (-1, 0), (-0.5, 0), (0, 0), (0.5, 0)
        with patch.dict("sys.modules", modules), patch.object(camera, "_locate_frame",
                                                             side_effect=lambda *args: {}) as locate:
            for selector, expected in (("nearest", near), ("farthest", far)):
                result = camera.locate(*far, candidates=[far, near], selector=selector)
                self.assertEqual(result["position"], expected)
                locate.assert_called_with(depth, info, *expected, header.stamp)
            with self.assertRaises(arm_pose.MotionError) as err:
                camera.locate(*near, candidates=[near, tied], selector="nearest")
            self.assertEqual(err.exception.code, "TARGET_AMBIGUOUS")
            with self.assertRaises(arm_pose.CameraError) as err:
                camera.locate(*near, candidates=[near, missing], selector="farthest")
            self.assertEqual(err.exception.code, "DEPTH_INVALID")
            self.assertEqual(locate.call_count, 2)

    def test_cancellation_wakes_a_wait_for_depth(self):
        camera = make_camera()
        waiting = threading.Event()
        failures = []
        original_wait_for = camera._camera_data.wait_for

        def wait_for_depth(check, timeout):
            waiting.set()
            return original_wait_for(check, timeout)

        def locate():
            try:
                camera.locate(0, 0)
            except arm_pose.CameraError as exc:
                failures.append(exc.code)

        modules = {"rclpy.time": SimpleNamespace(Time=SimpleNamespace()),
                   "tf2_ros": SimpleNamespace(ExtrapolationException=LookupError)}
        with (patch.dict("sys.modules", modules),
              patch.object(camera._camera_data, "wait_for", side_effect=wait_for_depth)):
            worker = threading.Thread(target=locate, daemon=True)
            worker.start()
            self.assertTrue(waiting.wait(1))
            camera._cancel.set()
            camera.wake()
            worker.join(1)
        self.assertFalse(worker.is_alive())
        self.assertEqual(failures, ["CANCELLED"])

    def test_locate_returns_a_base_link_point_through_tf(self):
        camera = make_camera()
        stamp = SimpleNamespace(nanoseconds=123)
        header = SimpleNamespace(frame_id="color_optical_frame", stamp=stamp)
        depth = SimpleNamespace(header=header, width=2, height=2, encoding="16UC1",
                                step=6, is_bigendian=True, data=struct.pack(">6H", 0, 1000, 0, 1000, 2000, 0))
        info = SimpleNamespace(header=header, width=2, height=2, k=(2, 0, 0, 0, 2, 0, 0, 0, 1), d=[])
        camera._on_depth(depth)
        camera._on_camera_info(info)
        transform = SimpleNamespace(rotation=SimpleNamespace(x=0, y=0, z=0, w=1),
                                    translation=SimpleNamespace(x=2, y=3, z=4))
        camera._tf.lookup_transform.return_value = SimpleNamespace(transform=transform)

        class ExtrapolatedTF(LookupError):
            pass

        class MissingTF(LookupError):
            pass

        modules = {
            "rclpy.duration": SimpleNamespace(Duration=lambda *, seconds: seconds),
            "rclpy.time": SimpleNamespace(Time=SimpleNamespace(from_msg=lambda msg: msg)),
            "tf2_ros": SimpleNamespace(TransformException=LookupError,
                                       ExtrapolationException=ExtrapolatedTF, LookupException=MissingTF),
        }
        with patch.dict("sys.modules", modules):
            result = camera.locate(0, 0)
            self.assertEqual(result, {"state": "located", "frame_id": "base_link",
                                      "point": {"x": 5.0, "y": 7.0, "z": 10.0}, "depth_m": 2.0,
                                      "camera_origin": {"x": 4.0, "y": 6.0, "z": 8.0},
                                      "pixel": {"u": 1, "v": 1}, "depth_stamp_ns": 123,
                                      "transform_source": "vendor_confirmed_coincident_mount"})
            self.assertEqual(camera._tf.lookup_transform.call_args_list, [
                call("camera_link", "color_optical_frame", stamp),
                call("base_link", "head_rs_link", stamp),
            ])

            with self.assertRaises(arm_pose.CameraError) as failure:
                camera.locate(-1, -1)
            self.assertEqual(failure.exception.code, "DEPTH_INVALID")

            camera._tf.lookup_transform.side_effect = LookupError
            with self.assertRaises(arm_pose.CameraError) as failure:
                camera.locate(1, 1)
            self.assertEqual(failure.exception.code, "CAMERA_TF_UNAVAILABLE")

            half_turn_component = math.sqrt(0.5)
            base_from_head = SimpleNamespace(
                rotation=SimpleNamespace(x=0, y=0, z=half_turn_component, w=half_turn_component),
                translation=transform.translation,
            )
            camera_from_optical = SimpleNamespace(
                rotation=transform.rotation, translation=SimpleNamespace(x=0, y=1, z=0),
            )
            camera._tf.lookup_transform.reset_mock()
            camera._tf.lookup_transform.side_effect = [
                MissingTF("camera_link not available"),
                SimpleNamespace(transform=camera_from_optical),
                ExtrapolatedTF("TF has not arrived"),
                SimpleNamespace(transform=base_from_head),
            ]
            location = camera.locate(0, 0)
            self.assertEqual(location["state"], "located")
            self.assertEqual(location["transform_source"], "vendor_confirmed_coincident_mount")
            for axis, expected in zip("xyz", (0.0, 4.0, 6.0)):
                self.assertAlmostEqual(location["point"][axis], expected)
            for axis, expected in zip("xyz", (1.0, 3.0, 4.0)):
                self.assertAlmostEqual(location["camera_origin"][axis], expected)
            self.assertEqual(camera._tf.lookup_transform.call_args_list, [
                call("camera_link", "color_optical_frame", stamp),
                call("camera_link", "color_optical_frame", stamp, timeout=0.5),
                call("base_link", "head_rs_link", stamp),
                call("base_link", "head_rs_link", stamp, timeout=0.5),
            ])

            camera._tf.lookup_transform.side_effect = [
                SimpleNamespace(transform=camera_from_optical),
                LookupError("missing head transform"),
            ]
            with self.assertRaises(arm_pose.CameraError) as failure:
                camera.locate(0, 0)
            self.assertEqual(failure.exception.code, "CAMERA_TF_UNAVAILABLE")
            camera.node.get_logger.return_value.warning.assert_called_with(
                "TF base_link <- head_rs_link at depth stamp 123 ns: LookupError: missing head transform"
            )

            new_stamp = SimpleNamespace(nanoseconds=124)
            new_header = SimpleNamespace(frame_id=header.frame_id, stamp=new_stamp)
            new_depth = SimpleNamespace(**(vars(depth) | {"header": new_header}))
            camera._tf.lookup_transform.reset_mock()
            camera._tf.lookup_transform.side_effect = [
                SimpleNamespace(transform=camera_from_optical),
                ExtrapolatedTF("Depth frame predates the TF buffer"),
                ExtrapolatedTF("Depth frame predates the TF buffer"),
                SimpleNamespace(transform=camera_from_optical),
                SimpleNamespace(transform=base_from_head),
            ]

            def deliver_newer_depth(check, timeout):
                if check():
                    return True
                camera._on_depth(depth)
                self.assertFalse(check(), "A duplicate depth timestamp must not be retried")
                camera._on_depth(new_depth)
                return check()

            with patch.object(camera._camera_data, "wait_for", side_effect=deliver_newer_depth):
                self.assertEqual(camera.locate(0, 0)["depth_stamp_ns"], 124)
            self.assertEqual(camera._tf.lookup_transform.call_args_list[-2:], [
                call("camera_link", "color_optical_frame", new_stamp),
                call("base_link", "head_rs_link", new_stamp),
            ])

            camera._depth = depth, time.monotonic() - 2
            with patch.object(camera._camera_data, "wait_for", side_effect=lambda check, timeout: check()) as wait:
                with self.assertRaises(arm_pose.CameraError) as failure:
                    camera.locate(0, 0)
                self.assertEqual(failure.exception.code, "DEPTH_UNAVAILABLE")
                self.assertGreater(wait.call_args.kwargs["timeout"], 0)
                self.assertLessEqual(wait.call_args.kwargs["timeout"], arm_pose.CAMERA_SAMPLE_WAIT_S)
            self.assertIn("camera_info_received=True", camera.node.get_logger.return_value.warning.call_args.args[0])

            def deliver_fresh_depth(check, timeout):
                self.assertFalse(check())
                camera._on_depth(depth)
                return check()

            camera._tf.lookup_transform.side_effect = None
            def deliver_after_observed_gap(check, timeout):
                self.assertGreater(timeout, 2.668)
                return deliver_fresh_depth(check, timeout)

            with patch.object(camera._camera_data, "wait_for", side_effect=deliver_after_observed_gap):
                self.assertEqual(camera.locate(0, 0)["state"], "located")

            # A long-running stall recreates only the depth subscription. Failed
            # retries share the same cooldown, keeping the original cache stale.
            camera._depth_subscribed_at = time.monotonic() - 120
            camera._depth = depth, camera._depth_subscribed_at
            previous_subscription = camera._depth_subscription
            with patch.object(camera._camera_data, "wait_for", side_effect=lambda check, timeout: check()):
                for _ in range(2):
                    with self.assertRaises(arm_pose.CameraError) as failure:
                        camera.locate(0, 0)
                    self.assertEqual(failure.exception.code, "DEPTH_UNAVAILABLE")
            camera.node.destroy_subscription.assert_called_once_with(previous_subscription)
            camera.node.create_subscription.assert_called_once_with(
                camera._image_type, arm_pose.DEPTH_TOPIC, camera._on_depth, camera._depth_qos,
                callback_group=camera._camera_group)
            with patch.object(camera._camera_data, "wait_for", side_effect=deliver_fresh_depth):
                self.assertEqual(camera.locate(0, 0)["state"], "located")


class DepthSubscriptionTests(unittest.TestCase):
    def setUp(self):
        self.now = 100.0
        self.node = Mock()
        self.group = object()
        self.qos = SimpleNamespace(
            QoSProfile=SimpleNamespace, HistoryPolicy=Mock(), ReliabilityPolicy=Mock(),
            DurabilityPolicy=Mock(), qos_profile_sensor_data=object())
        modules = {
            "rclpy.callback_groups": SimpleNamespace(MutuallyExclusiveCallbackGroup=lambda: self.group),
            "rclpy.qos": self.qos,
            "rclpy.time": SimpleNamespace(Time=SimpleNamespace(from_msg=lambda stamp: stamp)),
            "sensor_msgs.msg": SimpleNamespace(CameraInfo=object, Image=object),
            "tf2_ros": SimpleNamespace(Buffer=Mock(), TransformListener=Mock(), ExtrapolationException=LookupError),
        }
        clock = SimpleNamespace(monotonic=lambda: self.now)
        for context in (patch.dict("sys.modules", modules), patch.object(arm_pose, "time", clock)):
            context.start()
            self.addCleanup(context.stop)
        self.camera = arm_pose.DepthCamera(self.node)
        self.depth = SimpleNamespace(header=SimpleNamespace(stamp=SimpleNamespace(nanoseconds=1)))
        self.camera._on_depth(self.depth)
        self.camera._on_camera_info(object())
        self.waits = []

    def advance(self, check, timeout):
        self.waits.append(timeout)
        self.now += timeout
        return check()

    def test_dedicated_executor_receives_callbacks_and_closes(self):
        node, executor = Mock(), Mock()
        received = threading.Event()
        def spin_once(timeout_sec):
            if not received.is_set():
                node.create_subscription.call_args_list[0].args[2](self.depth)
                received.set()
            else:
                time.sleep(timeout_sec)

        executor.spin_once.side_effect = spin_once
        modules = {"rclpy.node": SimpleNamespace(Node=Mock(return_value=node)),
                   "rclpy.executors": SimpleNamespace(SingleThreadedExecutor=Mock(return_value=executor))}
        with patch.dict("sys.modules", modules):
            camera = arm_pose.DepthCamera.start(0.5, cancel_event=threading.Event())
            try:
                self.assertTrue(received.wait(1))
                self.assertIs(camera._depth[0], self.depth)
                self.assertIsNot(camera._thread, threading.current_thread())
                modules["rclpy.node"].Node.assert_called_once_with("q5_arm_pose_camera")
                executor.add_node.assert_called_once_with(node)
            finally:
                camera.close()
        self.assertFalse(camera._thread.is_alive())
        executor.remove_node.assert_called_once_with(node)
        executor.shutdown.assert_called_once()
        node.destroy_node.assert_called_once()

    def test_close_timeout_leaves_cleanup_to_spin_thread(self):
        node, executor = Mock(), Mock()
        entered, release = threading.Event(), threading.Event()

        def blocked_spin(timeout_sec):
            entered.set()
            release.wait(3)

        executor.spin_once.side_effect = blocked_spin
        modules = {"rclpy.node": SimpleNamespace(Node=Mock(return_value=node)),
                   "rclpy.executors": SimpleNamespace(SingleThreadedExecutor=Mock(return_value=executor))}
        with patch.dict("sys.modules", modules), patch.object(arm_pose, "STOP_JOIN_TIMEOUT_S", 0.01):
            camera = arm_pose.DepthCamera.start(0.5, cancel_event=threading.Event())
            try:
                self.assertTrue(entered.wait(1))
                camera.close()
                node.destroy_node.assert_not_called()
                executor.shutdown.assert_not_called()
            finally:
                release.set()
                camera._thread.join(1)
        self.assertFalse(camera._thread.is_alive())
        executor.shutdown.assert_called_once()
        node.destroy_node.assert_called_once()

    def test_camera_start_failure_releases_node_and_executor(self):
        node, executor = Mock(), Mock()
        executor.add_node.side_effect = RuntimeError("cannot attach")
        modules = {"rclpy.node": SimpleNamespace(Node=Mock(return_value=node)),
                   "rclpy.executors": SimpleNamespace(SingleThreadedExecutor=Mock(return_value=executor))}
        with patch.dict("sys.modules", modules), self.assertRaisesRegex(RuntimeError, "cannot attach"):
            arm_pose.DepthCamera.start(0.5, cancel_event=threading.Event())
        executor.shutdown.assert_called_once()
        node.destroy_node.assert_called_once()

    def test_stopped_executor_rejects_cached_frame(self):
        self.camera._stopped.set()
        with self.assertRaises(arm_pose.CameraError) as failure:
            self.camera.locate(0, 0)
        self.assertEqual(failure.exception.code, "DEPTH_UNAVAILABLE")

    def test_next_location_restarts_failed_executor(self):
        node, executor = Mock(), Mock()
        executor.spin_once.side_effect = RuntimeError("spin failed")
        modules = {"rclpy.node": SimpleNamespace(Node=Mock(return_value=node)),
                   "rclpy.executors": SimpleNamespace(SingleThreadedExecutor=Mock(return_value=executor))}
        with patch.dict("sys.modules", modules):
            failed = arm_pose.DepthCamera.start(0.5, cancel_event=threading.Event())
            self.assertTrue(failed._stopped.wait(1))
        card = arm_pose.make_plugin({}, "", object(), FakeClient(Mock()))
        card._camera = failed
        with patch.object(arm_pose.DepthCamera, "start") as restart:
            result = card._image_location((0, 0))
        node.destroy_node.assert_called_once()
        restart.assert_called_once_with(card._depth_max_age, cancel_event=card._cancel)
        self.assertIs(result, restart.return_value.locate.return_value)
        restart.return_value.locate.assert_called_once_with(0, 0)

    def test_retry_during_wait_uses_same_latest_frame_subscription(self):
        initial, info = self.node.create_subscription.call_args_list
        qos = initial.args[3]
        self.assertEqual(qos.depth, 1)
        self.assertIs(qos.reliability, self.qos.ReliabilityPolicy.RELIABLE)
        self.assertIs(qos.history, self.qos.HistoryPolicy.KEEP_LAST)
        self.assertIs(qos.durability, self.qos.DurabilityPolicy.VOLATILE)
        self.assertIs(initial.kwargs["callback_group"], self.group)
        self.assertIs(info.kwargs["callback_group"], self.group)
        self.now += 3

        def deliver_after_retry(check, timeout):
            if self.node.create_subscription.call_count == 3:
                self.waits.append(timeout)
                self.camera._on_depth(self.depth)
                return check()
            return self.advance(check, timeout)

        with (patch.object(self.camera._camera_data, "wait_for", side_effect=deliver_after_retry),
              patch.object(self.camera, "_locate_frame", return_value="located")):
            self.assertEqual(self.camera.locate(0, 0), "located")
        self.assertEqual(self.waits, [2, 2])
        self.assertEqual(self.node.create_subscription.call_args, initial)
        self.node.destroy_subscription.assert_called_once()

    def test_failed_retry_preserves_subscription_and_deadline(self):
        self.now += 3
        self.node.create_subscription.side_effect = RuntimeError("unavailable")
        with patch.object(self.camera._camera_data, "wait_for", side_effect=self.advance):
            with self.assertRaises(arm_pose.CameraError) as failure:
                self.camera.locate(0, 0)
        self.assertEqual(failure.exception.code, "DEPTH_UNAVAILABLE")
        self.assertEqual(self.waits, [2, 2])
        self.assertEqual(self.node.create_subscription.call_count, 3)
        self.node.destroy_subscription.assert_not_called()
        warning = self.node.get_logger.return_value.warning.call_args.args[0]
        self.assertIn("depth_frames=1", warning)
        self.assertIn("camera_info_age=7.000 s", warning)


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

    def run_move(self, card, target=GOAL, *, feedback_age=0.0, cancel=False, image_xy=None,
                 offset_m=None, object_name=None, selector="unique"):
        now = 1.0
        frame = 1

        def wait(seconds):
            nonlocal now, frame
            now += seconds
            frame += 1
            card._on_feedback(self.mpc.feedback(frame))
            if cancel and self.mpc.waypoints:
                self.assertEqual(card.dispatch("stop", {}), {"state": "stopping", "action_id": started["action_id"]})
                self.assertEqual(card.dispatch("info", {})["state"], "stopping")
                self.assertEqual(card.dispatch(action, args)["error_code"], "BUSY")
            return card._cancel.is_set()

        clock = SimpleNamespace(monotonic=lambda: now, time=lambda: 1000 + now, sleep=wait)
        with (patch.object(arm_pose, "time", clock),
              patch.object(card._cancel, "wait", side_effect=wait),
              patch.object(arm_pose, "threading") as threads,
              patch.object(arm_pose, "notify") as notify):
            card._on_feedback(self.mpc.feedback(frame))
            now += feedback_age
            args = {"side": "right"}
            if image_xy is None:
                # Synthesize the RGB-D surface for the desired initial wrist displacement.
                palm = arm_pose._palm_position(self.mpc.feedback(1).right_pose)
                point = {axis: p + goal - start for axis, p, goal, start in zip("xyz", palm, target, START_POSITION)}
                point["x"] += offset_m if offset_m is not None else 0.04
                card._camera = Mock()
                card._camera.locate.return_value = {
                    "point": point, "camera_origin": {}, "pixel": {"u": 100, "v": 200},
                    "depth_m": 0.8, "depth_stamp_ns": 123, "transform_source": "test",
                }
                image_xy = (0, 0)
            action = "move_to_object" if object_name is not None else "move_to_image"
            args.update(image_x=image_xy[0], image_y=image_xy[1], target=object_name or "", selector=selector, operation="pose")
            if offset_m is not None:
                args["offset_m"] = offset_m
            started = card.dispatch(action, args)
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
        actions = {"start", "move_to_object", "move_to_image", "control", "stop", "info"}
        self.assertEqual(set(schema["properties"]["action"]["enum"]), actions)
        self.assertEqual(set(schema["x-action-params"]), actions)
        self.assertIs(schema["x-is-dangerous"], True)
        self.assertNotIn("confirm", schema["properties"])
        self.assertEqual(schema["x-action-params"]["move_to_object"]["params"], ["side", "target", "selector", "offset_m"])
        self.assertFalse(set("xyz").intersection(schema["properties"]))
        self.assertEqual(card.get_tool()["topic_in"][0]["format"], "data/json")
        self.assertEqual(card.dispatch("move", {})["error_code"], "BAD_ARGUMENT")
        self.assertEqual(schema["x-action-params"]["move_to_image"]["params"],
                         ["side", "image_x", "image_y", "offset_m"])
        self.assertEqual(schema["allOf"][0]["then"]["required"], ["side", "image_x", "image_y"])
        self.assertEqual(schema["properties"]["offset_m"]["default"], 0.04)
        self.assertEqual(schema["x-action-params"]["control"]["params"], ["operation"])
        self.assertEqual(schema["properties"]["operation"]["default"], "pose")
        self.assertEqual(schema["properties"]["operation"]["enum"], ["pose", "prepare"])
        self.assertEqual(schema["properties"]["selector"]["default"], "unique")
        self.assertEqual(schema["properties"]["selector"]["enum"], [
            "unique", "leftmost", "rightmost", "topmost", "bottommost", "center", "nearest", "farthest"])
        self.assertIn("palm center", card.get_tool()["description"])
        for action in ("start", "stop", "info"):
            self.assertEqual(schema["x-action-params"][action]["params"], [])
        self.assertEqual(schema["properties"]["image_x"]["maximum"], 1)
        self.assertEqual(set(schema["x-resource"]), {"arm_l", "arm_r", "waist", "leg"})
        self.assertEqual(schema["x-completion"]["actions"], ["control", "move_to_object", "move_to_image"])
        self.assertEqual(card.dispatch("info", {})["state"], "idle")
        reply = card.dispatch("move_to_object", {"side": "right", "target": "cup"})
        self.assertEqual(reply["error_code"], "ARM_POSE_DISABLED")
        self.assertFalse(self.mpc.requests or self.mpc.waypoints)

    def test_control_defaults_to_read_only_pose_and_validates_operation(self):
        card = self.start_card()
        card._on_feedback(self.mpc.feedback(1))
        for action, args in (("control", {}), ("control", {"operation": "pose", "side": "left"}),
                             ("pose", {"operation": "prepare"})):
            self.assertEqual(card.dispatch(action, args)["state"], "ok")
        for operation, code in (("other", "BAD_ARGUMENT"), ("prepare", "ARM_POSE_DISABLED")):
            self.assertEqual(card.dispatch("control", {"operation": operation})["error_code"], code)
        self.assertFalse(self.mpc.commands or self.mpc.requests)

    def run_prepare(self, card):
        with patch.object(arm_pose, "notify") as notify, patch.object(arm_pose, "threading") as threads:
            reply = card.dispatch("control", {"operation": "prepare"})
            self.assertEqual(reply["state"], "preparing")
            self.assertEqual(card.dispatch("info", {})["state"], "preparing")
            self.assertEqual(card.dispatch("control", {"operation": "prepare"})["error_code"], "BUSY")
            worker = threads.Thread.call_args.kwargs
            worker["target"](*worker["args"], **worker["kwargs"])
            notify.assert_called_once()
            action_id, status, result, tool = notify.call_args.args
            self.assertEqual((action_id, tool), (reply["action_id"], "arm_pose"))
            self.assertEqual(card.dispatch("info", {})["state"], "idle")
            card._router.publish.assert_not_called()
            self.assertFalse(self.mpc.commands)
            self.assertFalse(hasattr(self.client, "q5_position_control_prepared"))
            return status, result

    def test_prepare_only_requests_missing_transitions(self):
        card = self.start_card(hardware_enable=True)
        def step(service, deadline, check):
            check()
            if service == "/ready_service":
                self.client.fsm_state = 3
            if service == "/activate_service":
                self.client.fsm_state = 4
        for state, expected in ((2, ["/dynamic_launch", "/ready_service", "/activate_service"]),
                                (3, ["/activate_service"]), (4, [])):
            self.client.fsm_state = state
            self.mpc.prepare_step = Mock(side_effect=step)
            card._on_feedback(self.mpc.feedback(state))
            status, result = self.run_prepare(card)
            self.assertEqual(status, "completed", result)
            self.assertEqual(result["already_active"], state == 4)
            self.assertEqual([c.args[0] for c in self.mpc.prepare_step.call_args_list], expected)

    def test_prepare_refuses_fault_stale_busy_and_active_mpc(self):
        card = self.start_card(hardware_enable=True)
        self.mpc.prepare_step = Mock()
        for state, age in ((0, 0), (1, 0), (5, 0), (6, 0), (2, 3000)):
            self.client.fsm_state, self.client.fsm_age_ms = state, age
            self.assertEqual(self.run_prepare(card)[1]["error_code"], "NOT_READY")
        self.client.fsm_state, self.client.fsm_age_ms = 4, 0
        self.assertTrue(card._router.acquire("arm_control"))
        self.assertEqual(self.run_prepare(card)[1]["error_code"], "COMMAND_IN_PROGRESS")
        card._router.release("arm_control")
        self.mpc.running = True
        card._on_feedback(self.mpc.feedback(1))
        self.assertEqual(self.run_prepare(card)[1]["error_code"], "MPC_ACTIVE")
        self.mpc.prepare_step.assert_not_called()

    def test_prepare_ros_requests_and_failure(self):
        transport = arm_pose._RosTransport.__new__(arm_pose._RosTransport)
        transport.node, transport._prepare_clients = Mock(), {}
        dynamic = SimpleNamespace(Request=SimpleNamespace)
        trigger = SimpleNamespace(Request=SimpleNamespace)
        modules = {"xbot_common_interfaces.srv": SimpleNamespace(DynamicLaunch=dynamic),
                   "std_srvs.srv": SimpleNamespace(Trigger=trigger)}
        transport._service_result = Mock(return_value=SimpleNamespace(success=True))
        deadline = time.monotonic() + 10
        check = Mock()
        with patch.dict("sys.modules", modules):
            transport.prepare_step("/dynamic_launch", deadline, check)
            request = transport._service_result.call_args.args[1]
            self.assertEqual(vars(request), {"app_name": "", "launch_mode": "pos", "sync_control": False})
            transport._service_result.return_value = SimpleNamespace(success=False, message="denied")
            with self.assertRaises(arm_pose.MotionError) as failure:
                transport.prepare_step("/ready_service", deadline, check)
            self.assertEqual(failure.exception.code, "PREPARE_FAILED")
            self.assertEqual(check.call_count, 2)
            transport.node.create_client.return_value.wait_for_service.return_value = False
            with self.assertRaises(arm_pose.MotionError) as failure:
                transport.prepare_step("/activate_service", deadline, check)
            self.assertEqual(failure.exception.code, "PREPARE_UNAVAILABLE")
            self.assertEqual(transport._service_result.call_count, 2)

    def test_prepare_requires_actual_fsm_transition_and_fresh_feedback(self):
        card = self.start_card(hardware_enable=True)
        self.client.fsm_state = 3
        self.mpc.prepare_step = Mock()
        with patch.object(arm_pose, "time") as clock:
            clock.monotonic.side_effect = [0, 55]
            self.assertEqual(self.run_prepare(card)[1]["error_code"], "PREPARE_TIMEOUT")
        self.client.fsm_state = 4
        with patch.object(arm_pose, "time") as clock:
            clock.monotonic.side_effect = [0, 0, 6]
            self.assertEqual(self.run_prepare(card)[1]["error_code"], "NOT_READY")
        self.mpc.prepare_step.assert_called_once()

    def test_prepare_rechecks_feedback_after_mpc_query(self):
        card = self.start_card(hardware_enable=True)
        query = self.mpc.query_mpc
        for index, stale in enumerate(("wrist", "joints"), 1):
            with self.subTest(stale=stale), patch.object(arm_pose, "time") as clock:
                clock.monotonic.return_value = 1.0
                card._on_feedback(self.mpc.feedback(index))
                snapshot = self.client.snapshot()

                def slow_query():
                    clock.monotonic.return_value += 0.55
                    if stale == "joints":
                        snapshot["age_ms"] = 550
                        card._on_feedback(self.mpc.feedback(index + 1))
                    return query()

                with patch.object(self.client, "snapshot", return_value=snapshot), \
                     patch.object(self.mpc, "query_mpc", side_effect=slow_query) as mpc:
                    status, result = self.run_prepare(card)
                mpc.assert_called_once()
                self.assertEqual((status, result.get("error_code")), ("error", "NOT_READY"))

    def test_prepare_cancel_during_launch_prevents_next_service(self):
        card = self.start_card(hardware_enable=True)
        self.client.fsm_state = 2
        self.mpc.prepare_step = Mock(side_effect=lambda *_: card._cancel.set())
        self.assertEqual(self.run_prepare(card)[0], "cancelled")
        self.mpc.prepare_step.assert_called_once()
        self.assertTrue(card._router.acquire("arm_control"))

    def object_card(self):
        self.client.arm_pose_bridge = Mock()
        card = self.start_card(hardware_enable=True)
        topic = "/custom/camera/rgb/objects"
        args = {"input_topic": topic, "input_topics": [topic], "instance_id": "q5"}
        self.assertEqual(card.dispatch("start", args)["state"], "ready")
        self.assertEqual(card.dispatch("start", args)["state"], "ready")
        self.client.arm_pose_bridge.configure_vop.assert_called_once_with(topic)
        self.assertEqual(card.dispatch("info", {})["topic_in"], [{"topic": topic, "format": "data/json"}])
        return card

    def test_vop_rebind_stop_and_failed_subscription(self):
        card = self.object_card()
        bridge = self.client.arm_pose_bridge
        self.assertEqual(card.dispatch("start", {"input_topics": ["/other/objects"]})["state"], "ready")
        bridge.configure_vop.assert_called_with("/other/objects")
        card.dispatch("stop", {})
        bridge.configure_vop.assert_called_with(None)
        self.assertEqual(card.dispatch("info", {})["topic_in"], [])
        bridge.configure_vop.return_value = False
        self.assertEqual(card.dispatch("start", {"input_topic": "/failed"})["error_code"], "VOP_UNAVAILABLE")
        self.assertEqual(self.run_move(card, object_name="cup")[1]["error_code"], "VOP_NOT_CONNECTED")
        self.assertFalse(self.mpc.commands)
        self.assertEqual(self.run_move(card)[0], "completed")

    def test_invalid_rebind_discards_previous_vop_before_next_move(self):
        for invalid in ({"input_topics": ["/a", "/b"]}, {"input_topics": "bad"},
                        {"input_topics": [""]}, {"input_topic": "relative"}, {"input_topics": [False]},
                        {"input_topic": "/a", "input_topics": ["/b"]}):
            with self.subTest(invalid=invalid):
                card = self.object_card()
                bridge = self.client.arm_pose_bridge
                bridge.latest_vop.return_value = (
                    1, json.dumps({"timestamp": 1001, "objects": [{"name": "cup", "position": [0, 0]}]}))
                self.assertEqual(card.dispatch("start", invalid)["error_code"], "BAD_ARGUMENT")
                self.assertEqual(card.dispatch("info", {})["topic_in"], [])
                bridge.configure_vop.assert_called_with(None)
                status, result = self.run_move(card, object_name="cup")
                self.assertEqual((status, result["error_code"]), ("error", "VOP_NOT_CONNECTED"))
                bridge.latest_vop.assert_not_called()
                self.assertFalse(self.mpc.commands)
                self.assertEqual(card.dispatch("start", {"input_topic": "/new/objects"})["state"], "ready")
                bridge.configure_vop.assert_called_with("/new/objects")

    def test_canvas_injected_topics_do_not_rebind_or_redirect_motion(self):
        topic = "/nvidia_desktop/camera/rgb/objects"
        self.client.arm_pose_bridge = Mock()
        card = self.start_card(hardware_enable=True)
        card.dispatch("start", {"input_topic": topic})
        args = {"side": "left", "target": "laptop", "offset_m": 1.0}
        with patch.object(arm_pose.threading, "Thread") as worker:
            for fields in ({"input_topic": "/other/objects"},
                           {"input_topic": topic, "input_topics": [topic, "/other/objects"]},
                           {"input_topics": topic}, {"input_topic": topic, "extra": True}):
                result = card.dispatch("move_to_object", {**args, **fields})
                self.assertEqual(result["state"], "error")
            worker.assert_not_called()
            result = card.dispatch("move_to_object", {**args, "input_topic": topic})
            self.assertEqual(result["state"], "moving", result)
            self.assertEqual(worker.call_args.kwargs["args"][1:], ("left_pose", "laptop"))
            worker.return_value.start.assert_called_once()
        self.client.arm_pose_bridge.configure_vop.assert_called_once_with(topic)

    def test_canvas_topic_metadata_on_image_and_pose(self):
        card = self.start_card()
        card._on_feedback(self.mpc.feedback(1))
        for fields in ({"input_topic": "/cam/objects"}, {"input_topics": ["/cam/objects"]},
                       {"input_topic": "", "input_topics": []}):
            self.assertEqual(card.dispatch("pose", fields)["state"], "ok")
            args = dict(fields, side="left", image_x=0, image_y=0)
            self.assertEqual(card.dispatch("move_to_image", args)["error_code"], "ARM_POSE_DISABLED")

    def test_direction_and_center_select_unique_image_positions(self):
        positions = [(-0.8, 0.1), (0.7, 0), (0, -0.9), (0.1, 0.8), (0.1, -0.1)]
        for selector, expected in zip(("leftmost", "rightmost", "topmost", "bottommost", "center"), positions):
            with self.subTest(selector=selector):
                self.setUp()
                card = self.object_card()
                objects = [{"name": "cup", "position": p} for p in positions]
                objects.append({"name": "other", "position": [-1, -1]})
                self.client.arm_pose_bridge.latest_vop.return_value = (
                    1, json.dumps({"timestamp": 1001, "objects": objects}))
                status, result = self.run_move(card, object_name="cup", selector=selector)
                self.assertEqual(status, "completed", result)
                card._camera.locate.assert_called_once_with(*expected)
                self.assertEqual(result["position"], expected)

    def test_nearest_uses_selected_position_in_result_and_log(self):
        card = self.object_card()
        positions = [(-0.5, 0), (0.25, 0.3)]
        objects = [{"name": "cup", "position": p} for p in positions]
        self.client.arm_pose_bridge.latest_vop.return_value = (
            1, json.dumps({"timestamp": 1001, "objects": objects}))
        palm = arm_pose._palm_position(self.mpc.feedback(1).right_pose)
        card._camera = Mock()
        card._camera.locate.return_value = {
            "point": {"x": palm[0] + 0.04, "y": palm[1], "z": palm[2]},
            "camera_origin": {}, "pixel": {}, "depth_m": 0.5, "position": positions[1],
            "depth_stamp_ns": 123, "transform_source": "test",
        }
        with patch("builtins.print") as output:
            status, result = self.run_move(card, object_name="cup", selector="nearest", image_xy=(0, 0))
        card._camera.locate.assert_called_once_with(*positions[0], candidates=positions, selector="nearest")
        self.assertEqual(status, "completed", result)
        self.assertEqual(result["position"], positions[1])
        self.assertEqual(result["state"], "already_at_target")
        summary = json.loads(output.call_args.args[0].split(" completed ")[1])
        self.assertEqual(summary["planning_elapsed_s"], 0)
        self.assertEqual(summary["depth_m"], 0.5)
        self.assertFalse(self.mpc.commands)

    def test_selector_ties_and_unknown_selector_do_not_move(self):
        card = self.object_card()
        objects = [{"name": "cup", "position": [0, y]} for y in (-0.2, 0.2)]
        self.client.arm_pose_bridge.latest_vop.return_value = (
            1, json.dumps({"timestamp": 1001, "objects": objects}))
        for selector in ("leftmost", "center"):
            result = self.run_move(card, object_name="cup", selector=selector)[1]
            self.assertEqual(result["error_code"], "TARGET_AMBIGUOUS")
            card._camera.locate.assert_not_called()
        for selector in ("highest_confidence", 2, None):
            result = card.dispatch("move_to_object", {"side": "left", "target": "cup", "selector": selector})
            self.assertEqual(result["error_code"], "BAD_ARGUMENT")
        self.assertFalse(self.mpc.commands)

    def test_object_uses_one_frame_and_runs_palm_motion(self):
        card = self.object_card()
        frame = {"timestamp": 1000.9, "objects": [{"name": "other"}, {"name": " Bottle ", "position": [-0.2, 0.4]}]}
        bridge = self.client.arm_pose_bridge
        bridge.latest_vop.return_value = (0.95, json.dumps(frame).encode())
        with patch("builtins.print") as output:
            status, result = self.run_move(card, object_name=" bottle ", offset_m=0.05)
        output.assert_called_once()
        line = output.call_args.args[0]
        summary = json.loads(line.split(" completed ")[1])
        self.assertEqual(summary["target"], "bottle")
        self.assertEqual(summary["side"], "right")
        self.assertEqual(summary["depth_m"], result["depth_m"])
        self.assertLess(math.dist(summary["palm_target"], result["palm_target"]), 1e-5)
        self.assertAlmostEqual(summary["residual_m"], result["residual_m"], places=5)
        self.assertGreater(summary["total_elapsed_s"], summary["planning_elapsed_s"])
        self.assertEqual(status, "completed", result)
        self.assertEqual(result["object_name"], "bottle")
        self.assertEqual(result["offset_m"], 0.05)
        self.assertLess(math.dist(result["palm_target"], result["palm_reached"]), 0.01)
        card._camera.locate.assert_called_once_with(-0.2, 0.4)
        bridge.latest_vop.assert_called_once()
        self.assertTrue(self.mpc.commands)

    def test_object_rejects_unusable_frames_before_depth_or_motion(self):
        card = self.object_card()
        obj = {"name": "cup", "position": [0, 0]}
        def frame(objects, stamp=1001, received=1):
            return received, json.dumps({"objects": objects, "timestamp": stamp})

        for packet, code in (
            (None, "VOP_UNAVAILABLE"), ((1, b"broken"), "VOP_UNAVAILABLE"),
            (frame([None]), "VOP_UNAVAILABLE"), (frame([obj], 999), "VOP_STALE"),
            (frame([obj], received=-1), "VOP_STALE"), (frame([obj], 1001000), "VOP_STALE"),
            (frame([obj], None), "VOP_STALE"), (frame([]), "TARGET_NOT_FOUND"),
            (frame([{"name": "cups"}]), "TARGET_NOT_FOUND"),
            (frame([obj, {"name": " CUP "}]), "TARGET_AMBIGUOUS"),
            (frame([{"name": "cup"}]), "INVALID_TARGET_POSITION"),
            (frame([{**obj, "position": [False, 0]}]), "INVALID_TARGET_POSITION"),
            (frame([{**obj, "position": [0, 1.1]}]), "INVALID_TARGET_POSITION"),
            (frame([{**obj, "position": [0, float("nan")]}]), "INVALID_TARGET_POSITION"),
        ):
            with self.subTest(packet=packet):
                self.client.arm_pose_bridge.latest_vop.return_value = packet
                status, result = self.run_move(card, object_name="cup")
                self.assertEqual((status, result["error_code"]), ("error", code))
                card._camera.locate.assert_not_called()
                self.assertFalse(self.mpc.commands)

    def test_object_expires_during_depth_wait(self):
        card = self.object_card()
        self.client.arm_pose_bridge.latest_vop.return_value = (
            1, json.dumps({"timestamp": 1001, "objects": [{"name": "cup", "position": [0, 0]}]}))
        card._camera = Mock()
        card._camera.locate.side_effect = lambda *_: card._cancel.wait(1.1)
        status, result = self.run_move(card, object_name="cup", image_xy=(0, 0))
        self.assertEqual((status, result["error_code"]), ("error", "VOP_STALE"))
        self.assertFalse(self.mpc.commands)

    def test_start_collects_camera_data_before_any_visual_action(self):
        card = arm_pose.make_plugin({}, "", object(), self.client)
        transport = SimpleNamespace(node=Mock())
        with (patch.object(arm_pose, "_RosTransport", return_value=transport),
              patch.object(arm_pose, "DepthCamera") as camera):
            self.assertEqual(card.start(), {"state": "ready"})
            self.assertEqual(card.start(), {"state": "ready"})
        camera.start.assert_called_once_with(arm_pose.DEPTH_MAX_AGE_S, cancel_event=card._cancel)
        self.assertIs(card._camera, camera.start.return_value)
        card.dispatch("stop", {})
        card._camera.close.assert_not_called()
        card.stop()
        card.stop()
        camera.start.return_value.close.assert_called_once()
        self.assertIsNone(card._camera)

    def test_rejects_invalid_arguments(self):
        card = self.start_card(hardware_enable=True)
        for invalid in ({"target": " "}, {"target": True}, {"side": "head"}, {"extra": 1},
                        {"confirm": False}, {"x": 0}, {"offset_m": float("nan")}):
            with self.subTest(invalid=invalid):
                args = {"side": "right", "target": "cup", **invalid}
                self.assertEqual(card.dispatch("move_to_object", args)["error_code"], "BAD_ARGUMENT")
        self.assertFalse(self.mpc.requests or self.mpc.waypoints)

    def test_object_and_image_require_active_motion_manager(self):
        for lifecycle_state in ("unconfigured", "inactive", "unknown"):
            self.client.lifecycle_state = lifecycle_state
            for image_xy in (None, (0.1, 0.2)):
                with self.subTest(lifecycle_state=lifecycle_state, image_xy=image_xy):
                    status, result = self.run_move(
                        self.start_card(hardware_enable=True),
                        image_xy=image_xy, object_name="cup" if image_xy is None else None,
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
                expected_offset = 0.04 if offset_m is None else offset_m
                surface = {"x": palm[0] + expected_offset, "y": palm[1], "z": palm[2]}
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
                self.assertEqual(result["palm_target"][1:], (surface["y"], surface["z"]))
                self.assertLessEqual(math.dist(result["palm_reached"], palm), arm_pose.PALM_IK_TOLERANCE_M)
                self.assertLess(math.dist(result["wrist_reached"], result["wrist_target"]), 1e-9)
                self.assertGreater(math.dist(result["wrist_target"], expected), 0.0001)
                self.assertAlmostEqual(math.dist(result["wrist_reached"], result["palm_reached"]), 0.06)
                self.assertGreaterEqual(result["palm_clearance_estimate_m"], expected_offset - 0.01)
                self.assertEqual(result["depth_stamp_ns"], 123)

    def test_palm_jacobian_matches_finite_difference(self):
        chain = arm_pose.FlangeChain("right", START_JOINTS, palm=True)
        point, rotation, jacobian = chain.forward(chain.initial)
        wrist, _, _ = self.mpc.chain.forward(chain.initial)
        self.assertLess(math.dist(point, wrist + 0.060 * rotation[:, 2]), 1e-12)
        for i in range(7):
            delta = chain.initial * 0
            delta[i] = 1e-6
            slope = (chain.forward(chain.initial + delta)[0] - chain.forward(chain.initial - delta)[0]) / 2e-6
            self.assertLess(math.dist(slope, jacobian[:3, i]), 1e-8)

    def test_left_palm_plan_preserves_wrist_and_joint_limits(self):
        # Measured Q5 start, with a synthetic palm goal (the old log only recorded the wrist goal).
        joints = dict(zip((*arm_pose.FIXED_BODY_JOINTS, *arm_pose._arm_joint_names("left")),
                          (0.249200642, -0.455959588, 0.321554989, -0.000164903,
                           0.00001534, -0.00000479, -0.00001055, -1.570004225,
                           0.00000759, 0.00000949, -0.00000570)))
        chain = arm_pose.FlangeChain("left", joints, palm=True)
        flange = arm_pose.FlangeChain("left", joints)
        start = chain.forward(chain.initial)[0]
        orientation = (0.74677827555, -0.00005810944, 0.66507307737, 0.00007445364)
        goal = (0.30, 0.03, 1.22)
        samples, wrists = [], []
        points = list(arm_pose.trajectory(start, goal, 0.08, 10, 0.008))
        arm_pose.checked_points(chain, start, orientation, points, 10, 0.15, time.monotonic() + 10,
                                joint_samples=samples, retimed_points=wrists, max_step=0.005)
        prev_wrist, prev_palm, prev_joints = flange.forward(chain.initial)[0], start, chain.initial
        for values, planned_wrist in zip(samples, wrists, strict=True):
            wrist, rotation, _ = flange.forward(values)
            palm = wrist + 0.06 * rotation[:, 2]
            self.assertLess(math.dist(planned_wrist, wrist), 1e-10)
            self.assertLessEqual(math.dist(wrist, prev_wrist), 0.005 + 1e-9)
            self.assertLessEqual(math.dist(palm, prev_palm), 0.005 + 1e-9)
            self.assertLessEqual(max(abs(values - prev_joints)), 0.015 + 1e-9)
            prev_wrist, prev_palm, prev_joints = wrist, palm, values
        self.assertLessEqual(math.dist(prev_palm, goal), arm_pose.PALM_IK_TOLERANCE_M)

    def test_image_already_at_palm_target_sends_no_commands(self):
        card = self.start_card(hardware_enable=True)
        palm = arm_pose._palm_position(self.mpc.feedback(1).right_pose)
        card._camera = Mock()
        card._camera.locate.return_value = {
            "point": dict(x=palm[0] + 0.04, y=palm[1], z=palm[2]),
            "camera_origin": dict(x=0.1, y=0.0, z=1.4), "pixel": {"u": 3, "v": 4},
            "depth_m": 0.7, "depth_stamp_ns": 123, "transform_source": "test",
        }
        status, result = self.run_move(card, image_xy=(0.1, 0.2))
        self.assertEqual((status, result["state"]), ("completed", "already_at_target"))
        self.assertEqual(result["palm_reached"], palm)
        self.assertEqual(result["wrist_reached"], START_POSITION)
        card._router.publish.assert_not_called()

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

        camera = card._camera
        camera.locate.side_effect = cancel_locate
        status, result = self.run_move(card, image_xy=(0.2, -0.1))
        self.assertEqual((status, result["error_code"]), ("cancelled", "CANCELLED"))
        camera.wake.assert_called_once()
        camera.close.assert_called_once()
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

    def test_direct_arm_owner_blocks_object_and_image(self):
        card = self.start_card(hardware_enable=True)
        router = self.client._q5_body_command_router
        self.assertTrue(router.acquire("arm_control"))
        for image_xy in (None, (0.1, 0.2)):
            with self.subTest(image_xy=image_xy):
                status, result = self.run_move(card, image_xy=image_xy, object_name="cup" if image_xy is None else None)
                self.assertEqual((status, result["error_code"]), ("error", "COMMAND_IN_PROGRESS"))
                self.assertFalse(self.mpc.requests or self.mpc.waypoints)
                self.assertFalse(router.acquire("arm_gesture"))

    def test_failed_hold_does_not_report_success(self):
        card = self.start_card(hardware_enable=True)
        with patch.object(card, "_hold", return_value=False):
            status, result = self.run_move(card)
        self.assertEqual((status, result["state"], result["error_code"]), ("error", "error", "HOLD_FAILED"))

    def test_hold_exception_preserves_cancellation(self):
        card = self.start_card(hardware_enable=True)
        with patch.object(card, "_hold", side_effect=RuntimeError("publish failed")):
            status, result = self.run_move(card, cancel=True)
        self.assertEqual((status, result["error_code"]), ("cancelled", "CANCELLED"))
        self.assertEqual(result["hold_error"], "publish failed")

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
