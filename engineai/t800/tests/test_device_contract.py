import hashlib
import importlib.util
import json
import math
import os
import ssl
import struct
import zlib
import sys
import tempfile
import threading
import time
import types
import unittest
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
from unittest import mock

import yaml


ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))


class Message:
    def __init__(self):
        self.header = types.SimpleNamespace(stamp=None, frame_id="")


class JointMotionPlanRequest(Message):
    REQUEST_PLAN_EXECUTE = 0
    REQUEST_CANCEL = 1
    REQUEST_RESET = 2


class JointMotionPlanState(Message):
    STATUS_DISABLED = 0
    IDLE = 1
    EXECUTING = 2
    EXITING = 3

    def __init__(self, request_id=0, status=STATUS_DISABLED, progress=0.0):
        super().__init__()
        self.request_id = request_id
        self.status = status
        self.progress = progress


class EnableMotor:
    class Request:
        enable = False


class FakePublisher:
    def __init__(self):
        self.messages = []

    def publish(self, message):
        self.messages.append(message)


class FakeAudioStdin:
    def __init__(self):
        self.writes = []

    def write(self, data):
        self.writes.append(data)

    def flush(self):
        pass

    def close(self):
        pass


class FakeAudioProcess:
    def __init__(self):
        self.stdin = FakeAudioStdin()
        self.returncode = None

    def poll(self):
        return self.returncode

    def terminate(self):
        self.returncode = 0

    def wait(self, timeout=None):
        return self.returncode

    def kill(self):
        self.returncode = -9


class DeferredThread:
    def __init__(self, target, args):
        self.target = target
        self.args = args

    def start(self):
        pass

    def join(self, timeout=None):
        pass


class FakeFuture:
    def done(self):
        return True

    def result(self):
        return types.SimpleNamespace(success=True, message="ok")


class FakeClient:
    def service_is_ready(self):
        return True

    def wait_for_service(self, timeout_sec):
        return True

    def call_async(self, request):
        return FakeFuture()


class FakeNode:
    def __init__(self, name, context=None):
        self.name = name
        self.context = context
        self.publishers = []
        self.subscriptions = []

    def create_publisher(self, message_type, topic, qos):
        publisher = FakePublisher()
        publisher.topic = topic
        self.publishers.append(publisher)
        return publisher

    def create_subscription(self, message_type, topic, callback, qos, *, callback_group=None):
        subscription = types.SimpleNamespace(topic=topic, callback=callback, callback_group=callback_group)
        self.subscriptions.append(subscription)
        return subscription

    def destroy_subscription(self, subscription):
        if subscription in self.subscriptions:
            self.subscriptions.remove(subscription)
        return True

    def destroy_node(self):
        self.subscriptions.clear()

    def create_timer(self, period, callback):
        return types.SimpleNamespace(period=period, callback=callback)

    def create_client(self, service_type, name):
        return FakeClient()

    def get_clock(self):
        return types.SimpleNamespace(now=lambda: types.SimpleNamespace(to_msg=lambda: "stamp"))

    def get_topic_names_and_types(self):
        return []

    def get_service_names_and_types(self):
        return []

    def count_publishers(self, _name):
        return 0

    def count_subscribers(self, _name):
        return 0

    def count_services(self, _name):
        return 0

    def count_clients(self, _name):
        return 0


class FakeExecutor:
    def __init__(self):
        self.nodes = []

    def add_node(self, node):
        self.nodes.append(node)

    def remove_node(self, node):
        self.nodes.remove(node)


class FakeRos:
    def __init__(self):
        self.ctx_robot = object()
        self.ctx_core = object()
        self.executor_robot = FakeExecutor()
        self.executor_core = FakeExecutor()


def install_ros_stubs():
    rclpy_node = types.ModuleType("rclpy.node")
    rclpy_node.Node = FakeNode
    rclpy_qos = types.ModuleType("rclpy.qos")
    rclpy_qos.QoSProfile = lambda **kwargs: types.SimpleNamespace(**kwargs)
    rclpy_qos.ReliabilityPolicy = types.SimpleNamespace(BEST_EFFORT=1, RELIABLE=2)
    rclpy_qos.HistoryPolicy = types.SimpleNamespace(KEEP_LAST=1)
    rclpy_qos.DurabilityPolicy = types.SimpleNamespace(VOLATILE=1)
    sys.modules["rclpy.node"] = rclpy_node
    sys.modules["rclpy.qos"] = rclpy_qos
    groups = types.ModuleType("rclpy.callback_groups")
    groups.MutuallyExclusiveCallbackGroup = object
    sys.modules["rclpy.callback_groups"] = groups

    std_msgs = types.ModuleType("std_msgs.msg")
    std_msgs.Header = type("Header", (Message,), {})
    std_msgs.String = type("String", (Message,), {"__init__": lambda self: setattr(self, "data", "")})
    std_msgs.UInt8MultiArray = type("UInt8MultiArray", (Message,), {})
    sys.modules["std_msgs.msg"] = std_msgs

    sensor_msgs = types.ModuleType("sensor_msgs.msg")
    sensor_msgs.PointCloud2 = type("PointCloud2", (Message,), {})
    sensor_msgs.CompressedImage = type("CompressedImage", (Message,), {})
    sensor_msgs.Image = type("Image", (Message,), {})
    sys.modules["sensor_msgs.msg"] = sensor_msgs

    nav_msgs = types.ModuleType("nav_msgs.msg")
    nav_msgs.Odometry = type("Odometry", (Message,), {})
    sys.modules["nav_msgs.msg"] = nav_msgs

    audio_msgs = types.ModuleType("audio_msgs.msg")
    audio_msgs.AudioChunk = type(
        "AudioChunk",
        (Message,),
        {"__init__": lambda self: (Message.__init__(self), setattr(self, "format", ""),
                                    setattr(self, "data", []))[-1]},
    )
    sys.modules["audio_msgs.msg"] = audio_msgs

    protocol_msg = types.ModuleType("interface_protocol.msg")
    for name in (
        "BodyVelCmd", "GamepadKeys", "ImuInfo", "JointCommand",
        "JointOverrideCommand", "JointState", "LedControl", "MotionState", "MotionStateRequest",
        "Heartbeat", "LinkInfo", "MotorDebug", "NodeControl", "PowerInfo", "Tts",
    ):
        setattr(protocol_msg, name, type(name, (Message,), {}))
    protocol_msg.JointMotionPlanRequest = JointMotionPlanRequest
    protocol_msg.JointMotionPlanState = JointMotionPlanState
    protocol_srv = types.ModuleType("interface_protocol.srv")
    protocol_srv.EnableMotor = EnableMotor
    protocol = types.ModuleType("interface_protocol")
    protocol.msg = protocol_msg
    protocol.srv = protocol_srv
    sys.modules["interface_protocol"] = protocol
    sys.modules["interface_protocol.msg"] = protocol_msg
    sys.modules["interface_protocol.srv"] = protocol_srv


def odometry_message(
    *,
    x=0.0,
    y=0.0,
    z=0.0,
    quaternion=(0.0, 0.0, 0.0, 1.0),
    linear=(0.0, 0.0, 0.0),
    angular=(0.0, 0.0, 0.0),
    stamp=1.0,
    frame_id="odom",
    child_frame_id="base_link",
):
    seconds = int(stamp)
    nanoseconds = int(round((stamp - seconds) * 1_000_000_000))
    return types.SimpleNamespace(
        header=types.SimpleNamespace(
            frame_id=frame_id,
            stamp=types.SimpleNamespace(sec=seconds, nanosec=nanoseconds),
        ),
        child_frame_id=child_frame_id,
        pose=types.SimpleNamespace(pose=types.SimpleNamespace(
            position=types.SimpleNamespace(x=x, y=y, z=z),
            orientation=types.SimpleNamespace(
                x=quaternion[0], y=quaternion[1], z=quaternion[2], w=quaternion[3],
            ),
        )),
        twist=types.SimpleNamespace(twist=types.SimpleNamespace(
            linear=types.SimpleNamespace(x=linear[0], y=linear[1], z=linear[2]),
            angular=types.SimpleNamespace(x=angular[0], y=angular[1], z=angular[2]),
        )),
    )


def load_device():
    install_ros_stubs()
    spec = importlib.util.spec_from_file_location("t800_device_contract", ROOT / "device.py")
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


CONFIG = {
    "ros": {"robot_domain_id": 69, "core_domain_id": 42, "source_timeout_sec": 1.0},
    "control": {"velocity_rate_hz": 100.0, "low_level_rate_hz": 200.0, "override_rate_hz": 100.0,
                "max_vx": 1.0, "max_vy": 1.0, "max_vyaw": 1.0,
                "locomotion_prepare_duration_sec": 0.0,
                "mode_transition_timeout_sec": 0.1,
                "stream_watchdog_period_sec": 0.5},
    "topics": {
        "joint_state": "/hardware/joint_state", "imu": "/hardware/imu_info",
        "gamepad": "/hardware/gamepad_keys", "motor_debug": "/hardware/motor_debug",
        "motor_state": "/hardware/motor_state", "motor_command": "/hardware/motor_command",
        "joint_command_feedback": "/hardware/joint_command_feedback",
        "power": "/hardware/power_info", "motion_state": "/motion/motion_state",
        "body_velocity": "/motion/body_vel_cmd", "motion_request": "/motion/set_motion_state",
        "led": "/hardware/led_control", "joint_plan_request": "/motion/joint_motion_plan/request",
        "joint_plan_state": "/motion/joint_motion_plan/state",
        "joint_override": "/motion/joint_override_command", "joint_command": "/hardware/joint_command",
        "tts": "/hardware/tts", "native_node_control": "/motion/node_control",
        "heartbeat": "/heartbeat",
        "odometry": "/manifold/ODIN2/device0/odometry",
        "odometry_child_frame_id": "base_link",  # Explicitly known in the simulated test rig.
        "vision_cloud_raw": "/manifold/ODIN2/device0/cloud/raw",
        "vision_cloud_slam": "/manifold/ODIN2/device0/cloud/slam",
        "vision_camera_left": "/manifold/ODIN2/device0/camera0/compressed",
        "vision_camera_right": "/manifold/ODIN2/device0/camera1/compressed",
        "vision_depth": "/manifold/ODIN2/device0/depth",
    },
    "services": {"enable_motor": "/hardware/enable_motor"},
    "diagnostics": {"command_trace_capacity": 20},
}


class DevicePluginContractTests(unittest.TestCase):
    def test_state_feedback_readers_do_not_share_callback_groups(self):
        self.state.start()
        self.addCleanup(self.state.stop)
        groups = {s.topic: s.callback_group for s in self.state._sub_node.subscriptions}
        readers = [groups[CONFIG["topics"][key]] for key in ("joint_state", "motor_debug", "motion_state")]
        self.assertNotIn(None, readers)
        self.assertEqual(len(set(readers)), 3)

    def test_interrupt_invalidates_all_queued_outputs(self):
        group = self.device.MotionInterruptGroup()
        start = group.motion_ticket("teleop_control")
        gesture = group.motion_ticket("gesture")
        group.cancel_pending("teleop_control")
        self.assertIsNot(start, group.motion_ticket("teleop_control"))
        self.assertIs(gesture, group.motion_ticket("gesture"))
        during = []
        group.register("gesture", lambda: during.append(group.motion_ticket("gesture")))
        group.interrupt()
        self.assertEqual(during, [None])
        self.assertIsNot(gesture, group.motion_ticket("gesture"))

    @classmethod
    def setUpClass(cls):
        cls.device = load_device()

    def setUp(self):
        self.ros = FakeRos()
        self.state = self.device.StatePlugin(CONFIG, "robot", self.ros)
        self._original_notify_acp = self.device._notify_acp_completion

    def tearDown(self):
        self.device._notify_acp_completion = self._original_notify_acp

    def _preview_bundle(self, plugins, *, topics=None):
        from main import T800DeviceBundle

        ros = FakeRos()
        with mock.patch.dict(sys.modules, {"device": self.device}):
            config = dict(CONFIG, plugins=plugins, topics=CONFIG["topics"] if topics is None else topics)
            bundle = T800DeviceBundle(config, "robot", ros)
            bundle.start_all()
        self.addCleanup(bundle.stop_all)
        self.assertEqual({}, bundle._startup_errors)
        return bundle, ros

    def test_navi_preview_registration_and_no_implicit_motion_dependencies(self):
        defaults = yaml.safe_load((ROOT / "config.yaml").read_text(encoding="utf-8"))
        preview = defaults["plugins"]["loco_servo"]
        self.assertIs(preview["enabled"], True)
        registry = yaml.safe_load((ROOT / "driver.yaml").read_text(encoding="utf-8"))
        self.assertEqual([{"name": "loco_servo", "type": "actuator"}],
                         [card for card in registry["cards"] if card["name"] == "loco_servo"])
        for key, visible in ((preview, True), (None, True), ({}, True),
                             ({"enabled": False}, False), ({"enabled": "false"}, False)):
            with self.subTest(setting=key):
                plugins = {"state": {"enabled": False}, "locomotion": {"enabled": False}}
                if key is not None:
                    plugins["loco_servo"] = key
                bundle, ros = self._preview_bundle(plugins)
                tools = bundle.get_all_tools()
                self.assertEqual(["loco_servo"] if visible else [], [t["name"] for t in tools])
                self.assertFalse(any(n.subscriptions for n in ros.executor_robot.nodes))
                if visible:
                    self.assertEqual("control/velocity", tools[0]["topic_in"][0]["format"])
                    info = bundle.dispatch("loco_servo", {"action": "info"})
                    self.assertTrue(info["dry_run"])
                    self.assertFalse(info["physical_output"])
                    self.assertEqual("odometer_unavailable", info["feedback"]["reason"])
                    self.assertFalse(info["feedback"]["command_origin_verified"])
                    self.assertIn("局域网", info["feedback"]["command_origin_warning"])
                    self.assertNotIn("footprint", info["control_interface"])

    def test_navi_preview_core_only_subscription_and_rejected_live_request(self):
        bundle, ros = self._preview_bundle({"state": {"enabled": False}})
        topic = "/actucore/navi/cmd"
        for args in ({"input_topics": [topic, "/other/cmd"]},
                     {"input_topic": topic, "dry_run": False, "require_standing": False}):
            result = bundle.dispatch("loco_servo", {"action": "start", **args})
            self.assertEqual("error", result["state"])
        self.assertFalse(any(n.subscriptions for n in ros.executor_core.nodes))
        started = bundle.dispatch("loco_servo", {"action": "start", "input_topics": [topic]})
        self.assertEqual("ready", started["state"])
        node, = [n for n in ros.executor_core.nodes if n.subscriptions]
        self.assertIs(node.context, ros.ctx_core)
        sub, = node.subscriptions
        self.assertEqual(topic, sub.topic)
        now = time.time_ns() // 1_000_000
        command = dict(schema="motus.control/1", mode="twist", dof=6, stamp_ms=now,
                       obs_stamp_ms=now, ttl_ms=200, source="mcp__actucore__navi",
                       priority=50, seq=1, values=[0.15, -0.05, 0, 0, 0, 0.25])
        sub.callback(types.SimpleNamespace(data=json.dumps(command)))
        status = bundle.dispatch("loco_servo", {"action": "info"})
        self.assertEqual([0.1, -0.05, 0, 0, 0, 0.15], status["preview"])
        self.assertEqual(1, status["accepted"])
        self.assertEqual([], bundle._motion_interrupt_group.blocking_outputs())
        self.assertFalse(status["feedback"]["command_origin_verified"])
        self.assertIn("同域同名", status["feedback"]["command_origin_warning"])
        self.assertFalse(node.publishers)
        result = bundle.dispatch("loco_servo", {"action": "stop"})
        self.assertEqual("idle", result["state"])
        self.assertNotIn(node, ros.executor_core.nodes)
        self.assertFalse(node.subscriptions)
        self.assertFalse(any(n.publishers for n in ros.executor_robot.nodes))

    def test_navi_preview_uses_measured_odin2_twist_and_motion_state_only(self):
        bundle, ros = self._preview_bundle({"odometer": {"enabled": True},
                                           "motion_command_trace": {"enabled": True}})
        def info():
            return bundle.dispatch("loco_servo", {"action": "info"})["feedback"]

        def feed(topic, msg):
            for node in ros.executor_robot.nodes:
                for sub in node.subscriptions:
                    if sub.topic == CONFIG["topics"][topic]:
                        sub.callback(msg)

        feed("body_velocity", types.SimpleNamespace(linear_velocity=[0.4, -0.1], yaw_velocity=0.2))
        self.assertEqual("no_data", info()["reason"])
        self.assertEqual({"x": None, "y": None, "yaw": None}, info()["velocity"])
        feed("motion_state", types.SimpleNamespace(current_motion_task="passive",
                                                    available_transition_motions=[]))
        feed("odometry", odometry_message(stamp=time.time() - 0.1, linear=(0.01, -0.02, 0),
                                           angular=(0, 0, -1.3)))
        measured = info()
        self.assertEqual("passive", measured["motion_task"])
        self.assertTrue(measured["available"])
        self.assertFalse(measured["command_origin_verified"])
        self.assertIn("本机", measured["command_origin_warning"])
        self.assertEqual(CONFIG["topics"]["odometry"], measured["source_topic"])
        self.assertEqual({"x": 0.01, "y": -0.02, "yaw": -1.3}, measured["velocity"])
        self.assertEqual({"x": "m/s", "y": "m/s", "yaw": "rad/s"}, measured["units"])
        self.assertEqual(["yaw"], measured["outside_control_limits"])
        self.assertEqual(1.0, measured["control_limits"]["yaw"])
        self.assertGreaterEqual(measured["source_age_ms"], 99)
        self.assertFalse(any(n.publishers for n in ros.executor_robot.nodes))

    def _preview_with_cached_feedback(self):
        bundle, _ = self._preview_bundle({"odometer": {"enabled": True}})
        state, = (p for p in bundle._active_plugins if isinstance(p, self.device.StatePlugin))
        odom, = (p for p in bundle._active_plugins if isinstance(p, self.device.OdometerPlugin))
        state._on_motion(types.SimpleNamespace(current_motion_task="passive",
                                              available_transition_motions=[]))
        odom._on_odometry(odometry_message(stamp=time.time() - 0.1, linear=(0.1, 0, 0)))
        return bundle, state, odom

    def test_navi_preview_reads_each_cache_once_without_sibling_dispatch(self):
        bundle, state, odom = self._preview_with_cached_feedback()
        with (
            mock.patch.object(state, "dispatch", wraps=state.dispatch) as state_dispatch,
            mock.patch.object(odom, "dispatch", wraps=odom.dispatch) as odom_dispatch,
            mock.patch.object(state, "_snapshot", wraps=state._snapshot) as motion_read,
            mock.patch.object(odom, "velocity_snapshot", wraps=odom.velocity_snapshot) as odom_read,
            mock.patch.object(odom, "_snapshot", wraps=odom._snapshot) as dashboard_read,
        ):
            feedback = bundle.dispatch("loco_servo", {"action": "info"})["feedback"]
            self.assertEqual("passive", feedback["motion_task"])
            self.assertEqual(0.1, feedback["velocity"]["x"])
            motion_read.assert_called_once_with("motion_state")
            odom_read.assert_called_once_with()
            dashboard_read.assert_not_called()
            self.assertEqual([], state_dispatch.call_args_list + odom_dispatch.call_args_list)

        state._updated["motion_state"] = time.monotonic() - 60.0
        feedback = bundle.dispatch("loco_servo", {"action": "info"})["feedback"]
        self.assertIsNone(feedback["motion_task"])
        self.assertEqual(0.1, feedback["velocity"]["x"])

    def test_navi_preview_excludes_failed_providers_with_cached_data(self):
        bundle, state, odom = self._preview_with_cached_feedback()
        bundle.stop_all()
        with (
            mock.patch.object(state, "start", side_effect=RuntimeError("no motion state")),
            mock.patch.object(odom, "start", side_effect=RuntimeError("no odometry")),
        ):
            bundle.start_all()
        self.assertEqual({"StatePlugin", "OdometerPlugin"}, set(bundle._startup_errors))
        feedback = bundle.dispatch("loco_servo", {"action": "info"})["feedback"]
        self.assertEqual("odometer_unavailable", feedback["reason"])
        self.assertIsNone(feedback["motion_task"])
        self.assertEqual({"x": None, "y": None, "yaw": None}, feedback["velocity"])

    def test_navi_preview_needs_only_public_odometer_status(self):
        config = dict(CONFIG, plugins={"odometer": {"source_timeout_sec": 0.25}})
        odom = self.device.OdometerPlugin(config, "robot", self.ros)
        public = types.SimpleNamespace(velocity_snapshot=odom.velocity_snapshot)
        empty = self.device.navi_feedback(public, None)
        self.assertEqual("no_data", empty["reason"])
        self.assertEqual(CONFIG["topics"]["odometry"], empty["source_topic"])
        self.assertEqual(0.25, empty["timeout_sec"])
        odom._on_odometry(odometry_message(stamp=time.time() - 0.4))
        self.assertEqual("stale", self.device.navi_feedback(public, None)["reason"])
        odom._on_odometry(odometry_message(stamp=time.time() - 0.01, angular=(0, 0, -1.25)))
        measured = self.device.navi_feedback(public, None)
        self.assertEqual(-1.25, measured["velocity"]["yaw"])
        self.assertEqual(["yaw"], measured["outside_control_limits"])
        self.assertEqual(1.0, measured["control_limits"]["yaw"])

    def test_navi_preview_treats_rejected_odom_as_unknown_even_after_a_good_sample(self):
        now = time.time()
        for bad, reason in (
            (odometry_message(stamp=now, angular=(0, 0, math.nan)), "non_finite_value"),
            (odometry_message(stamp=now, linear=(80.0, 0, 0)), "implausible_linear_speed"),
            (odometry_message(stamp=now - 1), "timestamp_not_increasing"),
            (odometry_message(stamp=now, x=100), "position_jump"),
            (odometry_message(stamp=now, frame_id="map"), "frame_changed"),
            (odometry_message(stamp=now, child_frame_id="lidar"), "unverified_frame"),
            (odometry_message(stamp=now + 5), "future_stamp"),
            (odometry_message(stamp=0), "missing_stamp"),
        ):
            with self.subTest(reason=reason):
                odom = self.device.OdometerPlugin(CONFIG, "robot", self.ros)
                odom._on_odometry(odometry_message(stamp=now - 0.1, linear=(0.2, 0, 0)))
                odom._on_odometry(bad)
                feedback = self.device.navi_feedback(odom, self.state)
                self.assertFalse(feedback["available"])
                self.assertTrue(all(v is None for v in feedback["velocity"].values()))
                self.assertEqual(reason, feedback["reason"])
                json.dumps(feedback, allow_nan=False)

    def test_navi_preview_checks_both_odometry_clocks_and_recovers(self):
        odom = self.device.OdometerPlugin(CONFIG, "robot", self.ros)
        odom._on_odometry(odometry_message(linear=(math.inf, 0, 0)))
        odom._on_odometry(odometry_message(stamp=time.time() - 3))
        self.assertEqual("stale", self.device.navi_feedback(odom, None)["reason"])
        odom._on_odometry(odometry_message(stamp=time.time() - 0.1))
        self.assertTrue(self.device.navi_feedback(odom, None)["available"])
        with mock.patch.object(self.device.time, "monotonic", return_value=time.monotonic() + 2):
            self.assertEqual("stale", self.device.navi_feedback(odom, None)["reason"])

    def test_navi_preview_rejects_conflicting_frames_and_malformed_source_clock(self):
        odom = self.device.OdometerPlugin(CONFIG, "robot", self.ros)
        sample = odometry_message(frame_id="base_link", stamp=time.time() - 0.1)
        odom._on_odometry(sample)
        self.assertEqual("frame_conflict", self.device.navi_feedback(odom, None)["reason"])
        for nanos in (-1, 1_000_000_000):
            sample.header.stamp.nanosec = nanos
            odom._on_odometry(sample)
            self.assertEqual("invalid_timestamp", self.device.navi_feedback(odom, None)["reason"])

    def test_odometer_retains_pose_and_trip_when_preview_rejects_sensor_clock_lead(self):
        for enabled in (True, False):
            with self.subTest(enabled=enabled), mock.patch.object(self.device, "time") as clock:
                now = 1_700_000_000.0
                config = dict(CONFIG, plugins={"loco_servo": {"enabled": enabled}})
                odom = self.device.OdometerPlugin(config, "robot", self.ros)
                for elapsed in (0, 0.1):
                    clock.time.return_value = now + elapsed
                    clock.monotonic.return_value = 40.0 + elapsed
                    odom._on_odometry(odometry_message(stamp=now + elapsed + 0.003, x=elapsed,
                                                        linear=(0.1, 0, 0)))
                    status = odom.dispatch("status", {})
                    self.assertEqual("running", status["state"])
                    self.assertEqual(elapsed, status["position_m"]["x"])
                    self.assertEqual(elapsed, status["trip_distance_m"])
                    self.assertEqual(elapsed, status["trajectory_position_m"]["x"])
                    if enabled:
                        feedback = self.device.navi_feedback(odom, None)
                        self.assertFalse(feedback["available"])
                        self.assertEqual("future_stamp", feedback["reason"])
                self.assertEqual(2, status["sample_count"]["valid"])
                self.assertEqual(0, status["sample_count"]["invalid"])
                self.assertEqual(5, status["trajectory_point_count"])  # 0 through 0.1 m, spaced 0.025 m

    def test_navi_preview_packaged_and_legacy_frames_are_unverified(self):
        defaults = yaml.safe_load((ROOT / "config.yaml").read_text(encoding="utf-8"))
        legacy = dict(defaults["topics"])
        legacy.pop("odometry_child_frame_id", None)
        for topics in (defaults["topics"], legacy):
            with self.subTest(configured="odometry_child_frame_id" in topics):
                bundle, ros = self._preview_bundle({"odometer": {"enabled": True}}, topics=topics)
                self.assertIn("loco_servo", [tool["name"] for tool in bundle.get_all_tools()])
                node, = [n for n in ros.executor_robot.nodes if n.name == "t800_odometer"]
                now = time.time()
                for index in (0, 1):
                    node.subscriptions[0].callback(odometry_message(
                        stamp=now - .2 + .1 * index, x=.01 * index, linear=(.1, 0, 0)))
                info = bundle.dispatch("loco_servo", {"action": "info"})
                feedback = info["feedback"]
                self.assertFalse(info["physical_output"])
                self.assertFalse(feedback["available"])
                self.assertEqual("unverified_frame", feedback["reason"])
                self.assertIsNone(feedback["expected_child_frame_id"])
                self.assertEqual({"x": None, "y": None, "yaw": None}, feedback["velocity"])
                self.assertEqual(.1, feedback["raw_velocity"]["x"])
                pose = bundle.dispatch("odometer", {"action": "status"})
                self.assertEqual(.1, pose["linear_velocity_m_s"]["x"])
                self.assertEqual(2, pose["sample_count"]["valid"])
                self.assertAlmostEqual(.01, pose["trip_distance_m"])

    def test_navi_preview_requires_one_explicit_exact_body_frame(self):
        for expected, child, available in (
            ("base_link", "base", False),
            ("base_link", "device0/base_link", False),
            ("device0/base_link", "device0/base_link", True),
            ("device0/base_link", "base_link", False),
            ("base", "base", True),
            ("", "", False), (None, "base_link", False), (False, "base_link", False),
            (" base_link", " base_link", False), (["base_link"], "base_link", False),
        ):
            with self.subTest(expected=expected, child=child):
                topics = dict(CONFIG["topics"], odometry_child_frame_id=expected)
                odom = self.device.OdometerPlugin(dict(CONFIG, topics=topics), "robot", self.ros)
                odom._on_odometry(odometry_message(stamp=time.time() - 0.05, child_frame_id=child,
                                                    linear=(0.1, 0, 0)))
                result = self.device.navi_feedback(odom, None)
                self.assertEqual(available, result["available"])
                self.assertEqual(child, result["child_frame_id"])
                self.assertEqual(CONFIG["topics"]["odometry"], result["source_topic"])
                if available:
                    self.assertEqual(expected, result["expected_child_frame_id"])
                    self.assertEqual(0.1, result["velocity"]["x"])
                else:
                    self.assertEqual("unverified_frame", result["reason"])
                    self.assertIsNone(result["velocity"]["x"])

    def test_navi_preview_future_stamp_cannot_become_fresh_without_new_odometry(self):
        bundle, ros = self._preview_bundle({"odometer": {"enabled": True}, "state": {"enabled": False}})
        odom, = [node for node in ros.executor_robot.nodes if node.name == "t800_odometer"]
        receive = odom.subscriptions[0].callback
        now = 1_700_000_000.0
        with mock.patch.object(self.device, "time") as clock:
            clock.time.return_value, clock.monotonic.return_value = now, 50.0
            receive(odometry_message(stamp=now + 0.05, linear=(0.2, 0, 0)))
            for elapsed in (0, 0.1):
                clock.time.return_value = now + elapsed
                clock.monotonic.return_value = 50.0 + elapsed
                feedback = bundle.dispatch("loco_servo", {"action": "info"})["feedback"]
                self.assertEqual("future_stamp", feedback["reason"])
                self.assertFalse(feedback["available"])
                self.assertIsNone(feedback["velocity"]["x"])
            pose = bundle.dispatch("odometer", {"action": "status"})
            self.assertEqual("running", pose["state"])
            self.assertEqual(0.2, pose["linear_velocity_m_s"]["x"])
            self.assertEqual(1, pose["sample_count"]["valid"])
            receive(odometry_message(stamp=now + 0.09, linear=(-0.1, 0, 0)))
            recovered = bundle.dispatch("loco_servo", {"action": "info"})["feedback"]
            self.assertTrue(recovered["available"])
            self.assertEqual(-0.1, recovered["velocity"]["x"])

    def test_navi_preview_future_stamp_cannot_advance_velocity_baseline(self):
        odom = self.device.OdometerPlugin(CONFIG, "robot", self.ros)
        now = 1_700_000_000.0
        with mock.patch.object(self.device, "time") as clock:
            clock.time.return_value, clock.monotonic.return_value = now, 50.0
            odom._on_odometry(odometry_message(stamp=now - 0.1))
            odom._on_odometry(odometry_message(stamp=now + 3600, x=20, linear=(0.2, 0, 0)))
            self.assertEqual("future_stamp", self.device.navi_feedback(odom, None)["reason"])
            odom._on_odometry(odometry_message(stamp=now, x=0.01, linear=(-0.1, 0, 0)))
            recovered = self.device.navi_feedback(odom, None)
            self.assertTrue(recovered["available"], recovered)
            self.assertEqual(-0.1, recovered["velocity"]["x"])
            snapshot = odom.dispatch("status", {})
            # The original odometer follows source time. Its rejection of the
            # next sample must not prevent the preview from recovering.
            self.assertEqual(20.0, snapshot["trip_distance_m"])
            self.assertEqual(2, snapshot["sample_count"]["valid"])
            self.assertEqual(0, snapshot["sample_count"]["invalid"])
            self.assertEqual(1, snapshot["sample_count"]["timestamp_rejected"])
            self.assertEqual("timestamp_not_increasing", snapshot["last_rejection"])
            odom._on_odometry(odometry_message(stamp=now - 0.05))
            self.assertEqual("timestamp_not_increasing", self.device.navi_feedback(odom, None)["reason"])

    def test_navi_preview_keeps_jump_and_frame_checks_after_clock_divergence(self):
        odom = self.device.OdometerPlugin(CONFIG, "robot", self.ros)
        now = 1_700_000_000.0
        with mock.patch.object(self.device, "time") as clock:
            clock.time.return_value, clock.monotonic.return_value = now, 50.0
            for offset, x, frame, reason in (
                (-0.3, 0, "odom", ""),
                (3600, 20, "odom", "future_stamp"),
                (-0.2, 20, "odom", "position_jump"),
                (-0.1, 20.01, "odom", ""),
                (0, 20.02, "map", "frame_changed"),
            ):
                odom._on_odometry(odometry_message(stamp=now + offset, x=x, frame_id=frame,
                                                    linear=(0.1, 0, 0)))
                result = self.device.navi_feedback(odom, None)
                self.assertEqual(reason, result["reason"])
                self.assertEqual(not reason, result["available"])
                self.assertEqual(None if reason else 0.1, result["velocity"]["x"])

    def test_stream_interrupt_registration_independent_of_teleop(self):
        from main import T800DeviceBundle
        from virtual_gamepad import VirtualGamepadPlugin
        names = {"joint_override", "joint_bridge", "virtual_gamepad"}
        for enabled in (None, False, True):
            plugins = {key: {"enabled": True} for key in names}
            if enabled is not None:
                plugins["teleop_control"] = {"enabled": enabled}
            with mock.patch.dict(sys.modules, {"device": self.device}):
                bundle = T800DeviceBundle(dict(CONFIG, plugins=plugins), "robot", FakeRos())
            group = bundle._motion_interrupt_group
            self.assertEqual(group.blocking_outputs(), [])
            pad = next(plugin for plugin in bundle._plugins if isinstance(plugin, VirtualGamepadPlugin))
            pad._lcm = mock.Mock()
            bundle._active_plugins = [pad]
            self.addCleanup(pad.stop)
            for y in (.1, .2):
                result = bundle.dispatch("virtual_gamepad", {"action": "sticks", "left_y": y, "duration": -1})
                self.assertNotIn("error", result)
                self.assertEqual(group.blocking_outputs(), ["virtual_gamepad"])
            outputs = group.interrupt()["outputs"]
            self.assertFalse(pad.motion_active())
            self.assertTrue(names.issubset(outputs))
            self.assertEqual("teleop_control" in outputs, bool(enabled))

    def test_ext_mic_bundle_registration_and_pre_start_topic(self):
        from main import T800DeviceBundle

        for enabled in (False, True):
            plugins = {"state": {"enabled": False}, "ext_mic": {"enabled": enabled},
                       "loco_servo": {"enabled": False}}
            with (
                self.subTest(enabled=enabled),
                mock.patch.dict(sys.modules, {"device": self.device}),
                mock.patch("ext_mic._discover", return_value={}) as discover,
                mock.patch("subprocess.Popen") as spawn,
            ):
                bundle = T800DeviceBundle(dict(CONFIG, plugins=plugins), "robot", FakeRos())
                bundle.start_all()
                try:
                    bundle.health()
                    discover.assert_not_called()
                    tools = bundle.get_all_tools()
                    self.assertEqual(["ext_mic"] if enabled else [], [t["name"] for t in tools])
                    if enabled:
                        self.assertEqual("sensor", tools[0]["type"])
                        self.assertTrue(tools[0]["multiInstance"])
                        info = bundle.dispatch("ext_mic", {"action": "info", "instance_id": "card-ab"})
                        discover.assert_called_once_with(timeout=0.6)
                        self.assertEqual("idle", info["state"])
                        output, = info["topic_out"]
                        self.assertEqual("/robot/ext_mic/card_ab/audio", output["topic"])
                        self.assertEqual("audio/pcm-16k", output["format"])
                    spawn.assert_not_called()
                finally:
                    bundle.stop_all()

    def test_complete_tool_surface_is_declared(self):
        from ext_mic import ExtMicPlugin
        from teleop_control import TeleopControlPlugin
        from virtual_gamepad import VirtualGamepadPlugin

        motion_mode = self.device.SafeMotionModePlugin(CONFIG, "robot", self.ros, self.state)
        joint_plan = self.device.JointPlanPlugin(CONFIG, "robot", self.ros)
        plugins = [
            self.state,
            self.device.LocomotionPlugin(CONFIG, "robot", self.ros, self.state),
            motion_mode,
            self.device.DancePlugin(motion_mode, self.state),
            joint_plan,
            self.device.GesturePlugin(joint_plan),
            self.device.HeadActuatorPlugin(CONFIG, joint_plan, self.state),
            self.device.JointOverridePlugin(CONFIG, "robot", self.ros, self.state),
            self.device.JointBridgePlugin(CONFIG, "robot", self.ros, self.state),
            self.device.LedPlugin(CONFIG, "robot", self.ros),
            self.device.TtsPlugin(CONFIG, "robot", self.ros),
            self.device.MicPlugin(CONFIG, "robot", self.ros),
            ExtMicPlugin(CONFIG, "robot", self.ros),
            self.device.SpeakerPlugin(CONFIG, "robot", self.ros),
            self.device.VisionPlugin(CONFIG, "robot", self.ros),
            self.device.MotorPowerPlugin(CONFIG, "robot", self.ros),
            self.device.NativeNodeControlPlugin(CONFIG, "robot", self.ros),
            self.device.SafetyControlPlugin(CONFIG, "robot", self.ros, self.state),
            self.device.NativeSdkPlugin({"mode": "external"}, "robot", self.ros),
            self.device.HeartbeatStatusPlugin(CONFIG, "robot", self.ros),
            self.device.MotionCommandTracePlugin(CONFIG, "robot", self.ros),
            self.device.OdometerPlugin(CONFIG, "robot", self.ros),
            self.device.MotionEventsPlugin(CONFIG, "robot", self.ros),
            self.device.NativeInterfaceProbePlugin(CONFIG, "robot", self.ros),
            VirtualGamepadPlugin({}, "robot", self.ros),
            TeleopControlPlugin(CONFIG, "robot", self.ros, self.state, auto_loop=False),
        ]
        names = set()
        definitions = []
        for plugin in plugins:
            tools = plugin.get_tools() if hasattr(plugin, "get_tools") else [plugin.get_tool()]
            definitions.extend(tools)
            names.update(tool["name"] for tool in tools)
        self.assertEqual(
            {"joints", "imu", "battery", "motor_health", "motor_state", "motor_command", "joint_command_feedback",
             "gamepad", "motion_state", "driver_health", "model",
             "robot_snapshot", "fault_summary", "stability", "joint_groups", "capabilities", "ros_graph",
             "mainboard", "heartbeat_status", "motion_command_trace", "odometer", "motion_events",
             "native_interface_probe",
             "loco", "safe_motion_mode", "dance", "joint_plan", "joint_plan_state", "gesture", "head",
             "joint_override", "joint_bridge",
             "led", "tts", "mic", "ext_mic", "speaker", "pointcloud", "camera", "depth",
             "motor_power", "native_node_control", "virtual_gamepad", "safety", "native_sdk", "teleop_control"},
            names,
        )
        self.assertEqual(46, len(names))
        self.assertEqual(46, len(definitions), "tool names must be unique")
        for tool in definitions:
            schema = tool.get("inputSchema")
            self.assertEqual("object", schema.get("type"), tool["name"])
            properties = schema.get("properties", {})
            action = properties.get("action")
            if not action:
                continue
            enum = action.get("enum", [])
            self.assertEqual(len(enum), len(set(enum)), tool["name"])
            for action_name, detail in schema.get("x-action-params", {}).items():
                self.assertIn(action_name, enum, tool["name"])
                for parameter in detail.get("params", []):
                    self.assertIn(parameter, properties, f"{tool['name']}.{action_name}")

    def test_latest_head_and_four_pr_cards_are_available_together(self):
        self.assertTrue(hasattr(self.device, "GaitPlugin"))
        self.assertTrue(hasattr(self.device, "MotionRecorderPlugin"))
        motion_mode = self.device.SafeMotionModePlugin(CONFIG, "robot", self.ros, self.state)
        gait = self.device.GaitPlugin(CONFIG, motion_mode, self.state)
        with tempfile.TemporaryDirectory() as recordings_dir:
            config = {
                **CONFIG,
                "plugins": {
                    **CONFIG.get("plugins", {}),
                    "motion_recorder": {"recordings_dir": recordings_dir},
                },
            }
            recorder = self.device.MotionRecorderPlugin(config, "robot", self.ros)
            joint_plan = self.device.JointPlanPlugin(
                CONFIG, "robot", self.ros, self.state
            )
            names = {
                self.device.SpeakerPlugin(CONFIG, "robot", self.ros).get_tool()["name"],
                self.device.LocomotionPlugin(CONFIG, "robot", self.ros, self.state).get_tool()["name"],
                gait.get_tool()["name"],
                recorder.get_tool()["name"],
                self.device.HeadActuatorPlugin(
                    CONFIG, joint_plan, self.state
                ).get_tool()["name"],
            }
        self.assertEqual(
            {"speaker", "loco", "gait", "motion_recorder", "head"}, names
        )

    def test_sensor_lifecycle_schemas_and_info_topics_match_agent_core(self):
        plugins = [
            self.state,
            self.device.HeartbeatStatusPlugin(CONFIG, "robot", self.ros),
            self.device.MotionCommandTracePlugin(CONFIG, "robot", self.ros),
            self.device.OdometerPlugin(CONFIG, "robot", self.ros),
            self.device.MotionEventsPlugin(CONFIG, "robot", self.ros),
            self.device.NativeInterfaceProbePlugin(CONFIG, "robot", self.ros),
            self.device.VisionPlugin(CONFIG, "robot", self.ros),
            self.device.JointPlanPlugin(CONFIG, "robot", self.ros),
        ]
        for plugin in plugins:
            tools = plugin.get_tools() if hasattr(plugin, "get_tools") else [plugin.get_tool()]
            for tool in tools:
                if tool["type"] != "sensor":
                    continue
                action = tool["inputSchema"]["properties"]["action"]
                self.assertTrue({"start", "info", "stop"}.issubset(action["enum"]), tool["name"])
                info = plugin.dispatch("info", {"_tool_name": tool["name"]})
                self.assertTrue(info.get("topic_out"), tool["name"])

    def test_driver_health_is_one_shot_actuator_without_topic_stream(self):
        tool = {item["name"]: item for item in self.state.get_tools()}["driver_health"]
        self.assertEqual("actuator", tool["type"])
        self.assertNotIn("topic_out", tool)
        self.assertEqual(
            ["status"], tool["inputSchema"]["properties"]["action"]["enum"]
        )
        self.assertEqual(["action"], tool["inputSchema"]["required"])
        self.assertNotIn("driver_health", self.state._publishers)

        direct = self.state.dispatch("driver_health", {})
        queried = self.state.dispatch("status", {"_tool_name": "driver_health"})
        self.assertEqual("waiting", direct["state"])
        self.assertEqual("0/9 路数据流正常", direct["health_summary"])
        self.assertEqual(direct["total_sources"], queried["total_sources"])

    def test_odometer_declares_dashboard_topic_and_sensor_actions(self):
        plugin = self.device.OdometerPlugin(CONFIG, "runtime_robot", self.ros)
        tool = plugin.get_tool()
        self.assertEqual("sensor", tool["type"])
        self.assertTrue(tool["readOnly"])
        self.assertEqual(
            [
                {"topic": "/runtime_robot/state/odometer", "format": "data/json"},
                {
                    "topic": "/runtime_robot/state/odometer/trajectory",
                    "format": "sensor/mapping",
                },
            ],
            tool["topic_out"],
        )
        actions = tool["inputSchema"]["properties"]["action"]["enum"]
        self.assertTrue({"start", "info", "status", "reset_trip", "stop"}.issubset(actions))
        self.assertNotIn("required", tool["inputSchema"])

    def test_odometer_starts_with_configured_source_and_no_data_status(self):
        plugin = self.device.OdometerPlugin(CONFIG, "robot", self.ros)
        self.assertEqual("no_data", plugin.dispatch("status", {})["state"])
        plugin.start()
        self.assertEqual(CONFIG["topics"]["odometry"], plugin._node.subscriptions[0].topic)

    def test_odometer_start_reports_running_before_first_message(self):
        plugin = self.device.OdometerPlugin(CONFIG, "robot", self.ros)
        plugin.start()
        reply = plugin.dispatch("start", {})
        self.assertEqual("running", reply["state"])
        self.assertEqual("no_data", reply["data_state"])
        # 收到首帧后 data_state 转为 running
        plugin._on_odometry(odometry_message(x=0.5, stamp=1.0))
        started = plugin.dispatch("start", {})
        self.assertEqual("running", started["state"])
        self.assertEqual("running", started["data_state"])

    def test_odometer_first_frame_sets_baseline_and_exposes_pose(self):
        plugin = self.device.OdometerPlugin(CONFIG, "robot", self.ros)
        plugin._on_odometry(odometry_message(x=1.25, y=-0.18, z=0.02, stamp=5.0))
        status = plugin.dispatch("status", {})
        self.assertEqual("running", status["state"])
        self.assertEqual({"x": 1.25, "y": -0.18, "z": 0.02}, status["position_m"])
        self.assertEqual(0.0, status["distance_total_m"])
        self.assertEqual(0.0, status["trip_distance_m"])
        self.assertEqual({"x": 0.0, "y": 0.0}, status["trajectory_position_m"])
        self.assertEqual(1, status["trajectory_point_count"])
        self.assertTrue(status["baseline_reset"])

    def test_odometer_accumulates_planar_distance_and_ignores_z(self):
        plugin = self.device.OdometerPlugin(CONFIG, "robot", self.ros)
        plugin._on_odometry(odometry_message(z=2.0, stamp=1.0))
        plugin._on_odometry(odometry_message(x=0.3, y=0.4, z=20.0, stamp=2.0))
        status = plugin.dispatch("status", {})
        self.assertAlmostEqual(0.5, status["distance_total_m"])
        self.assertAlmostEqual(0.5, status["trip_distance_m"])

    def test_odometer_reset_trip_preserves_total_distance(self):
        plugin = self.device.OdometerPlugin(CONFIG, "robot", self.ros)
        plugin._on_odometry(odometry_message(stamp=1.0))
        plugin._on_odometry(odometry_message(x=0.4, stamp=2.0))
        reset = plugin.dispatch("reset_trip", {})
        self.assertTrue(reset["trip_reset"])
        self.assertEqual(0.4, reset["distance_total_m"])
        self.assertEqual(0.0, reset["trip_distance_m"])
        self.assertEqual({"x": 0.0, "y": 0.0}, reset["trajectory_position_m"])
        self.assertEqual(1, reset["trajectory_point_count"])
        plugin._on_odometry(odometry_message(x=0.6, stamp=3.0))
        status = plugin.dispatch("status", {})
        self.assertEqual(0.6, status["distance_total_m"])
        self.assertEqual(0.2, status["trip_distance_m"])

    def test_odometer_computes_yaw_heading_and_velocities(self):
        plugin = self.device.OdometerPlugin(CONFIG, "robot", self.ros)
        half_yaw = math.pi / 4.0
        plugin._on_odometry(odometry_message(
            quaternion=(0.0, 0.0, math.sin(half_yaw), math.cos(half_yaw)),
            linear=(0.3, 0.4, 0.2),
            angular=(0.1, -0.2, 0.8),
        ))
        status = plugin.dispatch("status", {})
        self.assertAlmostEqual(math.pi / 2.0, status["orientation"]["yaw_rad"])
        self.assertAlmostEqual(90.0, status["orientation"]["heading_deg"])
        self.assertAlmostEqual(0.5, status["speed_m_s"])
        self.assertEqual({"x": 0.1, "y": -0.2, "z": 0.8}, status["angular_velocity_rad_s"])

    def test_odometer_stationary_hysteresis_and_duration(self):
        plugin = self.device.OdometerPlugin(CONFIG, "robot", self.ros)
        with mock.patch.object(self.device.time, "monotonic", return_value=10.0):
            plugin._on_odometry(odometry_message(linear=(0.02, 0.0, 0.0), stamp=1.0))
        with mock.patch.object(self.device.time, "monotonic", return_value=10.5):
            status = plugin.dispatch("status", {})
        self.assertTrue(status["stationary"])
        self.assertAlmostEqual(0.5, status["stationary_sec"])

        with mock.patch.object(self.device.time, "monotonic", return_value=10.6):
            plugin._on_odometry(odometry_message(linear=(0.04, 0.0, 0.0), stamp=2.0))
        self.assertTrue(plugin.dispatch("status", {})["stationary"])
        with mock.patch.object(self.device.time, "monotonic", return_value=10.7):
            plugin._on_odometry(odometry_message(linear=(0.05, 0.0, 0.0), stamp=3.0))
        self.assertFalse(plugin.dispatch("status", {})["stationary"])
        with mock.patch.object(self.device.time, "monotonic", return_value=10.8):
            plugin._on_odometry(odometry_message(linear=(0.04, 0.0, 0.0), stamp=4.0))
        self.assertFalse(plugin.dispatch("status", {})["stationary"])
        with mock.patch.object(self.device.time, "monotonic", return_value=10.9):
            plugin._on_odometry(odometry_message(linear=(0.03, 0.0, 0.0), stamp=5.0))
        self.assertTrue(plugin.dispatch("status", {})["stationary"])

    def test_odometer_rejects_non_finite_and_zero_quaternion_samples(self):
        plugin = self.device.OdometerPlugin(CONFIG, "robot", self.ros)
        plugin._on_odometry(odometry_message(x=float("nan")))
        plugin._on_odometry(odometry_message(linear=(float("inf"), 0.0, 0.0)))
        plugin._on_odometry(odometry_message(quaternion=(0.0, 0.0, 0.0, 0.0)))
        status = plugin.dispatch("status", {})
        self.assertEqual("no_data", status["state"])
        self.assertEqual(3, status["sample_count"]["invalid"])

    def test_odometer_rejects_jump_then_recovers_from_new_baseline(self):
        plugin = self.device.OdometerPlugin(CONFIG, "robot", self.ros)
        plugin._on_odometry(odometry_message(stamp=1.0))
        plugin._on_odometry(odometry_message(x=20.0, stamp=2.0))
        rejected = plugin.dispatch("status", {})
        self.assertEqual(0.0, rejected["distance_total_m"])
        self.assertTrue(rejected["jump_rejected"])
        self.assertEqual(1, rejected["sample_count"]["jump_rejected"])
        self.assertEqual({"x": 0.0, "y": 0.0}, rejected["trajectory_position_m"])
        plugin._on_odometry(odometry_message(x=20.1, stamp=3.0))
        self.assertAlmostEqual(0.1, plugin.dispatch("status", {})["distance_total_m"])

    def test_odometer_rejects_non_increasing_source_timestamp(self):
        plugin = self.device.OdometerPlugin(CONFIG, "robot", self.ros)
        plugin._on_odometry(odometry_message(stamp=2.0))
        plugin._on_odometry(odometry_message(x=0.2, stamp=1.0))
        status = plugin.dispatch("status", {})
        self.assertEqual(0.0, status["distance_total_m"])
        self.assertEqual(0.0, status["position_m"]["x"])
        self.assertEqual(1, status["sample_count"]["timestamp_rejected"])
        self.assertEqual("timestamp_not_increasing", status["last_rejection"])

    def test_odometer_marks_stale_while_retaining_last_pose(self):
        plugin = self.device.OdometerPlugin(CONFIG, "robot", self.ros)
        plugin._on_odometry(odometry_message(x=1.0))
        plugin._updated = time.monotonic() - 2.0
        status = plugin.dispatch("status", {})
        self.assertEqual("stale", status["state"])
        self.assertTrue(status["stale"])
        self.assertEqual(1.0, status["position_m"]["x"])

    def test_odometer_frame_change_resets_distance_baseline(self):
        plugin = self.device.OdometerPlugin(CONFIG, "robot", self.ros)
        plugin._on_odometry(odometry_message(stamp=1.0, frame_id="odom"))
        plugin._on_odometry(odometry_message(x=1.0, stamp=2.0, frame_id="map"))
        changed = plugin.dispatch("status", {})
        self.assertEqual(0.0, changed["distance_total_m"])
        self.assertEqual(1, changed["sample_count"]["frame_resets"])
        self.assertEqual({"x": 0.0, "y": 0.0}, changed["trajectory_position_m"])
        plugin._on_odometry(odometry_message(x=1.2, stamp=3.0, frame_id="map"))
        self.assertAlmostEqual(0.2, plugin.dispatch("status", {})["distance_total_m"])

    def test_odometer_info_stop_and_dashboard_json_contract(self):
        plugin = self.device.OdometerPlugin(CONFIG, "robot", self.ros)
        info = plugin.dispatch("info", {})
        self.assertEqual("no_data", info["state"])
        self.assertEqual(plugin.get_tool()["topic_out"], info["topic_out"])
        self.assertEqual({"state": "idle"}, plugin.dispatch("stop", {}))

        plugin._on_odometry(odometry_message(x=0.2, linear=(0.1, 0.0, 0.0)))
        plugin._publish()
        payload = json.loads(plugin._publisher.messages[-1].data)
        self.assertEqual("running", payload["state"])
        self.assertIn("position_m", payload)
        self.assertIn("orientation", payload)
        self.assertIn("distance_total_m", payload)
        self.assertIn("stationary_sec", payload)
        self.assertEqual(1, len(plugin._visual_publisher.messages))

    def test_odometer_mapping_payload_renders_relative_trajectory_and_heading(self):
        plugin = self.device.OdometerPlugin(CONFIG, "robot", self.ros)
        plugin._on_odometry(odometry_message(x=10.0, y=20.0, stamp=1.0))
        half_yaw = math.pi / 4.0
        plugin._on_odometry(odometry_message(
            x=10.3,
            y=20.4,
            quaternion=(0.0, 0.0, math.sin(half_yaw), math.cos(half_yaw)),
            stamp=2.0,
        ))
        raw = plugin._visual_payload()
        robot_x, robot_y, display_yaw, flags, point_count = struct.unpack_from(
            "<fffBI", raw, 0
        )
        self.assertAlmostEqual(0.3, robot_x, places=5)
        self.assertAlmostEqual(0.4, robot_y, places=5)
        self.assertAlmostEqual(-math.pi / 2.0, display_yaw, places=5)
        self.assertEqual(7, flags)
        self.assertGreater(point_count, plugin.dispatch("status", {})["trajectory_point_count"])

        metadata_offset = struct.calcsize("<fffBI") + point_count * 12
        metadata_length = struct.unpack_from("<I", raw, metadata_offset)[0]
        metadata = json.loads(raw[
            metadata_offset + 4:metadata_offset + 4 + metadata_length
        ].decode("utf-8"))
        self.assertEqual("odometer", metadata["point_source"])
        self.assertTrue(metadata["robot"]["pose_available"])
        self.assertGreater(metadata["trajectory_points"], 1)
        self.assertAlmostEqual(math.pi / 2.0, metadata["robot"]["yaw"])

    def test_motion_events_is_one_shot_status_actuator_without_topic_stream(self):
        plugin = self.device.MotionEventsPlugin(CONFIG, "robot", self.ros)
        tool = plugin.get_tool()
        schema = tool["inputSchema"]
        self.assertEqual("actuator", tool["type"])
        self.assertNotIn("topic_out", tool)
        self.assertEqual({"action"}, set(schema["properties"]))
        self.assertEqual(["status"], schema["properties"]["action"]["enum"])
        self.assertNotIn("x-action-params", schema)
        self.assertIn("error", plugin.dispatch("debug", {}))

    def test_new_status_plugins_can_start_with_declared_ros_dependencies(self):
        plugins = [
            self.device.HeartbeatStatusPlugin(CONFIG, "robot", self.ros),
            self.device.MotionCommandTracePlugin(CONFIG, "robot", self.ros),
            self.device.MotionEventsPlugin(CONFIG, "robot", self.ros),
            self.device.NativeInterfaceProbePlugin(CONFIG, "robot", self.ros),
        ]
        for plugin in plugins:
            plugin.start()
            plugin.stop()

    def test_motion_trace_prefers_fresh_command_over_stale_odometry(self):
        plugin = self.device.MotionCommandTracePlugin(CONFIG, "robot", self.ros)
        plugin._on_odometry(types.SimpleNamespace(
            header=types.SimpleNamespace(frame_id="odom"),
            child_frame_id="base",
            twist=types.SimpleNamespace(twist=types.SimpleNamespace(
                linear=types.SimpleNamespace(x=0.1, y=0.0, z=0.0),
                angular=types.SimpleNamespace(x=0.0, y=0.0, z=0.0),
            )),
        ))
        plugin._odometry_updated = time.monotonic() - 5.0
        plugin._on_velocity(types.SimpleNamespace(linear_velocity=[0.8, 0.0, 0.0], yaw_velocity=0.0))
        snapshot = plugin.dispatch("status", {})
        self.assertEqual("body_velocity_command", snapshot["source"])
        self.assertEqual("0.80 m/s", snapshot["speed"])

    def test_motion_trace_rejects_implausible_odin_odometry(self):
        plugin = self.device.MotionCommandTracePlugin(CONFIG, "robot", self.ros)
        plugin._on_odometry(types.SimpleNamespace(
            header=types.SimpleNamespace(frame_id="device0/odom"),
            child_frame_id="device0/base_link",
            twist=types.SimpleNamespace(twist=types.SimpleNamespace(
                linear=types.SimpleNamespace(x=-10057.9, y=-27579.0, z=-17383.9),
                angular=types.SimpleNamespace(x=0.0, y=0.0, z=0.0),
            )),
        ))
        plugin._on_gamepad(types.SimpleNamespace(
            hardware_connected=True,
            digital_states=[],
            analog_states=[0.0, 0.0, 0.0, 0.0, 0.0, 0.0],
        ))
        snapshot = plugin.dispatch("status", {})
        self.assertEqual("gamepad_analog", snapshot["source"])
        self.assertEqual("0.00 m/s", snapshot["speed"])
        self.assertEqual("stopped", snapshot["motion_state"])
        self.assertEqual("none", snapshot["direction"])

    def test_motion_trace_recognizes_gamepad_analog_speed(self):
        plugin = self.device.MotionCommandTracePlugin(CONFIG, "robot", self.ros)
        plugin._on_gamepad(types.SimpleNamespace(
            hardware_connected=False,
            digital_states=[],
            analog_states=[0.0, 0.0, -0.4, 0.3, 0.0, 0.0],
        ))
        snapshot = plugin.dispatch("status", {})
        self.assertEqual("gamepad_analog", snapshot["source"])
        self.assertEqual("moving", snapshot["motion_state"])
        self.assertEqual("forward_left", snapshot["direction"])
        self.assertEqual("0.50 m/s", snapshot["speed"])

    def test_motion_events_ignore_implausible_odin_odometry(self):
        plugin = self.device.MotionEventsPlugin(CONFIG, "robot", self.ros)
        plugin._on_odometry(types.SimpleNamespace(
            twist=types.SimpleNamespace(twist=types.SimpleNamespace(
                linear=types.SimpleNamespace(x=-10057.9, y=-27579.0, z=-17383.9),
            )),
        ))
        snapshot = plugin.dispatch("status", {})
        self.assertEqual("no_data", snapshot["state"])

    def test_motion_events_detect_gamepad_motion_transitions(self):
        plugin = self.device.MotionEventsPlugin(CONFIG, "robot", self.ros)
        plugin._on_gamepad(types.SimpleNamespace(
            hardware_connected=False,
            digital_states=[],
            analog_states=[0.0, 0.0, 0.0, 0.5, 0.0, 0.0],
        ))
        moving = plugin.dispatch("status", {})
        self.assertEqual("running", moving["state"])
        self.assertEqual("moving", moving["motion_state"])
        self.assertEqual("move", moving["action"])
        self.assertEqual("0.50 m/s", moving["speed"])
        self.assertEqual(
            {"state", "action", "motion_state", "speed", "current_motion_state"},
            set(moving),
        )

        plugin._on_gamepad(types.SimpleNamespace(
            hardware_connected=False,
            digital_states=[],
            analog_states=[0.0, 0.0, 0.0, 0.0, 0.0, 0.0],
        ))
        stopped = plugin.dispatch("status", {})
        self.assertEqual("stopped", stopped["motion_state"])
        self.assertEqual("0.00 m/s", stopped["speed"])

    def test_motion_events_identify_gamepad_macro_and_motion_state(self):
        plugin = self.device.MotionEventsPlugin(CONFIG, "robot", self.ros)
        digital = [0] * 12
        digital[0] = 1  # LB
        digital[2] = 1  # A
        plugin._on_gamepad(types.SimpleNamespace(
            hardware_connected=True,
            digital_states=digital,
            analog_states=[0.0, 0.0, 0.0, 0.0, 0.0, 0.0],
        ))
        snapshot = plugin.dispatch("status", {})
        self.assertEqual("stand", snapshot["action"])

        plugin._on_motion_state(types.SimpleNamespace(current_motion_task="pd_stand"))
        snapshot = plugin.dispatch("status", {})
        self.assertEqual("pd_stand", snapshot["current_motion_state"])
        self.assertEqual("stand", snapshot["action"])

    def test_motion_events_normalize_screen_motion_states(self):
        plugin = self.device.MotionEventsPlugin(CONFIG, "robot", self.ros)
        for raw, action in (
            ("sit_down", "sit"),
            ("stance_to_sitdown", "sit"),
            ("kneeling_pose", "kneel"),
            ("boxing_combo", "punch"),
            ("screen_punch", "punch"),
        ):
            with self.subTest(raw=raw):
                plugin._on_motion_state(types.SimpleNamespace(current_motion_task=raw))
                snapshot = plugin.dispatch("status", {})
                self.assertEqual(raw, snapshot["current_motion_state"])
                self.assertEqual(action, snapshot["action"])

    def test_motion_events_keep_screen_state_visible_after_idle_gamepad(self):
        plugin = self.device.MotionEventsPlugin(CONFIG, "robot", self.ros)
        plugin._on_motion_state(types.SimpleNamespace(current_motion_task="sit_down"))
        plugin._on_gamepad(types.SimpleNamespace(
            hardware_connected=True,
            digital_states=[0] * 12,
            analog_states=[0.0, 0.0, 0.0, 0.0, 0.0, 0.0],
        ))
        snapshot = plugin.dispatch("status", {})
        self.assertEqual("sit", snapshot["action"])
        self.assertEqual("sit_down", snapshot["current_motion_state"])

    def test_motion_events_accept_ros_array_like_gamepad_states(self):
        class RosArrayLike:
            def __init__(self, values):
                self._values = list(values)

            def __iter__(self):
                return iter(self._values)

            def __bool__(self):
                raise ValueError("ambiguous truth value")

        plugin = self.device.MotionEventsPlugin(CONFIG, "robot", self.ros)
        digital = RosArrayLike([1, 0, 1] + [0] * 9)
        plugin._on_gamepad(types.SimpleNamespace(
            hardware_connected=True,
            digital_states=digital,
            analog_states=[0.0, 0.0, 0.0, 0.0, 0.0, 0.0],
        ))
        snapshot = plugin.dispatch("status", {})
        self.assertEqual("stand", snapshot["action"])

    def test_motion_events_show_rl_basic_as_stand_when_stationary(self):
        plugin = self.device.MotionEventsPlugin(CONFIG, "robot", self.ros)
        plugin._on_motion_state(types.SimpleNamespace(current_motion_task="rl_basic"))
        snapshot = plugin.dispatch("status", {})
        self.assertEqual("rl_basic", snapshot["current_motion_state"])
        self.assertEqual("stand", snapshot["action"])
        self.assertEqual("stopped", snapshot["motion_state"])

    def test_motion_events_locomotion_states_show_stand_when_stationary(self):
        plugin = self.device.MotionEventsPlugin(CONFIG, "robot", self.ros)
        for raw in ("walk", "walk_server", "lower_body_balance", "loco", "rl_terrain"):
            with self.subTest(raw=raw):
                plugin._on_motion_state(types.SimpleNamespace(current_motion_task=raw))
                snapshot = plugin.dispatch("status", {})
                self.assertEqual(raw, snapshot["current_motion_state"])
                self.assertEqual("stand", snapshot["action"])
                self.assertEqual("stopped", snapshot["motion_state"])

    def test_motion_events_locomotion_state_shows_move_while_gamepad_moving(self):
        plugin = self.device.MotionEventsPlugin(CONFIG, "robot", self.ros)
        plugin._on_gamepad(types.SimpleNamespace(
            hardware_connected=True,
            digital_states=[0] * 12,
            analog_states=[0.0, 0.0, 0.0, 0.5, 0.0, 0.0],
        ))
        plugin._on_motion_state(types.SimpleNamespace(current_motion_task="rl_basic"))
        snapshot = plugin.dispatch("status", {})
        self.assertEqual("move", snapshot["action"])
        self.assertEqual("moving", snapshot["motion_state"])

    def test_motion_events_stale_speed_treated_as_stationary(self):
        plugin = self.device.MotionEventsPlugin(CONFIG, "robot", self.ros)
        plugin._on_gamepad(types.SimpleNamespace(
            hardware_connected=True,
            digital_states=[0] * 12,
            analog_states=[0.0, 0.0, 0.0, 0.5, 0.0, 0.0],
        ))
        snapshot = plugin.dispatch("status", {})
        self.assertEqual("move", snapshot["action"])
        self.assertEqual("moving", snapshot["motion_state"])
        # If the gamepad/odometry topic stops publishing, the latest speed sample
        # becomes stale and a stationary robot must not keep showing as moving.
        with plugin._lock:
            plugin._latest_speed_updated = time.monotonic() - 2.0
        snapshot = plugin.dispatch("status", {})
        self.assertEqual("stand", snapshot["action"])
        self.assertEqual("stopped", snapshot["motion_state"])
        plugin._on_motion_state(types.SimpleNamespace(current_motion_task="walk_server"))
        snapshot = plugin.dispatch("status", {})
        self.assertEqual("stand", snapshot["action"])
        self.assertEqual("stopped", snapshot["motion_state"])

    def test_motion_events_transitions_map_to_target(self):
        plugin = self.device.MotionEventsPlugin(CONFIG, "robot", self.ros)
        for raw, action in (
            ("rl_mimic_stance_to_sitdown", "sit"),
            ("stance_to_sitdown", "sit"),
            ("rl_mimic_sitdown_to_stance", "stand"),
            ("sitdown_to_stance", "stand"),
            ("supine_to_stance", "get_up"),
            ("rl_mimic_prone_to_stance", "get_up"),
            ("rl_mimic_stance_to_supine", "lie"),
            ("rl_mimic_stance_to_kneeling", "kneel"),
            ("rl_mimic_kneeling_to_stance", "stand"),
        ):
            with self.subTest(raw=raw):
                plugin._on_motion_state(types.SimpleNamespace(current_motion_task=raw))
                snapshot = plugin.dispatch("status", {})
                self.assertEqual(raw, snapshot["current_motion_state"])
                self.assertEqual(action, snapshot["action"])

    def test_motion_events_unidentifiable_passive_is_reported_as_unknown(self):
        plugin = self.device.MotionEventsPlugin(CONFIG, "robot", self.ros)
        plugin._on_motion_request(types.SimpleNamespace(target_motion_name="passive"))
        plugin._on_motion_state(types.SimpleNamespace(
            current_motion_task="passive",
            available_transition_motions=[],
        ))
        snapshot = plugin.dispatch("status", {})
        self.assertEqual("unknown", snapshot["current_motion_state"])
        self.assertEqual("unknown", snapshot["action"])

    def test_motion_events_lie_request_can_display_passive_feedback_as_lie(self):
        plugin = self.device.MotionEventsPlugin(CONFIG, "robot", self.ros)
        plugin._on_motion_request(types.SimpleNamespace(target_motion_name="rl_mimic_stance_to_supine"))
        plugin._on_motion_state(types.SimpleNamespace(
            current_motion_task="passive",
            available_transition_motions=["rl_mimic_supine_to_stance"],
        ))
        snapshot = plugin.dispatch("status", {})
        self.assertEqual("lie", snapshot["current_motion_state"])
        self.assertEqual("lie", snapshot["action"])

    def test_motion_events_sit_transition_passive_feedback_displays_sit(self):
        plugin = self.device.MotionEventsPlugin(CONFIG, "robot", self.ros)
        plugin._on_motion_request(types.SimpleNamespace(target_motion_name="rl_mimic_stance_to_sitdown"))
        plugin._on_motion_state(types.SimpleNamespace(
            current_motion_task="passive",
            available_transition_motions=["rl_mimic_sitdown_to_stance"],
        ))
        snapshot = plugin.dispatch("status", {})
        self.assertEqual("sit", snapshot["current_motion_state"])
        self.assertEqual("sit", snapshot["action"])

    def test_motion_events_idle_never_leaks_to_model_output(self):
        plugin = self.device.MotionEventsPlugin(CONFIG, "robot", self.ros)
        plugin._on_motion_state(types.SimpleNamespace(
            current_motion_task="pd_stand",
            available_transition_motions=[],
        ))
        plugin._on_motion_state(types.SimpleNamespace(
            current_motion_task="idle",
            available_transition_motions=[],
        ))
        snapshot = plugin.dispatch("status", {})
        self.assertEqual("stand", snapshot["action"])
        self.assertEqual("stand", snapshot["current_motion_state"])
        self.assertNotIn("idle", json.dumps(snapshot))
        self.assertNotIn("passive", json.dumps(snapshot))

    def test_motion_events_punch_buttons_map_to_punch_names(self):
        plugin = self.device.MotionEventsPlugin(CONFIG, "robot", self.ros)
        # 左直拳 A + CROSS_Y_RIGHT
        left = [0] * 12
        left[2] = 1  # A
        left[11] = 1  # CROSS_Y_RIGHT
        plugin._on_gamepad(types.SimpleNamespace(
            hardware_connected=True,
            digital_states=left,
            analog_states=[0.0] * 6,
        ))
        snapshot = plugin.dispatch("status", {})
        self.assertEqual("left_straight", snapshot["action"])

        # 右直拳 A + CROSS_Y_LEFT
        right = [0] * 12
        right[2] = 1  # A
        right[10] = 1  # CROSS_Y_LEFT
        plugin._on_gamepad(types.SimpleNamespace(
            hardware_connected=True,
            digital_states=right,
            analog_states=[0.0] * 6,
        ))
        snapshot = plugin.dispatch("status", {})
        self.assertEqual("right_straight", snapshot["action"])

    def test_motion_events_punch_action_survives_same_motion_state_republish(self):
        plugin = self.device.MotionEventsPlugin(CONFIG, "robot", self.ros)
        # Enter the boxing motion state, then throw a left straight punch.
        plugin._on_motion_state(types.SimpleNamespace(current_motion_task="rl_mimic_boxing"))
        left = [0] * 12
        left[2] = 1  # A
        left[11] = 1  # CROSS_Y_RIGHT
        plugin._on_gamepad(types.SimpleNamespace(
            hardware_connected=True,
            digital_states=left,
            analog_states=[0.0] * 6,
        ))
        snapshot = plugin.dispatch("status", {})
        self.assertEqual("left_straight", snapshot["action"])
        # T800 keeps the same current_motion_task while punching; re-publishing the
        # same boxing state must not override the fresher gamepad action.
        plugin._on_motion_state(types.SimpleNamespace(current_motion_task="rl_mimic_boxing"))
        plugin._on_motion_state(types.SimpleNamespace(current_motion_task="rl_mimic_boxing"))
        snapshot = plugin.dispatch("status", {})
        self.assertEqual("left_straight", snapshot["action"])
        # Releasing the buttons falls back to the boxing motion state action.
        plugin._on_gamepad(types.SimpleNamespace(
            hardware_connected=True,
            digital_states=[0] * 12,
            analog_states=[0.0] * 6,
        ))
        snapshot = plugin.dispatch("status", {})
        self.assertEqual("punch", snapshot["action"])

    def test_derived_diagnostics_and_capability_resources(self):
        self.state._set("imu", {
            "rpy_rad": [1.1, 0.0, 0.0],
            "angular_velocity_rad_s": [0.0, 0.0, 0.0],
        })
        self.state._set("motor_health", {
            "offline": [0, 1], "enabled": [1, 0], "error_code": [0, 7],
            "motor_temperature_c": [30.0, 80.0],
        })
        self.state._set("battery", {"error_code": 0})
        self.assertEqual("fall_risk", self.state.dispatch("stability", {})["state"])
        faults = self.state.dispatch("fault_summary", {})
        self.assertEqual([1], faults["offline_joints"])
        self.assertEqual(7, faults["motor_errors"][0]["code"])
        self.assertEqual(25, self.state.dispatch("capabilities", {})["dof"])
        self.assertEqual([23, 24], [item["index"] for item in
                                   self.state.dispatch("joint_groups", {})["groups"]["head"]])

    def test_driver_health_aggregates_audio_and_odin2_stream_freshness(self):
        mic = self.device.MicPlugin(CONFIG, "robot", self.ros)
        vision = self.device.VisionPlugin(CONFIG, "robot", self.ros)
        now = time.monotonic()
        mic._running = True
        mic._last_chunk_at = now
        mic._samples_published = 512
        mic._chunks_published = 1
        vision._running = True
        vision._enabled_tools.update(vision._TOOL_NAMES)
        vision._updated = {
            "pointcloud": now,
            "camera_left": now,
            "camera_right": now,
            "depth": now,
        }
        vision._frames = {
            "pointcloud": 3,
            "camera_left": 4,
            "camera_right": 4,
            "depth": 2,
        }
        self.state.register_health_provider("mic", mic.health_sources)
        self.state.register_health_provider("vision", vision.health_sources)
        for name in self.state._STREAMS:
            if name != "driver_health":
                self.state._set(name, {})

        health = self.state.dispatch("driver_health", {})
        self.assertEqual("running", health["state"])
        self.assertEqual((14, 14, 14), (
            health["connected_sources"], health["fresh_sources"], health["total_sources"],
        ))
        self.assertEqual("running", health["robot_state"])
        self.assertEqual("running", health["audio_state"])
        self.assertEqual("running", health["odin2_state"])
        self.assertEqual("14/14 路数据流正常", health["health_summary"])
        self.assertEqual("running · 9/9 路正常", health["robot_summary"])
        self.assertEqual("running · 1/1 路正常", health["audio_summary"])
        self.assertEqual("running · 4/4 路正常", health["odin2_summary"])
        self.assertEqual("running", health["microphone_state"])
        self.assertEqual("running", health["odin2_camera_right_state"])
        self.assertEqual([], health["issues"])
        self.assertEqual(512, health["sources"]["microphone"]["samples_published"])
        self.assertEqual(3, health["sources"]["odin2_pointcloud"]["frames"])

        vision._updated["camera_right"] = time.monotonic() - 2.0
        degraded = self.state.dispatch("driver_health", {})
        self.assertEqual("degraded", degraded["state"])
        self.assertEqual("degraded", degraded["odin2_state"])
        self.assertEqual("stale", degraded["odin2_camera_right_state"])
        self.assertEqual("degraded · 3/4 路正常", degraded["odin2_summary"])
        self.assertEqual("stale", degraded["sources"]["odin2_camera_right"]["state"])
        self.assertIn("Odin2 右相机: stale", degraded["issues"])

    def test_locomotion_allowed_state_publishes_and_stops(self):
        plugin = self.device.LocomotionPlugin(CONFIG, "robot", self.ros, self.state)
        plugin.start()
        self.state._on_motion(types.SimpleNamespace(
            current_motion_task="rl_basic",
            available_transition_motions=["passive"],
        ))
        result = plugin.dispatch("move", {"vx": 0.9, "vy": -0.9, "vyaw": 0.9, "duration": 0.03})
        self.assertNotIn("action_id", result)
        self.assertEqual(0.9, result["vx"])
        self.assertEqual(-0.9, result["vy"])
        time.sleep(0.08)
        self.assertGreaterEqual(len(plugin._publisher.messages), 2)
        self.assertEqual(0.0, plugin._publisher.messages[-1].yaw_velocity)

    def test_locomotion_rejects_direct_velocity_outside_safety_limits(self):
        plugin = self.device.LocomotionPlugin(CONFIG, "robot", self.ros, self.state)
        plugin.start()
        self.state._on_motion(types.SimpleNamespace(
            current_motion_task="rl_basic",
            available_transition_motions=["passive"],
        ))
        plugin.dispatch("move", {"vx": 0.1, "duration": -1})

        rejected = plugin.dispatch("move", {
            "vx": 100.0,
            "vy": 0.0,
            "vyaw": 100.0,
            "duration": 0.1,
        })

        self.assertEqual("SAFETY_LIMIT", rejected["code"])
        self.assertIn("vx", rejected["error"])
        self.assertIn("vyaw", rejected["error"])
        self.assertFalse(plugin._stream.snapshot().active)
        self.assertEqual([0.0, 0.0], plugin._publisher.messages[-1].linear_velocity)
        self.assertEqual(0.0, plugin._publisher.messages[-1].yaw_velocity)

    def test_locomotion_treats_optional_nulls_as_omitted_defaults(self):
        plugin = self.device.LocomotionPlugin(CONFIG, "robot", self.ros, self.state)
        plugin.start()
        self.state._on_motion(types.SimpleNamespace(
            current_motion_task="rl_basic",
            available_transition_motions=["passive"],
        ))

        result = plugin.dispatch("move", {
            "vx": 0.1,
            "vy": None,
            "vyaw": None,
            "duration": None,
        })

        self.assertEqual("completed", result["state"])
        self.assertEqual(0.1, result["vx"])
        self.assertEqual(0.0, result["vy"])
        self.assertEqual(0.0, result["vyaw"])
        self.assertEqual(1.0, result["duration"])
        plugin.dispatch("stop_move", {})
        properties = plugin.get_tool()["inputSchema"]["properties"]
        self.assertEqual(0.0, properties["vy"]["default"])
        self.assertEqual(0.0, properties["vyaw"]["default"])
        self.assertEqual(1.0, properties["duration"]["default"])

    def test_locomotion_rejects_invalid_and_composite_safety_limits(self):
        plugin = self.device.LocomotionPlugin(CONFIG, "robot", self.ros, self.state)
        plugin.start()
        self.state._on_motion(types.SimpleNamespace(
            current_motion_task="rl_basic",
            available_transition_motions=["passive"],
        ))
        cases = [
            ("move", {"vx": True, "duration": 0.1}, "INVALID_ARGUMENT"),
            ("move", {"vx": "0.1", "duration": 0.1}, "INVALID_ARGUMENT"),
            ("move", {"vx": 10**400, "duration": 0.1}, "INVALID_ARGUMENT"),
            ("move", {"vx": float("nan"), "duration": 0.1}, "INVALID_ARGUMENT"),
            ("move", {"vx": 0.1, "duration": -0.5}, "INVALID_ARGUMENT"),
            ("move", {"vx": 0.1, "duration": 10.1}, "SAFETY_LIMIT"),
            ("move_displacement", {"x_m": 0.1, "y_m": 0, "speed_m_s": 10}, "SAFETY_LIMIT"),
            ("move_displacement", {"x_m": 0.1, "y_m": 0, "speed_m_s": None}, "INVALID_ARGUMENT"),
            ("move_displacement", {"x_m": 0.1, "y_m": 0, "speed_m_s": 0}, "INVALID_ARGUMENT"),
            ("turn_angle", {"angle_rad": 0.1, "angular_speed_rad_s": 10}, "SAFETY_LIMIT"),
            ("turn_angle", {"angle_rad": 0.1, "angular_speed_rad_s": 0}, "INVALID_ARGUMENT"),
            ("arc", {"radius_m": 1, "angle_rad": 0.1, "linear_speed_m_s": 10}, "SAFETY_LIMIT"),
            ("arc", {"radius_m": 0.1, "angle_rad": 0.1, "linear_speed_m_s": 0.2}, "SAFETY_LIMIT"),
        ]
        for action, arguments, expected_code in cases:
            with self.subTest(action=action, arguments=arguments):
                plugin.dispatch("move", {"vx": 0.1, "duration": -1})
                rejected = plugin.dispatch(action, arguments)
                self.assertEqual(expected_code, rejected["code"])
                self.assertIn("error", rejected)
                self.assertFalse(plugin._stream.snapshot().active)
                self.assertEqual([0.0, 0.0], plugin._publisher.messages[-1].linear_velocity)
                self.assertEqual(0.0, plugin._publisher.messages[-1].yaw_velocity)

        duration_schema = plugin.get_tool()["inputSchema"]["properties"]["duration"]
        self.assertEqual(
            [
                {"type": "number", "const": -1},
                {"type": "number", "minimum": 0, "maximum": 10.0},
            ],
            duration_schema["anyOf"],
        )

    def test_locomotion_accepts_official_walk_states_without_force(self):
        plugin = self.device.LocomotionPlugin(CONFIG, "robot", self.ros, self.state)
        plugin.start()
        schema = plugin.get_tool()["inputSchema"]
        self.assertEqual(
            ["move", "move_displacement", "turn_angle", "arc"],
            schema["x-completion"]["actions"],
        )
        self.assertEqual(
            {"on_interrupt_motion": {"action": "stop_move"}},
            schema["x-hooks"],
        )
        self.assertNotIn("force", schema["properties"])
        for motion in ("rl_basic", "walk", "lower_body_balance"):
            with self.subTest(motion=motion):
                self.state._on_motion(types.SimpleNamespace(
                    current_motion_task=motion,
                    available_transition_motions=["passive"],
                ))
                result = plugin.dispatch("move", {
                    "vx": 0.2,
                    "duration": 0.01,
                })
                self.assertEqual("completed", result["state"])
                self.assertEqual(0.2, result["vx"])
                plugin.dispatch("stop_move", {})

        self.state._on_motion(types.SimpleNamespace(
            current_motion_task="idle",
            available_transition_motions=["passive"],
        ))
        rejected = plugin.dispatch("move", {"vx": 0.1, "duration": 0.01})
        self.assertIn("rl_basic", rejected["error"])

    def test_locomotion_continuous_move_does_not_block_manual_stop(self):
        plugin = self.device.LocomotionPlugin(CONFIG, "robot", self.ros, self.state)
        plugin.start()
        self.state._on_motion(types.SimpleNamespace(
            current_motion_task="rl_basic",
            available_transition_motions=["passive"],
        ))

        result = plugin.dispatch("move", {"vx": 0.1, "duration": -1})

        self.assertNotIn("action_id", result)
        self.assertEqual("stopped", plugin.dispatch("stop_move", {})["state"])

    def test_locomotion_timed_move_separates_preparation_and_reports_acp(self):
        config = {
            **CONFIG,
            "control": {
                **CONFIG["control"],
                "locomotion_prepare_duration_sec": 0.04,
            },
        }
        plugin = self.device.LocomotionPlugin(config, "robot", self.ros, self.state)
        plugin.start()
        plugin._ACP_MIN_DURATION_SEC = 0.05
        completions = []
        plugin._acp_notify = lambda *args: completions.append(args)
        self.state._on_motion(types.SimpleNamespace(
            current_motion_task="rl_basic",
            available_transition_motions=["passive"],
        ))

        result = plugin.dispatch("move", {"vx": 0.1, "duration": 0.03})

        self.assertTrue(result["action_id"].startswith("t800_loco_"))
        self.assertEqual(0.04, result["preparation_duration"])
        self.assertEqual(0.03, result["duration"])
        self.assertEqual(0.07, result["command_duration"])
        time.sleep(0.045)
        self.assertTrue(plugin._stream.snapshot().active)
        time.sleep(0.06)
        self.assertFalse(plugin._stream.snapshot().active)
        self.assertEqual(0.0, plugin._publisher.messages[-1].yaw_velocity)
        self.assertEqual(result["action_id"], completions[0][0])
        self.assertEqual("completed", completions[0][1])

    def test_locomotion_concurrent_starts_complete_every_action_id_once(self):
        plugin = self.device.LocomotionPlugin(CONFIG, "robot", self.ros, self.state)
        plugin.start()
        plugin._ACP_MIN_DURATION_SEC = 0.01
        completions = []
        plugin._acp_notify = lambda *args: completions.append(args)
        self.state._on_motion(types.SimpleNamespace(
            current_motion_task="rl_basic",
            available_transition_motions=["passive"],
        ))
        first_publish_entered = threading.Event()
        allow_first_publish = threading.Event()
        real_publish = plugin._stream._publisher
        publish_calls = 0

        def gated_publish(payload):
            nonlocal publish_calls
            publish_calls += 1
            if publish_calls == 1:
                first_publish_entered.set()
                allow_first_publish.wait(timeout=1.0)
            real_publish(payload)

        plugin._stream._publisher = gated_publish
        results = [{}, {}]
        first = threading.Thread(target=lambda: results[0].update(
            plugin.dispatch("move", {"vx": 0.1, "duration": 0.05})
        ))
        second = threading.Thread(target=lambda: results[1].update(
            plugin.dispatch("move", {"vx": 0.2, "duration": 0.05})
        ))
        first.start()
        self.assertTrue(first_publish_entered.wait(timeout=1.0))
        second.start()
        allow_first_publish.set()
        first.join(timeout=1.0)
        second.join(timeout=1.0)
        deadline = time.monotonic() + 1.0
        while len(completions) < 2 and time.monotonic() < deadline:
            time.sleep(0.01)

        action_ids = {result["action_id"] for result in results}
        self.assertEqual(2, len(action_ids))
        self.assertEqual(action_ids, {call[0] for call in completions})
        self.assertEqual(2, len(completions))
        self.assertIn("cancelled", {call[1] for call in completions})
        self.assertIn("completed", {call[1] for call in completions})

    def test_locomotion_release_failure_completes_error_and_stays_gated(self):
        plugin = self.device.LocomotionPlugin(CONFIG, "robot", self.ros, self.state)
        plugin.start()
        plugin._ACP_MIN_DURATION_SEC = 0.01
        completions = []
        plugin._acp_notify = lambda *args: completions.append(args)
        self.state._on_motion(types.SimpleNamespace(
            current_motion_task="rl_basic",
            available_transition_motions=["passive"],
        ))
        real_publish = plugin._publisher.publish
        fail_release = True

        def publish(message):
            if (
                fail_release
                and list(message.linear_velocity) == [0.0, 0.0]
                and float(message.yaw_velocity) == 0.0
            ):
                raise RuntimeError("zero velocity transport failed")
            real_publish(message)

        plugin._publisher.publish = publish
        moving = plugin.dispatch("move", {"vx": 0.2, "duration": 0.5})
        stopped = plugin.dispatch("stop_move", {})

        self.assertEqual("error", stopped["state"])
        self.assertTrue(stopped["release_failed"])
        self.assertTrue(plugin.motion_active())
        deadline = time.monotonic() + 1.0
        while not completions and time.monotonic() < deadline:
            time.sleep(0.01)
        self.assertEqual(moving["action_id"], completions[0][0])
        self.assertEqual("error", completions[0][1])

        fail_release = False
        retried = plugin.dispatch("stop_move", {})
        self.assertEqual("stopped", retried["state"])
        self.assertFalse(plugin.motion_active())

    def test_locomotion_natural_release_failure_also_stays_gated(self):
        plugin = self.device.LocomotionPlugin(CONFIG, "robot", self.ros, self.state)
        plugin.start()
        plugin._ACP_MIN_DURATION_SEC = 0.01
        completions = []
        plugin._acp_notify = lambda *args: completions.append(args)
        self.state._on_motion(types.SimpleNamespace(
            current_motion_task="rl_basic",
            available_transition_motions=["passive"],
        ))
        real_publish = plugin._publisher.publish

        def publish(message):
            if (
                list(message.linear_velocity) == [0.0, 0.0]
                and float(message.yaw_velocity) == 0.0
            ):
                raise RuntimeError("natural zero transport failed")
            real_publish(message)

        plugin._publisher.publish = publish
        moving = plugin.dispatch("move", {"vx": 0.2, "duration": 0.03})
        deadline = time.monotonic() + 1.0
        while not completions and time.monotonic() < deadline:
            time.sleep(0.01)

        self.assertEqual(moving["action_id"], completions[0][0])
        self.assertEqual("error", completions[0][1])
        self.assertTrue(plugin.motion_active())
        self.assertTrue(plugin.dispatch("status", {})["release_failed"])

    def test_locomotion_manual_stop_zeroes_active_timed_action(self):
        plugin = self.device.LocomotionPlugin(CONFIG, "robot", self.ros, self.state)
        plugin.start()
        self.state._on_motion(types.SimpleNamespace(
            current_motion_task="rl_basic",
            available_transition_motions=["passive"],
        ))
        plugin.dispatch("move", {"vx": 0.1, "duration": 0.5})

        stopped = plugin.dispatch("stop_move", {})

        self.assertEqual("stopped", stopped["state"])
        self.assertEqual(0.0, plugin._publisher.messages[-1].yaw_velocity)

    def test_locomotion_watchdog_zeroes_velocity(self):
        plugin = self.device.LocomotionPlugin(CONFIG, "robot", self.ros, self.state)
        plugin.start()
        self.state._on_motion(types.SimpleNamespace(
            current_motion_task="rl_basic",
            available_transition_motions=["passive"],
        ))
        plugin.dispatch("move", {"vx": 0.1, "duration": 0.5})
        plugin._stream._last_publish_at = time.monotonic() - 2.0

        plugin._stream_health_check()

        self.assertEqual(0.0, plugin._publisher.messages[-1].yaw_velocity)

    def test_locomotion_background_publish_failure_is_visible_and_zeroes(self):
        plugin = self.device.LocomotionPlugin(CONFIG, "robot", self.ros, self.state)
        plugin.start()
        self.state._on_motion(types.SimpleNamespace(
            current_motion_task="rl_basic",
            available_transition_motions=["passive"],
        ))
        real_publish = plugin._stream._publisher
        publish_count = 0

        def fail_after_first(payload):
            nonlocal publish_count
            publish_count += 1
            if publish_count > 1:
                raise RuntimeError("velocity publisher failed")
            real_publish(payload)

        plugin._stream._publisher = fail_after_first
        plugin.dispatch("move", {"vx": 0.1, "duration": 0.5})

        deadline = time.monotonic() + 0.5
        while plugin._stream.snapshot().active and time.monotonic() < deadline:
            time.sleep(0.01)
        self.assertEqual("velocity publisher failed", plugin._stream.snapshot().error)
        self.assertEqual(0.0, plugin._publisher.messages[-1].yaw_velocity)

    def test_locomotion_rejected_command_stops_existing_stream(self):
        plugin = self.device.LocomotionPlugin(CONFIG, "robot", self.ros, self.state)
        plugin.start()
        self.state._on_motion(types.SimpleNamespace(
            current_motion_task="rl_basic",
            available_transition_motions=["passive"],
        ))
        plugin.dispatch("move", {"vx": 0.1, "duration": -1})

        rejected = plugin.dispatch("move_displacement", {"x_m": 0, "y_m": 0})

        self.assertIn("non-zero", rejected["error"])
        self.assertFalse(plugin._stream.snapshot().active)
        self.assertEqual(0.0, plugin._publisher.messages[-1].yaw_velocity)

    def test_locomotion_motion_state_transition_stops_active_stream(self):
        plugin = self.device.LocomotionPlugin(CONFIG, "robot", self.ros, self.state)
        plugin.start()
        self.state._on_motion(types.SimpleNamespace(
            current_motion_task="rl_basic",
            available_transition_motions=["passive"],
        ))
        plugin.dispatch("move", {"vx": 0.1, "duration": -1})
        self.state._on_motion(types.SimpleNamespace(
            current_motion_task="passive",
            available_transition_motions=["pd_stand"],
        ))

        plugin._stream_health_check()

        self.assertFalse(plugin._stream.snapshot().active)
        self.assertEqual(0.0, plugin._publisher.messages[-1].yaw_velocity)

    def test_locomotion_force_cannot_bypass_motion_state_gate(self):
        plugin = self.device.LocomotionPlugin(CONFIG, "robot", self.ros, self.state)
        plugin.start()
        self.state._on_motion(types.SimpleNamespace(
            current_motion_task="passive",
            available_transition_motions=["pd_stand"],
        ))

        rejected = plugin.dispatch("move", {
            "vx": 0.1, "duration": 0.1, "force": True,
        })

        self.assertIn("rl_basic", rejected["error"])
        self.assertFalse(plugin._stream.snapshot().active)
        self.assertEqual(0.0, plugin._publisher.messages[-1].yaw_velocity)

    def test_locomotion_rejects_timed_commands_beyond_safety_limit(self):
        plugin = self.device.LocomotionPlugin(CONFIG, "robot", self.ros, self.state)
        plugin.start()
        self.state._on_motion(types.SimpleNamespace(
            current_motion_task="rl_basic",
            available_transition_motions=["passive"],
        ))
        rejected = plugin.dispatch("move", {
            "vx": 0.1,
            "duration": plugin._MAX_TIMED_DURATION_SEC + 0.1,
        })
        self.assertEqual("SAFETY_LIMIT", rejected["code"])
        self.assertIn("10s safety limit", rejected["error"])

    def test_locomotion_open_loop_composites(self):
        plugin = self.device.LocomotionPlugin(CONFIG, "robot", self.ros, self.state)
        plugin.start()
        self.state._on_motion(types.SimpleNamespace(
            current_motion_task="rl_basic",
            available_transition_motions=["passive"],
        ))
        move = plugin.dispatch("move_displacement", {
            "x_m": 1.0, "y_m": 0.0, "speed_m_s": 0.5,
        })
        self.assertTrue(move["open_loop"])
        self.assertAlmostEqual(0.5, move["vx"])
        self.assertAlmostEqual(2.0, move["duration"])
        plugin.dispatch("stop_move", {})
        turn = plugin.dispatch("turn_angle", {
            "angle_rad": -1.0, "angular_speed_rad_s": 0.5,
        })
        self.assertAlmostEqual(-0.5, turn["vyaw"])
        plugin.dispatch("stop_move", {})
        arc = plugin.dispatch("arc", {
            "radius_m": 1.0, "angle_rad": 1.0, "linear_speed_m_s": 0.5,
        })
        self.assertAlmostEqual(arc["vx"], arc["vyaw"])
        plugin.dispatch("stop_move", {})

    def test_safe_motion_mode_exposes_only_verified_actions(self):
        plugin = self._safe_mode_plugin()
        tool = plugin.get_tool()
        schema = tool["inputSchema"]
        self.assertEqual("safe_motion_mode", tool["name"])
        self.assertEqual(["stand", "sit", "lie"], schema["properties"]["action"]["enum"])
        self.assertEqual({"action"}, set(schema["properties"]))
        self.assertNotIn("x-action-params", schema)
        for removed in ("idle", "passive", "wait", "force", "timeout_sec", "stand_stabilize_sec"):
            self.assertNotIn(removed, json.dumps(schema))

    def _safe_mode_plugin(self):
        config = {
            **CONFIG,
            "control": {
                **CONFIG["control"],
                "mode_transition_timeout_sec": 0.8,
                "mode_stand_stabilize_sec": 0.0,
            },
        }
        plugin = self.device.SafeMotionModePlugin(config, "robot", self.ros, self.state)
        plugin.start()
        return plugin

    def test_safe_motion_mode_same_mode_is_noop(self):
        plugin = self._safe_mode_plugin()
        self.state._current_motion = "passive"
        self.state._available_motions = ["rl_mimic_supine_to_stance"]
        result = plugin.dispatch("lie", {})
        self.assertEqual("completed", result["state"])
        self.assertEqual("already lie", result["transition"])
        self.assertEqual(["lie"], result["transition_path"])
        self.assertFalse(result["changed"])
        self.assertEqual([], plugin._publisher.messages)

    def test_safe_motion_mode_sit_to_lie_chains_stand_first(self):
        plugin = self._safe_mode_plugin()
        self.state._current_motion = "pd_sitdown"
        self.state._available_motions = ["rl_mimic_sitdown_to_stance"]

        def robot_executes():
            time.sleep(0.05)
            plugin._state._current_motion = "pd_stand"
            plugin._state._available_motions = ["rl_mimic_stance_to_supine"]
            time.sleep(0.05)
            plugin._state._current_motion = "passive"
            plugin._state._available_motions = ["rl_mimic_supine_to_stance"]

        thread = threading.Thread(target=robot_executes)
        thread.start()
        result = plugin.dispatch("lie", {})
        thread.join()
        self.assertEqual("completed", result["state"])
        self.assertEqual("sit -> stand -> lie", result["transition"])
        self.assertEqual(["sit", "stand", "lie"], result["transition_path"])
        self.assertEqual("lie", result["current"])
        targets = [msg.target_motion_name for msg in plugin._publisher.messages]
        self.assertEqual(["rl_mimic_sitdown_to_stance", "rl_mimic_stance_to_supine"], targets)

    def test_safe_motion_mode_lie_to_sit_chains_stand_first(self):
        plugin = self._safe_mode_plugin()
        self.state._current_motion = "passive"
        self.state._available_motions = ["rl_mimic_supine_to_stance"]

        def robot_executes():
            time.sleep(0.05)
            plugin._state._current_motion = "pd_stand"
            plugin._state._available_motions = ["rl_mimic_stance_to_sitdown"]
            time.sleep(0.05)
            plugin._state._current_motion = "passive"
            plugin._state._available_motions = ["rl_mimic_sitdown_to_stance"]

        thread = threading.Thread(target=robot_executes)
        thread.start()
        result = plugin.dispatch("sit", {})
        thread.join()
        self.assertEqual("completed", result["state"])
        self.assertEqual("lie -> stand -> sit", result["transition"])
        self.assertEqual(["lie", "stand", "sit"], result["transition_path"])
        self.assertEqual("sit", result["current"])
        targets = [msg.target_motion_name for msg in plugin._publisher.messages]
        self.assertEqual(["rl_mimic_supine_to_stance", "rl_mimic_stance_to_sitdown"], targets)

    def test_safe_motion_mode_stand_to_lie_reports_direct_path(self):
        plugin = self._safe_mode_plugin()
        self.state._current_motion = "pd_stand"
        self.state._available_motions = ["rl_mimic_stance_to_supine"]

        def robot_executes():
            time.sleep(0.05)
            plugin._state._current_motion = "passive"
            plugin._state._available_motions = ["rl_mimic_supine_to_stance"]

        thread = threading.Thread(target=robot_executes)
        thread.start()
        result = plugin.dispatch("lie", {})
        thread.join()
        self.assertEqual("completed", result["state"])
        self.assertEqual("stand -> lie", result["transition"])
        self.assertEqual(["stand", "lie"], result["transition_path"])

    def test_safe_motion_mode_rejects_missing_or_unavailable_transition(self):
        plugin = self._safe_mode_plugin()
        self.state._current_motion = "unknown"
        self.state._available_motions = []
        result = plugin.dispatch("stand", {})
        self.assertEqual("rejected", result["state"])
        self.assertIn("not safely identifiable", result["error"])

        self.state._current_motion = "pd_stand"
        self.state._available_motions = ["rl_mimic_stance_to_supine"]
        result = plugin.dispatch("sit", {})
        self.assertEqual("rejected", result["state"])
        self.assertIn("no available transition", result["error"])

    def test_safe_motion_mode_rejects_removed_modes(self):
        plugin = self._safe_mode_plugin()
        for action in ("idle", "passive"):
            with self.subTest(action=action):
                result = plugin.dispatch(action, {})
                self.assertEqual("rejected", result["state"])

    def test_dance_facade_lists_and_plays_official_dance(self):
        mode = self.device.SafeMotionModePlugin(CONFIG, "robot", self.ros, self.state)
        mode.start()
        dance = self.device.DancePlugin(mode, self.state)
        self.assertEqual("dance.mnn", dance.dispatch("list", {})["built_in"][0]["policy"])
        self.state._current_motion = "pd_stand"
        self.state._available_motions = ["dance"]
        result = dance.dispatch("play", {"name": "dance", "force": True, "wait": False})
        self.assertEqual("requested", result["state"])
        self.assertEqual("dance", mode._publisher.messages[-1].target_motion_name)

    def test_joint_plan_accepts_arbitrary_valid_joint_set(self):
        plugin = self.device.JointPlanPlugin(CONFIG, "robot", self.ros)
        plugin.start()
        result = plugin.dispatch("plan", {"joint_indices": [12, 23], "target_positions": [0.1, -0.2],
                                           "duration": 1.0})
        self.assertEqual("requested", result["state"])
        sent = plugin._publisher.messages[-1]
        self.assertEqual([12, 23], sent.joint_indices)
        self.assertEqual([0.1, -0.2], sent.target_positions)

    def test_joint_plan_rejects_urdf_limit_violations_on_every_plan_facade(self):
        plugin = self.device.JointPlanPlugin(CONFIG, "robot", self.ros, self.state)
        plugin.start()
        unsafe_calls = [
            ("plan", {"joint_indices": [16], "target_positions": [-3.0]}),
            ("plan_named", {
                "joint_names": ["J16_ELBOW_PITCH_L"],
                "target_positions": [-3.0],
            }),
            ("head_pose", {"pitch_rad": 1.0, "yaw_rad": 0.0}),
            ("arm_pose", {
                "side": "left",
                "target_positions": [0.0, 0.0, 0.0, -3.0, 0.0],
            }),
        ]
        for action, arguments in unsafe_calls:
            with self.subTest(action=action):
                with self.assertRaisesRegex(ValueError, "safe position limit"):
                    plugin.dispatch(action, arguments)

        self.state._last_joint_positions[16] = -3.0
        with self.assertRaisesRegex(ValueError, "safe position limit"):
            plugin.dispatch("hold_current", {})
        self.assertEqual([], plugin._publisher.messages)

    def test_joint_plan_validation_failure_does_not_leak_head_ownership(self):
        plugin = self.device.JointPlanPlugin(CONFIG, "robot", self.ros, self.state)
        plugin.start()
        # head joints [23, 24] 但 target_positions 只给 1 个，验证失败
        with self.assertRaises(ValueError):
            plugin.dispatch("plan", {
                "joint_indices": [23, 24],
                "target_positions": [0.0],
            })
        # 验证失败后 head 不应被占有，head_pose 应能正常执行
        result = plugin.dispatch("head_pose", {"pitch_rad": 0.1, "yaw_rad": 0.0})
        self.assertEqual("requested", result["state"])
        self.assertEqual([23, 24], plugin._publisher.messages[-1].joint_indices)

    def test_joint_plan_named_head_arm_and_hold_actions(self):
        plugin = self.device.JointPlanPlugin(CONFIG, "robot", self.ros, self.state)
        plugin.start()
        named = plugin.dispatch("plan_named", {
            "joint_names": ["J23_HEAD_PITCH", "J24_HEAD_YAW"],
            "target_positions": [0.1, -0.2], "duration": 1.0,
        })
        self.assertEqual("requested", named["state"])
        self.assertEqual([23, 24], plugin._publisher.messages[-1].joint_indices)
        # head 请求持有锁，模拟完成后释放
        req_id = plugin._publisher.messages[-1].request_id
        plugin._on_state(JointMotionPlanState(req_id, JointMotionPlanState.EXECUTING, 0.5))
        plugin._on_state(JointMotionPlanState(req_id, JointMotionPlanState.IDLE, 1.0))

        plugin.dispatch("head_pose", {"pitch_rad": 0.2, "yaw_rad": 0.3})
        self.assertEqual([23, 24], plugin._publisher.messages[-1].joint_indices)
        req_id = plugin._publisher.messages[-1].request_id
        plugin._on_state(JointMotionPlanState(req_id, JointMotionPlanState.EXECUTING, 0.5))
        plugin._on_state(JointMotionPlanState(req_id, JointMotionPlanState.IDLE, 1.0))

        plugin.dispatch("arm_pose", {"side": "left", "target_positions": [0.0] * 5})
        self.assertEqual([13, 14, 15, 16, 17], plugin._publisher.messages[-1].joint_indices)
        plugin.dispatch("hold_current", {})
        self.assertEqual(list(range(25)), plugin._publisher.messages[-1].joint_indices)

    def test_gesture_exposes_complete_official_sequences_and_custom_queue(self):
        plan = self.device.JointPlanPlugin(CONFIG, "robot", self.ros, self.state)
        plan.start()
        plan.wait_until_idle = lambda *_args, **_kwargs: {}
        plan.wait_for_request = lambda *_args, **_kwargs: {}
        gesture = self.device.GesturePlugin(plan)
        self.device._notify_acp_completion = lambda *_args, **_kwargs: None
        listed = {item["name"]: item["steps"] for item in gesture.dispatch("list", {})["gestures"]}
        self.assertEqual(8, listed["wave_hands"])
        self.assertEqual(2, listed["shake_hand"])
        result = gesture.dispatch("sequence", {
            "steps": [{"joint_indices": [23, 24], "target_positions": [0.1, -0.1], "duration": 0.05}],
            "reset_after": False,
            "force": True,
        })
        self.assertEqual("running", result["state"])
        gesture._thread.join(timeout=1.0)
        self.assertEqual("completed", gesture.dispatch("status", {})["state"])
        self.assertEqual([23, 24], plan._publisher.messages[-1].joint_indices)

    def test_gesture_declares_async_completion_and_lifecycle_actions(self):
        plan = self.device.JointPlanPlugin(CONFIG, "robot", self.ros, self.state)
        gesture = self.device.GesturePlugin(plan)
        schema = gesture.get_tool()["inputSchema"]
        self.assertEqual(["play", "sequence"], schema["x-completion"]["actions"])
        self.assertGreaterEqual(schema["x-completion"]["timeout"], 60)
        self.assertEqual(
            {"on_interrupt_motion": {"action": "stop_gesture"}},
            schema["x-hooks"],
        )
        actions = set(schema["properties"]["action"]["enum"])
        self.assertTrue({"start", "info", "stop"}.issubset(actions))
        action_params = schema["x-action-params"]
        self.assertEqual(
            ["name", "repetitions", "reset_after", "force"],
            action_params["play"]["params"],
        )
        self.assertEqual(
            ["steps", "reset_after", "force"],
            action_params["sequence"]["params"],
        )
        self.assertEqual(["reset_after"], action_params["stop"]["params"])
        self.assertEqual(["reset_after"], action_params["stop_gesture"]["params"])
        self.assertNotIn("wait", schema["properties"])
        self.assertEqual(gesture._MAX_SEQUENCE_STEPS, schema["properties"]["steps"]["maxItems"])
        rejected = gesture.dispatch("sequence", {
            "steps": [{"joint_indices": [23], "target_positions": [0.0]}],
            "wait": True,
            "force": True,
        })
        self.assertIn("wait=true is not supported", rejected["error"])
        self.assertNotIn("action_id", rejected)
        self.assertIsNone(gesture._thread)

    def test_gesture_async_acp_uses_real_planner_state_transitions(self):
        plan = self.device.JointPlanPlugin(CONFIG, "robot", self.ros, self.state)
        plan.start()
        gesture = self.device.GesturePlugin(plan)
        completions = []
        self.device._notify_acp_completion = lambda tool, action_id, status, result, timeout: completions.append(
            (action_id, status, result)
        )

        result = gesture.dispatch("sequence", {
            "steps": [{"joint_indices": [23], "target_positions": [0.1], "duration": 0.05}],
            "reset_after": False,
            "force": True,
        })
        self.assertEqual("running", result["state"])
        self.assertTrue(result["action_id"].startswith("t800_gesture_"))

        deadline = time.monotonic() + 1.0
        while not plan._publisher.messages and time.monotonic() < deadline:
            time.sleep(0.005)
        self.assertTrue(plan._publisher.messages)
        request_id = plan._publisher.messages[-1].request_id
        plan._on_state(JointMotionPlanState(request_id, JointMotionPlanState.EXECUTING, 0.5))
        plan._on_state(JointMotionPlanState(request_id, JointMotionPlanState.IDLE, 1.0))
        gesture._thread.join(timeout=1.0)

        self.assertFalse(gesture._thread.is_alive())
        self.assertEqual("completed", gesture.dispatch("status", {})["state"])
        self.assertEqual(result["action_id"], completions[0][0])
        self.assertEqual("completed", completions[0][1])
        self.assertEqual(request_id, completions[0][2]["request_id"])

    def test_gesture_reset_after_completes_successfully(self):
        plan = self.device.JointPlanPlugin(CONFIG, "robot", self.ros, self.state)
        plan.start()
        gesture = self.device.GesturePlugin(plan)
        completions = []
        self.device._notify_acp_completion = lambda tool, action_id, status, result, timeout: completions.append(
            (action_id, status, result)
        )
        result = gesture.dispatch("sequence", {
            "steps": [{"joint_indices": [23], "target_positions": [0.1], "duration": 0.05}],
            "reset_after": True,
            "force": True,
        })

        deadline = time.monotonic() + 1.0
        while not plan._publisher.messages and time.monotonic() < deadline:
            time.sleep(0.005)
        self.assertTrue(plan._publisher.messages)
        step_request_id = plan._publisher.messages[-1].request_id
        plan._on_state(JointMotionPlanState(
            step_request_id, JointMotionPlanState.EXECUTING, 0.5
        ))
        plan._on_state(JointMotionPlanState(
            step_request_id, JointMotionPlanState.IDLE, 1.0
        ))

        deadline = time.monotonic() + 1.0
        while len(plan._publisher.messages) < 2 and time.monotonic() < deadline:
            time.sleep(0.005)
        self.assertGreaterEqual(len(plan._publisher.messages), 2)
        reset_request = plan._publisher.messages[-1]
        self.assertEqual(JointMotionPlanRequest.REQUEST_RESET, reset_request.request_type)
        plan._on_state(JointMotionPlanState(
            reset_request.request_id, JointMotionPlanState.EXECUTING, 0.5
        ))
        plan._on_state(JointMotionPlanState(
            reset_request.request_id, JointMotionPlanState.IDLE, 1.0
        ))
        gesture._thread.join(timeout=1.0)

        status = gesture.dispatch("status", {})
        self.assertEqual("completed", status["state"])
        self.assertIsNone(status["error"])
        self.assertEqual(reset_request.request_id, status["request_id"])
        self.assertEqual(result["action_id"], completions[0][0])
        self.assertEqual("completed", completions[0][1])
        self.assertEqual(reset_request.request_id, completions[0][2]["request_id"])

    def test_gesture_completion_releases_head_before_acp_callback(self):
        """ACP 回调触发时 head 所有权必须已释放，否则连续动作会返回 head is busy。"""
        plan = self.device.JointPlanPlugin(CONFIG, "robot", self.ros, self.state)
        plan.start()
        gesture = self.device.GesturePlugin(plan)
        head_owner_during_callback = []

        def notify(tool, action_id, status, result, timeout):
            # 模拟 Agent Core 收到回调后立即尝试获取 head
            head_owner_during_callback.append(plan.head_status().get("owner"))

        self.device._notify_acp_completion = notify
        gesture.dispatch("sequence", {
            "steps": [{"joint_indices": [23], "target_positions": [0.1], "duration": 0.05}],
            "reset_after": True,
            "force": True,
        })

        deadline = time.monotonic() + 1.0
        while not plan._publisher.messages and time.monotonic() < deadline:
            time.sleep(0.005)
        step_request_id = plan._publisher.messages[-1].request_id
        plan._on_state(JointMotionPlanState(step_request_id, JointMotionPlanState.EXECUTING, 0.5))
        plan._on_state(JointMotionPlanState(step_request_id, JointMotionPlanState.IDLE, 1.0))

        deadline = time.monotonic() + 1.0
        while len(plan._publisher.messages) < 2 and time.monotonic() < deadline:
            time.sleep(0.005)
        reset_request = plan._publisher.messages[-1]
        plan._on_state(JointMotionPlanState(reset_request.request_id, JointMotionPlanState.EXECUTING, 0.5))
        plan._on_state(JointMotionPlanState(reset_request.request_id, JointMotionPlanState.IDLE, 1.0))
        gesture._thread.join(timeout=1.0)

        # 回调触发时 head 所有权应为 None（已释放），而非 "gesture"
        self.assertEqual(1, len(head_owner_during_callback))
        self.assertIsNone(head_owner_during_callback[0])

    def test_gesture_rejects_sequence_beyond_acp_runtime_budget(self):
        plan = self.device.JointPlanPlugin(CONFIG, "robot", self.ros, self.state)
        plan.start()
        gesture = self.device.GesturePlugin(plan)
        long_step = {
            "joint_indices": [23],
            "target_positions": [0.1],
            "duration": 120.0,
            "hold_after_sec": 30.0,
        }
        over_budget = gesture.dispatch("sequence", {
            "steps": [long_step, long_step],
            "reset_after": False,
            "force": True,
        })
        self.assertIn("exceeds ACP completion timeout", over_budget["error"])
        self.assertNotIn("action_id", over_budget)
        self.assertIsNone(gesture._thread)

        too_many = gesture.dispatch("sequence", {
            "steps": [long_step] * (gesture._MAX_SEQUENCE_STEPS + 1),
            "reset_after": False,
            "force": True,
        })
        self.assertIn("cannot contain more than", too_many["error"])
        self.assertIsNone(gesture._thread)

    def test_gesture_stop_preserves_cancelled_and_reports_acp(self):
        plan = self.device.JointPlanPlugin(CONFIG, "robot", self.ros, self.state)
        plan.start()
        entered_wait = threading.Event()
        release_wait = threading.Event()
        plan.wait_until_idle = lambda *_args, **_kwargs: {}

        def wait_for_request(*_args, **_kwargs):
            entered_wait.set()
            release_wait.wait(timeout=1.0)
            return {}

        plan.wait_for_request = wait_for_request
        gesture = self.device.GesturePlugin(plan)
        completions = []
        self.device._notify_acp_completion = lambda tool, action_id, status, result, timeout: completions.append(
            (action_id, status, result)
        )
        result = gesture.dispatch("sequence", {
            "steps": [{"joint_indices": [23], "target_positions": [0.1], "duration": 0.05}],
            "reset_after": False,
            "force": True,
        })
        self.assertTrue(entered_wait.wait(timeout=1.0))
        busy = gesture.dispatch("sequence", {
            "steps": [{"joint_indices": [23], "target_positions": [0.0]}],
            "force": True,
        })
        self.assertIn("already running", busy["error"])
        self.assertNotIn("action_id", busy)
        stop_started = time.monotonic()
        stopped = gesture.dispatch("stop_gesture", {})
        stop_elapsed = time.monotonic() - stop_started
        self.assertEqual("cancelled", stopped["state"])
        self.assertLess(stop_elapsed, 0.02)
        self.assertEqual(
            JointMotionPlanRequest.REQUEST_CANCEL,
            plan._publisher.messages[-1].request_type,
        )
        release_wait.set()
        gesture._thread.join(timeout=1.0)

        self.assertEqual("cancelled", gesture.dispatch("status", {})["state"])
        self.assertEqual(result["action_id"], completions[0][0])
        self.assertEqual("cancelled", completions[0][1])
        self.assertEqual({"state": "idle"}, gesture.dispatch("stop", {}))
        message_count = len(plan._publisher.messages)
        ignored_reset = gesture.dispatch("stop", {"reset_after": True})
        self.assertTrue(ignored_reset["reset_after_ignored"])
        self.assertEqual(message_count, len(plan._publisher.messages))

    def test_gesture_cancel_transport_failure_stays_gated_until_retry(self):
        class FlakyJointPlan:
            def __init__(self):
                self.fail_cancel = True
                self.cancel_attempts = 0
                self.entered_wait = threading.Event()
                self.release_wait = threading.Event()
                self.status = {"request_id": 41, "status": 2, "progress": 0.4}

            def current_motion(self):
                return "lower_body_balance", []

            def wait_until_idle(self, *_args, **_kwargs):
                return {}

            def wait_for_request(self, *_args, **_kwargs):
                self.entered_wait.set()
                self.release_wait.wait(timeout=1.0)
                return {}

            def acquire_head(self, _owner):
                return None

            def release_head(self, _owner):
                pass

            def _dispatch_owned(self, _owner, action, args):
                return self.dispatch(action, args)

            def dispatch(self, action, _args):
                if action in ("plan", "plan_named"):
                    return {"state": "requested", "request_id": 41}
                if action == "cancel":
                    self.cancel_attempts += 1
                    if self.fail_cancel:
                        raise RuntimeError("gesture cancel publish failed")
                    return {"state": "requested", "request_id": 41}
                if action == "status":
                    return dict(self.status)
                return {"error": f"unexpected action: {action}"}

        plan = FlakyJointPlan()
        gesture = self.device.GesturePlugin(plan)
        gesture._acp_notify = lambda *_args: None
        interrupt_group = self.device.MotionInterruptGroup()
        interrupt_group.register("gesture", gesture.halt, gesture.motion_active)
        gesture.set_interrupt_group(interrupt_group)
        gesture.dispatch("sequence", {
            "steps": [{
                "joint_indices": [23],
                "target_positions": [0.1],
                "duration": 0.05,
            }],
            "reset_after": False,
            "force": True,
        })
        self.assertTrue(plan.entered_wait.wait(timeout=1.0))

        stopped = gesture.dispatch("stop_gesture", {})
        self.assertIn("gesture cancel publish failed", str(stopped))
        plan.release_wait.set()
        gesture._thread.join(timeout=1.0)
        self.assertTrue(gesture.dispatch("status", {})["cancel_failed"])
        self.assertEqual(["gesture"], interrupt_group.blocking_outputs())

        plan.fail_cancel = False
        retried = gesture.dispatch("stop_gesture", {})
        self.assertEqual("", retried["error"])
        self.assertNotIn("error", retried["cancel_result"])
        self.assertEqual(2, plan.cancel_attempts)
        self.assertTrue(gesture.dispatch("status", {})["cancel_pending"])
        plan.status = {"request_id": 41, "status": 1, "progress": 1.0}
        deadline = time.monotonic() + 1.0
        while gesture.dispatch("status", {})["cancel_pending"] and time.monotonic() < deadline:
            time.sleep(0.01)
        self.assertFalse(gesture.dispatch("status", {})["cancel_failed"])
        self.assertFalse(gesture.dispatch("status", {})["cancel_pending"])
        self.assertEqual([], interrupt_group.blocking_outputs())

    def test_gesture_stop_returns_promptly_but_retains_head_until_worker_exit(self):
        """stop 立即返回，但 worker 退出前不能释放 head 锁。"""
        plan = self.device.JointPlanPlugin(CONFIG, "robot", self.ros, self.state)
        plan.start()
        plan.wait_until_idle = lambda *_a, **_kw: {}

        dispatch_entered = threading.Event()
        release_dispatch = threading.Event()
        real_dispatch = plan._dispatch_owned

        def tracked_dispatch(owner, action, args):
            if action == "plan":
                # worker 已通过取消检查、正卡在 _dispatch_owned 前
                dispatch_entered.set()
                release_dispatch.wait(timeout=2.0)
            return real_dispatch(owner, action, args)

        plan._dispatch_owned = tracked_dispatch

        gesture = self.device.GesturePlugin(plan)
        result = gesture.dispatch("sequence", {
            "steps": [{"joint_indices": [23], "target_positions": [0.1], "duration": 0.05}],
            "reset_after": False,
            "force": True,
        })
        self.assertTrue(dispatch_entered.wait(timeout=1.0))
        self.assertEqual("gesture", plan.head_status()["owner"])

        stop_done = threading.Event()

        def do_stop():
            gesture.dispatch("stop_gesture", {})
            stop_done.set()

        stop_thread = threading.Thread(target=do_stop)
        stop_thread.start()
        # ACP interrupt hook must return promptly, without releasing the lease.
        self.assertTrue(stop_done.wait(timeout=0.2))
        self.assertEqual("gesture", plan.head_status()["owner"])

        release_dispatch.set()
        stop_thread.join(timeout=1.0)
        gesture._thread.join(timeout=1.0)

        self.assertFalse(gesture._thread.is_alive())
        self.assertIsNone(plan.head_status()["owner"])

    def test_gesture_async_error_reports_acp(self):
        plan = self.device.JointPlanPlugin(CONFIG, "robot", self.ros, self.state)
        plan.start()
        plan.wait_until_idle = lambda *_args, **_kwargs: {}
        plan.wait_for_request = lambda *_args, **_kwargs: (_ for _ in ()).throw(
            RuntimeError("planner failed")
        )
        gesture = self.device.GesturePlugin(plan)
        completions = []
        self.device._notify_acp_completion = lambda tool, action_id, status, result, timeout: completions.append(
            (action_id, status, result)
        )
        result = gesture.dispatch("sequence", {
            "steps": [{"joint_indices": [23], "target_positions": [0.1], "duration": 0.05}],
            "reset_after": False,
            "force": True,
        })
        gesture._thread.join(timeout=1.0)

        self.assertEqual(result["action_id"], completions[0][0])
        self.assertEqual("error", completions[0][1])
        self.assertIn("planner failed", completions[0][2]["error"])

    def test_gesture_acp_notify_posts_completion_payload(self):
        received = []

        class Handler(BaseHTTPRequestHandler):
            def do_POST(self):
                length = int(self.headers.get("Content-Length", "0"))
                received.append((self.path, json.loads(self.rfile.read(length))))
                self.send_response(204)
                self.end_headers()

            def log_message(self, _format, *_args):
                pass

        server = ThreadingHTTPServer(("127.0.0.1", 0), Handler)
        thread = threading.Thread(target=server.serve_forever, daemon=True)
        thread.start()
        previous = os.environ.get("AGENT_CORE_URL")
        previous_ca = os.environ.pop("AGENT_CORE_CA_CERT", None)
        original_create_default_context = ssl.create_default_context
        contexts = []

        def create_default_context(*args, **kwargs):
            context = original_create_default_context(*args, **kwargs)
            contexts.append(context)
            return context

        ssl.create_default_context = create_default_context
        os.environ["AGENT_CORE_URL"] = f"http://127.0.0.1:{server.server_port}"
        try:
            self.device._notify_acp_completion(
                "gesture", "t800_gesture_test", "completed",
                {"gesture": "wave_hands"},
                self.device.GesturePlugin._ACP_CALLBACK_TIMEOUT_SEC,
            )
        finally:
            if previous is None:
                os.environ.pop("AGENT_CORE_URL", None)
            else:
                os.environ["AGENT_CORE_URL"] = previous
            if previous_ca is not None:
                os.environ["AGENT_CORE_CA_CERT"] = previous_ca
            ssl.create_default_context = original_create_default_context
            server.shutdown()
            server.server_close()

        self.assertEqual("/api/acp/complete", received[0][0])
        payload = received[0][1]
        self.assertEqual("t800_gesture_test", payload["action_id"])
        self.assertEqual("completed", payload["status"])
        self.assertEqual("gesture", payload["tool"])
        self.assertEqual("wave_hands", payload["result"]["gesture"])
        # HTTP loopback does not use TLS, but the shared transport still builds
        # a secure default context rather than weakening verification globally.
        self.assertTrue(contexts[0].check_hostname)
        self.assertEqual(ssl.CERT_REQUIRED, contexts[0].verify_mode)

    def test_motion_recorder_acp_notify_verifies_tls_with_configured_ca(self):
        import urllib.request as urllib_request

        previous_url = os.environ.get("AGENT_CORE_URL")
        previous_ca = os.environ.get("AGENT_CORE_CA_CERT")
        original_create_default_context = ssl.create_default_context
        original_urlopen = urllib_request.urlopen
        contexts = []
        cafiles = []
        requests = []

        def create_default_context(*args, **kwargs):
            cafiles.append(kwargs.get("cafile"))
            context = original_create_default_context()
            contexts.append(context)
            return context

        def urlopen(request, *, timeout, context):
            requests.append((request.full_url, timeout, context))
            return types.SimpleNamespace(close=lambda: None)

        ssl.create_default_context = create_default_context
        urllib_request.urlopen = urlopen
        os.environ["AGENT_CORE_URL"] = "https://phanthy-motus:15678"
        os.environ["AGENT_CORE_CA_CERT"] = "/opt/phanthy-motus/data/certs/cert.pem"
        try:
            self.device._t800_acp_notify(
                "t800_motion_test", "completed", {"frames": 10}, "motion_recorder"
            )
        finally:
            if previous_url is None:
                os.environ.pop("AGENT_CORE_URL", None)
            else:
                os.environ["AGENT_CORE_URL"] = previous_url
            if previous_ca is None:
                os.environ.pop("AGENT_CORE_CA_CERT", None)
            else:
                os.environ["AGENT_CORE_CA_CERT"] = previous_ca
            ssl.create_default_context = original_create_default_context
            urllib_request.urlopen = original_urlopen

        self.assertEqual(
            ["/opt/phanthy-motus/data/certs/cert.pem"],
            cafiles,
        )
        self.assertTrue(contexts[0].check_hostname)
        self.assertEqual(ssl.CERT_REQUIRED, contexts[0].verify_mode)
        self.assertEqual("https://phanthy-motus:15678/api/acp/complete", requests[0][0])

    def test_acp_preflight_exposes_missing_ca_certificate(self):
        previous_url = os.environ.get("AGENT_CORE_URL")
        previous_ca = os.environ.pop("AGENT_CORE_CA_CERT", None)
        os.environ["AGENT_CORE_URL"] = "https://phanthy-motus:15678"
        try:
            status = self.device._t800_acp_preflight()
            self.assertEqual("error", status["state"])
            self.assertFalse(status["configured"])
            self.assertIn("AGENT_CORE_CA_CERT", status["last_error"])
        finally:
            if previous_url is None:
                os.environ.pop("AGENT_CORE_URL", None)
            else:
                os.environ["AGENT_CORE_URL"] = previous_url
            if previous_ca is not None:
                os.environ["AGENT_CORE_CA_CERT"] = previous_ca

    def test_agent_core_transport_requires_explicit_url(self):
        previous_url = os.environ.pop("AGENT_CORE_URL", None)
        try:
            with self.assertRaisesRegex(ValueError, "AGENT_CORE_URL is required"):
                self.device._t800_agent_core_transport("/api/mcp")
        finally:
            if previous_url is not None:
                os.environ["AGENT_CORE_URL"] = previous_url

    def test_acp_callback_failure_is_visible_and_success_recovers(self):
        import urllib.request as urllib_request

        previous_url = os.environ.get("AGENT_CORE_URL")
        previous_ca = os.environ.pop("AGENT_CORE_CA_CERT", None)
        original_urlopen = urllib_request.urlopen
        os.environ["AGENT_CORE_URL"] = "http://127.0.0.1:15678"
        attempts = 0

        def urlopen(*_args, **_kwargs):
            nonlocal attempts
            attempts += 1
            if attempts == 1:
                raise OSError("agent core unavailable")
            return types.SimpleNamespace(close=lambda: None)

        urllib_request.urlopen = urlopen
        try:
            self.device._t800_acp_preflight()
            self.assertFalse(self.device._t800_acp_notify(
                "failed_action", "completed", {}, "motion_recorder"
            ))
            failed = self.device._t800_acp_status()
            self.assertEqual("error", failed["state"])
            self.assertTrue(failed["configured"])
            self.assertIn("agent core unavailable", failed["last_error"])

            self.assertTrue(self.device._t800_acp_notify(
                "recovered_action", "completed", {}, "motion_recorder"
            ))
            recovered = self.device._t800_acp_status()
            self.assertEqual("ready", recovered["state"])
            self.assertIsNone(recovered["last_error"])
            self.assertIsNotNone(recovered["last_success_at"])
        finally:
            urllib_request.urlopen = original_urlopen
            if previous_url is None:
                os.environ.pop("AGENT_CORE_URL", None)
            else:
                os.environ["AGENT_CORE_URL"] = previous_url
            if previous_ca is not None:
                os.environ["AGENT_CORE_CA_CERT"] = previous_ca

    def test_gesture_uses_validated_real_device_trajectories(self):
        plan = self.device.JointPlanPlugin(CONFIG, "robot", self.ros, self.state)
        plan.start()
        waits = []
        plan.wait_until_idle = lambda *_args, **kwargs: waits.append(("idle", kwargs)) or {}
        plan.wait_for_request = lambda request_id, *_args: waits.append(("request", request_id)) or {}
        gesture = self.device.GesturePlugin(plan)
        self.device._notify_acp_completion = lambda *_args, **_kwargs: None

        wave = gesture._prepare_steps(gesture._official_steps("wave_hands"))
        self.assertEqual("return_to_neutral", wave[-1]["name"])
        self.assertEqual(gesture._NEUTRAL, wave[-1]["target_positions"])
        self.assertTrue(all(not step["stiffness"] for step in wave))

        handshake = gesture._prepare_steps(gesture._official_steps("shake_hand"))
        self.assertEqual(2.0, handshake[0]["hold_after_sec"])
        self.assertEqual(gesture._HAND_WITHDRAWN, handshake[-1]["target_positions"])

        result = gesture.dispatch("play", {
            "name": "wave_hands", "reset_after": False, "force": True,
        })
        self.assertEqual("running", result["state"])
        gesture._thread.join(timeout=1.0)
        self.assertEqual("completed", gesture.dispatch("status", {})["state"])
        self.assertEqual(8, len([item for item in waits if item[0] == "request"]))
        self.assertEqual(gesture._NEUTRAL, plan._publisher.messages[-1].target_positions)

    def test_gesture_rejects_unsafe_state_repetition_and_joint_target(self):
        plan = self.device.JointPlanPlugin(CONFIG, "robot", self.ros, self.state)
        plan.start()
        gesture = self.device.GesturePlugin(plan)
        self.assertIn(
            "lower_body_balance",
            gesture.dispatch("play", {"name": "wave_hands"})["error"],
        )
        self.assertIn(
            "thermal safety",
            gesture.dispatch("play", {
                "name": "wave_hands", "repetitions": 2, "force": True,
            })["error"],
        )
        result = gesture.dispatch("sequence", {
            "steps": [{"joint_indices": [16], "target_positions": [-2.28]}],
            "force": True,
        })
        self.assertIn("safe position limit", result["error"])

    def test_joint_plan_waits_for_exact_executing_then_idle_request(self):
        plan = self.device.JointPlanPlugin(CONFIG, "robot", self.ros, self.state)
        plan.start()
        plan._on_state(JointMotionPlanState(7, JointMotionPlanState.EXECUTING, 0.5))
        plan._on_state(JointMotionPlanState(7, JointMotionPlanState.IDLE, 1.0))
        state = plan.wait_for_request(7, 0.1, threading.Event())
        self.assertEqual(7, state["request_id"])
        self.assertEqual(JointMotionPlanState.IDLE, state["status"])

    def test_joint_plan_accepts_exact_completed_idle_when_executing_frame_is_missing(self):
        plan = self.device.JointPlanPlugin(CONFIG, "robot", self.ros, self.state)
        plan.start()
        requested = plan.dispatch("reset", {})

        # Real T800 reset feedback can omit/drop the transient EXECUTING frame
        # and finish just below 1.0 due to floating-point convergence.
        plan._on_state(JointMotionPlanState(
            requested["request_id"], JointMotionPlanState.IDLE, 0.999838584
        ))

        state = plan.wait_for_request(
            requested["request_id"], 0.02, threading.Event()
        )
        self.assertEqual(requested["request_id"], state["request_id"])
        self.assertEqual(JointMotionPlanState.IDLE, state["status"])
        self.assertIsNone(plan.head_status()["owner"])

    def test_joint_plan_does_not_accept_initial_zero_progress_idle(self):
        plan = self.device.JointPlanPlugin(CONFIG, "robot", self.ros, self.state)
        plan.start()
        plan._on_state(JointMotionPlanState(
            26, JointMotionPlanState.IDLE, 0.0
        ))

        with self.assertRaises(TimeoutError):
            plan.wait_for_request(26, 0.01, threading.Event())

    def test_joint_plan_retains_quiescence_evidence_after_partial_cancel_idle(self):
        plan = self.device.JointPlanPlugin(CONFIG, "robot", self.ros, self.state)
        plan.start()
        requested = plan.dispatch("reset", {})
        request_id = requested["request_id"]
        plan._on_state(JointMotionPlanState(
            request_id, JointMotionPlanState.EXECUTING, 0.5
        ))
        cancelled_idle = JointMotionPlanState(
            request_id, JointMotionPlanState.IDLE, 0.5
        )
        plan._on_state(cancelled_idle)
        status = plan.dispatch("status", {})

        self.assertNotIn(request_id, plan._executing_requests)
        self.assertTrue(plan.request_is_quiescent(request_id, status))

    def test_motion_recorder_play_starts_after_completed_idle_without_executing_frame(self):
        with tempfile.TemporaryDirectory() as recordings_dir:
            config = {
                **CONFIG,
                "plugins": {
                    "motion_recorder": {"recordings_dir": recordings_dir}
                },
            }
            motion_state = types.SimpleNamespace(
                current_motion=lambda: ("lower_body_balance", [])
            )
            plan = self.device.JointPlanPlugin(
                config, "robot", self.ros, motion_state
            )
            plan.start()
            recorder = self.device.MotionRecorderPlugin(
                config, "robot", self.ros
            )
            recorder.start()
            recorder.set_joint_plan(plan)
            recorder.set_reset_controls(motion_state, object())
            recorder._latest_joint_positions = [0.0] * 25
            completions = []
            recorder._acp_notify = lambda *args: completions.append(args)
            recording = {
                "metadata": {"label": "final_idle_feedback"},
                "frames": [
                    {"timestamp": 0, "positions": [0.0] * 25},
                    {"timestamp": 50, "positions": [0.0] * 25},
                ],
            }
            (Path(recordings_dir) / "final_idle_feedback.json").write_text(
                json.dumps(recording), encoding="utf-8"
            )

            started = recorder.dispatch(
                "play", {"name": "final_idle_feedback"}
            )
            deadline = time.monotonic() + 1.0
            while not plan._publisher.messages and time.monotonic() < deadline:
                time.sleep(0.005)
            self.assertTrue(plan._publisher.messages)
            request_id = plan._publisher.messages[-1].request_id
            plan._on_state(JointMotionPlanState(
                request_id, JointMotionPlanState.IDLE, 0.999838584
            ))
            recorder._prepare_thread.join(timeout=1.0)
            recorder._playback_thread.join(timeout=2.0)

            self.assertEqual("preparing", started["state"])
            self.assertTrue(any(
                message.weight == 1.0
                for message in recorder._override_publisher.messages
            ))
            self.assertEqual(started["action_id"], completions[0][0])
            self.assertEqual("completed", completions[0][1])
            recorder.stop()

    def test_joint_override_force_path_and_release(self):
        plugin = self.device.JointOverridePlugin(CONFIG, "robot", self.ros, self.state)
        plugin.start()
        plugin.dispatch("command", {"joint_indices": [14], "position": [0.3], "duration": -1, "force": True})
        time.sleep(0.03)
        plugin.dispatch("release", {})
        self.assertEqual(0.0, plugin._publisher.messages[-1].weight)

    def test_joint_bridge_force_path_and_damping_stop(self):
        plugin = self.device.JointBridgePlugin(CONFIG, "robot", self.ros, self.state)
        plugin.start()
        plugin.dispatch("command", {"position": [0.0] * 25, "duration": -1, "force": True})
        time.sleep(0.02)
        plugin.dispatch("stop_command", {})
        self.assertEqual([1.0] * 25, plugin._publisher.messages[-1].damping)

    def test_led_tts_and_motor_service_paths(self):
        led = self.device.LedPlugin(CONFIG, "robot", self.ros)
        led.start()
        self.assertEqual("set", led.dispatch("led", {"mode": "breathe_red"})["state"])
        self.assertEqual(9, led._publisher.messages[-1].color)

        tts = self.device.TtsPlugin(CONFIG, "robot", self.ros)
        tts.start()
        self.assertEqual("published", tts.dispatch("tts", {"text": "你好", "rate": 150})["state"])
        self.assertEqual("你好", tts._publisher.messages[-1].text)

        motor = self.device.MotorPowerPlugin(CONFIG, "robot", self.ros)
        motor.start()
        result = motor.dispatch("disable", {})
        self.assertTrue(result["success"])
        self.assertFalse(result["enabled"])

        motor._client = types.SimpleNamespace(service_is_ready=lambda: False)
        unavailable = motor.dispatch("start", {})
        self.assertEqual("error", unavailable["state"])

    def test_mic_uses_pulseaudio_capture_and_publishes_pcm_chunks(self):
        plugin = self.device.MicPlugin(CONFIG, "robot", self.ros)

        class FakeStdout:
            def __init__(self):
                self.reads = [b"\x01\x00" * 512, b""]

            def read(self, _size):
                return self.reads.pop(0) if self.reads else b""

        class FakeProcess:
            def __init__(self):
                self.stdout = FakeStdout()
                self.returncode = None

            def poll(self):
                return self.returncode

            def terminate(self):
                self.returncode = 0

            def wait(self, timeout=None):
                return self.returncode

            def kill(self):
                self.returncode = -9

        process = FakeProcess()
        plugin._check_pulse = lambda: None
        plugin._spawn_capture = lambda: process
        self.assertEqual("running", plugin.dispatch("start", {})["state"])
        deadline = time.monotonic() + 1
        while not plugin._publisher.messages and time.monotonic() < deadline:
            time.sleep(0.01)
        self.assertEqual("audio/pcm-16k", plugin._publisher.messages[0].format)
        self.assertEqual(1024, len(plugin._publisher.messages[0].data))
        health = plugin.health_sources()["microphone"]
        self.assertEqual("running", health["state"])
        self.assertFalse(health["stale"])
        self.assertEqual(1, health["chunks_published"])
        self.assertEqual("idle", plugin.dispatch("stop", {})["state"])
        stopped_health = plugin.health_sources()["microphone"]
        self.assertEqual("idle", stopped_health["state"])
        self.assertTrue(stopped_health["stale"])

    def test_speaker_is_a_canvas_pcm_sink_per_official_audio_interface(self):
        plugin = self.device.SpeakerPlugin(CONFIG, "robot", self.ros)
        tool = plugin.get_tool()
        self.assertEqual([{"format": "audio/pcm-16k"}], tool["topic_in"])
        self.assertEqual(
            ["start", "stop", "info", "get_volume", "set_volume"],
            tool["inputSchema"]["properties"]["action"]["enum"],
        )
        self.assertIn("set_volume", tool["inputSchema"]["x-action-params"])
        missing = plugin.dispatch("start", {})
        self.assertEqual("error", missing["state"])
        self.assertEqual("Missing input_topic", missing["error"])

        class FakeStdin:
            def __init__(self):
                self.writes = []

            def write(self, data):
                self.writes.append(data)

            def flush(self):
                pass

            def close(self):
                pass

        class FakeProcess:
            def __init__(self):
                self.stdin = FakeStdin()
                self.returncode = None

            def poll(self):
                return self.returncode

            def terminate(self):
                self.returncode = 0

            def wait(self, timeout=None):
                return self.returncode

            def kill(self):
                self.returncode = -9

        process = FakeProcess()
        commands = []
        plugin._check_pulse = lambda: None
        plugin._run_command = lambda command: commands.append(command) or ""
        plugin._spawn_player = lambda: process
        plugin._clock = lambda: 0.0
        plugin._startup_wait = lambda _event, _seconds: False
        plugin._acp_notify = lambda *_args: None
        started = plugin.dispatch("start", {"input_topic": "/perception/tts"})
        self.assertEqual("starting", started["state"])
        plugin._startup_thread.join(timeout=1.0)
        self.assertEqual("ready", plugin.dispatch("info", {})["state"])
        self.assertEqual("/perception/tts", started["topic_in"][0]["topic"])
        # 启动时按官方接口解除静音
        self.assertIn(["pactl", "set-sink-mute", "@DEFAULT_SINK@", "0"], commands)
        process.stdin.writes.clear()

        # 画布 PCM 块经 aplay stdin 流式播放；EOF magic 不入流
        plugin._on_chunk(types.SimpleNamespace(format="audio/pcm-16k", data=[1, 2, 3, 4]))
        plugin._on_chunk(types.SimpleNamespace(format="audio/pcm-16k",
                                               data=list(plugin._EOF_MAGIC)))
        deadline = time.monotonic() + 1
        while not process.stdin.writes and time.monotonic() < deadline:
            time.sleep(0.01)
        self.assertEqual([b"\x01\x02\x03\x04"], process.stdin.writes)
        self.assertEqual("playing", plugin.dispatch("info", {})["state"])
        time.sleep(0.35)
        self.assertEqual("ready", plugin.dispatch("info", {})["state"])
        self.assertEqual("idle", plugin.dispatch("stop", {})["state"])
        self.assertEqual([], plugin._node.subscriptions)

    def test_speaker_discards_callbacks_from_previous_session(self):
        # review 反馈:stop() 后残留的 ROS 回调若在新会话播放器就绪后执行,
        # 会把旧 topic 的 PCM 入队泄漏到新连接——回调须绑定会话。
        plugin = self.device.SpeakerPlugin(CONFIG, "robot", self.ros)
        plugin.start()
        old_session = plugin._session
        # 旧会话回调(模拟 stop 后仍被派发)必须被丢弃
        plugin._on_chunk(types.SimpleNamespace(format="audio/pcm-16k",
                                               data=[1, 2, 3, 4]), session=old_session)
        self.assertEqual(0, plugin._queue.qsize())
        # 未绑定会话且未运行的回调也丢弃
        plugin._running = False
        plugin._on_chunk(types.SimpleNamespace(format="audio/pcm-16k", data=[1, 2, 3, 4]))
        self.assertEqual(0, plugin._queue.qsize())
        # 当前会话回调正常入队
        plugin._running = True
        plugin._on_chunk(types.SimpleNamespace(format="audio/pcm-16k",
                                               data=[1, 2, 3, 4]), session=plugin._session)
        self.assertEqual(1, plugin._queue.qsize())

    def test_speaker_sliding_window_drops_oldest_on_overflow(self):
        # 持续实时流(remote_mic)发布速率高于播放速率时,队列满应丢最旧块
        # 而非新块,保证播放跟随最新输入(否则永远滞后 6 秒+)。
        plugin = self.device.SpeakerPlugin(CONFIG, "robot", self.ros)
        plugin.start()
        plugin._running = True
        # 队列 maxsize=50,塞 55 块,验证尾部(最新)数据保留、头部(最旧)被丢
        for i in range(55):
            plugin._on_chunk(types.SimpleNamespace(
                format="audio/pcm-16k", data=list(bytes([i & 0xFF]) * 1024)))
        qsize = plugin._queue.qsize()
        self.assertEqual(50, qsize)
        self.assertEqual(plugin._dropped, 5)
        head = bytes(plugin._queue.queue[0])[0]
        self.assertEqual(5, head)  # 0-4 被丢,队首是最新保留块中最旧的
        tail = bytes(plugin._queue.queue[-1])[0]
        self.assertEqual(54, tail)  # 最新的 54 在队尾

    def test_speaker_volume_uses_official_pactl_interface(self):
        plugin = self.device.SpeakerPlugin(CONFIG, "robot", self.ros)
        commands = []
        plugin._run_command = lambda command: commands.append(command) or "Volume: front-left: 32768 /  50% / -18.06 dB"
        result = plugin.dispatch("get_volume", {})
        self.assertEqual(50, result["volume"])
        self.assertEqual(["pactl", "get-sink-volume", "@DEFAULT_SINK@"], commands[-1])
        result = plugin.dispatch("set_volume", {"volume": 80})
        self.assertEqual(80, result["volume"])
        self.assertEqual(["pactl", "set-sink-volume", "@DEFAULT_SINK@", "80%"], commands[-1])
        # 越界值收敛到 0-100；解析失败走 error 路径
        self.assertEqual(100, plugin.dispatch("set_volume", {"volume": 999})["volume"])
        plugin._run_command = lambda command: "unparseable"
        self.assertIn("error", plugin.dispatch("get_volume", {}))

    def test_speaker_aplay_command_flags_for_low_latency(self):
        # 真机延迟根因:aplay 默认 500ms 读前缓冲 + ALSA dmix ~341ms 缓冲。
        # aplay 需带 --buffer-time/--period-time;默认设备经 /etc/asound.conf
        # 路由到 PulseAudio(pactl 音量才能作用于播放输出)。
        plugin = self.device.SpeakerPlugin(CONFIG, "robot", self.ros)
        calls = []

        class FakeProc:
            def __init__(self):
                self.stdin = types.SimpleNamespace(
                    write=lambda data: None, flush=lambda: None, close=lambda: None)
                self.returncode = None

            def poll(self):
                return self.returncode

            def terminate(self):
                self.returncode = 0

            def wait(self, timeout=None):
                return self.returncode

            def kill(self):
                self.returncode = -9

        def fake_popen(argv, **kwargs):
            calls.append(argv)
            return FakeProc()

        original = self.device.subprocess.Popen
        self.device.subprocess.Popen = fake_popen
        try:
            plugin._check_pulse = lambda: None
            plugin._run_command = lambda command: ""
            plugin._startup_wait = lambda _event, _seconds: False
            plugin._acp_notify = lambda *_args: None
            result = plugin.dispatch("start", {"input_topic": "/test/pcm"})
            plugin._startup_thread.join(timeout=1.0)
        finally:
            self.device.subprocess.Popen = original
        self.assertEqual("starting", result["state"])
        self.assertEqual(
            ["aplay", "-q", "-t", "raw", "-f", "S16_LE", "-r", "16000", "-c", "1",
             "--buffer-time=100000", "--period-time=20000", "-"],
            calls[-1],
        )

    def test_speaker_startup_asset_is_packaged_like_g1_without_external_fetch(self):
        dockerfile = (ROOT / "Dockerfile").read_text()
        startup_beep = ROOT / "resource" / "startup_beep.pcm"
        g1_startup_beep = (
            ROOT.parents[1]
            / "unitree"
            / "g1"
            / "resource"
            / "startup_beep.pcm"
        )
        self.assertTrue(startup_beep.is_file())
        self.assertEqual(256000, startup_beep.stat().st_size)
        self.assertLess(startup_beep.stat().st_size, 500 * 1024)
        self.assertEqual(
            g1_startup_beep.read_bytes(),
            startup_beep.read_bytes(),
        )
        self.assertEqual(
            "e634d402feeead175e7a669a77fa8d6aa5770e162fbd3c867503d4897dc2f166",
            hashlib.sha256(startup_beep.read_bytes()).hexdigest(),
        )
        self.assertIn("COPY resource/ /work/resource/", dockerfile)
        self.assertIn(
            "e634d402feeead175e7a669a77fa8d6aa5770e162fbd3c867503d4897dc2f166  "
            "/work/resource/startup_beep.pcm",
            dockerfile,
        )
        self.assertIn("sha256sum -c -", dockerfile)
        self.assertNotIn("STARTUP_BEEP_URL", dockerfile)
        self.assertNotIn("raw.githubusercontent.com", dockerfile)

    def test_speaker_aplay_exit_sets_error(self):
        plugin = self.device.SpeakerPlugin(CONFIG, "robot", self.ros)

        class DeadProcess:
            def __init__(self):
                self.stdin = None
                self.returncode = 1

            def poll(self):
                return self.returncode

            def terminate(self):
                pass

            def wait(self, timeout=None):
                return self.returncode

            def kill(self):
                pass

        plugin._check_pulse = lambda: None
        plugin._run_command = lambda command: ""
        plugin._spawn_player = lambda: DeadProcess()
        started = plugin.dispatch("start", {"input_topic": "/perception/tts"})
        self.assertEqual("error", started["state"])
        self.assertIn("aplay exited", started["message"])

    def test_speaker_stop_is_idempotent_when_player_already_exited(self):
        plugin = self.device.SpeakerPlugin(CONFIG, "robot", self.ros)

        class ClosedStdin:
            def close(self):
                raise BrokenPipeError("aplay pipe is already closed")

        class ReapedProcess:
            def __init__(self):
                self.stdin = ClosedStdin()
                self.kill_calls = 0

            def poll(self):
                return 0

            def kill(self):
                self.kill_calls += 1
                raise ProcessLookupError("aplay is already reaped")

        process = ReapedProcess()
        plugin._process = process
        plugin._running = True
        self.assertEqual("idle", plugin.dispatch("stop", {})["state"])
        self.assertEqual(0, process.kill_calls)
        self.assertEqual("idle", plugin.dispatch("stop", {})["state"])

    def test_speaker_start_completes_full_g1_beep_before_live_subscription(self):
        plugin = self.device.SpeakerPlugin(CONFIG, "robot", self.ros)

        class FakeStdin:
            def __init__(self):
                self.writes = []

            def write(self, data):
                self.writes.append(data)

            def flush(self):
                pass

            def close(self):
                pass

        class FakeProcess:
            def __init__(self):
                self.stdin = FakeStdin()
                self.returncode = None

            def poll(self):
                return self.returncode

            def terminate(self):
                self.returncode = 0

            def wait(self, timeout=None):
                return self.returncode

            def kill(self):
                self.returncode = -9

        process = FakeProcess()
        subscription_offsets = []
        completions = []
        paced_seconds = []
        plugin._check_pulse = lambda: None
        plugin._run_command = lambda command: ""
        plugin._spawn_player = lambda: process
        plugin._clock = lambda: 0.0
        plugin._startup_wait = (
            lambda _event, seconds: paced_seconds.append(seconds) or False
        )
        plugin._acp_notify = lambda *args: completions.append(args)
        real_create_subscription = plugin._node.create_subscription

        def create_subscription(*args, **kwargs):
            subscription_offsets.append(
                sum(len(chunk) for chunk in process.stdin.writes)
            )
            return real_create_subscription(*args, **kwargs)

        plugin._node.create_subscription = create_subscription
        started = plugin.dispatch("start", {"input_topic": "/perception/tts"})
        self.assertEqual("starting", started["state"])
        self.assertTrue(started["action_id"].startswith("t800_speaker_start_"))
        plugin._startup_thread.join(timeout=1.0)

        expected_bytes = (ROOT / "resource" / "startup_beep.pcm").read_bytes()
        self.assertEqual(256000, len(expected_bytes))
        self.assertEqual(8.0, len(expected_bytes) / 32000.0)
        self.assertAlmostEqual(8.0, sum(paced_seconds), places=6)
        self.assertEqual(expected_bytes, b"".join(process.stdin.writes))
        self.assertEqual([len(expected_bytes)], subscription_offsets)
        self.assertEqual("ready", plugin.dispatch("info", {})["state"])
        self.assertEqual(started["action_id"], completions[0][0])
        self.assertEqual("completed", completions[0][1])
        plugin.stop()

    def test_speaker_pacing_deducts_pipe_write_backpressure(self):
        plugin = self.device.SpeakerPlugin(CONFIG, "robot", self.ros)
        now = [0.0]
        waits = []
        plugin._clock = lambda: now[0]
        plugin._startup_wait = (
            lambda _event, seconds: waits.append(seconds) or False
        )

        class Stdin:
            def write(self, _data):
                now[0] += 0.05

            def flush(self):
                pass

        process = types.SimpleNamespace(
            stdin=Stdin(), poll=lambda: None
        )
        plugin._play_full_startup_sound(
            plugin._session, process, threading.Event()
        )

        block_count = math.ceil(256000 / 9600)
        self.assertAlmostEqual(
            8.0,
            sum(waits) + block_count * 0.05,
            places=6,
        )

    def test_speaker_old_player_cannot_consume_restarted_session_audio(self):
        # review 反馈:旧播放线程可能已阻塞在 queue.get() 中；stop() 的 join
        # 超时后若新会话复用同一队列，旧线程会取走并丢弃新会话首块音频。
        real_queue = self.device.queue.Queue
        real_thread = self.device.threading.Thread

        class BlockingGetQueue(real_queue):
            def __init__(self):
                super().__init__(maxsize=50)
                self.get_started = threading.Event()
                self.release_get = threading.Event()

            def get(self, block=True, timeout=None):
                self.get_started.set()
                self.release_get.wait(timeout=2)
                return super().get(block=block, timeout=timeout)

        blocking_queue = BlockingGetQueue()
        live_queue_count = 0

        def queue_factory(maxsize=0):
            nonlocal live_queue_count
            if maxsize == 50:
                live_queue_count += 1
                # 当前实现只在 __init__ 创建一次；per-session 实现会在首个
                # start 再创建一次。两种情况下旧会话都使用这个受控队列。
                if live_queue_count <= 2:
                    return blocking_queue
            return real_queue(maxsize=maxsize)

        speaker_thread_count = 0
        deferred_player = []

        def thread_factory(*args, **kwargs):
            nonlocal speaker_thread_count
            if kwargs.get("name") == "t800-speaker":
                speaker_thread_count += 1
                if speaker_thread_count == 2:
                    thread = DeferredThread(kwargs["target"], kwargs.get("args", ()))
                    deferred_player.append(thread)
                    return thread
            return real_thread(*args, **kwargs)

        self.device.queue.Queue = queue_factory
        self.device.threading.Thread = thread_factory
        plugin = None
        old_player = None
        new_player_runner = None
        try:
            plugin = self.device.SpeakerPlugin(CONFIG, "robot", self.ros)
            processes = []
            plugin._check_pulse = lambda: None
            plugin._run_command = lambda command: ""
            plugin._startup_wait = lambda _event, _seconds: False
            plugin._acp_notify = lambda *_args: None

            def spawn_player():
                process = FakeAudioProcess()
                processes.append(process)
                return process

            plugin._spawn_player = spawn_player
            first = plugin.dispatch(
                "start", {"input_topic": "/perception/tts/old"}
            )
            self.assertEqual("starting", first["state"])
            plugin._startup_thread.join(timeout=1.0)
            processes[-1].stdin.writes.clear()
            old_player = plugin._thread
            self.assertTrue(blocking_queue.get_started.wait(timeout=1))

            self.assertEqual("idle", plugin.dispatch("stop", {})["state"])
            second = plugin.dispatch(
                "start", {"input_topic": "/perception/tts/new"}
            )
            self.assertEqual("starting", second["state"])
            plugin._startup_thread.join(timeout=1.0)
            processes[-1].stdin.writes.clear()
            self.assertEqual(1, len(deferred_player))

            live_pcm = b"\x11\x22\x33\x44"
            plugin._subscription.callback(types.SimpleNamespace(
                format="audio/pcm-16k", data=list(live_pcm)))
            blocking_queue.release_get.set()
            old_player.join(timeout=1)

            deferred = deferred_player[0]
            new_player_runner = real_thread(target=deferred.target, args=deferred.args)
            new_player_runner.start()
            deadline = time.monotonic() + 0.3
            while not processes[-1].stdin.writes and time.monotonic() < deadline:
                time.sleep(0.01)
            self.assertEqual([live_pcm], processes[-1].stdin.writes)
        finally:
            blocking_queue.release_get.set()
            if plugin is not None:
                plugin.stop()
            if old_player is not None:
                old_player.join(timeout=1)
            if new_player_runner is not None:
                new_player_runner.join(timeout=1)
            self.device.queue.Queue = real_queue
            self.device.threading.Thread = real_thread

    def test_native_node_control_and_composed_safety(self):
        native = self.device.NativeNodeControlPlugin(CONFIG, "robot", self.ros)
        native.start()
        result = native.dispatch("start_node", {"node_name": "hardware_interface_node"})
        self.assertEqual("requested", result["state"])
        self.assertTrue(native._publisher.messages[-1].command)
        self.assertEqual("hardware_interface_node", native._publisher.messages[-1].node_name)

        class ActiveControl:
            def __init__(self):
                self.stopped = False

            def stop(self):
                self.stopped = True

        active_controls = [ActiveControl(), ActiveControl()]
        safety = self.device.SafetyControlPlugin(CONFIG, "robot", self.ros, self.state)
        safety.set_controls(active_controls)
        safety.start()
        result = safety.dispatch("emergency_passive", {})
        self.assertEqual("passive", result["target_motion"])
        self.assertEqual([0.0, 0.0], safety._body_pub.messages[-1].linear_velocity)
        self.assertEqual(0.0, safety._override_pub.messages[-1].weight)
        self.assertEqual([1.0] * 25, safety._joint_pub.messages[-1].damping)
        self.assertTrue(all(control.stopped for control in active_controls))

    def test_safety_prefers_non_destructive_halt_over_lifecycle_stop(self):
        class ActiveControl:
            def __init__(self):
                self.halted = False
                self.stopped = False

            def halt(self):
                self.halted = True

            def stop(self):
                self.stopped = True

        control = ActiveControl()
        safety = self.device.SafetyControlPlugin(CONFIG, "robot", self.ros, self.state)
        safety.set_controls([control])
        safety.start()

        safety.dispatch("emergency_passive", {})

        self.assertTrue(control.halted)
        self.assertFalse(control.stopped)

    def test_vision_pointcloud_passthrough_binary_header(self):
        import struct

        plugin = self.device.VisionPlugin(CONFIG, "robot", self.ros)
        plugin.start()
        data = bytes(range(64))  # 4 点 × 16 字节 point_step
        plugin._on_cloud_slam(types.SimpleNamespace(point_step=16, data=data))
        out = plugin._cloud_pub.messages[-1]
        self.assertEqual(struct.pack("<II", 16, 4), bytes(out.data[:8]))
        self.assertEqual(bytes(range(64)), bytes(out.data[8:]))
        self.assertEqual(1, plugin._frames["pointcloud"])
        health = plugin.health_sources()["odin2_pointcloud"]
        self.assertEqual("running", health["state"])
        self.assertFalse(health["stale"])

    def test_vision_defaults_to_slam_source(self):
        plugin = self.device.VisionPlugin(CONFIG, "robot", self.ros)
        self.assertEqual("slam", plugin._source)
        plugin.start()
        slam = types.SimpleNamespace(point_step=16, data=bytes(range(64)))
        plugin._on_cloud_slam(slam)
        self.assertEqual(1, plugin._frames["pointcloud"])
        # raw 在默认 slam 源下被忽略
        plugin._on_cloud_raw(types.SimpleNamespace(point_step=16, data=bytes(range(64))))
        self.assertEqual(1, plugin._frames["pointcloud"])
        health = plugin.health_sources()["odin2_pointcloud"]
        self.assertEqual("running", health["state"])
        self.assertFalse(health["stale"])
        self.assertEqual("SLAM", health["label"].split()[1])

    def test_vision_select_source_switches_cloud(self):
        plugin = self.device.VisionPlugin(CONFIG, "robot", self.ros)
        plugin.start()
        plugin.dispatch("select_source", {"source": "slam"})
        self.assertEqual("slam", plugin._source)
        data = bytes(32)
        plugin._on_cloud_raw(types.SimpleNamespace(point_step=16, data=data))  # raw 被忽略
        self.assertEqual(0, len(plugin._cloud_pub.messages))
        plugin._on_cloud_slam(types.SimpleNamespace(point_step=16, data=data))
        self.assertEqual(1, len(plugin._cloud_pub.messages))
        info = plugin.dispatch("info", {})
        self.assertEqual("slam", info["source"])
        self.assertEqual(4, len(info["topic_out"]))
        self.assertEqual("sensor/pointcloud", info["topic_out"][0]["format"])

    def test_vision_lifecycle_resolves_and_stops_only_the_requested_card(self):
        plugin = self.device.VisionPlugin(CONFIG, "robot", self.ros)
        plugin.start()
        tools = {tool["name"]: tool for tool in plugin.get_tools()}
        cloud_schema = tools["pointcloud"]["inputSchema"]
        self.assertIn("select_source", cloud_schema["properties"]["action"]["enum"])
        self.assertEqual(["raw", "slam"], cloud_schema["properties"]["source"]["enum"])

        for tool_name, tool in tools.items():
            info = plugin.dispatch("info", {"_tool_name": tool_name})
            self.assertEqual(tool["topic_out"], info["topic_out"], tool_name)

        plugin._updated["depth"] = time.monotonic()
        stopped = plugin.dispatch("stop", {"_tool_name": "depth"})
        camera = plugin.dispatch("info", {"_tool_name": "camera"})
        self.assertEqual("idle", stopped["state"])
        self.assertEqual("idle", stopped["health"]["odin2_depth"]["state"])
        self.assertTrue(stopped["health"]["odin2_depth"]["stale"])
        self.assertEqual("running", camera["state"])
        self.assertTrue(plugin._running)
        self.assertNotIn("depth", plugin._enabled_tools)

        plugin.stop()
        restarted = plugin.dispatch("start", {"_tool_name": "pointcloud"})
        self.assertEqual("running", restarted["state"])
        self.assertEqual({"pointcloud"}, plugin._enabled_tools)

    def test_vision_camera_passthrough_and_native_depth_conversion(self):
        plugin = self.device.VisionPlugin(CONFIG, "robot", self.ros)
        plugin.start()
        left = types.SimpleNamespace(format="jpeg", data=bytes([0xFF, 0xD8]))
        right = types.SimpleNamespace(format="jpeg", data=bytes([0xFF, 0xD9]))
        plugin._on_camera_left(left)
        plugin._on_camera_right(right)
        self.assertIs(left, plugin._cam_left_pub.messages[-1])
        self.assertIs(right, plugin._cam_right_pub.messages[-1])
        # The official pcd2depth node publishes camera optical-axis depth in
        # metres.  Include invalid values and an over-range value to exercise
        # normalization into the dashboard's uint16 millimetre contract.
        values = (
            2.0, float("nan"), -1.0, 70.0,
            1.5, 1.0, 0.0, 0.5,
            3.0, 2.5, 2.0, 1.5,
        )
        depth = types.SimpleNamespace(
            header=types.SimpleNamespace(stamp="source-stamp", frame_id="camera"),
            width=4,
            height=3,
            encoding="32FC1",
            is_bigendian=False,
            step=16,
            data=struct.pack("<12f", *values),
        )
        plugin._on_depth(depth)
        out = plugin._depth_pub.messages[-1]
        # zlib now, not raw z16. The size is the format's contract rather than
        # a field on the wire, so it is asserted on the decompressed payload —
        # which is also the only thing that proves the compression is lossless
        # and little-endian, the two properties every consumer depends on.
        self.assertEqual("16UC1; compressedDepth zlib", out.format)
        self.assertEqual("source-stamp", out.header.stamp)
        self.assertEqual("camera", out.header.frame_id)
        raw = zlib.decompress(bytes(out.data))
        self.assertEqual(640 * 480 * 2, len(raw))
        row = struct.unpack("<640H", raw[:1280])
        self.assertEqual((2000, 0, 0, 65535), (row[0], row[160], row[320], row[480]))
        tools = {tool["name"]: tool for tool in plugin.get_tools()}
        self.assertEqual("image/jpeg", tools["camera"]["topic_out"][0]["format"])
        self.assertEqual(2, len(tools["camera"]["topic_out"]))
        self.assertEqual("image/depth-zlib", tools["depth"]["topic_out"][0]["format"])

    def test_head_declares_lifecycle_and_completion_schema(self):
        plan = self.device.JointPlanPlugin(CONFIG, "robot", self.ros, self.state)
        head = self.device.HeadActuatorPlugin(CONFIG, plan, self.state)
        schema = head.get_tool()["inputSchema"]
        self.assertEqual(
            ["nod", "shake", "look", "rotate_to", "reset"],
            schema["x-completion"]["actions"],
        )
        self.assertEqual(
            {"on_interrupt_motion": {"action": "stop"}},
            schema["x-hooks"],
        )
        actions = set(schema["properties"]["action"]["enum"])
        self.assertTrue({"start", "info", "stop", "status"}.issubset(actions))
        self.assertTrue({"nod", "shake", "look", "rotate_to", "reset"}.issubset(actions))
        params = schema["x-action-params"]
        self.assertEqual(
            ["pitch_deg", "yaw_deg", "rotation_time", "duration"],
            params["rotate_to"]["params"],
        )
        self.assertEqual(["times", "speed"], params["nod"]["params"])

    def test_head_acp_timeout_covers_max_rotate_to(self):
        plan = self.device.JointPlanPlugin(CONFIG, "robot", self.ros, self.state)
        head = self.device.HeadActuatorPlugin(CONFIG, plan, self.state)
        timeout = head.get_tool()["inputSchema"]["x-completion"]["timeout"]
        grace = float(head._config.get("feedback_grace_sec", 1.0))
        budget = (
            head._READY_TIMEOUT_SEC
            + head._ROTATION_TIME_MAX_SEC + grace   # 就绪 + 目标规划
            + head._HOLD_DURATION_MAX_SEC            # 保持
            + head._ROTATION_TIME_MAX_SEC + grace   # 复位规划
            + head._ACP_CALLBACK_TIMEOUT_SEC         # 完成回调
        )
        self.assertGreaterEqual(timeout, budget)

    def test_head_lifecycle_returns_plain_dict(self):
        plan = self.device.JointPlanPlugin(CONFIG, "robot", self.ros, self.state)
        head = self.device.HeadActuatorPlugin(CONFIG, plan, self.state)
        for action in ("start", "info"):
            result = head.dispatch(action, {})
            self.assertEqual("ready", result["state"])
            self.assertEqual(
                {"pitch": [-0.5, 0.5], "yaw": [-1.0, 1.0]},
                result["limits_rad"],
            )
        status = head.dispatch("status", {})
        self.assertEqual("idle", status["state"])
        self.assertIn("limits_rad", status)
        self.assertIn("joint_plan", status)

    def test_head_rotate_to_rejects_out_of_range_angles(self):
        plan = self.device.JointPlanPlugin(CONFIG, "robot", self.ros, self.state)
        head = self.device.HeadActuatorPlugin(CONFIG, plan, self.state)
        rejected = head.dispatch("rotate_to", {"pitch_deg": 90.0, "yaw_deg": 0.0})
        self.assertIn("pitch_deg must be between", rejected["error"])
        self.assertIsNone(head._thread)

    def test_head_repeat_validation_rejects_non_integer_times(self):
        plan = self.device.JointPlanPlugin(CONFIG, "robot", self.ros, self.state)
        head = self.device.HeadActuatorPlugin(CONFIG, plan, self.state)
        for bad in (1.9, True):
            rejected = head.dispatch("nod", {"times": bad})
            self.assertIn("times must be an integer", rejected["error"])
            self.assertIsNone(head._thread)

    def test_head_rejects_unsafe_config_at_init(self):
        plan = self.device.JointPlanPlugin(CONFIG, "robot", self.ros, self.state)
        with self.assertRaises(ValueError):
            self.device.HeadActuatorPlugin({"nod_amplitude_rad": 2.0}, plan, self.state)
        with self.assertRaises(ValueError):
            self.device.HeadActuatorPlugin(
                {"look_poses": {"forward": {"pitch_rad": 0.9, "yaw_rad": 0.0}}},
                plan,
                self.state,
            )

    def test_head_rejects_incomplete_look_poses_at_init(self):
        plan = self.device.JointPlanPlugin(CONFIG, "robot", self.ros, self.state)
        for pose in ({"pitch_rad": 0.0}, {"yaw_rad": 0.0}, {}):
            with self.assertRaises(ValueError):
                self.device.HeadActuatorPlugin(
                    {"look_poses": {"forward": pose}}, plan, self.state
                )

    def test_head_rejects_invalid_timing_config_at_init(self):
        plan = self.device.JointPlanPlugin(CONFIG, "robot", self.ros, self.state)
        for grace in (-1.0, 0.0, float("nan"), float("inf"), 100.0):
            with self.assertRaises(ValueError):
                self.device.HeadActuatorPlugin(
                    {"feedback_grace_sec": grace}, plan, self.state
                )
        for step in (-0.35, 0.0, float("nan"), float("inf"), 20.0):
            with self.assertRaises(ValueError):
                self.device.HeadActuatorPlugin(
                    {"step_duration_sec": step}, plan, self.state
                )

    def test_head_nod_shake_clamp_step_duration_to_rotation_bounds(self):
        plan = self.device.JointPlanPlugin(CONFIG, "robot", self.ros, self.state)
        head = self.device.HeadActuatorPlugin(
            {"step_duration_sec": 0.1}, plan, self.state
        )
        for steps in (
            head._nod_steps({"times": 1, "speed": 2.0}),
            head._shake_steps({"times": 1, "speed": 2.0}),
        ):
            for step in steps:
                self.assertEqual(head._ROTATION_TIME_MIN_SEC, step["duration"])
        head = self.device.HeadActuatorPlugin(
            {"step_duration_sec": 10.0}, plan, self.state
        )
        for steps in (
            head._nod_steps({"times": 1, "speed": 0.5}),
            head._shake_steps({"times": 1, "speed": 0.5}),
        ):
            for step in steps:
                self.assertEqual(head._ROTATION_TIME_MAX_SEC, step["duration"])

    def test_head_completion_timeout_grows_with_worst_case_config(self):
        plan = self.device.JointPlanPlugin(CONFIG, "robot", self.ros, self.state)
        default = self.device.HeadActuatorPlugin(CONFIG, plan, self.state)
        default_timeout = default.get_tool()["inputSchema"]["x-completion"]["timeout"]
        pathological = self.device.HeadActuatorPlugin(
            {"step_duration_sec": 10.0, "feedback_grace_sec": 5.0}, plan, self.state
        )
        grown_timeout = pathological.get_tool()["inputSchema"]["x-completion"]["timeout"]
        self.assertEqual(int(default._ACP_TIMEOUT_SEC), default_timeout)
        self.assertGreater(grown_timeout, default_timeout)

    def test_head_ownership_blocks_joint_plan_head_pose(self):
        plan = self.device.JointPlanPlugin(CONFIG, "robot", self.ros, self.state)
        head = self.device.HeadActuatorPlugin(CONFIG, plan, self.state)
        self.assertIsNone(plan.acquire_head("head"))
        busy = plan.dispatch("head_pose", {"pitch_rad": 0.0, "yaw_rad": 0.0})
        self.assertIn("head is busy", busy["error"])
        self.assertEqual("head", busy["owner"])
        plan.release_head("head")

    def test_head_ownership_blocks_non_head_joint_plan_during_execution(self):
        """head 执行期间，非 head 关节的 joint_plan.plan 也应被拒绝，避免 superseded。"""
        plan = self.device.JointPlanPlugin(CONFIG, "robot", self.ros, self.state)
        plan.start()
        plan.wait_until_idle = lambda *_args, **_kwargs: {}
        entered_wait = threading.Event()

        def wait_for_request(_request_id, _timeout, cancel_event):
            entered_wait.set()
            while not cancel_event.is_set():
                time.sleep(0.005)
            raise RuntimeError("cancelled")

        plan.wait_for_request = wait_for_request
        head = self.device.HeadActuatorPlugin(CONFIG, plan, self.state)
        self.device._notify_acp_completion = lambda *_args, **_kwargs: None
        head.dispatch("nod", {"times": 1})
        self.assertTrue(entered_wait.wait(timeout=1.0))
        # head 执行中，针对手臂关节的 plan 应被拒绝
        busy = plan.dispatch("plan", {
            "joint_indices": [13, 14, 15, 16, 17],
            "target_positions": [0.0] * 5,
        })
        self.assertIn("head is busy", busy["error"])
        self.assertEqual("head", busy["owner"])
        head.dispatch("stop", {})
        head._thread.join(timeout=1.0)

    def test_direct_joint_plan_head_pose_blocks_subsequent_non_head_plan(self):
        """直接 joint_plan.head_pose 持有锁后，后续非 head plan 应被拒绝（owner=joint_plan 不重入）。"""
        plan = self.device.JointPlanPlugin(CONFIG, "robot", self.ros, self.state)
        plan.start()
        # 直接调用 head_pose，owner="joint_plan" 获取锁
        result = plan.dispatch("head_pose", {"pitch_rad": 0.1, "yaw_rad": 0.0})
        self.assertEqual("requested", result["state"])
        self.assertEqual("joint_plan", plan.head_status()["owner"])
        # 后续非 head plan 应被拒绝（同一个外部 owner 不允许重入）
        busy = plan.dispatch("plan", {
            "joint_indices": [13, 14, 15, 16, 17],
            "target_positions": [0.0] * 5,
        })
        self.assertIn("head is busy", busy["error"])
        self.assertEqual("joint_plan", busy["owner"])

    def test_direct_head_request_not_released_by_initial_idle(self):
        """直接 head 请求在初始 IDLE 确认时不应释放锁，必须等 EXECUTING→终态。"""
        plan = self.device.JointPlanPlugin(CONFIG, "robot", self.ros, self.state)
        plan.start()
        result = plan.dispatch("head_pose", {"pitch_rad": 0.1, "yaw_rad": 0.0})
        req_id = result["request_id"]
        # 初始 IDLE（planner 在 EXECUTING 前发布）不应释放锁
        plan._on_state(JointMotionPlanState(req_id, JointMotionPlanState.IDLE, 0.0))
        self.assertEqual("joint_plan", plan.head_status()["owner"])
        # EXECUTING 后再 IDLE 才释放
        plan._on_state(JointMotionPlanState(req_id, JointMotionPlanState.EXECUTING, 0.5))
        plan._on_state(JointMotionPlanState(req_id, JointMotionPlanState.IDLE, 1.0))
        self.assertIsNone(plan.head_status()["owner"])

    def test_direct_head_request_released_on_cancel_before_executing(self):
        """直接 head 请求在 EXECUTING 前被 cancel 时，锁应立即释放，不永久持有。"""
        plan = self.device.JointPlanPlugin(CONFIG, "robot", self.ros, self.state)
        plan.start()
        result = plan.dispatch("head_pose", {"pitch_rad": 0.1, "yaw_rad": 0.0})
        req_id = result["request_id"]
        self.assertEqual("joint_plan", plan.head_status()["owner"])
        # 未发布 EXECUTING，直接 cancel
        cancelled = plan.dispatch("cancel", {"request_id": req_id})
        self.assertEqual("requested", cancelled["state"])
        # cancel 后锁应立即释放
        self.assertIsNone(plan.head_status()["owner"])
        # 后续请求应能正常获取锁
        again = plan.dispatch("head_pose", {"pitch_rad": 0.2, "yaw_rad": 0.0})
        self.assertEqual("requested", again["state"])

    def test_direct_head_request_released_on_exiting_before_executing(self):
        """直接 head 请求在 EXECUTING 前收到 EXITING（故障/拒绝）时应释放锁。"""
        plan = self.device.JointPlanPlugin(CONFIG, "robot", self.ros, self.state)
        plan.start()
        result = plan.dispatch("head_pose", {"pitch_rad": 0.1, "yaw_rad": 0.0})
        req_id = result["request_id"]
        self.assertEqual("joint_plan", plan.head_status()["owner"])
        # planner 在 EXECUTING 前发布 EXITING（拒绝/故障）
        plan._on_state(JointMotionPlanState(req_id, JointMotionPlanState.EXITING, 0.0))
        self.assertIsNone(plan.head_status()["owner"])
        # 后续 head 动作不应被永久阻塞
        again = plan.dispatch("head_pose", {"pitch_rad": 0.2, "yaw_rad": 0.0})
        self.assertEqual("requested", again["state"])

    def test_direct_reset_released_on_fault_before_executing(self):
        """直接 reset 在 EXECUTING 前被 planner 拒绝/故障时应释放 head 锁。"""
        plan = self.device.JointPlanPlugin(CONFIG, "robot", self.ros, self.state)
        plan.start()
        result = plan.dispatch("reset", {})
        req_id = result["request_id"]
        self.assertEqual("joint_plan", plan.head_status()["owner"])
        # planner 在 EXECUTING 前发布 DISABLED（故障/禁用）
        plan._on_state(JointMotionPlanState(req_id, JointMotionPlanState.STATUS_DISABLED, 0.0))
        self.assertIsNone(plan.head_status()["owner"])
        # 后续 head 动作不应被永久阻塞
        again = plan.dispatch("head_pose", {"pitch_rad": 0.1, "yaw_rad": 0.0})
        self.assertEqual("requested", again["state"])

    def test_head_nod_shake_rejects_invalid_speed_types(self):
        """speed 为 null/数组/对象时应返回 error，而非 TypeError 逃逸。"""
        plan = self.device.JointPlanPlugin(CONFIG, "robot", self.ros, self.state)
        plan.start()
        head = self.device.HeadActuatorPlugin(CONFIG, plan, self.state)
        for speed in (None, [], {}):
            with self.subTest(speed=speed):
                result = head.dispatch("nod", {"times": 1, "speed": speed})
                self.assertIn("error", result)
                result = head.dispatch("shake", {"times": 1, "speed": speed})
                self.assertIn("error", result)

    def test_head_look_works_without_configured_look_poses(self):
        """配置中没有 look_poses 时，应使用内置默认值，look 动作正常可用。"""
        plan = self.device.JointPlanPlugin(CONFIG, "robot", self.ros, self.state)
        plan.start()
        plan.wait_until_idle = lambda *_args, **_kwargs: {}
        plan.wait_for_request = lambda *_args, **_kwargs: {}
        # 不传 look_poses 的配置
        minimal_config = {"enabled": True, "step_duration_sec": 0.35}
        head = self.device.HeadActuatorPlugin(minimal_config, plan, self.state)
        self.device._notify_acp_completion = lambda *_args, **_kwargs: None
        result = head.dispatch("look", {"direction": "forward"})
        self.assertEqual("running", result["state"])
        head._thread.join(timeout=1.0)
        self.assertEqual("completed", head.dispatch("status", {})["state"])

    def test_head_async_completion_reports_acp(self):
        plan = self.device.JointPlanPlugin(CONFIG, "robot", self.ros, self.state)
        plan.start()
        plan.wait_until_idle = lambda *_args, **_kwargs: {}
        plan.wait_for_request = lambda *_args, **_kwargs: {}
        head = self.device.HeadActuatorPlugin(CONFIG, plan, self.state)
        completions = []
        self.device._notify_acp_completion = lambda tool, action_id, status, result, timeout: completions.append(
            (tool, action_id, status, result)
        )
        result = head.dispatch("nod", {"times": 1})
        self.assertEqual("running", result["state"])
        head._thread.join(timeout=1.0)
        self.assertEqual("completed", head.dispatch("status", {})["state"])
        self.assertEqual(1, len(completions))
        self.assertEqual("head", completions[0][0])
        self.assertEqual(result["action_id"], completions[0][1])
        self.assertEqual("completed", completions[0][2])

    def test_head_stop_cancels_and_reports_acp(self):
        plan = self.device.JointPlanPlugin(CONFIG, "robot", self.ros, self.state)
        plan.start()
        plan.wait_until_idle = lambda *_args, **_kwargs: {}
        entered_wait = threading.Event()

        def wait_for_request(_request_id, _timeout, cancel_event):
            entered_wait.set()
            while not cancel_event.is_set():
                time.sleep(0.005)
            raise RuntimeError("cancelled")

        plan.wait_for_request = wait_for_request
        head = self.device.HeadActuatorPlugin(CONFIG, plan, self.state)
        completions = []
        self.device._notify_acp_completion = lambda tool, action_id, status, result, timeout: completions.append(
            (tool, action_id, status, result)
        )
        result = head.dispatch("nod", {"times": 1})
        self.assertTrue(entered_wait.wait(timeout=1.0))
        stopped = head.dispatch("stop", {})
        self.assertEqual("idle", stopped["state"])
        head._thread.join(timeout=1.0)
        self.assertEqual("cancelled", head.dispatch("status", {})["state"])
        self.assertEqual(1, len(completions))
        self.assertEqual("head", completions[0][0])
        self.assertEqual(result["action_id"], completions[0][1])
        self.assertEqual("cancelled", completions[0][2])

    def test_head_interrupt_stays_gated_until_worker_and_planner_are_idle(self):
        plan = self.device.JointPlanPlugin(CONFIG, "robot", self.ros, self.state)
        plan.start()
        plan.wait_until_idle = lambda *_args, **_kwargs: {}
        entered_wait = threading.Event()
        release_wait = threading.Event()

        def wait_for_request(_request_id, _timeout, _cancel_event):
            entered_wait.set()
            release_wait.wait(timeout=1.0)
            return {}

        plan.wait_for_request = wait_for_request
        head = self.device.HeadActuatorPlugin(CONFIG, plan, self.state)
        self.device._notify_acp_completion = lambda *_args, **_kwargs: None
        group = self.device.MotionInterruptGroup()
        sibling_stops = []
        group.register("head", head.halt, head.motion_active)
        group.register(
            "motion_recorder",
            lambda: sibling_stops.append(True) or {"state": "idle"},
            lambda: False,
        )
        head.set_interrupt_group(group)

        started = head.dispatch("nod", {"times": 1})
        self.assertTrue(entered_wait.wait(timeout=1.0))
        stop_started = time.monotonic()
        stopped = head.dispatch("stop", {})
        self.assertLess(time.monotonic() - stop_started, 0.05)
        self.assertIn("motion_recorder", stopped["interrupted_outputs"])
        self.assertEqual([True], sibling_stops)
        self.assertEqual(["head"], group.blocking_outputs())

        request_id = plan._publisher.messages[0].request_id
        plan._on_state(JointMotionPlanState(
            request_id, JointMotionPlanState.IDLE, 1.0
        ))
        release_wait.set()
        head._thread.join(timeout=1.0)
        deadline = time.monotonic() + 1.0
        while group.blocking_outputs() and time.monotonic() < deadline:
            time.sleep(0.01)
        self.assertEqual([], group.blocking_outputs())
        self.assertFalse(head.dispatch("status", {})["cancel_pending"])

    def test_head_timeout_cancels_active_request_before_releasing_lease(self):
        """wait_for_request 超时时必须先 cancel 在飞请求，再释放 head 锁。"""
        plan = self.device.JointPlanPlugin(CONFIG, "robot", self.ros, self.state)
        plan.start()
        plan.wait_until_idle = lambda *_a, **_kw: {}

        def wait_for_request(_request_id, _timeout, cancel_event):
            # planner 已报告 EXECUTING 但在超时时间内未完成（反馈超时）
            raise TimeoutError("joint planner did not complete request")

        plan.wait_for_request = wait_for_request
        head = self.device.HeadActuatorPlugin(CONFIG, plan, self.state)
        self.device._notify_acp_completion = lambda *_a, **_kw: None

        result = head.dispatch("nod", {"times": 1})
        self.assertIn("action_id", result)
        head._thread.join(timeout=2.0)
        self.assertFalse(head._thread.is_alive())

        # 超时后应已发布 cancel 消息
        cancel_msgs = [
            m for m in plan._publisher.messages
            if int(m.request_type) == JointMotionPlanRequest.REQUEST_CANCEL
        ]
        self.assertTrue(cancel_msgs, "timeout path must publish a cancel request")
        # head 锁应已释放
        self.assertIsNone(plan.head_status()["owner"])
        # 下一个 head 动作应能正常获取锁
        plan.wait_for_request = lambda *_a, **_kw: {}
        again = head.dispatch("nod", {"times": 1})
        self.assertIn("action_id", again)
        head._thread.join(timeout=2.0)


if __name__ == "__main__":
    unittest.main()
