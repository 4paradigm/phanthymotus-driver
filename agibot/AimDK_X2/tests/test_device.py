"""Pure-Python unit tests for agibot/AimDK_X2/device.py — no ROS installation required.

Stubs rclpy / sensor_msgs / std_msgs / geometry_msgs / nav_msgs / aimdk_msgs with minimal
fakes before importing device.py, so build_plugins() can run and produce a real tool
inventory to assert against, following the "no test suite for phanthymotus-driver, hand-built
verification" note in CLAUDE.md.
"""

from __future__ import annotations

import json
import math
import sys
import time
import types
import unittest
from pathlib import Path
from unittest.mock import patch

DEVICE_DIR = Path(__file__).resolve().parent.parent
REPO_ROOT = DEVICE_DIR.parent.parent

for path in (str(REPO_ROOT), str(DEVICE_DIR)):
    if path not in sys.path:
        sys.path.insert(0, path)


class FakeMsg:
    """Generic auto-vivifying stand-in for any ROS message. Attribute access on a field
    that hasn't been set yet returns (and caches) a fresh FakeMsg, so chained field
    assignment like `request.header.stamp = ...` and `request.command.action.value = ...`
    works without needing a real message schema."""

    # Names jsonable() probes via hasattr() to detect numpy-likes/dataclasses; must NOT
    # auto-vivify these or hasattr() reports a false positive and jsonable() calls it.
    _AUTOVIV_BLOCKLIST = {"tolist"}

    def __getattr__(self, name):
        if name.startswith("__") or name in FakeMsg._AUTOVIV_BLOCKLIST:
            raise AttributeError(name)
        value = FakeMsg()
        object.__setattr__(self, name, value)
        return value


class FakeSrv:
    Request = FakeMsg
    Response = FakeMsg


class FakePublisher:
    def __init__(self, msg_type, topic, qos):
        self.msg_type = msg_type
        self.topic = topic
        self.qos = qos
        self.published = []

    def publish(self, msg):
        self.published.append(msg)


class FakeFuture:
    def __init__(self, result=None, exc=None):
        self._result = result
        self._exc = exc

    def done(self):
        return True

    def result(self):
        return self._result

    def exception(self):
        return self._exc


class FakeClient:
    def __init__(self, srv_type, name):
        self.srv_type = srv_type
        self.srv_name = name
        self.response = None
        self.last_request = None

    def wait_for_service(self, timeout_sec=None):
        return True

    def call_async(self, request):
        self.last_request = request
        return FakeFuture(result=self.response if self.response is not None else FakeMsg())


class FakeClock:
    def now(self):
        return self

    def to_msg(self):
        return "stamp"


class FakeNode:
    def __init__(self, name, context=None):
        self.name = name
        self.context = context
        self.context = context
        self.publishers = {}
        self.subscriptions = []
        self.clients = {}

    def create_publisher(self, msg_type, topic, qos):
        pub = FakePublisher(msg_type, topic, qos)
        self.publishers[topic] = pub
        return pub

    def create_subscription(self, msg_type, topic, callback, qos):
        self.subscriptions.append((topic, callback))
        return object()

    def create_client(self, srv_type, name):
        client = FakeClient(srv_type, name)
        self.clients[name] = client
        return client

    def get_clock(self):
        return FakeClock()

    def destroy_node(self):
        pass


class FakeQoSProfile:
    def __init__(self, depth=10, reliability=None, durability=None):
        self.depth = depth
        self.reliability = reliability
        self.durability = durability


class FakeQoSReliabilityPolicy:
    BEST_EFFORT = "BEST_EFFORT"


class FakeQoSDurabilityPolicy:
    TRANSIENT_LOCAL = "TRANSIENT_LOCAL"


class FakeExecutor:
    def __init__(self):
        self.nodes = []

    def add_node(self, node):
        self.nodes.append(node)

    def remove_node(self, node):
        self.nodes.remove(node)


class FakeROS2:
    def __init__(self):
        self.ctx_robot = object()
        self.ctx_core = object()
        self.executor_robot = FakeExecutor()
        self.executor_core = FakeExecutor()


def _install_ros_stubs():
    """Register fake rclpy/message modules into sys.modules so device.py's deferred
    `from rclpy... import ...` / `from aimdk_msgs... import ...` calls resolve."""

    def module(name, **attrs):
        mod = types.ModuleType(name)
        for key, value in attrs.items():
            setattr(mod, key, value)
        sys.modules[name] = mod
        return mod

    rclpy = module("rclpy")
    module("rclpy.node", Node=FakeNode)
    module(
        "rclpy.qos",
        QoSProfile=FakeQoSProfile,
        QoSReliabilityPolicy=FakeQoSReliabilityPolicy,
        ReliabilityPolicy=FakeQoSReliabilityPolicy,
        QoSDurabilityPolicy=FakeQoSDurabilityPolicy,
    )
    rclpy.node = sys.modules["rclpy.node"]
    rclpy.qos = sys.modules["rclpy.qos"]

    module("sensor_msgs")
    module("sensor_msgs.msg", CompressedImage=FakeMsg, Image=FakeMsg, Imu=FakeMsg, PointCloud2=FakeMsg)
    module("std_msgs")
    module("std_msgs.msg", String=FakeMsg)
    module("geometry_msgs")
    module("geometry_msgs.msg", Pose=FakeMsg)
    module("nav_msgs")
    module("nav_msgs.msg", Odometry=FakeMsg)

    module("aimdk_msgs")
    module(
        "aimdk_msgs.msg",
        CommonRequest=FakeMsg,
        HandCommand=FakeMsg,
        HandCommandArray=FakeMsg,
        HandStateArray=FakeMsg,
        JointCommand=FakeMsg,
        JointCommandArray=FakeMsg,
        McLocomotionVelocity=FakeMsg,
    )
    srv_names = [
        "ExecuteActionResource", "GetAllJointState", "GetCurrentInputSource", "GetHandType",
        "GetMcAction", "GetMicSourceRequest", "GetRobotResources", "GetStoredMapByName",
        "GetSystemState", "PlayEmoji", "PlayTts", "SetMcAction", "SetMcInputSource",
        "SetMcPresetMotion", "SetMicSourceRequest", "SetPmuLed",
    ]
    module("aimdk_msgs.srv", **{name: FakeSrv for name in srv_names})


_install_ros_stubs()

import yaml  # noqa: E402

import device  # noqa: E402
from common.vendor_runtime import DriverBundle  # noqa: E402


def load_driver_yaml_cards():
    with open(DEVICE_DIR / "driver.yaml", encoding="utf-8") as handle:
        manifest = yaml.safe_load(handle)
    return {card["name"]: card["type"] for card in manifest["cards"]}


def build_bundle_plugins(config=None):
    config = config if config is not None else {"end_effector": "hand", "plugins": {}}
    return device.build_plugins(config, "test_ns", FakeROS2())


def tool_definitions(plugins):
    definitions = []
    for plugin in plugins:
        definitions.extend(plugin.get_tools() if hasattr(plugin, "get_tools") else [plugin.get_tool()])
    return definitions


def find_plugin(plugins, tool_name):
    for plugin in plugins:
        definitions = plugin.get_tools() if hasattr(plugin, "get_tools") else [plugin.get_tool()]
        if any(d["name"] == tool_name for d in definitions):
            return plugin
    raise KeyError(tool_name)


class ToolInventoryTests(unittest.TestCase):
    def test_tool_names_and_types_match_driver_yaml(self):
        plugins = build_bundle_plugins({"end_effector": "hand", "plugins": {"slam": {"enabled": True}}})
        definitions = tool_definitions(plugins)
        by_name = {d["name"]: d["type"] for d in definitions}
        expected = load_driver_yaml_cards()
        self.assertEqual(set(by_name), set(expected), "tool inventory must match driver.yaml cards exactly")
        for name, expected_type in expected.items():
            self.assertEqual(by_name[name], expected_type, f"tool '{name}' type mismatch")

    def test_no_duplicate_tool_names(self):
        plugins = build_bundle_plugins()
        names = [d["name"] for d in tool_definitions(plugins)]
        self.assertEqual(len(names), len(set(names)), "tool names must be unique")

    def test_slam_control_gated_by_config(self):
        plugins_off = build_bundle_plugins({"end_effector": "hand", "plugins": {}})
        names_off = {d["name"] for d in tool_definitions(plugins_off)}
        self.assertNotIn("slam_control", names_off)

        plugins_on = build_bundle_plugins({"end_effector": "hand", "plugins": {"slam": {"enabled": True}}})
        names_on = {d["name"] for d in tool_definitions(plugins_on)}
        self.assertIn("slam_control", names_on)

    def test_actuator_tools_are_typed_actuator(self):
        plugins = build_bundle_plugins()
        definitions = tool_definitions(plugins)
        expected_actuators = {
            "mc_mode", "locomotion", "preset_motion", "joint_command", "hand_command",
            "linkcraft", "pmu_led", "tts", "emoji", "mic_source",
        }
        by_name = {d["name"]: d["type"] for d in definitions}
        for name in expected_actuators:
            self.assertEqual(by_name[name], "actuator", f"'{name}' must be an actuator tool")

    def test_sensor_and_resource_tools_carry_expected_types(self):
        plugins = build_bundle_plugins()
        by_name = {d["name"]: d["type"] for d in tool_definitions(plugins)}
        self.assertEqual(by_name["model"], "resource")
        self.assertEqual(by_name["map_get"], "processor")
        for name in ("mc_state", "joint_state", "hand_state", "imu", "camera_rgb", "camera_depth", "lidar", "slam_pose"):
            self.assertEqual(by_name[name], "sensor")

    def test_mc_mode_and_preset_motion_action_enums_nonempty(self):
        plugins = build_bundle_plugins()
        by_name = {d["name"]: d for d in tool_definitions(plugins)}
        mc_mode_actions = by_name["mc_mode"]["inputSchema"]["properties"]["action"]["enum"]
        preset_actions = by_name["preset_motion"]["inputSchema"]["properties"]["action"]["enum"]
        self.assertEqual(set(mc_mode_actions), set(device.MC_ACTIONS))
        self.assertEqual(set(preset_actions), set(device.PRESET_MOTIONS))


class ModelPluginTests(unittest.TestCase):
    def test_urdf_served_for_each_vendored_variant(self):
        for variant in ("fist", "hand", "ultra"):
            plugins = build_bundle_plugins({"end_effector": variant, "plugins": {}})
            model_plugin = find_plugin(plugins, "model")
            result = model_plugin.dispatch("model", {})
            self.assertIn("urdf", result)
            self.assertIn("<robot", result["urdf"])

    def test_unknown_end_effector_variant_raises(self):
        plugins = build_bundle_plugins({"end_effector": "hand", "plugins": {}})
        model_plugin = find_plugin(plugins, "model")
        with self.assertRaises(ValueError):
            model_plugin.dispatch("model", {"variant": "nonexistent"})


class DispatchSmokeTests(unittest.TestCase):
    """Exercise a couple of simple service-backed dispatch() calls end-to-end against the
    fake ROS client, to catch request/response field mismatches (as opposed to only
    checking tool metadata)."""

    def test_mc_state_dispatch_returns_dict(self):
        plugins = build_bundle_plugins()
        nodes = plugins[0].nodes
        nodes.get_mc_action.response = FakeMsg()
        mc_state = find_plugin(plugins, "mc_state")
        result = mc_state.dispatch("mc_state", {})
        self.assertIsInstance(result, dict)

    def test_mc_mode_dispatch_sets_request_fields(self):
        plugins = build_bundle_plugins()
        nodes = plugins[0].nodes
        nodes.set_mc_action.response = FakeMsg()
        mc_mode = find_plugin(plugins, "mc_mode")
        action = next(iter(device.MC_ACTIONS))
        mc_mode.dispatch(action, {})
        sent = nodes.set_mc_action.last_request
        self.assertEqual(sent.command.action.value, device.MC_ACTIONS[action])

    def test_locomotion_registers_before_first_velocity_publish(self):
        plugins = build_bundle_plugins()
        locomotion = find_plugin(plugins, "locomotion")
        locomotion.nodes.set_mc_input_source.response = FakeMsg()
        locomotion.dispatch("set_velocity", {"forward": 0.5})
        self.assertTrue(locomotion._registered)
        self.assertEqual(len(locomotion.nodes.locomotion_pub.published), 1)
        self.assertEqual(locomotion.nodes.locomotion_pub.published[0].forward_velocity, 0.5)


class NaviPreviewTests(unittest.TestCase):
    def setUp(self):
        self.ros = FakeROS2()
        config = yaml.safe_load((DEVICE_DIR / "config.yaml").read_text(encoding="utf8"))
        plugins = device.build_plugins(config, config["ros_namespace"], self.ros)
        self.nodes = plugins[0].nodes
        self.bundle = DriverBundle(plugins)
        self.bundle.start_all()
        self.addCleanup(self.bundle.stop_all)
        self.callbacks = dict(self.nodes.robot.subscriptions)
        clock = patch("x2_feedback.time")
        self.time = clock.start()
        self.addCleanup(clock.stop)
        self.time.time_ns.return_value = 100_000_000_000
        self.time.monotonic_ns.return_value = 1_000_000_000

    def call(self, action="info", **args):
        return self.bundle.dispatch("loco_servo", {"action": action, **args})

    def feedback(self):
        data = self.call()["feedback"]
        json.dumps(data, allow_nan=False)
        for axis in ("x", "y", "yaw"):
            self.assertIsNone(data[axis])
        return data

    def check_no_output(self):
        self.assertFalse(any(pub.published for pub in self.nodes.robot.publishers.values()))
        self.assertFalse(any(c.last_request for c in self.nodes.robot.clients.values()))

    def odom(self, ms, x=0., y=0., yaw=0., child="torso_link"):
        self.callbacks["/slam/lidar_odom"]({
            "header": {"frame_id": "map", "stamp": {"sec": ms // 1000, "nanosec": ms % 1000 * 1_000_000}},
            "child_frame_id": child,
            "pose": {"pose": {"position": {"x": x, "y": y},
                              "orientation": {"x": 0., "y": 0., "z": math.sin(yaw / 2),
                                              "w": math.cos(yaw / 2)}}},
            "twist": {"twist": {"linear": {"x": 0., "y": 0.}, "angular": {"z": 0.}}},
        })

    def test_packaged_legacy_disabled_and_dependent_registration(self):
        self.assertIsNotNone(self.call())
        for settings, present in (({}, True), ({"loco_servo": {}}, True),
                                  ({"loco_servo": {"enabled": False}}, False),
                                  ({"loco_servo": {"enabled": "true"}}, False),
                                  ({"locomotion": {"enabled": False}}, False),
                                  ({"locomotion": {"enabled": False}, "loco_servo": {"enabled": True}}, False)):
            with self.subTest(settings=settings):
                tools = tool_definitions(build_bundle_plugins({"plugins": settings}))
                self.assertEqual(sum(t["name"] == "loco_servo" for t in tools), int(present))
        meta = self.call()["control_interface"]
        self.assertEqual(meta["units"]["angular"], "rad/s")
        self.assertGreater(meta["limits"]["upper"][1], 0.)
        self.assertEqual(meta["footprint"]["half_width"], .230)
        self.assertEqual(meta["footprint"]["half_length"], .105)
        self.assertEqual(meta["footprint"]["source"], "estimate")
        self.check_no_output()

    def test_only_one_core_input_and_no_robot_output(self):
        topic = "/actucore/navi/cmd"
        for args in ({}, {"input_topic": topic, "dry_run": False},
                     {"input_topics": [topic, "/other"]}):
            self.assertEqual(self.call("start", **args)["state"], "error")
        self.assertEqual(self.call("start", input_topic=topic)["state"], "ready")
        self.assertEqual(self.ros.executor_robot.nodes, [self.nodes.robot])
        core, preview = self.ros.executor_core.nodes
        self.assertIs(core, self.nodes.core)
        self.assertIs(preview.context, self.ros.ctx_core)
        self.assertFalse(preview.publishers or preview.clients)
        [(wired, receive)] = preview.subscriptions
        self.assertEqual(wired, topic)
        now = time.time_ns() // 1_000_000
        cmd = dict(schema="motus.control/1", mode="twist", dof=6, source="mcp__actucore__navi",
                   seq=1, values=[.2, -.1, 0., 0., 0., .3], stamp_ms=now, obs_stamp_ms=now, ttl_ms=200)
        receive(types.SimpleNamespace(data=json.dumps(cmd)))
        info = self.call()
        self.assertEqual(info["preview"], [.1, -.1, 0., 0., 0., .15])
        self.assertTrue(info["dry_run"])
        self.assertFalse(info["physical_output"])
        self.assertEqual(self.call("stop")["state"], "idle")
        self.assertEqual(self.ros.executor_core.nodes, [core])
        self.assertEqual(self.call("start", input_topics=[topic])["state"], "ready")
        receive(types.SimpleNamespace(data=json.dumps(dict(cmd, seq=2))))
        self.assertEqual(self.call()["accepted"], 0)
        self.check_no_output()

    def test_pose_difference_rotated_into_torso_and_unknown_direct_speed(self):
        self.assertEqual(self.feedback()["pose_interval"]["status"], "missing")
        self.odom(99800, yaw=math.pi / 2 - .02)
        self.assertEqual(self.feedback()["pose_interval"]["status"], "need_previous")
        self.odom(99900, x=.01, y=.03, yaw=math.pi / 2)
        delta = self.feedback()["pose_interval"]
        self.assertEqual(delta["status"], "estimate")
        self.assertEqual(delta["age_ms"], 100.)
        self.assertAlmostEqual(delta["x"], .3)
        self.assertAlmostEqual(delta["y"], -.1)
        self.assertAlmostEqual(delta["yaw"], .2)
        self.odom(99950, yaw=math.pi - .01)
        self.odom(100000, yaw=-math.pi + .01)
        self.assertAlmostEqual(self.feedback()["pose_interval"]["yaw"], .4)
        self.check_no_output()

    def test_invalid_pose_stamps_and_expiry_never_return_cached_speed(self):
        self.odom(99900)
        self.odom(99900)
        self.assertEqual(self.feedback()["pose_interval"]["status"], "non_increasing_stamp")
        for kwargs, status in (({"ms": 0}, "invalid_stamp"), ({"ms": 100001}, "future_stamp"),
                               ({"ms": 99500}, "stale"), ({"ms": 99920, "child": "camera"}, "invalid_pose_or_frame"),
                               ({"ms": 99920, "x": math.nan}, "invalid_pose_or_frame")):
            self.odom(99900)
            self.odom(**kwargs)
            delta = self.feedback()["pose_interval"]
            self.assertEqual(delta["status"], status)
            self.assertIsNone(delta["x"])
        self.odom(99990)
        self.odom(100000)
        self.time.monotonic_ns.return_value += 500_000_000
        self.assertEqual(self.feedback()["pose_interval"]["status"], "stale")
        self.check_no_output()

    def test_torso_measurement_is_separate_from_chest_and_base_motion(self):
        msg = {"header": {"frame_id": "base_link", "stamp": {"sec": 100, "nanosec": 0}},
               "angular_velocity_covariance": [0.] * 9, "angular_velocity": {"z": -.25}}
        self.callbacks["/aima/hal/imu/chest/state"](msg)
        self.assertEqual(self.feedback()["torso_imu"]["status"], "missing")
        torso = self.callbacks["/aima/hal/imu/torso/state"]
        torso(msg)
        self.assertEqual(self.feedback()["torso_imu"]["angular_z"], -.25)
        torso(dict(msg, angular_velocity_covariance=[-1.] + [0.] * 8))
        self.assertEqual(self.feedback()["torso_imu"]["status"], "unavailable")
        torso(dict(msg, angular_velocity={"z": math.inf}))
        self.assertEqual(self.feedback()["torso_imu"]["status"], "invalid_gyro")
        torso(msg)
        self.time.time_ns.return_value += 500_000_000
        self.assertIsNone(self.feedback()["torso_imu"]["angular_z"])
        self.assertEqual(self.feedback()["torso_imu"]["status"], "stale")
        self.check_no_output()

    def test_future_pose_stays_invalid_after_clock_catches_up_and_preserves_baseline(self):
        self.odom(99950, x=.01)
        self.odom(100050, x=1.)  # 50 ms ahead at receipt, no info until 100 ms later
        self.time.time_ns.return_value += 100_000_000
        self.time.monotonic_ns.return_value += 100_000_000
        delta = self.feedback()["pose_interval"]
        self.assertEqual(delta["status"], "future_stamp")
        self.assertIsNone(delta["x"])
        self.odom(100000, x=.02)
        restored = self.feedback()["pose_interval"]
        self.assertEqual(restored["status"], "estimate")
        self.assertAlmostEqual(restored["x"], .2)
        self.assertEqual(restored["interval_ms"], 50.)
        self.check_no_output()

    def test_future_imu_stays_invalid_after_clock_catches_up_and_accepts_earlier_valid_stamp(self):
        torso = self.callbacks["/aima/hal/imu/torso/state"]
        msg = {"header": {"frame_id": "base_link", "stamp": {"sec": 100, "nanosec": 50_000_000}},
               "angular_velocity_covariance": [0.] * 9, "angular_velocity": {"z": .5}}
        torso(msg)
        self.time.time_ns.return_value += 100_000_000
        self.time.monotonic_ns.return_value += 100_000_000
        gyro = self.feedback()["torso_imu"]
        self.assertEqual(gyro["status"], "future_stamp")
        self.assertIsNone(gyro["angular_z"])
        torso(dict(msg, header={"frame_id": "base_link", "stamp": {"sec": 100, "nanosec": 0}},
                   angular_velocity={"z": -.25}))
        self.assertEqual(self.feedback()["torso_imu"]["angular_z"], -.25)
        self.check_no_output()


class StartStopLifecycleTests(unittest.TestCase):
    """README_dev.md's 'start/stop in dispatch (Required)' rule: the canvas UI calls every
    tool with {"action": "start"} the moment its card is placed, and {"action": "stop"} when
    removed. A plugin that doesn't short-circuit on these either crashes (KeyError on a
    required field the probe never supplies) or — worse for actuator tools — actually
    performs the real action (registers an MC input source, publishes a command, flips an
    LED) just from a card being dragged onto the canvas. This regression-tests that every
    plugin handles both without touching a service client or publisher."""

    def _assert_inert(self, plugin, tool_name, nodes):
        publishers_before = {
            topic: len(pub.published) for topic, pub in nodes.robot.publishers.items()
        }
        for client in nodes.robot.clients.values():
            client.last_request = None

        for action in ("start", "stop"):
            result = plugin.dispatch(action, {"_tool_name": tool_name})
            self.assertIsInstance(result, dict, f"{tool_name}.dispatch({action!r}) must return a dict")
            self.assertIn("state", result, f"{tool_name}.dispatch({action!r}) must report a state")

        for topic, pub in nodes.robot.publishers.items():
            self.assertEqual(
                len(pub.published), publishers_before[topic],
                f"{tool_name}'s start/stop must not publish to {topic}",
            )
        for name, client in nodes.robot.clients.items():
            self.assertIsNone(client.last_request, f"{tool_name}'s start/stop must not call service {name}")

    def test_every_tool_handles_start_stop_without_side_effects(self):
        plugins = build_bundle_plugins({"end_effector": "hand", "plugins": {"slam": {"enabled": True}}})
        nodes = plugins[0].nodes
        for plugin in plugins:
            for definition in (plugin.get_tools() if hasattr(plugin, "get_tools") else [plugin.get_tool()]):
                if definition["type"] == "resource":
                    continue  # resource tools always dispatch with action == tool name, never start/stop
                self._assert_inert(plugin, definition["name"], nodes)


if __name__ == "__main__":
    unittest.main()
