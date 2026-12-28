"""Pure-Python unit tests for agibot/A3/device.py — no ROS installation required.

Stubs rclpy / sensor_msgs / std_msgs / ros2_plugin_proto with minimal fakes
before importing device.py, so build_plugins() can run and produce a real tool
inventory to assert against (same pattern as agibot/AimDK_X2/tests/test_device.py,
per the "no test suite for phanthymotus-driver, hand-built verification" note in
CLAUDE.md). RPC-backed plugins are exercised through an in-memory transport that
records every HTTP JSON RPC call, so payload shapes are asserted too.
"""

from __future__ import annotations

import array
import base64
import json
import math
import os
import socket
import sqlite3
import struct
import sys
import tempfile
import threading
import time
import types
import unittest
import xml.etree.ElementTree as ET
import zlib
from concurrent.futures import Future, ThreadPoolExecutor
from contextlib import contextmanager
from io import BytesIO
from pathlib import Path
from unittest.mock import call, patch

DEVICE_DIR = Path(__file__).resolve().parent.parent
REPO_ROOT = DEVICE_DIR.parent.parent

for path in (str(REPO_ROOT), str(DEVICE_DIR)):
    if path not in sys.path:
        sys.path.insert(0, path)



def waypoints(spatial, args):
    """Full waypoint records (with poses); list_tags deliberately returns names only."""
    return spatial._with_map_name(spatial._list_waypoints(spatial._map_id(args)))


def stop_relocalization(spatial):
    with spatial._nav_lock:
        return spatial._stop_global_relocalization()

class FakeMsg:
    """Generic auto-vivifying stand-in for any ROS message. Attribute access on a field
    that hasn't been set yet returns (and caches) a fresh FakeMsg, so chained field
    assignment like `msg.header.stamp = ...` works without a real message schema."""

    # Names jsonable() probes via hasattr() to detect numpy-likes/dataclasses; must NOT
    # auto-vivify these or hasattr() reports a false positive and jsonable() calls it.
    _AUTOVIV_BLOCKLIST = {"tolist"}

    def __getattr__(self, name):
        if name.startswith("__") or name in FakeMsg._AUTOVIV_BLOCKLIST:
            raise AttributeError(name)
        value = FakeMsg()
        object.__setattr__(self, name, value)
        return value


class FakePublisher:
    def __init__(self, msg_type, topic, qos):
        self.msg_type = msg_type
        self.topic = topic
        self.qos = qos
        self.published = []
        self.first_publish = threading.Event()
        self.lock = threading.Lock()
        self.matched_subscribers = 1

    def get_subscription_count(self):
        return self.matched_subscribers

    def publish(self, msg):
        with self.lock:
            self.published.append(msg)
            self.first_publish.set()

    @property
    def topic_name(self):
        return self.topic


class FakeNode:
    def __init__(self, name, context=None):
        self.name = name
        self.context = context
        self.publishers = {}
        self.subscriptions = []
        self.destroyed_subscriptions = []
        self.callback_groups = {}
        self.timers = []

    def create_publisher(self, msg_type, topic, qos):
        pub = FakePublisher(msg_type, topic, qos)
        self.publishers[topic] = pub
        return pub

    def create_subscription(self, msg_type, topic, callback, qos, callback_group=None):
        entry = (topic, callback)
        handle = types.SimpleNamespace(topic=topic, callback=callback, _entry=entry)
        self.subscriptions.append(entry)
        self.callback_groups[topic] = callback_group
        return handle

    def destroy_subscription(self, subscription):
        entry = getattr(subscription, "_entry", None)
        if entry in self.subscriptions:
            self.subscriptions.remove(entry)
            self.destroyed_subscriptions.append(entry[0])
            return True
        return False

    def create_timer(self, period, callback):
        timer = types.SimpleNamespace(period=period, callback=callback)
        self.timers.append(timer)
        return timer

    def get_clock(self):
        return FakeMsg()  # .now().to_msg() auto-vivifies

    def destroy_node(self):
        pass


class FakeQoSProfile:
    def __init__(self, depth=10, reliability=None, durability=None):
        self.depth = depth
        self.reliability = reliability
        self.durability = durability


class FakeQoSReliabilityPolicy:
    BEST_EFFORT = "BEST_EFFORT"


class FakeExecutor:
    # rclpy executors expose `.context`; record_av creates its input node on
    # `executor.context` because A3 never rclpy.init's the default context.
    def __init__(self, *args, **kwargs):
        self.nodes = []
        self.context = kwargs.get("context")

    def add_node(self, node):
        self.nodes.append(node)

    def spin(self):
        pass


class FakeROS2:
    def __init__(self):
        # The default executor is inactive. SpinningExecutor supplies a live context.
        self.ctx_robot = types.SimpleNamespace(ok=lambda: False)
        self.ctx_core = object()
        self.executor_robot = FakeExecutor(context=self.ctx_robot)
        self.executor_core = FakeExecutor(context=self.ctx_core)


def _install_ros_stubs():
    """Register fake rclpy/message modules into sys.modules so device.py's deferred
    `from rclpy... import ...` / `from ros2_plugin_proto... import ...` resolve."""

    def module(name, **attrs):
        mod = types.ModuleType(name)
        for key, value in attrs.items():
            setattr(mod, key, value)
        sys.modules[name] = mod
        return mod

    rclpy = module("rclpy")
    module("rclpy.node", Node=FakeNode)
    module("rclpy.qos", QoSProfile=FakeQoSProfile, QoSReliabilityPolicy=FakeQoSReliabilityPolicy)
    rclpy.node = sys.modules["rclpy.node"]
    rclpy.qos = sys.modules["rclpy.qos"]

    module("sensor_msgs")
    module("sensor_msgs.msg", Image=FakeMsg, CompressedImage=FakeMsg, Imu=FakeMsg,
           JointState=FakeMsg, PointCloud2=FakeMsg)
    module("std_msgs")
    module("nav_msgs")
    module("nav_msgs.msg", Odometry=FakeMsg)
    # UInt8MultiArray carries the spatial_map sensor/mapping binary payload.
    module("std_msgs.msg", String=FakeMsg, UInt8MultiArray=FakeMsg)

    # ros2_plugin_proto/msg/RosMsgWrapper — device.py publishes command wrappers
    # through it; a plain FakeMsg works (serialization_type / .data attrs).
    module("ros2_plugin_proto")
    module("ros2_plugin_proto.msg", RosMsgWrapper=FakeMsg)

    # The a3_aimdk protobuf wheel is NOT stubbed: on a dev machine it is absent, which
    # is exercised by explicit encoding-error and stream-withholding tests.


_install_ros_stubs()

import yaml  # noqa: E402

import device  # noqa: E402
import main  # noqa: E402
from skill_state import TOPIC as SKILL_STATE_TOPIC, SkillStateSubscriber, protobuf_payload  # noqa: E402
from common.vendor_runtime import DriverBundle  # noqa: E402


# ---------------------------------------------------------------------------
# Config helpers
# ---------------------------------------------------------------------------

BASE_CONFIG = {
    "rpc": {"hdu": "10.42.10.10", "adu": "10.42.10.11", "mdu": "10.42.10.12", "timeout": 5.0},
    "ros": {"robot_domain_id": 232, "core_domain_id": 42},
    "plugins": {},
}

# config.yaml's full plugin set (matching the shipped config), advanced modules ON so
# the gated tools are covered too. Names aligned with tianyi2.0/q5_bundle/g1:
# lidar_cloud/battery/estop sensors, loco/arm_control/hand_control/head_control/
# waist_control actuators; wakeup/arm_compliance/resource_list cards dissolved.
FULL_PLUGINS = {
    "teleop_control": {"enabled": True},
    "joints": {"enabled": True}, "imu": {"enabled": True},
    "joint_state": {"enabled": True},
    "camera": {"enabled": True,
               "streams": ["head_left_fisheye", "head_right_fisheye", "head_rear_fisheye",
                           "head_stereo_left_fisheye", "head_stereo_right_fisheye", "armpit_right_fisheye",
                           "chest_front_d457_rgb", "chest_front_d457_depth", "waist_front_d415_rgb",
                           "waist_front_d415_depth"]},
    "lidar_cloud": {"enabled": True}, "battery": {"enabled": True},
    "estop": {"enabled": True},
    # A path that never exists: inventory tests must not read or write the
    # robot's state file. Tests that exercise persistence pass their own.
    "ext_camera": {"enabled": True,
                   "state_file": str(Path(tempfile.gettempdir()) / "a3-ext-camera-unused" /
                                     f"{os.getpid()}" / "state.json")},
    "vision_capture": {"enabled": True},
    "mc_mode": {"enabled": True},
    "loco": {"enabled": True}, "arm_control": {"enabled": True},
    "hand_control": {"enabled": True}, "head_control": {"enabled": True},
    "waist_control": {"enabled": True},
    "motion_play": {"enabled": True}, "tts": {"enabled": True},
    "mic": {"enabled": True}, "ext_mic": {"enabled": True},
    "speaker": {"enabled": True, "max_volume": 70},
    "resources": {"enabled": True}, "face_play": {"enabled": True},
    "controlled_spatial": {"enabled": True}, "spatial_map": {"enabled": True},
    "auto_charging": {"enabled": True},
}


def load_driver_yaml_cards():
    with open(DEVICE_DIR / "driver.yaml", encoding="utf-8") as handle:
        manifest = yaml.safe_load(handle)
    return {card["name"]: card["type"] for card in manifest["cards"]}


#: Default GetVelocityLimitValue answer: wider than loco's card limits, so the card's apply.
FIRMWARE_VEL_LIMITS = {"forward_velocity_limit_min": -1.0, "forward_velocity_limit_max": 1.0,
                       "lateral_velocity_limit_min": -0.5, "lateral_velocity_limit_max": 0.5,
                       "angular_velocity_limit_min": -1.57, "angular_velocity_limit_max": 1.57}


class RecordingTransport:
    """In-memory stand-in for `requests.post`: records (url, body) pairs and answers
    every call with a configurable per-service response (default: ok header)."""

    def __init__(self, responses=None):
        self.calls = []
        self.responses = dict(responses or {})
        self.handler = None  # optional test hook: handler(url, service) -> response

    def __call__(self, url, payload, timeout):
        self.calls.append((url, payload))
        service = url.split("/rpc/aimdk.protocol.", 1)[-1]
        if self.handler is not None:
            return self.handler(url, service)
        for prefix, response in self.responses.items():
            if service.startswith(prefix):
                return response
        if service.startswith("MotionControlActionService/GetAction"):
            return {"info": {"current_action": "MotionControlAction_MOTION"}}
        if service.startswith("MotionControlMotionService/GetVelocityLimitValue"):
            return {"vel_limit_value": dict(FIRMWARE_VEL_LIMITS)}
        return {"header": {"code": "0"}}

    def calls_to(self, service, method):
        marker = f"/rpc/aimdk.protocol.{service}/{method}"
        return [(url, body) for url, body in self.calls if marker in url]


@contextmanager
def missing_ros_module(name):
    # 只恢复目标模块，避免一并清掉构造插件时首次导入的 NumPy 等原生模块。
    missing = object()
    previous = sys.modules.get(name, missing)
    sys.modules[name] = None
    try:
        yield
    finally:
        if previous is missing:
            sys.modules.pop(name, None)
        else:
            sys.modules[name] = previous


def build_bundle_plugins(config=None, transport=None, ros2=None):
    config = config if config is not None else json.loads(json.dumps(BASE_CONFIG))
    config.setdefault("plugins", {}).setdefault("camera", {}).setdefault(
        "streams", ["head_left_fisheye", "chest_front_d457_rgb",
                    "chest_front_d457_depth"])
    if transport is None:
        transport = RecordingTransport()
    # Inject the shared transport through config so A3Rpc hands it to every RpcClient.
    config["_transport_for_tests"] = transport
    original_init = device.A3Rpc.__init__

    def patched_init(self, cfg, transport=None):
        original_init(self, cfg, cfg.pop("_transport_for_tests", None) or transport)

    # Fake ROS bundles must not start real MQTT reconnect threads in the test image.
    with patch.object(device.A3Rpc, "__init__", patched_init), patch.object(device.SkillStateSubscriber, "start"):
        return device.build_plugins(config, "test_ns", ros2 or FakeROS2()), transport


def tool_definitions(plugins):
    definitions = []
    for plugin in plugins.values():
        definitions.extend(plugin.get_tools() if hasattr(plugin, "get_tools") else [plugin.get_tool()])
    return definitions


def find_plugin(plugins, tool_name):
    for plugin in plugins.values():
        definitions = plugin.get_tools() if hasattr(plugin, "get_tools") else [plugin.get_tool()]
        if any(d["name"] == tool_name for d in definitions):
            return plugin
    raise KeyError(tool_name)


def run_concurrently(fn_a, fn_b):
    """Run two dispatch calls in lockstep (barrier-released) on separate threads.

    ThreadingHTTPServer serves MCP calls concurrently, so two dispatches of the
    same long-running action can interleave arbitrarily. This releases both at
    the same instant and returns both results IN INPUT ORDER (fn_a, fn_b) —
    either may be the one that wins the lock. Re-raises the first dispatch
    error so a rejected RPC fails the test loudly.
    """
    barrier = threading.Barrier(2)
    results = [None, None]
    errors = []

    def _run(index, fn):
        barrier.wait(timeout=5)
        try:
            results[index] = fn()
        except Exception as exc:  # noqa: BLE001 — re-raised below
            errors.append(exc)

    threads = [threading.Thread(target=_run, args=(i, fn))
               for i, fn in enumerate((fn_a, fn_b))]
    for thread in threads:
        thread.start()
    for thread in threads:
        thread.join(timeout=5)
    if errors:
        raise errors[0]
    return results


# ---------------------------------------------------------------------------
# Inventory / schema tests
# ---------------------------------------------------------------------------

class ToolInventoryTests(unittest.TestCase):
    def test_teleop_card_uses_standard_process_proxy_contract(self):
        config = json.loads(json.dumps(BASE_CONFIG))
        config["plugins"] = {"teleop_control": {"enabled": True}}
        with patch.dict(os.environ):
            os.environ.pop("A3_TELEOP_MODE", None)
            plugins, _ = build_bundle_plugins(config)
        card = plugins["teleop_control"]
        self.assertEqual(card.PREFIX, "teleop_control")
        self.assertEqual(card.namespace, "test_ns")
        self.assertEqual(card.plugin_config, {"enabled": True, "default_mode": "preview"})
        self.assertEqual(config["plugins"]["teleop_control"], {"enabled": True})
        self.assertIsNotNone(card.executor)
        self.assertEqual(card.start()["state"], "idle")
        self.assertIsNone(card.process)

    def test_teaching_workbench_shares_teleop_controller_without_starting_motion(self):
        from agibot.A3 import teaching

        config = json.loads(json.dumps(BASE_CONFIG))
        config["plugins"]["teleop_control"] = {"enabled": True}
        with patch.object(teaching, "teaching_plugin", wraps=teaching.teaching_plugin) as factory:
            plugins, _ = build_bundle_plugins(config)
        control = plugins["teleop_control"]
        factory.assert_called_once_with(control)
        bundle = DriverBundle(plugins)
        schemas = {tool["name"]: tool["inputSchema"] for tool in bundle.get_all_tools()}
        self.assertEqual(set(schemas), {"teleop_control", "a3_teaching"})
        self.assertIsNone(control.process)
        self.assertEqual(schemas["a3_teaching"]["x-resource"], schemas["teleop_control"]["x-resource"])
        schema = schemas["teleop_control"]
        self.assertNotIn("x-workbench", schema)
        self.assertEqual(schema["properties"]["action"]["enum"], [
            "info", "config", "start", "stop", "record_start", "record_stop", "recordings",
            "inspect", "start_difference", "play", "action_status"])
        self.assertEqual(schema["x-action-params"]["play"]["params"], ["filename", "speed_scale", "execute"])
        self.assertEqual(schema["x-action-params"]["play"]["required"], ["filename", "execute"])
        self.assertIs(schema["properties"]["execute"]["default"], False)
        self.assertEqual(set(schema["properties"]), {"action", "input_topic", "filename", "speed_scale", "execute", "action_id"})
        speed = schemas["a3_teaching"]["properties"]["speed_scale"]
        self.assertEqual((speed["minimum"], speed["default"], speed["maximum"]), (.5, 1., 2.))
        for field in ("type", "minimum", "default", "maximum"):
            self.assertEqual(schema["properties"]["speed_scale"][field], speed[field])
        workbench = schemas["a3_teaching"]["x-workbench"]
        self.assertEqual(workbench["entry"], "ui")
        self.assertFalse({"set_speed", "speed_info"} & set(workbench["actions"]))
        page = bundle.dispatch("a3_teaching", {"action": "ui"})
        self.assertEqual(page["protocol"], workbench["protocol"])
        self.assertIn("<html", page["html"])
        self.assertIsNone(control.process)

    def test_disabling_teleop_also_hides_teaching(self):
        config = json.loads(json.dumps(BASE_CONFIG))
        config["plugins"]["teleop_control"] = {"enabled": False}
        plugins, _ = build_bundle_plugins(config)
        self.assertNotIn("teleop_control", plugins)
        self.assertNotIn("a3_teaching", plugins)
        self.assertNotIn("motion_speed_control", plugins)

    def test_shipped_preview_never_switches_player_even_when_canvas_is_wired(self):
        shipped = yaml.safe_load((DEVICE_DIR / "config.yaml").read_text())
        config = json.loads(json.dumps(BASE_CONFIG))
        config["plugins"]["teleop_control"] = shipped["plugins"]["teleop_control"]
        self.assertEqual(config["plugins"]["teleop_control"]["default_mode"], "preview")
        with patch.dict(os.environ, {"A3_TELEOP_DEFAULT_MODE": "live"}), \
                patch("agibot.A3.teleop_process.TeleopProcessCard._switch_player") as switch:
            os.environ.pop("A3_TELEOP_MODE", None)
            plugins, _ = build_bundle_plugins(config)
            card = plugins["teleop_control"]
            self.assertTrue(card.info()["preview_only"])
            self.assertIn("只读预览", plugins["a3_teaching"].adapter.info()["teleop_hint"])

            def spawn():
                card.process = types.SimpleNamespace(pid=1234)

            with patch.object(card, "_spawn", side_effect=spawn), patch.object(card, "_rpc", return_value={"state": "ready"}):
                args = {"input_topic": "/teleop/command"}
                self.assertEqual(card.dispatch("start", dict(args, mode="live"))["error"],
                                 "teleop_mode_is_driver_configured")
                self.assertEqual(card.dispatch("start", args)["state"], "ready")
            switch.assert_not_called()

    def test_deployment_mode_is_resolved_once_and_invalid_overrides_are_read_only(self):
        config = json.loads(json.dumps(BASE_CONFIG))
        config["plugins"]["teleop_control"] = {"enabled": True, "default_mode": "live"}
        for override in ("preview", "", "Live", "live ", "invalid"):
            with self.subTest(override=override), patch.dict(os.environ, {"A3_TELEOP_MODE": override}):
                plugins, _ = build_bundle_plugins(config)
                os.environ["A3_TELEOP_MODE"] = "live"
                self.assertTrue(plugins["teleop_control"].info()["preview_only"])
                self.assertEqual(config["plugins"]["teleop_control"]["default_mode"], "live")

    @patch.dict(os.environ, {"A3_TELEOP_MODE": "live"})
    def test_only_live_canvas_start_stops_player_and_spawn_failure_rolls_back(self):
        shipped = yaml.safe_load((DEVICE_DIR / "config.yaml").read_text())
        config = json.loads(json.dumps(BASE_CONFIG))
        config["plugins"]["teleop_control"] = shipped["plugins"]["teleop_control"]
        config["rpc"]["mdu"] = "192.168.24.15"
        operations = []
        state = "active"

        def switch(action, host):
            nonlocal state
            self.assertEqual(host, config["rpc"]["mdu"])
            operations.append(action)
            state = {"stop_app": "stopped", "start_app": "active"}[action]

        def failed_spawn():
            operations.append("spawn")
            raise RuntimeError("coordinator_start_failed")

        with tempfile.TemporaryDirectory() as folder, \
                patch("agibot.A3.teleop_motion_player._probe", side_effect=lambda host: state) as probe, \
                patch("agibot.A3.teleop_motion_player._request", side_effect=switch), \
                patch("agibot.A3.teleop_process.TeleopProcessCard._spawn", side_effect=failed_spawn):
            config["arm_output_lock"] = str(Path(folder) / "arm.lock")
            plugins, _ = build_bundle_plugins(config)
            bundle = DriverBundle(plugins)
            bundle.start_all()
            bundle.get_all_tools()
            for action in ("config", "info"):
                self.assertEqual(bundle.dispatch("teleop_control", {"action": action})["state"], "idle")
            self.assertEqual(operations, [])
            result = bundle.dispatch("teleop_control", {"action": "start", "input_topic": "/teleop/command"})
            self.assertEqual(result["error"], "coordinator_start_failed")
            bundle.stop_all()
            self.assertEqual(operations, ["stop_app", "spawn", "start_app"])
            self.assertEqual(probe.call_args_list, [call(config["rpc"]["mdu"])] * 4)
            self.assertIsNone(plugins["teleop_control"].process)

    def test_invalid_handoff_host_fails_before_node_creation(self):
        config = json.loads(json.dumps(BASE_CONFIG))
        config["plugins"]["teleop_control"] = {"enabled": True}
        config["rpc"]["mdu"] = "10.0.0.1:22"
        with patch.object(device, "A3Nodes") as nodes, self.assertRaisesRegex(ValueError, "invalid_mdu_host"):
            build_bundle_plugins(config)
        nodes.assert_not_called()

    def test_arm_writers_share_one_lock_with_or_without_explicit_config(self):
        from agibot.A3 import teleop_output
        from agibot.A3.teleop_card import TeleopPreviewCard

        with tempfile.TemporaryDirectory() as folder, patch.dict(os.environ, {}):
            default, env, plugin, root = [str(Path(folder) / name)
                                          for name in ("default", "env", "plugin", "root")]
            with patch.object(teleop_output, "DEFAULT_ARM_OUTPUT_LOCK", default):
                for global_path, nested_path, env_path, expected in (
                    (None, None, "", default), (None, None, env, env),
                    (None, plugin, env, plugin), (root, plugin, env, root),
                ):
                    with self.subTest(expected=expected):
                        os.environ["A3_OUTPUT_LOCK_PATH"] = env_path
                        config = json.loads(json.dumps(BASE_CONFIG))
                        config["plugins"]["arm_control"] = {"enabled": True}
                        config["plugins"]["teleop_control"] = {"enabled": True}
                        if nested_path:
                            config["plugins"]["teleop_control"]["arm_output_lock"] = nested_path
                        if global_path:
                            config["arm_output_lock"] = global_path
                        plugins, _ = build_bundle_plugins(config)
                        arm = plugins["arm_control"]
                        lease = plugins["teleop_control"].player_lease
                        self.assertEqual(lease.path, Path(expected))
                        if expected in (default, env):
                            self.assertEqual(TeleopPreviewCard(recordings_dir=folder).lock_path, expected)
                        lease.acquire()
                        try:
                            with self.assertRaisesRegex(ValueError, "arm_output_busy"):
                                arm.dispatch("send", {"left": [0.] * 7, "duration_ms": 0})
                            self.assertEqual(arm.nodes.arm_command_pub.published, [])
                        finally:
                            lease.release()
                        arm.dispatch("send", {"left": [0.] * 7, "duration_ms": 0})
                        self.assertEqual(len(arm.nodes.arm_command_pub.published), 1)

    def _motion_pair(self):
        config = json.loads(json.dumps(BASE_CONFIG))
        config["plugins"]["teleop_control"] = {"enabled": True, "default_mode": "live"}
        config["plugins"]["motion_play"] = {"enabled": True}
        folder = tempfile.TemporaryDirectory()
        self.addCleanup(folder.cleanup)
        config["arm_output_lock"] = str(Path(folder.name) / "arm.lock")
        plugins, transport = build_bundle_plugins(config)
        return plugins["teleop_control"], plugins["motion_play"], transport

    def test_service_switch_respects_running_motion_play_and_its_lock(self):
        with patch("agibot.A3.teleop_motion_player._probe", return_value="active"), \
                patch("agibot.A3.teleop_motion_player._request") as request, \
                patch("agibot.A3.teleop_process.TeleopProcessCard._spawn") as spawn:
            card, motion, _ = self._motion_pair()
            args = {"input_topic": "/teleop/command"}
            with motion._play_lock:
                self.assertEqual(card.dispatch("start", args)["error"], "motion_play_busy")
            motion._play_action_id = "ongoing"
            self.assertEqual(card.dispatch("start", args)["error"], "motion_play_busy")
            request.assert_not_called()
            spawn.assert_not_called()
            self.assertFalse(motion._play_lock.locked())

    def test_failed_motion_reset_keeps_player_reserved_until_successful_retry(self):
        with patch.object(device, "_notify_async") as notify:
            card, motion, transport = self._motion_pair()
            motion._play_action_id = "ongoing"
            transport.responses["MotionCommandService"] = {"state": "CommonState_FAILURE"}
            with self.assertRaises(device.RpcError):
                motion.dispatch("reset", {})
            with patch.object(card.player, "set_running") as switch, \
                    patch.object(card, "_spawn", side_effect=RuntimeError("unexpected_spawn")):
                result = card.dispatch("start", {"input_topic": "/teleop/command"})
                self.assertEqual(result["error"], "motion_play_busy")
                switch.assert_not_called()
            self.assertEqual(motion._play_action_id, "ongoing")
            # Force the duration worker's terminal path after a rejected reset.
            with patch.object(device, "_acp_notify") as complete:
                motion._play_worker("ongoing", {"duration_ms": 0})
                complete.assert_not_called()
            notify.assert_not_called()
            transport.responses.clear()
            self.assertEqual(motion.dispatch("stop", {})["state"], "stopped")
            notify.assert_called_once_with("ongoing", "cancelled", {"reason": "cancelled_by_framework"}, "motion_play")
            self.assertIsNone(motion._play_action_id)

    def test_live_teleop_cannot_switch_player_until_motion_reset_returns(self):
        entered, reply = threading.Event(), threading.Event()

        def reset_rpc(**kwargs):
            entered.set()
            self.assertTrue(reply.wait(3.))
            return {"reset": "confirmed"}

        card, motion, _ = self._motion_pair()
        motion._play_action_id = "ongoing"
        args = {"input_topic": "/teleop/command"}

        def spawn():
            card.process = types.SimpleNamespace(pid=None, poll=lambda: None, wait=lambda timeout: 0)

        with patch.object(device, "_notify_async") as notify, \
                patch.object(motion.nodes.rpc, "send_motion_command", side_effect=reset_rpc), \
                patch.object(card.player, "set_running") as switch, \
                patch.object(card, "_spawn", side_effect=spawn), patch.object(card, "_signal_group"), \
                patch.object(card, "_rpc", side_effect=[{"state": "ready"}, {"state": "idle", "released": True}]), \
                ThreadPoolExecutor(max_workers=1) as pool:
            reset = pool.submit(motion.dispatch, "reset", {})
            try:
                self.assertTrue(entered.wait(2.))
                self.assertFalse(motion._play_lock.locked())
                with self.assertRaisesRegex(device.RpcError, "motion_reset_in_progress"):
                    motion.dispatch("stop", {})
                notify.assert_not_called()
                self.assertEqual(card.dispatch("start", args)["error"], "motion_play_busy")
                switch.assert_not_called()
            finally:
                reply.set()
            self.assertEqual(reset.result(timeout=2.), {"reset": "confirmed"})
            notify.assert_called_once_with("ongoing", "cancelled", {"reason": "reset"}, "motion_play")
            self.assertEqual(card.dispatch("start", args)["state"], "ready")
            switch.assert_called_once_with(False)
            card.stop()

    def test_image_uses_shared_teaching_service_and_page(self):
        manifest = yaml.safe_load((DEVICE_DIR / "driver.yaml").read_text())
        self.assertEqual(manifest["build_context_extras"], ["../../common"])
        for filename in ("__init__.py", "service.py", "package.py", "workbench.html"):
            self.assertTrue((REPO_ROOT / "common" / "skill_workbench" / filename).is_file())
            self.assertFalse((DEVICE_DIR / "skill_workbench" / filename).exists())
        dockerfile = (DEVICE_DIR / "Dockerfile").read_text()
        self.assertIn("COPY common/ /work/common/", dockerfile)
        self.assertNotIn("COPY skill_workbench/", dockerfile)
        cards = {card["name"] for card in manifest["cards"]}
        self.assertTrue({"teleop_control", "a3_teaching"} <= cards)
        self.assertNotIn("motion_speed_control", cards)

    def test_robot_discovery_servers_in_deployed_service(self):
        service = yaml.safe_load((DEVICE_DIR / "deploy/service.yml").read_text())
        settings = service["agibot-a3"]["environment"]
        self.assertEqual([s for s in settings if s.split("=")[0] == "A3_TELEOP_MODE"], ["A3_TELEOP_MODE"])
        self.assertEqual([s for s in settings if s.startswith("ROS_DISCOVERY_SERVER=")],
                         ["ROS_DISCOVERY_SERVER=10.42.10.10:11811;10.42.10.12:11811"])

    def test_core_workers_clear_robot_discovery_before_ros_init(self):
        import domain_bridge
        import rclpy

        profile = "/opt/phanthy-motus/dds-local.xml"
        workers = [
            (domain_bridge._run, (None, profile, 42, "state")),
            (domain_bridge._run_subscription,
             (None, None, profile, 42, "/test", "std_msgs/msg/String", 5)),
        ]
        serialization = types.SimpleNamespace(serialize_message=bytes)
        for worker, args in workers:
            with (self.subTest(worker=worker.__name__),
                  patch.dict(os.environ, {"ROS_DISCOVERY_SERVER": "robot-server:11811"}),
                  patch.object(os.path, "isfile", return_value=True),
                  patch.dict(sys.modules, {"rclpy.serialization": serialization}),
                  patch.object(rclpy.qos, "ReliabilityPolicy", FakeQoSReliabilityPolicy, create=True),
                  patch.object(rclpy, "init", side_effect=StopIteration, create=True) as init):
                with self.assertRaises(StopIteration):
                    worker(*args)
                init.assert_called_once()
                self.assertIsNone(os.environ.get("ROS_DISCOVERY_SERVER"))
                self.assertEqual(os.environ["ROS_DOMAIN_ID"], "42")
                self.assertEqual(os.environ["FASTRTPS_DEFAULT_PROFILES_FILE"], profile)

    def test_image_runs_packaged_start_script(self):
        dockerfile = (DEVICE_DIR / "Dockerfile").read_text(encoding="utf-8")
        command = json.loads(next(line[4:] for line in dockerfile.splitlines() if line.startswith("CMD ")))
        self.assertEqual(command, ["/bin/bash", "/work/agibot/A3/start.sh"])
        self.assertTrue(any("start.sh" in line.split()[1:-1] for line in dockerfile.splitlines()
                            if line.startswith("COPY ") and line.endswith("/work/agibot/A3/")))

    def test_ffmpeg_is_installed_from_the_hashed_lock_not_unsigned_apt(self):
        # The shared media lock keeps both drivers on the same encoder.
        dockerfile = (DEVICE_DIR / "Dockerfile").read_text(encoding="utf-8")
        lock = (REPO_ROOT / "common" / "requirements.media.lock").read_text(encoding="utf-8")
        self.assertIn("COPY common/requirements.media.lock ", dockerfile)
        self.assertIn("--require-hashes", dockerfile)
        self.assertNotIn("--allow-unauthenticated", dockerfile)
        self.assertNotIn("AllowInsecureRepositories", dockerfile)
        requirements = [line for line in lock.splitlines()
                        if line.strip() and not line.lstrip().startswith(("#", "--hash"))]
        self.assertEqual(["imageio-ffmpeg==0.8.2 \\"], requirements)
        self.assertIn("--hash=sha256:adc2265a001ea60b92b11898c01e47a4d1f3ff8443d7d5992c8e907dbfe8da92", lock)
        # One hashed line switches pip to --require-hashes for its whole file,
        # so the unhashed requirements.txt must stay free of hashes.
        self.assertNotIn("--hash", (DEVICE_DIR / "requirements.txt").read_text(encoding="utf-8"))

    def test_image_copies_every_root_module(self):
        # The Dockerfile copies an explicit file list; a new module that is not
        # listed ships as an ImportError at container start. vision_capture.py
        # is imported lazily by build_plugins, so its absence would only show up
        # when the card is enabled — i.e. in production.
        dockerfile = (DEVICE_DIR / "Dockerfile").read_text(encoding="utf-8")
        copies = " ".join(line for line in dockerfile.splitlines()
                          if line.strip().startswith("COPY "))
        for module in sorted(path.name for path in DEVICE_DIR.glob("*.py")):
            self.assertIn(module, copies, f"{module} must be COPYed into the image")

    def test_service_fragment_declares_discovery_server(self):
        # Measured 2026-11-26: without ROS_DISCOVERY_SERVER the driver registers
        # over HTTP and looks healthy while every robot-domain topic stays silent
        # (no camera frames, no microphone, no live joints). The deployed
        # container carried it by hand; the fragment must carry it for every A3.
        fragment = yaml.safe_load(
            (DEVICE_DIR / "deploy" / "service.yml").read_text(encoding="utf-8"))
        env = fragment["agibot-a3"]["environment"]
        entry = next((item for item in env
                      if str(item).startswith("ROS_DISCOVERY_SERVER=")), None)
        self.assertEqual(entry,
                         "ROS_DISCOVERY_SERVER=10.42.10.10:11811;10.42.10.12:11811")

    def test_host_relay_uses_materialized_constrained_profile(self):
        script = (DEVICE_DIR / "jazzy_relay.sh").read_text(encoding="utf-8")
        self.assertIn("HOST_PROFILE=$ROOT/dds-profile.xml", script)
        self.assertIn("cp /work/agibot/A3/dds-profile.xml \"$HOST_PROFILE\"", script)
        self.assertIn("export FASTRTPS_DEFAULT_PROFILES_FILE=/opt/phanthy-motus/data/a3-relay/dds-profile.xml", script)

    def test_core_bridge_does_not_create_parent_domain_42_node(self):
        class FakeBridge:
            def __init__(self):
                self.subscriptions = []

            def start(self):
                pass

            def stop(self):
                pass

            def publish(self, topic, msg, msg_type):
                pass

            def subscribe(self, topic, msg_type, callback, qos):
                self.subscriptions.append(topic)
                return object()

            def unsubscribe(self, subscription):
                pass

        config = json.loads(json.dumps(BASE_CONFIG))
        config["ros"]["core_bridge"] = True
        config["plugins"] = FULL_PLUGINS
        ros2 = FakeROS2()
        with patch.object(device, "CoreBridge", FakeBridge):
            plugins, _ = build_bundle_plugins(config, ros2=ros2)
        self.assertEqual(ros2.executor_core.nodes, [])
        nodes = next(iter(plugins.values())).nodes
        self.assertIsNone(nodes.core._node)
        nodes.core.create_subscription(FakeMsg, "/test_ns/mic/audio", lambda _msg: None, 5)
        self.assertIn("/test_ns/mic/audio", nodes.core_bridge.subscriptions)
        nodes.close()

    def test_driver_bundle_accepts_named_plugin_mapping(self):
        config = json.loads(json.dumps(BASE_CONFIG))
        config["plugins"] = {"joints": {"enabled": True}}
        plugins, _ = build_bundle_plugins(config)

        bundle = DriverBundle(plugins)
        self.assertEqual(len(bundle.plugins), 1)
        self.assertIs(bundle.plugins[0], plugins["joints"])
        self.assertTrue(bundle.get_all_tools())

    def test_tool_names_and_types_match_driver_yaml(self):
        config = json.loads(json.dumps(BASE_CONFIG))
        config["plugins"] = FULL_PLUGINS
        plugins, _ = build_bundle_plugins(config)
        by_name = {d["name"]: d["type"] for d in tool_definitions(plugins)}
        expected = load_driver_yaml_cards()
        # Legacy test configuration enables the multiplexed compatibility card;
        # production config uses the ext_camera card instead.
        expected.pop("camera", None)
        if "camera" in by_name:
            by_name.pop("camera")
        self.assertEqual(set(by_name), set(expected), "tool inventory must match driver.yaml cards exactly")
        for name, expected_type in expected.items():
            self.assertEqual(by_name[name], expected_type, f"tool '{name}' type mismatch")

    def test_no_duplicate_tool_names(self):
        config = json.loads(json.dumps(BASE_CONFIG))
        config["plugins"] = FULL_PLUGINS
        plugins, _ = build_bundle_plugins(config)
        names = [d["name"] for d in tool_definitions(plugins)]
        self.assertEqual(len(names), len(set(names)), "tool names must be unique")

    def test_advanced_modules_gated_by_config(self):
        config = json.loads(json.dumps(BASE_CONFIG))
        config["plugins"] = dict(FULL_PLUGINS, controlled_spatial={"enabled": False},
                                 spatial_map={"enabled": False},
                                 auto_charging={"enabled": False})
        plugins, _ = build_bundle_plugins(config)
        names = {d["name"] for d in tool_definitions(plugins)}
        for gated in ("controlled_spatial", "spatial_map", "auto_charging"):
            self.assertNotIn(gated, names)

    def test_actuator_tools_are_typed_actuator(self):
        config = json.loads(json.dumps(BASE_CONFIG))
        config["plugins"] = FULL_PLUGINS
        plugins, _ = build_bundle_plugins(config)
        by_name = {d["name"]: d["type"] for d in tool_definitions(plugins)}
        expected_actuators = {
            "mc_mode", "loco", "arm_control", "hand_control", "head_control",
            "waist_control", "motion_play", "tts", "speaker",
            "face_play", "controlled_spatial", "spatial_map", "auto_charging",
            "vision_capture",
        }
        for name in expected_actuators:
            self.assertEqual(by_name[name], "actuator", f"'{name}' must be an actuator tool")

    def test_legacy_audio_config_sets_the_speaker_volume_limit(self):
        # The legacy block carries the volume limit over, but not the card's own
        # gate: an absent `plugins.speaker` means off, like every other card.
        for speaker_config, expected_limit in (
            ({}, None),
            ({"speaker": {"enabled": True}}, 35),
            ({"speaker": {"enabled": True, "max_volume": 45}}, 45),
            ({"speaker": {"enabled": False}}, None),
        ):
            with self.subTest(speaker_config=speaker_config):
                config = dict(BASE_CONFIG, plugins={
                    "audio": {"enabled": True, "max_volume": 35}, **speaker_config,
                })
                plugins, _ = build_bundle_plugins(config)
                self.assertNotIn("audio", plugins)
                if expected_limit is None:
                    self.assertNotIn("speaker", plugins)
                else:
                    self.assertEqual(plugins["speaker"].max_volume, expected_limit)

    def test_sensor_and_resource_tools_carry_expected_types(self):
        config = json.loads(json.dumps(BASE_CONFIG))
        config["plugins"] = FULL_PLUGINS
        plugins, _ = build_bundle_plugins(config)
        by_name = {d["name"]: d["type"] for d in tool_definitions(plugins)}
        self.assertEqual(by_name["model"], "resource")
        for name in ("joints", "imu", "camera", "lidar_cloud", "battery", "estop"):
            self.assertEqual(by_name[name], "sensor", f"'{name}' must be a sensor tool")

    def test_pb_streams_withheld_without_wheel(self):
        config = json.loads(json.dumps(BASE_CONFIG))
        config["plugins"] = FULL_PLUGINS
        with patch.dict(sys.modules, {"aimdk.protocol.hal.bms": None}):
            plugins, _ = build_bundle_plugins(config)
        nodes = next(iter(plugins.values())).nodes
        for key in ("battery", "estop", "skill_status"):
            self.assertNotIn(key, nodes.streams)
        for name in ("battery", "estop"):
            plugin = find_plugin(plugins, name)
            self.assertFalse(plugin.has_stream, f"{name} must not claim a stream without the wheel")

    def test_wrapper_command_cards_visible_without_ros2_plugin_proto(self):
        with missing_ros_module("ros2_plugin_proto.msg"):
            config = json.loads(json.dumps(BASE_CONFIG))
            config["plugins"] = FULL_PLUGINS
            plugins, _ = build_bundle_plugins(config)
            names = {d["name"] for d in tool_definitions(plugins)}
            for hidden in ("loco", "waist_control"):
                self.assertNotIn(hidden, names,
                                 f"{hidden} must be withheld without ros2_plugin_proto")
            nodes = next(iter(plugins.values())).nodes
            self.assertFalse(nodes.wrapper_available)
            self.assertTrue(nodes.locomotion_pub is None)
            self.assertTrue(nodes.waist_pub is None)
            # non-wrapper cards all still present; face_play uses SkillPilot RPC now
            for name in ("mc_mode", "arm_control", "hand_control", "head_control",
                         "motion_play", "tts", "auto_charging", "face_play"):
                self.assertIn(name, names)

    def test_camera_streams_follow_config(self):
        config = json.loads(json.dumps(BASE_CONFIG))
        config["plugins"] = dict(FULL_PLUGINS, camera={
            "enabled": True, "streams": ["head_left_fisheye", "chest_front_d457_depth"]})
        plugins, _ = build_bundle_plugins(config)
        camera = find_plugin(plugins, "camera")
        self.assertEqual(list(camera.streams), ["camera_head_left_fisheye",
                                                "camera_chest_front_d457_depth"])

    def test_jazzy_relay_camera_subscriptions_use_media_executor(self):
        from unittest.mock import patch

        class InvalidHandle(Exception):
            pass

        class SpinningExecutor(FakeExecutor):
            """Spins like rclpy; the first step raises like a take on a destroyed sub."""
            def __init__(self, *args, **kwargs):
                super().__init__(*args, **kwargs)
                self.running, self.raised = True, False
                self.context = types.SimpleNamespace(ok=lambda: self.running)

            def spin_once(self, timeout_sec=None):
                if not self.raised:
                    self.raised = True
                    raise InvalidHandle("destruction was requested")
                time.sleep(0.005)

        config = json.loads(json.dumps(BASE_CONFIG))
        config["plugins"] = FULL_PLUGINS
        executors = types.ModuleType("rclpy.executors")
        executors.MultiThreadedExecutor = SpinningExecutor
        with tempfile.TemporaryDirectory() as temp_dir, \
                patch.dict(os.environ, {
                    "A3_JAZZY_RELAY": "1",
                    "A3_RELAY_CONTROL_FILE": str(Path(temp_dir) / "active_streams"),
                }), \
                patch.dict(sys.modules, {"rclpy.executors": executors}), \
                patch.object(sys.modules["rclpy"], "executors", executors, create=True):
            plugins, _ = build_bundle_plugins(config)
            nodes = next(iter(plugins.values())).nodes
            self.assertNotIn("/test_ns/camera_head_left_fisheye", {t for t, _ in nodes.media_robot.subscriptions})
            nodes.set_active_camera_streams({"head_left_fisheye"})
        try:
            media_topics = {topic for topic, _ in nodes.media_robot.subscriptions}
            robot_topics = {topic for topic, _ in nodes.robot.subscriptions}
            self.assertIn("/test_ns/camera_head_left_fisheye", media_topics)
            self.assertNotIn("/test_ns/camera_head_left_fisheye", robot_topics)

            destroyed_on = []
            destroy = nodes.media_robot.destroy_subscription
            nodes.media_robot.destroy_subscription = lambda sub: (
                destroyed_on.append(threading.current_thread().name), destroy(sub))[1]
            nodes.set_active_camera_streams(set())
            self.assertNotIn("/test_ns/camera_head_left_fisheye", {t for t, _ in nodes.media_robot.subscriptions})
            # Released on the spin thread, which survived the InvalidHandle step.
            self.assertEqual(destroyed_on, ["a3-media-ros-executor"])
            self.assertTrue(nodes._media_ros_thread.is_alive())
        finally:
            nodes._media_ros_executor.running = False
            nodes._media_ros_thread.join(1)

    def test_microphone_callbacks_do_not_share_the_reentrant_media_group(self):
        """HAL PCM arrives in bursts; re-entrant callbacks could reorder a burst
        before the recording tap stamps it, so the mic gets its own serial group."""
        config = json.loads(json.dumps(BASE_CONFIG))
        config["plugins"] = FULL_PLUGINS
        audio_msgs = types.SimpleNamespace(AudioCapture=FakeMsg, AudioPlayback=FakeMsg,
                                          AudioChunk=FakeMsg)
        with patch.dict(sys.modules, {"audio_msgs.msg": audio_msgs}):
            plugins, _ = build_bundle_plugins(config)
        nodes = next(iter(plugins.values())).nodes
        node = nodes.media_robot or nodes.robot
        group = node.callback_groups.get("/audiohal/audio/capture")
        self.assertIsNotNone(group)
        self.assertIs(group, nodes._audio_callback_group)
        self.assertIsNot(group, nodes._media_callback_group)

    def test_camera_rgb_stream_reencodes_to_jpeg_when_cv2_available(self):
        config = json.loads(json.dumps(BASE_CONFIG))
        config["plugins"] = FULL_PLUGINS
        plugins, _ = build_bundle_plugins(config)
        nodes = next(iter(plugins.values())).nodes

        try:
            import numpy as np  # noqa: F401
            import cv2  # noqa: F401
        except ImportError:
            self.skipTest("numpy/cv2 not installed on this host")

        import numpy as np
        nodes.set_active_camera_streams({"head_left_fisheye"})
        subs = {topic: cb for topic, cb in nodes.robot.subscriptions}
        rgb_cb = subs["/hal/head_left_fisheye_camera/rgb"]
        rgb_pub = nodes.core.publishers[f"/{nodes.namespace}/camera_head_left_fisheye"]

        import sensor_msgs.msg as sensor_msgs_real  # noqa: F401 — must be the stub

        h, w = 4, 6
        frame = bytes(bytearray(np.arange(h * w * 3, dtype=np.uint8)))
        msg = FakeMsg()
        msg.height, msg.width, msg.encoding, msg.data = h, w, "rgb8", frame
        rgb_cb(msg)
        self.assertTrue(rgb_pub.first_publish.wait(1), "timed out waiting for JPEG")
        self.assertEqual(len(rgb_pub.published), 1, "RGB frame must be re-encoded and published")
        out = rgb_pub.published[0]
        self.assertEqual(out.format, "jpeg")
        self.assertIsInstance(out.data, bytes)
        self.assertGreater(len(out.data), 0)

    def test_camera_bgr8_stream_encodes_to_jpeg_without_conversion(self):
        # Regression for the COLOR_BGR2BGR bug: "COLOR_BGR2BGR" is not an OpenCV
        # constant, so getattr raised and every bgr8 frame was silently dropped.
        # BGR is what cv2.imencode expects natively — no conversion needed.
        config = json.loads(json.dumps(BASE_CONFIG))
        config["plugins"] = FULL_PLUGINS
        plugins, _ = build_bundle_plugins(config)
        nodes = next(iter(plugins.values())).nodes

        try:
            import numpy as np  # noqa: F401
            import cv2  # noqa: F401
        except ImportError:
            self.skipTest("numpy/cv2 not installed on this host")

        nodes.set_active_camera_streams({"head_left_fisheye"})
        subs = {topic: cb for topic, cb in nodes.robot.subscriptions}
        rgb_cb = subs["/hal/head_left_fisheye_camera/rgb"]
        rgb_pub = nodes.core.publishers[f"/{nodes.namespace}/camera_head_left_fisheye"]

        h, w = 4, 6
        frame = bytes(bytearray(np.arange(h * w * 3, dtype=np.uint8)))
        msg = FakeMsg()
        msg.height, msg.width, msg.encoding, msg.data = h, w, "bgr8", frame
        rgb_cb(msg)
        self.assertTrue(rgb_pub.first_publish.wait(1), "timed out waiting for JPEG")
        self.assertEqual(len(rgb_pub.published), 1, "bgr8 frame must be encoded, not dropped")
        out = rgb_pub.published[0]
        self.assertEqual(out.format, "jpeg")
        self.assertGreater(len(out.data), 0)

    def test_camera_immediately_completed_encode_releases_stream(self):
        config = json.loads(json.dumps(BASE_CONFIG))
        config["plugins"] = FULL_PLUGINS
        plugins, _ = build_bundle_plugins(config)
        nodes = next(iter(plugins.values())).nodes
        nodes.set_active_camera_streams({"chest_front_d457_depth"})
        depth_cb = dict(nodes.robot.subscriptions)["/hal/chest_front_d457_camera/depth"]
        finished = Future()
        finished.set_result(None)
        with patch.object(nodes._media_executor, "submit", return_value=finished) as submit:
            for _ in range(2):
                caller = threading.Thread(target=depth_cb, args=(FakeMsg(),), daemon=True)
                caller.start()
                caller.join(timeout=1)
                self.assertFalse(caller.is_alive(), "camera callback deadlocked")
            self.assertEqual(submit.call_count, 2)
            self.assertNotIn("camera_chest_front_d457_depth", nodes._encoding_keys)

    def test_camera_depth_stream_zlib_compresses_uint16(self):
        config = json.loads(json.dumps(BASE_CONFIG))
        config["plugins"] = FULL_PLUGINS
        plugins, _ = build_bundle_plugins(config)
        nodes = next(iter(plugins.values())).nodes

        try:
            import numpy as np  # noqa: F401
        except ImportError:
            self.skipTest("numpy not installed on this host")

        import zlib
        nodes.set_active_camera_streams({"chest_front_d457_depth"})
        subs = {topic: cb for topic, cb in nodes.robot.subscriptions}
        depth_cb = subs["/hal/chest_front_d457_camera/depth"]
        depth_pub = nodes.core.publishers[f"/{nodes.namespace}/camera_chest_front_d457_depth"]

        import numpy as np
        h, w = 4, 6
        depth = np.arange(h * w, dtype=np.uint16)
        msg = FakeMsg()
        msg.height, msg.width, msg.encoding, msg.data = h, w, "16UC1", depth.tobytes()
        depth_cb(msg)
        self.assertTrue(depth_pub.first_publish.wait(1), "timed out waiting for depth frame")
        self.assertEqual(len(depth_pub.published), 1, "depth frame must be compressed and published")
        out = depth_pub.published[0]
        self.assertEqual(out.format, "16UC1; compressedDepth zlib")
        # image/depth-zlib is a fixed 640x480 payload: any other size is stretched.
        expected = device.a3_cameras.depth_to_contract(depth.reshape(h, w))
        self.assertEqual(zlib.decompress(out.data), np.ascontiguousarray(expected).tobytes())
        self.assertEqual(len(zlib.decompress(out.data)), 640 * 480 * 2)

    def test_camera_encoder_skips_unknown_encoding(self):
        config = json.loads(json.dumps(BASE_CONFIG))
        config["plugins"] = FULL_PLUGINS
        plugins, _ = build_bundle_plugins(config)
        nodes = next(iter(plugins.values())).nodes
        nodes.set_active_camera_streams({"head_left_fisheye"})
        subs = {topic: cb for topic, cb in nodes.robot.subscriptions}
        rgb_pub = nodes.core.publishers[f"/{nodes.namespace}/camera_head_left_fisheye"]

        try:
            import numpy as np  # noqa: F401
            import cv2  # noqa: F401
        except ImportError:
            self.skipTest("numpy/cv2 not installed on this host")

        msg = FakeMsg()
        msg.height, msg.width, msg.encoding, msg.data = 4, 6, "yuyv", bytes(4 * 6 * 3)
        subs["/hal/head_left_fisheye_camera/rgb"](msg)
        self.assertEqual(rgb_pub.published, [], "frames with unsupported encoding must be dropped")

    def test_joints_card_multiplexes_three_groups(self):
        config = json.loads(json.dumps(BASE_CONFIG))
        config["plugins"] = FULL_PLUGINS
        plugins, _ = build_bundle_plugins(config)
        joints = find_plugin(plugins, "joints")
        for group, robot_topic in (("arm", "/motion/control/arm_joint_state"),
                                   ("hand", "/motion/control/hand_joint_state"),
                                   ("neck", "/motion/control/neck_joint_state"),
                                   ("waist", "/motion/control/waist_joint_state")):
            result = joints.dispatch("query", {"group": group})
            self.assertEqual(result["robot_topic"], robot_topic)
        with self.assertRaises(ValueError):
            joints.dispatch("query", {"group": "tail"})

    def test_joints_info_keeps_aggregated_skeleton_topic(self):
        # info().topic_out is authoritative after placement and must remain the
        # aggregated skeleton stream; raw group streams stay metadata only.
        config = json.loads(json.dumps(BASE_CONFIG))
        config["plugins"] = FULL_PLUGINS
        plugins, _ = build_bundle_plugins(config)
        joints = find_plugin(plugins, "joints")
        for group, key in (("arm", "arm_state"), ("hand", "hand_state"),
                           ("neck", "neck_state"), ("waist", "waist_state")):
            result = joints.dispatch("info", {"group": group})
            self.assertEqual(result["topic_out"],
                             [{"topic": "/test_ns/state/joints", "format": "sensor/skeleton"}])
        # default (no group arg) → arm
        result = joints.dispatch("info", {})
        self.assertEqual(result["topic_out"],
                         [{"topic": "/test_ns/state/joints", "format": "sensor/skeleton"}])

    def test_camera_dispatch_accepts_every_advertised_stream(self):
        # Regression for the double-prefix bug: the schema enum advertises unprefixed
        # names (config.yaml plugins.camera.streams naming) while internal stream
        # keys carry the camera_ prefix — every advertised value plus the default
        # must resolve, or the card was unusable as shipped.
        config = json.loads(json.dumps(BASE_CONFIG))
        config["plugins"] = FULL_PLUGINS
        plugins, _ = build_bundle_plugins(config)
        camera = find_plugin(plugins, "camera")
        definition = camera.get_tool()
        enum = definition["inputSchema"]["properties"]["stream"]["enum"]
        self.assertEqual(enum, FULL_PLUGINS["camera"]["streams"])
        for name in enum:
            result = camera.dispatch("query", {"stream": name})
            self.assertEqual(result["robot_topic"], camera.streams[f"camera_{name}"]["robot_topic"])
        # default (no stream arg) resolves to the first configured stream
        default = camera.dispatch("query", {})
        first = camera.streams["camera_head_left_fisheye"]
        self.assertEqual(default["robot_topic"], first["robot_topic"])
        with self.assertRaises(ValueError):
            camera.dispatch("query", {"stream": "nope"})

    def test_camera_info_returns_selected_topic_out(self):
        config = json.loads(json.dumps(BASE_CONFIG))
        config["plugins"] = FULL_PLUGINS
        plugins, _ = build_bundle_plugins(config)
        camera = find_plugin(plugins, "camera")
        for name in ("chest_front_d457_depth", "head_left_fisheye"):
            result = camera.dispatch("info", {"stream": name})
            stream = camera.streams[f"camera_{name}"]
            self.assertEqual(result["topic_out"],
                             [{"topic": stream["topic"], "format": stream["format"]}])
        result = camera.dispatch("info", {})
        stream = camera.streams["camera_head_left_fisheye"]
        self.assertEqual(result["topic_out"][0]["topic"], stream["topic"])


# ---------------------------------------------------------------------------
# Lifecycle start/stop tests (canvas drags a card on/off — must stay inert)
# ---------------------------------------------------------------------------

class StartStopLifecycleTests(unittest.TestCase):
    def _assert_inert(self, plugin, tool_name, nodes):
        publishers_before = {
            topic: len(pub.published) for topic, pub in nodes.robot.publishers.items()
        }

        for action in ("start", "stop"):
            result = plugin.dispatch(action, {"_tool_name": tool_name})
            self.assertIsInstance(result, dict, f"{tool_name}.dispatch({action!r}) must return a dict")
            self.assertIn("state", result, f"{tool_name}.dispatch({action!r}) must report a state")

        for topic, pub in nodes.robot.publishers.items():
            self.assertEqual(
                len(pub.published), publishers_before[topic],
                f"{tool_name}'s start/stop must not publish to {topic}",
            )

    def test_non_mic_tools_handle_start_stop_without_side_effects(self):
        config = json.loads(json.dumps(BASE_CONFIG))
        config["plugins"] = FULL_PLUGINS
        # fresh transport per run so nothing was recorded outside the lifecycle calls
        plugins, transport = build_bundle_plugins(config)
        nodes = next(iter(plugins.values())).nodes
        for name, plugin in plugins.items():
            if name not in ("mic", "ext_mic"):  # MicLifecycleTests covers source switching.
                self._assert_inert(plugin, name, nodes)
        self.assertEqual(transport.calls, [], "start/stop must not issue any RPC")

        spatial_map = find_plugin(plugins, "spatial_map")
        result = spatial_map.dispatch("start", {"_tool_name": "spatial_map"})
        self.assertEqual(result["state"], "ready")
        self.assertEqual(spatial_map.dispatch("info", {})["state"], "ready")
        self.assertEqual(transport.calls, [], "card start must not issue any RPC")
        self.assertEqual(spatial_map.dispatch("stop", {}), {"state": "idle"})
        self.assertEqual(spatial_map.dispatch("info", {})["state"], "idle")

    def test_camera_activation_is_demand_driven_and_clears_stale_streams(self):
        from agibot.A3 import device

        with tempfile.TemporaryDirectory() as temp_dir:
            control_file = Path(temp_dir) / "active_streams"
            control_file.write_text("head_left_fisheye\nchest_front_d457_rgb\n", encoding="utf-8")
            previous_control = os.environ.get("A3_RELAY_CONTROL_FILE")
            previous_active = os.environ.get("A3_RELAY_ACTIVE_STREAMS")
            os.environ["A3_RELAY_CONTROL_FILE"] = str(control_file)
            os.environ["A3_RELAY_ACTIVE_STREAMS"] = ""
            try:
                device._ensure_relay_defaults()
                self.assertEqual(control_file.read_text(encoding="utf-8"), "")

                device._set_relay_stream("head_left_fisheye", True)
                device._set_relay_stream("chest_front_d457_rgb", True)
                self.assertEqual(
                    set(control_file.read_text(encoding="utf-8").splitlines()),
                    {"head_left_fisheye", "chest_front_d457_rgb"},
                )
                device._set_relay_stream("head_left_fisheye", False)
                self.assertEqual(
                    control_file.read_text(encoding="utf-8").splitlines(),
                    ["chest_front_d457_rgb"],
                )
            finally:
                if previous_control is None:
                    os.environ.pop("A3_RELAY_CONTROL_FILE", None)
                else:
                    os.environ["A3_RELAY_CONTROL_FILE"] = previous_control
                if previous_active is None:
                    os.environ.pop("A3_RELAY_ACTIVE_STREAMS", None)
                else:
                    os.environ["A3_RELAY_ACTIVE_STREAMS"] = previous_active

class RelayControlTests(unittest.TestCase):
    def test_camera_sync_preserves_non_camera_controls(self):
        with tempfile.TemporaryDirectory() as temp_dir:
            control = Path(temp_dir) / "active_streams"
            control.write_text("head_right_fisheye\nmap_cloud\nother_consumer\n")
            with patch.dict(os.environ, {"A3_RELAY_CONTROL_FILE": str(control)}):
                self.assertIsNone(device._sync_relay_streams({"head_left_fisheye"}))
                self.assertEqual(set(control.read_text().splitlines()),
                                 {"head_left_fisheye", "map_cloud", "other_consumer"})
                self.assertIsNone(device._sync_relay_streams(set()))
                self.assertEqual(set(control.read_text().splitlines()),
                                 {"map_cloud", "other_consumer"})
                device._set_relay_stream("head_left_fisheye", True)
                device._set_relay_stream("map_cloud", False)
                self.assertEqual(set(control.read_text().splitlines()),
                                 {"head_left_fisheye", "other_consumer"})

    def test_camera_sync_and_map_toggle_serialize_entire_update(self):
        for camera_first in (True, False):
            for enable_map in (True, False):
                with self.subTest(camera_first=camera_first, enable_map=enable_map), \
                        tempfile.TemporaryDirectory() as temp_dir:
                    control = Path(temp_dir) / "active_streams"
                    initial = {"head_right_fisheye"}
                    if not enable_map:
                        initial.add("map_cloud")
                    control.write_text("".join(f"{key}\n" for key in sorted(initial)))
                    replacing = threading.Event()
                    release = threading.Event()
                    second_started = threading.Event()
                    second_finished = threading.Event()
                    errors = []
                    replace = os.replace

                    def paused_replace(source, target):
                        if not replacing.is_set():
                            replacing.set()
                            if not release.wait(3):
                                raise RuntimeError("timed out releasing first writer")
                        return replace(source, target)

                    def sync_camera():
                        result = device._sync_relay_streams({"head_left_fisheye"})
                        if result is not None:
                            raise RuntimeError(result)

                    def toggle_map():
                        device._set_relay_stream("map_cloud", enable_map)

                    first, second = ((sync_camera, toggle_map) if camera_first
                                     else (toggle_map, sync_camera))

                    def run(operation, is_second=False):
                        if is_second:
                            second_started.set()
                        try:
                            operation()
                        except Exception as exc:
                            errors.append(exc)
                        finally:
                            if is_second:
                                second_finished.set()

                    with patch.dict(os.environ, {"A3_RELAY_CONTROL_FILE": str(control)}), \
                            patch.object(device.os, "replace", side_effect=paused_replace):
                        writer1 = threading.Thread(target=run, args=(first,), daemon=True)
                        writer2 = threading.Thread(target=run, args=(second, True), daemon=True)
                        writer1.start()
                        try:
                            self.assertTrue(replacing.wait(2))
                            writer2.start()
                            self.assertTrue(second_started.wait(2))
                            self.assertFalse(second_finished.wait(0.1),
                                             "second writer bypassed the control lock")
                        finally:
                            release.set()
                            writer1.join(3)
                            if writer2.ident is not None:
                                writer2.join(3)
                        self.assertFalse(writer1.is_alive())
                        self.assertFalse(writer2.is_alive())
                    self.assertEqual(errors, [])
                    expected = {"head_left_fisheye"}
                    if enable_map:
                        expected.add("map_cloud")
                    self.assertEqual(set(control.read_text().splitlines()), expected)


# ---------------------------------------------------------------------------
# vision_capture: latest-frame cache + snapshot card wiring
# ---------------------------------------------------------------------------

JPEG = b"\xff\xd8test-jpeg-payload\xff\xd9"


class VisionCaptureTests(unittest.TestCase):
    """The card reads `A3Nodes.latest_frames` (a LatestFrameCache); the cache is
    fed by BOTH camera paths (relay forward / in-container re-encode). Each half
    is pinned here so a refactor of either encoding path cannot silently starve
    snapshots."""

    KEY = "camera_chest_front_d457_rgb"

    def _build(self, output_dir, relay=False, camera_streams=None, ros2=None,
               **capture_cfg):
        config = json.loads(json.dumps(BASE_CONFIG))
        camera = dict(FULL_PLUGINS["camera"])
        if camera_streams is not None:
            camera["streams"] = list(camera_streams)
        config["plugins"] = dict(FULL_PLUGINS, camera=camera, vision_capture={
            "enabled": True, "output_dir": str(output_dir), **capture_cfg})
        if relay:
            executors = types.ModuleType("rclpy.executors")
            executors.MultiThreadedExecutor = FakeExecutor
            control = Path(output_dir) / "active_streams"
            with patch.dict(os.environ, {
                "A3_JAZZY_RELAY": "1",
                "A3_RELAY_CONTROL_FILE": str(control),
            }), \
                    patch.dict(sys.modules, {"rclpy.executors": executors}), \
                    patch.object(sys.modules["rclpy"], "executors", executors, create=True):
                plugins, _ = build_bundle_plugins(config, ros2=ros2)
        else:
            plugins, _ = build_bundle_plugins(config, ros2=ros2)
        return plugins, next(iter(plugins.values())).nodes

    def test_card_is_wired_and_gated_by_config(self):
        with tempfile.TemporaryDirectory() as temp_dir:
            plugins, nodes = self._build(temp_dir)
            find_plugin(plugins, "vision_capture")
            # The card declared the only stream it consumes, and the cache is
            # empty until a writer stores a frame.
            self.assertIn(self.KEY, nodes.latest_frames.registered_keys())
            self.assertIsNone(nodes.latest_frames.age(self.KEY))

            config = json.loads(json.dumps(BASE_CONFIG))
            config["plugins"] = dict(FULL_PLUGINS, vision_capture={"enabled": False})
            plugins, _ = build_bundle_plugins(config)
            names = {d["name"] for d in tool_definitions(plugins)}
            self.assertNotIn("vision_capture", names)

    def test_card_is_withheld_when_its_stream_is_not_selected(self):
        with tempfile.TemporaryDirectory() as temp_dir:
            plugins, nodes = self._build(temp_dir, camera_streams=["head_left_fisheye"])
        names = {d["name"] for d in tool_definitions(plugins)}
        self.assertNotIn("vision_capture", names)
        self.assertEqual(nodes.latest_frames.registered_keys(), ())

    def test_card_holds_the_core_executor_for_recording(self):
        # record_video subscribes camera + mic on the core domain; the card
        # only gets there if build_plugins hands over executor_core.  A3's
        # runtime initialises named contexts and never the default one, so
        # the recording node must hang off this executor's context too.
        ros2 = FakeROS2()
        with tempfile.TemporaryDirectory() as temp_dir:
            plugins, _ = self._build(temp_dir, ros2=ros2)
        card = find_plugin(plugins, "vision_capture")
        self.assertIs(card._executor, ros2.executor_core)
        self.assertIs(ros2.executor_core.context, ros2.ctx_core)

    def test_capture_reads_the_cache_and_writes_jpeg(self):
        with tempfile.TemporaryDirectory() as temp_dir:
            plugins, nodes = self._build(temp_dir)
            card = find_plugin(plugins, "vision_capture")

            # No frame yet: the card must answer, not hang or invent a photo.
            empty = card.dispatch("capture_photo", {})
            self.assertEqual(empty["code"], "CAMERA_UNAVAILABLE")

            self.assertTrue(nodes.latest_frames.put(self.KEY, JPEG))
            saved = card.dispatch("capture_photo", {"image_name": "smoke"})
            self.assertTrue(saved["ok"], saved)
            self.assertEqual(saved["filename"], "smoke.jpg")
            self.assertEqual(
                (Path(temp_dir) / "photos" / "smoke.jpg").read_bytes(), JPEG)
            self.assertGreaterEqual(saved["frame_age_s"], 0.0)
            listed = card.dispatch("list", {})
            self.assertEqual([f["filename"] for f in listed["files"]], ["smoke.jpg"])

    def test_relay_callback_stashes_compressed_frame(self):
        with tempfile.TemporaryDirectory() as temp_dir:
            plugins, nodes = self._build(temp_dir, relay=True)
            nodes.set_active_camera_streams({"chest_front_d457_rgb"})
            subs = {topic: cb for topic, cb in nodes.media_robot.subscriptions}
            callback = subs["/test_ns/camera_chest_front_d457_rgb"]
            pub = nodes.core.publishers["/test_ns/camera_chest_front_d457_rgb"]

            # rclpy deserializes CompressedImage.uint8[] as array('B') — the
            # shape the host relay subscription really delivers.
            msg = FakeMsg()
            msg.data = array.array("B", JPEG)
            callback(msg)

            frame = nodes.latest_frames.get(self.KEY, 60)
            self.assertIsNotNone(frame)
            self.assertEqual(frame.data, JPEG)
            self.assertIsInstance(frame.data, bytes)
            self.assertGreaterEqual(frame.age_s, 0.0)
            # relay path still forwards the untouched frame to the core domain
            self.assertIs(pub.published[-1], msg)

            # The card must be able to save straight from that cache entry.
            card = find_plugin(plugins, "vision_capture")
            saved = card.dispatch("capture_photo", {"image_name": "relay"})
            self.assertTrue(saved["ok"], saved)

            # bytes payloads (e.g. a locally built CompressedImage) work too.
            plain = FakeMsg()
            plain.data = JPEG
            callback(plain)
            self.assertEqual(nodes.latest_frames.get(self.KEY, 60).data, JPEG)

    def test_reencode_path_stashes_encoded_output(self):
        with tempfile.TemporaryDirectory() as temp_dir:
            plugins, nodes = self._build(temp_dir)
        pub = nodes.core.publishers[f"/test_ns/{self.KEY}"]
        out = FakeMsg()
        out.data = JPEG
        nodes._encode_and_publish_frame(lambda _msg: out, FakeMsg(), pub,
                                        "/hal/chest_front_d457_rgb/rgb", self.KEY)
        self.assertEqual(nodes.latest_frames.get(self.KEY, 60).data, JPEG)

        # Non-bytes payloads (no JPEG in hand) must not poison the cache: the
        # previous good frame survives.
        list_out = FakeMsg()
        list_out.data = [0xFF, 0xD8]
        nodes._encode_and_publish_frame(lambda _msg: list_out, FakeMsg(), pub,
                                        "/hal/chest_front_d457_rgb/rgb", self.KEY)
        self.assertEqual(nodes.latest_frames.get(self.KEY, 60).data, JPEG)

        # Encoder errors keep the previous good frame available.
        def boom(_msg):
            raise RuntimeError("encode failed")
        nodes._encode_and_publish_frame(boom, FakeMsg(), pub,
                                        "/hal/chest_front_d457_rgb/rgb", self.KEY)
        self.assertEqual(nodes.latest_frames.get(self.KEY, 60).data, JPEG)

        # Streams nobody registered are not copied into the cache.
        nodes.latest_frames.put("camera_head_left_fisheye", JPEG)
        self.assertIsNone(nodes.latest_frames.age("camera_head_left_fisheye"))


class MicLifecycleTests(unittest.TestCase):
    def setUp(self):
        config = json.loads(json.dumps(BASE_CONFIG))
        config["plugins"] = {key: {"enabled": True} for key in ("mic", "ext_mic", "interaction")}
        audio = types.SimpleNamespace(AudioCapture=FakeMsg, AudioPlayback=FakeMsg, AudioChunk=FakeMsg)
        with patch.dict(sys.modules, {"audio_msgs.msg": audio}):
            self.plugins, self.transport = build_bundle_plugins(config)
        self.mic = self.plugins["mic"]
        self.ext = self.plugins["ext_mic"]
        self.nodes = self.mic.nodes
        self.source = 0

        def hal(url, service):
            if service.endswith("/SetMicSourceRequest"):
                self.source = self.transport.calls[-1][1]["mic_source"]
            self.hal_frame()
            return {"header": {"code": "0"}, "mic_source": self.source}

        self.transport.handler = hal

    def hal_frame(self, source=None):
        # The live HDU keeps streaming the selected input; stand in for one frame.
        source = self.source if source is None else source
        self.nodes._note_source_frame(("mic", "ext_mic")[int(source)])

    def test_boot_and_discovery_do_not_select_a_source(self):
        self.assertNotIn("interaction", {d["name"] for d in tool_definitions(self.plugins)})
        self.assertNotIn("interaction", load_driver_yaml_cards())
        for card in (self.mic, self.ext):
            card.start()
            self.assertEqual(card.dispatch("info", {})["state"], "idle")
        self.assertEqual(len(self.transport.calls), 1)
        self.assertEqual(self.transport.calls[0][1], {"enable_voice": False})

    def test_disabled_takeover_has_no_boot_rpc(self):
        self.nodes.config["disable_builtin_voice"] = False
        self.ext.start()
        self.mic.start()
        self.assertEqual(self.transport.calls, [])

    def test_switch_release_retry_and_duplicate_start(self):
        arg = {"instance_id": "a"}
        self.assertEqual(self.ext.dispatch("start", arg)["state"], "running")
        self.assertEqual(self.source, 1)
        (url, body), = self.transport.calls_to("HalAudioService", "SetMicSourceRequest")
        self.assertIn("10.42.10.10:56666", url)
        self.assertEqual(body["mic_source"], 1)
        count = len(self.transport.calls)
        self.ext.dispatch("start", arg)
        self.ext.dispatch("stop", {"instance_id": "stale"})
        self.mic.dispatch("stop", {})
        self.assertEqual(self.mic.dispatch("start", {}),
                         {"state": "error", "message": "不能同时启用内外置麦"})
        self.assertEqual(len(self.transport.calls), count)
        self.ext.dispatch("stop", arg)
        self.assertEqual(self.mic.dispatch("start", {})["state"], "running")
        self.assertEqual(self.source, 0)
        self.mic.stop()
        self.assertEqual(self.ext.dispatch("start", {})["state"], "running")

    def test_already_selected_and_multiple_instances(self):
        for name in ("a", "b"):
            self.assertEqual(self.mic.dispatch("start", {"instance_id": name})["state"], "running")
        self.assertFalse(self.transport.calls_to("HalAudioService", "SetMicSourceRequest"))
        self.mic.dispatch("stop", {"instance_id": "a"})
        self.assertEqual(self.mic.dispatch("info", {"instance_id": "a"})["state"], "idle")
        self.assertEqual(self.mic.dispatch("info", {"instance_id": "b"})["state"], "running")
        self.assertEqual(self.ext.dispatch("start", {})["state"], "error")
        self.mic.dispatch("stop", {"instance_id": "b"})
        self.assertEqual(self.ext.dispatch("start", {})["state"], "running")

    def test_wrapped_source_and_missing_source(self):
        self.transport.handler = lambda *_: (self.hal_frame(1), {"data": {"mic_source": "1"}})[1]
        self.assertEqual(self.ext.dispatch("start", {})["state"], "running")
        self.ext.dispatch("stop", {})
        self.transport.handler = lambda *_: {"header": {"code": "0"}}
        self.assertEqual(self.ext.dispatch("start", {})["state"], "error")

    def test_ext_mic_without_usb_receiver_fails_and_restores_source(self):
        # The HDU reads back mic_source=1 with no receiver attached, but the
        # stream keeps the array layout. ext_mic must not claim to run then.
        self.nodes._source_detect_s = 0.05
        self.hal_frame = lambda source=None: self.nodes._note_source_frame("mic")
        result = self.ext.dispatch("start", {"instance_id": "a"})
        self.assertEqual(result["state"], "error")
        self.assertIn("未检测到外置麦克风", result["message"])
        self.assertFalse(result["detected"])
        sets = [body["mic_source"] for _, body in
                self.transport.calls_to("HalAudioService", "SetMicSourceRequest")]
        self.assertEqual(sets, [1, 0])  # switched, then put back for whoever had it
        self.assertEqual(self.source, 0)
        self.assertEqual(self.ext.dispatch("info", {})["state"], "idle")
        self.assertIsNone(self.nodes._mic_key)
        self.assertEqual(self.mic.dispatch("start", {})["state"], "running")

    def test_info_reports_whether_the_microphone_is_streaming(self):
        self.assertFalse(self.ext.dispatch("info", {})["detected"])
        self.assertEqual(self.ext.dispatch("start", {})["state"], "running")
        self.assertTrue(self.ext.dispatch("info", {})["detected"])

    def test_capture_frames_mark_their_layout_as_detected(self):
        n = self.nodes
        info = types.SimpleNamespace(channels=2, sample_rate=16000, sample_format="S16LE", coding_format="PCM")
        msg = types.SimpleNamespace(mic_channels=1, ref_channels=1, info=info, data=bytes(64))
        with patch.object(n, "_queue_audio_payload"):
            n._publish_audio(msg)
        self.assertTrue(n.source_detected("ext_mic"))
        self.assertFalse(n.source_detected("mic"))

    def test_concurrent_starts_have_one_owner(self):
        barrier = threading.Barrier(2)
        results = {}

        def attempt(card):
            barrier.wait(timeout=2)
            results[card.key] = card.dispatch("start", {})

        threads = [threading.Thread(target=attempt, args=(c,)) for c in (self.mic, self.ext)]
        for thread in threads:
            thread.start()
        for thread in threads:
            thread.join(3)
        self.assertCountEqual([r["state"] for r in results.values()], ["running", "error"])
        self.assertEqual(results[("mic", "ext_mic")[self.source]]["state"], "running")
        self.assertIn({"state": "error", "message": "不能同时启用内外置麦"}, results.values())

    def test_rejection_or_failed_readback_never_claims_mic(self):
        with patch.object(self.nodes.rpc, "set_mic_source", side_effect=RuntimeError("offline")):
            self.assertIn("offline", self.ext.dispatch("start", {})["message"])
        with patch.object(self.nodes.rpc, "set_mic_source", return_value={}):
            self.assertEqual(self.ext.dispatch("start", {})["state"], "error")
        self.assertEqual(self.mic.dispatch("start", {})["state"], "running")

    def test_only_live_session_publishes_and_info_matches_card(self):
        n = self.nodes
        n._audio_threads.update(mic=object(), ext_mic=object())
        pub = n._audio_publishers["ext_mic"]
        for value in (1, 2):
            self.ext.dispatch("start", {})
            info = self.ext.dispatch("info", {})
            self.assertEqual(info["topic_out"], self.ext.get_tool()["topic_out"])
            n._queue_audio_payload(pub, "ext_mic", bytes([value]) * 1024)
            n._queue_audio_payload(n._audio_publishers["mic"], "mic", bytes(1024))
            if value == 1:
                self.ext.dispatch("stop", {})
        self.assertTrue(n._audio_queues["mic"].empty())
        q = n._audio_queues["ext_mic"]
        with patch.object(q, "get", side_effect=[q.get_nowait(), q.get_nowait()]):
            with self.assertRaises(StopIteration):
                n._audio_pump("ext_mic")
        (output,) = pub.published
        self.assertEqual(bytes(output.data), bytes([2]) * 1024)

    def test_stop_drops_partial_frames_and_preserves_recording(self):
        n = self.nodes
        tap = n.register_audio_tap()
        n._audio_threads.update(mic=object(), ext_mic=object())
        for stamp, card in enumerate((self.mic, self.ext, self.mic), 1):
            frame = bytes([stamp]) * 256
            card.dispatch("start", {})
            n._queue_audio_payload(object(), card.key, frame, stamp)
            self.assertEqual(tap.get_nowait(), (stamp, frame))
            self.assertEqual(n._audio_buffers[card.key], frame)
            card.dispatch("stop", {})
            n._queue_audio_payload(object(), card.key, frame, stamp)
            self.assertEqual(tap.get_nowait(), (stamp, frame))
            self.assertFalse(n._audio_buffers[card.key])
        n.unregister_audio_tap(tap)


class AudioTapTests(unittest.TestCase):
    """The recorder's in-process tap delivers paced PCM and unregisters cleanly."""

    def setUp(self):
        config = json.loads(json.dumps(BASE_CONFIG))
        config["plugins"] = FULL_PLUGINS
        self.plugins, _ = build_bundle_plugins(config)
        self.nodes = next(iter(self.plugins.values())).nodes

    def test_tap_receives_frames_and_unregisters(self):
        tap = self.nodes.register_audio_tap()
        frame = b"\x00\x01" * 512  # 32 ms at 16 kHz
        self.nodes._fanout_audio_tap(123456789, frame)
        self.assertEqual(tap.get_nowait(), (123456789, frame))
        self.nodes.unregister_audio_tap(tap)
        self.nodes._fanout_audio_tap(1, b"after-unregister")
        self.assertTrue(tap.empty())

    def test_tap_carries_the_capture_stamp_not_the_wall_clock(self):
        # The recorder lines audio up with the camera by capture time; a tap
        # stamped with time.time_ns() would put them on different clocks.
        class Publisher:
            def publish(self, _msg):
                pass

        tap = self.nodes.register_audio_tap()
        frame = b"\x00\x01" * 16
        self.nodes._queue_audio_payload(Publisher(), "mic", frame, 987654321)
        self.assertEqual(tap.get_nowait(), (987654321, frame))
        self.nodes.unregister_audio_tap(tap)

    def test_capture_stamp_reads_audio_capture_stamps(self):
        class Stamps:
            sec = 12
            nanosec = 345

        class Message:
            stamps = Stamps()

        self.assertEqual(self.nodes._capture_stamp_ns(Message()), 12_000_000_345)
        self.assertIsNone(self.nodes._capture_stamp_ns(object()))


# ---------------------------------------------------------------------------
# RPC payload / publisher dispatch tests
# ---------------------------------------------------------------------------

class SpeakerVolumeTests(unittest.TestCase):
    def setUp(self):
        self.transport = RecordingTransport()
        self.rpc = device.A3Rpc(BASE_CONFIG, self.transport)
        plugin = device.SpeakerPlugin(types.SimpleNamespace(rpc=self.rpc), max_volume=40)
        self.bundle = DriverBundle([plugin])

    def call(self, action, **args):
        return self.bundle.dispatch("speaker", {"action": action, **args})

    def volume_state(self, **fields):
        self.transport.responses["HalAudioService/GetAudioVolume"] = fields

    def test_repeated_mute_then_unmute_restores_original_level(self):
        self.volume_state(audio_volume=23, is_mute=False)
        # SetAudioVolume's documented success reply has is_success=false.
        self.transport.responses["HalAudioService/SetAudioVolume"] = {
            "header": {"code": "0"}, "is_success": False}
        self.assertIs(self.call("mute")["is_mute"], True)
        self.volume_state(isMute=True)  # protobuf omits a zero audio_volume
        self.call("mute")
        self.assertEqual(self.call("unmute")["audio_volume"], 23)
        self.volume_state(audioVolume=17)  # e.g. a later panel adjustment
        self.assertEqual(self.call("unmute"), self.call("get_volume"))
        writes = self.transport.calls_to("HalAudioService", "SetAudioVolume")
        self.assertEqual([body for _, body in writes], [
            {"audio_volume": level, "is_mute": muted, "type": "SPEAKRE_BUILT_IN"}
            for level, muted in [(0, True), (0, True), (23, False)]])

    def test_repeated_mute_keeps_first_snapshot_even_if_muted_level_is_nonzero(self):
        for original_level in (0, 23):
            with self.subTest(original_level=original_level):
                self.volume_state(audio_volume=original_level, is_mute=False)
                self.call("mute")
                self.volume_state(audio_volume=11, is_mute=True)
                self.call("mute")
                self.assertEqual(self.call("unmute")["audio_volume"], original_level)

    def test_default_protobuf_volume_is_unmuted_zero(self):
        # AimDK VolumeResponse omits default scalars from protobuf JSON.
        self.volume_state(header={})
        self.assertEqual(self.call("unmute"), {"header": {}})
        self.assertFalse(self.transport.calls_to("HalAudioService", "SetAudioVolume"))
        self.transport.responses["HalAudioService/SetAudioVolume"] = {}
        self.assertEqual(self.call("set_volume", volume=0)["confirmed_by"], "GetAudioVolume")
        for bad in ({}, {"header": {}, "error": "unrelated reply"}, {"type": False}):
            with self.subTest(reply=bad):
                self.volume_state(**bad)
                with self.assertRaises(device.RpcError):
                    self.call("set_volume", volume=0)

    def test_unmute_without_a_snapshot_restores_the_configured_ceiling(self):
        # `_restore_volume` is in memory only, so a driver restart while muted
        # loses it. A level the device still reports is honoured (an outside mute
        # kept it); a reported 0 is this card's own mute, and honouring that would
        # unmute into silence and report success -- so the ceiling wins there.
        for reported, expected in ((0, 40), (15, 15), (95, 40)):
            with self.subTest(reported=reported):
                self.volume_state(audio_volume=reported, is_mute=True)
                self.assertEqual(self.call("unmute")["audio_volume"], expected)
        # With a snapshot, the saved level wins and the cap still applies.
        self.volume_state(audio_volume=86, is_mute=False)
        self.call("mute")
        self.volume_state(audio_volume=0, is_mute=True)
        self.assertEqual(self.call("unmute")["audio_volume"], 40)
        self.volume_state(audio_volume=31, is_mute=False)
        self.call("mute")
        self.volume_state(audio_volume=0, is_mute=True)
        self.assertEqual(self.call("unmute")["audio_volume"], 31)

    def test_set_volume_forgets_old_restore_level_only_on_success(self):
        self.volume_state(audio_volume=18)
        self.call("mute")
        self.volume_state(is_mute=True)
        self.transport.responses["HalAudioService/SetAudioVolume"] = {"header": {"code": 2, "msg": "busy"}}
        with self.assertRaisesRegex(device.RpcError, "busy"):
            self.call("set_volume", volume=27)
        del self.transport.responses["HalAudioService/SetAudioVolume"]
        self.assertEqual(self.call("unmute")["audio_volume"], 18)
        self.volume_state(audio_volume=18)
        self.call("mute")
        self.call("set_volume", volume="27")
        self.volume_state(is_mute=True)  # a new mute outside this driver
        # It reported no level, so the configured ceiling is the only audible
        # answer; a mute that kept its level is honoured instead.
        self.assertEqual(self.call("unmute")["audio_volume"], 40)
        self.volume_state(audio_volume=22, is_mute=True)
        self.assertEqual(self.call("unmute")["audio_volume"], 22)

    def test_unavailable_snapshot_still_allows_mute(self):
        self.volume_state(header={"code": 5, "msg": "query unavailable"})
        self.assertEqual(self.call("mute")["audio_volume"], 0)
        with self.assertRaisesRegex(device.RpcError, "GetAudioVolume"):
            self.call("unmute")
        self.assertEqual(len(self.transport.calls_to("HalAudioService", "SetAudioVolume")), 1)

    def test_invalid_volume_never_writes(self):
        for args in ({}, {"volume": True}, {"volume": 2.5}, {"volume": -1}, {"volume": 41}):
            with self.subTest(args=args), self.assertRaisesRegex(ValueError, "volume"):
                self.call("set_volume", **args)
        self.assertFalse(self.transport.calls)

    def test_speaker_does_not_list_files_it_cannot_play(self):
        # `list` belongs to `tts`, which is what plays those files (see
        # test_resource_list_actions_per_play_card) -- the speaker card only
        # takes a PCM stream.
        with self.assertRaisesRegex(ValueError, "speaker: unknown action"):
            self.call("list")
        self.assertEqual(self.transport.calls, [])

    def test_canvas_exposes_stream_input_and_volume_actions(self):
        tool, = self.bundle.get_all_tools()
        self.assertEqual(tool["name"], "speaker")
        self.assertEqual(tool["topic_in"], [{"format": "audio/pcm-16k"}])
        schema = tool["inputSchema"]
        actions = {"get_volume", "set_volume", "mute", "unmute"}
        self.assertEqual(set(schema["properties"]["action"]["enum"]), actions)
        self.assertEqual(set(schema["x-action-params"]), actions)
        self.assertEqual(set(schema["properties"]), {"action", "input_topic", "volume"})
        self.assertEqual(schema["x-action-params"]["set_volume"]["params"], ["volume"])

    def test_old_audio_tool_and_stop_play_are_unavailable(self):
        for action in ("play", "stop_play", "set_volume"):
            self.assertIsNone(self.bundle.dispatch("audio", {"action": action}))
        with self.assertRaisesRegex(ValueError, "speaker: unknown action"):
            self.call("stop_play")
        self.assertEqual(self.transport.calls, [])

    @staticmethod
    def http_reply(status, body):
        from requests import Response
        reply = Response()
        reply.status_code = status
        reply._content = body
        return reply

    def test_empty_volume_write_is_verified_once_without_replaying(self):
        self.rpc.transport = None
        for status, body in ((200, b" \n"), (204, b"")):
            replies = [self.http_reply(200, b'{"audio_volume":22}'), self.http_reply(status, body),
                       self.http_reply(200, b'{"isMute":true}')]
            with self.subTest(status=status), patch("requests.post", side_effect=replies) as post:
                result = self.call("mute")
                self.assertEqual(result["confirmed_by"], "GetAudioVolume")
                self.assertEqual([call.args[0].rsplit("/", 1)[1] for call in post.call_args_list],
                                 ["GetAudioVolume", "SetAudioVolume", "GetAudioVolume"])

    def test_empty_ack_cannot_hide_a_failed_or_unrelated_readback(self):
        self.rpc.transport = None
        for readback in (b'{"audio_volume":5}', b'{"audio_volume":28,"type":"SPEAKER_BLUETOOTH"}',
                         b'{"error":"unavailable","data":{"audio_volume":28}}',
                         b'{"header":{"code":"0"}}', b"", b"not JSON"):
            replies = [self.http_reply(204, b""), self.http_reply(200, readback)]
            with self.subTest(readback=readback), patch("requests.post", side_effect=replies) as post:
                with self.assertRaisesRegex(device.RpcError, "SetAudioVolume.*HTTP 204.*GetAudioVolume"):
                    self.call("set_volume", volume=28)
                self.assertEqual(post.call_count, 2)

    def test_http_diagnostics_preserve_endpoint_and_status(self):
        self.rpc.transport = None
        for status, body, message in ((400, b"invalid enum", "HTTP 400.*invalid enum"),
                                      (503, b'{"header":{"code":"0"}}', "HTTP 503"),
                                      (200, b"<html>wrong service</html>", "HTTP 200.*expected JSON")):
            with self.subTest(status=status), patch("requests.post", return_value=self.http_reply(status, body)) as post:
                with self.assertRaisesRegex(device.RpcError, "56666/rpc/.*SetAudioVolume.*" + message):
                    self.call("set_volume", volume=28)
                post.assert_called_once()
        for body in (b'{"error":"unknown method"}', b'{"header":{},"error":"unknown method"}'):
            with self.subTest(body=body), patch("requests.post", return_value=self.http_reply(200, body)) as post:
                with self.assertRaisesRegex(device.RpcError, "SetAudioVolume.*unknown method"):
                    self.call("set_volume", volume=28)
                post.assert_called_once()


class RpcHttpClassificationTests(unittest.TestCase):
    """Every RPC gets the same diagnosis, not just the audio ones.

    The field report behind this ("Expecting value: line 1 column 1") was
    `requests`' JSON decoder reacting to an empty 2xx body. The volume write is
    where it was noticed; the other RPCs post to the same vendor HTTP layer, so
    the classification belongs in `RpcClient.call`, not at the call site.
    """

    def setUp(self):
        self.rpc = device.A3Rpc(BASE_CONFIG, None)

    @staticmethod
    def reply(status, body):
        from requests import Response
        reply = Response()
        reply.status_code = status
        reply._content = body
        return reply

    def test_non_audio_rpcs_report_the_endpoint_and_status(self):
        calls = {
            "GetResourceList": lambda: self.rpc.list_resources("motion"),
            "GetAction": lambda: self.rpc.get_action(),
            "PlayTTS": lambda: self.rpc.play_tts("hello"),
        }
        cases = ((502, b"<html>bad gateway</html>", "HTTP 502.*bad gateway"),
                 (200, b"", "HTTP 200.*empty response"),
                 (200, b"not json", "HTTP 200.*expected JSON"),
                 (200, b"[1, 2]", "expected a JSON object"))
        for method, call in calls.items():
            for status, body, message in cases:
                with self.subTest(method=method, status=status):
                    with patch("requests.post", return_value=self.reply(status, body)):
                        with self.assertRaisesRegex(device.RpcError, f"{method}.*{message}"):
                            call()

    def test_a_transport_failure_is_not_a_vendor_rejection(self):
        import requests
        with patch("requests.post", side_effect=requests.ConnectionError("MDU unreachable")):
            with self.assertRaisesRegex(device.RpcTransportError, "GetAction.*MDU unreachable"):
                self.rpc.get_action()
        # A rejection is final and stays a plain RpcError, so callers that retry
        # or report "may already have taken effect" can tell the two apart.
        with patch("requests.post", return_value=self.reply(200, b'{"header":{"code":"7"}}')):
            with self.assertRaises(device.RpcError) as caught:
                self.rpc.get_action()
        self.assertNotIsInstance(caught.exception, device.RpcTransportError)
        self.assertEqual(caught.exception.code, "7")


class CommandEncodingTests(unittest.TestCase):
    def setUp(self):
        self.nodes = device.A3Nodes.__new__(device.A3Nodes)
        self.nodes._pb = None
        self.nodes._wrapper_msg_type = FakeMsg
        self.nodes._wrapper_seq = {}

    def test_missing_protobuf_rejects_instead_of_sending_json(self):
        topic = next(iter(device.A3Nodes._PB_TOPIC_MESSAGES))
        with self.assertRaisesRegex(RuntimeError, "no protobuf type"):
            self.nodes._make_wrapper(topic, {"data": {"forward_velocity": 0.1}})
        self.assertEqual(self.nodes._wrapper_seq, {})

    def test_encoder_preserves_complete_channel_envelope(self):
        topic = next(iter(device.A3Nodes._PB_TOPIC_MESSAGES))
        message = types.SimpleNamespace(SerializeToString=lambda: b"\x00\x01\xff")
        self.nodes._pb = {"commands": {"MotionControlLocomotionVelocityChannel": lambda: message}}
        payload = {"header": {"seq": 7}, "data": {"forward_velocity": 0.1}}
        with patch.object(device, "_fill_protobuf") as fill:
            self.assertEqual(self.nodes._encode_pb(topic, payload), b"\x00\x01\xff")
        fill.assert_called_once_with(message, payload)

    def test_loco_frame_round_trips_through_aimdk_protobuf(self):
        try:
            from aimdk.protocol.motion_control.motion.mc_motion_channel_pb2 import MotionControlLocomotionVelocityChannel
        except ModuleNotFoundError as exc:
            if exc.name != "aimdk":
                raise
            self.skipTest("install the A3 AimDK wheel to verify its wire format")

        topic = next(iter(device.A3Nodes._PB_TOPIC_MESSAGES))
        channel = MotionControlLocomotionVelocityChannel
        self.nodes._pb = {"commands": {channel.DESCRIPTOR.name: channel}}
        loco = device.LocoPlugin(self.nodes)
        with patch.object(device.time, "time", return_value=123.25):
            frame = loco._frame({"forward": 1, "lateral": -0.25, "angular": 30},
                                {"forward": (-0.5, 1.2), "lateral": (-0.5, 0.3), "angular": (-90.0, 60.0)})
        wrapper = self.nodes._make_wrapper(topic, frame)
        decoded = channel.FromString(b"".join(wrapper.data))
        self.assertEqual(decoded.header.seq, 1)
        self.assertEqual(decoded.header.frame_id, "phanthymotus_a3")
        self.assertEqual(decoded.header.control_source, 2)  # ControlSource_SAFE
        stamp = decoded.header.timestamp
        self.assertEqual((stamp.seconds, stamp.nanos, stamp.ms_since_epoch), (123, 250000000, 123250))
        self.assertEqual(decoded.data.mode, 20)  # MotionControl_LocomotionMode_NAVIGATION
        self.assertAlmostEqual(decoded.data.forward_velocity, 1 / 1.2)
        self.assertEqual(decoded.data.lateral_velocity, -0.5)
        self.assertAlmostEqual(decoded.data.angular_velocity, 0.5)  # 30 deg/s of a 60 deg/s limit

    def test_wrapper_carries_aimrt_context_and_humble_byte_sequence(self):
        with patch.object(self.nodes, "_encode_pb", return_value=b"\x00\x01\xff"):
            first = self.nodes._make_wrapper("loco", {})
            other = self.nodes._make_wrapper("waist", {})
            second = self.nodes._make_wrapper("loco", {})
        self.assertEqual(first.data, [b"\x00", b"\x01", b"\xff"])
        self.assertEqual(first.serialization_type, "pb")
        contexts = [dict(zip(msg.context[::2], msg.context[1::2]))
                    for msg in (first, other, second)]
        self.assertEqual([c["aimrt-pub_seq"] for c in contexts], ["1", "1", "2"])
        self.assertEqual(contexts[0]["aimrt-serialization_type"], "pb")
        self.assertGreater(int(contexts[0]["aimrt-pub_ts"]), 0)


class RpcDispatchTests(unittest.TestCase):
    def setUp(self):
        folder = tempfile.TemporaryDirectory()
        self.addCleanup(folder.cleanup)
        self.config = json.loads(json.dumps(BASE_CONFIG))
        self.config["arm_output_lock"] = str(Path(folder.name) / "arm.lock")
        self.config["plugins"] = FULL_PLUGINS
        self.plugins, self.transport = build_bundle_plugins(self.config)
        self.nodes = next(iter(self.plugins.values())).nodes
        # RPC/stream lifecycle tests inspect payloads through a test-only codec.
        # Production protobuf encoding is checked in CommandEncodingTests.
        encoder = patch.object(self.nodes, "_encode_pb", side_effect=lambda topic, payload:
                               json.dumps(payload).encode())
        encoder.start()
        self.addCleanup(encoder.stop)
        self.addCleanup(find_plugin(self.plugins, "loco").stop)
        self.addCleanup(find_plugin(self.plugins, "mc_mode").stop)
        self.addCleanup(find_plugin(self.plugins, "motion_play").stop)
        self.addCleanup(find_plugin(self.plugins, "tts").stop)

        find_plugin(self.plugins, "controlled_spatial").waypoint_db = Path(folder.name) / "waypoints.sqlite3"

    # -- mc_mode (MDU :56322, absorbs former mc_state queries + fixed FSM) --
    def _set_mc_state(self, action, status="RUNNING", stage=""):
        self.transport.responses["MotionControlActionService/GetAction"] = {
            "info": {"current_action": "MotionControlAction_" + action,
                     "status": "MotionControlActionStatus_" + status,
                     "stage": {"description": stage}}}

    def _capture_notifications(self):
        captured = []
        notifier = patch.object(device, "_acp_notify", side_effect=lambda *args: captured.append(args))
        notifier.start()
        self.addCleanup(notifier.stop)
        return captured

    def _wait_until(self, condition):
        deadline = time.monotonic() + 3
        while not condition() and time.monotonic() < deadline:
            time.sleep(0.01)
        self.assertTrue(condition(), "background operation did not settle")

    # -- mc_mode (MDU skillpilot posture transitions, live MC state/commands) --

    def test_mc_mode_stand_uses_skillpilot_and_reports_completion(self):
        self._set_mc_state("PASSIVE")
        mc_mode = find_plugin(self.plugins, "mc_mode")
        mc_mode.POLL_S = 0.005
        mc_mode.STAND_SETTLE_S = 0.02
        captured = self._capture_notifications()
        result = mc_mode.dispatch("stand", {})
        self.assertEqual(result["state"], "accepted")
        (url, body), = self.transport.calls_to("SkillPilotService", "PosturalTransition")
        self.assertIn("10.42.10.12:52893", url)
        self.assertEqual(body["type"], "PosturalTransitionType_GetUp")
        self.assertIn("req_header", body)
        self.assertEqual(self.transport.calls_to("MotionControlActionService", "SetAction"), [])
        self.assertEqual(mc_mode.dispatch("lie_down", {})["code"], "BUSY")
        self._set_mc_state("MOTION")
        # Walks stay refused until the stand has settled, even once MC reports MOTION.
        self.assertEqual(find_plugin(self.plugins, "loco").dispatch(
            "move", {"vx": 0.1, "duration": 1})["code"], "BUSY")
        self._wait_until(lambda: len(captured) == 1)
        self.assertEqual(captured[0], (result["action_id"], "completed",
                                       {"current": "MOTION"}, "mc_mode"))
        self.assertIsNone(find_plugin(self.plugins, "loco")._blocked)

    def test_mc_mode_lie_down_tracks_until_passive(self):
        self._set_mc_state("MOTION")
        self.transport.responses["MotionControlActionService/GetNextActions"] = {
            "commands": [{"action": "MotionControlAction_LIE_DOWN"}]}
        mc_mode = find_plugin(self.plugins, "mc_mode")
        mc_mode.POLL_S = 0.005
        captured = self._capture_notifications()
        result = mc_mode.dispatch("lie_down", {})
        (url, body), = self.transport.calls_to("SkillPilotService", "PosturalTransition")
        self.assertIn("10.42.10.12:52893", url)
        self.assertEqual(body["type"], "PosturalTransitionType_LieDown")
        self._set_mc_state("LIE_DOWN", stage="ActionStage::LIE_DOWN_FINISHED")
        time.sleep(0.02)
        self.assertEqual(captured, [])
        self._set_mc_state("PASSIVE")
        self._wait_until(lambda: len(captured) == 1)
        self.assertEqual(captured[0][0:2], (result["action_id"], "completed"))

    def test_skillpilot_posture_requests_match_aimdk_schema(self):
        try:
            from aimdk.protocol.skill_pilot.skill_pilot_service_pb2 import PosturalTransitionRequest
        except ModuleNotFoundError as exc:
            if exc.name != "aimdk":
                raise
            self.skipTest("install the A3 AimDK wheel to verify its posture request schema")
        from google.protobuf.json_format import ParseDict

        for kind, expected in (("GetUp", 1), ("LieDown", 2)):
            with self.subTest(kind=kind):
                self.nodes.rpc.postural_transition(kind)
                _, request = self.transport.calls_to("SkillPilotService", "PosturalTransition")[-1]
                decoded = ParseDict(request, PosturalTransitionRequest())
                self.assertEqual(decoded.type, expected)
                self.assertTrue(decoded.HasField("req_header"))
                self.assertEqual(decoded.req_header.trace_id, "phanthymotus_a3")

    def test_mc_mode_rejects_unavailable_lie_down(self):
        self._set_mc_state("DAMPING")
        mc_mode = find_plugin(self.plugins, "mc_mode")
        result = mc_mode.dispatch("lie_down", {})
        self.assertEqual(result["code"], "NOT_ALLOWED")
        self.assertEqual(result["current"], "DAMPING")
        self.assertEqual(self.transport.calls_to("SkillPilotService", "PosturalTransition"), [])

    def test_mc_mode_stand_already_ready_is_done(self):
        result = find_plugin(self.plugins, "mc_mode").dispatch("stand", {})
        self.assertEqual(result, {"state": "done", "current": "MOTION", "changed": False})
        self.assertEqual(self.transport.calls_to("SkillPilotService", "PosturalTransition"), [])

    def test_mc_mode_skillpilot_rejection_is_returned(self):
        self._set_mc_state("PASSIVE")
        self.transport.responses["SkillPilotService/PosturalTransition"] = {
            "header": {"code": "1", "msg": "busy"}}
        result = find_plugin(self.plugins, "mc_mode").dispatch("stand", {})
        self.assertEqual(result["code"], "SKILLPILOT_REJECTED")
        self.assertIsNone(find_plugin(self.plugins, "mc_mode")._active)

    def test_mc_mode_damping_is_not_a_card_action(self):
        bundle = DriverBundle(self.plugins)
        schema = find_plugin(self.plugins, "mc_mode").get_tool()["inputSchema"]
        self.assertNotIn("damping", schema["properties"]["action"]["enum"])
        self.assertEqual(set(schema["x-action-params"]), {"stand", "lie_down", "get_state"})
        self.assertNotIn("confirm", schema["properties"])
        self.assertIsNone(bundle.dispatch("mc_mode", {"action": "damping", "confirm": True}))
        self.assertEqual(self.transport.calls_to("MotionControlActionService", "SetAction"), [])
        self.assertEqual(self.transport.calls_to("SkillPilotService", "PosturalTransition"), [])

    def test_mc_mode_rejects_malformed_next_actions_before_transition(self):
        self._set_mc_state("PASSIVE")
        mc_mode = find_plugin(self.plugins, "mc_mode")
        for commands in ("MOTION", [None], [{"action": ""}], [{"action": 123}]):
            with self.subTest(commands=commands):
                self.transport.responses["MotionControlActionService/GetNextActions"] = {"commands": commands}
                self.assertEqual(mc_mode.dispatch("stand", {})["code"], "NOT_READY")
        self.assertEqual(self.transport.calls_to("SkillPilotService", "PosturalTransition"), [])

    def test_mc_mode_get_state_uses_next_actions(self):
        self._set_mc_state("MOTION")
        self.transport.responses["MotionControlActionService/GetNextActions"] = {
            "commands": [{"action": "MotionControlAction_LIE_DOWN"}, {"action": "MotionControlAction_DAMPING"}]}
        result = find_plugin(self.plugins, "mc_mode").dispatch("get_state", {})
        self.assertTrue(result["ready_for_motion"])
        self.assertEqual(result["can"], {"stand": False, "lie_down": True})
        self.assertEqual(result["next_actions"], ["DAMPING", "LIE_DOWN"])

    def test_mc_mode_prepare_and_unknown_state_rejected(self):
        self._set_mc_state("MOTION", "PREPARE")
        mc_mode = find_plugin(self.plugins, "mc_mode")
        self.assertEqual(mc_mode.dispatch("stand", {})["code"], "NOT_READY")
        self.transport.responses["MotionControlActionService/GetAction"] = {}
        self.assertEqual(mc_mode.dispatch("stand", {})["code"], "NOT_ALLOWED")
        self.assertEqual(self.transport.calls_to("SkillPilotService", "PosturalTransition"), [])

    def test_mc_mode_unknown_action_is_left_to_the_dispatcher(self):
        self.assertIsNone(find_plugin(self.plugins, "mc_mode").dispatch("moonwalk", {}))

    def _lie_down_ready(self):
        self._set_mc_state("MOTION")
        self.transport.responses["MotionControlActionService/GetNextActions"] = {
            "commands": [{"action": "MotionControlAction_LIE_DOWN"}]}
        mc_mode = find_plugin(self.plugins, "mc_mode")
        mc_mode.POLL_S = 0.005
        return mc_mode, find_plugin(self.plugins, "loco")

    def test_mc_mode_serializes_with_walk_that_races_the_block(self):
        # A walk landing between mc_mode's own lock and the loco block (the
        # window where the old halt(wait=True) could be overtaken) must be
        # stopped before skillpilot is called, and later walks are refused.
        mc_mode, loco = self._lie_down_ready()
        captured = self._capture_notifications()
        real_block = loco.block
        racing = []

        def block_after_racing_walk(reason):
            racing.append(loco.dispatch("move", {"vx": 0.3, "duration": 30}))
            return real_block(reason)

        at_call = []

        def postural_transition(kind):
            with loco._lock:
                at_call.append((loco._thread, loco._task, dict(loco._velocity)))
            at_call.append(loco.dispatch("move", {"vx": 0.1, "duration": 1}))
            return {"header": {"code": "0"}}

        with patch.object(loco, "block", side_effect=block_after_racing_walk), \
                patch.object(self.nodes.rpc, "postural_transition", side_effect=postural_transition):
            result = mc_mode.dispatch("lie_down", {})
        self.assertEqual(result["state"], "accepted")
        self.assertEqual(racing[0]["state"], "accepted")
        self.assertEqual(at_call[0], (None, None, dict.fromkeys(loco.AXES, 0.0)))
        self.assertEqual(at_call[1]["code"], "BUSY")
        self.assertEqual(self._loco_payloads()[-1]["data"]["forward_velocity"], 0.0)
        self._wait_until(lambda: len(captured) == 1)
        self.assertEqual(captured[0][0:2], (racing[0]["action_id"], "cancelled"))
        self._set_mc_state("PASSIVE")
        self._wait_until(lambda: len(captured) == 2)
        self.assertEqual(captured[1][0:2], (result["action_id"], "completed"))
        self.assertIsNone(loco._blocked)

    def test_mc_mode_concurrent_walk_and_lie_down_never_overlap(self):
        self._capture_notifications()
        for _ in range(5):
            mc_mode, loco = self._lie_down_ready()
            self.transport.calls.clear()
            moving = []

            def postural_transition(kind):
                with loco._lock:
                    moving.append(loco._thread is not None or any(loco._velocity.values()))
                return {"header": {"code": "0"}}

            with patch.object(self.nodes.rpc, "postural_transition", side_effect=postural_transition):
                lie, walk = run_concurrently(
                    lambda: mc_mode.dispatch("lie_down", {}),
                    lambda: loco.dispatch("move", {"vx": 0.3, "duration": 30}))
            self.assertEqual(lie["state"], "accepted")
            self.assertIn(walk["state"], ("accepted", "rejected"))
            if walk["state"] == "rejected":
                self.assertEqual(walk["code"], "BUSY")
            self.assertEqual(moving, [False])
            self._set_mc_state("PASSIVE")
            self._wait_until(lambda: mc_mode._active is None)

    def test_loco_discards_motion_check_that_spans_a_complete_posture_change(self):
        mc_mode, loco = self._lie_down_ready()
        captured = self._capture_notifications()
        gate = device._motion_gate

        def delayed_gate(rpc, card):
            previous = gate(rpc, card)
            self.assertIsNone(previous)
            self.assertEqual(mc_mode.dispatch("lie_down", {})["state"], "accepted")
            self._set_mc_state("PASSIVE")
            self._wait_until(lambda: len(captured) == 1)
            return previous

        with patch.object(device, "_motion_gate", side_effect=delayed_gate):
            self.assertEqual(loco.dispatch("move", {"vx": 0.1, "duration": 1})["code"], "NOT_READY")
        self.assertEqual(self.nodes.locomotion_pub.published, [])

    def test_mc_mode_aborts_when_walk_cannot_be_stopped(self):
        mc_mode, loco = self._lie_down_ready()
        loco.BLOCK_STOP_TIMEOUT_S = 0.05
        loco.dispatch("move", {"vx": 0.6, "duration": 30})
        self._wait_until(lambda: loco._velocity["forward"] > 0.2)
        result = mc_mode.dispatch("lie_down", {})
        self.assertEqual(result["code"], "LOCO_NOT_STOPPED")
        self.assertEqual(self.transport.calls_to("SkillPilotService", "PosturalTransition"), [])
        self.assertIsNone(mc_mode._active)
        self.assertIsNone(loco._blocked)

    def test_mc_mode_aborts_when_stop_frame_cannot_be_published(self):
        mc_mode, loco = self._lie_down_ready()
        captured = self._capture_notifications()
        walk = loco.dispatch("move", {"vx": 0.1, "duration": 30})
        self._wait_until(lambda: loco._velocity["forward"] > 0.0)
        real_publish = self.nodes.publish_wrapper

        def publish(name, payload):
            if not payload["data"]["forward_velocity"]:
                raise RuntimeError("link down")
            return real_publish(name, payload)

        with patch.object(self.nodes, "publish_wrapper", side_effect=publish):
            result = mc_mode.dispatch("lie_down", {})
        self.assertEqual(result["code"], "LOCO_NOT_STOPPED")
        self.assertEqual(self.transport.calls_to("SkillPilotService", "PosturalTransition"), [])
        self._wait_until(lambda: len(captured) == 1)
        self.assertEqual(captured[0][0:2], (walk["action_id"], "error"))
        self.assertEqual(captured[0][2]["code"], "PUBLISH_FAILED")

    def test_mc_mode_retries_zero_frames_after_a_previous_publish_failure(self):
        mc_mode, loco = self._lie_down_ready()
        captured = self._capture_notifications()
        with patch.object(self.nodes, "publish_wrapper", side_effect=RuntimeError("link down")):
            walk = loco.dispatch("move", {"vx": 0.1, "duration": 1})
            self._wait_until(lambda: len(captured) == 1)
            self.assertEqual(captured[0][:2], (walk["action_id"], "error"))
            self.assertEqual(mc_mode.dispatch("lie_down", {})["code"], "LOCO_NOT_STOPPED")
            self.assertEqual(self.transport.calls_to("SkillPilotService", "PosturalTransition"), [])
        self.assertEqual(mc_mode.dispatch("lie_down", {})["state"], "accepted")
        frames = self._loco_payloads()
        self.assertEqual(len(frames), loco.STOP_FRAMES)
        for frame in frames:
            self.assertTrue(all(frame["data"][axis + "_velocity"] == 0.0 for axis in loco.AXES))
        self._set_mc_state("PASSIVE")
        self._wait_until(lambda: len(captured) == 2)

    def test_mc_mode_stand_fails_when_feedback_lost_while_settling(self):
        self._set_mc_state("PASSIVE")
        mc_mode = find_plugin(self.plugins, "mc_mode")
        mc_mode.POLL_S = 0.005
        mc_mode.STATE_FAILS = 3
        mc_mode.STAND_SETTLE_S = 0.5
        captured = self._capture_notifications()
        reached = threading.Event()
        responses = self.transport.responses

        def handler(url, service):
            if service.startswith("MotionControlActionService/GetAction"):
                if reached.is_set():
                    raise ConnectionError("MDU unreachable")
                info = responses["MotionControlActionService/GetAction"]["info"]
                if info["current_action"].endswith("_MOTION"):
                    reached.set()
                return responses["MotionControlActionService/GetAction"]
            return {"header": {"code": "0"}}

        self.transport.handler = handler
        result = mc_mode.dispatch("stand", {})
        self._set_mc_state("MOTION")
        self._wait_until(lambda: len(captured) == 1)
        self.assertEqual(captured[0][0:2], (result["action_id"], "error"))
        self.assertEqual(captured[0][2]["code"], "STATE_UNAVAILABLE")

    def test_mc_mode_settle_ends_on_a_fresh_reading(self):
        # A failed read at the end of the settle window must not count as settled.
        mc_mode = find_plugin(self.plugins, "mc_mode")
        mc_mode.POLL_S = 0.005
        mc_mode.STATE_FAILS = 50
        outage = threading.Event()
        outage.set()

        def handler(url, service):
            if outage.is_set():
                raise ConnectionError("MDU unreachable")
            return {"info": {"current_action": "MotionControlAction_MOTION"}}

        self.transport.handler = handler
        done = []
        thread = threading.Thread(target=lambda: done.append(
            mc_mode._hold({"action": "MOTION"}, 0.01)))
        thread.start()
        time.sleep(0.1)
        self.assertEqual(done, [])
        outage.clear()
        thread.join(timeout=3)
        self.assertEqual(done, [{"action": "MOTION", "status": "UNKNOWN", "stage": ""}])

    def test_mc_mode_stand_does_not_settle_while_motion_is_preparing(self):
        mc_mode = find_plugin(self.plugins, "mc_mode")
        mc_mode.POLL_S = 0.001
        self._set_mc_state("MOTION", "PREPARE")
        with self.assertRaises(device._McAbort) as caught:
            mc_mode._hold({"action": "MOTION"}, 0.02)
        self.assertEqual(caught.exception.code, "INTERRUPTED")

    # -- MOTION-state gate on loco walk / arm send (dev guide §7.3 prerequisite) --

    def test_loco_move_rejected_outside_motion_state(self):
        # DAMPING is confidently non-MOTION → walk must be rejected with a stand
        # hint and no velocity frame may be published.
        self.transport.responses["MotionControlActionService/GetAction"] = {
            "info": {"current_action": "MotionControlAction_DAMPING"}}
        loco = find_plugin(self.plugins, "loco")
        result = loco.dispatch("move", {"vx": 0.5, "duration": 1})
        self.assertEqual(result["state"], "rejected")
        self.assertEqual(result["current"], "DAMPING")
        self.assertIn("stand", result["suggestion"])
        self.assertEqual(self.nodes.locomotion_pub.published, [])

    def test_loco_move_unparseable_state_is_rejected(self):
        # Unknown state must fail closed; never claim motion was published.
        self.transport.responses["MotionControlActionService/GetAction"] = {"header": {"code": "0"}}
        loco = find_plugin(self.plugins, "loco")
        result = loco.dispatch("move", {"vx": 0.5, "duration": 1})
        self.assertEqual(result["state"], "rejected")
        self.assertEqual(result["current"], "UNKNOWN")
        self.assertIn("mc_mode stand", result["suggestion"])
        self.assertEqual(self.nodes.locomotion_pub.published, [])

    def test_arm_send_rejected_outside_motion_state(self):
        self.transport.responses["MotionControlActionService/GetAction"] = {
            "info": {"current_action": "MotionControlAction_LIE_DOWN"}}
        arm = find_plugin(self.plugins, "arm_control")
        result = arm.dispatch("send", {"left": [0.0] * 7, "duration_ms": 0})
        self.assertEqual(result["state"], "rejected")
        self.assertEqual(result["current"], "LIE_DOWN")
        self.assertIn("stand", result["suggestion"])
        self.assertEqual(self.nodes.arm_command_pub.published, [])
        # compliance RPCs are state-independent and must NOT be gated
        self.transport.responses["MotionControlActionService/GetAction"] = {
            "info": {"current_action": "MotionControlAction_DAMPING"}}
        result = arm.dispatch("compliance_check", {})
        self.assertNotEqual(result.get("state"), "rejected")

    def test_arm_send_unparseable_state_is_rejected(self):
        self.transport.responses["MotionControlActionService/GetAction"] = {"header": {"code": "0"}}
        arm = find_plugin(self.plugins, "arm_control")
        result = arm.dispatch("send", {"left": [0.0] * 7, "duration_ms": 0})
        self.assertEqual(result["state"], "rejected")
        self.assertEqual(result["current"], "UNKNOWN")
        self.assertEqual(self.nodes.arm_command_pub.published, [])

    def test_motion_gate_reads_aimdk_info_current_action(self):
        self.transport.responses["MotionControlActionService/GetAction"] = {
            "info": {"current_action": "MotionControlAction_PASSIVE"}}
        hand = find_plugin(self.plugins, "hand_control")
        result = hand.dispatch("send", {"left": [0]})
        self.assertEqual(result["state"], "rejected")
        self.assertEqual(result["current"], "PASSIVE")
        self.assertIn("mc_mode stand", result["suggestion"])
        self.assertEqual(self.nodes.hand_command_pub.published, [])

    # -- loco / waist / face (RosMsgWrapper publishers, robot domain) --

    def _loco_payloads(self):
        return [json.loads(b"".join(msg.data)) for msg in self.nodes.locomotion_pub.published]

    def test_loco_recomputes_lateral_scale_and_clamps_takeover_to_new_limits(self):
        loco = self.plugins["loco"]
        args = {"vx": 0.05, "vy": -0.2, "duration": 1}
        with patch.object(loco, "_start_stream"), patch.object(device, "_notify_async"):
            for limit, ratio in ((-0.5, -0.4), (-0.25, -0.8)):
                self.transport.responses["MotionControlMotionService/GetVelocityLimitValue"] = {
                    "vel_limit_value": dict(FIRMWARE_VEL_LIMITS, lateral_velocity_limit_min=limit)}
                self.assertAlmostEqual(loco.dispatch("move", args)["target_lateral_ratio"], ratio)
            loco._velocity["lateral"] = -0.2
            self.transport.responses["MotionControlMotionService/GetVelocityLimitValue"] = {
                "vel_limit_value": dict(FIRMWARE_VEL_LIMITS, lateral_velocity_limit_min=0)}
            self.assertEqual(loco.dispatch("move", args)["code"], "INVALID_ARG")
            self.assertEqual(loco.dispatch("move", dict(args, vy=0))["state"], "accepted")
            self.assertEqual(loco.dispatch("info", {})["velocity"]["vy"], 0.0)

    def test_loco_stop_move_cancels_a_strafe_without_waiting_for_new_odometry(self):
        loco = self.plugins["loco"]
        captured = self._capture_notifications()
        move = loco.dispatch("move", {"vy": 0.1, "duration": 30})
        self._wait_until(lambda: any(p["data"]["lateral_velocity"] > 0 for p in self._loco_payloads()))
        self.assertEqual(loco.dispatch("stop_move", {})["stopping"], move["action_id"])
        loco.stop()
        self.assertEqual([event[:2] for event in captured], [(move["action_id"], "cancelled")])
        self.assertEqual(self._loco_payloads()[-1]["data"]["lateral_velocity"], 0.0)

    @contextmanager
    def _yaw_robot(self, gain=1.0):
        """Simulate a firmware-scaled, lagging yaw response and publish actual ROS odometry."""
        loco = self.plugins["loco"]
        self.transport.responses["MotionControlMotionService/GetVelocityLimitValue"] = {
            "vel_limit_value": dict(FIRMWARE_VEL_LIMITS, forward_velocity_limit_min=-0.5,
                                    forward_velocity_limit_max=1.2, angular_velocity_limit_min=-0.8)}
        sim = types.SimpleNamespace(now=100.0, yaw=165.0, rate=0.0, wire=0.0, gain=gain,
                                    feedback=True, on_tick=None, frames=[], events=[])
        odometry = dict(self.nodes.robot.subscriptions)["/legged_odometry_node/legged_odometry"]
        publish = self.nodes.publish_wrapper

        def stamp_ns():
            return round(sim.now * 1e9)

        def feedback():
            msg = FakeMsg()
            msg.header.frame_id, msg.child_frame_id = "odom", "pelvis"
            msg.header.stamp.sec, msg.header.stamp.nanosec = divmod(stamp_ns(), 10**9)
            q = msg.pose.pose.orientation
            half_yaw = math.radians(sim.yaw) / 2
            q.w, q.x, q.y, q.z = math.cos(half_yaw), 0, 0, math.sin(half_yaw)
            msg.twist.twist.angular.z = math.radians(sim.rate)
            odometry(msg)

        def record(name, frame):
            sim.wire = frame["data"]["angular_velocity"]
            sim.frames.append((sim.now, loco.dispatch("info", {})["velocity"], frame["data"]))
            publish(name, frame)

        def tick(dt):
            sim.now += dt
            self.assertLess(sim.now, 500.0, "velocity stream failed to exit")
            limit_rad_s = 1.57 if sim.wire >= 0 else 0.8
            sim.rate += 0.3 * (sim.gain * math.degrees(sim.wire * limit_rad_s) - sim.rate)
            sim.yaw += sim.rate * dt
            if sim.feedback:
                feedback()
            loco._state_at = sim.now
            if sim.on_tick:
                sim.on_tick()

        clock = types.SimpleNamespace(monotonic=lambda: sim.now, time=lambda: sim.now, time_ns=stamp_ns, sleep=tick)
        ros_clock = types.SimpleNamespace(now=lambda: types.SimpleNamespace(nanoseconds=stamp_ns()))
        owner = threading.current_thread()

        class YawClock:
            # The test drives _stream synchronously. Other device threads must
            # not advance simulated odometry when they call time.sleep().
            def __getattr__(self, name):
                return getattr(clock if threading.current_thread() is owner else time, name)

        with patch.object(device, "time", YawClock()), patch.object(loco, "_start_stream"), patch.object(loco, "_monitor"), \
                patch.object(self.nodes.robot, "get_clock", return_value=ros_clock, create=True), \
                patch.object(self.nodes, "publish_wrapper", side_effect=record), \
                patch.object(device, "_notify_async", side_effect=lambda *args: sim.events.append(args)):
            feedback()
            yield sim

    def test_yaw_clock_is_local_to_the_simulation_thread(self):
        with self._yaw_robot() as sim, ThreadPoolExecutor(max_workers=1) as pool:
            before = sim.now
            pool.submit(lambda: device.time.sleep(0.01)).result(timeout=2)
            self.assertEqual(sim.now, before)
            device.time.sleep(0.01)
            self.assertAlmostEqual(sim.now, before + 0.01)

    def test_canvas_move_reports_requested_and_measured_relative_yaw(self):
        bundle = DriverBundle(self.plugins)
        request = {"vx": 0.05, "vy": -0.05, "vyaw": 6}
        self.assertEqual(bundle.dispatch("loco", {"action": "info"})["velocity"], dict.fromkeys(request, 0))
        with self._yaw_robot() as sim:
            move = bundle.dispatch("loco", {"action": "move", **request, "duration": 0.35})
            self.assertEqual(move["target"], request)
            status = bundle.dispatch("loco", {"action": "info"})
            self.assertEqual(status["target"], request)
            self.assertEqual(status["velocity"].keys(), request.keys())
            self.assertEqual(status["measured_angle_deg"], 0)
            self.plugins["loco"]._stream()
            event, = sim.events
            self.assertEqual(event[:2], (move["action_id"], "completed"))
            self.assertEqual(event[2]["target"], request)
            self.assertEqual(event[2]["angle_deg"], 6)
            self.assertAlmostEqual(event[2]["measured_angle_deg"], 6, delta=0.6)
            self.assertAlmostEqual(event[2]["error_deg"], 6 - event[2]["measured_angle_deg"])
        self.assertEqual(bundle.dispatch("loco", {"action": "info"})["velocity"], dict.fromkeys(request, 0))

    def test_canvas_move_refuses_former_walk_keys_and_reports_limits(self):
        bundle = DriverBundle(self.plugins)
        for key in ("forward", "lateral", "angular", "axis_x", "axis_y", "yaw_z", "axis_z"):
            with self.subTest(key=key):
                reply = bundle.dispatch("loco", {"action": "move", key: 0.1, "duration": 1})
                self.assertEqual(reply["code"], "INVALID_ARG")
                self.assertIn(key, reply["reason"])
        reply = bundle.dispatch("loco", {"action": "move", "vy": 0.31, "duration": 1})
        self.assertEqual(reply["code"], "INVALID_ARG")
        self.assertEqual(reply["limits"]["vy"], [-0.3, 0.3])
        self.assertEqual(reply["limits"]["vyaw"], [-45, 45])
        reply = bundle.dispatch("loco", {"action": "move", "vx": 0.2, "vyaw": 23, "duration": 0.5})
        self.assertEqual(reply["code"], "INVALID_ARG")
        self.assertEqual(reply["required_rate_deg_s"], 46)
        self.assertEqual(reply["rate_limits_deg_s"], [-45, 45])
        self.assertEqual(reply["limits"]["vyaw"], [-45, 45])
        self.assertEqual(self.nodes.locomotion_pub.published, [])

    def test_canvas_move_requires_matched_velocity_subscriber_and_can_retry(self):
        bundle = DriverBundle(self.plugins)
        publisher = self.nodes.locomotion_pub
        publisher.matched_subscribers = 0
        args = {"action": "move", "vy": 0.2, "duration": 1}
        reply = bundle.dispatch("loco", args)
        self.assertEqual(reply["code"], "NOT_READY")
        self.assertIn(publisher.topic_name, reply["reason"])
        self.assertEqual(publisher.published, [])
        publisher.matched_subscribers = 1
        self.assertEqual(bundle.dispatch("loco", args)["state"], "accepted")

    def test_loco_losing_last_subscriber_attempts_zero_and_reports_error(self):
        captured = self._capture_notifications()
        pub = self.nodes.locomotion_pub
        publish = pub.publish

        def disconnect_after_first_frame(frame):
            publish(frame)
            pub.matched_subscribers = 0

        with patch.object(pub, "publish", side_effect=disconnect_after_first_frame):
            reply = self.plugins["loco"].dispatch("move", {"vy": 0.2, "duration": 1})
            self._wait_until(lambda: len(captured) == 1)
        self.assertEqual(captured[0][:2], (reply["action_id"], "error"))
        self.assertIn(pub.topic_name, captured[0][2]["reason"])
        frames = self._loco_payloads()
        self.assertGreater(frames[0]["data"]["lateral_velocity"], 0)
        self.assertEqual([f["data"]["lateral_velocity"] for f in frames[1:]], [0])

    def test_loco_move_publishes_full_navigation_channel(self):
        loco = find_plugin(self.plugins, "loco")
        result = loco.dispatch("move", {"vx": 0.1, "duration": 2})
        self.assertEqual(result["state"], "accepted")
        self._wait_until(lambda: len(self.nodes.locomotion_pub.published) >= 5)
        msg = self.nodes.locomotion_pub.published[-1]
        self.assertEqual(msg.serialization_type, "pb")
        payloads = self._loco_payloads()
        payload = payloads[-1]
        self.assertEqual(payload["header"]["control_source"], "ControlSource_SAFE")
        self.assertEqual(payload["data"]["mode"], "MotionControl_LocomotionMode_NAVIGATION")
        self.assertAlmostEqual(payload["data"]["forward_velocity"], 0.1)
        self.assertEqual(payload["data"]["angular_velocity"], 0)
        self.assertLess(payloads[0]["data"]["forward_velocity"], 0.1)
        loco.stop()

    def test_loco_rejects_invalid_duration_and_velocity(self):
        loco = find_plugin(self.plugins, "loco")
        for args in ({"vx": 0.1}, {"duration": 0}, {"duration": -1},
                     {"duration": 61}, {"vx": 1.01, "duration": 1},
                     {"forward": -0.51, "duration": 1}, {"lateral": 0.31, "duration": 1},
                     {"forward": 0.1, "angular": 46, "duration": 1}, {"angular": 181}, {"duration": 1},
                     {"forward": "bad", "duration": 1}, {"vyaw": 181}, {"vyaw": -181},
                     {"vx": 0.2, "vyaw": 45, "duration": 5e-324}):
            with self.subTest(args=args):
                result = loco.dispatch("move", args)
                self.assertEqual(result["code"], "INVALID_ARG")
        self.assertEqual(self.nodes.locomotion_pub.published, [])

    def test_canvas_vx_accepts_both_card_endpoints_and_rejects_values_outside(self):
        bundle = DriverBundle(self.plugins)
        self.transport.responses["MotionControlMotionService/GetVelocityLimitValue"] = {
            "vel_limit_value": dict(FIRMWARE_VEL_LIMITS, forward_velocity_limit_min=-1.2, forward_velocity_limit_max=1.2)}
        with patch.object(self.plugins["loco"], "_start_stream"), patch.object(device, "_notify_async"):
            for key in ("vx",):
                for bound, outside in ((-0.5, -0.51), (1.0, 1.01)):
                    with self.subTest(key=key, bound=bound):
                        args = {"action": "move", key: bound, "duration": 1}
                        accepted = bundle.dispatch("loco", args)
                        self.assertEqual(accepted["target"][key], bound)
                        rejected = bundle.dispatch("loco", {**args, key: outside})
                        self.assertEqual(rejected["code"], "INVALID_ARG")
                        self.assertEqual(rejected["limits"][key], [-0.5, 1])

    def test_canvas_vyaw_angle_bounds_depend_on_translation(self):
        bundle = DriverBundle(self.plugins)
        for axes, bound in (({}, 180), ({"vx": -0.0, "vy": 0}, 180),
                            ({"vx": -0.1}, 45), ({"vy": 0.1}, 45),
                            ({"vx": 0.1, "vy": -0.1}, 45), ({"vx": 1e-9}, 45)):
            for sign in (-1, 1):
                with self.subTest(axes=axes, sign=sign), self._yaw_robot() as sim:
                    move = {"action": "move", **axes, "vyaw": sign * bound}
                    if bound == 45:
                        move["duration"] = 3
                    accepted = bundle.dispatch("loco", move)
                    self.assertEqual(accepted["state"], "accepted")
                    calls = len(self.transport.calls)
                    outside = {**move, "vyaw": sign * (bound + 0.01), "duration": 60}
                    rejected = bundle.dispatch("loco", outside)
                    self.assertEqual(rejected["code"], "INVALID_ARG")
                    self.assertEqual(rejected["limits"]["vyaw"], [-bound, bound])
                    self.assertEqual(len(self.transport.calls), calls)
                    self.assertEqual(sim.frames, [])
                    status = bundle.dispatch("loco", {"action": "info"})
                    self.assertEqual(status["action_id"], accepted["action_id"])
                    self.plugins["loco"]._stream()
                    self.assertEqual(sim.events[-1][:2], (accepted["action_id"], "completed"))

    def test_canvas_mixed_move_scales_ramp_cruise_and_braking_by_direction(self):
        loco = self.plugins["loco"]
        bundle = DriverBundle(self.plugins)
        # Simulate both a robot that turns more slowly and one that turns faster than commanded.
        for vx, angle, duration, gain in ((0.2, 30, 3, 0.65), (1.0, -30, 3, 1.6), (-0.5, 30, 2, 1.2)):
            with self.subTest(vx=vx, angle=angle, gain=gain), self._yaw_robot(gain) as sim:
                start, origin = sim.now, sim.yaw
                request = {"vx": vx, "vy": 0, "vyaw": angle}
                reply = bundle.dispatch("loco", {"action": "move", **request, "duration": duration})
                self.assertEqual(reply["target"], request)
                loco._stream()
                event, = sim.events
                self.assertEqual(event[:2], (reply["action_id"], "completed"))
                self.assertAlmostEqual(sim.yaw - origin, angle, delta=1)
                self.assertAlmostEqual(event[2]["measured_angle_deg"], angle, delta=1)
                self.assertTrue(any(velocity["vx"] == vx for _, velocity, _ in sim.frames))
                self.assertTrue(all(not any(velocity.values()) for _, velocity, _ in sim.frames[-loco.STOP_FRAMES:]))
                braking_done = start + duration + abs(vx) / loco.DECEL["forward"] + 1 / loco.RATE_HZ
                for stamp, velocity, wire in sim.frames:
                    speed, yaw_rate = velocity["vx"], velocity["vyaw"]
                    if stamp >= braking_done:
                        self.assertEqual(speed, 0, "yaw correction extended translation")
                    self.assertLessEqual(abs(yaw_rate), 45)
                    self.assertAlmostEqual(wire["forward_velocity"], speed / (1.2 if speed >= 0 else 0.5))
                    self.assertAlmostEqual(wire["angular_velocity"], math.radians(yaw_rate) / (1.57 if yaw_rate >= 0 else 0.8))

    def test_four_45_degree_turns_accumulate_180_degrees_across_wrap(self):
        loco = self.plugins["loco"]
        with self._yaw_robot(gain=2.0) as sim:
            start = sim.yaw
            for i in range(4):
                origin = sim.yaw
                reply = loco.dispatch("move", {"vyaw": 45, "duration": 2})
                self.assertEqual(reply["angle_deg"], 45)
                self.assertEqual(loco.dispatch("move", {"vyaw": 45})["code"], "BUSY")
                loco._stream()
                self.assertEqual(sim.events[-1][:2], (reply["action_id"], "completed"))
                self.assertAlmostEqual(sim.events[-1][2]["measured_angle_deg"], 45, delta=1)
                self.assertAlmostEqual(sim.yaw - origin, 45, delta=1)
                self.assertAlmostEqual(sim.yaw - start, (i + 1) * 45, delta=i + 1)
            self.assertEqual(len(sim.events), 4)
            right = loco.dispatch("move", {"vyaw": -180})
            loco._stream()
            self.assertEqual(sim.events[-1][:2], (right["action_id"], "completed"))
            self.assertAlmostEqual(sim.events[-1][2]["measured_angle_deg"], -180, delta=1)
            for _, velocity, wire in sim.frames:
                self.assertEqual((velocity["vx"], velocity["vy"]), (0, 0))
                self.assertLessEqual(abs(wire["angular_velocity"]), 0.30 + 1e-9)

    def test_yaw_requires_fresh_odometry_and_brakes_on_loss_or_stall(self):
        loco = self.plugins["loco"]
        for vx in (0, 0.2):
            args = {"vx": vx, "vyaw": 30, "duration": 2}
            self.nodes.loco_odometry = None
            self.assertEqual(loco.dispatch("move", args)["code"], "NOT_READY")
            for feedback, code in ((False, "ODOM_UNAVAILABLE"), (True, "TURN_STALLED")):
                with self.subTest(vx=vx, feedback=feedback), self._yaw_robot(gain=0) as sim:
                    reply = loco.dispatch("move", args)
                    sim.feedback = feedback
                    loco._stream()
                    event, = sim.events
                    self.assertEqual(event[:2], (reply["action_id"], "error"))
                    self.assertEqual(event[2]["code"], code)
                    self.assertEqual(event[2]["measured_angle_deg"], 0)
                    self.assertEqual(sim.wire, 0)
                    self.assertTrue(all(not any(v.values()) for _, v, _ in sim.frames[-loco.STOP_FRAMES:]))

    def test_mixed_turn_stop_cancels_final_yaw_correction(self):
        loco = self.plugins["loco"]
        with self._yaw_robot(gain=0.55) as sim:
            start = sim.now
            move = loco.dispatch("move", {"vx": 0.1, "vyaw": 30, "duration": 1})

            def interrupt():
                if sim.now >= start + 1.2:
                    self.assertNotEqual(sim.wire, 0)
                    self.assertEqual(loco.dispatch("stop_move", {})["stopping"], move["action_id"])
                    sim.on_tick = None

            sim.on_tick = interrupt
            loco._stream()
            self.assertEqual([e[:2] for e in sim.events], [(move["action_id"], "cancelled")])
            self.assertEqual(sim.wire, 0)

    def test_mixed_turn_times_out_even_if_odometry_makes_slow_progress(self):
        loco = self.plugins["loco"]
        with self._yaw_robot(gain=0.02) as sim:
            start = sim.now
            move = loco.dispatch("move", {"vx": 0.2, "vyaw": 30, "duration": 1})
            loco._stream()
            event, = sim.events
            self.assertEqual(event[:2], (move["action_id"], "error"))
            self.assertEqual(event[2]["code"], "TURN_TIMEOUT")
            self.assertGreater(event[2]["measured_angle_deg"], 0)
            self.assertLess(event[2]["measured_angle_deg"], 10)
            self.assertLess(sim.now - start, 7.6)
            self.assertTrue(all(not any(v.values()) for _, v, _ in sim.frames[-loco.STOP_FRAMES:]))

    def test_turn_rejects_discontinuous_odometry_and_frozen_timestamps(self):
        sample = device.LocoOdometry(1_000_000_000, 1, ("odom", "pelvis"), 179, 0)
        for stamp, frames, yaw in ((0, sample.frames, 179), (1_100_000_000, ("map", "pelvis"), 179),
                                    (1_100_000_000, sample.frames, 60), (1_000_000_000, sample.frames, 170)):
            with self.subTest(stamp=stamp, frames=frames, yaw=yaw):
                turn = device.RelativeTurn(45, sample, (-45, 45), (-90, 90), 1)
                changed = device.LocoOdometry(stamp, 1.1, frames, yaw, 0)
                self.assertEqual(turn.update(changed, 1.1, False)[1][1]["code"], "ODOM_DISCONTINUITY")
        turn = device.RelativeTurn(1, sample, (-45, 45), (-90, 90), 1)
        reached = device.LocoOdometry(1_050_000_000, 1.05, sample.frames, 180, 0)
        turn.update(reached, 1.05, True)
        self.assertEqual(turn.update(reached, 1.4, True), (0, None))
        self.assertEqual(turn.update(reached, 1.6, True)[1][1]["code"], "ODOM_UNAVAILABLE")

    def test_takeover_clears_yaw_velocity_when_firmware_disables_that_direction(self):
        loco = self.plugins["loco"]
        rpc = "MotionControlMotionService/GetVelocityLimitValue"
        with patch.object(loco, "_start_stream"), patch.object(device, "_notify_async"):
            for rate, end in ((10, "max"), (-10, "min")):
                with self.subTest(rate=rate):
                    self.transport.responses[rpc] = {"vel_limit_value": dict(FIRMWARE_VEL_LIMITS)}
                    self.nodes.loco_odometry = device.LocoOdometry(1, time.monotonic(), ("odom", "pelvis"), 0, 0)
                    move = {"vx": 0.2, "vyaw": rate * 3, "duration": 3}
                    self.assertEqual(loco.dispatch("move", move)["state"], "accepted")
                    loco._velocity["angular"] = rate
                    limits = dict(FIRMWARE_VEL_LIMITS)
                    del limits[f"angular_velocity_limit_{end}"]  # proto3 omits zero
                    self.transport.responses[rpc] = {"vel_limit_value": limits}
                    self.assertEqual(loco.dispatch("move", move)["code"], "INVALID_ARG")
                    self.assertEqual(loco.dispatch("move", dict(move, vyaw=0))["state"], "accepted")
                    self.assertEqual(loco.dispatch("info", {})["velocity"]["vyaw"], 0)

    def test_canvas_vx_takeover_respects_new_asymmetric_firmware_limits(self):
        loco = self.plugins["loco"]
        rpc = "MotionControlMotionService/GetVelocityLimitValue"
        with patch.object(loco, "_start_stream"), patch.object(device, "_notify_async"):
            for old_speed, bound in ((1, 0.4), (-0.5, -0.2)):
                with self.subTest(old_speed=old_speed):
                    self.transport.responses[rpc] = {"vel_limit_value": dict(FIRMWARE_VEL_LIMITS)}
                    args = {"vx": old_speed, "duration": 1}
                    self.assertEqual(loco.dispatch("move", args)["state"], "accepted")
                    loco._velocity["forward"] = old_speed
                    self.transport.responses[rpc] = {"vel_limit_value": dict(
                        FIRMWARE_VEL_LIMITS, forward_velocity_limit_min=-0.2, forward_velocity_limit_max=0.4)}
                    rejected = loco.dispatch("move", args)
                    self.assertEqual(rejected["code"], "INVALID_ARG")
                    self.assertEqual(rejected["limits"]["vx"], [-0.2, 0.4])
                    self.assertEqual(loco.dispatch("move", dict(args, vx=bound))["state"], "accepted")
                    self.assertEqual(loco.dispatch("info", {})["velocity"]["vx"], bound)

    def test_loco_intersects_firmware_limits_and_converts_angular_units(self):
        self.transport.responses["MotionControlMotionService/GetVelocityLimitValue"] = {
            "vel_limit_value": {"forward_velocity_limit_min": -0.1, "forward_velocity_limit_max": 0.2,
                                "lateral_velocity_limit_min": -0.15, "lateral_velocity_limit_max": 0.15,
                                "angular_velocity_limit_min": -0.2, "angular_velocity_limit_max": 0.2}}
        loco = find_plugin(self.plugins, "loco")
        for args in ({"vx": 0.3}, {"vx": 0.1, "vyaw": 15}):
            result = loco.dispatch("move", dict(args, duration=1))
            self.assertEqual(result["code"], "INVALID_ARG")
            if "vyaw" in args:
                self.assertAlmostEqual(result["rate_limits_deg_s"][1], math.degrees(0.2))
        calls = self.transport.calls_to("MotionControlMotionService", "GetVelocityLimitValue")
        self.assertEqual(len(calls), 2)
        for url, _ in calls:
            self.assertIn("10.42.10.12:56322", url)

    def test_loco_move_rechecks_firmware_limits_after_an_accepted_walk(self):
        loco = find_plugin(self.plugins, "loco")
        args = {"vx": 0.4, "duration": 1}
        self.assertEqual(loco.dispatch("move", args)["state"], "accepted")
        loco.stop()
        frame_count = len(self.nodes.locomotion_pub.published)

        self.transport.responses["MotionControlMotionService/GetVelocityLimitValue"] = {
            "vel_limit_value": dict(FIRMWARE_VEL_LIMITS, forward_velocity_limit_max=0.2)}
        result = loco.dispatch("move", args)
        self.assertEqual(result["state"], "rejected")
        self.assertEqual(result["code"], "INVALID_ARG")
        self.assertEqual(result["limits"]["vx"], [-0.5, 0.2])
        self.assertEqual(len(self.nodes.locomotion_pub.published), frame_count)

    def test_loco_schema_declares_completion_and_interrupt_hooks(self):
        schema = find_plugin(self.plugins, "loco").get_tool()["inputSchema"]
        self.assertEqual(schema["x-completion"], {"actions": ["move"], "timeout": 75.0})
        system_actions = {"start", "stop", "info", "config"}
        visible = [name for name in schema["properties"]["action"]["enum"] if name not in system_actions]
        self.assertEqual(visible, ["move", "stop_move"])
        self.assertEqual(schema["x-action-params"]["move"]["params"],
                         ["vx", "vy", "vyaw", "duration"])
        self.assertTrue({"forward", "lateral", "angular", "axis_x", "axis_y", "axis_z", "yaw_z"}
                        .isdisjoint(schema["properties"]))
        for name, bounds in (("vx", (-0.5, 1)), ("vy", (-0.3, 0.3)), ("vyaw", (-180, 180))):
            field = schema["properties"][name]
            self.assertEqual(field["title"], name)
            self.assertEqual((field["minimum"], field["maximum"]), bounds)
        self.assertEqual(schema["if"]["not"]["properties"], {"vx": {"const": 0}, "vy": {"const": 0}})
        self.assertEqual(schema["then"]["properties"]["vyaw"], {"minimum": -45, "maximum": 45})
        self.assertNotIn("walk", schema["x-action-params"])
        self.assertEqual(schema["x-action-params"]["stop_move"]["params"], [])
        for hook in ("on_interrupt_motion", "on_interrupt_all"):
            self.assertEqual(schema["x-hooks"][hook], {"action": "stop_move"})

    def test_loco_move_ranges_are_visible_in_canvas_field_help(self):
        schema = find_plugin(self.plugins, "loco").get_tool()["inputSchema"]
        expected = {
            "vx": "[-0.5, 1] m/s",
            "vy": "[-0.3, 0.3] m/s",
            "vyaw": "原地相对转角 [-180, 180]°",
            "duration": "(0, 60] s",
        }
        self.assertEqual(set(expected), set(schema["x-action-params"]["move"]["params"]))
        for name, range_text in expected.items():
            with self.subTest(name=name):
                self.assertTrue(schema["properties"][name]["description"].startswith(range_text))
        yaw_help = schema["properties"]["vyaw"]["description"]
        self.assertIn("平移时相对转角 [-45, 45]°，", yaw_help)
        self.assertIn("[-45, 45]°/s", yaw_help)

    def test_loco_rejects_removed_walk_action(self):
        bundle = DriverBundle(self.plugins)
        self.assertIsNone(bundle.dispatch("loco", {"action": "walk", "vx": 0.1, "duration": 1}))
        self.assertEqual(self.nodes.locomotion_pub.published, [])

    def test_loco_move_reports_completion_after_duration_and_deceleration(self):
        loco = find_plugin(self.plugins, "loco")
        captured = self._capture_notifications()
        result = loco.dispatch("move", {"vx": 0.1, "duration": 0.2})
        self._wait_until(lambda: len(captured) == 1)
        loco.stop()
        self.assertEqual(captured[0][0:2], (result["action_id"], "completed"))
        self.assertEqual(captured[0][2]["duration"], 0.2)
        self.assertEqual(captured[0][3], "loco")
        payloads = [p["data"]["forward_velocity"] for p in self._loco_payloads()]
        self.assertGreater(max(payloads), 0)
        self.assertEqual(payloads[-loco.STOP_FRAMES:], [0.0] * loco.STOP_FRAMES)
        self.assertTrue(all(abs(b-a) <= loco.DECEL["forward"] / loco.RATE_HZ + 1e-9
                            for a, b in zip(payloads, payloads[1:])))

    def test_loco_lifecycle_stop_returns_idle_and_cancels_an_active_move(self):
        loco = find_plugin(self.plugins, "loco")
        bundle = DriverBundle(self.plugins)
        captured = self._capture_notifications()
        move = bundle.dispatch("loco", {"action": "move", "vx": 0.1, "duration": 30})
        self._wait_until(lambda: any(p["data"]["forward_velocity"] > 0 for p in self._loco_payloads()))
        self.assertEqual(bundle.dispatch("loco", {"action": "stop"}), {"state": "idle"})
        self._wait_until(lambda: len(captured) == 1)
        loco.stop()
        self.assertEqual(captured, [(move["action_id"], "cancelled", {"reason": "cancelled_by_request"}, "loco")])
        speeds = [p["data"]["forward_velocity"] for p in self._loco_payloads()]
        self.assertEqual(speeds[-loco.STOP_FRAMES:], [0.0] * loco.STOP_FRAMES)
        self.assertEqual(bundle.dispatch("loco", {"action": "stop"}), {"state": "idle"})

    def test_loco_canvas_stop_move_brakes_an_active_move(self):
        bundle = DriverBundle(self.plugins)
        captured = self._capture_notifications()
        move = bundle.dispatch("loco", {"action": "move", "vx": 0.1, "duration": 30})
        self.assertTrue(move["action_id"].startswith("loco_move_"))
        self._wait_until(lambda: any(p["data"]["forward_velocity"] > 0 for p in self._loco_payloads()))
        reply = bundle.dispatch("loco", {"action": "stop_move"})
        self.assertEqual(reply, {"state": "stopping", "stopping": move["action_id"]})
        self._wait_until(lambda: len(captured) == 1)
        self.assertEqual(captured[0][:2], (move["action_id"], "cancelled"))
        self.assertEqual(self._loco_payloads()[-1]["data"]["forward_velocity"], 0.0)
        self.assertEqual(bundle.dispatch("loco", {"action": "stop_move"}),
                         {"state": "idle", "stopping": None})

    def test_loco_new_command_settles_previous(self):
        loco = find_plugin(self.plugins, "loco")
        captured = self._capture_notifications()
        first = loco.dispatch("move", {"vx": 0.1, "duration": 30})
        second = loco.dispatch("move", {"vx": -0.1, "duration": 30})
        self._wait_until(lambda: len(captured) == 1)
        self.assertEqual(second["superseded"], first["action_id"])
        self.assertEqual(captured[0][0:2], (first["action_id"], "cancelled"))
        self.assertEqual(captured[0][2]["reason"], "superseded")
        loco.stop()
        self._wait_until(lambda: len(captured) == 2)

    def test_loco_takeover_cancels_expired_walk_before_zero_frame_is_confirmed(self):
        loco = find_plugin(self.plugins, "loco")
        captured = self._capture_notifications()
        publishing_zero = threading.Event()
        release = threading.Event()
        publish = self.nodes.publish_wrapper

        def pause_first_zero(name, frame):
            if frame["data"]["forward_velocity"] == 0 and not publishing_zero.is_set():
                publishing_zero.set()
                release.wait(3)
            return publish(name, frame)

        with patch.object(self.nodes, "publish_wrapper", side_effect=pause_first_zero):
            first = loco.dispatch("move", {"vx": 0.1, "duration": 0.15})
            try:
                self.assertTrue(publishing_zero.wait(2))
                second = loco.dispatch("move", {"vx": 0.1, "duration": 0.2})
                self.assertEqual(second["superseded"], first["action_id"])
                self._wait_until(lambda: len(captured) == 1)
                self.assertEqual(captured[0][:2], (first["action_id"], "cancelled"))
                self.assertEqual(captured[0][2]["reason"], "superseded")
            finally:
                release.set()
            self._wait_until(lambda: len(captured) == 2)
            self.assertEqual(captured[1][:2], (second["action_id"], "completed"))

    def test_loco_simultaneous_walks_settle_exactly_once(self):
        loco = find_plugin(self.plugins, "loco")
        captured = self._capture_notifications()
        first, second = run_concurrently(
            lambda: loco.dispatch("move", {"vx": 0.1, "duration": 30}),
            lambda: loco.dispatch("move", {"vx": -0.1, "duration": 30}))
        ids = {first["action_id"], second["action_id"]}
        self.assertEqual(len(ids), 2)
        self._wait_until(lambda: len(captured) == 1)
        self.assertNotEqual(loco._task["id"], captured[0][0])
        loco.stop()
        self._wait_until(lambda: len(captured) == 2)
        self.assertEqual({c[0] for c in captured}, ids)
        self.assertEqual([c[1] for c in captured], ["cancelled", "cancelled"])

    def test_loco_leaving_motion_stops_and_reports_error(self):
        loco = find_plugin(self.plugins, "loco")
        loco.MONITOR_S = 0.01
        captured = self._capture_notifications()
        result = loco.dispatch("move", {"vx": 0.1, "duration": 30})
        self._set_mc_state("DAMPING")
        self._wait_until(lambda: len(captured) == 1)
        loco.stop()
        self.assertEqual(captured[0][0:2], (result["action_id"], "error"))
        self.assertEqual(captured[0][2]["code"], "LEFT_MOTION")

    def test_loco_motion_prepare_brakes_to_zero_and_reports_one_error(self):
        loco = find_plugin(self.plugins, "loco")
        loco.MONITOR_S = 0.01
        self._set_mc_state("MOTION", "RUNNING")
        captured = self._capture_notifications()
        result = loco.dispatch("move", {"vx": 0.2, "duration": 30})
        self.assertEqual(result["state"], "accepted")
        self._wait_until(lambda: any(p["data"]["forward_velocity"] > 0 for p in self._loco_payloads()))
        self._set_mc_state("MOTION", "PREPARE")
        self._wait_until(lambda: len(captured) > 0)
        self.assertEqual(self._loco_payloads()[-1]["data"]["forward_velocity"], 0.0)
        self.assertEqual(loco.dispatch("move", {"vx": 0.2, "duration": 1})["code"], "NOT_READY")
        loco.stop()
        self.assertEqual(len(captured), 1)
        action_id, status, error, card = captured[0]
        self.assertEqual((action_id, status, card), (result["action_id"], "error", "loco"))
        self.assertEqual(error["code"], "LEFT_MOTION")
        self.assertIn("MOTION/PREPARE", error["reason"])

    def test_loco_publish_failure_reports_error(self):
        loco = find_plugin(self.plugins, "loco")
        captured = self._capture_notifications()
        with patch.object(self.nodes, "publish_wrapper", side_effect=RuntimeError("no encoder")):
            result = loco.dispatch("move", {"vx": 0.1, "duration": 30})
            self._wait_until(lambda: len(captured) == 1)
        self.assertEqual(captured[0][0:2], (result["action_id"], "error"))
        self.assertEqual(captured[0][2]["code"], "PUBLISH_FAILED")

    def test_loco_hung_state_reads_stop_walk_by_elapsed_time(self):
        loco = find_plugin(self.plugins, "loco")
        loco.MONITOR_S = 0.01
        loco.MONITOR_STALE_S = 0.2
        captured = self._capture_notifications()
        timeouts = []
        release = threading.Event()
        self.addCleanup(release.set)
        original = self.nodes.rpc.transport

        def transport(url, payload, timeout):
            if url.endswith("/GetAction") and hung:
                timeouts.append(timeout)
                release.wait(10)           # a GetAction that never answers in time
            return original(url, payload, timeout)

        hung = False
        with patch.object(self.nodes.rpc, "transport", transport):
            result = loco.dispatch("move", {"vx": 0.1, "duration": 30})
            hung = True
            started = time.monotonic()
            self._wait_until(lambda: len(captured) == 1)
        self.assertLess(time.monotonic() - started, 1.5)
        self.assertEqual(captured[0][0:2], (result["action_id"], "error"))
        self.assertEqual(captured[0][2]["code"], "STATE_UNAVAILABLE")
        self.assertEqual(timeouts[0], loco.MONITOR_RPC_TIMEOUT_S)
        self.assertEqual(self._loco_payloads()[-1]["data"]["forward_velocity"], 0.0)

    def test_loco_failed_stop_frame_reports_publish_failure_not_completion(self):
        loco = find_plugin(self.plugins, "loco")
        captured = self._capture_notifications()
        real_publish = self.nodes.publish_wrapper

        def publish(name, payload):
            if payload["data"]["forward_velocity"] == 0.0:
                raise RuntimeError("link down")
            return real_publish(name, payload)

        with patch.object(self.nodes, "publish_wrapper", side_effect=publish):
            result = loco.dispatch("move", {"vx": 0.1, "duration": 0.2})
            self._wait_until(lambda: len(captured) == 1)
            time.sleep(0.05)
        self.assertEqual(len(captured), 1)
        self.assertEqual(captured[0][0:2], (result["action_id"], "error"))
        self.assertEqual(captured[0][2]["code"], "PUBLISH_FAILED")
        self.assertIsNone(loco._thread)

    def test_loco_rejects_walk_when_firmware_limits_unusable(self):
        loco = find_plugin(self.plugins, "loco")
        bad = dict(FIRMWARE_VEL_LIMITS)
        cases = {
            "rpc_rejected": {"header": {"code": "1", "msg": "busy"}},
            "missing": {"header": {"code": "0"}},
            "empty": {"vel_limit_value": {}},
            "non_numeric": {"vel_limit_value": dict(bad, forward_velocity_limit_max="fast")},
            "bool": {"vel_limit_value": dict(bad, lateral_velocity_limit_max=True)},
            "nan": {"vel_limit_value": dict(bad, angular_velocity_limit_max=float("nan"))},
            "angular_overflow": {"vel_limit_value": dict(bad, angular_velocity_limit_max=1e308)},
            "inverted": {"vel_limit_value": dict(bad, forward_velocity_limit_min=0.5,
                                                 forward_velocity_limit_max=0.2)},
            "excludes_zero": {"vel_limit_value": dict(bad, lateral_velocity_limit_min=0.1)},
        }
        for name, response in cases.items():
            with self.subTest(name):
                self.transport.responses["MotionControlMotionService/GetVelocityLimitValue"] = response
                result = loco.dispatch("move", {"vx": 0.1, "duration": 1})
                self.assertEqual(result["code"], "NOT_READY")
        self.assertEqual(self.nodes.locomotion_pub.published, [])
        self.transport.responses["MotionControlMotionService/GetVelocityLimitValue"] = {
            "vel_limit_value": dict(FIRMWARE_VEL_LIMITS)}
        self.assertEqual(loco.dispatch("move", {"vx": 0.1, "duration": 1})["state"], "accepted")
        loco.stop()
        self.transport.responses["MotionControlMotionService/GetVelocityLimitValue"] = cases["rpc_rejected"]
        self.assertEqual(loco.dispatch("move", {"vx": 0.1, "duration": 1})["code"], "NOT_READY")

    def test_loco_omitted_firmware_limit_field_means_zero(self):
        # proto3 JSON drops zero-valued fields: no forward min = no reversing.
        limits = dict(FIRMWARE_VEL_LIMITS)
        del limits["forward_velocity_limit_min"]
        self.transport.responses["MotionControlMotionService/GetVelocityLimitValue"] = {
            "vel_limit_value": limits}
        loco = find_plugin(self.plugins, "loco")
        result = loco.dispatch("move", {"vx": -0.1, "duration": 1})
        self.assertEqual(result["code"], "INVALID_ARG")
        self.assertEqual(result["limits"]["vx"], [0.0, 1.0])

    def test_waist_control_publishes_wrapper(self):
        waist = find_plugin(self.plugins, "waist_control")
        waist.dispatch("send", {"pitch": 0.2, "height": -0.1})
        (msg,) = self.nodes.waist_pub.published
        payload = json.loads(b"".join(msg.data))
        self.assertEqual(payload["waist_pitch"], 0.2)
        self.assertEqual(payload["waist_height"], -0.1)

    def test_waist_control_rejects_out_of_range(self):
        waist = find_plugin(self.plugins, "waist_control")
        with self.assertRaises(ValueError):
            waist.dispatch("send", {"yaw": 2.0})

    def test_face_play_and_cancel(self):
        # play / cancel go to MDU :52893 SkillPilotService (dev guide v3.3); the v3.2
        # /skill/pilot/face/play ROS 2 topic has no consumer on shipped robots.
        face = find_plugin(self.plugins, "face_play")
        with patch.object(device, "_acp_notify"):
            face.dispatch("play", {"e_path": "/agibot/data/resources/default/emoticon/smile"})
        ((url, play),) = self.transport.calls_to("SkillPilotService", "PlayEmoticon")
        self.assertEqual(url, "http://10.42.10.12:52893/rpc/aimdk.protocol.SkillPilotService/PlayEmoticon")
        self.assertEqual(play["e_path"], "/agibot/data/resources/default/emoticon/smile")
        self.assertEqual((play["e_id"], play["repeat"], play["priority"]), (-1, 1, 440))
        face.dispatch("cancel", {})
        ((_, stop),) = self.transport.calls_to("SkillPilotService", "StopEmoticon")
        self.assertEqual(stop["priority"], 440)
        self.assertFalse(any("face/play" in topic for topic in self.nodes.robot.publishers))

    # -- arm / head / hand JointState publishers --

    def test_arm_control_publishes_jointstate_with_zero_velocity(self):
        arm = find_plugin(self.plugins, "arm_control")
        arm.dispatch("send", {"left": [0.0] * 7, "duration_ms": 0})
        pub = self.nodes.arm_command_pub
        (msg,) = pub.published
        self.assertEqual(len(msg.name), 7)
        self.assertEqual(msg.name[0], "left_shoulder_pitch_joint")
        self.assertEqual(msg.velocity, [0.0] * 7)
        self.assertEqual(msg.effort, [0.0] * 7)

    def test_arm_send_long_hold_can_be_stopped_and_replaced(self):
        arm = find_plugin(self.plugins, "arm_control")
        self.addCleanup(arm.stop)
        publisher = self.nodes.arm_command_pub
        repeat = threading.Event()
        publish = publisher.publish

        def observe(frame):
            publish(frame)
            if len(publisher.published) >= 2:
                repeat.set()

        with patch.object(publisher, "publish", side_effect=observe):
            result = arm.dispatch("send", {"left": [0.] * 7, "duration_ms": 120_000})
            self.assertEqual(result["duration_ms"], 120_000)
            self.assertTrue(repeat.wait(1.))
            thread = self.nodes._arm_repeat_channel.thread
            self.assertEqual(arm.dispatch("stop", {})["state"], "idle")
            self.assertFalse(thread.is_alive())
        count = len(publisher.published)
        arm.dispatch("send", {"right": [0.] * 7, "duration_ms": 0})
        self.assertEqual(len(publisher.published), count + 1)
        with self.assertRaisesRegex(ValueError, "duration_ms"):
            arm.dispatch("send", {"left": [0.] * 7, "duration_ms": -1})

    def test_arm_stop_reports_unconfirmed_writer_and_allows_retry(self):
        arm = find_plugin(self.plugins, "arm_control")
        with patch.object(self.nodes, "_arm_repeat_channel", create=True) as channel:
            channel.stop.side_effect = [RuntimeError("arm_write_thread_stop_unconfirmed"), None]
            self.assertEqual(arm.dispatch("stop", {}), {
                "state": "error", "error": "arm_write_thread_stop_unconfirmed"})
            self.assertEqual(arm.dispatch("stop", {}), {"state": "idle"})
            self.assertEqual(channel.stop.call_count, 2)

    def test_arm_control_rejects_wrong_count(self):
        arm = find_plugin(self.plugins, "arm_control")
        with self.assertRaises(ValueError):
            arm.dispatch("send", {"left": [0.0, 0.1]})

    def test_arm_control_rejects_out_of_limits(self):
        arm = find_plugin(self.plugins, "arm_control")
        with self.assertRaises(ValueError):
            arm.dispatch("send", {"left": [9.9] + [0.0] * 6})

    def test_head_control_publishes_and_clamps(self):
        head = find_plugin(self.plugins, "head_control")
        head.dispatch("send", {"yaw": 0.5, "duration_ms": 0})
        (msg,) = self.nodes.neck_command_pub.published
        self.assertEqual(msg.name, ["head_yaw_joint"])
        with self.assertRaises(ValueError):
            head.dispatch("send", {"yaw": 1.2})

    def test_head_control_stop_ends_hold_and_replacement_takes_over(self):
        head = find_plugin(self.plugins, "head_control")
        self.addCleanup(head.stop)
        publisher = self.nodes.neck_command_pub
        repeat = threading.Event()
        publish = publisher.publish

        def observe(frame):
            publish(frame)
            if len(publisher.published) >= 2:
                repeat.set()

        with patch.object(publisher, "publish", side_effect=observe):
            head.dispatch("look_left", {"duration_ms": 120_000})
            self.assertTrue(repeat.wait(1.))
            thread = self.nodes._neck_repeat_channel.thread
            self.assertEqual(head.dispatch("stop", {})["state"], "idle")
            self.assertFalse(thread.is_alive())
            count = len(publisher.published)
            time.sleep(0.05)
            self.assertEqual(len(publisher.published), count)
            head.dispatch("look_right", {"duration_ms": 120_000})
            replaced = self.nodes._neck_repeat_channel.thread
            head.dispatch("center", {"duration_ms": 0})
            self.assertFalse(replaced.is_alive())
            count = len(publisher.published)
            time.sleep(0.05)
            self.assertEqual(len(publisher.published), count)
        msg = publisher.published[-1]
        self.assertEqual(dict(zip(msg.name, msg.position)),
                         {"head_yaw_joint": 0.0, "head_pitch_joint": 0.0})

    def test_head_control_hold_does_not_take_the_arm_lease(self):
        head = find_plugin(self.plugins, "head_control")
        arm = find_plugin(self.plugins, "arm_control")
        self.addCleanup(head.stop)
        self.addCleanup(arm.stop)
        head.dispatch("look_up", {"duration_ms": 120_000})
        self.assertEqual(arm.dispatch("send", {"left": [0.] * 7, "duration_ms": 0})["state"], "published")

    def test_head_stop_reports_unconfirmed_writer_and_allows_retry(self):
        head = find_plugin(self.plugins, "head_control")
        with patch.object(self.nodes, "_neck_repeat_channel", create=True) as channel:
            channel.stop.side_effect = [RuntimeError("joint_write_thread_stop_unconfirmed"), None]
            self.assertEqual(head.dispatch("stop", {}), {
                "state": "error", "error": "joint_write_thread_stop_unconfirmed"})
            self.assertEqual(head.dispatch("stop", {}), {"state": "idle"})

    def test_head_control_presets_ignore_retained_position_fields(self):
        head = find_plugin(self.plugins, "head_control")
        args = {"yaw": -1, "pitch": 0, "duration_ms": 0}
        for action, expected in (
            ("look_left", {"head_yaw_joint": 0.6, "head_pitch_joint": 0.0}),
            ("look_right", {"head_yaw_joint": -0.6, "head_pitch_joint": 0.0}),
            ("look_up", {"head_yaw_joint": 0.0, "head_pitch_joint": 0.15}),
            ("look_down", {"head_yaw_joint": 0.0, "head_pitch_joint": -0.3}),
            ("center", {"head_yaw_joint": 0.0, "head_pitch_joint": 0.0}),
            ("set_position", {"head_yaw_joint": -1.0, "head_pitch_joint": 0.0}),
        ):
            with self.subTest(action=action):
                self.assertEqual(head.dispatch(action, args)["joints"], expected)
                msg = self.nodes.neck_command_pub.published[-1]
                self.assertEqual(dict(zip(msg.name, msg.position)), expected)

    def test_hand_control_publishes_with_hand_type(self):
        hand = find_plugin(self.plugins, "hand_control")
        hand.dispatch("send", {"right": [100, 200], "hand_type": "O10Hand"})
        (msg,) = self.nodes.hand_command_pub.published
        self.assertEqual(msg.name, ["right_hand_joint_0", "right_hand_joint_1"])
        self.assertEqual(msg.header.frame_id, "O10Hand")
        with self.assertRaises(ValueError):
            hand.dispatch("send", {"left": [3000]})

    def test_hand_control_rejects_unknown_type(self):
        hand = find_plugin(self.plugins, "hand_control")
        with self.assertRaises(ValueError):
            hand.dispatch("send", {"left": [0], "hand_type": "RobotHand"})

    def test_readable_hand_and_head_actions(self):
        hand = find_plugin(self.plugins, "hand_control").get_tool()
        head = find_plugin(self.plugins, "head_control").get_tool()
        hand_actions = hand["inputSchema"]["properties"]["action"]["enum"]
        head_actions = head["inputSchema"]["properties"]["action"]["enum"]
        self.assertTrue({"open", "close", "set_position"}.issubset(hand_actions))
        self.assertNotIn("open_left", hand_actions)
        self.assertEqual(hand["inputSchema"]["properties"]["side"]["enum"],
                         ["left", "right", "both"])
        self.assertTrue({"look_left", "look_right", "look_up", "look_down", "center",
                         "set_position"}.issubset(head_actions))

    def test_hand_open_selects_side_in_one_action(self):
        hand = find_plugin(self.plugins, "hand_control")
        hand.dispatch("open", {"side": "left"})
        (msg,) = self.nodes.hand_command_pub.published
        self.assertEqual(msg.name, [f"left_hand_joint_{index}" for index in range(6)])
        self.assertEqual(msg.position, [0] * 6)

    # -- HDU RPCs: TTS/media playback, audio volume, microphone selection, resources --

    def test_tts_speak_posts_to_hdu_59301(self):
        tts = find_plugin(self.plugins, "tts")
        self.transport.responses["TTSService"] = {"header": {"code": "0"}, "trace_id": "t-1"}
        result = tts.dispatch("speak", {"text": "你好"})
        (url, body), = self.transport.calls_to("TTSService", "PlayTTS")
        self.assertIn("10.42.10.10:59301", url)
        self.assertEqual(body["text"], "你好")
        self.assertEqual(body["priority_level"], "INTERACTION_L6")
        self.assertTrue(body["is_interrupted"])
        self.assertEqual(result["trace_id"], "t-1")

    def test_tts_rejects_text_too_long_to_finish_in_one_action(self):
        tts = find_plugin(self.plugins, "tts")
        with self.assertRaises(ValueError):
            tts.dispatch("speak", {"text": "字" * (device.TTS_MAX_TOTAL_CHARS + 1)})
        self.assertEqual(self.transport.calls_to("TTSService", "PlayTTS"), [])

    def test_tts_text_that_fits_one_call_is_not_capped(self):
        # 1024 ASCII bytes fit one PlayTTS call, as they did before splitting existed.
        tts = find_plugin(self.plugins, "tts")
        text = "a" * device.TTS_MAX_TEXT_BYTES
        with patch.object(device, "_acp_notify"):
            result = tts.dispatch("speak", {"text": text})
            tts.dispatch("stop", {})
        (_, body), = self.transport.calls_to("TTSService", "PlayTTS")
        self.assertEqual(body["text"], text)
        self.assertNotIn("pieces", result)

    def test_split_tts_text_keeps_short_text_whole(self):
        self.assertEqual(device._split_tts_text("你好。"), ["你好。"])
        self.assertEqual(device._split_tts_text(""), [""])

    def test_split_tts_text_cuts_at_sentence_ends_within_the_byte_limit(self):
        sentences = ["这是第%d句话，内容稍微长一点。" % i for i in range(40)]
        text = "".join(sentences)
        pieces = device._split_tts_text(text)
        self.assertGreater(len(pieces), 1)
        self.assertEqual("".join(pieces), text)
        for piece in pieces:
            self.assertLessEqual(len(piece.encode("utf-8")), device.TTS_MAX_TEXT_BYTES)
            self.assertTrue(piece.endswith("。"), piece[-5:])

    def test_split_tts_text_falls_back_to_commas_then_characters(self):
        clauses = "，".join(["逗号分开的一小段话"] * 60)          # no sentence end at all
        pieces = device._split_tts_text(clauses)
        self.assertEqual("".join(pieces), clauses)
        self.assertTrue(all(len(p.encode("utf-8")) <= device.TTS_MAX_TEXT_BYTES for p in pieces))
        self.assertTrue(all(p.endswith("，") for p in pieces[:-1]))
        plain = "字" * 400                                          # no punctuation at all
        pieces = device._split_tts_text(plain)
        self.assertEqual("".join(pieces), plain)
        self.assertEqual([len(p.encode("utf-8")) for p in pieces], [1023, 177])

    def _long_speech(self):
        # 3 bytes per character: 340 characters just fit one PlayTTS call.
        first, second = "甲" * 300 + "。", "乙" * 50 + "。"
        return first, second, first + second

    def test_tts_long_text_plays_its_pieces_in_turn_as_one_action(self):
        tts = find_plugin(self.plugins, "tts")
        tts._POLL_INTERVAL_S = 0.01
        first, second, text = self._long_speech()
        traces = iter(["t-1", "t-2"])
        self.transport.handler = lambda url, service: (
            {"trace_id": next(traces)} if service.startswith("TTSService/PlayTTS")
            else {"state": 2})
        settled = threading.Event()
        with patch.object(device, "_fire_hook") as fire, \
             patch.object(device, "_acp_notify", side_effect=lambda *args: settled.set()) as notify:
            result = tts.dispatch("speak", {"text": text})
            self.assertTrue(settled.wait(2), "no ACP completion")
        self.assertEqual([body["text"] for _, body in self.transport.calls_to("TTSService", "PlayTTS")],
                         [first, second])
        self.assertEqual((result["pieces"], result["piece"]), (2, 1))
        notify.assert_called_once()
        action_id, status, payload, tool = notify.call_args.args
        self.assertEqual((action_id, status, tool), (result["action_id"], "completed", "tts"))
        self.assertEqual((payload["piece"], payload["pieces"], payload["trace_id"]), (2, 2, "t-2"))
        # The talking face starts once and ends once, not between the pieces.
        self.assertEqual(fire.call_args_list, [call("on_speaking"),
                                               call("on_idle", {"after_speech": True})])

    def test_tts_stop_during_a_long_text_drops_the_remaining_pieces(self):
        tts = find_plugin(self.plugins, "tts")
        tts._POLL_INTERVAL_S = 0.05
        _, _, text = self._long_speech()
        self.transport.responses["TTSService/PlayTTS"] = {"trace_id": "t-1"}
        self.transport.responses["TTSService/GetAudioStatus"] = {"state": 1}   # still playing
        with patch.object(device, "_acp_notify") as notify:
            result = tts.dispatch("speak", {"text": text})
            self.assertEqual(tts.dispatch("stop", {})["state"], "idle")
            time.sleep(0.3)
        self.assertEqual(len(self.transport.calls_to("TTSService", "PlayTTS")), 1)
        self.assertEqual(tts._pending_pieces, [])
        (_, body), = self.transport.calls_to("TTSService", "StopTTSTraceId")
        self.assertEqual(body["trace_id"], "t-1")
        notify.assert_called_once()
        self.assertEqual(notify.call_args.args[:2], (result["action_id"], "cancelled"))

    def test_tts_new_speak_replaces_the_rest_of_a_long_text(self):
        tts = find_plugin(self.plugins, "tts")
        tts._POLL_INTERVAL_S = 0.2
        _, _, text = self._long_speech()
        self.transport.responses["TTSService/PlayTTS"] = {"trace_id": "t-long"}
        self.transport.responses["TTSService/GetAudioStatus"] = {"state": 1}
        with patch.object(device, "_acp_notify"):
            tts.dispatch("speak", {"text": text})
            self.transport.responses["TTSService/PlayTTS"] = {"trace_id": "t-short"}
            tts.dispatch("speak", {"text": "换个话题。"})
            self.assertEqual(tts._pending_pieces, [])
            tts.dispatch("stop", {})

    def test_tts_failed_second_piece_reports_error(self):
        tts = find_plugin(self.plugins, "tts")
        tts._POLL_INTERVAL_S = 0.01
        _, _, text = self._long_speech()
        replies = iter([{"trace_id": "t-1"}, {"is_sucess": False, "error_message": "busy"}])
        self.transport.handler = lambda url, service: (
            next(replies) if service.startswith("TTSService/PlayTTS") else {"state": 2})
        settled = threading.Event()
        with patch.object(device, "_acp_notify", side_effect=lambda *args: settled.set()) as notify:
            result = tts.dispatch("speak", {"text": text})
            self.assertTrue(settled.wait(2), "no ACP completion")
        notify.assert_called_once()
        action_id, status, payload, _ = notify.call_args.args
        self.assertEqual((action_id, status), (result["action_id"], "error"))
        self.assertIn("piece 2", payload["error"])
        self.assertIn("busy", payload["error"])

    def test_tts_schema_declares_x_completion(self):
        schema = find_plugin(self.plugins, "tts").get_tool()["inputSchema"]
        self.assertEqual(schema["x-completion"],
                         {"actions": ["speak", "play_media"], "timeout": 180})

    def test_tts_speak_reports_acp_completion(self):
        # speak is a long-running action: dispatch returns immediately with an
        # action_id and a daemon worker polls GetAudioStatus until state 2
        # (播报完成), then POSTs the ACP completion.
        captured = []
        original_notify = device._acp_notify
        device._acp_notify = lambda action_id, status, result, tool="": captured.append(
            (action_id, status, result, tool))
        try:
            tts = find_plugin(self.plugins, "tts")
            tts._POLL_INTERVAL_S = 0.02
            self.transport.responses["TTSService/PlayTTS"] = {"header": {"code": "0"},
                                                              "trace_id": "t-7"}
            self.transport.responses["TTSService/GetAudioStatus"] = {"state": 2}
            result = tts.dispatch("speak", {"text": "你好"})
            self.assertEqual(result["state"], "playing")
            self.assertTrue(result["action_id"].startswith("tts_speak_"))
            self.assertEqual(result["trace_id"], "t-7")
            deadline = time.time() + 5
            while not captured and time.time() < deadline:
                time.sleep(0.02)
            (action_id, status, payload, tool_name), = captured
            self.assertEqual(action_id, result["action_id"])
            self.assertEqual(status, "completed")
            self.assertEqual(payload["trace_id"], "t-7")
            self.assertEqual(payload["final_state"], 2)
            self.assertEqual(tool_name, "tts")
        finally:
            device._acp_notify = original_notify

    def test_tts_completes_using_submitted_trace_when_hdu_omits_it(self):
        for action, method, args in (
            ("speak", "PlayTTS", {"text": "你好"}),
            ("play_media", "PlayMediaFile", {"file_name": "intro.mp4", "trace_id": "media-1"}),
        ):
            with self.subTest(action=action):
                tts = find_plugin(self.plugins, "tts")
                tts._POLL_INTERVAL_S = 0.01
                self.transport.calls.clear()
                self.transport.responses[f"TTSService/{method}"] = {"header": {"code": "0"}}
                self.transport.responses["TTSService/GetAudioStatus"] = {
                    "status": "success", "data": {"audio_status": "2"},
                }
                completed = threading.Event()
                with patch.object(device, "_acp_notify", side_effect=lambda *args: completed.set()) as notify:
                    result = tts.dispatch(action, args)
                    self.assertTrue(completed.wait(2), "no ACP completion")
                    (action_id, status, payload, tool_name), _ = notify.call_args
                (_, play_body), = self.transport.calls_to("TTSService", method)
                (_, poll_body), = self.transport.calls_to("TTSService", "GetAudioStatus")
                self.assertTrue(play_body["trace_id"])
                self.assertEqual(poll_body["trace_id"], play_body["trace_id"])
                self.assertEqual(result["trace_id"], play_body["trace_id"])
                if "trace_id" in args:
                    self.assertEqual(play_body["trace_id"], args["trace_id"])
                self.assertEqual(action_id, result["action_id"])
                self.assertEqual((status, tool_name, payload["final_state"]), ("completed", "tts", 2))

    def test_tts_reports_aimdk_playback_terminal_states(self):
        tts = find_plugin(self.plugins, "tts")
        tts._POLL_INTERVAL_S = 0.01
        self.transport.responses["TTSService/PlayTTS"] = {"trace_id": "hdu-tts"}
        for terminal, expected in (("TTSStatusType_End", "completed"),
                                   ("TTSStatusType_Stop", "cancelled"),
                                   ("TTSStatusType_Error", "error"),
                                   (3, "completed")):
            with self.subTest(terminal=terminal):
                statuses = [
                    {"tts_status": {"tts_status": "TTSStatusType_NOTInQue"}},
                    {"tts_status": {"tts_status": "TTSStatusType_InQue"}},
                    {"tts_status": {"tts_status": 2}},
                    {"tts_status": {"tts_status": terminal, "error_message": "speaker unavailable"}},
                ]
                settled = threading.Event()
                with patch.object(tts.nodes.rpc, "get_audio_status", side_effect=statuses) as poll, \
                     patch.object(device, "_acp_notify", side_effect=lambda *args: settled.set()) as notify:
                    play = tts.dispatch("speak", {"text": "你好"})
                    self.assertTrue(settled.wait(2), "no ACP completion")
                    (action_id, status, payload, tool_name), _ = notify.call_args
                self.assertEqual(poll.call_count, len(statuses))
                self.assertEqual((action_id, status, tool_name), (play["action_id"], expected, "tts"))
                self.assertEqual(payload["last_status"], terminal)
                if expected == "error":
                    self.assertEqual(payload["error"], "speaker unavailable")

    def test_tts_completes_when_playing_trace_leaves_queue(self):
        tts = find_plugin(self.plugins, "tts")
        tts._POLL_INTERVAL_S = 0.01
        self.transport.responses["TTSService/PlayTTS"] = {"trace_id": "hdu-tts"}
        statuses = [
            ("hdu-tts", "TTSStatusType_NOTInQue"),
            ("other-tts", "TTSStatusType_Playing"),
            ("hdu-tts", "TTSStatusType_NOTInQue"),
            ("hdu-tts", "TTSStatusType_NOTInQue"),
            ("hdu-tts", "TTSStatusType_Playing"),
            ("hdu-tts", "TTSStatusType_NOTInQue"),
            ("hdu-tts", "TTSStatusType_Playing"),
            ("hdu-tts", "TTSStatusType_NOTInQue"),
            ("hdu-tts", 7),
        ]
        responses = [{"tts_status": {"trace_id": trace, "tts_status": state}}
                     for trace, state in statuses]
        settled = threading.Event()
        with patch.object(tts.nodes.rpc, "get_audio_status", side_effect=responses) as poll, \
             patch.object(device, "_acp_notify", side_effect=lambda *args: settled.set()) as notify:
            play = tts.dispatch("speak", {"text": "你好"})
            self.assertTrue(settled.wait(2), "no ACP completion")
            (action_id, status, payload, _), _ = notify.call_args
        self.assertEqual(poll.call_count, len(responses))
        self.assertEqual((action_id, status), (play["action_id"], "completed"))
        self.assertEqual(payload["completion_source"], "playing_then_not_in_queue")

    def test_tts_completion_from_matching_ros_event_while_rpc_has_no_terminal_state(self):
        class FakeTtsStatus:
            @classmethod
            def FromString(cls, payload):
                trace_id, state = payload.decode().split(":")
                return types.SimpleNamespace(trace_id=trace_id, tts_status=int(state), error_message="")

        sdk = types.ModuleType("aimdk.protocol.interaction.tts_service_pb2")
        sdk.TTSStatus = FakeTtsStatus
        with patch.dict(sys.modules, {sdk.__name__: sdk}):
            tts = device.TtsPlugin(self.nodes)
        tts._POLL_INTERVAL_S = 0.01
        callback = dict(self.nodes.robot.subscriptions)[tts._STATUS_TOPIC]
        self.transport.responses["TTSService/PlayTTS"] = {"trace_id": "hdu-tts"}
        settled = threading.Event()
        intermediate_events = []

        def poll(trace_id):
            callback(types.SimpleNamespace(data=b"unrelated:3"))
            intermediate_events.append(tts._terminal_event)
            callback(types.SimpleNamespace(data=b"hdu-tts:2"))
            intermediate_events.append(tts._terminal_event)
            callback(types.SimpleNamespace(data=b"hdu-tts:3"))
            return {"tts_status": {"tts_status": "TTSStatusType_NOTInQue"}}

        with patch.object(self.nodes.rpc, "get_audio_status", side_effect=poll), \
             patch.object(device, "_acp_notify", side_effect=lambda *args: settled.set()) as notify:
            play = tts.dispatch("speak", {"text": "你好"})
            self.assertTrue(settled.wait(2), "no ACP completion")
            callback(types.SimpleNamespace(data=b"hdu-tts:3"))
            notify.assert_called_once()
            action_id, status, payload, tool = notify.call_args.args
        self.assertEqual((action_id, status, tool), (play["action_id"], "completed", "tts"))
        self.assertEqual(payload["completion_source"], "tts_status_topic")
        self.assertEqual(intermediate_events, [None, None])

    def test_tts_estimated_duration_requires_consecutive_missing_states(self):
        tts = find_plugin(self.plugins, "tts")
        tts._play_action_id = "timed-speak"
        tts._POLL_INTERVAL_S = 1.0   # 用秒级时钟走完预估时长（4 s）
        elapsed = 0.0

        def advance(seconds):
            nonlocal elapsed
            elapsed += seconds

        clock = types.SimpleNamespace(monotonic=lambda: elapsed, sleep=advance, time=time.time)
        missing = {"tts_status": {"trace_id": "hdu-tts", "tts_status": "TTSStatusType_NOTInQue"}}
        queued = {"tts_status": {"trace_id": "hdu-tts", "tts_status": "TTSStatusType_InQue"}}
        responses = [missing, missing, missing, queued, missing, missing]
        with patch.object(device, "time", clock), \
             patch.object(self.nodes.rpc, "get_audio_status", side_effect=responses) as poll, \
             patch.object(device, "_acp_notify") as notify:
            tts._play_worker("timed-speak", "hdu-tts", "speak", {}, estimated_wait_s=4.0)

        self.assertEqual(poll.call_count, len(responses))
        notify.assert_called_once()
        action_id, status, payload, tool = notify.call_args.args
        self.assertEqual((action_id, status, tool), ("timed-speak", "completed", "tts"))
        self.assertEqual(payload["completion_source"], "estimated_duration_then_not_in_queue")

    def test_tts_play_media_error_state_reports_error(self):
        # state 3 (异常) must surface as an ACP error, not a completion.
        captured = []
        original_notify = device._acp_notify
        device._acp_notify = lambda action_id, status, result, tool="": captured.append(
            (action_id, status, result, tool))
        try:
            tts = find_plugin(self.plugins, "tts")
            tts._POLL_INTERVAL_S = 0.02
            self.transport.responses["TTSService/PlayMediaFile"] = {"trace_id": "t-8"}
            self.transport.responses["TTSService/GetAudioStatus"] = {"data": {"state": 3}}
            result = tts.dispatch("play_media", {"file_name": "intro.mp4"})
            self.assertEqual(result["state"], "playing")
            deadline = time.time() + 5
            while not captured and time.time() < deadline:
                time.sleep(0.02)
            (action_id, status, payload, tool_name), = captured
            self.assertEqual(status, "error")
            self.assertEqual(payload["final_state"], 3)
            self.assertEqual(tool_name, "tts")
        finally:
            device._acp_notify = original_notify

    def test_tts_stop_settles_pending_waiter(self):
        # stop_trace_id must invalidate the polling worker AND post an immediate
        # cancelled — a silent id clear leaves the ACP barrier pending to timeout.
        captured = []
        original_notify = device._acp_notify
        device._acp_notify = lambda action_id, status, result, tool="": captured.append(
            (action_id, status, result, tool))
        try:
            tts = find_plugin(self.plugins, "tts")
            tts._POLL_INTERVAL_S = 0.2  # long enough to still be polling
            self.transport.responses["TTSService/GetAudioStatus"] = {"state": 1}
            result = tts.dispatch("speak", {"text": "你好"})
            tts.dispatch("stop_trace_id", {"trace_id": ""})
            time.sleep(0.5)
            # Other asynchronous card tests can still be posting completions.
            (_, status, _, tool_name), = [entry for entry in captured if entry[0] == result["action_id"]]
            self.assertEqual(status, "cancelled")
            self.assertEqual(tool_name, "tts")
        finally:
            device._acp_notify = original_notify

    def test_tts_stop_unrelated_trace_does_not_cancel_current_waiter(self):
        captured = []
        original_notify = device._acp_notify
        device._acp_notify = lambda *args: captured.append(args)
        try:
            tts = find_plugin(self.plugins, "tts")
            tts._POLL_INTERVAL_S = 0.2
            self.transport.responses["TTSService/PlayTTS"] = {"trace_id": "t-current"}
            self.transport.responses["TTSService/GetAudioStatus"] = {"state": 1}
            result = tts.dispatch("speak", {"text": "当前播报"})
            tts.dispatch("stop_trace_id", {"trace_id": "t-old"})
            self.assertEqual(tts._play_action_id, result["action_id"])
            self.assertEqual(captured, [])
            tts.dispatch("stop", {})
        finally:
            device._acp_notify = original_notify

    def test_tts_framework_stop_interrupts_current_playback(self):
        # 6th PR review: the framework "stop" action must physically silence the
        # audio (StopTTSTraceId with the active trace_id) and settle the ACP
        # waiter — not just acknowledge "idle" while the voice keeps playing.
        # 7th PR review: settling also means an immediate cancelled post.
        captured = []
        original_notify = device._acp_notify
        device._acp_notify = lambda action_id, status, result, tool="": captured.append(
            (action_id, status, result, tool))
        try:
            tts = find_plugin(self.plugins, "tts")
            tts._POLL_INTERVAL_S = 0.2  # long enough to still be polling
            self.transport.responses["TTSService/PlayTTS"] = {"trace_id": "t-active"}
            self.transport.responses["TTSService/GetAudioStatus"] = {"state": 1}
            result = tts.dispatch("speak", {"text": "长文本播报"})
            self.assertEqual(tts.dispatch("stop", {})["state"], "idle")
            (url, body), = self.transport.calls_to("TTSService", "StopTTSTraceId")
            self.assertEqual(body["trace_id"], "t-active")
            time.sleep(0.5)
            (action_id, status, _, tool_name), = captured
            self.assertEqual(action_id, result["action_id"])
            self.assertEqual(status, "cancelled")
            self.assertEqual(tool_name, "tts")
        finally:
            device._acp_notify = original_notify

    def test_tts_not_yet_played_state_keeps_polling(self):
        # GetAudioStatus returning 0 (未播) right after PlayTTS is accepted is a
        # normal race, not a playback error — the worker must keep polling until
        # state flips to playing/finished (the timeout is the backstop).
        captured = []
        original_notify = device._acp_notify
        device._acp_notify = lambda action_id, status, result, tool="": captured.append(
            (action_id, status, result, tool))
        try:
            tts = find_plugin(self.plugins, "tts")
            tts._POLL_INTERVAL_S = 0.02
            self.transport.responses["TTSService/PlayTTS"] = {"trace_id": "t-slow"}
            # every poll answers 未播 (state 0) — the worker must not error out
            self.transport.responses["TTSService/GetAudioStatus"] = {"state": 0}
            tts.dispatch("speak", {"text": "刚开始还没播"})
            time.sleep(0.4)
            self.assertEqual(captured, [], "state 0 (未播) must be treated as pending")
            # flip to finished → the same worker reports completion
            self.transport.responses["TTSService/GetAudioStatus"] = {"state": 2}
            deadline = time.time() + 5
            while not captured and time.time() < deadline:
                time.sleep(0.02)
            (action_id, status, _, tool_name), = captured
            self.assertEqual(status, "completed")
            self.assertEqual(tool_name, "tts")
        finally:
            device._acp_notify = original_notify

    def test_tts_second_speak_settles_previous_and_stops_old_trace(self):
        # Concurrent MCP calls make a second speak reachable while the first is
        # still playing: the first action gets an immediate cancelled, the OLD
        # trace_id is stopped (not the new one), and only the second action
        # stays armed.
        captured = []
        original_notify = device._acp_notify
        device._acp_notify = lambda action_id, status, result, tool="": captured.append(
            (action_id, status, result, tool))
        try:
            tts = find_plugin(self.plugins, "tts")
            tts._POLL_INTERVAL_S = 0.2
            self.transport.responses["TTSService/PlayTTS"] = {"trace_id": "t-old"}
            self.transport.responses["TTSService/GetAudioStatus"] = {"state": 1}
            first = tts.dispatch("speak", {"text": "第一句"})
            # second speak gets a different trace_id from the service
            self.transport.responses["TTSService/PlayTTS"] = {"trace_id": "t-new"}
            second = tts.dispatch("speak", {"text": "第二句"})
            self.assertNotEqual(first["action_id"], second["action_id"])
            # the OLD playback is physically interrupted with the OLD trace_id
            (url, body), = self.transport.calls_to("TTSService", "StopTTSTraceId")
            self.assertEqual(body["trace_id"], "t-old")
            time.sleep(0.5)
            self.assertEqual([(c[0], c[1], c[3]) for c in captured],
                             [(first["action_id"], "cancelled", "tts")])
            self.assertEqual(captured[0][2]["reason"], "replaced_by_new_playback")
            self.assertEqual(tts._play_action_id, second["action_id"])
        finally:
            device._acp_notify = original_notify

    def test_tts_simultaneous_speaks_settle_exactly_one(self):
        # 10th PR review: two barrier-released speaks must serialise through
        # the lock-held settle→stop-old-trace→arm transition — distinct ids,
        # the loser cancelled exactly once, and the OLD trace interrupted.
        captured = []
        original_notify = device._acp_notify
        device._acp_notify = lambda action_id, status, result, tool="": captured.append(
            (action_id, status, result, tool))
        try:
            tts = find_plugin(self.plugins, "tts")
            tts._POLL_INTERVAL_S = 5.0  # keep the survivor polling
            self.transport.responses["TTSService/GetAudioStatus"] = {"state": 1}
            traces = iter(["t-a", "t-b"])
            self.transport.handler = lambda url, service: (
                {"trace_id": next(traces)}
                if service.startswith("TTSService/PlayTTS")
                else {"header": {"code": "0"}})
            first, second = run_concurrently(
                lambda: tts.dispatch("speak", {"text": "第一句"}),
                lambda: tts.dispatch("speak", {"text": "第二句"}))
            self.assertEqual(len({first["action_id"], second["action_id"]}), 2)
            loser = captured[0][0]
            self.assertEqual(captured[0][1], "cancelled")
            self.assertEqual(captured[0][2]["reason"], "replaced_by_new_playback")
            loser_result = second if loser == second["action_id"] else first
            survivor_result = second if loser == first["action_id"] else first
            self.assertEqual(tts._play_action_id, survivor_result["action_id"])
            # the interrupted trace is the loser's, never the survivor's
            (url, body), = self.transport.calls_to("TTSService", "StopTTSTraceId")
            self.assertEqual(body["trace_id"], loser_result["trace_id"])
            tts.dispatch("stop", {})
            time.sleep(0.3)
            for action_id in (first["action_id"], second["action_id"]):
                self.assertEqual(len([c for c in captured if c[0] == action_id]), 1)
        finally:
            device._acp_notify = original_notify


    def test_tts_play_media_posts_play_media_file(self):
        tts = find_plugin(self.plugins, "tts")
        tts.dispatch("play_media", {"file_name": "welcome.mp3"})
        (url, body), = self.transport.calls_to("TTSService", "PlayMediaFile")
        self.assertIn("10.42.10.10:59301", url)
        self.assertEqual(body["file_name"], "welcome.mp3")

    def test_speaker_volume_respects_the_hard_max(self):
        speaker = find_plugin(self.plugins, "speaker")
        with self.assertRaises(ValueError):
            speaker.dispatch("set_volume", {"volume": 85})
        speaker.dispatch("set_volume", {"volume": 70})
        (url, body), = self.transport.calls_to("HalAudioService", "SetAudioVolume")
        self.assertIn("10.42.10.10:56666", url)
        self.assertEqual(body["audio_volume"], 70)
        self.assertEqual(body["type"], "SPEAKRE_BUILT_IN")

    def test_resource_list_actions_per_play_card(self):
        # resource_list card dissolved: each play card exposes its own GetResourceList
        # query as a `list` action (ResourceService @ HDU :51049).
        cases = [
            (find_plugin(self.plugins, "face_play"), "list", "RESOURCE_TYPE_EMOTICON"),
            (find_plugin(self.plugins, "tts"), "list", "RESOURCE_TYPE_AUDIO"),
        ]
        for reply in ({"resources": ["握手"]}, {"data": {"resources": ["握手"]}}):
            self.transport.responses["ResourceService"] = reply
            for plugin, action, expected_type in cases:
                result = plugin.dispatch(action, {})
                self.assertEqual(result["resources"], ["握手"])
                (url, body), = self.transport.calls_to("ResourceService", "GetResourceList")
                self.assertIn("10.42.10.10:51049", url)
                self.assertEqual(body["resource_type"], expected_type)
                self.transport.calls.clear()

    # -- MDU motion_play / arm_compliance --

    # -- MDU motion_play: catalog-driven playback --

    def test_motion_play_lists_only_playable_motions(self):
        self.transport.responses["ResourceService"] = {"resources": [
            {"resource_id": 12, "resource_name": "finger_heart", "duration": 1800.5,
             "resource_path": "/agibot/motions/heart.mcap",
             "motion_extra_info": {"display_name": {"zh_CN": "手指比心"}}},
            {"resource_id": 13, "resource_name": "无时长", "resource_path": "/agibot/motions/x.mcap"},
            {"resource_id": 14, "resource_name": "相对路径", "resource_path": "x.mcap", "duration": 100},
            {"resource_id": 15, "resource_name": "超长", "resource_path": "/agibot/motions/y.mcap",
             "duration": device.MOTION_PLAY_MAX_DURATION_MS + 1},
            {"resource_name": "无 ID", "resource_path": "/agibot/motions/z.mcap", "duration": 100},
        ]}
        motion = find_plugin(self.plugins, "motion_play")
        self.assertEqual(motion.dispatch("list", {}),
                         {"motions": [{"id": "12", "name": "手指比心", "duration_ms": 1801}]})
        (url, body), = self.transport.calls_to("ResourceService", "GetResourceList")
        self.assertIn("10.42.10.10:51049", url)
        self.assertEqual(body["resource_type"], "RESOURCE_TYPE_MOTION")

    def test_motion_play_accepts_the_legacy_data_envelope(self):
        self.transport.responses["ResourceService"] = {"data": {"resources": [
            {"resource_id": 7, "resource_name": "wave", "resource_path": "/m/wave.mcap", "duration": 50}]}}
        motion = find_plugin(self.plugins, "motion_play")
        self.assertEqual(motion.dispatch("list", {})["motions"][0]["id"], "7")

    def test_motion_play_dropdown_comes_from_the_last_catalog_read(self):
        motion = self._motion_with_test_catalog()
        skill = motion.get_tool()["inputSchema"]["properties"]["skill"]
        self.assertNotIn("oneOf", skill)  # nothing read yet: free-form ID
        self.assertEqual(self.transport.calls_to("ResourceService", "GetResourceList"), [])
        motion.dispatch("list", {})
        skill = motion.get_tool()["inputSchema"]["properties"]["skill"]
        self.assertEqual(skill["oneOf"][0], {"const": "a", "title": "a"})
        self.assertEqual([o["const"] for o in skill["oneOf"]], ["a", "b", "dance", "long", "wave"])

    def test_motion_play_start_loads_the_catalog_in_the_background(self):
        motion = self._motion_with_test_catalog()
        motion.start()
        self._wait_until(lambda: len(motion._motions) == 5)

    def test_motion_play_executes_by_resource_id(self):
        motion = self._motion_with_test_catalog(wave=1800.5)
        with patch.object(device, "_acp_notify") as notify:
            started = motion.dispatch("execute", {"skill": "wave"})
            self.assertEqual(started["state"], "playing")
            self.assertEqual(started["duration_ms"], 1801)
            (url, body), = self.transport.calls_to("MotionCommandService", "SendMotionCommand")
            self.assertIn("10.42.10.12:56444", url)
            self.assertEqual(body, {"motion_id": "/agibot/motions/wave.mcap", "duration_ms": 1801,
                                    "cmd_end": True, "cmd_pause": False, "cmd_reset": False,
                                    "cmd_repeat": False})
            busy = motion.dispatch("execute", {"skill": "dance"})
            self.assertEqual(busy["reason"], "motion_busy")
            motion.dispatch("stop", {})
            self._wait_until(lambda: notify.called)
            self.assertEqual(notify.call_args.args[:2], (started["action_id"], "cancelled"))

    def test_motion_play_rejects_unknown_or_unplayable_skills(self):
        motion = self._motion_with_test_catalog(wave=0)
        for skill in ("", "nope", "wave"):
            with self.subTest(skill=skill), self.assertRaises(ValueError):
                motion.dispatch("execute", {"skill": skill})
        self.assertEqual(self.transport.calls_to("MotionCommandService", "SendMotionCommand"), [])

    def test_motion_play_robot_refusal_raises_without_arming(self):
        motion = self._motion_with_test_catalog()
        self.transport.responses["MotionCommandService"] = {
            "header": {"code": "0"}, "state": "CommonState_FAILURE"}
        with self.assertRaises(device.RpcError):
            motion.dispatch("execute", {"skill": "wave"})
        self.assertIsNone(motion._play_action_id)

    def test_motion_play_schema_has_no_pause_or_raw_path_actions(self):
        motion = find_plugin(self.plugins, "motion_play")
        schema = motion.get_tool()["inputSchema"]
        self.assertEqual(schema["properties"]["action"]["enum"], ["list", "execute", "reset"])
        self.assertEqual(set(schema["properties"]) - {"action"}, {"skill"})
        for action in ("play", "stop_play", "pause", "resume"):
            with self.subTest(action=action), self.assertRaisesRegex(ValueError, "unknown action"):
                motion.dispatch(action, {})

    def _motion_with_test_catalog(self, **durations):
        self.transport.responses["ResourceService"] = {"resources": [
            {"resource_id": name, "resource_name": name, "resource_path": f"/agibot/motions/{name}.mcap",
             "duration": durations.get(name, 5000)}
            for name in ("a", "b", "dance", "long", "wave")
        ]}
        return find_plugin(self.plugins, "motion_play")

    def test_motion_play_reset_uses_cmd_reset(self):
        motion = find_plugin(self.plugins, "motion_play")
        motion.dispatch("reset", {})
        (_, body), = self.transport.calls_to("MotionCommandService", "SendMotionCommand")
        self.assertTrue(body["cmd_reset"])
        self.assertFalse(body["cmd_end"])
        self.assertEqual(body["motion_id"], "")

    @contextmanager
    def _reset_peer(self, motion):
        # Use the real HTTP codec and deadline socket, with a local socketpair
        # in place of the network connection. Never contact an MDU.
        client, peer = socket.socketpair()
        peer.settimeout(2.)

        def connect(sock, target):
            self.assertEqual(target, (self.config["rpc"]["mdu"], 56444))
            os.dup2(client.fileno(), sock.fileno())
            client.close()

        with client, peer, patch.object(motion.nodes.rpc, "transport", None), \
                patch.object(device._ResetSocket, "connect", connect):
            yield peer

    def test_motion_reset_deadline_interrupts_slow_headers_body_and_chunks_then_allows_retry(self):
        motion = self._motion_with_test_catalog()
        for prefix in (b"X-Slow: ", b"Content-Length: 4096\r\n\r\n",
                       b"Transfer-Encoding: chunked\r\n\r\n1000\r\n"):
            motion._play_action_id = action_id = "ongoing"
            with self.subTest(prefix=prefix), self._reset_peer(motion) as peer, \
                    patch.object(motion, "_RESET_TIMEOUT_S", .2), \
                    patch.object(device, "_notify_async") as notify:
                stopped = threading.Event()

                def trickle():
                    try:
                        peer.sendall(b"HTTP/1.1 200 OK\r\n" + prefix)
                        while not stopped.wait(.01):
                            peer.sendall(b" ")
                    except OSError:
                        pass  # client closed the expired connection

                sender = threading.Thread(target=trickle, daemon=True)
                sender.start()
                try:
                    with self.assertRaisesRegex(device.RpcTransportError, "motion_reset_timeout"):
                        motion.dispatch("reset", {})
                    # Keep sending until the actual RPC worker has exited.
                    motion._reset_worker.join(timeout=.8)
                    self.assertFalse(motion._reset_worker.is_alive())
                    with self.assertRaisesRegex(RuntimeError, "motion_play_busy"), motion.reserve_player():
                        self.fail("timeout must not release control")
                    notify.assert_not_called()
                finally:
                    stopped.set()
                    sender.join(timeout=1.)
                with self._reset_peer(motion) as retry:
                    retry.sendall(b'HTTP/1.1 200 OK\r\nContent-Length: 2\r\n\r\n{}')
                    self.assertEqual(motion.dispatch("reset", {}), {})
                    request = retry.recv(4096)
                    self.assertIn(b"POST /rpc/aimdk.protocol.MotionCommandService/SendMotionCommand ", request)
                    self.assertIn(b'"cmd_reset": true', request)
                notify.assert_called_once_with(action_id, "cancelled", {"reason": "reset"}, "motion_play")
                with motion.reserve_player():
                    self.assertIsNone(motion._play_action_id)

    def test_expired_or_nonnumeric_reset_target_never_connects(self):
        with patch.object(socket.socket, "connect") as connect:
            for host, deadline in (("10.42.10.12", 0.), ("example.invalid", time.monotonic()+1.)):
                with self.subTest(host=host), self.assertRaises(device.RpcTransportError):
                    device._post_reset(host+":56444", "/reset", {}, 1., deadline)
            connect.assert_not_called()

    def test_motion_reset_rejects_redirect_incomplete_and_failed_acks(self):
        motion = self._motion_with_test_catalog()
        for reply in (b"302 Found\r\nLocation: /wrong\r\n\r\n{}", b"200 OK\r\nContent-Length: 8\r\n\r\n{}",
                      b"200 OK\r\n\r\n", b"200 OK\r\n\r\n{", b'200 OK\r\n\r\n{"header":{"code":7}}',
                      b'200 OK\r\n\r\n{"state":"CommonState_FAILURE"}'):
            with self.subTest(reply=reply), self._reset_peer(motion) as peer:
                peer.sendall(b"HTTP/1.1 " + reply)
                peer.shutdown(socket.SHUT_WR)
                with self.assertRaises(device.RpcError):
                    motion.dispatch("reset", {})
                with self.assertRaisesRegex(RuntimeError, "motion_play_busy"), motion.reserve_player():
                    self.fail("a failed response cannot release the player")
        motion.dispatch("reset", {})

    def test_motion_play_timeout_keeps_player_reserved_until_confirmed_retry(self):
        for active in (False, True):
            with self.subTest(active=active), patch.object(device, "_notify_async") as notify:
                motion = self._motion_with_test_catalog()
                if active:
                    action_id = motion.dispatch("execute", {"skill": "wave"})["action_id"]
                release = threading.Event()

                def delayed_reset(**kwargs):
                    release.wait(5.)
                    return {"reset": "confirmed"}

                with patch.object(motion.nodes.rpc, "send_motion_command", side_effect=delayed_reset) as rpc, \
                        patch.object(motion, "_RESET_TIMEOUT_S", .05):
                    try:
                        with self.assertRaisesRegex(device.RpcTransportError, "motion_reset_timeout"):
                            motion.dispatch("reset", {})
                        with self.assertRaisesRegex(device.RpcError, "motion_reset_in_progress"):
                            motion.dispatch("reset", {})
                        self.assertEqual(motion.dispatch("execute", {"skill": "wave"})["reason"], "motion_busy")
                        with self.assertRaisesRegex(RuntimeError, "motion_play_busy"), motion.reserve_player():
                            self.fail("handoff during reset")
                    finally:
                        release.set()
                    motion._reset_worker.join(timeout=2.)
                    self.assertFalse(motion._reset_worker.is_alive())
                    rpc.assert_called_once()
                # Even a successful late reply cannot implicitly release the player.
                with self.assertRaisesRegex(RuntimeError, "motion_play_busy"), motion.reserve_player():
                    self.fail("handoff after unconfirmed reset")
                notify.assert_not_called()
                self.assertEqual(motion.dispatch("stop", {})["state"], "stopped")
                with motion.reserve_player():
                    self.assertIsNone(motion._play_action_id)
                if active:
                    notify.assert_called_once_with(action_id, "cancelled",
                                                   {"reason": "cancelled_by_framework"}, "motion_play")
                else:
                    notify.assert_not_called()

    def test_motion_play_reset_thread_start_failure_permits_retry(self):
        motion = self._motion_with_test_catalog()
        with patch.object(threading.Thread, "start", side_effect=RuntimeError("no threads")), \
                self.assertRaisesRegex(RuntimeError, "no threads"):
            motion.dispatch("reset", {})
        with self.assertRaisesRegex(RuntimeError, "motion_play_busy"), motion.reserve_player():
            self.fail("unconfirmed reset")
        motion.dispatch("reset", {})
        with motion.reserve_player():
            self.assertIsNone(motion._play_action_id)

    def test_motion_play_execute_reports_acp_completion(self):
        # A3 exposes no motion-status topic/RPC, so play is async: dispatch returns
        # immediately with an action_id and a daemon worker POSTs the ACP completion
        # once duration_ms elapses. Stub _acp_notify and wait for the callback.
        captured = []
        original_notify = device._acp_notify
        device._acp_notify = lambda action_id, status, result, tool="": captured.append(
            (action_id, status, result, tool))
        try:
            motion = self._motion_with_test_catalog(wave=50)
            result = motion.dispatch("execute", {"skill": "wave"})
            self.assertEqual(result["state"], "playing")
            self.assertTrue(result["action_id"].startswith("motion_play_"))
            deadline = time.time() + 5
            while not captured and time.time() < deadline:
                time.sleep(0.02)
            (action_id, status, payload, tool_name), = captured
            self.assertEqual(action_id, result["action_id"])
            self.assertEqual(status, "completed")
            self.assertEqual(payload["motion_id"], "/agibot/motions/wave.mcap")
            self.assertEqual(payload["duration_ms"], 50)
            self.assertEqual(tool_name, "motion_play")
        finally:
            device._acp_notify = original_notify

    def test_actuator_schemas_declare_x_resource(self):
        # README_dev x-resource contract: an acting tool must declare the physical
        # channels it drives on EVERY tool — partial declaration is the unsafe trap.
        expected = {
            "loco": ["base", "leg"],
            "mc_mode": ["base", "leg", "arm_l", "arm_r", "hand_l", "hand_r", "waist", "head"],
            "arm_control": ["arm_l", "arm_r"],
            "hand_control": ["hand_l", "hand_r"],
            "head_control": "head",
            "waist_control": "waist",
            "motion_play": ["base", "arm_l", "arm_r", "hand_l", "hand_r", "waist", "head"],
            "tts": "mouth",
            "speaker": "mouth",
            "face_play": "head",
            "controlled_spatial": "base",
            "auto_charging": "base",
        }
        for name, channels in expected.items():
            schema = find_plugin(self.plugins, name).get_tool()["inputSchema"]
            self.assertEqual(schema.get("x-resource"), channels, f"{name} x-resource")

    def test_motion_play_schema_declares_x_completion(self):
        schema = find_plugin(self.plugins, "motion_play").get_tool()["inputSchema"]
        self.assertEqual(schema["x-completion"], {"actions": ["execute"], "timeout": 600})
        self.assertEqual(schema["x-action-params"]["execute"]["required"], ["skill"])

    def test_motion_play_completion_vs_reset_race_posts_exactly_one_terminal(self):
        # 10th PR review: natural completion and a concurrent stop race for the
        # same action — whoever wins the lock claims the terminal, the loser
        # stays silent. Exactly one post per action_id, status either completed
        # or cancelled but never both, never a double post.
        motion = self._motion_with_test_catalog(wave=60)
        motion._PLAY_WORKER_TICK_S = 0.02
        captured = []
        original_notify = device._acp_notify
        device._acp_notify = lambda action_id, status, result, tool="": captured.append(
            (action_id, status, result, tool))
        try:
            result = motion.dispatch("execute", {"skill": "wave"})
            # fire reset the instant the 60 ms countdown is about to expire
            stopper = threading.Timer(0.05, lambda: motion.dispatch("reset", {}))
            stopper.start()
            stopper.join()
            deadline = time.time() + 5
            while not captured and time.time() < deadline:
                time.sleep(0.02)
            time.sleep(0.2)  # let any double-posting bug surface
            posts = [c for c in captured if c[0] == result["action_id"]]
            self.assertEqual(len(posts), 1)
            self.assertIn(posts[0][1], ("completed", "cancelled"))
            self.assertEqual(motion._play_action_id, None)
        finally:
            device._acp_notify = original_notify

    def test_motion_play_simultaneous_executes_start_only_one_motion(self):
        motion = self._motion_with_test_catalog()
        with patch.object(device, "_acp_notify") as notify:
            results = run_concurrently(
                lambda: motion.dispatch("execute", {"skill": "a"}),
                lambda: motion.dispatch("execute", {"skill": "b"}),
            )
            self.assertCountEqual([result["state"] for result in results], ["playing", "rejected"])
            started, = (result for result in results if result["state"] == "playing")
            rejected, = (result for result in results if result["state"] == "rejected")
            self.assertEqual(rejected["reason"], "motion_busy")
            (_, payload), = self.transport.calls_to("MotionCommandService", "SendMotionCommand")
            self.assertEqual(payload["motion_id"], started["motion_id"])
            self.assertEqual(motion._play_action_id, started["action_id"])
            notify.assert_not_called()
            motion.dispatch("reset", {})
            self._wait_until(lambda: notify.called)
            self.assertEqual(notify.call_args.args[:2], (started["action_id"], "cancelled"))

    def test_motion_play_execute_rejected_outside_motion_state(self):
        # 7th PR review: motion_player is a MOTION-mode application (dev guide
        # §7.1) — a full-body motion in DAMPING would command unpowered joints.
        # The gate matches loco/arm: reject before SendMotionCommand fires.
        self.transport.responses["MotionControlActionService/GetAction"] = {
            "info": {"current_action": "MotionControlAction_DAMPING"}}
        motion = self._motion_with_test_catalog()
        result = motion.dispatch("execute", {"skill": "wave"})
        self.assertEqual(result["state"], "rejected")
        self.assertEqual(result["current"], "DAMPING")
        self.assertIn("stand", result["suggestion"])
        # rejected before any RPC reached the robot
        self.assertEqual(self.transport.calls_to("MotionCommandService", "SendMotionCommand"), [])

    def test_motion_play_execute_nonzero_header_code_raises_without_arming(self):
        # 8th PR review: a rejected SendMotionCommand (nonzero vendor header.code)
        # must raise instead of returning state=playing — otherwise the ACP
        # worker later reports completed for a motion the robot never started.
        self.transport.responses["MotionCommandService/SendMotionCommand"] = {
            "header": {"code": "3001", "msg": "motion not found"}}
        motion = self._motion_with_test_catalog()
        with self.assertRaises(device.RpcError) as ctx:
            motion.dispatch("execute", {"skill": "wave"})
        self.assertIn("3001", str(ctx.exception))
        # no completion worker armed → framework stop reports idle, nothing posted
        captured = []
        original_notify = device._acp_notify
        device._acp_notify = lambda action_id, status, result, tool="": captured.append(
            (action_id, status, result, tool))
        try:
            self.assertEqual(motion.dispatch("stop", {}), {"state": "idle"})
            time.sleep(0.3)
            self.assertEqual(captured, [])
        finally:
            device._acp_notify = original_notify

    def test_motion_play_execute_unparseable_state_is_rejected(self):
        # Unknown controller state must fail closed for motion commands.
        self.transport.responses["MotionControlActionService/GetAction"] = {"header": {"code": "0"}}
        motion = self._motion_with_test_catalog()
        result = motion.dispatch("execute", {"skill": "wave"})
        self.assertEqual(result["state"], "rejected")
        self.assertEqual(result["current"], "UNKNOWN")
        self.assertIn("mc_mode stand", result["suggestion"])
        self.assertEqual(self.transport.calls_to("MotionCommandService", "SendMotionCommand"), [])

    def test_motion_play_reset_settles_pending_waiter(self):
        # reset must invalidate the duration-based completion
        # worker AND post an immediate cancelled to Agent Core — merely clearing
        # the id would leave the ACP barrier pending until its 600 s timeout.
        captured = []
        original_notify = device._acp_notify
        device._acp_notify = lambda action_id, status, result, tool="": captured.append(
            (action_id, status, result, tool))
        try:
            motion = self._motion_with_test_catalog()
            motion._PLAY_WORKER_TICK_S = 0.02
            result = motion.dispatch("execute", {"skill": "wave"})
            motion.dispatch("reset", {})
            time.sleep(0.5)
            (action_id, status, _, tool_name), = captured
            self.assertEqual(action_id, result["action_id"])
            self.assertEqual(status, "cancelled")
            self.assertEqual(tool_name, "motion_play")
            calls = self.transport.calls_to("MotionCommandService", "SendMotionCommand")
            self.assertTrue(calls[-1][1]["cmd_reset"])
            self.assertFalse(calls[-1][1]["cmd_end"])
        finally:
            device._acp_notify = original_notify

    def test_motion_play_framework_stop_sends_cmd_reset_and_settles(self):
        # 6th PR review: the framework "stop" action must physically halt the
        # motion (cmd_reset) and settle the ACP waiter — not just return idle
        # while the robot keeps moving and the worker POSTs a phantom completed.
        # 7th PR review: settling also means an immediate cancelled post.
        captured = []
        original_notify = device._acp_notify
        device._acp_notify = lambda action_id, status, result, tool="": captured.append(
            (action_id, status, result, tool))
        try:
            motion = self._motion_with_test_catalog()
            motion._PLAY_WORKER_TICK_S = 0.02
            result = motion.dispatch("execute", {"skill": "wave"})
            motion.dispatch("stop", {})
            calls = self.transport.calls_to("MotionCommandService", "SendMotionCommand")
            self.assertTrue(calls[-1][1]["cmd_reset"])
            self.assertFalse(calls[-1][1]["cmd_end"])
            time.sleep(0.5)
            (action_id, status, _, tool_name), = captured
            self.assertEqual(action_id, result["action_id"])
            self.assertEqual(status, "cancelled")
            self.assertEqual(tool_name, "motion_play")
        finally:
            device._acp_notify = original_notify

    def test_arm_control_compliance_dispatch(self):
        arm = find_plugin(self.plugins, "arm_control")
        arm.dispatch("compliance_enable", {})
        (url, _), = self.transport.calls_to("MotionControlMotionService", "EnableArmCompliance")
        self.assertIn("10.42.10.12:56322", url)

    # -- ADU controlled_spatial (mapping + navigation + relocalization + map query) --

    def _localized_spatial(self, map_id):
        self.transport.responses["MappingService/GetCurrentWorkingMap"] = {"data": {"map_id": str(map_id)}}
        # A dedicated odometry test covers the real subscription and freshness.
        patcher = patch.object(self.nodes, "wait_for_localization", return_value={})
        patcher.start()
        self.addCleanup(patcher.stop)
        return find_plugin(self.plugins, "controlled_spatial")

    def test_controlled_spatial_mapping_start_and_save(self):
        spatial = find_plugin(self.plugins, "controlled_spatial")
        for args in ({}, {"map_name": " "}):
            with self.assertRaisesRegex(ValueError, "需要 map_name"):
                spatial.dispatch("start_mapping", args)
        self.assertFalse(self.transport.calls_to("MappingService", "StartMapping"))
        spatial.dispatch("start_mapping", {"map_name": "lobby"})
        (url, body), = self.transport.calls_to("MappingService", "StartMapping")
        self.assertIn("10.42.10.11:50807", url)
        self.assertEqual(body["command"], "MappingCommand_START_MAPPING")
        self.assertFalse(body["no_realtime_data"])
        self.transport.responses["MappingService/StopMapping"] = {"data": {"map_id": "3"}}
        saved = spatial.dispatch("stop_mapping", {})
        self.assertEqual(saved["data"], {"map_id": "3", "map_name": "lobby"})
        (_, save_body), = self.transport.calls_to("MappingService", "StopMapping")
        self.assertEqual(save_body["command"], "MappingCommand_SAVING_MAP")
        self.assertEqual(save_body["map_name"], "lobby")
        with self.assertRaisesRegex(ValueError, "start_mapping"):
            spatial.dispatch("stop_mapping", {})
        self.assertEqual(len(self.transport.calls_to("MappingService", "StopMapping")), 1)

    def test_mapping_tag_uses_live_pose_and_follows_saved_map(self):
        spatial = self._localized_spatial(3)
        spatial.dispatch("start_mapping", {"map_name": "新馆"})
        with self.assertRaisesRegex(ValueError, "建图位姿"):
            spatial.dispatch("tag_place", {"name": "入口"})
        self.transport.responses["MappingService/GetRealtimeMapData"] = {"data": {
            "map_info": {"resolution": 10, "origin": {"position": {"u": 1, "v": 2}}},
            "cur_pos": {"position": {"u": 6, "v": 4}, "angle": 0.5}}}
        tag = spatial.dispatch("tag_place", {"name": "入口", "description": "前台"})
        self.assertAlmostEqual(tag["pose"]["position"]["x"], .5)
        self.assertAlmostEqual(tag["pose"]["position"]["y"], -.2)
        self.assertAlmostEqual(tag["pose"]["angle"], -.5)
        self.assertEqual(spatial.dispatch("list_tags", {})["tags"], [{"tag": "入口", "description": "前台"}])
        self.assertEqual(spatial.dispatch("list_tags", {"map_id": 3})["tags"], [])
        with self.assertRaisesRegex(ValueError, "归档点位"):
            spatial.dispatch("stop_mapping", {})
        self.transport.responses["MappingService/GetStoredMapNames"] = {
            "data": {"map_lists": [{"map_name": "新馆", "map_id": "4"}]}}
        saved = spatial.dispatch("stop_mapping", {})
        self.assertEqual(saved["data"]["map_id"], 4)
        self.assertEqual(len(self.transport.calls_to("MappingService", "StopMapping")), 1)
        point, = waypoints(spatial, {"map_id": 4})["waypoints"]
        self.assertEqual((point["waypoint_id"], point["pose"], point["description"]),
                         (tag["waypoint_id"], tag["pose"], "前台"))

    def test_controlled_spatial_mapping_actions_do_not_interrupt_navigation(self):
        spatial = find_plugin(self.plugins, "controlled_spatial")
        spatial._active_task_id = 7
        for action in ("start_mapping", "stop_mapping"):
            with self.subTest(action=action), self.assertRaisesRegex(ValueError, "stop_nav"):
                spatial.dispatch(action, {"map_name": "lobby"})
        self.assertEqual(self.transport.calls_to("MappingService", "StartMapping"), [])
        self.assertEqual(self.transport.calls_to("MappingService", "StopMapping"), [])

    def test_controlled_spatial_current_map_includes_name_without_changing_vendor_fields(self):
        spatial = find_plugin(self.plugins, "controlled_spatial")
        current = {"header": {"code": "0"}, "data": {"map_id": "3", "map_uuid": "floor-1"}}
        self.transport.responses["MappingService/GetCurrentWorkingMap"] = current
        self.transport.responses["MappingService/GetStoredMapNames"] = {"data": {"map_lists": [
            {"map_id": "4", "map_name": "二楼"}, {"map_id": 3, "map_name": "一楼"},
        ]}}
        self.assertEqual(spatial.dispatch("current_map", {}), {
            "header": {"code": "0"}, "data": {"map_id": "3", "map_uuid": "floor-1", "map_name": "一楼"}})
        self.assertNotIn("map_name", current["data"])
        self.transport.responses["MappingService/GetStoredMapNames"] = {"header": {"code": "1"}}
        self.assertIsNone(spatial.dispatch("current_map", {})["data"]["map_name"])

    def test_controlled_spatial_list_maps_starts_with_names_and_omits_vendor_metadata(self):
        spatial = find_plugin(self.plugins, "controlled_spatial")
        self.transport.responses["MappingService/GetStoredMapNames"] = {
            "header": {"code": "0", "msg": "Success"},
            "data": {"map_lists": [
                {"map_id": "3", "map_name": "展厅", "map_uuid": "unused", "map_index": 8},
                {"map_id": "4", "map_name": "仓库", "metadata": "x" * 9000},
            ]},
        }
        result = spatial.dispatch("list_maps", {})
        self.assertEqual(next(iter(result)), "map_names")
        self.assertEqual(result, {
            "map_names": ["展厅", "仓库"],
            "data": {"map_lists": [{"map_id": "3", "map_name": "展厅"},
                                   {"map_id": "4", "map_name": "仓库"}]},
        })

    def test_controlled_spatial_list_tags_starts_with_names_and_omits_poses(self):
        spatial = self._localized_spatial(3)
        self.transport.responses["LocalizationService/GetTopoMsgs"] = {"data": {"points": [
            {"point_id": 1, "name": "原生入口", "pose": {"position": {"x": 1, "y": 2}}},
        ]}}
        with tempfile.TemporaryDirectory() as folder:
            spatial.waypoint_db = Path(folder) / "waypoints.sqlite3"
            spatial.dispatch("tag_place", {"name": "自录入口", "description": "接待处"})
            result = spatial.dispatch("list_tags", {})
        self.assertEqual(next(iter(result)), "tag_names")
        self.assertEqual(result, {"tag_names": ["原生入口", "自录入口"], "map_id": 3,
                                  "tags": [{"tag": "原生入口"}, {"tag": "自录入口", "description": "接待处"}],
                                  "map_name": None,
                                  "native_points": [{"name": "原生入口", "point_id": 1}]})

    def test_controlled_spatial_lists_waypoints(self):
        bundle = DriverBundle(self.plugins)
        pose = {"position": {"x": 11.6, "y": -2.45, "z": 0}}
        self.transport.responses["MappingService/GetCurrentWorkingMap"] = {"data": {"map_id": "1764059676131"}}
        self.transport.responses["MappingService/GetStoredMapNames"] = {"data": {"map_lists": [
            {"map_id": "1764059676131", "map_name": "展厅地图"},
        ]}}
        self.transport.responses["LocalizationService/GetTopoMsgs"] = {"data": {"points": [
            {"point_id": "1", "name": "展厅入口", "pose": pose, "pixel_pose": {"angle": 0}},
        ]}}
        result = waypoints(find_plugin(self.plugins, "controlled_spatial"), {})
        self.assertEqual(result, {"map_id": 1764059676131, "map_name": "展厅地图", "waypoints": [
            {"point_id": 1, "name": "展厅入口", "pose": pose},
        ]})
        (url, body), = self.transport.calls_to("LocalizationService", "GetTopoMsgs")
        self.assertIn("10.42.10.11:50807", url)
        self.assertEqual(body, {"command": "TopoCommand_GET_TOPO_MSG", "map_id": 1764059676131})
        self.assertEqual(self.transport.calls_to("MotionControlActionService", "GetAction"), [])

    def test_controlled_spatial_lists_empty_map_and_reports_missing_current_map(self):
        spatial = find_plugin(self.plugins, "controlled_spatial")
        self.transport.responses["LocalizationService/GetTopoMsgs"] = {"data": {"paths": [], "regions": []}}
        self.assertEqual(waypoints(spatial, {"map_id": 3}),
                         {"map_id": 3, "map_name": None, "waypoints": []})
        self.assertEqual(self.transport.calls_to("MappingService", "GetCurrentWorkingMap"), [])

        with self.assertRaisesRegex(ValueError, "没有当前工作地图"):
            waypoints(spatial, {})
        self.assertEqual(len(self.transport.calls_to("LocalizationService", "GetTopoMsgs")), 1)

    def test_controlled_spatial_navigates_to_exact_waypoint_name_with_acp_completion(self):
        spatial = self._localized_spatial(3)
        spatial._NAV_POLL_INTERVAL_S = 0.01
        self.transport.responses["MappingService/GetCurrentWorkingMap"] = {"data": {"map_id": "3"}}
        self.transport.responses["LocalizationService/GetTopoMsgs"] = {"data": {"points": [
            {"point_id": 10, "name": "展厅入口旁"}, {"point_id": 1, "name": "展厅入口"},
        ]}}
        self.transport.responses["PncService/PlanningNaviToGoal"] = {"task_id": 7}
        self.transport.responses["PncService/ActionGetState"] = {"data": {"state": "finished"}}
        finished = threading.Event()
        with patch.object(device, "_acp_notify", side_effect=lambda *_: finished.set()) as notify:
            result = DriverBundle(self.plugins).dispatch(
                "controlled_spatial", {"action": "navigate_to_tag", "tag_name": "展厅入口"})
            self.assertTrue(finished.wait(timeout=2))

        (_, body), = self.transport.calls_to("PncService", "PlanningNaviToGoal")
        self.assertEqual(body, {"task_id": 0, "map_id": 3, "target_id": 1,
                                "guide_line_id": 0, "ackerman_mode": False})
        self.assertEqual(result["state"], "navigating")
        self.assertEqual(result["task_id"], 7)
        self.assertEqual(notify.call_args.args[:2], (result["action_id"], "completed"))

    def test_controlled_spatial_rejects_native_waypoint_on_different_map(self):
        spatial = find_plugin(self.plugins, "controlled_spatial")
        self.transport.responses["MappingService/GetCurrentWorkingMap"] = {"data": {"map_id": "4"}}
        self.transport.responses["LocalizationService/GetTopoMsgs"] = {"data": {"points": [
            {"point_id": 1, "name": "展厅入口"},
        ]}}

        with patch.object(spatial, "_nav_worker"):
            with self.assertRaisesRegex(ValueError, "load_map"):
                spatial.dispatch("navigate_to_tag", {"map_id": 3, "tag_name": "展厅入口"})
        self.assertEqual(self.transport.calls_to("PncService", "PlanningNaviToGoal"), [])

    def test_controlled_spatial_rejects_missing_and_ambiguous_waypoint_names(self):
        spatial = find_plugin(self.plugins, "controlled_spatial")
        self.transport.responses["LocalizationService/GetTopoMsgs"] = {"data": {"points": [
            {"point_id": 1, "name": "展厅入口"}, {"point_id": 2, "name": "展厅入口"},
        ]}}
        for name, error in [("  ", "需要 tag_name"), ("展厅", "没有名为"), ("展厅入口", "有多个名为")]:
            with self.subTest(name=name), self.assertRaisesRegex(ValueError, error):
                spatial.dispatch("navigate_to_tag", {"map_id": 3, "tag_name": name})
        self.assertEqual(self.transport.calls_to("PncService", "PlanningNaviToGoal"), [])

    def test_controlled_spatial_rejects_removed_navi_to_goal(self):
        spatial = self._localized_spatial(3)
        with self.assertRaisesRegex(ValueError, "unknown action"):
            spatial.dispatch("navi_to_goal", {"map_id": 3, "target_id": 0})
        self.assertEqual(self.transport.calls_to("PncService", "PlanningNaviToGoal"), [])

    def test_controlled_spatial_records_waypoints_by_map_and_navigates_after_restart(self):
        spatial = find_plugin(self.plugins, "controlled_spatial")
        pose = {"position": {"x": 1.25, "y": -0.5}, "angle": 0.4}
        self.transport.responses["MappingService/GetCurrentWorkingMap"] = {"data": {"map_id": "3"}}
        with tempfile.TemporaryDirectory() as folder:
            spatial.waypoint_db = Path(folder) / "waypoints.sqlite3"
            bundle = DriverBundle(self.plugins)
            with patch.object(self.nodes, "wait_for_localization", return_value=pose):
                saved = bundle.dispatch("controlled_spatial", {"action": "tag_place", "name": "展厅入口"})
                with self.assertRaisesRegex(ValueError, "已有同名点位"):
                    bundle.dispatch("controlled_spatial", {"action": "tag_place", "name": "展厅入口"})
            waypoint_id = saved.pop("waypoint_id")
            self.assertEqual(saved, {"map_id": 3, "map_name": None, "name": "展厅入口",
                                     "source": "recorded", "pose": pose})

            reloaded = device.ControlledSpatialPlugin(self.nodes)
            reloaded.waypoint_db = spatial.waypoint_db
            self.assertEqual(waypoints(reloaded, {"map_id": 4})["waypoints"], [])
            self.assertEqual(waypoints(reloaded, {})["waypoints"], [
                {"point_id": None, "waypoint_id": waypoint_id, "name": "展厅入口",
                 "source": "recorded", "pose": pose},
            ])
            args = {"map_id": 3, "tag_name": "展厅入口"}
            self.transport.responses["MappingService/GetCurrentWorkingMap"] = {"data": {"map_id": "4"}}
            with self.assertRaisesRegex(ValueError, "load_map"):
                reloaded.dispatch("navigate_to_tag", args)
            self.assertEqual(self.transport.calls_to("PncService", "PlanningNaviToPose2D"), [])

            self.transport.responses["MappingService/GetCurrentWorkingMap"] = {"data": {"map_id": "3"}}
            with patch.object(reloaded, "_nav_worker"), \
                    patch.object(self.nodes, "wait_for_localization", return_value=pose):
                for _ in range(3):
                    result = reloaded.dispatch("navigate_to_tag", args)
                    self.assertEqual(result["state"], "navigating")
            expected = {"map_id": 3, "task_id": 0, "pose": pose, "ackerman_mode": False}
            self.assertEqual([body for _, body in self.transport.calls_to("PncService", "PlanningNaviToPose2D")],
                             [expected] * 3)
            self.assertEqual(waypoints(reloaded, {})["waypoints"][0]["pose"], pose)

    def test_controlled_spatial_rejects_recording_when_working_map_changes(self):
        spatial = find_plugin(self.plugins, "controlled_spatial")
        with tempfile.TemporaryDirectory() as folder:
            spatial.waypoint_db = Path(folder) / "waypoints.sqlite3"
            with patch.object(spatial, "_current_map_id", side_effect=[3, 3, 4]), \
                    patch.object(self.nodes, "wait_for_localization", return_value={}):
                with self.assertRaisesRegex(ValueError, "^地图已更改，请重新加载地图$"):
                    spatial.dispatch("tag_place", {"name": "展厅入口"})
            self.assertFalse(spatial.waypoint_db.exists())

    def test_controlled_spatial_tag_after_map_switch_requests_reload(self):
        spatial = self._localized_spatial(4)
        spatial._map_requires_relocalization = True  # state after switching maps
        with self.assertRaisesRegex(ValueError, "^地图已更改，请重新加载地图$"):
            spatial.dispatch("tag_place", {"name": "入口"})
        self.nodes.wait_for_localization.assert_not_called()

    def test_controlled_spatial_localization_requires_fresh_map_frame(self):
        callback = dict(self.nodes.robot.subscriptions)["/slam/localization/odometry"]
        msg = FakeMsg()
        msg.header.frame_id = "odom"
        msg.header.stamp.sec, msg.header.stamp.nanosec = 100, 0
        msg.pose.pose.position.x, msg.pose.pose.position.y = 1.5, -2.0
        q = msg.pose.pose.orientation
        q.x, q.y, q.z, q.w = 0.0, 0.0, math.sqrt(0.5), math.sqrt(0.5)
        with patch.object(device.time, "time", return_value=100):
            callback(msg)
        self.assertIsNone(self.nodes._localization)
        msg.header.frame_id = "map"
        with patch.object(device.time, "time", return_value=104):
            callback(msg)
        self.assertIsNone(self.nodes._localization)
        with patch.object(device.time, "time", return_value=100):
            callback(msg)
        with patch.object(device.time, "monotonic", return_value=self.nodes._localization[0] - 0.1):
            pose = self.nodes.wait_for_localization()
        self.assertEqual(pose["position"], {"x": 1.5, "y": -2.0})
        self.assertAlmostEqual(pose["angle"], math.pi / 2)

    def test_controlled_spatial_accepts_fresh_jazzy_relay_sample(self):
        with tempfile.TemporaryDirectory() as folder:
            self.nodes._localization_relay = Path(folder) / "localization.json"
            started = time.monotonic()
            stamp = time.time_ns()
            sec, nanosec = divmod(stamp, 10**9)
            self.nodes._localization_relay.write_text(json.dumps(
                [started + 0.1, "map", sec, nanosec, 2.0, 3.0, 0.0, 0.0, 0.0, 1.0]))
            with patch.object(device.time, "monotonic", side_effect=[started, started + 0.2]):
                self.assertEqual(self.nodes.wait_for_localization(),
                                 {"position": {"x": 2, "y": 3}, "angle": 0})

    def test_controlled_spatial_navi_to_pose_payload(self):
        spatial = self._localized_spatial(3)
        self.transport.responses["PncService"] = {"task_id": 7}
        spatial.dispatch("navigate_to_pose", {"map_id": 3, "x": 1.5, "y": -2.0, "yaw": 0.3})
        (url, body), = self.transport.calls_to("PncService", "PlanningNaviToPose2D")
        self.assertIn("10.42.10.11:53176", url)
        self.assertEqual(body["map_id"], 3)
        self.assertEqual(body["pose"]["position"], {"x": 1.5, "y": -2.0})
        self.assertEqual(body["pose"]["angle"], 0.3)
        self.assertEqual(spatial.last_task_id, 7)

    def test_controlled_spatial_motion_actions_rejected_outside_motion(self):
        self.transport.responses["MotionControlActionService/GetAction"] = {
            "info": {"current_action": "MotionControlAction_PASSIVE"}}
        spatial = find_plugin(self.plugins, "controlled_spatial")
        result = spatial.dispatch("navigate_to_pose", {"map_id": 3, "x": 1.5, "y": -2.0,
                                                    "yaw": 0.3})
        self.assertEqual(result["state"], "rejected")
        self.assertEqual(result["current"], "PASSIVE")
        self.assertIn("mc_mode stand", result["suggestion"])
        self.assertEqual(self.transport.calls_to("PncService", "PlanningNaviToPose2D"), [])

    def test_controlled_spatial_control_reuses_last_task_id(self):
        spatial = self._localized_spatial(1)
        self.transport.responses["PncService"] = {"task_id": 9}
        spatial.dispatch("navigate_to_pose", {"map_id": 1, "x": 1, "y": 0, "yaw": 0})
        spatial.dispatch("stop_nav", {})
        (_, body), = self.transport.calls_to("PncService", "ActionCancel")
        self.assertEqual(body["task_id"], 9)

    def test_controlled_spatial_schema_declares_x_completion(self):
        schema = find_plugin(self.plugins, "controlled_spatial").get_tool()["inputSchema"]
        self.assertEqual(schema["x-completion"], {
            "actions": ["navigate_to_tag", "navigate_to_pose"],
            "timeout": 180})
        actions = schema["x-action-params"]
        self.assertEqual(set(actions), {
            "start_mapping", "stop_mapping", "list_maps", "current_map", "rename_map",
            "load_map", "delete_map", "tag_place", "list_tags", "untag_place",
            "update_tag", "navigate_to_tag", "navigate_to_pose",
            "stop_nav", "get_pose",
        })
        self.assertEqual(actions["start_mapping"]["required"], ["map_name"])
        self.assertEqual(actions["stop_mapping"]["required"], [])
        self.assertEqual(actions["list_tags"]["params"], ["map_id", "map_name"])
        self.assertEqual(actions["navigate_to_tag"]["params"], ["map_id", "map_name", "tag_name"])
        self.assertEqual(actions["navigate_to_tag"]["required"], ["tag_name"])
        self.assertEqual(actions["navigate_to_pose"]["required"], ["x", "y", "yaw"])
        self.assertEqual(schema["x-hooks"], {"on_interrupt_motion": {"action": "stop_nav"}})
        self.assertNotIn("x-action-groups", schema)
        self.assertEqual(schema["properties"]["action"]["enum"], list(actions))

    def test_controlled_spatial_load_map_selects_then_relocalizes(self):
        spatial = self._localized_spatial(3)
        self.transport.responses["MappingService/GetStoredMapNames"] = {
            "data": {"map_lists": [{"map_id": "4", "map_name": "展厅"}]}}
        with patch.object(spatial, "_current_map_id", return_value=4), \
                patch.object(spatial, "_monitor_global_relocalization",
                             return_value={"state": "ready", "map_id": 4}) as monitor:
            self.assertEqual(spatial.dispatch("load_map", {"map_name": "展厅"}),
                             {"state": "ready", "map_id": 4})
        map_calls = self.transport.calls_to("MappingService", "SetCurrentWorkingMap")
        reloc_calls = self.transport.calls_to("RelocalizationService", "StartGlobalRelocalization")
        self.assertEqual([body["map_id"] for _, body in map_calls + reloc_calls], [4, 4])
        monitor.assert_called_once()
        self.assertEqual(monitor.call_args.args[0], 4)

    def test_controlled_spatial_delete_map_requires_inactive_map(self):
        spatial = self._localized_spatial(3)
        with self.assertRaisesRegex(ValueError, "当前工作地图"):
            spatial.dispatch("delete_map", {"map_id": 3})
        self.assertEqual(self.transport.calls_to("MappingService", "DeleteMap"), [])
        self.transport.responses["MappingService/GetStoredMapNames"] = {
            "data": {"map_lists": [{"map_id": "4", "map_name": "展厅"}]}}
        self.assertEqual(spatial.dispatch("delete_map", {"map_name": "展厅"})["data"],
                         {"map_id": 4, "map_name": "展厅"})
        (_, body), = self.transport.calls_to("MappingService", "DeleteMap")
        self.assertEqual((body["command"], body["map_id"]), ("MappingCommand_DELETE_MAP", 4))

    def test_controlled_spatial_selects_maps_by_unique_name(self):
        spatial = self._localized_spatial(3)
        self.transport.responses["MappingService/GetStoredMapNames"] = {"data": {"map_lists": [
            {"map_id": "3", "map_name": "展厅"}, {"map_id": 4, "map_name": "仓库"},
        ]}}
        with patch.object(spatial, "_nav_worker"):
            spatial.dispatch("navigate_to_pose", {"map_name": "展厅", "x": 0, "y": 0, "yaw": 0})
        (_, request), = self.transport.calls_to("PncService", "PlanningNaviToPose2D")
        self.assertEqual(request["map_id"], 3)
        self.assertEqual(waypoints(spatial, {"map_name": "仓库"})["map_id"], 4)
        with self.assertRaisesRegex(ValueError, "只能填写一个"):
            spatial.dispatch("list_tags", {"map_id": 3, "map_name": "展厅"})
        with self.assertRaisesRegex(ValueError, "找不到地图"):
            spatial.dispatch("list_tags", {"map_name": "不存在"})

    def test_controlled_spatial_rejects_duplicate_map_names(self):
        spatial = self._localized_spatial(3)
        catalog = [{"map_id": "3", "map_name": "展厅"}, {"map_id": 4, "map_name": "仓库"}]
        self.transport.responses["MappingService/GetStoredMapNames"] = {"data": {"map_lists": catalog}}
        with self.assertRaisesRegex(ValueError, "已存在"):
            spatial.dispatch("start_mapping", {"map_name": " 展厅 "})
        with self.assertRaisesRegex(ValueError, "已存在"):
            spatial.dispatch("rename_map", {"map_name": "仓库", "new_name": "展厅"})
        self.assertEqual(self.transport.calls_to("MappingService", "StopMapping"), [])
        self.assertEqual(self.transport.calls_to("MappingService", "RenameMap"), [])

        catalog.append({"map_id": 5, "map_name": "展厅"})
        with self.assertRaisesRegex(ValueError, "多个"):
            spatial.dispatch("load_map", {"map_name": "展厅"})
        self.assertEqual(self.transport.calls_to("MappingService", "SetCurrentWorkingMap"), [])
        renamed = spatial.dispatch("rename_map", {"map_id": 5, "new_name": "另一个展厅"})
        (_, request), = self.transport.calls_to("MappingService", "RenameMap")
        self.assertEqual((request["map_id"], request["old_name"]), (5, "展厅"))
        self.assertEqual(renamed["data"]["map_name"], "另一个展厅")

    def test_controlled_spatial_navi_reports_acp_completion(self):
        # Navigation is a long-running action: dispatch returns immediately with
        # an action_id and a daemon worker polls PncService/ActionGetState until
        # a terminal state, then POSTs the ACP completion.
        captured = []
        original_notify = device._acp_notify
        device._acp_notify = lambda action_id, status, result, tool="": captured.append(
            (action_id, status, result, tool))
        try:
            spatial = self._localized_spatial(3)
            spatial._NAV_POLL_INTERVAL_S = 0.02
            # One PncService response serves both the dispatch and the polls
            # (RecordingTransport matches by service prefix).
            self.transport.responses["PncService"] = {"task_id": 7, "data": {"state": "PncServiceState_SUCCESS"}}
            result = spatial.dispatch("navigate_to_pose", {"map_id": 3, "x": 1.0, "y": 1.0, "yaw": 0.0})
            self.assertEqual(result["state"], "navigating")
            self.assertTrue(result["action_id"].startswith("a3_nav_"))
            self.assertEqual(result["task_id"], 7)
            deadline = time.time() + 5
            while not captured and time.time() < deadline:
                time.sleep(0.02)
            (action_id, status, payload, tool_name), = captured
            self.assertEqual(action_id, result["action_id"])
            self.assertEqual(status, "completed")
            self.assertEqual(payload["task_id"], 7)
            self.assertEqual(payload["final_state"], "PncServiceState_SUCCESS")
            self.assertEqual(tool_name, "controlled_spatial")
        finally:
            device._acp_notify = original_notify

    def test_controlled_spatial_cancel_settles_pending_waiter(self):
        # cancel must invalidate the polling worker AND post an immediate
        # cancelled — a silent id clear leaves the ACP barrier pending to timeout.
        captured = []
        original_notify = device._acp_notify
        device._acp_notify = lambda action_id, status, result, tool="": captured.append(
            (action_id, status, result, tool))
        try:
            spatial = self._localized_spatial(1)
            spatial._NAV_POLL_INTERVAL_S = 0.2  # long enough to still be polling
            self.transport.responses["PncService"] = {"task_id": 5, "data": {"state": "running"}}
            result = spatial.dispatch("navigate_to_pose", {"map_id": 1, "x": 0.5, "y": 0, "yaw": 0})
            spatial.dispatch("stop_nav", {})
            time.sleep(0.5)
            (action_id, status, _, tool_name), = captured
            self.assertEqual(action_id, result["action_id"])
            self.assertEqual(status, "cancelled")
            self.assertEqual(tool_name, "controlled_spatial")
        finally:
            device._acp_notify = original_notify

    def test_controlled_spatial_framework_stop_cancels_active_task(self):
        # 6th PR review: the framework "stop" action must physically cancel the
        # running nav task (ActionCancel with the last task_id) and settle the
        # ACP waiter — not just return idle while the robot keeps driving.
        # 7th PR review: settling also means an immediate cancelled post.
        captured = []
        original_notify = device._acp_notify
        device._acp_notify = lambda action_id, status, result, tool="": captured.append(
            (action_id, status, result, tool))
        try:
            spatial = self._localized_spatial(3)
            spatial._NAV_POLL_INTERVAL_S = 0.2  # long enough to still be polling
            self.transport.responses["PncService"] = {"task_id": 11, "data": {"state": "running"}}
            result = spatial.dispatch("navigate_to_pose", {"map_id": 3, "x": 1.0, "y": 1.0, "yaw": 0.0})
            self.assertEqual(spatial.dispatch("stop", {}), {"state": "idle"})
            (url, body), = self.transport.calls_to("PncService", "ActionCancel")
            self.assertEqual(body["task_id"], 11)
            time.sleep(0.5)
            (action_id, status, detail, tool_name), = captured
            self.assertEqual(action_id, result["action_id"])
            self.assertEqual(status, "cancelled")
            self.assertEqual(detail["reason"], "cancelled_by_framework")
            self.assertEqual(tool_name, "controlled_spatial")
        finally:
            device._acp_notify = original_notify

    def test_controlled_spatial_framework_stop_cancels_global_relocalization(self):
        spatial = self._localized_spatial(3)
        worker_started = threading.Event()
        worker_stopped = threading.Event()

        def monitor(_map_id, cancel, _tracking_was_stopped):
            worker_started.set()
            if cancel.wait(timeout=2):
                worker_stopped.set()

        self.transport.responses["SLAMLocalizationService/SLAMGetCurrentLocalizationState"] = {"isRunning": False}
        with patch.object(spatial, "_monitor_global_relocalization", side_effect=monitor):
            worker = threading.Thread(target=spatial.dispatch,
                                      args=("load_map", {"map_id": 3}), daemon=True)
            worker.start()
            self.assertTrue(worker_started.wait(timeout=2))
            self.assertEqual(spatial.dispatch("stop", {}), {"state": "idle"})
            self.assertTrue(worker_stopped.wait(timeout=2))
            worker.join(timeout=2)

        (_, request), = self.transport.calls_to("RelocalizationService", "StopGlobalRelocalization")
        self.assertEqual(request["command"], "RelocalizationCommand_GLOBAL_CANCEL")
        self.assertIsNone(spatial._global_relocalization_map)
        self.assertEqual(spatial.dispatch("get_pose", {})["state"], "unavailable")
        self.assertEqual(spatial.dispatch("stop", {}), {"state": "idle"})
        self.assertEqual(len(self.transport.calls_to("RelocalizationService", "StopGlobalRelocalization")), 1)

    def test_controlled_spatial_second_nav_settles_previous_and_cancels_old_task(self):
        # Same concurrency class as motion_play (ThreadingHTTPServer): a second
        # nav must settle the first waiter (immediate cancelled) and physically
        # ActionCancel the OLD task BEFORE the new navi RPC fires — otherwise
        # the robot executes two nav tasks at once and the first barrier orphans.
        captured = []
        original_notify = device._acp_notify
        device._acp_notify = lambda action_id, status, result, tool="": captured.append(
            (action_id, status, result, tool))
        try:
            spatial = self._localized_spatial(1)
            spatial._NAV_POLL_INTERVAL_S = 5.0  # keep both workers polling
            responses = iter([{"task_id": 11, "data": {"state": "running"}},
                              {"task_id": 12, "data": {"state": "running"}}])
            self.transport.handler = lambda url, service: (
                next(responses) if service.startswith("PncService/PlanningNaviToPose2D")
                else {"info": {"current_action": "MotionControlAction_MOTION"}}
                if service.startswith("MotionControlActionService/GetAction")
                else self.transport.responses.get(service, {"header": {"code": "0"}}))
            first = spatial.dispatch("navigate_to_pose", {"map_id": 1, "x": 0.5, "y": 0, "yaw": 0})
            second = spatial.dispatch("navigate_to_pose", {"map_id": 1, "x": 1.0, "y": 0, "yaw": 0})
            self.assertNotEqual(first["action_id"], second["action_id"])
            time.sleep(0.3)
            # exactly one post so far: the first action cancelled immediately
            self.assertEqual([(c[0], c[1], c[3]) for c in captured],
                             [(first["action_id"], "cancelled", "controlled_spatial")])
            self.assertEqual(captured[0][2]["reason"], "replaced_by_new_navigation")
            # the replacement cancelled the OLD task before the new nav fired
            (url, body), = self.transport.calls_to("PncService", "ActionCancel")
            self.assertEqual(body["task_id"], 11)
            # the two navigation RPCs fired in order
            nav_calls = self.transport.calls_to("PncService", "PlanningNaviToPose2D")
            self.assertEqual(len(nav_calls), 2)
            self.assertEqual([c[1]["pose"]["position"]["x"] for c in nav_calls], [0.5, 1.0])
            # the second worker is the only one left armed
            self.assertEqual(spatial._nav_action_id, second["action_id"])
            self.assertEqual(spatial.last_task_id, 12)
        finally:
            device._acp_notify = original_notify

    def test_controlled_spatial_simultaneous_navs_never_overlap(self):
        # 10th PR review: two barrier-released nav dispatches must serialise
        # through the lock-held settle→ActionCancel→new-nav→arm transition:
        # distinct ids, the loser cancelled once, and the OLD task cancelled
        # before the new nav RPC fires.
        captured = []
        original_notify = device._acp_notify
        device._acp_notify = lambda action_id, status, result, tool="": captured.append(
            (action_id, status, result, tool))
        try:
            spatial = self._localized_spatial(1)
            spatial._NAV_POLL_INTERVAL_S = 5.0  # keep the survivor polling
            task_ids = iter([11, 12])
            self.transport.handler = lambda url, service: (
                {"task_id": next(task_ids), "data": {"state": "running"}}
                if service.startswith("PncService/PlanningNaviToPose2D")
                else {"info": {"current_action": "MotionControlAction_MOTION"}}
                if service.startswith("MotionControlActionService/GetAction")
                else self.transport.responses.get(service, {"header": {"code": "0"}}))
            first, second = run_concurrently(
                lambda: spatial.dispatch("navigate_to_pose", {"map_id": 1, "x": 0.5, "y": 0, "yaw": 0}),
                lambda: spatial.dispatch("navigate_to_pose", {"map_id": 1, "x": 1.0, "y": 0, "yaw": 0}))
            self.assertEqual(len({first["action_id"], second["action_id"]}), 2)
            loser = captured[0][0]
            self.assertEqual(captured[0][1], "cancelled")
            self.assertEqual(captured[0][2]["reason"], "replaced_by_new_navigation")
            loser_result = second if loser == second["action_id"] else first
            survivor_result = second if loser == first["action_id"] else first
            self.assertEqual(spatial._nav_action_id, survivor_result["action_id"])
            # the cancelled task is the loser's, and it was cancelled BEFORE
            # the second navigation fired (no overlapping nav tasks).
            cancel_calls = self.transport.calls_to("PncService", "ActionCancel")
            self.assertEqual([c[1]["task_id"] for c in cancel_calls], [loser_result["task_id"]])
            nav_calls = self.transport.calls_to("PncService", "PlanningNaviToPose2D")
            self.assertEqual(len(nav_calls), 2)
            cancel_index = self.transport.calls.index(cancel_calls[0])
            self.assertLess(cancel_index,
                            self.transport.calls.index(nav_calls[1]))
            spatial.dispatch("stop", {})
            time.sleep(0.3)
            for action_id in (first["action_id"], second["action_id"]):
                self.assertEqual(len([c for c in captured if c[0] == action_id]), 1)
        finally:
            device._acp_notify = original_notify

    def test_controlled_spatial_rejects_navigation_without_map_pose_or_full_target(self):
        spatial = find_plugin(self.plugins, "controlled_spatial")
        self.transport.responses["MappingService/GetCurrentWorkingMap"] = {"data": {"map_id": 3}}
        args = {"map_id": 3, "x": 0, "y": 1, "yaw": 0}
        with self.assertRaisesRegex(ValueError, "需要 y"):
            spatial.dispatch("navigate_to_pose", {**args, "y": None})
        with self.assertRaisesRegex(ValueError, "load_map"):
            spatial.dispatch("navigate_to_pose", {**args, "map_id": 4})
        with patch.object(self.nodes, "wait_for_localization", side_effect=ValueError("no_sample")):
            with self.assertRaisesRegex(ValueError, "no_sample"):
                spatial.dispatch("navigate_to_pose", args)
            self.assertEqual(spatial.dispatch("get_pose", {}),
                             {"state": "unavailable", "map_id": 3, "map_name": None, "reason": "no_sample"})
        self.assertEqual(self.transport.calls_to("PncService", "PlanningNaviToPose2D"), [])

    def test_controlled_spatial_navigation_failure_and_rejected_cancel(self):
        spatial = self._localized_spatial(3)
        self.transport.responses["PncService/PlanningNaviToPose2D"] = {"state": "CommonState_FAILURE"}
        args = {"map_id": 3, "x": 1, "y": 0, "yaw": 0.5}
        with self.assertRaisesRegex(device.RpcError, "PlanningNaviToPose2D"):
            spatial.dispatch("navigate_to_pose", args)
        self.assertIsNone(spatial._nav_action_id)

        self.transport.responses["PncService/PlanningNaviToPose2D"] = {"state": "CommonState_SUCCESS", "task_id": "7"}
        self.transport.responses["PncService/ActionCancel"] = {"state": "CommonState_FAILURE"}
        with patch.object(spatial, "_nav_worker"):
            result = spatial.dispatch("navigate_to_pose", args)
        with patch.object(device, "_acp_notify") as notify:
            with self.assertRaisesRegex(device.RpcError, "ActionCancel"):
                spatial.dispatch("navigate_to_pose", args)
            self.assertEqual(len(self.transport.calls_to("PncService", "PlanningNaviToPose2D")), 2)
            notify.assert_not_called()
            self.transport.responses["PncService/ActionGetState"] = {"state": "PncServiceState_FAILED"}
            spatial._NAV_POLL_INTERVAL_S = 0
            spatial._nav_worker(result["action_id"], 7, "navigate_to_pose")
            self.assertEqual(notify.call_args.args[:2], (result["action_id"], "error"))

    def test_controlled_spatial_nav_timeout_cancels_and_tolerates_one_failed_poll(self):
        spatial = self._localized_spatial(3)
        self.transport.responses["PncService/PlanningNaviToPose2D"] = {"state": "CommonState_SUCCESS", "task_id": "7"}
        with patch.object(spatial, "_nav_worker"):
            result = spatial.dispatch("navigate_to_pose", {"map_id": 3, "x": 1, "y": 0, "yaw": 0})
        spatial._NAV_POLL_INTERVAL_S = 0
        states = iter([RuntimeError("blip"), {"state": "PncServiceState_RUNNING"},
                       {"state": "PncServiceState_SUCCESS"}])

        def poll(_task_id):
            state = next(states)
            if isinstance(state, Exception):
                raise state
            return state

        with patch.object(self.nodes.rpc, "navi_state", side_effect=poll), \
                patch.object(device, "_acp_notify") as notify:
            spatial._nav_worker(result["action_id"], 7, "navigate_to_pose")
        self.assertEqual(notify.call_args.args[:2], (result["action_id"], "completed"))

        with patch.object(spatial, "_nav_worker"):
            result = spatial.dispatch("navigate_to_pose", {"map_id": 3, "x": 2, "y": 0, "yaw": 0})
        spatial.NAV_TIMEOUT_S = 0
        with patch.object(device, "_acp_notify") as notify:
            spatial._nav_worker(result["action_id"], 7, "navigate_to_pose")
        self.assertEqual(notify.call_args.args[:2], (result["action_id"], "error"))
        self.assertEqual(self.transport.calls_to("PncService", "ActionCancel")[-1][1], {"task_id": 7})
        self.assertIsNone(spatial._active_task_id)

    def test_controlled_spatial_uses_documented_mapping_and_relocalization_payloads(self):
        spatial = self._localized_spatial(3)
        self.transport.responses["MappingService/GetCurrentWorkingMap"] = {"data": {"map_id": 2}}
        self.transport.responses["SLAMLocalizationService/SLAMGetCurrentLocalizationState"] = {"isRunning": False}
        with patch.object(spatial, "_current_map_id", return_value=3), \
                patch.object(spatial, "_monitor_global_relocalization"):
            spatial.dispatch("load_map", {"map_id": 3})
        self.assertEqual(self.transport.calls_to("MappingService", "SetCurrentWorkingMap")[0][1]["map_id"], 3)
        (_, request), = self.transport.calls_to("RelocalizationService", "StartGlobalRelocalization")
        self.assertEqual(request["command"], "RelocalizationCommand_GLOBAL_START")
        self.assertEqual(request["map_id"], 3)
        spatial.dispatch("stop", {})
        (_, request), = self.transport.calls_to("RelocalizationService", "StopGlobalRelocalization")
        self.assertEqual(request["command"], "RelocalizationCommand_GLOBAL_CANCEL")

    def test_controlled_spatial_automatically_confirms_global_relocalization(self):
        spatial = self._localized_spatial(3)
        spatial._RELOCALIZATION_POLL_S = 0.01
        tracking_rpc = "SLAMLocalizationService/SLAMGetCurrentLocalizationState"
        reloc_rpc = "SLAMRelocalizationService/SLAMGetCurrentRelocalizationState"
        self.transport.responses[tracking_rpc] = {"isRunning": True}
        self.transport.responses[reloc_rpc] = {"isRunning": True}
        tag = {"name": "入口"}
        nav = {"map_id": 3, "x": 1, "y": 0, "yaw": 0.2}
        pose = {"position": {"x": 1, "y": 2}, "angle": 0}
        saw_tracking_stopped = threading.Event()
        started = threading.Event()
        collecting = threading.Event()
        fresh_samples = threading.Event()
        original_state = self.nodes.rpc.localization_state
        original_start = self.nodes.rpc.start_global_relocalization

        def start_relocalization(map_id):
            result = original_start(map_id)
            started.set()
            return result

        def tracking_state():
            result = original_state()
            if result["isRunning"] is False:
                saw_tracking_stopped.set()
            return result

        def read_pose(**kwargs):
            if kwargs:
                collecting.set()
                self.assertTrue(fresh_samples.wait(timeout=2))
            return pose

        self.nodes.wait_for_localization.side_effect = read_pose
        with tempfile.TemporaryDirectory() as folder, patch.object(spatial, "_nav_worker"), \
                patch.object(self.nodes.rpc, "localization_state", side_effect=tracking_state), \
                patch.object(self.nodes.rpc, "start_global_relocalization", side_effect=start_relocalization):
            spatial.waypoint_db = Path(folder) / "waypoints.sqlite3"
            results = []
            worker = threading.Thread(target=lambda: results.append(spatial.dispatch(
                "load_map", {})), daemon=True)
            worker.start()
            self.assertTrue(started.wait(timeout=2))
            try:
                for action, args in (("tag_place", tag), ("navigate_to_pose", nav)):
                    with self.assertRaisesRegex(ValueError, "重定位"):
                        spatial.dispatch(action, args)
                self.nodes.wait_for_localization.assert_not_called()
                self.transport.responses[tracking_rpc] = {"isRunning": False}
                self.assertTrue(saw_tracking_stopped.wait(timeout=2))
                self.transport.responses[reloc_rpc] = {"isRunning": False}
                self.transport.responses[tracking_rpc] = {"isRunning": True}
                self.assertTrue(collecting.wait(timeout=2))
                self.assertEqual(self.nodes.wait_for_localization.call_args.kwargs["min_samples"], 3)
                self.assertGreater(self.nodes.wait_for_localization.call_args.kwargs["produced_after_ns"], 0)
                for action, args in (("tag_place", tag), ("navigate_to_pose", nav)):
                    with self.assertRaisesRegex(ValueError, "重定位"):
                        spatial.dispatch(action, args)
                self.assertFalse(spatial.waypoint_db.exists())
                self.assertEqual(self.transport.calls_to("PncService", "PlanningNaviToPose2D"), [])

                fresh_samples.set()
                worker.join(timeout=2)
                self.assertEqual(results, [{"state": "ready", "map_id": 3, "pose": pose}])
                self.assertEqual(self.transport.calls_to("RelocalizationService", "StopGlobalRelocalization"), [])
                self.assertEqual(spatial.dispatch("get_pose", {})["state"], "ready")
                schema = spatial.get_tool()["inputSchema"]
                self.assertNotIn("stop_global_relocalization", schema["properties"]["action"]["enum"])
                self.assertIn("无需手动停止", schema["properties"]["action"]["description"])
                self.transport.responses["RelocalizationService/StopGlobalRelocalization"] = {
                    "header": {"code": "6684929", "msg": "Relocalization is already stopped"},
                }
                self.assertEqual(stop_relocalization(spatial), {"state": "already_stopped"})
                self.assertEqual(spatial.dispatch("get_pose", {})["state"], "ready")
                self.assertEqual(spatial.dispatch("tag_place", tag)["name"], "入口")
                self.assertEqual(spatial.dispatch("navigate_to_pose", nav)["state"], "navigating")
            finally:
                fresh_samples.set()
                worker.join(timeout=2)

    def test_controlled_spatial_relocalization_timeout_cancels_without_unlocking_pose(self):
        spatial = self._localized_spatial(3)
        spatial._RELOCALIZATION_TIMEOUT_S = 0
        self.transport.responses["SLAMLocalizationService/SLAMGetCurrentLocalizationState"] = {"isRunning": True}
        result = spatial.dispatch("load_map", {"map_id": 3})
        self.assertEqual(result["state"], "failed")
        self.assertIn("超时", result["reason"])
        self.assertIsNone(spatial._global_relocalization_map)
        self.assertEqual(len(self.transport.calls_to("RelocalizationService", "StopGlobalRelocalization")), 1)
        self.assertIn("超时", spatial.dispatch("get_pose", {})["reason"])
        self.nodes.wait_for_localization.assert_not_called()

    def test_controlled_spatial_returns_relocalization_rpc_rejection_in_result(self):
        spatial = self._localized_spatial(3)
        self.transport.responses["SLAMLocalizationService/SLAMGetCurrentLocalizationState"] = {"isRunning": True}
        self.transport.responses["RelocalizationService/StartGlobalRelocalization"] = {
            "header": {"code": "1", "msg": "map rejected"},
        }
        result = spatial.dispatch("load_map", {"map_id": 3})
        self.assertEqual(result["state"], "failed")
        self.assertIn("map rejected", result["reason"])
        self.assertIsNone(spatial._global_relocalization_map)

    def test_controlled_spatial_can_retry_when_firmware_relocalization_already_stopped(self):
        spatial = self._localized_spatial(3)
        self.transport.responses["SLAMLocalizationService/SLAMGetCurrentLocalizationState"] = {"isRunning": False}
        stop_rpc = "RelocalizationService/StopGlobalRelocalization"
        with patch.object(spatial, "_monitor_global_relocalization"):
            spatial.dispatch("load_map", {"map_id": 3})

        self.transport.responses[stop_rpc] = {"header": {"code": "1", "msg": "unexpected"}}
        with self.assertRaises(device.RpcError):
            stop_relocalization(spatial)
        with self.assertRaisesRegex(ValueError, "等待本次定位结束"):
            spatial.dispatch("load_map", {"map_id": 3})

        self.transport.responses[stop_rpc] = {
            "header": {"code": "6684929", "msg": "Relocalization is already stopped"}}
        self.assertEqual(stop_relocalization(spatial), {"state": "already_stopped"})
        self.assertEqual(spatial.dispatch("get_pose", {})["state"], "unavailable")
        self.nodes.wait_for_localization.assert_not_called()
        with patch.object(spatial, "_monitor_global_relocalization"):
            spatial.dispatch("load_map", {"map_id": 3})
        self.assertEqual(len(self.transport.calls_to("RelocalizationService", "StartGlobalRelocalization")), 2)
        stop_relocalization(spatial)

    def test_controlled_spatial_discards_delayed_odom_produced_before_completion(self):
        # A delayed sample and duplicate timestamp cannot count toward readiness.
        samples = iter(((13, 100000000, 5), (14, 100000000, 5), (15, 500000000, 6)))

        def next_sample(_timeout):
            received, nanos, x = next(samples)
            self.nodes._accept_localization(received, "map", 100, nanos, x, 0, 0, 0, 0, 1)

        with patch.object(device.time, "time", return_value=100), \
                patch.object(device.time, "monotonic", side_effect=[11, 11, 11, 11]), \
                patch.object(self.nodes._localization_ready, "wait", side_effect=next_sample):
            self.nodes._accept_localization(12, "map", 99, 500000000, 4, 0, 0, 0, 0, 1)
            pose = self.nodes.wait_for_localization(produced_after_ns=100 * 10**9, min_samples=2)
        self.assertEqual(pose["position"]["x"], 6)

    def test_controlled_spatial_migrates_and_maintains_recorded_waypoints(self):
        spatial = self._localized_spatial(3)
        with tempfile.TemporaryDirectory() as folder:
            spatial.waypoint_db = Path(folder) / "waypoints.sqlite3"
            with sqlite3.connect(spatial.waypoint_db) as db:
                db.execute("CREATE TABLE waypoints (map_id TEXT, name TEXT, pose TEXT, PRIMARY KEY(map_id, name))")
                db.execute("INSERT INTO waypoints VALUES ('3', '旧入口', '{}')")
            original, = waypoints(spatial, {})["waypoints"]
            with self.assertRaisesRegex(ValueError, "unknown action"):
                spatial.dispatch("rename_waypoint", {"name": "旧入口", "new_name": "新入口"})
            self.nodes.wait_for_localization.return_value = {"position": {"x": 2, "y": 1}, "angle": 0}
            updated = spatial.dispatch("update_tag", {"name": "旧入口"})
            self.assertEqual(updated["pose"], self.nodes.wait_for_localization.return_value)
            deleted = spatial.dispatch("untag_place", {"name": "旧入口"})
            for result in (updated, deleted):
                self.assertEqual(result["waypoint_id"], original["waypoint_id"])
            self.assertEqual(waypoints(spatial, {})["waypoints"], [])

    def test_auto_charging_exposes_read_only_state_query(self):
        charging = find_plugin(self.plugins, "auto_charging")
        schema = charging.get_tool()["inputSchema"]
        self.assertEqual(schema["properties"]["action"]["enum"], ["charge_start", "charge_stop", "reset", "state"])
        self.assertEqual(schema["x-resource"], "base")
        self.assertEqual(schema["x-completion"]["actions"], ["charge_start", "charge_stop"])
        self.assertEqual(schema["x-hooks"]["on_interrupt_motion"]["action"], "interrupt_charge")
        self.assertEqual(charging.dispatch("state", {}), {"state": "unknown"})
        self._charging_status("Navigating")
        self.assertEqual(charging.dispatch("state", {}), {"auto_charging": "AutoChargingState_Navigating"})
        self.nodes._skill_status_received_at -= 6
        self.assertEqual(charging.dispatch("state", {}), {"state": "unknown"})
        self.assertEqual(self.transport.calls, [])

    def _charging_status(self, state, *, battery=None):
        status = {"auto_charging": f"AutoChargingState_{state}"}
        if battery is not None:
            status["battery"] = battery
        with self.nodes.lock:
            self.nodes.values["skill_status"] = status
            self.nodes._skill_status_received_at = time.monotonic()

    def test_auto_charging_start(self):
        charging = find_plugin(self.plugins, "auto_charging")
        charging._POLL_INTERVAL_S = 0.005
        self._charging_status("Idle")
        done = threading.Event()
        with patch.object(device, "_acp_notify", side_effect=lambda *_: done.set()) as notify:
            result = charging.dispatch("charge_start", {})
            self.assertTrue(result["action_id"].startswith("auto_charging_"))
            self._charging_status("PlugSuccess")
            self.assertFalse(done.wait(0.03))
            self._charging_status("Charging")
            self.assertTrue(done.wait(1))
            notify.assert_called_once_with(result["action_id"], "completed", {
                "action": "charge_start", "auto_charging": "AutoChargingState_Charging"}, "auto_charging")
        (url, body), = self.transport.calls_to("SkillPilotService", "AutoCharging")
        self.assertEqual(url, "http://10.42.10.12:52893/rpc/aimdk.protocol.SkillPilotService/AutoCharging")
        self.assertEqual(body["command"], "AutoChargingCommand_START")
        self.assertEqual(body["trigger"], "AutoChargingTrigger_AGENT")
        self.assertIn("timestamp", body["header"])

    def test_auto_charging_start_reports_a_lost_response_as_unconfirmed(self):
        # The MDU may have started moving, so this is not a rejection. It used to
        # arrive as `requests`' bare ValueError; `RpcClient.call` now classifies
        # it as RpcTransportError, and this path has to keep treating it the same.
        charging = find_plugin(self.plugins, "auto_charging")
        charging._POLL_INTERVAL_S = 0.005
        self._charging_status("Idle")
        fallback = RecordingTransport(dict(self.transport.responses))

        def handler(url, service):
            if service.startswith("SkillPilotService/AutoCharging"):
                raise device.EmptyRpcResponse(f"{url}: HTTP 200, empty response")
            return fallback(url, {}, None)
        self.transport.handler = handler
        done = threading.Event()
        with patch.object(device, "_acp_notify", side_effect=lambda *_: done.set()):
            result = charging.dispatch("charge_start", {})
            self.assertEqual(result["state"], "start_unconfirmed")
            self.assertIn("empty response", result["reason"])
            self.assertTrue(result["action_id"].startswith("auto_charging_"))
            # Let the tracked action finish so its watcher thread does not outlive
            # the test and keep polling the shared transport.
            self._charging_status("Charging")
            self.assertTrue(done.wait(1))

    def test_auto_charging_stop_waits_for_skillpilot_then_cancels_once(self):
        charging = find_plugin(self.plugins, "auto_charging")
        charging._POLL_INTERVAL_S = 0.005
        self._charging_status("Idle")
        done = threading.Event()
        with patch.object(device, "_acp_notify", side_effect=lambda *_: done.set()) as notify:
            start = charging.dispatch("charge_start", {})
            self._charging_status("Plugging", battery="BatteryState_DualBattery_NotCharging_Normal")
            self.assertNotIn("action_id", charging.dispatch("charge_stop", {}))
            self.assertEqual(charging.dispatch("interrupt_charge", {}), {"state": "stopping"})
            self._charging_status("Charging")
            self.assertFalse(done.wait(0.03))
            self._charging_status("Finished")
            self.assertTrue(done.wait(1))
            self.assertEqual(charging.dispatch("interrupt_charge", {}), {"state": "idle"})
            notify.assert_called_once_with(start["action_id"], "cancelled", {
                "action": "charge_start", "auto_charging": "AutoChargingState_Finished"}, "auto_charging")
        calls = self.transport.calls_to("SkillPilotService", "AutoCharging")
        self.assertEqual([body["command"] for _, body in calls],
                         ["AutoChargingCommand_START", "AutoChargingCommand_STOP"])

    def test_auto_charging_rejects_start_without_skillpilot_status(self):
        charging = find_plugin(self.plugins, "auto_charging")
        result = charging.dispatch("charge_start", {})
        self.assertEqual(result["state"], "rejected")
        self.assertEqual(result["auto_charging"], "unavailable")
        self.assertEqual(self.transport.calls_to("SkillPilotService", "AutoCharging"), [])
        self._charging_status("Idle")
        self.nodes._skill_status_received_at -= 6
        self.assertEqual(charging.dispatch("charge_start", {})["auto_charging"], "unavailable")
        self.assertEqual(self.transport.calls_to("SkillPilotService", "AutoCharging"), [])

    def test_auto_charging_lifecycle_stop_reports_the_stop_it_actually_sent(self):
        charging = find_plugin(self.plugins, "auto_charging")
        charging._POLL_INTERVAL_S = 0.005
        self._charging_status("Idle")
        # Nothing armed: a lifecycle stop is inert and says so.
        self.assertEqual(charging.dispatch("stop", {}), {"state": "idle"})
        self.assertEqual(self.transport.calls_to("SkillPilotService", "AutoCharging"), [])
        done = threading.Event()
        with patch.object(device, "_acp_notify", side_effect=lambda *_: done.set()) as notify:
            start = charging.dispatch("charge_start", {})
            self._charging_status("Navigating")
            # The vendor reply is passed through rather than replaced by a fixed
            # "idle" — the card must not claim it stopped when it has not.
            self.assertEqual(charging.dispatch("stop", {}), {"header": {"code": "0"}})
            # A second lifecycle stop while the cancellation is pending must not
            # send a second STOP.
            self.assertEqual(charging.dispatch("stop", {}), {"state": "stopping"})
            calls = self.transport.calls_to("SkillPilotService", "AutoCharging")
            self.assertEqual([body["command"] for _, body in calls],
                             ["AutoChargingCommand_START", "AutoChargingCommand_STOP"])
            notify.assert_not_called()
            self._charging_status("Idle")
            self.assertTrue(done.wait(1))
            notify.assert_called_once_with(start["action_id"], "cancelled", {
                "action": "charge_start", "auto_charging": "AutoChargingState_Idle"}, "auto_charging")

    def _blocking_start(self, charging):
        """Patch `_command` so a charge_start parks until the test releases it."""
        entered, release = threading.Event(), threading.Event()
        original = charging._command

        def command(action):
            if action == "charge_start":
                entered.set()
                release.wait(2)
            return original(action)

        return entered, release, patch.object(charging, "_command", side_effect=command)

    def test_auto_charging_stop_during_a_start_submission_is_deferred_not_dropped(self):
        """A stop in this window must not be answered as a clean shutdown.

        STOP cannot go out under the START — overtaking it would leave the robot
        docking after a stop was asked for — so it is deferred and sent as soon
        as START is out. Answering "idle" here and dropping it left the robot
        driving to the dock with nothing watching it.
        """
        charging = find_plugin(self.plugins, "auto_charging")
        charging._POLL_INTERVAL_S = 0.005
        self._charging_status("Idle")
        entered, release, patched = self._blocking_start(charging)
        done = threading.Event()
        started = {}
        with patched, patch.object(device, "_acp_notify", side_effect=lambda *_: done.set()):
            worker = threading.Thread(
                target=lambda: started.update(charging.dispatch("charge_start", {})), daemon=True)
            worker.start()
            self.assertTrue(entered.wait(1))
            # Answers immediately — it must not queue behind the start RPC.
            for call in ("interrupt_charge", "stop"):
                with self.subTest(call=call):
                    self.assertEqual(charging.dispatch(call, {})["state"], "stopping")
            self.assertEqual(charging.dispatch("reset", {})["state"], "rejected")
            # No STOP on the wire yet: the START has not left.
            self.assertEqual([body["command"] for _, body in
                              self.transport.calls_to("SkillPilotService", "AutoCharging")], [])
            release.set()
            worker.join(2)
            self.assertEqual(started["state"], "stopping")
            self._charging_status("Idle")
            self.assertTrue(done.wait(1))
        # STOP followed START rather than overtaking it, and was sent exactly once.
        self.assertEqual([body["command"] for _, body in
                          self.transport.calls_to("SkillPilotService", "AutoCharging")],
                         ["AutoChargingCommand_START", "AutoChargingCommand_STOP"])

    def test_auto_charging_timeout_stop_ignores_a_state_seen_before_stop_went_out(self):
        """An Idle produced before STOP reached the MDU is not proof it stopped."""
        charging = find_plugin(self.plugins, "auto_charging")
        charging.START_TIMEOUT_S = 0.02
        charging._POLL_INTERVAL_S = 0.005
        self._charging_status("Idle")
        entered, release = threading.Event(), threading.Event()
        original = charging._command

        def command(action):
            if action == "charge_stop":
                entered.set()
                release.wait(2)
            return original(action)

        done = threading.Event()
        with patch.object(charging, "_command", side_effect=command), \
                patch.object(device, "_acp_notify", side_effect=lambda *_: done.set()) as notify:
            start = charging.dispatch("charge_start", {})
            # The watcher timed out and is now submitting STOP.
            self.assertTrue(entered.wait(1))
            self._charging_status("Idle")        # predates the STOP
            release.set()
            self.assertFalse(done.wait(0.05))    # not accepted as confirmation
            self._charging_status("Finished")    # a genuinely later sample
            self.assertTrue(done.wait(1))
            notify.assert_called_once_with(start["action_id"], "error", {
                "action": "charge_start", "auto_charging": "AutoChargingState_Finished",
                "error": "charging did not reach Charging before the deadline"}, "auto_charging")

    def test_auto_charging_aimrt_mqtt_packet_unwraps_status(self):
        metadata = b"\x0c\x00aimrt-pub_ts\x03\x00123"
        payload = b"\x08\x02\x30\x01"
        frame = b"\x02pb\x01" + metadata + payload
        self.assertEqual(protobuf_payload(frame), payload)
        with self.assertRaisesRegex(ValueError, "metadata"):
            protobuf_payload(frame[:7])
        with self.assertRaisesRegex(ValueError, "payload"):
            protobuf_payload(frame[:-len(payload)])

    def test_auto_charging_invalid_mqtt_payload_does_not_refresh_status(self):
        charging = find_plugin(self.plugins, "auto_charging")

        def decode(payload):
            if payload != b"\x30\x01":
                raise ValueError("could not decode SkillPilotState")
            self._charging_status("Idle")

        subscriber = SkillStateSubscriber.__new__(SkillStateSubscriber)
        subscriber._on_payload = decode
        subscriber._invalid_count = 0
        subscriber._invalid_logged_at = 0.0
        message = types.SimpleNamespace(topic=SKILL_STATE_TOPIC, retain=False, payload=b"\x02pb\x00\x30\x01")
        subscriber._receive(None, None, message)
        self.assertEqual(charging.dispatch("state", {}), {"auto_charging": "AutoChargingState_Idle"})
        self.nodes._skill_status_received_at -= 6

        message.payload = b"\x02pb\x00\x30"
        subscriber._receive(None, None, message)
        self.assertEqual(charging.dispatch("state", {}), {"state": "unknown"})

    def test_auto_charging_timeout_stops_before_reporting_error(self):
        charging = find_plugin(self.plugins, "auto_charging")
        charging.START_TIMEOUT_S = 0.02
        charging._POLL_INTERVAL_S = 0.005
        self._charging_status("Idle")
        stop_sent = threading.Event()
        done = threading.Event()
        original_command = charging._command

        def command(action):
            result = original_command(action)
            if action == "charge_stop":
                stop_sent.set()
            return result

        with patch.object(charging, "_command", side_effect=command), \
                patch.object(device, "_acp_notify", side_effect=lambda *_: done.set()) as notify:
            start = charging.dispatch("charge_start", {})
            self.assertTrue(stop_sent.wait(1))
            self.assertFalse(done.wait(0.03))
            self._charging_status("Idle")
            self.assertTrue(done.wait(1))
            notify.assert_called_once_with(start["action_id"], "error", {
                "action": "charge_start", "auto_charging": "AutoChargingState_Idle",
                "error": "charging did not reach Charging before the deadline"}, "auto_charging")

    def test_auto_charging_start_rejected_outside_motion_but_stop_remains_available(self):
        self.transport.responses["MotionControlActionService/GetAction"] = {
            "info": {"current_action": "MotionControlAction_LIE_DOWN"}}
        charging = find_plugin(self.plugins, "auto_charging")
        result = charging.dispatch("charge_start", {})
        self.assertEqual(result["state"], "rejected")
        self.assertIn("mc_mode stand", result["suggestion"])
        self.assertEqual(self.transport.calls_to("SkillPilotService", "AutoCharging"), [])

        charging._POLL_INTERVAL_S = 0.005
        self._charging_status("Idle", battery="BatteryState_DualBattery_NotCharging_Normal")
        done = threading.Event()
        with patch.object(device, "_acp_notify", side_effect=lambda *_: done.set()) as notify:
            stop = charging.dispatch("charge_stop", {})
            self.assertEqual(charging.dispatch("reset", {})["state"], "rejected")
            self._charging_status("Idle")
            self.assertTrue(done.wait(1))
            notify.assert_called_once_with(stop["action_id"], "completed", {
                "action": "charge_stop", "auto_charging": "AutoChargingState_Idle"}, "auto_charging")
            charging.dispatch("reset", {})
        calls = self.transport.calls_to("SkillPilotService", "AutoCharging")
        self.assertEqual([body["command"] for _, body in calls],
                         ["AutoChargingCommand_STOP", "AutoChargingCommand_RESET"])

    def test_auto_charging_propagates_vendor_rejection(self):
        charging = find_plugin(self.plugins, "auto_charging")
        self._charging_status("Idle")
        self.transport.responses["SkillPilotService/AutoCharging"] = {"header": {"code": "8", "msg": "busy"}}
        with self.assertRaisesRegex(device.RpcError, "busy"):
            charging.dispatch("charge_start", {})

    def test_auto_charging_schema_and_descriptions(self):
        charging_tool = find_plugin(self.plugins, "auto_charging").get_tool()
        schema = charging_tool["inputSchema"]
        self.assertTrue(schema["x-is-dangerous"])
        self.assertEqual(schema["properties"]["confirm"]["type"], "boolean")
        self.assertIn("user has confirmed", schema["properties"]["confirm"]["description"])
        self.assertNotIn("confirm", schema.get("required", []))
        self.assertEqual(schema["x-action-params"]["charge_stop"]["params"], ["confirm"])
        for other in ("charge_start", "reset", "state"):
            self.assertEqual(schema["x-action-params"][other]["params"], [])
        self.assertEqual(schema["x-hooks"], {"on_interrupt_motion": {"action": "interrupt_charge"}})
        self.assertNotIn("charge_stop", schema["x-action-params"]["reset"]["description"])
        self.assertNotIn("先 charge_stop", charging_tool["description"])
        self.assertNotIn("not required when cancelling an in-progress charge_start", charging_tool["description"])
        self.assertIn("not charging", charging_tool["description"])

        mc_tool = find_plugin(self.plugins, "mc_mode").get_tool()
        mc_schema = mc_tool["inputSchema"]
        self.assertNotIn("x-is-dangerous", mc_schema)
        self.assertNotIn("confirm", mc_schema["properties"])
        for text in (
            mc_tool["description"],
            mc_schema["x-action-params"]["get_state"]["description"],
            mc_schema["x-action-params"]["stand"]["description"],
            mc_schema["x-action-params"]["lie_down"]["description"],
        ):
            self.assertTrue(text.isascii(), f"mc_mode description must be English: {text!r}")
        lie_desc = mc_schema["x-action-params"]["lie_down"]["description"]
        self.assertIn("PASSIVE", lie_desc)
        self.assertIn("charge_start", lie_desc)
        self.assertIn("MOTION", lie_desc)

    def test_charge_stop_requires_strict_bool_confirm_when_charging(self):
        charging = find_plugin(self.plugins, "auto_charging")
        self._charging_status("Charging")
        for args in ({}, {"confirm": False}, {"confirm": "true"}, {"confirm": 1}):
            with self.subTest(args=args):
                result = charging.dispatch("charge_stop", args)
                self.assertEqual(result["state"], "rejected")
                self.assertEqual(result["code"], "user_confirmation_required")
                self.assertNotIn("confirm=true", result["reason"].lower())
        self.assertEqual(self.transport.calls_to("SkillPilotService", "AutoCharging"), [])

        with patch.object(charging, "_track", return_value="auto_charging_confirmed"):
            allowed = charging.dispatch("charge_stop", {"confirm": True})
        self.assertEqual(allowed["action_id"], "auto_charging_confirmed")
        calls = self.transport.calls_to("SkillPilotService", "AutoCharging")
        self.assertEqual([body["command"] for _, body in calls], ["AutoChargingCommand_STOP"])

    def test_charge_stop_confirmation_is_default_deny_until_fresh_not_charging(self):
        charging = find_plugin(self.plugins, "auto_charging")

        # Any missing, stale, unknown, or charging state rejects unconfirmed charge_stop.
        denied_cases = [
            ("never_received", lambda: self.nodes._clear_skill_state()),
            ("stale_not_charging", lambda: (
                self._charging_status("Idle", battery="BatteryState_DualBattery_NotCharging_Normal"),
                setattr(self.nodes, "_skill_status_received_at", self.nodes._skill_status_received_at - 6),
            )),
            ("battery_missing", lambda: self._charging_status("Idle")),
            ("battery_unknown", lambda: self._charging_status("Idle", battery="BatteryState_UNKNOWN")),
            ("auto_charging_charging", lambda: self._charging_status(
                "Charging", battery="BatteryState_DualBattery_NotCharging_Normal")),
            ("idle_dual_battery_charging", lambda: self._charging_status(
                "Idle", battery="BatteryState_DualBattery_Charging")),
        ]
        for label, setup in denied_cases:
            with self.subTest(denied=label):
                self.transport.calls.clear()
                setup()
                rejected = charging.dispatch("charge_stop", {})
                self.assertEqual(rejected["state"], "rejected")
                self.assertEqual(rejected["code"], "user_confirmation_required")
                self.assertNotIn("confirm=true", rejected["reason"].lower())
                self.assertEqual(self.transport.calls_to("SkillPilotService", "AutoCharging"), [])
                with patch.object(charging, "_track", return_value=f"confirmed_{label}"):
                    allowed = charging.dispatch("charge_stop", {"confirm": True})
                self.assertEqual(allowed["action_id"], f"confirmed_{label}")
                self.assertEqual(
                    [body["command"] for _, body in self.transport.calls_to("SkillPilotService", "AutoCharging")],
                    ["AutoChargingCommand_STOP"],
                )

        # Fresh non-charging states allow unconfirmed charge_stop.
        for state in ("Idle", "Navigating"):
            with self.subTest(allowed=state):
                self.transport.calls.clear()
                self._charging_status(state, battery="BatteryState_DualBattery_NotCharging_Normal")
                with patch.object(charging, "_track", return_value=f"act_{state}"):
                    res = charging.dispatch("charge_stop", {})
                self.assertEqual(res["action_id"], f"act_{state}")
                self.assertEqual(
                    [body["command"] for _, body in self.transport.calls_to("SkillPilotService", "AutoCharging")],
                    ["AutoChargingCommand_STOP"],
                )

    def test_charge_stop_gate_applies_during_charge_start_but_hooks_bypass(self):
        charging = find_plugin(self.plugins, "auto_charging")
        self._charging_status("Idle", battery="BatteryState_DualBattery_NotCharging_Normal")
        self.nodes._skill_status_received_at -= 6  # stale -> default-deny for charge_stop

        # Idle interrupt_charge and lifecycle stop never require confirm.
        self.assertEqual(charging.dispatch("interrupt_charge", {}), {"state": "idle"})
        self.assertEqual(charging.dispatch("stop", {}), {"state": "idle"})
        self.assertEqual(self.transport.calls_to("SkillPilotService", "AutoCharging"), [])

        # Active charge_start (_pending): unconfirmed charge_stop is rejected without mutating _pending.
        pending = device._ChargingAction("act_start", "charge_start", 0.0, time.monotonic() + 60)
        charging._pending = pending
        rejected = charging.dispatch("charge_stop", {})
        self.assertEqual(rejected["state"], "rejected")
        self.assertEqual(rejected["code"], "user_confirmation_required")
        self.assertNotIn("confirm=true", rejected["reason"].lower())
        self.assertIs(charging._pending, pending)
        self.assertFalse(pending.stopping)
        self.assertEqual(self.transport.calls_to("SkillPilotService", "AutoCharging"), [])

        res = charging.dispatch("charge_stop", {"confirm": True})
        self.assertEqual(res, {"header": {"code": "0"}})
        self.assertEqual([body["command"] for _, body in self.transport.calls_to("SkillPilotService", "AutoCharging")],
                         ["AutoChargingCommand_STOP"])

        # interrupt_charge and lifecycle stop still send STOP on stale state without confirm.
        for hook_action in ("interrupt_charge", "stop"):
            with self.subTest(pending_hook=hook_action):
                self.transport.calls.clear()
                charging._pending = device._ChargingAction("act_start", "charge_start", 0.0, time.monotonic() + 60)
                hook_res = charging.dispatch(hook_action, {})
                self.assertEqual(hook_res, {"header": {"code": "0"}})
                self.assertEqual(
                    [body["command"] for _, body in self.transport.calls_to("SkillPilotService", "AutoCharging")],
                    ["AutoChargingCommand_STOP"],
                )
        charging._pending = None

        # In-flight charge_start (_starting): unconfirmed charge_stop leaves _stop_requested False;
        # confirm=True, interrupt_charge, and stop all set _stop_requested True.
        charging._starting = True
        try:
            self.transport.calls.clear()
            rejected = charging.dispatch("charge_stop", {})
            self.assertEqual(rejected["state"], "rejected")
            self.assertEqual(rejected["code"], "user_confirmation_required")
            self.assertNotIn("confirm=true", rejected["reason"].lower())
            self.assertFalse(charging._stop_requested)
            self.assertEqual(self.transport.calls_to("SkillPilotService", "AutoCharging"), [])

            for action, args in (("charge_stop", {"confirm": True}), ("interrupt_charge", {}), ("stop", {})):
                with self.subTest(starting_action=action):
                    charging._stop_requested = False
                    deferred = charging.dispatch(action, args)
                    self.assertEqual(deferred["state"], "stopping")
                    self.assertTrue(charging._stop_requested)
        finally:
            charging._starting = False
            charging._stop_requested = False

    # -- model resource --

    def test_model_returns_urdf(self):
        model = find_plugin(self.plugins, "model")
        result = model.dispatch("model", {})
        self.assertIn("<robot", result["urdf"])
        self.assertIn("a3_ultra", result["urdf"].lower())


class RobotSubnetIpTests(unittest.TestCase):
    """_robot_subnet_ip must only trust a genuine 10.42.10.x source address.

    On a host with no specific route to the robot subnet, the UDP-connect trick
    returns the *default-route* address (e.g. an office LAN 192.168.x.x) —
    whitelisting that would silently expose domain 42 on the office LAN while
    domain 232 still cannot reach the A3 units. Patch socket to force each path.
    """

    def _patch_socket(self, getsockname_ip):
        class FakeSocket:
            def __init__(self, family, kind):
                pass

            def __enter__(self):
                return self

            def __exit__(self, *exc):
                return False

            def connect(self, address):
                pass

            def getsockname(self):
                return (getsockname_ip, 12345)

        # Patch only the driver module. MQTT workers also use the stdlib socket.
        proxy = types.SimpleNamespace(socket=FakeSocket, AF_INET=main.socket.AF_INET,
                                      SOCK_DGRAM=main.socket.SOCK_DGRAM)
        patcher = patch.object(main, "socket", proxy)
        patcher.start()
        self.addCleanup(patcher.stop)

    def test_returns_address_on_robot_subnet(self):
        self._patch_socket("10.42.10.77")
        self.assertEqual(main._robot_subnet_ip(), "10.42.10.77")

    def test_rejects_default_route_office_address(self):
        self._patch_socket("192.168.1.42")
        self.assertEqual(main._robot_subnet_ip(), "")

    def test_rejects_adjacent_subnet(self):
        # 10.42.11.x is NOT the A3 body subnet — must not be whitelisted.
        self._patch_socket("10.42.11.5")
        self.assertEqual(main._robot_subnet_ip(), "")

    def test_socket_error_returns_empty(self):
        self._patch_socket("10.42.10.77")
        with patch.object(main.socket, "socket", side_effect=OSError("no route to host")):
            self.assertEqual(main._robot_subnet_ip(), "")

    def test_occupied_driver_port_rejects_start_before_dds_or_registration(self):
        import socket

        # macOS can allow a wildcard bind alongside a loopback listener.
        # Reserve the same wildcard address as the driver without listening.
        with socket.socket() as reserved:
            reserved.bind(("", 0))
            port = reserved.getsockname()[1]
            with patch("common.vendor_runtime.load_config", return_value={"mcp_port": port}), \
                    patch.object(main, "_select_profile") as setup, \
                    patch("common.vendor_runtime.run_driver") as run:
                with self.assertRaisesRegex(RuntimeError, str(port)):
                    main.main()
                setup.assert_not_called()
                run.assert_not_called()
        with patch("common.vendor_runtime.load_config", return_value={"mcp_port": port}):
            main._check_driver_port()

    def test_select_profile_writes_profile_and_sets_env(self):
        # Successful path: on a robot-subnet host the profile must actually be
        # written (to a directory the Dockerfile creates) and the env var set.
        # Regression: the profile used to live in /work/agibot-a3/, which no
        # build step creates — the write failed on the robot, the OSError
        # branch cleared FASTRTPS_DEFAULT_PROFILES_FILE, and both domains
        # fell back to every interface.
        self._patch_socket("10.42.10.77")
        # Redirect the profile path into a temp dir (parent directory exists,
        # so the write succeeds like it does in the container).
        with tempfile.TemporaryDirectory() as tmp:
            fake_path = str(Path(tmp) / "dds-profile.xml")
            original_profile_path = main.PROFILE_PATH
            main.PROFILE_PATH = fake_path
            self.addCleanup(setattr, main, "PROFILE_PATH", original_profile_path)
            original_env = main.os.environ.pop("FASTRTPS_DEFAULT_PROFILES_FILE", None)
            self.addCleanup(main.os.environ.pop, "FASTRTPS_DEFAULT_PROFILES_FILE", None)
            if original_env is not None:
                self.addCleanup(main.os.environ.__setitem__,
                                "FASTRTPS_DEFAULT_PROFILES_FILE", original_env)
            main._select_profile()
            self.assertEqual(main.os.environ.get("FASTRTPS_DEFAULT_PROFILES_FILE"),
                             fake_path)
            text = Path(fake_path).read_text(encoding="utf-8")
            self.assertIn("<address>10.42.10.77</address>", text)
            self.assertIn("<address>127.0.0.1</address>", text)
            self.assertIn("<receiveBufferSize>16777216</receiveBufferSize>", text)
            self.assertIn("<maxMessageSize>65500</maxMessageSize>", text)

    def test_profile_path_lives_in_dockerfile_created_directory(self):
        # /work/agibot/A3/ is COPYied by the Dockerfile; /work/agibot-a3/ never
        # exists, so writing there would fail on the robot.
        self.assertTrue(main.PROFILE_PATH.startswith("/work/agibot/A3/"))


class MirrorStreamTests(unittest.TestCase):
    """Feed messages into the robot-side subscriptions and verify the core-domain
    JSON mirror fires (the pattern the dashboard consumes)."""

    def setUp(self):
        self.config = json.loads(json.dumps(BASE_CONFIG))
        self.config["plugins"] = FULL_PLUGINS
        self.plugins, _ = build_bundle_plugins(self.config)
        self.nodes = next(iter(self.plugins.values())).nodes

    def _callback(self, topic):
        for robot_topic, callback in self.nodes.robot.subscriptions:
            if robot_topic == topic:
                return callback
        raise KeyError(topic)

    def test_arm_state_mirror_publishes_json(self):
        msg = FakeMsg()
        msg.name = ["left_shoulder_pitch_joint"]
        msg.position = [0.1]
        msg.velocity = [0.0]
        msg.effort = [0.0]
        self._callback("/motion/control/arm_joint_state")(msg)
        core_pub = self.nodes.core.publishers["/test_ns/arm_state"]
        (out,) = core_pub.published
        payload = json.loads(out.data)
        self.assertEqual(payload["name"], ["left_shoulder_pitch_joint"])
        self.assertEqual(self.nodes.snapshot("arm_state")["position"], [0.1])

    def _build_nodes_with_fake_pb(self, *, parse_fn=None):
        class FakePbChannel:
            def __init__(self):
                self.payload = b""

            def ParseFromString(self, data):
                self.payload = bytes(data)
                if parse_fn is not None:
                    parse_fn(self.payload)

        bms_pb2 = types.SimpleNamespace(BmsStateChannel=FakePbChannel)
        state_pb2 = types.SimpleNamespace(EmergencyStateChannel=FakePbChannel)
        bms_mod = types.ModuleType("aimdk.protocol.hal.bms")
        bms_mod.hal_bms_channel_pb2 = bms_pb2
        state_mod = types.ModuleType("aimdk.protocol.hal.state")
        state_mod.hal_state_channel_pb2 = state_pb2
        fake_modules = {
            "aimdk": types.ModuleType("aimdk"),
            "aimdk.protocol": types.ModuleType("aimdk.protocol"),
            "aimdk.protocol.hal": types.ModuleType("aimdk.protocol.hal"),
            "aimdk.protocol.hal.bms": bms_mod,
            "aimdk.protocol.hal.bms.hal_bms_channel_pb2": bms_pb2,
            "aimdk.protocol.hal.state": state_mod,
            "aimdk.protocol.hal.state.hal_state_channel_pb2": state_pb2,
        }
        with patch.dict(sys.modules, fake_modules):
            plugins, _ = build_bundle_plugins(self.config)
        return plugins, next(iter(plugins.values())).nodes

    def test_battery_and_estop_subscriptions_use_distinct_robot_callback_groups(self):
        plugins, nodes = self._build_nodes_with_fake_pb()
        bms_topic = "/aima/bms/data/pb_3Aaimdk_2Eprotocol_2EBmsStateChannel"
        estop_topic = "/hal_state/emergency/pb_3Aaimdk_2Eprotocol_2EEmergencyStateChannel"
        robot_topics = {topic for topic, _ in nodes.robot.subscriptions}
        self.assertIn(bms_topic, robot_topics)
        self.assertIn(estop_topic, robot_topics)
        bms_group = nodes.robot.callback_groups[bms_topic]
        estop_group = nodes.robot.callback_groups[estop_topic]
        self.assertIsNotNone(bms_group)
        self.assertIsNotNone(estop_group)
        self.assertIsNot(bms_group, estop_group)
        self.assertIsNot(bms_group, nodes._joint_callback_group)
        self.assertIsNot(estop_group, nodes._joint_callback_group)
        self.assertFalse(hasattr(nodes, "_slow_state_timer"))
        battery_desc = find_plugin(plugins, "battery").get_tool()["description"]
        self.assertIn("pack{i}_current_a", battery_desc)
        self.assertIn("silent", battery_desc)
        self.assertIn("omitted", battery_desc)
        estop_desc = find_plugin(plugins, "estop").get_tool()["description"]
        self.assertTrue(estop_desc.isascii())
        self.assertIn("1 Hz", estop_desc)
        self.assertIn("immediately", estop_desc)
        self.assertIn("silent", estop_desc)
        degraded_estop = find_plugin(self.plugins, "estop").get_tool()["description"]
        self.assertTrue(degraded_estop.isascii())

        # Do not silently fall back to the default callback group if callback_group is unsupported.
        orig_create_sub = FakeNode.create_subscription
        def legacy_create_sub(node, msg_type, topic, callback, qos):
            return orig_create_sub(node, msg_type, topic, callback, qos)
        with patch.object(FakeNode, "create_subscription", legacy_create_sub):
            with self.assertRaises(TypeError):
                self._build_nodes_with_fake_pb()

    def test_battery_callback_throttles_decoding_and_publishing_to_1hz(self):
        bms_topic = "/aima/bms/data/pb_3Aaimdk_2Eprotocol_2EBmsStateChannel"
        now = [10.0]
        with patch.object(device.time, "monotonic", side_effect=lambda: now[0]), \
                patch.object(device.A3Nodes, "_decode_bms", side_effect=lambda msg: {"seq": msg.data}) as decode_bms:
            _, nodes = self._build_nodes_with_fake_pb()
            bms_cb = dict(nodes.robot.subscriptions)[bms_topic]
            bms_pub = nodes.core.publishers["/test_ns/battery"]

            # No messages yet -> silent.
            self.assertEqual(bms_pub.published, [])

            bms_cb(types.SimpleNamespace(data=1))
            now[0] = 10.2
            bms_cb(types.SimpleNamespace(data=2))
            now[0] = 10.99
            bms_cb(types.SimpleNamespace(data=3))
            self.assertEqual(decode_bms.call_count, 1)
            self.assertEqual([json.loads(m.data) for m in bms_pub.published], [{"seq": 1}])

            now[0] = 11.0
            bms_cb(types.SimpleNamespace(data=4))
            self.assertEqual(decode_bms.call_count, 2)
            self.assertEqual([json.loads(m.data) for m in bms_pub.published], [{"seq": 1}, {"seq": 4}])
            self.assertNotIn("battery", nodes.values)

    def test_estop_callback_publishes_edges_immediately_and_steady_state_at_1hz(self):
        estop_topic = "/hal_state/emergency/pb_3Aaimdk_2Eprotocol_2EEmergencyStateChannel"
        now = [10.0]
        payloads = {
            b"idle1": {"header": {"timestamp": {"seconds": "100"}}, "data": {}},
            b"idle2": {"header": {"timestamp": {"seconds": "101"}}, "data": {}},
            b"idle3": {"header": {"timestamp": {"seconds": "102"}}, "data": {}},
            b"press1": {"header": {"timestamp": {"seconds": "103"}}, "data": {"wired_estop": True}},
            b"press2": {"header": {"timestamp": {"seconds": "104"}}, "data": {"wired_estop": True}},
            # Releasing a switch omits the default-false proto3 field.
            b"release": {"header": {"timestamp": {"seconds": "105"}}, "data": {}},
            b"after1": {"header": {"timestamp": {"seconds": "106"}}, "data": {}},
            b"after2": {"header": {"timestamp": {"seconds": "107"}}, "data": {}},
        }
        _, nodes = self._build_nodes_with_fake_pb()
        estop_cb = dict(nodes.robot.subscriptions)[estop_topic]
        estop_pub = nodes.core.publishers["/test_ns/estop"]

        with patch.object(device.time, "monotonic", side_effect=lambda: now[0]), \
                patch.object(device.A3Nodes, "_protobuf_json", side_effect=lambda ch: payloads[ch.payload]):
            estop_cb(types.SimpleNamespace(data=b"idle1"))
            now[0] = 10.5
            estop_cb(types.SimpleNamespace(data=b"idle2"))  # header-only change within 1 s -> skipped
            self.assertEqual(len(estop_pub.published), 1)

            now[0] = 11.0
            estop_cb(types.SimpleNamespace(data=b"idle3"))  # 1 Hz steady-state tick
            self.assertEqual(len(estop_pub.published), 2)

            now[0] = 11.2
            estop_cb(types.SimpleNamespace(data=b"press1"))  # switch pressed -> immediate
            self.assertEqual(len(estop_pub.published), 3)
            self.assertTrue(json.loads(estop_pub.published[-1].data)["data_wired_estop"])

            now[0] = 11.5
            estop_cb(types.SimpleNamespace(data=b"press2"))  # still pressed, header-only -> skipped
            self.assertEqual(len(estop_pub.published), 3)

            now[0] = 11.6
            estop_cb(types.SimpleNamespace(data=b"release"))  # switch released (field vanishes) -> immediate
            self.assertEqual(len(estop_pub.published), 4)
            self.assertNotIn("data_wired_estop", json.loads(estop_pub.published[-1].data))

            # 1 Hz window resets from the 11.6 s edge publish.
            now[0] = 12.1
            estop_cb(types.SimpleNamespace(data=b"after1"))
            self.assertEqual(len(estop_pub.published), 4)
            now[0] = 12.6
            estop_cb(types.SimpleNamespace(data=b"after2"))
            self.assertEqual(len(estop_pub.published), 5)
            self.assertNotIn("estop", nodes.values)

    def test_slow_state_decode_failure_does_not_publish_or_spin_or_block_other_stream(self):
        bms_topic = "/aima/bms/data/pb_3Aaimdk_2Eprotocol_2EBmsStateChannel"
        estop_topic = "/hal_state/emergency/pb_3Aaimdk_2Eprotocol_2EEmergencyStateChannel"
        now = [20.0]
        parse_calls = []

        def parse_fn(data):
            parse_calls.append(data)
            if data.startswith(b"bad"):
                raise ValueError("corrupt protobuf")

        _, nodes = self._build_nodes_with_fake_pb(parse_fn=parse_fn)
        bms_cb = dict(nodes.robot.subscriptions)[bms_topic]
        estop_cb = dict(nodes.robot.subscriptions)[estop_topic]
        bms_pub = nodes.core.publishers["/test_ns/battery"]
        estop_pub = nodes.core.publishers["/test_ns/estop"]

        def fake_pb_json(ch):
            if ch.payload == b"ok_bms":
                return {"bms_datas": [{"charge": 80}]}
            return {"data": {"wired_estop": False}}

        with patch.object(device.time, "monotonic", side_effect=lambda: now[0]), \
                patch.object(device.A3Nodes, "_protobuf_json", side_effect=fake_pb_json):
            # Battery parse failure: no wrapper metadata published, error recorded, throttled for 1 s.
            bms_cb(types.SimpleNamespace(data=b"bad_bms_1"))
            now[0] = 20.05
            bms_cb(types.SimpleNamespace(data=b"bad_bms_2"))
            now[0] = 20.5
            bms_cb(types.SimpleNamespace(data=b"bad_bms_3"))
            self.assertEqual(bms_pub.published, [])
            self.assertEqual(nodes._stream_errors.get("battery"), 1)
            self.assertEqual(parse_calls, [b"bad_bms_1"])

            # Estop still publishes normally while battery is failing.
            estop_cb(types.SimpleNamespace(data=b"ok_estop"))
            self.assertEqual(len(estop_pub.published), 1)

            # Estop parse failure does not publish wrapper metadata or block battery recovery.
            now[0] = 21.0
            estop_cb(types.SimpleNamespace(data=b"bad_estop"))
            self.assertEqual(len(estop_pub.published), 1)
            self.assertEqual(nodes._stream_errors.get("estop"), 1)

            bms_cb(types.SimpleNamespace(data=b"ok_bms"))
            self.assertEqual(len(bms_pub.published), 1)
            self.assertEqual(json.loads(bms_pub.published[0].data)["pack0_soc_percent"], 80)

            # Estop recovers on next valid message once due (1.0 s after 20.5 s).
            now[0] = 21.5
            estop_cb(types.SimpleNamespace(data=b"ok_estop"))
            self.assertEqual(len(estop_pub.published), 2)

    def test_decode_bms_outputs_explicit_fields_and_filters_vendor_internals(self):
        _, nodes = self._build_nodes_with_fake_pb()
        wrapper = types.SimpleNamespace(data=b"raw")

        # a) Normal alternating dual-pack charging with vendor FAILED slow-start flag.
        alternating = {
            "header": {"timestamp": {"seconds": "1766322600"}},
            "bms_datas": [
                {
                    "voltage": 61530.0, "current": -28.0, "charge": 63.0, "temperature": 285.0,
                    "charger_state": "ChargerConnected",
                    "battery_slow_start_recharge_state": "BatterySlowStartRechargeState_FAILED",
                    "charger_output_state": "BatteryFullState_NORMAL",
                },
                {
                    "voltage": 66030.0, "current": 2368.0, "charge": 97.0, "temperature": 310.0,
                    "charger_state": "ChargerConnected",
                    "power_supply_status": "PowerSupplyStatus_CHARGING",
                    "abnormal_state": "PowerAbnormalStatus_NORMAL",
                },
            ],
        }
        with patch.object(nodes, "_protobuf_json", return_value=alternating):
            out = nodes._decode_bms(wrapper)
        self.assertEqual(out, {
            "sample_time_s": 1766322600,
            "charger_connected": True,
            "charging": True,
            "pack0_soc_percent": 63.0,
            "pack0_voltage_v": 61.53,
            "pack0_current_a": -0.028,
            "pack0_temperature_c": 28.5,
            "pack1_soc_percent": 97.0,
            "pack1_voltage_v": 66.03,
            "pack1_current_a": 2.368,
            "pack1_temperature_c": 31.0,
        })
        self.assertIsInstance(out["sample_time_s"], int)
        serialized = json.dumps(out)
        self.assertNotIn("fault", serialized)
        self.assertNotIn("FAILED", serialized)
        self.assertNotIn("ABNORMAL", serialized)

        # b) Unplugged discharging with omitted charger_state and vendor ABNORMAL output state.
        discharging = {
            "header": {"timestamp": {"seconds": "1766322700"}},
            "bms_datas": [{
                "voltage": 60000.0, "current": -3464.0, "charge": 60.0, "temperature": 270.0,
                "charger_output_state": "ChargerOutputState_ABNORMAL",
            }],
        }
        with patch.object(nodes, "_protobuf_json", return_value=discharging):
            out = nodes._decode_bms(wrapper)
        self.assertFalse(out["charger_connected"])
        self.assertFalse(out["charging"])
        self.assertEqual(out["pack0_current_a"], -3.464)
        self.assertNotIn("pack0_fault", out)
        self.assertNotIn("ABNORMAL", json.dumps(out))

        # c) Omitted proto3 zero fields default to 0; missing/zero timestamp omits sample_time_s.
        for payload in ({"bms_datas": [{}]}, {"header": {"timestamp": {"seconds": "0"}}, "bms_datas": [{}]}):
            with patch.object(nodes, "_protobuf_json", return_value=payload):
                out = nodes._decode_bms(wrapper)
            self.assertNotIn("sample_time_s", out)
            self.assertEqual(out, {
                "charger_connected": False,
                "charging": False,
                "pack0_soc_percent": 0,
                "pack0_voltage_v": 0.0,
                "pack0_current_a": 0.0,
                "pack0_temperature_c": 0.0,
            })

        # d) Non-normal abnormal_state emits pack{i}_fault verbatim.
        faulted = {
            "bms_datas": [
                {"abnormal_state": "PowerAbnormalStatus_NORMAL"},
                {"abnormal_state": "PowerAbnormalStatus_OVERVOLTAGE"},
            ],
        }
        with patch.object(nodes, "_protobuf_json", return_value=faulted):
            out = nodes._decode_bms(wrapper)
        self.assertNotIn("pack0_fault", out)
        self.assertEqual(out["pack1_fault"], "PowerAbnormalStatus_OVERVOLTAGE")

    def test_decode_bms_round_trips_through_aimdk_protobuf(self):
        try:
            from aimdk.protocol.hal.bms.hal_bms_channel_pb2 import BmsStateChannel
        except ModuleNotFoundError as exc:
            if exc.name != "aimdk":
                raise
            self.skipTest("install the A3 AimDK wheel to verify its BMS wire format")
        from google.protobuf.json_format import ParseDict

        channel = ParseDict({
            "header": {"timestamp": {"seconds": 1766322600}},
            "bms_datas": [
                {
                    "voltage": 61530, "current": -28, "charge": 63, "temperature": 285,
                    "charger_state": "ChargerConnected",
                    "power_supply_status": "PowerSupplyStatus_IDEL",
                    "abnormal_state": "PowerAbnormalStatus_NORMAL",
                },
                {
                    "voltage": 66030, "current": 2368, "charge": 97, "temperature": 310,
                    "charger_state": "ChargerConnected",
                    "power_supply_status": "PowerSupplyStatus_CHARGING",
                    "abnormal_state": "PowerAbnormalStatus_NORMAL",
                },
            ],
        }, BmsStateChannel())
        self.nodes._pb = {"bms": BmsStateChannel}
        decoded = self.nodes._decode_bms(types.SimpleNamespace(data=channel.SerializeToString()))
        self.assertEqual(decoded, {
            "sample_time_s": 1766322600,
            "charger_connected": True,
            "charging": True,
            "pack0_soc_percent": 63.0,
            "pack0_voltage_v": 61.53,
            "pack0_current_a": -0.028,
            "pack0_temperature_c": 28.5,
            "pack1_soc_percent": 97.0,
            "pack1_voltage_v": 66.03,
            "pack1_current_a": 2.368,
            "pack1_temperature_c": 31.0,
        })

    def test_imu_snapshots_merge(self):
        for topic, key in (("/ros2/body_drive/pelvis_imu/data", "imu_pelvis"),
                           ("/ros2/body_drive/torso_imu/data", "imu_torso")):
            msg = FakeMsg()
            msg.linear_acceleration.x = 0.01
            self._callback(topic)(msg)
        imu = find_plugin(self.plugins, "imu")
        result = imu.dispatch("query", {})
        self.assertEqual(result["pelvis"]["linear_acceleration"]["x"], 0.01)
        self.assertEqual(result["torso"]["linear_acceleration"]["x"], 0.01)

    def test_skeleton_includes_live_pelvis_imu_quaternion(self):
        imu = types.SimpleNamespace(orientation=types.SimpleNamespace(
            w=0.0, x=0.7071068, y=0.0, z=0.7071068))
        self._callback("/ros2/body_drive/pelvis_imu/data")(imu)
        payload = json.loads(self.nodes._joint_skeleton_pub.published[-1].data)
        self.assertAlmostEqual(payload["imu_quat"][0], 0.0, places=6)
        self.assertAlmostEqual(payload["imu_quat"][1], 0.7071068, places=6)
        self.assertAlmostEqual(payload["imu_quat"][2], 0.0, places=6)
        self.assertAlmostEqual(payload["imu_quat"][3], 0.7071068, places=6)

    def test_skeleton_ignores_unavailable_imu_orientation(self):
        # ROS defines covariance[0] == -1 as "orientation unavailable".  The
        # HAL may nevertheless populate an identity quaternion; using it
        # would force the rendered body upright while it is lying down.
        imu = types.SimpleNamespace(
            orientation=types.SimpleNamespace(w=1.0, x=0.0, y=0.0, z=0.0),
            orientation_covariance=[-1.0] + [0.0] * 8)
        self._callback("/ros2/body_drive/pelvis_imu/data")(imu)
        payload = json.loads(self.nodes._joint_skeleton_pub.published[-1].data)
        self.assertNotIn("imu_quat", payload)

    def test_skeleton_includes_live_waist_feedback(self):
        msg = types.SimpleNamespace(
            name=["waist_yaw_joint", "waist_roll_joint", "waist_pitch_joint"],
            position=[0.1, -0.2, 0.3], velocity=[0.0, 0.0, 0.0],
            effort=[0.0, 0.0, 0.0])
        self._callback("/motion/control/waist_joint_state")(msg)
        payload = json.loads(self.nodes._joint_skeleton_pub.published[-1].data)
        by_name = {joint["name"]: joint["q"] for joint in payload["joints"]}
        self.assertEqual(by_name["waist_yaw_joint"], 0.1)
        self.assertEqual(by_name["waist_roll_joint"], -0.2)
        self.assertEqual(by_name["waist_pitch_joint"], 0.3)

    def test_skeleton_maps_indexed_hand_feedback_to_urdf_fingers(self):
        msg = types.SimpleNamespace(
            name=[f"left_hand_joint_{index}" for index in range(10)],
            position=[0, 512, 1024, 1536, 2048, 2560, 3072, 3584, 4000, 4096],
            velocity=[0.0] * 10, effort=[0.0] * 10, frame_id="O10Hand")
        self._callback("/motion/control/hand_joint_state")(msg)
        payload = json.loads(self.nodes._joint_skeleton_pub.published[-1].data)
        by_name = {joint["name"]: joint["q"] for joint in payload["joints"]}
        self.assertAlmostEqual(by_name["L_thumb_roll_joint"],
                               device.HAND_JOINT_LIMITS["L_thumb_roll_joint"][0])
        low, high = device.HAND_JOINT_LIMITS["L_thumb_abad_joint"]
        self.assertAlmostEqual(by_name["L_thumb_abad_joint"], high - (high - low) / 8)
        self.assertIn("L_pinky_pip_joint", by_name)
        self.assertAlmostEqual(by_name["L_index_dip_joint"],
                               by_name["L_index_pip_joint"] * 1.097)
        self.assertNotIn("left_thumb_roration_0", by_name)

    def test_skeleton_uses_o10_model_and_mirrored_hand_limits(self):
        model_indices = device._skeleton_joint_indices()
        for name in ("L_thumb_roll_joint", "L_index_dip_joint",
                     "R_thumb_roll_joint", "R_index_dip_joint"):
            self.assertIn(name, model_indices)
        urdf = self.nodes.urdf_text()
        self.assertIn('name="L_thumb_roll_joint"', urdf)
        self.assertIn('name="R_thumb_roll_joint"', urdf)
        self.assertNotIn("left_hand_channel_", urdf)
        self.assertIn('mimic joint="L_thumb_mcp_joint" multiplier="1.33"', urdf)

    def test_o10_hand_mount_applies_relative_pose_correction(self):
        hand_root = ET.parse(device.RESOURCE_DIR / "a3_o10_hand.urdf").getroot()
        a3_root = ET.parse(device.RESOURCE_DIR / "a3_ultra.urdf").getroot()

        def rotation(rpy_text):
            roll, pitch, yaw = map(float, rpy_text.split())
            cr, sr = math.cos(roll), math.sin(roll)
            cp, sp = math.cos(pitch), math.sin(pitch)
            cy, sy = math.cos(yaw), math.sin(yaw)
            return [
                [cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
                [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
                [-sp, cp * sr, cp * cr],
            ]

        def multiply(a, b):
            return [[sum(a[i][k] * b[k][j] for k in range(3))
                     for j in range(3)] for i in range(3)]

        mounts = {
            "left": ("L_palm_joint", "left_hand_O10_joint",
                     "-1.5739817 0 -3.1408",
                     "1.567611 0.0000025 -3.1407927"),
            "right": ("R_palm_joint", "right_hand_O10_joint",
                      "1.5739817 0 -3.1415887",
                      "-1.5707963 0 0.0000034"),
        }
        relative_corrections = {
            "left": ((-1, 0, 0), (0, 1, 0), (0, 0, -1)),
            "right": ((1, 0, 0), (0, -1, 0), (0, 0, -1)),
        }
        for side, (name, wrist_joint, expected, previous) in mounts.items():
            origin = hand_root.find(f"joint[@name='{name}']/origin")
            self.assertEqual(origin.attrib["rpy"], expected)
            wrist_origin = a3_root.find(f"joint[@name='{wrist_joint}']/origin")
            wrist = rotation(wrist_origin.attrib["rpy"])
            total = multiply(wrist, rotation(origin.attrib["rpy"]))
            previous_total = multiply(wrist, rotation(previous))
            relative_total = multiply(total, [list(row) for row in zip(*previous_total)])
            for row in range(3):
                for col in range(3):
                    self.assertAlmostEqual(relative_total[row][col], relative_corrections[side][row][col],
                                           delta=0.003, msg=f"{side} relative correction {relative_total}")

    def test_o10_flexion_feedback_is_inverted_from_command_counts(self):
        msg = types.SimpleNamespace(
            name=["left_index_bent_1", "right_index_bent_1",
                  "left_thumb_bent_2", "right_thumb_bent_2"],
            position=[4096, 4096, 4096, 4010], velocity=[4.0, 0.0, 0.0, 0.0],
            effort=[0.0] * 4,
            frame_id="O10Hand")
        self._callback("/motion/control/hand_joint_state")(msg)
        payload = json.loads(self.nodes._joint_skeleton_pub.published[-1].data)
        by_name = {joint["name"]: joint for joint in payload["joints"]}
        self.assertAlmostEqual(by_name["L_index_pip_joint"]["q"], 0.0)
        self.assertAlmostEqual(by_name["R_index_pip_joint"]["q"], 0.0)
        self.assertAlmostEqual(by_name["L_thumb_mcp_joint"]["q"], 0.0)
        self.assertAlmostEqual(by_name["R_thumb_mcp_joint"]["q"], 0.0, delta=0.03)
        self.assertAlmostEqual(by_name["L_index_pip_joint"]["dq"],
                               -4.0 * 1.4835298641951802 / 4096)

    def test_skeleton_maps_right_o10_channels_with_official_signs(self):
        msg = types.SimpleNamespace(
            name=[f"right_hand_joint_{index}" for index in range(10)],
            position=[0, 0, 0, 0, 0, 0, 0, 0, 0, 0],
            velocity=[0.0] * 10, effort=[0.0] * 10, frame_id="O10Hand")
        self._callback("/motion/control/hand_joint_state")(msg)
        payload = json.loads(self.nodes._joint_skeleton_pub.published[-1].data)
        by_name = {joint["name"]: joint["q"] for joint in payload["joints"]}
        self.assertAlmostEqual(by_name["R_thumb_roll_joint"],
                               device.HAND_JOINT_LIMITS["R_thumb_roll_joint"][0])
        self.assertAlmostEqual(by_name["R_thumb_mcp_joint"],
                               device.HAND_JOINT_LIMITS["R_thumb_mcp_joint"][1])
        self.assertAlmostEqual(by_name["R_ring_abad_joint"], 0.0)

    def test_skeleton_splits_combined_generic_o10_channels_by_side(self):
        msg = types.SimpleNamespace(
            name=[f"hand_joint_{index}" for index in range(20)],
            position=list(range(20)), velocity=[0.0] * 20,
            effort=[0.0] * 20, frame_id="O10Hand")
        self._callback("/motion/control/hand_joint_state")(msg)
        payload = json.loads(self.nodes._joint_skeleton_pub.published[-1].data)
        by_name = {joint["name"]: joint["q"] for joint in payload["joints"]}
        left_low, left_high = device.HAND_JOINT_LIMITS["L_thumb_roll_joint"]
        right_low, right_high = device.HAND_JOINT_LIMITS["R_thumb_roll_joint"]
        self.assertAlmostEqual(by_name["L_thumb_roll_joint"], left_low)
        self.assertAlmostEqual(by_name["R_thumb_roll_joint"],
                               right_low + (right_high - right_low) * 10 / 4096)

    def test_skeleton_maps_descriptive_firmware_hand_names(self):
        msg = types.SimpleNamespace(
            name=["left_index_bent_1", "left_thumb_roration_0"],
            position=[2048, 4096], velocity=[0.0, 0.0],
            effort=[0.0, 0.0], frame_id="O10Hand")
        self._callback("/motion/control/hand_joint_state")(msg)
        payload = json.loads(self.nodes._joint_skeleton_pub.published[-1].data)
        by_name = {joint["name"]: joint["q"] for joint in payload["joints"]}
        self.assertAlmostEqual(by_name["L_index_pip_joint"],
                               device.HAND_JOINT_LIMITS["L_index_pip_joint"][1] / 2)
        self.assertAlmostEqual(by_name["L_thumb_roll_joint"],
                               device.HAND_JOINT_LIMITS["L_thumb_roll_joint"][1])

    def test_skeleton_inverts_thumb_root_opening_feedback(self):
        for side in ("L", "R"):
            joint = f"{side}_thumb_abad_joint"
            firmware_name = f"{'left' if side == 'L' else 'right'}_thumb_wiggles_1"
            low, high = device.HAND_JOINT_LIMITS[joint]
            for count, expected in ((0, high), (device.HAND_STATE_COUNT_MAX, low)):
                msg = types.SimpleNamespace(
                    name=[firmware_name], position=[count], velocity=[0.0],
                    effort=[0.0], frame_id="O10Hand")
                self._callback("/motion/control/hand_joint_state")(msg)
                payload = json.loads(self.nodes._joint_skeleton_pub.published[-1].data)
                by_name = {item["name"]: item["q"] for item in payload["joints"]}
                self.assertAlmostEqual(by_name[joint], expected)

    def test_wrist_camera_cards_are_not_exposed_without_source_frames(self):
        config = json.loads(json.dumps(BASE_CONFIG))
        config["plugins"] = FULL_PLUGINS
        plugins, _ = build_bundle_plugins(config)
        self.assertNotIn("camera_wrist_left", plugins)
        self.assertNotIn("camera_wrist_right", plugins)
        self.assertNotIn("wrist_left_d405_rgb", device.CAMERA_TOPICS)
        self.assertNotIn("wrist_right_d405_rgb", device.CAMERA_TOPICS)

    def test_audio_normalization_reads_audio_capture_info_metadata(self):
        msg = types.SimpleNamespace(info=types.SimpleNamespace(
            sample_rate=16000, channels=2, sample_format="S16LE", coding_format="PCM"))
        payload = struct.pack("<4h", 1000, -1000, 2000, 0)
        self.assertEqual(device.A3Nodes._normalize_audio_payload(msg, payload),
                         struct.pack("<2h", 0, 1000))
        msg.info.coding_format = "AAC"
        self.assertEqual(device.A3Nodes._normalize_audio_payload(msg, payload), b"")

    def test_audio_normalization_accepts_sdk_pcm_aliases(self):
        msg = types.SimpleNamespace(info=types.SimpleNamespace(
            sample_rate=16000, channels=1, sample_format="S16_LE",
            coding_format="PCM_S16_LE"))
        payload = struct.pack("<512h", *([7] * 512))
        self.assertEqual(device.A3Nodes._normalize_audio_payload(msg, payload), payload)

    def test_speaker_fills_the_nested_audio_playback_message(self):
        """AudioPlayback.data is an AudioData message, and info describes the PCM."""
        class AudioData:
            def __init__(self):
                self.data = []

        class AudioInfo:
            channels = sample_rate = 0
            sample_format = coding_format = ""

        class AudioPlayback:
            def __init__(self):
                self.stamps = None
                self.info = AudioInfo()
                self._data = AudioData()
                self.pkg_name = self.token_id = ""

            @property
            def data(self):
                return self._data

            @data.setter
            def data(self, value):  # what the generated message refuses
                if not isinstance(value, AudioData):
                    raise TypeError("The 'data' field must be a sub message of type 'AudioData'")
                self._data = value

        published, subscribed = [], {}
        nodes = device.A3Nodes.__new__(device.A3Nodes)
        nodes._AudioChunk, nodes._AudioPlayback = object, AudioPlayback
        nodes.speaker_subscription = None
        nodes.speaker_pub = types.SimpleNamespace(publish=published.append)
        nodes.core = types.SimpleNamespace(
            create_subscription=lambda t, topic, cb, depth: subscribed.setdefault("cb", cb))
        nodes.speaker_start("/perception/tts")
        pcm = struct.pack("<3h", 1, -2, 3)
        subscribed["cb"](types.SimpleNamespace(data=list(pcm), format="audio/pcm-16k",
                                               header=types.SimpleNamespace(stamp="t0")))
        out = published[0]
        self.assertEqual(bytes(out.data.data), pcm)
        self.assertEqual((out.info.channels, out.info.sample_rate, out.info.sample_format,
                          out.info.coding_format), (1, 16000, "S16LE", "pcm"))
        self.assertEqual(out.stamps, "t0")

    def test_imu_info_lists_both_topic_out_streams(self):
        # 6th PR review: Agent Core treats info() as authoritative for topic
        # inference — the imu card must advertise both mirrored streams.
        imu = find_plugin(self.plugins, "imu")
        result = imu.dispatch("info", {})
        topics = {(entry["topic"], entry["format"]) for entry in result["topic_out"]}
        self.assertEqual(topics, {
            ("/test_ns/state/imu", "data/json"),
        })
        self.assertEqual(set(result["streams"]), {"imu_pelvis", "imu_torso"})

    def test_lidar_info_lists_topic_out(self):
        lidar = find_plugin(self.plugins, "lidar_cloud")
        result = lidar.dispatch("info", {})
        stream = self.nodes.streams["lidar_cloud"]
        self.assertEqual(result["topic_out"],
                         [{"topic": stream["topic"], "format": stream["format"]}])

    def test_battery_and_estop_info_report_unavailable_without_wheel(self):
        # 6th PR review: in degraded mode (no a3_aimdk wheel) the battery/estop
        # cards must say "unavailable" instead of a perpetually-running
        # placeholder that Agent Core would treat as a live stream.
        with patch.dict(sys.modules, {"aimdk.protocol.hal.bms": None}):
            plugins, _ = build_bundle_plugins(self.config)
        for name in ("battery", "estop"):
            plugin = find_plugin(plugins, name)
            for action in ("query", "info"):
                result = plugin.dispatch(action, {})
                self.assertEqual(result["state"], "unavailable",
                                 f"{name}.{action} must be explicit in degraded mode")
                self.assertIn("a3_aimdk", result["reason"])

    def test_hal_mic_switch_routes_each_frame_once_without_reference_audio(self):
        audio_msgs = types.SimpleNamespace(AudioCapture=FakeMsg, AudioPlayback=FakeMsg,
                                          AudioChunk=FakeMsg)
        with patch.dict(sys.modules, {"audio_msgs.msg": audio_msgs}):
            plugins, _ = build_bundle_plugins(self.config)
        nodes = find_plugin(plugins, "mic").nodes
        subscriptions = (nodes.media_robot or nodes.robot).subscriptions
        capture, = [cb for topic, cb in subscriptions if topic == "/audiohal/audio/capture"]
        self.assertNotIn("/agent/audio/data/external", dict(subscriptions))
        with patch.object(nodes, "_queue_audio_payload") as enqueue:
            for key, channels, refs in (("mic", 8, 2), ("ext_mic", 1, 1), ("ext_mic", 0, 1), ("mic", 8, 2)):
                samples = [700] * (channels or 1) + [-32000] * refs
                payload = struct.pack(f"<{len(samples)}h", *samples) * 128
                msg = types.SimpleNamespace(
                    mic_channels=channels, ref_channels=refs,
                    info=types.SimpleNamespace(channels=len(samples), sample_rate=16000),
                    data=types.SimpleNamespace(data=payload))
                capture(msg)
                self.assertEqual(nodes._audio_publishers[key].topic_name, f"/test_ns/{key}/audio")
                enqueue.assert_called_once_with(nodes._audio_publishers[key], key,
                                                struct.pack("<h", 700) * 128, None)
                enqueue.reset_mock()

    def test_mic_cards_remain_visible_without_audio_msgs(self):
        config = json.loads(json.dumps(BASE_CONFIG))
        config["plugins"] = FULL_PLUGINS
        with missing_ros_module("audio_msgs.msg"):
            plugins, _ = build_bundle_plugins(config)
        for name in ("mic", "ext_mic"):
            plugin = find_plugin(plugins, name)
            definition = plugin.get_tool()
            self.assertEqual(definition["type"], "sensor")
            self.assertEqual(definition["topic_out"], [{
                "topic": f"/test_ns/{name}/audio", "format": "audio/pcm-16k",
            }])
            result = plugin.dispatch("info", {})
            self.assertEqual(result["state"], "unavailable")


class SpatialMapTests(unittest.TestCase):
    """spatial_map sensor card: occupancy grid → canonical sensor/mapping binary."""

    def setUp(self):
        self.config = json.loads(json.dumps(BASE_CONFIG))
        self.config["plugins"] = FULL_PLUGINS
        self.plugins, self.transport = build_bundle_plugins(self.config)
        self.nodes = next(iter(self.plugins.values())).nodes
        self.plugin = find_plugin(self.plugins, "spatial_map")

        folder = tempfile.TemporaryDirectory()
        self.addCleanup(folder.cleanup)
        find_plugin(self.plugins, "controlled_spatial").waypoint_db = Path(folder.name) / "waypoints.sqlite3"

    def test_tool_declares_mapping_topic(self):
        definition = self.plugin.get_tool()
        self.assertEqual(definition["name"], "spatial_map")
        properties = definition["inputSchema"]["properties"]
        self.assertEqual(set(properties), {"action", "enabled"})
        self.assertEqual(properties["action"]["enum"],
                         ["refresh", "clear_trajectory", "set_3d_recording", "clear_3d_cloud"])
        self.assertEqual(definition["type"], "actuator")
        self.assertEqual(definition["topic_out"],
                         [{"topic": "/test_ns/spatial_map", "format": "sensor/mapping"}])

    def test_info_lists_topic_out(self):
        # 7th PR review: Agent Core derives subscribable topics from the info
        # response too — it must mirror the static topic_out declaration.
        result = self.plugin.dispatch("info", {})
        self.assertEqual(result["state"], "idle")
        self.assertEqual(result["topic_out"],
                         [{"topic": "/test_ns/spatial_map", "format": "sensor/mapping"}])
        self.assertEqual(result["topic"], "/test_ns/spatial_map")

    def test_publish_map_binary_format(self):
        response = {"data": {
            "resolution": 0.05, "origin": {"x": 100, "y": 200},
            "occupancy_grid": [[127, 0, 1], [0, 127, 0]],
        }}
        published = self.plugin.publish_map(response)
        self.assertTrue(published)
        pub = self.nodes.core.publishers["/test_ns/spatial_map"]
        (msg,) = pub.published
        buf = bytes(msg.data)
        self.assertIsInstance(msg.data, array.array)

        # header: robot x/y/yaw, kind=7 (mapping), point count
        x, y, yaw, kind, point_count = struct.unpack_from("<fffBI", buf, 0)
        self.assertEqual((x, y, yaw), (0.0, 0.0, 0.0))
        self.assertEqual(kind, 7)
        # floor cells (127) at (0,0)/(1,1) + feature cell (1) at (0,2)
        self.assertEqual(point_count, 3)

        # first point: floor layer at row 0, col 0 → origin + 0.5*res
        # (header is 17 bytes: 3 floats + 1 byte kind + uint32 count — no packing)
        header_size = struct.calcsize("<fffBI")
        px, py, pz = struct.unpack_from("<fff", buf, header_size)
        self.assertAlmostEqual(px, 100 + 0.5 * 0.05, places=4)
        # grid row 0 is the highest y: world_y = origin_y - 0.5*res
        self.assertAlmostEqual(py, 200 - 0.5 * 0.05, places=4)
        self.assertAlmostEqual(pz, -0.03, places=5)

        # trailing meta JSON (version 3, no robot pose available)
        meta_offset = header_size + point_count * 12
        (meta_len,) = struct.unpack_from("<I", buf, meta_offset)
        meta = json.loads(buf[meta_offset + 4:meta_offset + 4 + meta_len])
        self.assertEqual(meta["version"], 3)
        self.assertFalse(meta["robot"]["pose_available"])
        self.assertEqual(meta["floor_points"], 2)
        self.assertEqual(meta["feature_points"], 1)
        self.assertEqual(meta["grid_points"], 3)
        self.assertAlmostEqual(meta["resolution"], 0.05, places=6)

    def test_refresh_polls_rpc_and_publishes(self):
        self.transport.responses["MappingService/Get2DWholeMap"] = {"data": {
            "resolution": 0.05, "origin": [0, 0], "occupancy_grid": [[0, 100]]}}
        self.transport.responses["MappingService/GetCurrentWorkingMap"] = {"data": {"map_id": 2}}
        # Older canvases may still send selectors. Always refresh the current map.
        result = self.plugin.dispatch("refresh", {"map_id": 99, "map_name": "旧地图"})
        self.assertTrue(result["published"])
        (url, body), = self.transport.calls_to("MappingService", "Get2DWholeMap")
        self.assertIn("10.42.10.11:50807", url)
        self.assertEqual(body["map_id"], 2)
        pub = self.nodes.core.publishers["/test_ns/spatial_map"]
        self.assertEqual(len(pub.published), 1)

    def _decoded_frames(self):
        frames = []
        for msg in self.nodes.core.publishers["/test_ns/spatial_map"].published:
            buf = bytes(msg.data)
            *_, count = struct.unpack_from("<fffBI", buf)
            offset = struct.calcsize("<fffBI")
            xyz = list(struct.iter_unpack("<fff", buf[offset:offset + count * 12]))
            frames.append((xyz, json.loads(buf[offset + count * 12 + 4:])))
        return frames

    @staticmethod
    def _png(size, pixels):
        from PIL import Image

        image = Image.frombytes("L", size, bytes(pixels))
        png = BytesIO()
        image.save(png, format="PNG")
        return base64.b64encode(png.getvalue()).decode()

    def test_transparent_sdk_png_preserves_nonrectangular_map_shape(self):
        import numpy as np
        from PIL import Image

        pixels = [(127, 127, 127, 255), (127, 127, 127, 0), (255, 255, 255, 0),
                  (127, 127, 127, 255), (255, 255, 255, 255), (127, 127, 127, 0)]
        image = Image.new("RGBA", (3, 2))
        image.putdata(pixels)
        png = BytesIO()
        image.save(png, format="PNG")
        encoded = base64.b64encode(png.getvalue()).decode()
        info = {"width": 3, "height": 2, "resolution": 1}
        saved = {**info, "map_data": encoded}
        live = self.plugin._decode_live_map({"map_info": info, "map_data": encoded})
        for data in (saved, live):
            floor, walls, _ = self.plugin._grid_layers(data, np)
            np.testing.assert_array_equal(floor[:, :2], [[0.5, -0.5], [0.5, -1.5]])
            np.testing.assert_array_equal(walls[:, :2], [[1.5, -1.5]])

    def test_saved_rgb_map_does_not_render_white_padding_as_walls(self):
        import numpy as np
        from PIL import Image

        pixels = [[255, 255, 255, 255],
                  [255, 229, 255, 255],
                  [255, 229, 166, 255],
                  [255, 255, 255, 255]]
        image = Image.fromarray(np.asarray(pixels, dtype=np.uint8)).convert("RGB")
        png = BytesIO()
        image.save(png, format="PNG")
        saved = {"map_data": base64.b64encode(png.getvalue()).decode(),
                 "width": 4, "height": 4, "resolution": 1}
        floor, walls, _ = self.plugin._grid_layers(saved, np)
        np.testing.assert_array_equal(floor[:, :2], [[1.5, -1.5], [1.5, -2.5]])
        np.testing.assert_array_equal(walls[:, :2], [[2.5, -2.5]])

        # White can encode a real wall in the canonical live-map palette.
        live_png = self._png((3, 1), [0, 127, 255])
        live = self.plugin._decode_live_map({
            "map_info": {"width": 3, "height": 1, "resolution": 1}, "map_data": live_png,
        })
        _, live_walls, _ = self.plugin._grid_layers(live, np)
        np.testing.assert_array_equal(live_walls[:, :2], [[2.5, -0.5]])

    def test_thin_wall_survives_point_budget(self):
        import numpy as np
        grid = np.full((3, 50), 127, np.uint8)
        grid[1, :] = 255
        with patch.object(device, "MAP_FEATURE_POINTS", 10):
            _, walls, _ = self.plugin._grid_layers({"grid": grid}, np)
        self.assertEqual(len(walls), 10)
        self.assertTrue((walls[:, 2] == 0.25).all())

    def test_current_map_cloud_record_reopen_switch_and_clear(self):
        current = "MappingService/GetCurrentWorkingMap"
        self.transport.responses[current] = {"data": {"map_id": 12}}
        self.transport.responses["MappingService/Get2DWholeMap"] = {"data": {"grid": [[127]]}}
        with tempfile.TemporaryDirectory() as folder, patch.object(self.plugin, "start"), \
                patch.object(self.plugin.controlled_spatial, "_localized_pose", side_effect=ValueError("no pose")):
            self.plugin.cloud_dir = Path(folder)
            self.plugin.dispatch("set_3d_recording", {"enabled": True})
            with self.assertRaisesRegex(ValueError, "关闭录制"):
                self.plugin.dispatch("clear_3d_cloud", {})
            for sensor, z in [("lidar", 0.8), ("depth", 1.5)]:
                self.nodes._accept_map_cloud(sensor, struct.pack("<dffffff", time.time(), 1, 2, z, 1, 2, z))
            self.plugin.dispatch("refresh", {})
            xyz, meta = self._decoded_frames()[-1]
            self.assertTrue(meta["head_recording_enabled"])
            self.assertEqual(meta["cloud_sources"], ["depth", "lidar"])
            self.assertEqual(meta["head_cloud_points"], 2)
            self.assertTrue(any(abs(z - 1.5) < 1e-5 for _, _, z in xyz))
            self.plugin.dispatch("set_3d_recording", {"enabled": False})
            self.transport.responses[current] = {"data": {"map_id": 13}}
            self.plugin.dispatch("refresh", {})
            self.assertEqual(self._decoded_frames()[-1][1]["head_cloud_points"], 0)
            self.plugin.dispatch("clear_3d_cloud", {})
            self.assertTrue((Path(folder) / "12.sqlite3").exists())
            self.transport.responses[current] = {"data": {"map_id": 12}}
            reopened = device.SpatialMapPlugin(self.nodes, "test_ns", self.plugin.controlled_spatial)
            reopened.cloud_dir = Path(folder)
            reopened.dispatch("refresh", {})
            self.assertEqual(reopened.dispatch("info", {})["head_cloud_points"], 2)
            reopened.dispatch("clear_3d_cloud", {})
            self.assertEqual(reopened.dispatch("info", {})["head_cloud_points"], 0)
            self.assertFalse((Path(folder) / "12.sqlite3").exists())

    def test_record_requires_current_map_and_never_accepts_a_map_selector(self):
        with self.assertRaisesRegex(ValueError, "load_map"):
            self.plugin.dispatch("set_3d_recording", {"enabled": True})
        for action in ("set_3d_recording", "clear_3d_cloud"):
            with self.assertRaisesRegex(ValueError, "仅使用当前"):
                self.plugin.dispatch(action, {"map_name": "other", "enabled": True})

    def test_tagged_scan_without_repeated_png_keeps_wall_and_unknown_hits(self):
        self.transport.responses["MappingService/GetCurrentWorkingMap"] = {"data": {"map_id": 12}}
        self.transport.responses["MappingService/Get2DWholeMap"] = {"data": {"grid": [[127, 255, 0]]}}
        self.transport.responses["MappingService/GetRealtimeMapData"] = {"data": {
            "map_id": 12, "map_info": {"width": 3, "height": 1, "resolution": 20},
            "lidar_points": [{"u": 1}, {"u": 2}],
        }}
        with patch.object(self.plugin.controlled_spatial, "_localized_pose", side_effect=ValueError("no pose")):
            self.plugin.dispatch("refresh", {})
        xyz, meta = self._decoded_frames()[-1]
        self.assertEqual(meta["occupied_grid_points"], 1)
        self.assertEqual(meta["lidar_hit_points"], 2)
        self.assertEqual(sum(abs(z - 0.3) < 1e-5 for _, _, z in xyz), 2)

    def test_live_refresh_updates_pose_and_replaces_transient_hits(self):
        self.transport.responses["MappingService/GetCurrentWorkingMap"] = {"data": {"map_id": "12"}}
        self.transport.responses["LocalizationService/GetTopoMsgs"] = {"data": {"points": [
            {"point_id": "4", "name": "入口", "pose": {"position": {"x": 0, "y": 0}, "angle": 0}},
        ]}}
        self.transport.responses["MappingService/Get2DWholeMap"] = {"data": {
            "occupancy_grid": [[127, 0, 255], [127, 127, 0]], "resolution": 0.05,
            "origin": [-0.05, 0.05],
        }}
        live = {
            "map_info": {"width": 3, "height": 2, "resolution": 20,
                         "origin": {"position": {"u": 1, "v": 1}}},
            "map_data": self._png((3, 2), [127, 0, 255, 127, 127, 0]),
            "cur_pos": {"position": {"u": 2, "v": 1}, "angle": 0.5},
            "lidar_points": [{"u": 0, "v": 1}, {"u": 0, "v": 1}, {"u": 2}, {"u": 4}],
        }
        self.transport.responses["MappingService/GetRealtimeMapData"] = {"data": live}
        self.assertEqual(self.plugin.dispatch("refresh", {})["source"], "saved")
        live["cur_pos"]["position"] = {"u": 1}
        live["lidar_points"] = []
        self.assertEqual(self.plugin.dispatch("refresh", {})["source"], "saved")
        [(points, first), (next_points, second)] = self._decoded_frames()
        self.assertEqual(first["grid_points"], 4)
        self.assertEqual(first["dynamic_obstacle_points"], 2)
        self.assertEqual(second["dynamic_obstacle_points"], 0)
        self.assertEqual(len(points) - first["trajectory_points"],
                         len(next_points) - second["trajectory_points"] + 2)
        self.assertEqual(first["tags"], second["tags"])
        self.assertEqual(first["tags"][0]["name"], "入口")
        self.assertEqual(first["robot"], {"x": 0.05, "y": 0.0, "yaw": -0.5, "pose_available": True})
        self.assertEqual(second["robot"]["y"], 0.05)
        self.assertEqual(self.plugin.dispatch("info", {})["source"], "saved")
        self.assertEqual(len(self.transport.calls_to("MappingService", "Get2DWholeMap")), 2)
        buf = bytes(self.nodes.core.publishers["/test_ns/spatial_map"].published[0].data)
        wire_x, _, wire_angle = struct.unpack_from("<fff", buf)
        self.assertAlmostEqual(wire_x, 0.05)
        self.assertAlmostEqual(wire_angle, 0.5)

    def test_working_map_tracks_localization_on_static_grid(self):
        self.transport.responses["MappingService/GetCurrentWorkingMap"] = {"data": {"map_id": "12"}}
        self.transport.responses["MappingService/Get2DWholeMap"] = {"data": {"grid": [[127]]}}
        poses = [{"position": {"x": x, "y": 2}, "angle": 0.5} for x in (1, 3)]
        with patch.object(self.nodes, "wait_for_localization", side_effect=poses) as read_pose:
            self.plugin.dispatch("refresh", {})
            self.plugin.dispatch("refresh", {})
            self.assertEqual(read_pose.call_count, 2)
        first, second = self._decoded_frames()
        self.assertEqual(first[0][:first[1]["grid_points"]], second[0][:second[1]["grid_points"]])
        self.assertEqual([f[1]["robot"]["x"] for f in (first, second)], [1, 3])
        self.assertEqual(second[1]["pose_source"], "localization")
        publisher = self.nodes.core.publishers["/test_ns/spatial_map"]
        self.assertEqual([struct.unpack_from("<fff", bytes(m.data)) for m in publisher.published[:2]],
                         [(1, 2, -0.5), (3, 2, -0.5)])

    def test_trajectory_visible_in_cloud_and_scoped_to_working_map(self):
        current = "MappingService/GetCurrentWorkingMap"
        self.transport.responses[current] = {"data": {"map_id": 12}}
        self.transport.responses["MappingService/Get2DWholeMap"] = {"data": {"grid": [[127]]}}
        pose = {"position": {"x": 1., "y": 2.}, "angle": 0}
        with patch.object(self.nodes, "wait_for_localization", return_value=pose):
            self.plugin.dispatch("refresh", {})
            pose["position"]["x"] = 1.01
            self.plugin.dispatch("refresh", {})
            pose["position"]["x"] = 1.5
            self.plugin.dispatch("refresh", {})
            self.plugin.dispatch("clear_trajectory", {})
            self.plugin.dispatch("refresh", {})
            self.transport.responses[current] = {"data": {"map_id": 13}}
            pose["position"]["x"] = 8.
            self.plugin.dispatch("refresh", {})
        frames = self._decoded_frames()
        self.assertEqual([meta["trajectory_points"] for _, meta in frames], [1, 1, 2, 0, 1, 1])
        trails = [[(x, y) for x, y, z in points if abs(z - 0.16) < 1e-5] for points, _ in frames]
        self.assertEqual(trails[2], [(1., 2.), (1.5, 2.)])
        self.assertEqual(trails[3], [])
        self.assertEqual(trails[-1], [(8., 2.)])

    def test_live_trajectory_is_bounded_and_resets_between_mapping_sessions(self):
        live = {"map_info": {"width": 1, "height": 1, "resolution": 20},
                "map_data": self._png((1, 1), [127]), "cur_pos": {"position": {}}}
        self.transport.responses["MappingService/GetRealtimeMapData"] = {"data": live}
        spatial = self.plugin.controlled_spatial
        with patch.object(device, "MAP_TRAJECTORY_POINTS", 2):
            spatial.dispatch("start_mapping", {"map_name": "新地图"})
            for u in range(3):
                live["cur_pos"]["position"]["u"] = u
                self.plugin.dispatch("refresh", {})
            spatial.dispatch("stop_mapping", {})
            spatial.dispatch("start_mapping", {"map_name": "新地图2"})
            self.plugin.dispatch("refresh", {})
        frames = self._decoded_frames()
        self.assertEqual([meta["trajectory_points"] for _, meta in frames], [1, 2, 2, 1])
        self.assertEqual([round(x, 2) for x, y, z in frames[2][0] if z > 0], [0.05, 0.1])

    def test_working_map_decodes_sdk_png_using_pixel_origin(self):
        self.transport.responses["MappingService/GetCurrentWorkingMap"] = {"data": {"map_id": 12}}
        self.transport.responses["MappingService/Get2DWholeMap"] = {"data": {
            "width": 2, "height": 1, "resolution": 20, "origin_x": 1, "origin_y": 1,
            "map_data": self._png((2, 1), [127, 255]),
        }}
        result = self.plugin.dispatch("refresh", {})
        self.assertEqual(result["source"], "saved")
        [(points, meta)] = self._decoded_frames()
        self.assertEqual(meta["grid_points"], 2)
        self.assertAlmostEqual(points[0][0], -0.025)
        self.assertAlmostEqual(points[0][1], 0.025)
        self.assertEqual(meta["resolution"], 0.05)

    def test_new_mapping_previews_live_frame_without_previous_map_tags(self):
        self.transport.responses["MappingService/GetCurrentWorkingMap"] = {"data": {"map_id": "12"}}
        self.transport.responses["MappingService/GetRealtimeMapData"] = {"data": {
            "map_info": {"width": 1, "height": 1, "resolution": 20},
            "map_data": self._png((1, 1), [127]),
        }}
        self.plugin.controlled_spatial.dispatch("start_mapping", {"map_name": "新地图"})
        result = self.plugin.dispatch("refresh", {})
        self.assertTrue(result["published"])
        self.assertIsNone(result["map_id"])
        [(_, meta)] = self._decoded_frames()
        self.assertEqual(meta["tags"], [])
        self.assertEqual(meta["grid_points"], 1)
        self.assertEqual(self.transport.calls_to("LocalizationService", "GetTopoMsgs"), [])

    def test_no_working_map_ignores_cached_live_data(self):
        self.transport.responses["MappingService/GetRealtimeMapData"] = {"data": {
            "map_info": {"width": 1, "height": 1, "resolution": 20},
            "map_data": self._png((1, 1), [127]),
        }}
        self.plugin.dispatch("refresh", {})
        [(points, meta)] = self._decoded_frames()
        self.assertEqual(points, [])
        self.assertIsNone(meta["active_map"])
        self.assertFalse(meta["robot"]["pose_available"])
        self.assertEqual(meta["source"], "empty")
        publisher = self.nodes.core.publishers["/test_ns/spatial_map"]
        self.assertTrue(publisher.published[-1].data[12] & 0x08)
        self.assertEqual(self.transport.calls_to("MappingService", "GetRealtimeMapData"), [])

    def test_mapping_actions_switch_active_stream_without_waiting_for_poll_interval(self):
        spatial = self.plugin.controlled_spatial
        current = "MappingService/GetCurrentWorkingMap"
        realtime = "MappingService/GetRealtimeMapData"
        self.transport.responses[current] = {"data": {"map_id": "12"}}
        self.transport.responses["MappingService/Get2DWholeMap"] = {"data": {"grid": [[127, 127]]}}
        self.plugin.dispatch("refresh", {})
        self.plugin.publish_interval = 60
        published, reading, release = threading.Event(), threading.Event(), threading.Event()
        publisher = self.nodes.core.publishers["/test_ns/spatial_map"]
        publish = publisher.publish

        def signal(msg):
            publish(msg)
            if self._decoded_frames()[-1][1]["source"] in ("saved", "live"):
                published.set()

        original = self.nodes.rpc.get_realtime_map
        def delayed_live():
            reading.set()
            release.wait(3)
            return original()

        with patch.object(publisher, "publish", side_effect=signal), \
                patch.object(self.nodes.rpc, "get_realtime_map", side_effect=delayed_live):
            self.plugin.start()
            try:
                spatial.dispatch("start_mapping", {"map_name": "新地图"})
                self.assertTrue(reading.wait(2))
                self.assertEqual(self._decoded_frames()[-1][1]["source"], "empty")
                self.transport.responses[realtime] = {"data": {
                    "map_info": {"width": 1, "height": 1, "resolution": 20},
                    "map_data": self._png((1, 1), [127]),
                }}
                release.set()
                self.assertTrue(published.wait(2))
                self.assertEqual(self._decoded_frames()[-1][1]["source"], "live")
                published.clear()
                self.transport.responses[current] = {"data": {"map_id": "13"}}
                spatial.dispatch("stop_mapping", {})
                self.assertTrue(published.wait(3))
                points, meta = self._decoded_frames()[-1]
                self.assertEqual((meta["source"], meta["active_map"], len(points)), ("saved", 13, 2))
            finally:
                release.set()
                self.plugin.stop()

    def test_old_working_grid_finishing_after_mapping_starts_is_discarded(self):
        self.transport.responses["MappingService/GetCurrentWorkingMap"] = {"data": {"map_id": "12"}}
        started, release = threading.Event(), threading.Event()
        results = []
        def delayed_grid(_map_id):
            started.set()
            release.wait(3)
            return {"data": {"grid": [[127]]}}

        with patch.object(self.nodes.rpc, "get_2d_whole_map", side_effect=delayed_grid):
            worker = threading.Thread(target=lambda: results.append(
                self.plugin.dispatch("refresh", {})))
            worker.start()
            try:
                self.assertTrue(started.wait(2))
                self.plugin.controlled_spatial.dispatch("start_mapping", {"map_name": "新地图"})
                self.plugin.dispatch("refresh", {})
            finally:
                release.set()
                worker.join(3)
        self.assertFalse(results[0]["published"])
        self.assertEqual([meta["source"] for _, meta in self._decoded_frames()], ["empty"])

    def test_background_polling_publishes_live_frames(self):
        self.plugin.controlled_spatial.dispatch("start_mapping", {"map_name": "新地图"})
        self.transport.responses["MappingService/GetRealtimeMapData"] = {"data": {
            "map_info": {"width": 1, "height": 1, "resolution": 20},
            "map_data": self._png((1, 1), [127]),
        }}
        published = threading.Event()
        publisher = self.nodes.core.publishers["/test_ns/spatial_map"]
        original_publish = publisher.publish

        def signal_after_publish(msg):
            original_publish(msg)
            published.set()

        with patch.object(publisher, "publish", side_effect=signal_after_publish):
            self.plugin.dispatch("start", {})
            try:
                self.assertTrue(published.wait(2))
            finally:
                self.plugin.dispatch("stop", {})
        self.assertEqual(self._decoded_frames()[0][1]["source"], "live")

    def test_refresh_renders_working_map_native_waypoints(self):
        self.transport.responses["MappingService/GetCurrentWorkingMap"] = {"data": {"map_id": 12}}
        saved = {"data": {"map_lists": [{"map_id": "12", "map_name": "展厅"}]}}
        self.transport.responses["MappingService/GetStoredMapNames"] = saved
        self.transport.responses["MappingService/Get2DWholeMap"] = {
            "data": {"occupancy_grid": [[127]]},
        }
        self.transport.responses["LocalizationService/GetTopoMsgs"] = {"data": {"points": [
            {"point_id": "4", "name": "入口", "pose": {"position": {"x": 1, "y": 2}, "angle": 0}},
            {"point_id": "5", "name": "无坐标"},
        ]}}
        bundle = DriverBundle(self.plugins)
        expected = {"map_names": ["展厅"], "data": saved["data"]}
        self.assertEqual(bundle.dispatch("controlled_spatial", {"action": "list_maps"}), expected)
        result = bundle.dispatch("spatial_map", {"action": "refresh"})
        self.assertTrue(result["published"])
        self.assertEqual(self.plugin.dispatch("info", {})["map_id"], 12)
        [(points, meta)] = self._decoded_frames()
        self.assertEqual(meta["active_map"], 12)
        self.assertEqual(meta["grid_points"], 1)
        self.assertEqual(meta["tags"], [{"name": "入口", "point_id": 4, "x": 1, "y": 2, "yaw": 0}])
        self.assertTrue(any(abs(x - 1.35) < 1e-5 and y == 2 for x, y, _ in points))
        self.assertEqual([body["map_id"] for _, body in
                          self.transport.calls_to("LocalizationService", "GetTopoMsgs")], [12])
        self.assertEqual(self.transport.calls_to("MappingService", "SetCurrentWorkingMap"), [])
        self.assertFalse(meta["robot"]["pose_available"])

    def test_refresh_uses_recorded_waypoints_from_current_working_map(self):
        spatial = find_plugin(self.plugins, "controlled_spatial")
        self.assertIs(self.plugin.controlled_spatial, spatial)
        self.transport.responses["LocalizationService/GetTopoMsgs"] = {"data": {"points": []}}
        pose = {"position": {"x": 1, "y": 2}, "angle": 0}
        with tempfile.TemporaryDirectory() as directory:
            spatial.waypoint_db = Path(directory) / "waypoints.sqlite3"
            with patch.object(spatial, "_localized_pose", return_value=pose):
                recorded = spatial._write_waypoint("tag_place", "录制点位", 12)
            for map_id in (12, 21):
                self.transport.responses["MappingService/GetCurrentWorkingMap"] = {"data": {"map_id": map_id}}
                self.assertTrue(self.plugin.dispatch("refresh", {})["published"])
        [selected, other] = [meta for _, meta in self._decoded_frames()]
        self.assertEqual(selected["tags"], [{"name": "录制点位", "point_id": None,
                                             "waypoint_id": recorded["waypoint_id"],
                                             "x": 1, "y": 2, "yaw": 0}])
        self.assertEqual(other["tags"], [])

    def test_refresh_follows_working_map_and_waypoint_failure_preserves_grid(self):
        current = "MappingService/GetCurrentWorkingMap"
        self.transport.responses[current] = {"data": {"map_id": "20"}}
        self.transport.responses["MappingService/Get2DWholeMap"] = {"data": {"occupancy_grid": [[127]]}}
        self.transport.responses["LocalizationService/GetTopoMsgs"] = {"header": {"code": "1"}}
        result = self.plugin.dispatch("refresh", {})
        self.assertTrue(result["published"])
        self.assertIn("读取地图点位失败", result["warning"])
        self.transport.responses[current] = {"data": {"map_id": "21"}}
        self.assertEqual(self.plugin.dispatch("refresh", {})["map_id"], 21)
        self.assertEqual(self.plugin.dispatch("info", {})["map_id"], 21)
        self.assertEqual([(meta["active_map"], meta["grid_points"], meta["tags"])
                          for _, meta in self._decoded_frames()], [(20, 1, []), (21, 1, [])])

    def test_late_refresh_cannot_overwrite_new_working_map(self):
        current = "MappingService/GetCurrentWorkingMap"
        self.transport.responses[current] = {"data": {"map_id": 11}}
        started, release = threading.Event(), threading.Event()
        original = self.nodes.rpc.get_2d_whole_map

        def delayed_map(map_id):
            if map_id == 11:
                started.set()
                if not release.wait(2):
                    raise TimeoutError("test did not release the old request")
            return original(map_id)

        old_results = []
        with patch.object(self.nodes.rpc, "get_2d_whole_map", side_effect=delayed_map):
            worker = threading.Thread(target=lambda: old_results.append(
                self.plugin.dispatch("refresh", {})))
            worker.start()
            try:
                self.assertTrue(started.wait(2))
                self.transport.responses[current] = {"data": {"map_id": 12}}
                self.assertTrue(self.plugin.dispatch("refresh", {})["published"])
            finally:
                release.set()
                worker.join(3)
        self.assertFalse(old_results[0]["published"])
        self.assertEqual([meta["active_map"] for _, meta in self._decoded_frames()], [12])

    def test_empty_grid_publishes_empty_frame(self):
        published = self.plugin.publish_map({"data": {"resolution": 0.05}})
        self.assertTrue(published)
        pub = self.nodes.core.publishers["/test_ns/spatial_map"]
        (msg,) = pub.published
        buf = bytes(msg.data)
        *_, point_count = struct.unpack_from("<fffBI", buf, 0)
        self.assertEqual(point_count, 0)


class ExtCameraTests(unittest.TestCase):
    """ext_camera: one multi-instance card, one selected stream per instance."""

    def setUp(self):
        self._temp = tempfile.TemporaryDirectory()
        self.state_file = Path(self._temp.name) / "data" / "ext-camera.json"
        self.plugins, _ = self._build()
        self.card = self.plugins["ext_camera"]

    def tearDown(self):
        self._temp.cleanup()

    def _build(self, extra_cfg=None):
        config = json.loads(json.dumps(BASE_CONFIG))
        ext_cfg = {"enabled": True, "state_file": str(self.state_file)}
        if extra_cfg:
            ext_cfg.update(extra_cfg)
        config["plugins"] = dict(FULL_PLUGINS, ext_camera=ext_cfg)
        return build_bundle_plugins(config)

    def _configure(self, instance_id, stream, card=None):
        return (card or self.card).dispatch(
            "config", {"instance_id": instance_id, "stream": stream, "_tool_name": "ext_camera"})

    def test_tool_definition_bundle_routing_and_unconfigured_state(self):
        tool = self.card.get_tool()
        self.assertEqual((tool["name"], tool["multiInstance"], tool["type"]), ("ext_camera", True, "sensor"))
        stream = tool["configSchema"]["properties"]["stream"]
        self.assertEqual(stream["scope"], "instance")
        self.assertEqual([o["const"] for o in stream["oneOf"]], FULL_PLUGINS["camera"]["streams"])
        self.assertEqual(tool["configSchema"]["required"], ["stream"])

        info = self.card.dispatch("info", {"instance_id": "card-a"})
        self.assertEqual((info["state"], info["topic_out"][0]["topic"], len(info["available_streams"])), ("idle", "", 10))
        start_err = self.card.dispatch("start", {"instance_id": "card-a"})
        self.assertEqual(start_err["state"], "error")
        self.assertIn("选择相机流", start_err["error"])

        bundle = DriverBundle(self.plugins)
        result = bundle.dispatch("ext_camera", {"action": "config", "instance_id": "card-a", "stream": "head_rear_fisheye"})
        self.assertEqual(result["stream"], "head_rear_fisheye")

    def test_info_is_answerable_while_a_start_reconciles_subscriptions(self):
        # README § Plugin Concurrency: the card lock must not be held across
        # subscription create/destroy. A camera whose subscription is slow to
        # come up would otherwise make every other call on this card — `info`
        # here, but `stop` just the same — wait for it.
        self._configure("card-a", "head_rear_fisheye")
        inside, release = threading.Event(), threading.Event()
        reconcile = self.card.nodes.set_active_camera_streams

        def slow_reconcile(streams):
            inside.set()
            release.wait(5)
            reconcile(streams)

        self.card.nodes.set_active_camera_streams = slow_reconcile
        answered = []
        starter = threading.Thread(target=self.card.dispatch,
                                   args=("start", {"instance_id": "card-a"}))
        asker = threading.Thread(target=lambda: answered.append(
            self.card.dispatch("info", {"instance_id": "card-a"})))
        starter.start()
        try:
            self.assertTrue(inside.wait(5), "start never reached the reconciliation")
            asker.start()
            asker.join(2)
            # Read it here: releasing the reconciliation first would let the
            # blocked call finish and the measurement would always look good.
            blocked = asker.is_alive()
        finally:
            release.set()
            starter.join(5)
            asker.join(5)
        self.assertFalse(blocked, "info waited for the in-flight reconciliation")
        self.assertEqual(answered[0]["stream"], "head_rear_fisheye")
        # And the reconciliation it was waiting on still took effect.
        self.assertTrue(self.card.nodes.is_camera_stream_active("camera_head_rear_fisheye"))

    def test_configured_instance_reports_topic_format_output_params_and_camera_info(self):
        self._configure("card-a", "chest_front_d457_depth")
        started = self.card.dispatch("start", {"instance_id": "card-a"})
        self.assertEqual((started["state"], started["camera"], started["channel"], started["encoding"],
                          started["unit"], started["depth_scale_m"], started["jpeg_quality"], started["max_dimension"]),
                         ("running", "chest_front_d457", "depth", "16UC1", "mm", 0.001, None, None))
        stream = self.card.nodes.streams["camera_chest_front_d457_depth"]
        self.assertEqual(started["topic_out"][0]["topic"], stream["topic"])
        self.assertEqual(started["topic_out"][0]["format"], "image/depth-zlib")
        from common.camera_info import parse
        info = parse(started["camera_info"][0])
        self.assertEqual((info.topic, info.id, info.width, info.height),
                         (stream["topic"], "agibot/a3/chest_front_d457/depth", 640, 480))

        self._configure("card-b", "chest_front_d457_rgb")
        self.card.nodes.camera_frame_sizes["camera_chest_front_d457_rgb"] = (384, 240)
        rgb_info = self.card.dispatch("info", {"instance_id": "card-b"})["camera_info"][0]
        self.assertEqual((rgb_info["width"], rgb_info["height"], rgb_info["half_fov_rad"], rgb_info["source"]),
                         (384, 240, None, "unknown"))
        self.card.nodes.camera_source_sizes["camera_chest_front_d457_rgb"] = (1280, 800)
        rgb_info2 = self.card.dispatch("info", {"instance_id": "card-b"})["camera_info"][0]
        self.assertEqual((rgb_info2["width"], rgb_info2["height"], rgb_info2["source"]), (384, 240, "vendor-spec"))

    def test_stream_reservation_release_reconfigure_and_multi_instance(self):
        self._configure("card-a", "head_left_fisheye")
        self.card.dispatch("start", {"instance_id": "card-a"})
        with self.assertRaises(ValueError) as ctx:
            self._configure("card-b", "head_left_fisheye")
        self.assertIn("card-a", str(ctx.exception))
        self.assertIn("card-a", self.card.dispatch("info", {"instance_id": "card-b"})["error"])

        # Reconfiguring own running stream is not a conflict.
        self.assertEqual(self._configure("card-a", "head_left_fisheye")["state"], "running")
        self.assertEqual(self._configure("card-a", "head_rear_fisheye")["stream"], "head_rear_fisheye")

        # Stopped instance releases its stream; starting while another runs fails.
        self.card.dispatch("stop", {"instance_id": "card-a"})
        self._configure("card-b", "head_rear_fisheye")
        self.card.dispatch("start", {"instance_id": "card-a"})
        blocked = self.card.dispatch("start", {"instance_id": "card-b"})
        self.assertEqual(blocked["state"], "error")
        self.assertIn("card-a", blocked["error"])
        self.card.dispatch("stop", {"instance_id": "card-a"})
        self.assertEqual(self.card.dispatch("start", {"instance_id": "card-b"})["state"], "running")

        # Two instances on distinct streams run concurrently.
        self._configure("card-a", "chest_front_d457_rgb")
        a = self.card.dispatch("start", {"instance_id": "card-a"})
        b = self.card.dispatch("info", {"instance_id": "card-b"})
        self.assertNotEqual(a["topic_out"][0]["topic"], b["topic_out"][0]["topic"])
        aggregate = self.card.dispatch("info", {})
        self.assertEqual((len(aggregate["topic_out"]), aggregate["active_instances"]), (2, ["card-a", "card-b"]))

    def test_rejects_unknown_stream_and_missing_instance(self):
        for fn in (lambda: self._configure("card-a", "wrist_left_d405_rgb"),
                   lambda: self.card.dispatch("config", {"stream": "head_left_fisheye"}),
                   lambda: self._configure("../etc", "head_left_fisheye")):
            with self.assertRaises(ValueError):
                fn()
        self.assertEqual(self.card.dispatch("start", {})["state"], "error")
        self.assertIsNone(self.card.dispatch("unknown_action", {"instance_id": "card-a"}))

    def test_state_file_persistence_and_error_fallback(self):
        self._configure("card-a", "waist_front_d415_rgb")
        saved = json.loads(self.state_file.read_text(encoding="utf-8"))
        self.assertEqual(saved["instances"], {"card-a": {"stream": "waist_front_d415_rgb", "running": False}})
        restored = self._build()[0]["ext_camera"]
        info = restored.dispatch("info", {"instance_id": "card-a"})
        self.assertEqual((info["stream"], info["state"]), ("waist_front_d415_rgb", "idle"))

        self.state_file.write_text("{not json", encoding="utf-8")
        self.assertEqual(self._build()[0]["ext_camera"].dispatch("info", {"instance_id": "x"})["state"], "idle")

        unwritable = device.ExtCameraPlugin(self.card.nodes, state_file="/proc/forbidden/state.json")
        self._configure("card-a", "head_left_fisheye", card=unwritable)
        self.assertEqual(unwritable.dispatch("info", {"instance_id": "card-a"})["stream"], "head_left_fisheye")

    def test_driver_restart_resumes_running_instances_without_canvas_start(self):
        # Review blocker: lifecycle callbacks are not reliably redelivered, so
        # a driver restart must bring running cards back by itself.
        control_file = Path(self._temp.name) / "a3-relay" / "active_streams"
        with patch.dict(os.environ, {"A3_RELAY_CONTROL_FILE": str(control_file),
                                     "A3_RELAY_ACTIVE_STREAMS": ""}):
            self._configure("card-a", "head_left_fisheye")
            self._configure("card-b", "chest_front_d457_depth")
            self._configure("card-c", "waist_front_d415_rgb")
            self.card.dispatch("start", {"instance_id": "card-a"})
            self.card.dispatch("start", {"instance_id": "card-b"})
            self.card.dispatch("start", {"instance_id": "card-c"})
            self.card.dispatch("stop", {"instance_id": "card-c"})
            # Driver shutdown (DriverBundle.stop_all) must not forget the running set.
            self.card.stop()
            saved = json.loads(self.state_file.read_text(encoding="utf-8"))["instances"]
            self.assertEqual({k: v["running"] for k, v in saved.items()},
                             {"card-a": True, "card-b": True, "card-c": False})

            plugins, _ = self._build()
            restarted = plugins["ext_camera"]
            nodes = restarted.nodes
            nodes._jazzy_relay = True
            restarted._sync_streams()
            self.assertEqual(set(control_file.read_text(encoding="utf-8").split()),
                             {"head_left_fisheye", "chest_front_d457_depth"})
            self.assertTrue(nodes.is_camera_stream_active("camera_head_left_fisheye"))
            self.assertFalse(nodes.is_camera_stream_active("camera_waist_front_d415_rgb"))
            nodes._jazzy_relay = False  # no relay heartbeat in unit tests
            info = restarted.dispatch("info", {"instance_id": "card-a"})
            self.assertEqual(info["state"], "running")
            self.assertEqual(restarted.dispatch("info", {"instance_id": "card-c"})["state"], "idle")

    def test_resumed_instance_yields_its_stream_to_another_card(self):
        # A card deleted while the driver was down must not block its stream.
        self._configure("card-a", "head_left_fisheye")
        self.card.dispatch("start", {"instance_id": "card-a"})
        self.card.stop()
        restarted = self._build()[0]["ext_camera"]
        self.assertEqual(restarted.dispatch("info", {"instance_id": "card-a"})["state"], "running")

        self._configure("card-new", "head_left_fisheye", card=restarted)
        started = restarted.dispatch("start", {"instance_id": "card-new"})
        self.assertEqual(started["state"], "running")
        self.assertEqual(restarted.dispatch("info", {"instance_id": "card-a"})["state"], "idle")
        saved = json.loads(self.state_file.read_text(encoding="utf-8"))["instances"]
        self.assertEqual((saved["card-a"]["running"], saved["card-new"]["running"]), (False, True))

        # A confirmed (re-started) instance blocks again as usual.
        with self.assertRaisesRegex(ValueError, "card-new"):
            self._configure("card-b", "head_left_fisheye", card=restarted)

    def test_frame_observation_relay_and_local(self):
        nodes = self.card.nodes
        try:
            import cv2
            import numpy as np
        except ImportError:
            self.skipTest("numpy/cv2 not installed")
        ok, jpeg = cv2.imencode(".jpg", np.zeros((240, 384, 3), np.uint8))
        relay_msg = FakeMsg()
        relay_msg.data = jpeg.tobytes()
        previous = nodes._jazzy_relay
        try:
            nodes._jazzy_relay = True
            nodes._observe_camera_frame("camera_chest_front_d457_rgb", relay_msg)
            self.assertEqual(nodes.camera_frame_sizes["camera_chest_front_d457_rgb"], (384, 240))
            nodes._observe_camera_frame("camera_head_left_fisheye", FakeMsg())  # garbage: no raise
            self.assertNotIn("camera_head_left_fisheye", nodes.camera_frame_sizes)
        finally:
            nodes._jazzy_relay = previous

        raw = FakeMsg()
        raw.height, raw.width, raw.encoding, raw.data = 4, 6, "rgb8", bytes(4 * 6 * 3)
        nodes.set_active_camera_streams({"head_rear_fisheye"})
        subs = {topic: cb for topic, cb in nodes.robot.subscriptions}
        subs["/hal/head_rear_fisheye_camera/rgb"](raw)
        self.assertEqual(nodes.camera_frame_sizes["camera_head_rear_fisheye"], (6, 4))
        self.assertEqual(nodes.camera_source_size("camera_head_rear_fisheye"), (6, 4))

    def test_lifecycle_creates_on_start_and_releases_on_stop(self):
        """README_dev: a multiInstance sensor's stop must release its capture resource."""
        from agibot.A3 import jazzy_relay
        nodes = self.card.nodes
        control_file = Path(self._temp.name) / "a3-relay" / "active_streams"
        left_topic = "/hal/head_left_fisheye_camera/rgb"
        depth_topic = "/hal/chest_front_d457_camera/depth"
        subscribed = lambda: {topic for topic, _ in nodes.robot.subscriptions}

        self.assertEqual(nodes._camera_subs, {})
        self.assertNotIn(left_topic, subscribed())
        self.assertNotIn(depth_topic, subscribed())

        relay_node, relay_subs = FakeNode("fake_relay"), {}

        def sync_relay():
            active = jazzy_relay._active_streams()
            jazzy_relay._sync_camera_subscriptions(
                relay_node, relay_subs, active,
                lambda k: relay_node.create_subscription(object, jazzy_relay.CAMERAS[k], lambda _m: None, 1),
            )
            return active

        previous_relay = nodes._jazzy_relay
        try:
            nodes._jazzy_relay = True
            with patch.dict(os.environ, {"A3_RELAY_CONTROL_FILE": str(control_file)}), \
                    patch.object(jazzy_relay, "_control_file", str(control_file)):
                self._configure("card-a", "head_left_fisheye")
                self._configure("card-b", "chest_front_d457_depth")
                self.assertEqual(nodes._camera_subs, {})

                self.card.dispatch("start", {"instance_id": "card-a", "_tool_name": "ext_camera"})
                self.assertEqual(set(nodes._camera_subs), {"head_left_fisheye"})
                self.assertIn(left_topic, subscribed())
                self.assertNotIn(depth_topic, subscribed())
                self.assertEqual(sync_relay(), {"head_left_fisheye"})
                self.assertEqual({t for t, _ in relay_node.subscriptions}, {left_topic})

                self.card.dispatch("start", {"instance_id": "card-b", "_tool_name": "ext_camera"})
                self.assertEqual(sync_relay(), {"head_left_fisheye", "chest_front_d457_depth"})
                self.assertEqual({t for t, _ in relay_node.subscriptions}, {left_topic, depth_topic})

                self.card.dispatch("stop", {"instance_id": "card-a", "_tool_name": "ext_camera"})
                self.assertEqual(set(nodes._camera_subs), {"chest_front_d457_depth"})
                self.assertEqual(nodes.robot.destroyed_subscriptions, [left_topic])
                self.assertEqual(sync_relay(), {"chest_front_d457_depth"})
                self.assertEqual(relay_node.destroyed_subscriptions, [left_topic])

                # Start after stop subscribes again; rapid churn as the canvas does it.
                for _ in range(3):
                    self.card.dispatch("start", {"instance_id": "card-a", "_tool_name": "ext_camera"})
                    self.assertIn(left_topic, subscribed())
                    self.assertEqual(sync_relay(), {"head_left_fisheye", "chest_front_d457_depth"})
                    self.card.dispatch("stop", {"instance_id": "card-a", "_tool_name": "ext_camera"})
                    self.assertNotIn(left_topic, subscribed())
                    sync_relay()
                self.assertEqual(relay_node.destroyed_subscriptions, [left_topic] * 4)

                self.card.stop()
                self.assertEqual((nodes._camera_subs, jazzy_relay._active_streams(), sync_relay()), ({}, set(), set()))
                self.assertEqual(relay_node.subscriptions, [])
        finally:
            nodes._jazzy_relay = previous_relay

    def test_service_yml_defaults_start_with_no_active_camera_streams(self):
        """deploy/service.yml must not pre-activate camera streams before ext_camera start."""
        from agibot.A3 import jazzy_relay
        service = yaml.safe_load((DEVICE_DIR / "deploy" / "service.yml").read_text(encoding="utf-8"))
        env_entries = service["agibot-a3"].get("environment", [])
        service_env = dict(item.split("=", 1) for item in env_entries if "=" in item)
        self.assertEqual(service_env.get("A3_RELAY_ACTIVE_STREAMS", ""), "")
        self.assertEqual(service_env.get("ROS_DISCOVERY_SERVER"), "10.42.10.10:11811;10.42.10.12:11811")

        control_file = Path(self._temp.name) / "a3-relay" / "active_streams"
        control_file.parent.mkdir(parents=True, exist_ok=True)
        control_file.write_text("head_left_fisheye\n", encoding="utf-8")
        default_active = {item.strip() for item in service_env.get("A3_RELAY_ACTIVE_STREAMS", "").split(",")
                          if item.strip()}
        with patch.dict(os.environ, {
            "A3_RELAY_ACTIVE_STREAMS": service_env.get("A3_RELAY_ACTIVE_STREAMS", ""),
            "A3_RELAY_CONTROL_FILE": str(control_file),
        }), patch.object(jazzy_relay, "_control_file", str(control_file)), \
                patch.object(jazzy_relay, "_default_active", default_active):
            device._ensure_relay_defaults()
            self.assertEqual(control_file.read_text(encoding="utf-8"), "")
            self.assertEqual(jazzy_relay._active_streams(), set())
            control_file.unlink()
            self.assertEqual(jazzy_relay._active_streams(), set())

    def test_relay_mode_reads_native_size_from_relay_file(self):
        nodes = self.card.nodes
        sizes_file = Path(self._temp.name) / "a3-relay" / "source_sizes.json"
        sizes_file.parent.mkdir(parents=True)
        sizes_file.write_text(json.dumps({"version": 1, "sizes": {
            "chest_front_d457_depth": [848, 480], "bad": [0, "x"]}}), encoding="utf-8")
        previous = nodes._jazzy_relay
        try:
            nodes._jazzy_relay = True
            with patch.dict(os.environ, {"A3_RELAY_SOURCE_SIZES_FILE": str(sizes_file)}):
                self.assertEqual(nodes.camera_source_size("camera_chest_front_d457_depth"), (848, 480))
                self.assertIsNone(nodes.camera_source_size("camera_head_left_fisheye"))
                self._configure("card-a", "chest_front_d457_depth")
                info = self.card.dispatch("info", {"instance_id": "card-a"})["camera_info"][0]
                self.assertEqual((info["width"], info["height"]), (640, 480))
                self.assertEqual(info["vendor"]["source_size"], [848, 480])
                self.assertEqual(info["source"], "vendor-spec")
                self.assertIn("agibot/a3/jazzy_relay", info["pipeline"])
            with patch.dict(os.environ, {"A3_RELAY_SOURCE_SIZES_FILE": str(sizes_file) + ".missing"}):
                self.assertIsNone(nodes.camera_source_size("camera_chest_front_d457_depth"))
        finally:
            nodes._jazzy_relay = previous

    def test_freshness_startup_timeout_stale_and_recovery(self):
        self._configure("card-a", "head_left_fisheye")
        now = [100.0]
        with patch.object(device.time, "monotonic", side_effect=lambda: now[0]):
            started = self.card.dispatch("start", {"instance_id": "card-a"})
            self.assertEqual(started["state"], "running")
            self.assertEqual(started["readiness"], "starting")
            self.assertFalse(started["fresh"])
            self.assertIsNone(started["last_frame_age_s"])
            self.assertIsNone(started["error"])

            # Exceed startup timeout without frames -> error.
            now[0] = 100.0 + device.EXT_CAMERA_STARTUP_SECONDS + 0.1
            timed_out = self.card.dispatch("info", {"instance_id": "card-a"})
            self.assertEqual(timed_out["state"], "error")
            self.assertEqual(timed_out["readiness"], "error")
            self.assertFalse(timed_out["fresh"])
            self.assertIn("启动超时", timed_out["error"])

            # A frame is published -> recovers to running + fresh.
            self.card.nodes._record_media_published("camera_head_left_fisheye")
            now[0] += 0.5
            live = self.card.dispatch("info", {"instance_id": "card-a"})
            self.assertEqual(live["state"], "running")
            self.assertEqual(live["readiness"], "running")
            self.assertTrue(live["fresh"])
            self.assertEqual(live["frames_published"], 1)
            self.assertAlmostEqual(live["last_frame_age_s"], 0.5, places=3)
            self.assertIsNone(live["error"])

            # No new frames for STALE_SECONDS -> stalled error.
            now[0] += device.EXT_CAMERA_STALE_SECONDS
            stalled = self.card.dispatch("info", {"instance_id": "card-a"})
            self.assertEqual(stalled["state"], "error")
            self.assertEqual(stalled["readiness"], "error")
            self.assertFalse(stalled["fresh"])
            self.assertIn("断流", stalled["error"])

            # New frame arrives -> auto-recovers.
            self.card.nodes._record_media_published("camera_head_left_fisheye")
            recovered = self.card.dispatch("info", {"instance_id": "card-a"})
            self.assertEqual(recovered["state"], "running")
            self.assertEqual(recovered["readiness"], "running")
            self.assertTrue(recovered["fresh"])
            self.assertEqual(recovered["frames_published"], 2)
            self.assertIsNone(recovered["error"])

    def test_encode_and_relay_errors_surface_and_separate_published_count(self):
        nodes = self.card.nodes
        self._configure("card-a", "head_left_fisheye")
        self.card.dispatch("start", {"instance_id": "card-a"})
        pub = FakePublisher(FakeMsg, "/agibot_a3/camera_head_left_fisheye", 5)

        # Encoder returns None -> records media error and does not increment published.
        nodes._media_received["camera_head_left_fisheye"] = 1
        nodes._encode_and_publish_frame(
            lambda _m: None, FakeMsg(), pub, "/hal/head_left_fisheye_camera/rgb",
            key="camera_head_left_fisheye",
        )
        info = self.card.dispatch("info", {"instance_id": "card-a"})
        self.assertEqual(info["state"], "error")
        self.assertEqual(info["frames_received"], 1)
        self.assertEqual(info["frames_published"], 0)
        self.assertIn("未产生有效帧", info["error"])

        # Encoder succeeds -> clears error and increments frames_published.
        nodes._media_received["camera_head_left_fisheye"] = 2
        nodes._encode_and_publish_frame(
            lambda _m: FakeMsg(), FakeMsg(), pub, "/hal/head_left_fisheye_camera/rgb",
            key="camera_head_left_fisheye",
        )
        ok_info = self.card.dispatch("info", {"instance_id": "card-a"})
        self.assertEqual(ok_info["state"], "running")
        self.assertEqual(ok_info["readiness"], "running")
        self.assertTrue(ok_info["fresh"])
        self.assertEqual(ok_info["frames_received"], 2)
        self.assertEqual(ok_info["frames_published"], 1)
        self.assertIsNone(ok_info["error"])

        # Relay control file failure surfaces in instance info and aggregate info.
        previous_relay = nodes._jazzy_relay
        try:
            nodes._jazzy_relay = True
            with patch.dict(os.environ, {"A3_RELAY_CONTROL_FILE": "/proc/forbidden/active_streams"}):
                self.card._sync_streams()
            err_info = self.card.dispatch("info", {"instance_id": "card-a"})
            self.assertEqual(err_info["state"], "error")
            self.assertIn("relay", err_info["error"])
            agg = self.card.dispatch("info", {})
            self.assertIn("relay", agg["relay_error"])
        finally:
            nodes._jazzy_relay = previous_relay
            self.card._relay_error = None

    def test_relay_heartbeat_detection_and_preview_output_params(self):
        nodes = self.card.nodes
        control_file = Path(self._temp.name) / "a3-relay" / "active_streams"
        status_file = Path(self._temp.name) / "a3-relay" / "status.json"
        previous_relay = nodes._jazzy_relay
        try:
            nodes._jazzy_relay = True
            with patch.dict(os.environ, {
                "A3_RELAY_CONTROL_FILE": str(control_file),
                "A3_RELAY_STATUS_FILE": str(status_file),
            }):
                self._configure("card-a", "chest_front_d457_rgb")
                self.card.dispatch("start", {"instance_id": "card-a"})

                # Missing heartbeat file -> relay not running error.
                missing = self.card.dispatch("info", {"instance_id": "card-a"})
                self.assertEqual(missing["state"], "error")
                self.assertFalse(missing["relay_alive"])
                self.assertIn("relay 未运行", missing["error"])

                # Fresh heartbeat -> relay alive and preview params reported.
                status_file.parent.mkdir(parents=True, exist_ok=True)
                status_file.write_text(json.dumps({
                    "version": 1,
                    "pid": 1234,
                    "timestamp": time.time(),
                    "active_streams": ["chest_front_d457_rgb"],
                    "preview": {"max_dimension": 640, "jpeg_quality": 45, "max_fps": 10.0},
                    "streams": {"chest_front_d457_rgb": {"emitted": 7, "failures": 1}},
                }), encoding="utf-8")
                alive = self.card.dispatch("info", {"instance_id": "card-a"})
                self.assertEqual(alive["state"], "running")
                self.assertTrue(alive["relay_alive"])
                self.assertEqual(alive["relay_emitted"], 7)
                self.assertEqual(alive["relay_failures"], 1)
                self.assertEqual(alive["fps"], 10.0)
                self.assertEqual(alive["jpeg_quality"], 45)
                self.assertEqual(alive["max_dimension"], 640)
                self.assertEqual(alive["encoding"], "jpeg")
                self.assertEqual(alive["unit"], "color")
                self.assertIsNone(alive["depth_scale_m"])

                # Stale heartbeat -> relay timeout error.
                status_file.write_text(json.dumps({
                    "version": 1,
                    "pid": 1234,
                    "timestamp": time.time() - (device.RELAY_HEARTBEAT_TIMEOUT_SECONDS + 2.0),
                    "active_streams": ["chest_front_d457_rgb"],
                    "streams": {},
                }), encoding="utf-8")
                stale = self.card.dispatch("info", {"instance_id": "card-a"})
                self.assertEqual(stale["state"], "error")
                self.assertFalse(stale["relay_alive"])
                self.assertIn("心跳超时", stale["error"])
        finally:
            nodes._jazzy_relay = previous_relay
            self.card._relay_error = None

    def test_preview_config_from_yaml_and_env_overrides(self):
        plugins, _ = self._build(extra_cfg={
            "preview": {"max_dimension": 512, "jpeg_quality": 40, "max_fps": 8, "local_jpeg_quality": 65}
        })
        card = plugins["ext_camera"]
        self.assertEqual(card.nodes.camera_preview_config, {
            "max_dimension": 512, "jpeg_quality": 40, "max_fps": 8.0, "local_jpeg_quality": 65,
        })
        with patch.dict(os.environ, {
            "A3_RELAY_MAX_DIMENSION": "720",
            "A3_RELAY_JPEG_QUALITY": "55",
            "A3_RELAY_MAX_FPS": "12",
            "A3_LOCAL_JPEG_QUALITY": "75",
        }):
            plugins_env, _ = self._build(extra_cfg={
                "preview": {"max_dimension": 512, "jpeg_quality": 40, "max_fps": 8, "local_jpeg_quality": 65}
            })
            self.assertEqual(plugins_env["ext_camera"].nodes.camera_preview_config, {
                "max_dimension": 720, "jpeg_quality": 55, "max_fps": 12.0, "local_jpeg_quality": 75,
            })

    def test_mode_change_and_reactivation_update_dimensions_immediately(self):
        nodes = self.card.nodes
        self._configure("card-a", "chest_front_d457_rgb")
        self.card.dispatch("start", {"instance_id": "card-a"})
        subs = {topic: cb for topic, cb in nodes.robot.subscriptions}
        cb = subs["/hal/chest_front_d457_camera/rgb"]

        def raw_frame(width, height):
            msg = FakeMsg()
            msg.width, msg.height, msg.encoding, msg.data = width, height, "rgb8", b""
            return msg

        # First 5 frames at native 1280x800 (16:10 -> datasheet FOV applies).
        for _ in range(5):
            cb(raw_frame(1280, 800))
        info1 = self.card.dispatch("info", {"instance_id": "card-a"})["camera_info"][0]
        self.assertEqual((info1["width"], info1["height"]), (1280, 800))
        self.assertEqual(info1["source"], "vendor-spec")

        # Mode changes on frame 6 (neither first 3 nor 300th) to 1280x720 (16:9 -> unknown).
        cb(raw_frame(1280, 720))
        info2 = self.card.dispatch("info", {"instance_id": "card-a"})["camera_info"][0]
        self.assertEqual((info2["width"], info2["height"]), (1280, 720))
        self.assertEqual(info2["source"], "unknown")
        self.assertIsNone(info2["half_fov_rad"])

        # Stop and restart card, then switch back to 1280x800 -> reflected on first new frame.
        self.card.dispatch("stop", {"instance_id": "card-a"})
        self.card.dispatch("start", {"instance_id": "card-a"})
        subs = {topic: cb for topic, cb in nodes.robot.subscriptions}
        subs["/hal/chest_front_d457_camera/rgb"](raw_frame(1280, 800))
        info3 = self.card.dispatch("info", {"instance_id": "card-a"})["camera_info"][0]
        self.assertEqual((info3["width"], info3["height"]), (1280, 800))
        self.assertEqual(info3["source"], "vendor-spec")


class LegacyCameraInfoTests(unittest.TestCase):
    """README_dev: every camera tool's info() carries camera_info, not only ext_camera."""

    def test_fixed_camera_cards_are_removed(self):
        config = json.loads(json.dumps(BASE_CONFIG))
        removed = (
            "camera_head_left", "camera_head_right", "camera_head_rear",
            "camera_head_stereo_left", "camera_head_stereo_right", "camera_armpit_right",
            "camera_chest_rgb", "camera_chest_depth", "camera_waist_rgb", "camera_waist_depth",
        )
        config["plugins"] = dict(FULL_PLUGINS, **{name: {"enabled": True} for name in removed})
        plugins, _ = build_bundle_plugins(config)
        for name in removed:
            self.assertNotIn(name, plugins)
        self.assertIn("ext_camera", plugins)

    def test_multiplexed_camera_card_declares_selected_stream(self):
        config = json.loads(json.dumps(BASE_CONFIG))
        config["plugins"] = dict(FULL_PLUGINS)
        plugins, _ = build_bundle_plugins(config)
        camera = find_plugin(plugins, "camera")
        info = camera.dispatch("info", {"stream": "waist_front_d415_depth"})
        self.assertEqual(info["camera_info"][0]["id"], "agibot/a3/waist_front_d415/depth")
        self.assertEqual(info["camera_info"][0]["topic"], info["topic_out"][0]["topic"])


class RelayDepthContractTests(unittest.TestCase):
    """The relay publishes depth at 640x480 whatever the HAL mode, and reports the native size."""

    def setUp(self):
        try:
            import numpy  # noqa: F401
        except ImportError:
            self.skipTest("numpy not installed")
        from agibot.A3 import jazzy_relay
        self.relay = jazzy_relay
        self._temp = tempfile.TemporaryDirectory()
        self.sizes_file = Path(self._temp.name) / "a3-relay" / "source_sizes.json"
        self._patches = [patch.object(jazzy_relay, "_source_sizes_file", str(self.sizes_file)),
                         patch.object(jazzy_relay, "_source_sizes", {})]
        for item in self._patches:
            item.start()

    def tearDown(self):
        for item in self._patches:
            item.stop()
        self._temp.cleanup()

    def test_non_contract_depth_is_published_at_640x480(self):
        import numpy as np
        width, height = 848, 480
        depth = np.random.default_rng(2).integers(1, 9000, (height, width), dtype=np.uint16)
        msg = FakeMsg()
        msg.width, msg.height, msg.step, msg.data = width, height, width * 2, depth.tobytes()
        out = self.relay._encode_image(msg, "chest_front_d457_depth")
        payload = np.frombuffer(zlib.decompress(bytes(out.data)), dtype=np.uint16)
        self.assertEqual(payload.size, 640 * 480)
        self.assertEqual(out.format, "16UC1; compressedDepth zlib")
        self.assertTrue(np.array_equal(payload.reshape(480, 640),
                                       device.a3_cameras.depth_to_contract(depth)))
        saved = json.loads(self.sizes_file.read_text(encoding="utf-8"))
        self.assertEqual(saved["sizes"], {"chest_front_d457_depth": [848, 480]})

    def test_padded_rows_are_handled(self):
        import numpy as np
        width, height, step = 6, 4, 16          # 4 bytes of row padding
        rows = np.zeros((height, step), dtype=np.uint8)
        rows[:, :width * 2] = np.arange(width * height, dtype=np.uint16).reshape(height, width).view(np.uint8)
        msg = FakeMsg()
        msg.width, msg.height, msg.step, msg.data = width, height, step, rows.tobytes()
        out = self.relay._encode_image(msg, "waist_front_d415_depth")
        payload = np.frombuffer(zlib.decompress(bytes(out.data)), dtype=np.uint16)
        self.assertEqual(payload.size, 640 * 480)
        self.assertLess(int(payload.max()), width * height)


class FacePlayWiringTests(unittest.TestCase):
    """face_play 卡片外壳：schema、表情库、手动播放与 ACP、钩子接到 A3Rpc。

    仲裁规则和固件绕行在 tests/test_face_play.py 里测。
    """

    EFFECTS = {"on_thinking": {"e_path": "/emo/think", "repeat": 0},
               "on_speaking": {"e_path": "/emo/speak", "repeat": 0}}
    CATALOG = {"ResourceService": {"header": {"code": "0"}, "resources": [
        {"id": 144, "resource_id": 3, "resource_name": "wake_up", "duration": 800,
         "resource_path": "/agibot/data/resources/default/emoticon/style_anthropomorphic/wake_up/emoticon.mp4",
         "emoticon_extra_info": {"display_name": {"zh_CN": "wake_up"}}},
        {"id": 3, "resource_id": 3, "resource_name": "wake_up", "duration": 8567,
         "resource_path": "/agibot/data/resources/default/emoticon/style_tech/wake_up/emoticon.mp4"},
        # 自建资源的行 id 从 1 重新编号，会和原厂撞号（A3 实测 2026-12-10）。
        {"id": 3, "resource_id": 10003, "resource_name": "thinking",
         "resource_path": "/agibot/data/resources/custom/emoticon/thinking/emoticon.mp4"},
        {"id": 9, "resource_id": 9, "resource_name": "broken", "resource_path": "relative/path.mp4"},
        {"resource_id": 7, "resource_name": "no_row_id", "resource_path": "/x/emoticon.mp4"},
    ]}}
    WAKE = "/agibot/data/resources/default/emoticon/style_anthropomorphic/wake_up/emoticon.mp4"

    def _face(self, face_config=None, responses=None):
        config = json.loads(json.dumps(BASE_CONFIG))
        config["plugins"] = json.loads(json.dumps(FULL_PLUGINS))
        if face_config is not None:
            config["plugins"]["face_play"] = {"enabled": True, **face_config}
        plugins, transport = build_bundle_plugins(config, RecordingTransport(responses))
        return find_plugin(plugins, "face_play"), transport, plugins

    @staticmethod
    def _emoticon_calls(transport):
        return [(url.rsplit("/", 1)[-1], body.get("e_path"), body.get("repeat"))
                for url, body in transport.calls if url.endswith("Emoticon")]

    def test_schema(self):
        face, _, _ = self._face()
        schema = face.get_tool()["inputSchema"]
        self.assertEqual(schema["x-action-params"]["play"]["params"], ["expression", "e_path", "repeat"])
        self.assertEqual(schema["x-resource"], "head")
        self.assertEqual(schema["x-completion"], {"actions": ["play"], "timeout": 600})
        self.assertEqual(sorted(schema["x-hooks"]), sorted(
            ["on_kws_wakeup", "on_hearing", "on_thinking", "on_speaking", "on_error", "on_idle"]))
        self.assertNotIn("enum", schema["properties"]["expression"])   # 没读到表情库前不给下拉

    def test_default_config_hooks_make_no_robot_calls(self):
        face, transport, _ = self._face()
        for hook in ("on_kws_wakeup", "on_thinking", "on_speaking", "on_error", "on_idle"):
            self.assertEqual(face.dispatch("effect", {"hook_id": hook}), {"state": "skipped"})
        self.assertEqual(transport.calls, [])

    def test_thinking_loop_then_turn_end(self):
        face, transport, _ = self._face({"effects": self.EFFECTS})
        face.dispatch("effect", {"hook_id": "on_thinking"})
        face.dispatch("effect", {"hook_id": "on_idle"})
        self.assertEqual(self._emoticon_calls(transport), [
            ("PlayEmoticon", "/emo/think", -1), ("PlayEmoticon", "/emo/think", 1),
            ("StopEmoticon", None, None)])
        ((_, body),) = transport.calls_to("SkillPilotService", "StopEmoticon")
        self.assertEqual(body["priority"], 440)

    def test_hooks_skip_when_not_standing(self):
        face, transport, _ = self._face(
            {"effects": self.EFFECTS},
            {"MotionControlActionService": {"info": {"current_action": "MotionControlAction_LIE_DOWN"}}})
        self.assertEqual(face.dispatch("effect", {"hook_id": "on_thinking"}), {"state": "skipped"})
        self.assertEqual(face.dispatch("play", {"e_path": "/emo/x"})["state"], "rejected")
        self.assertEqual(self._emoticon_calls(transport), [])

    def test_speech_end_releases_after_the_grace(self):
        face, transport, _ = self._face({"effects": self.EFFECTS})
        face.SPEECH_END_GRACE_SEC = 0.05
        face.dispatch("effect", {"hook_id": "on_speaking"})
        # 回合结束和说完各一次 on_idle：都排到宽限期后，只收一次
        self.assertEqual(face.dispatch("effect", {"hook_id": "on_idle"}), {"state": "scheduled"})
        face.dispatch("effect", {"hook_id": "on_idle", "after_speech": True})
        deadline = time.monotonic() + 2
        while len(self._emoticon_calls(transport)) < 3 and time.monotonic() < deadline:
            time.sleep(0.02)
        self.assertEqual(self._emoticon_calls(transport)[1:],
                         [("PlayEmoticon", "/emo/speak", 1), ("StopEmoticon", None, None)])

    def test_plain_idle_ends_perception_speech(self):
        # perception 的 TTS 播完只发不带参数的 on_idle：说话表情不能一直停在屏上。
        face, transport, _ = self._face({"effects": self.EFFECTS})
        face.SPEECH_END_GRACE_SEC = 0.05
        face.dispatch("effect", {"hook_id": "on_speaking"})
        self.assertEqual(face.dispatch("effect", {"hook_id": "on_idle"}), {"state": "scheduled"})
        deadline = time.monotonic() + 2
        while len(self._emoticon_calls(transport)) < 3 and time.monotonic() < deadline:
            time.sleep(0.02)
        self.assertEqual(self._emoticon_calls(transport)[1:],
                         [("PlayEmoticon", "/emo/speak", 1), ("StopEmoticon", None, None)])

    def test_tts_speak_fires_speaking_hooks(self):
        # 说话表情经 agent-core 的钩子驱动，tts 卡不直接调 face_play。
        face, _, plugins = self._face(None, {"TTSService": {"header": {"code": "0"}, "trace_id": "t-1"}})
        tts = find_plugin(plugins, "tts")
        with patch.object(device, "_fire_hook") as fire, patch.object(device, "_acp_notify"):
            started = tts.dispatch("speak", {"text": "你好"})
            tts._finish(started["action_id"], "completed", {})
            tts.dispatch("play_media", {"file_name": "music.wav"})
            tts.stop()
        self.assertEqual(fire.call_args_list, [
            call("on_speaking"), call("on_idle", {"after_speech": True})])

    def test_tts_declares_notify_and_interrupt_hooks(self):
        _, _, plugins = self._face()
        hooks = find_plugin(plugins, "tts").get_tool()["inputSchema"]["x-hooks"]
        self.assertEqual(hooks, {"on_notify": {"action": "speak"},
                                 "on_interrupt_speak": {"action": "stop"}})

    def test_tts_speak_error_flag(self):
        # LLM 在报告失败的那句话上标 error：on_speaking 带上它，face_play 先放报错表情。
        _, _, plugins = self._face(None, {"TTSService": {"header": {"code": "0"}, "trace_id": "t-1"}})
        tts = find_plugin(plugins, "tts")
        schema = tts.get_tool()["inputSchema"]
        self.assertIn("error", schema["x-action-params"]["speak"]["params"])
        self.assertEqual(schema["properties"]["error"]["type"], "boolean")
        with patch.object(device, "_fire_hook") as fire, patch.object(device, "_acp_notify"):
            tts.dispatch("speak", {"text": "抱歉，联网查天气失败了", "error": True})
            with self.assertRaises(Exception):
                tts.dispatch("speak", {"text": "x", "error": "yes"})
            tts.stop()   # 结束轮询线程：loco 测试会全局 patch time
        self.assertEqual(fire.call_args_list[0], call("on_speaking", {"error": True}))

    def test_error_speech_effect_shows_error_then_speaking(self):
        effects = {**self.EFFECTS, "on_error": {"e_path": "/emo/error", "repeat": 1}}
        face, transport, _ = self._face({"effects": effects})
        # 定时器不留到别的测试里：loco 测试会全局 patch time.monotonic。
        face.arbiter._schedule = lambda delay, callback: None
        out = face.dispatch("effect", {"hook_id": "on_speaking", "error": True})
        self.assertEqual(out["hook"], "on_error")
        self.assertEqual(self._emoticon_calls(transport), [("PlayEmoticon", "/emo/error", -1)])
        # 不是布尔 true 的 error 不算（钩子参数来自外部 HTTP）
        face2, transport2, _ = self._face({"effects": effects})
        face2.arbiter._schedule = lambda delay, callback: None
        face2.dispatch("effect", {"hook_id": "on_speaking", "error": "true"})
        self.assertEqual(self._emoticon_calls(transport2), [("PlayEmoticon", "/emo/speak", -1)])

    def test_manual_finite_play_passes_its_duration(self):
        face, _, _ = self._face(None, self.CATALOG)
        face.arbiter._schedule = lambda delay, callback: None
        with patch.object(face.arbiter, "manual_play", wraps=face.arbiter.manual_play) as manual, \
                patch.object(device, "_acp_notify"):
            face.dispatch("play", {"expression": "default:144", "repeat": 2})
            face.dispatch("play", {"expression": "default:144", "repeat": 0})
        self.assertEqual(manual.call_args_list[0], call(self.WAKE, 2, 1.6))
        self.assertEqual(manual.call_args_list[1], call(self.WAKE, 0, None))

    def test_state_hook_single_play_uses_catalog_duration(self):
        face, _, _ = self._face({"effects": {"on_hearing": {"e_path": self.WAKE, "repeat": 1}}},
                                self.CATALOG)
        face.dispatch("list", {})
        self.assertEqual(face._duration_of(self.WAKE), 0.8)
        self.assertIsNone(face._duration_of("/not/in/catalog"))

    def test_idle_hold_start_shows_idle_and_survives_missing_mqtt(self):
        face, transport, _ = self._face({"idle_e_path": "/emo/neutral", "idle_hold": True})
        # start() 的后台线程失败会 sleep 重试；loco 测试全局 patch 了 time，不能留下它们。
        face._list_emoticons = lambda: ([], [])
        with patch.dict(sys.modules, {"paho": None, "paho.mqtt": None, "paho.mqtt.client": None}):
            face.start()
        deadline = time.monotonic() + 2
        while not self._emoticon_calls(transport) and time.monotonic() < deadline:
            time.sleep(0.02)
        self.assertIn(("PlayEmoticon", "/emo/neutral", -1), self._emoticon_calls(transport))
        self.assertIsNone(face.watchdog)                 # 没有 paho：只少了看门狗
        self.assertIsNone(face.dispatch("info", {})["watchdog_restores"])
        face.stop()

    TRANSITION_CATALOG = {"ResourceService": {"header": {"code": "0"}, "resources": [
        {"id": k + 1, "resource_name": name, "duration": ms,
         "resource_path": f"/agibot/data/resources/custom/emoticon/{name}/emoticon.mp4"}
        for k, (name, ms) in enumerate([("thinking", 4800), ("neutral", 8000),
                                        ("neutral_to_thinking_00", 500), ("neutral_to_thinking_01", 500),
                                        ("thinking_to_neutral_00", 500), ("thinking_in", 650),
                                        ("thinking_out_00", 550)])]}}
    E = "/agibot/data/resources/custom/emoticon"

    def test_transition_clips_are_found_and_hidden(self):
        face, _, _ = self._face(None, self.TRANSITION_CATALOG)
        out = face.dispatch("list", {})
        self.assertEqual([e["name"] for e in out["emoticons"]], ["thinking（自建）", "neutral（自建）"])
        self.assertEqual(len(face.get_tool()["inputSchema"]["properties"]["expression"]["enum"]), 2)
        info = face._transitions_of(f"{self.E}/neutral/emoticon.mp4", f"{self.E}/thinking/emoticon.mp4")
        self.assertEqual(info["loop_sec"], 8.0)
        self.assertEqual([p.rsplit("/", 2)[1] for p, _ in info["bridges"]],
                         ["neutral_to_thinking_00", "neutral_to_thinking_01"])
        self.assertAlmostEqual(info["bridges"][0][1], 0.3)
        self.assertIsNone(face._transitions_of(f"{self.E}/thinking/emoticon.mp4", "/elsewhere/x/emoticon.mp4"))

    def test_switch_plays_bridge_then_target(self):
        thinking, neutral = f"{self.E}/thinking/emoticon.mp4", f"{self.E}/neutral/emoticon.mp4"
        face, transport, _ = self._face({"effects": {"on_thinking": {"e_path": thinking, "repeat": 0}},
                                         "idle_e_path": neutral, "idle_hold": True}, self.TRANSITION_CATALOG)
        face.dispatch("list", {})
        face.arbiter.screen._schedule = lambda delay, cb: cb()   # 立刻接上目标
        face.arbiter.start_idle()
        face.dispatch("effect", {"hook_id": "on_thinking"})
        self.assertEqual([c[1].rsplit("/", 2)[1] for c in self._emoticon_calls(transport)],
                         ["neutral", "neutral_to_thinking_00", "thinking"])

    def test_without_idle_hold_start_touches_no_screen(self):
        face, transport, _ = self._face({"effects": self.EFFECTS})
        face._list_emoticons = lambda: ([], [])
        face.start()
        time.sleep(0.1)
        self.assertEqual(self._emoticon_calls(transport), [])
        self.assertIsNone(face.watchdog)

    def test_list_and_dropdown(self):
        face, _, _ = self._face(None, self.CATALOG)
        out = face.dispatch("list", {})
        self.assertEqual([(e["id"], e["name"], e["duration_ms"]) for e in out["emoticons"]], [
            ("default:144", "wake_up（拟人风）", 800), ("default:3", "wake_up（科技风）", 8567),
            ("custom:3", "thinking（自建）", None)])
        self.assertEqual(out["emoticons"][0]["path"], self.WAKE)
        self.assertEqual(len(out["resources"]), 5)
        field = face.get_tool()["inputSchema"]["properties"]["expression"]
        self.assertEqual(field["enum"], ["default:144", "default:3", "custom:3"])
        self.assertEqual(field["oneOf"][2], {"const": "custom:3", "title": "thinking（自建）"})

    def test_list_accepts_nested_data_shape(self):
        nested = {"ResourceService": {"header": {"code": "0"},
                                      "data": {"resources": self.CATALOG["ResourceService"]["resources"]}}}
        face, _, _ = self._face(None, nested)
        self.assertEqual(len(face.dispatch("list", {})["emoticons"]), 3)

    def test_start_loads_catalog_in_background(self):
        face, _, _ = self._face(None, self.CATALOG)
        face.start()
        deadline = time.monotonic() + 3
        while not face._emoticons and time.monotonic() < deadline:
            time.sleep(0.02)
        self.assertEqual(len(face.get_tool()["inputSchema"]["properties"]["expression"]["enum"]), 3)

    def test_play_validates_before_the_robot(self):
        face, transport, _ = self._face(None, self.CATALOG)
        for args in ({}, {"expression": "default:999"}, {"expression": "default:9"},
                     {"expression": "144"}, {"e_path": "/x", "repeat": -0.5},
                     {"expression": "default:3", "repeat": 100}):   # 100 × 8.6 s 超过 ACP 超时
            with self.assertRaises(ValueError, msg=repr(args)):
                face.dispatch("play", args)
        self.assertEqual(self._emoticon_calls(transport), [])

    def test_finite_play_completes_over_acp(self):
        face, transport, _ = self._face(None, self.CATALOG)
        settled = threading.Event()
        with patch.object(device, "_acp_notify", side_effect=lambda *a: settled.set()) as notify:
            out = face.dispatch("play", {"expression": "default:144"})
            self.assertEqual((out["duration_ms"], out["state"]), (800, "playing"))
            self.assertTrue(settled.wait(3))
            # 播完由仲裁的定时器交回（没开 idle_hold 时就是一次 Stop）。
            deadline = time.monotonic() + 2
            while len(self._emoticon_calls(transport)) < 2 and time.monotonic() < deadline:
                time.sleep(0.02)
        self.assertEqual(self._emoticon_calls(transport), [("PlayEmoticon", self.WAKE, 1),
                                                           ("StopEmoticon", None, None)])
        action_id, status, _, tool_name = notify.call_args.args
        self.assertEqual((action_id, status, tool_name), (out["action_id"], "completed", "face_play"))

    def test_loop_and_unknown_duration_are_not_tracked(self):
        face, transport, _ = self._face(None, self.CATALOG)
        self.assertNotIn("action_id", face.dispatch("play", {"expression": "default:144", "repeat": 0}))
        self.assertNotIn("action_id", face.dispatch("play", {"expression": "custom:3"}))
        self.assertNotIn("action_id", face.dispatch("play", {"e_path": "/emo/not-in-catalog"}))
        # 直接给路径、但在表情库里：按库里的时长跟踪。
        with patch.object(device, "_acp_notify"):
            self.assertIn("action_id", face.dispatch("play", {"e_path": self.WAKE}))

    def test_cancel_and_project_stop_settle_the_play(self):
        face, transport, _ = self._face(None, self.CATALOG)
        with patch.object(device, "_acp_notify") as notify:
            first = face.dispatch("play", {"expression": "default:3"})
            second = face.dispatch("play", {"expression": "default:3"})
            face.dispatch("cancel", {})
            face.dispatch("play", {"expression": "default:3"})
            self.assertEqual(face.dispatch("stop", {}), {"state": "idle"})
        self.assertEqual([(c.args[0], c.args[1], c.args[2]["reason"]) for c in notify.call_args_list][:2], [
            (first["action_id"], "cancelled", "replaced_by_play"),
            (second["action_id"], "cancelled", "cancelled_by_request")])
        self.assertEqual(notify.call_args.args[2], {"reason": "project_stopped"})
        self.assertEqual([c[0] for c in self._emoticon_calls(transport)].count("StopEmoticon"), 2)

    def test_project_stop_leaves_a_free_screen_alone(self):
        face, transport, _ = self._face()
        self.assertEqual(face.dispatch("stop", {}), {"state": "idle"})
        self.assertEqual(transport.calls, [])

    def test_robot_rejection_surfaces(self):
        face, _, _ = self._face({"effects": self.EFFECTS},
                                {"SkillPilotService/PlayEmoticon": {"header": {"code": "3", "msg": "busy"}}})
        with self.assertRaises(device.RpcError):
            face.dispatch("effect", {"hook_id": "on_thinking"})
        self.assertIsNone(face.dispatch("info", {})["showing"])

    def test_error_holds_looped_then_releases(self):
        # 报错表情循环播（忽略 repeat），ERROR_HOLD_SEC 到期自动收尾，回到空闲画面。
        face, transport, _ = self._face({"effects": {"on_error": {"e_path": "/emo/err", "repeat": 1}}})
        face.arbiter.error_hold_sec = 0.05
        self.assertEqual(face.dispatch("effect", {"hook_id": "on_error"})["state"], "playing")
        deadline = time.monotonic() + 2
        while len(self._emoticon_calls(transport)) < 3 and time.monotonic() < deadline:
            time.sleep(0.01)
        self.assertEqual(self._emoticon_calls(transport), [
            ("PlayEmoticon", "/emo/err", -1), ("PlayEmoticon", "/emo/err", 1),
            ("StopEmoticon", None, None)])
        self.assertIsNone(face.dispatch("info", {})["showing"])

    def test_bad_config_fails_startup(self):
        for bad in ({"idle_e_path": 123}, {"idle_hold": "yes"}, {"idle_hold": True},
                    {"effects": {"on_dancing": {"e_path": "/x"}}}):
            with self.assertRaises(ValueError, msg=repr(bad)):
                self._face(bad)



class SpeakerRegressionTests(unittest.TestCase):
    def setUp(self):
        class AudioData:
            def __init__(self):
                self.data = b""

        class AudioPlayback:
            def __init__(self):
                self.data = AudioData()
                self.info = types.SimpleNamespace()
                self.stamps = None

            def __setattr__(self, name, value):
                if name == "data" and not isinstance(value, AudioData):
                    raise TypeError("data must be an AudioData message")
                object.__setattr__(self, name, value)

        self.nodes = object.__new__(device.A3Nodes)
        self.nodes._AudioChunk = FakeMsg
        self.nodes._AudioPlayback = AudioPlayback
        self.nodes.robot = FakeNode("robot")
        self.nodes.core = FakeNode("core")
        self.destroyed = []
        destroy = self.nodes.core.destroy_subscription

        def destroy_subscription(subscription):
            self.destroyed.append(subscription)
            return destroy(subscription)

        self.nodes.core.destroy_subscription = destroy_subscription
        self.plugin = device.SpeakerPlugin(self.nodes)

    def send(self, data=(1, 0), fmt="audio/pcm-16k"):
        self.nodes.core.subscriptions[-1][1](types.SimpleNamespace(
            data=data, format=fmt, header=types.SimpleNamespace(stamp=123)))

    def test_pcm_conversion_uses_nested_audio_data(self):
        self.plugin.dispatch("start", {"input_topic": "/tts/audio"})
        for payload in (bytes([1, 0]), [255, 127], array.array("B", [0, 128])):
            self.send(payload)
        messages = self.nodes.speaker_pub.published
        self.assertEqual([bytes(msg.data.data) for msg in messages],
                         [bytes([1, 0]), bytes([255, 127]), bytes([0, 128])])
        self.assertEqual(vars(messages[0].info), dict(channels=1, sample_rate=16000,
                         sample_format="S16LE", coding_format="pcm"))
        self.assertEqual(messages[0].stamps, 123)
        self.assertEqual(self.nodes.speaker_pub.topic, "/audiohal/audio/playback")
        self.assertEqual(self.nodes.core.subscriptions[-1][0], "/tts/audio")

    def test_invalid_format_log_is_bounded_and_escaped(self):
        self.plugin.dispatch("start", {"input_topic": "/tts/audio"})
        with patch("builtins.print") as log:
            self.send(fmt="bad\n\x1b" + "x" * 10000)
        line = log.call_args.args[0]
        self.assertIn(r"bad\n\x1b", line)
        self.assertLessEqual(len(line.split("unsupported audio format ")[1]), 200)
        self.assertFalse(self.nodes.speaker_pub.published)

    def test_invalid_chunks_allow_subsequent_valid_audio(self):
        self.plugin.dispatch("start", {"input_topic": "/tts/audio"})
        self.send(fmt="audio/mp3")
        self.send([0])
        self.send([])
        self.send([256, 0])
        self.assertEqual(self.nodes.speaker_pub.published, [])
        self.send()
        self.assertEqual(len(self.nodes.speaker_pub.published), 1)

    def test_stop_and_restart_state(self):
        self.assertEqual(self.plugin.dispatch("start", {})["state"], "ready")
        for action in ("stop", "interrupt"):
            self.plugin.dispatch("start", {"input_topic": "/tts/audio"})
            subscription = self.nodes.speaker_subscription
            self.plugin.dispatch(action, {})
            self.assertIn(subscription, self.destroyed)
            self.assertIsNone(self.nodes.speaker_subscription)
            self.assertEqual(self.plugin.dispatch("info", {}),
                             {"state": "idle", "topic": "", "max_volume": 70})
        self.plugin.dispatch("start", {"input_topic": "/tts/audio"})
        self.plugin.dispatch("start", {})
        self.assertEqual(self.plugin.dispatch("info", {})["state"], "running")
        self.plugin.stop()
        self.assertEqual(self.plugin.dispatch("info", {})["state"], "idle")

    def test_volume_actions_leave_the_pcm_subscription_running(self):
        transport = RecordingTransport()
        self.nodes.rpc = device.A3Rpc(BASE_CONFIG, transport)
        transport.responses["HalAudioService/GetAudioVolume"] = {"audio_volume": 40}
        bundle = DriverBundle([self.plugin])
        bundle.dispatch("speaker", {"action": "start", "input_topic": "/tts/audio"})
        subscription = self.nodes.speaker_subscription

        result = bundle.dispatch("speaker", {"action": "set_volume", "volume": 40})
        self.assertEqual(result["audio_volume"], 40)
        self.assertTrue(bundle.dispatch("speaker", {"action": "mute"})["is_mute"])
        transport.responses["HalAudioService/GetAudioVolume"] = {"is_mute": True}
        self.assertEqual(bundle.dispatch("speaker", {"action": "unmute"})["audio_volume"], 40)
        self.assertIs(self.nodes.speaker_subscription, subscription)
        self.assertFalse(self.destroyed)
        self.send()
        self.assertEqual(len(self.nodes.speaker_pub.published), 1)

    def test_concurrent_starts_keep_topic_and_subscription_consistent(self):
        first_entered = threading.Event()
        release_first = threading.Event()
        second_attempted = threading.Event()
        second_entered = threading.Event()
        errors = []
        lock = threading.RLock()

        class ObservedLock:
            def __enter__(self):
                if threading.current_thread().name == "speaker-second":
                    second_attempted.set()
                lock.acquire()

            def __exit__(self, *args):
                lock.release()

        self.plugin._lock = ObservedLock()
        original_start = self.nodes.speaker_start

        def blocked_start(topic):
            original_start(topic)
            if topic == "/first/audio":
                first_entered.set()
                if not release_first.wait(5):
                    raise TimeoutError("first start was not released")
            else:
                second_entered.set()

        self.nodes.speaker_start = blocked_start

        def start(topic):
            try:
                self.plugin.dispatch("start", {"input_topic": topic})
            except Exception as exc:
                errors.append(exc)

        first = threading.Thread(target=start, args=("/first/audio",), daemon=True)
        second = threading.Thread(target=start, args=("/second/audio",),
                                  name="speaker-second", daemon=True)
        first.start()
        try:
            self.assertTrue(first_entered.wait(5))
            second.start()
            self.assertTrue(second_attempted.wait(5))
            self.assertFalse(second_entered.is_set())
        finally:
            release_first.set()
            first.join(5)
            if second.ident is not None:
                second.join(5)
        self.assertFalse(first.is_alive())
        self.assertFalse(second.is_alive())
        self.assertEqual(errors, [])
        self.assertEqual(self.plugin.dispatch("info", {}),
                         {"state": "running", "topic": "/second/audio", "max_volume": 70})
        self.assertEqual([topic for topic, _ in self.nodes.core.subscriptions],
                         ["/second/audio"])
        self.plugin.dispatch("play", {})
        self.assertEqual([topic for topic, _ in self.nodes.core.subscriptions],
                         ["/second/audio"])
        self.send()
        self.assertEqual(len(self.nodes.speaker_pub.published), 1)

    def test_speaker_requests_best_effort_audio(self):
        create_subscription = self.nodes.core.create_subscription
        with patch.object(self.nodes.core, "create_subscription", wraps=create_subscription) as create:
            self.plugin.dispatch("start", {"input_topic": "/perception/tts/audio"})
        qos = create.call_args.args[3]
        self.assertEqual(qos.reliability, FakeQoSReliabilityPolicy.BEST_EFFORT)
        self.assertEqual(qos.depth, 5)

    def test_bridge_preserves_audio_qos_and_integer_defaults(self):
        import domain_bridge
        import rclpy
        from unittest.mock import MagicMock

        policies = types.SimpleNamespace(BEST_EFFORT="BEST_EFFORT", RELIABLE="RELIABLE")

        class AudioChunk:
            pass

        for msg_type, requested, expected in (
            (AudioChunk, FakeQoSProfile(5, policies.BEST_EFFORT), policies.BEST_EFFORT),
            (AudioChunk, 5, policies.BEST_EFFORT),
            (type("String", (), {}), 5, policies.RELIABLE),
        ):
            with self.subTest(expected=expected):
                context = MagicMock()
                domain_bridge._BridgeSubscription(
                    context, "/unused", 42, "/audio", msg_type, lambda msg: None, requested)
                args = context.Process.call_args.kwargs["args"]
                self.assertEqual(args[-1], 5)
                node = MagicMock()
                serialization = types.SimpleNamespace(serialize_message=bytes)
                with (patch.object(rclpy.qos, "ReliabilityPolicy", policies, create=True),
                      patch.object(sys.modules["rclpy.node"], "Node", return_value=node),
                      patch.object(rclpy, "init", create=True),
                      patch.object(rclpy, "ok", return_value=False, create=True),
                      patch.dict(sys.modules, {"rclpy.serialization": serialization,
                                               "audio_msgs.msg": types.SimpleNamespace(AudioChunk=AudioChunk)}),
                      patch.object(os.path, "isfile", return_value=False),
                      patch.dict(os.environ)):
                    domain_bridge._run_subscription(*args)
                qos = node.create_subscription.call_args.args[3]
                self.assertEqual(qos.depth, 5)
                self.assertEqual(qos.reliability, expected)

    def test_failed_start_reports_idle(self):
        self.plugin.dispatch("start", {"input_topic": "/tts/audio"})
        self.nodes._AudioPlayback = None
        with self.assertRaises(RuntimeError):
            self.plugin.dispatch("start", {"input_topic": "/other/audio"})
        self.assertEqual(self.plugin.dispatch("info", {})["state"], "idle")


if __name__ == "__main__":
    unittest.main()
