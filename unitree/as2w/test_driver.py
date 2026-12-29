"""No-hardware contract tests for the As2W driver cards.

Run with: python3 -m unittest unitree/as2w/test_driver.py
"""
import importlib.util
import json
import struct
import sys
import tempfile
import threading
import time
import types
import unittest
from unittest.mock import patch
from pathlib import Path


ROOT = Path(__file__).parent
# Driver images place ``common`` beside the card modules.  Mirror that import
# layout when this file is run directly from the unitree subdirectory.
sys.path.insert(0, str(ROOT.parents[1]))


def _load(name, path):
    spec = importlib.util.spec_from_file_location(name, path)
    module = importlib.util.module_from_spec(spec)
    sys.modules[name] = module
    spec.loader.exec_module(module)
    return module


def _install_device_stubs():
    yaml_module = types.ModuleType("yaml")
    yaml_module.safe_load = lambda _value: {}
    sys.modules.setdefault("yaml", yaml_module)
    std_msgs = types.ModuleType("std_msgs.msg")
    std_msgs.String = type("String", (), {})
    std_msgs.UInt8MultiArray = type("UInt8MultiArray", (), {})
    sys.modules["std_msgs"] = types.ModuleType("std_msgs")
    sys.modules["std_msgs.msg"] = std_msgs
    rclpy = types.ModuleType("rclpy")
    rclpy_node = types.ModuleType("rclpy.node")
    class Node:
        def __init__(self, *_args, **_kwargs): pass
    rclpy_node.Node = Node
    rclpy.node = rclpy_node
    sys.modules["rclpy"] = rclpy
    sys.modules["rclpy.node"] = rclpy_node
    groups = types.ModuleType("rclpy.callback_groups")
    groups.MutuallyExclusiveCallbackGroup = object
    sys.modules["rclpy.callback_groups"] = groups
    rclpy_executors = types.ModuleType("rclpy.executors")
    rclpy_executors.MultiThreadedExecutor = type("MultiThreadedExecutor", (), {})
    rclpy.executors = rclpy_executors
    sys.modules["rclpy.executors"] = rclpy_executors
    qos = types.ModuleType("rclpy.qos")
    qos.DurabilityPolicy = types.SimpleNamespace(VOLATILE=1)
    qos.HistoryPolicy = types.SimpleNamespace(KEEP_LAST=1)
    qos.ReliabilityPolicy = types.SimpleNamespace(BEST_EFFORT=1)
    qos.QoSProfile = lambda **kwargs: kwargs
    qos.qos_profile_sensor_data = 1
    sys.modules["rclpy.qos"] = qos
    audio_msgs = types.ModuleType("audio_msgs.msg")
    audio_msgs.AudioChunk = type("AudioChunk", (), {})
    sys.modules["audio_msgs"] = types.ModuleType("audio_msgs")
    sys.modules["audio_msgs.msg"] = audio_msgs
    sensor_msgs = types.ModuleType("sensor_msgs.msg")
    sensor_msgs.CompressedImage = type("CompressedImage", (), {})
    sys.modules["sensor_msgs"] = types.ModuleType("sensor_msgs")
    sys.modules["sensor_msgs.msg"] = sensor_msgs
    for name in ("unitree_sdk2py", "unitree_sdk2py.core", "unitree_sdk2py.idl",
                 "unitree_sdk2py.idl.unitree_go", "unitree_sdk2py.idl.unitree_go.msg",
                 "unitree_sdk2py.idl.sensor_msgs", "unitree_sdk2py.idl.sensor_msgs.msg",
                 "unitree_sdk2py.idl.std_msgs", "unitree_sdk2py.idl.std_msgs.msg",
                 "unitree_sdk2py.idl.unitree_hg", "unitree_sdk2py.idl.unitree_hg.msg"):
        sys.modules.setdefault(name, types.ModuleType(name))
    channel = types.ModuleType("unitree_sdk2py.core.channel")
    channel.ChannelSubscriber = type("ChannelSubscriber", (), {})
    channel.ChannelFactoryInitialize = lambda *_args, **_kwargs: None
    sys.modules["unitree_sdk2py.core.channel"] = channel
    dds = types.ModuleType("unitree_sdk2py.idl.unitree_go.msg.dds_")
    dds.SportModeState_ = type("SportModeState_", (), {})
    sys.modules["unitree_sdk2py.idl.unitree_go.msg.dds_"] = dds
    sensor_dds = types.ModuleType("unitree_sdk2py.idl.sensor_msgs.msg.dds_")
    sensor_dds.PointCloud2_ = type("PointCloud2_", (), {})
    sys.modules["unitree_sdk2py.idl.sensor_msgs.msg.dds_"] = sensor_dds
    std_dds = types.ModuleType("unitree_sdk2py.idl.std_msgs.msg.dds_")
    std_dds.String_ = type("String_", (), {})
    sys.modules["unitree_sdk2py.idl.std_msgs.msg.dds_"] = std_dds
    hg_dds = types.ModuleType("unitree_sdk2py.idl.unitree_hg.msg.dds_")
    hg_dds.LowState_ = type("LowState_", (), {})
    hg_dds.BmsState_ = type("BmsState_", (), {})
    sys.modules["unitree_sdk2py.idl.unitree_hg.msg.dds_"] = hg_dds
    rpc_proxy = types.ModuleType("rpc_proxy")
    rpc_proxy.RpcProxy = type("RpcProxy", (), {})
    sys.modules["rpc_proxy"] = rpc_proxy


class _Proxy:
    def __init__(self):
        self.moves = []
        self.stops = 0
        self.state = "AI_STAND_UP"
        self.balance_stands = 0
        self.body_heights = []

    def GetState(self):
        return 0, {"fsm_name": self.state}

    def Move(self, *args):
        self.moves.append(args)
        return 0

    def StopMove(self):
        self.stops += 1
        self.state = "AI_STAND_UP"
        return 0

    def BalanceStand(self):
        self.balance_stands += 1
        self.state = "AI_BALANCE_STAND"
        return 0

    def StandDown(self):
        self.state = "AI_STAND_DOWN"
        return 0

    def BodyHeight(self, height):
        self.body_heights.append(height)
        return 0

    def Damp(self):
        return 0

    def RecoveryStand(self):
        self.state = "AI_RECOVERY_STAND"
        return 0


class TestDriverContracts(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        _install_device_stubs()
        cls.camera_specs = _load("camera_specs", ROOT / "camera_specs.py")
        cls.device = _load("unitree.as2w.device", ROOT / "device.py")
        cls.multimedia = _load("as2w_multimedia_under_test", ROOT / "multimedia.py")
        cls.vision = _load("as2w_vision_capture_under_test", ROOT / "vision_capture.py")
        cls.spatial = _load("as2w_spatial_under_test", ROOT / "controlled_spatial.py")
        cls.mapping = _load("as2w_slam_mapping_under_test", ROOT / "slam_mapping.py")
        cls.loco_servo = _load(
            "unitree.as2w.loco_servo", ROOT / "loco_servo.py")
        cls.main = _load("as2w_main_under_test", ROOT / "main.py")

    @staticmethod
    def _interface(name, ipv4, *, up=True, wireless=False, virtual=False):
        return {"name": name, "ipv4": ipv4, "up": up,
                "wireless": wireless, "virtual": virtual}

    def test_interface_resolver_prefers_cli_over_environment_and_config(self):
        with patch.object(self.main.sys, "argv", ["main.py", "eno9"]), \
                patch.dict(self.main.os.environ, {"NETWORK_INTERFACE": "eno8"}, clear=True), \
                patch.object(self.main, "_network_interfaces", side_effect=AssertionError("must not scan")):
            self.assertEqual("eno9", self.main.resolve_robot_interface({"robot_interface": "eno7"}))

    def test_interface_resolver_uses_environment_override(self):
        with patch.object(self.main.sys, "argv", ["main.py"]), \
                patch.dict(self.main.os.environ, {"NETWORK_INTERFACE": "eno8"}, clear=True), \
                patch.object(self.main, "_network_interfaces", side_effect=AssertionError("must not scan")):
            self.assertEqual("eno8", self.main.resolve_robot_interface({"robot_interface": "eno7"}))

    def test_interface_resolver_uses_explicit_config(self):
        with patch.object(self.main.sys, "argv", ["main.py"]), \
                patch.dict(self.main.os.environ, {}, clear=True), \
                patch.object(self.main, "_network_interfaces", side_effect=AssertionError("must not scan")):
            self.assertEqual("eno7", self.main.resolve_robot_interface({"robot_interface": "eno7"}))

    def test_interface_resolver_auto_selects_unique_unitree_wired_interface(self):
        interfaces = [
            self._interface("wlP1p1s0", "10.100.128.225", wireless=True),
            self._interface("eno1", "192.168.123.222"),
        ]
        with patch.object(self.main.sys, "argv", ["main.py"]), \
                patch.dict(self.main.os.environ, {}, clear=True), \
                patch.object(self.main, "_network_interfaces", return_value=interfaces):
            self.assertEqual("eno1", self.main.resolve_robot_interface({"robot_interface": "auto"}))

    def test_interface_resolver_never_selects_wifi_or_office_network(self):
        interfaces = [
            self._interface("wlan0", "192.168.123.50", wireless=True),
            self._interface("eno1", "10.100.128.225"),
        ]
        with patch.object(self.main.sys, "argv", ["main.py"]), \
                patch.dict(self.main.os.environ, {"NETWORK_INTERFACE": "auto"}, clear=True), \
                patch.object(self.main, "_network_interfaces", return_value=interfaces):
            self.assertIsNone(self.main.resolve_robot_interface({"robot_interface": "eno7"}))

    def test_interface_resolver_rejects_down_and_virtual_candidates(self):
        interfaces = [
            self._interface("eno1", "192.168.123.222", up=False),
            self._interface("docker0", "192.168.123.1", virtual=True),
            self._interface("veth123", "192.168.123.2", virtual=True),
        ]
        with patch.object(self.main.sys, "argv", ["main.py", "auto"]), \
                patch.dict(self.main.os.environ, {"NETWORK_INTERFACE": "eno8"}, clear=True), \
                patch.object(self.main, "_network_interfaces", return_value=interfaces):
            self.assertIsNone(self.main.resolve_robot_interface({"robot_interface": "eno7"}))

    def test_empty_positional_interface_uses_environment_override(self):
        with patch.object(self.main.sys, "argv", ["main.py", ""]), \
                patch.dict(self.main.os.environ, {"NETWORK_INTERFACE": "eno8"}, clear=True), \
                patch.object(self.main, "_network_interfaces", side_effect=AssertionError("must not scan")):
            self.assertEqual("eno8", self.main.resolve_robot_interface(
                {"robot_interface": "eno7"}))

    def test_interface_resolver_requires_override_for_multiple_candidates(self):
        interfaces = [
            self._interface("eno1", "192.168.123.222"),
            self._interface("enp2s0", "192.168.123.223"),
        ]
        with patch.object(self.main.sys, "argv", ["main.py"]), \
                patch.dict(self.main.os.environ, {}, clear=True), \
                patch.object(self.main, "_network_interfaces", return_value=interfaces):
            self.assertIsNone(self.main.resolve_robot_interface({"robot_interface": "auto"}))

    def test_interface_resolver_degrades_when_interface_scan_fails(self):
        with patch.object(self.main.sys, "argv", ["main.py"]), \
                patch.dict(self.main.os.environ, {}, clear=True), \
                patch.object(self.main, "_network_interfaces", side_effect=OSError("ioctl unavailable")):
            self.assertIsNone(self.main.resolve_robot_interface({"robot_interface": "auto"}))

    def test_deployment_exposes_safe_robot_interface_override(self):
        service = (ROOT / "deploy" / "service.yml").read_text()
        dockerfile = (ROOT / "Dockerfile").read_text()
        config = (ROOT / "config.yaml").read_text()
        self.assertIn("NETWORK_INTERFACE=${NETWORK_INTERFACE:-auto}", service)
        self.assertIn("robot_interface: auto", config)
        self.assertIn("exec python3 /work/main.py", dockerfile)
        self.assertNotIn("${NETWORK_INTERFACE", dockerfile)

    def test_loco_rejects_malformed_or_non_finite_numbers(self):
        class GuardProxy(_Proxy):
            def __getattr__(self, name):
                if name in {"Euler", "BodyHeight", "BodyPosition"}:
                    return lambda *_args: self.moves.append((name, _args)) or 0
                raise AttributeError(name)

        cases = [
            ("move", {"vx": "not-a-number"}, "vx"),
            ("move", {"vx": float("nan")}, "vx"),
            ("move", {"vy": float("inf")}, "vy"),
            ("move", {"duration": "1"}, "duration"),
            ("move", {"duration": False}, "duration"),
            ("body_height", {"height": True}, "height"),
            ("body_position", {"z": float("-inf")}, "z"),
        ]
        for action, arguments, field in cases:
            with self.subTest(action=action, arguments=arguments):
                proxy = GuardProxy()
                plugin = self.device.LocoPlugin({}, "test", None, proxy)
                result = plugin.dispatch(action, arguments)
                self.assertEqual("INVALID_ARGUMENT", result["code"])
                self.assertEqual(field, result["field"])
                self.assertFalse(result["accepted"])
                self.assertEqual([], proxy.moves)

    def test_loco_rejects_non_boolean_switch_flags(self):
        plugin = self.device.LocoPlugin({}, "test", None, _Proxy())
        result = plugin.dispatch("auto_recovery", {"flag": "false"})
        self.assertEqual("INVALID_ARGUMENT", result["code"])
        self.assertEqual("flag", result["field"])

    def test_mcp_argument_default_preserves_falsey_wrong_types(self):
        self.assertEqual({}, self.main._tool_call_arguments({}))
        self.assertEqual({}, self.main._tool_call_arguments(
            {"arguments": None}))
        for value in ([], False, 0, ""):
            with self.subTest(value=value):
                self.assertIs(value, self.main._tool_call_arguments(
                    {"arguments": value}))

    def test_card_stop_cancels_continuous_move(self):
        proxy = _Proxy()
        plugin = self.device.LocoPlugin({}, "test", None, proxy)
        with patch.object(self.device, "_acp_notify") as notify:
            result = plugin.dispatch("move", {"vx": 0.1, "vy": 0, "vyaw": 0, "duration": -1})
            self.assertEqual("running", result["status"])
            stopped = plugin.dispatch("stop", {})
            for _ in range(50):
                if notify.called:
                    break
                __import__("time").sleep(0.01)
        self.assertEqual("idle", stopped["state"])
        self.assertGreaterEqual(proxy.stops, 1)
        self.assertIsNone(plugin._stop)

    def test_loco_moves_directly_from_as2_ai_stand_up(self):
        proxy = _Proxy()
        plugin = self.device.LocoPlugin({}, "test", None, proxy)
        result = plugin.dispatch("move", {"vx": 0.2, "vy": 0, "vyaw": 0})
        self.assertEqual(0, result["ret"])
        self.assertEqual("AI_STAND_UP", result["current_state"])
        self.assertEqual(0, proxy.balance_stands)
        self.assertEqual([(0.2, 0, 0)], proxy.moves)

    def test_loco_converts_public_yaw_degrees_to_sdk_radians(self):
        proxy = _Proxy()
        plugin = self.device.LocoPlugin({}, "test", None, proxy)
        result = plugin.dispatch(
            "move", {"vx": 0, "vy": 0, "vyaw": 90})
        self.assertEqual(90, result["vyaw"])
        self.assertAlmostEqual(__import__("math").pi / 2,
                               result["vyaw_sdk_rad"])
        self.assertAlmostEqual(__import__("math").pi / 2,
                               proxy.moves[-1][2])

    def test_loco_body_height_is_absolute_and_requires_standing(self):
        proxy = _Proxy()
        plugin = self.device.LocoPlugin({}, "test", None, proxy)

        height_schema = plugin.get_tool()["inputSchema"]["properties"]["height"]
        self.assertEqual(0.17, height_schema["minimum"])
        self.assertEqual(0.50, height_schema["maximum"])
        self.assertEqual(0.01, height_schema["multipleOf"])

        result = plugin.dispatch("body_height", {"height": 0.35})
        self.assertTrue(result["accepted"])
        self.assertEqual(0.35, result["sdk_height_m"])
        self.assertEqual([0.35], proxy.body_heights)

        for height in (0.16, 0.51):
            with self.subTest(height=height):
                rejected = plugin.dispatch("body_height", {"height": height})
                self.assertFalse(rejected["accepted"])
        proxy.state = "AI_STAND_DOWN"
        rejected = plugin.dispatch("body_height", {"height": 0.3})
        self.assertFalse(rejected["accepted"])
        self.assertEqual([0.35], proxy.body_heights)

    def test_loco_retries_move_after_stand_up_rejects_first_velocity(self):
        class _NeedsBalanceProxy(_Proxy):
            def Move(self, *args):
                self.moves.append(args)
                return -1 if len(self.moves) == 1 else 0

        proxy = _NeedsBalanceProxy()
        plugin = self.device.LocoPlugin({}, "test", None, proxy)
        with patch.object(self.device, "_acp_notify") as notify:
            result = plugin.dispatch("move", {
                "vx": 0.2, "vy": 0, "vyaw": 0, "duration": 0.02})
            self.assertTrue(result["accepted"])
            self.assertEqual("balance_stand", result["transition"])
            action_id = result["action_id"]
            for _ in range(100):
                if any(call.args[0] == action_id for call in notify.call_args_list):
                    break
                __import__("time").sleep(0.01)
        self.assertEqual(1, proxy.balance_stands)
        self.assertTrue(any(
            call.args[0] == action_id and call.args[1] == "completed"
            for call in notify.call_args_list))
        plugin.stop()

    def test_stop_move_returns_before_blocking_rpc_and_completes_via_acp(self):
        entered = __import__("threading").Event()
        release = __import__("threading").Event()

        class _BlockingStopProxy(_Proxy):
            def StopMove(self):
                entered.set()
                release.wait(1)
                return super().StopMove()

        proxy = _BlockingStopProxy()
        plugin = self.device.LocoPlugin({}, "test", None, proxy)
        with patch.object(self.device, "_acp_notify") as notify:
            started = __import__("time").monotonic()
            result = plugin.dispatch("stop_move", {})
            elapsed = __import__("time").monotonic() - started
            self.assertTrue(result["accepted"])
            self.assertEqual("stopping", result["status"])
            self.assertLess(elapsed, 0.2)
            self.assertTrue(entered.wait(1))
            release.set()
            for _ in range(100):
                if notify.called:
                    break
                __import__("time").sleep(0.01)
        self.assertTrue(notify.called)
        self.assertEqual("completed", notify.call_args.args[1])

    def test_loco_recognizes_as2_ai_walking_and_down_states(self):
        proxy = _Proxy()
        plugin = self.device.LocoPlugin({}, "test", None, proxy)
        proxy.state = "AI_FREE_WALK"
        with patch.object(self.device, "_acp_notify") as notify:
            walking = plugin.dispatch("stand_down", {})
            for _ in range(100):
                if notify.called:
                    break
                __import__("time").sleep(0.01)
        self.assertTrue(walking["accepted"])
        self.assertEqual("stop_move_then_stand_down", walking["transition"])
        self.assertGreaterEqual(proxy.stops, 1)
        self.assertEqual("AI_STAND_DOWN", proxy.state)
        self.assertTrue(any(
            call.args[0] == walking["action_id"] and
            call.args[1] == "completed"
            for call in notify.call_args_list))
        proxy.state = "AI_STAND_DOWN"
        down = plugin.dispatch("move", {"vx": 0.2, "vy": 0, "vyaw": 0})
        self.assertEqual(-1, down["ret"])
        self.assertIn("stand_up", down["suggested_actions"])

    def test_recovery_stand_accepts_as2_ai_fall_state(self):
        proxy = _Proxy()
        proxy.state = "AI_FALL"
        plugin = self.device.LocoPlugin({}, "test", None, proxy)
        with patch.object(self.device, "_acp_notify") as notify:
            result = plugin.dispatch("recovery_stand", {})
            for _ in range(50):
                if notify.called:
                    break
                __import__("time").sleep(0.01)
        self.assertTrue(result["accepted"])
        self.assertEqual(0, result["ret"])

    def test_timed_move_reports_acp_completion(self):
        proxy = _Proxy()
        plugin = self.device.LocoPlugin({}, "test", None, proxy)
        with patch.object(self.device, "_acp_notify") as notify:
            result = plugin.dispatch("move", {
                "vx": 0.2, "vy": 0, "vyaw": 0, "duration": 0.02})
            action_id = result["action_id"]
            for _ in range(100):
                if any(call.args[0] == action_id for call in notify.call_args_list):
                    break
                __import__("time").sleep(0.01)
        matching = [call for call in notify.call_args_list
                    if call.args[0] == action_id]
        self.assertTrue(matching)
        self.assertEqual("completed", matching[-1].args[1])
        self.assertEqual(0, matching[-1].args[2]["ret"])

    def test_state_callbacks_keep_only_the_newest_sample(self):
        node = self.device._StateNode.__new__(self.device._StateNode)
        node._latest_lock = __import__("threading").Lock()
        node._latest_low = None
        node._low_generation = 0
        node._publisher_thread = object()
        first = types.SimpleNamespace(marker="first")
        second = types.SimpleNamespace(marker="second")
        with patch.object(node, "_publish_low") as publish:
            node._on_low(first)
            node._on_low(second)
        self.assertIs(second, node._latest_low)
        self.assertEqual(2, node._low_generation)
        publish.assert_not_called()

    def test_led_clamps_color_and_uses_isolated_audio_rpc(self):
        calls = []
        proxy = types.SimpleNamespace(
            Audio_LedControl=lambda *args: calls.append(args) or 0)
        plugin = self.device.LedPlugin({}, "test", None, proxy)
        result = plugin.dispatch(
            "set_color", {"red": 300, "green": -2, "blue": 18})
        self.assertEqual([255, 0, 18], result["color"])
        self.assertIn((255, 0, 18), calls)
        plugin.stop()

    def test_led_defaults_empty_color_fields_and_black_to_off(self):
        calls = []
        proxy = types.SimpleNamespace(
            Audio_LedControl=lambda *args: calls.append(args) or 0)
        plugin = self.device.LedPlugin({}, "test", None, proxy)
        properties = plugin.get_tool()["inputSchema"]["properties"]
        self.assertEqual(
            [0, 0, 0],
            [properties[key]["default"] for key in ("red", "green", "blue")])

        for arguments in (
                {},
                {"red": "", "green": 0, "blue": 0},
                {"red": 0, "green": None, "blue": 0}):
            with self.subTest(arguments=arguments):
                result = plugin.dispatch("set_color", arguments)
                self.assertEqual(0, result["ret"])
                self.assertEqual("off", result["action"])
                self.assertEqual([0, 0, 0], result["color"])
        self.assertEqual([(0, 0, 0)] * 3, calls[:3])
        self.assertEqual([0, 0, 0], plugin._color)
        self.assertIsNotNone(plugin._keepalive_thread)
        plugin.stop()

    def test_led_off_keeps_refreshing_black(self):
        calls = []
        proxy = types.SimpleNamespace(
            Audio_LedControl=lambda *args: calls.append(args) or 0)
        plugin = self.device.LedPlugin({}, "test", None, proxy)
        result = plugin.dispatch("off", {})
        self.assertEqual([0, 0, 0], result["color"])
        self.assertIn((0, 0, 0), calls)
        self.assertIsNotNone(plugin._keepalive_thread)
        self.assertTrue(plugin._keepalive_thread.is_alive())
        plugin.stop()

    def test_led_keepalive_interval_is_half_a_second(self):
        self.assertEqual(0.5, self.device.LedPlugin.KEEPALIVE_INTERVAL_S)

    def test_navi_rpc_brake_reaches_worker_before_blocked_posture_read_finishes(self):
        import queue
        rpc = _load("as2w_rpc_isolation", ROOT / "rpc_proxy.py")
        entered, release, brake = threading.Event(), threading.Event(), threading.Event()
        calls = []

        class Client:
            def Init(self): pass
            def SetTimeout(self, timeout): self.timeout = timeout
            def GetState(self, state):
                calls.append(("read", self))
                if len(calls) > 2:
                    entered.set()
                    release.wait(3)
                state["fsm_name"] = "AI_STAND_UP"
                return 0
            def Move(self, *_):
                calls.append(("move", self))
                return 0
            def StopMove(self):
                calls.append(("stop", self))
                brake.set()
                return 0

        modules = {
            "unitree_sdk2py.core.channel": types.SimpleNamespace(ChannelFactoryInitialize=lambda *_: None),
            "unitree_sdk2py.as2.sport.sport_client": types.SimpleNamespace(SportClient=Client),
            "unitree_sdk2py.a2.audio.audio_client": types.SimpleNamespace(AudioClient=Client),
        }
        # Run the real channel, dispatcher and workers with local queues.
        ctx = types.SimpleNamespace(Queue=queue.Queue, Process=threading.Thread)
        with patch.dict(sys.modules, modules), patch.object(rpc, "_install_logsafe"), \
                patch.object(rpc.multiprocessing, "get_context", return_value=ctx):
            proxy = rpc.RpcProxy()
            try:
                s, _ = self._started_servo(proxy)
                now = [1000]
                s._sink._clock = lambda: now[0]
                s._on_message(self._velocity_message(ttl_ms=200))
                reader = threading.Thread(target=s._on_message, args=(self._velocity_message(2),))
                reader.start()
                self.assertTrue(entered.wait(1))
                now[0] += 201
                timer = threading.Thread(target=s._tick)
                timer.start()
                try:
                    self.assertTrue(brake.wait(.6), "brake was queued behind GetState")
                    self.assertFalse(release.is_set())
                finally:
                    release.set()
                    timer.join(2)
                    reader.join(2)
                self.assertEqual(["read", "read", "move", "read", "stop"], [k for k, _ in calls])
                self.assertIs(calls[2][1], calls[4][1])
                self.assertIsNot(calls[3][1], calls[4][1])
                timing = s.dispatch("info", {})["timing"]
                self.assertTrue(timing["servo_state_isolated"])
                self.assertEqual(200, timing["servo_state_timeout_ms"])
                self.assertEqual(100, timing["servo_state_sdk_timeout_ms"])
                self.assertEqual(.1, calls[3][1].timeout)
                self.assertEqual(5., calls[4][1].timeout)
                self.assertIsNone(timing["stop_latency_upper_bound_ms"])
                self.assertEqual(1, s.dispatch("info", {})["dropped_window_changes"])
                self.assertEqual(3104, proxy.open_servo_reader().call("Move", 1, 0, 0))
                # A fresh frame with the read worker still unavailable must
                # not fall back to the motion channel or send another Move.
                proxy._servo_state._pending_read = 999
                s._on_message(self._velocity_message(3))
                self.assertEqual("REFUSED", s.dispatch("info", {})["last"]["verdict"])
                self.assertEqual(5, len(calls))
            finally:
                release.set()
                proxy.stop()
            for channel in (proxy._sport, proxy._audio_led, proxy._servo_state):
                self.assertFalse(channel._process.is_alive())

    def test_navi_rpc_sdk_timeout_removes_only_the_expired_request(self):
        # Use the bundled Future and queue. No DDS transport or robot needed.
        sdk = ROOT / "unitree_sdk2py"
        with patch.dict(sys.modules, {
                "test_as2w_sdk.idl.unitree_api.msg.dds_": types.SimpleNamespace(Response_=object)}):
            _load("test_as2w_sdk.utils.future", sdk / "utils/future.py")
            rpc = _load("test_as2w_sdk.rpc.request_future", sdk / "rpc/request_future.py")
            pending = rpc.RequestFutureQueue()
            active = rpc.RequestFuture()
            pending.Set(101, active)
            for key in range(100):
                future = rpc.RequestFuture()
                pending.Set(key, future)
                self.assertEqual(rpc.FutureResult.FUTUTE_ERR_TIMEOUT, future.GetResult(.0001).code)
                pending.Remove(key)
                pending.Remove(key)
            self.assertEqual(0, sum(pending.Get(i) is not None for i in range(100)))
            self.assertIs(active, pending.Get(101))
            self.assertIsNone(pending.Get(101))

    def test_navi_rpc_read_timeout_has_no_backlog_or_fallback_to_motion_channel(self):
        import queue
        rpc = _load("as2w_rpc_timeout", ROOT / "rpc_proxy.py")
        ctx = types.SimpleNamespace(Queue=queue.Queue, Process=threading.Thread)
        def delayed(commands, results, interface, kind):
            results.put({"ready": True})
        with patch.object(rpc, "_serve", side_effect=delayed), \
                patch.object(rpc.multiprocessing, "get_context", return_value=ctx):
            proxy = rpc.RpcProxy()
            try:
                channel = proxy.open_servo_reader()
                channel._timeout = .005
                self.assertEqual((3104, {}), channel.call("GetState"))
                for _ in range(10):
                    self.assertEqual((3104, {}), channel.call("GetState"))
                self.assertEqual(1, channel._commands.qsize())
                channel._results.put({"request_id": 1, "result": (0, {"fsm_name": "AI_STAND_UP"})})
                channel._results.put({"request_id": 2, "result": (0, {"fsm_name": "AI_FALL"})})
                self.assertEqual((0, {"fsm_name": "AI_FALL"}), channel.call("GetState"))
                channel._startup_error = "unavailable"
                s = self.loco_servo.LocoServoPlugin({}, "test", object(), proxy)
                self.assertEqual("error", s.dispatch("start", {"input_topic": "/cmd"})["state"])
                self.assertTrue(proxy._sport._commands.empty())
            finally:
                proxy.stop()

    def test_rpc_channel_ignores_late_timed_out_results(self):
        rpc = _load("as2w_rpc_under_test", ROOT / "rpc_proxy.py")
        channel = rpc._RpcChannel.__new__(rpc._RpcChannel)
        channel._startup_error = None
        channel._lock = __import__("threading").Lock()
        channel._timeout = 0.05
        channel._next_request_id = 1
        channel._last_error = {}
        import queue
        channel._commands = queue.Queue()
        channel._results = queue.Queue()
        channel._results.put({"request_id": 1, "result": "late"})
        channel._results.put({"request_id": 2, "result": "current"})
        self.assertEqual("current", channel.call("Ping"))

    def test_special_actions_are_schema_marked_and_confirmed(self):
        proxy = _Proxy()
        plugin = self.device.SpecialMotionPlugin({}, "test", None, proxy)
        schema = plugin.get_tool()["inputSchema"]
        self.assertEqual("special_motion", plugin.get_tool()["name"])
        self.assertTrue(schema["x-is-dangerous"])
        self.assertEqual(
            {"front_flip", "back_flip", "handstand", "biped_stand"},
            set(schema["x-completion"]["actions"]),
        )
        self.assertEqual(45, schema["x-completion"]["timeout"])
        self.assertIn("confirm", schema["x-action-params"]["front_flip"]["params"])
        self.assertIn("error", plugin.dispatch("front_flip", {}))

    def test_special_motion_refuses_non_standing_state(self):
        proxy = _Proxy()
        proxy.state = "AI_STAND_DOWN"
        plugin = self.device.SpecialMotionPlugin({}, "test", None, proxy)
        result = plugin.dispatch("front_flip", {"confirm": True})
        self.assertEqual(-1, result["ret"])
        self.assertFalse(result["accepted"])
        self.assertIn("standing", result["reason"])

    def test_special_motion_requires_literal_boolean_confirmation(self):
        proxy = types.SimpleNamespace(
            FrontFlip=lambda: 0,
            GetState=lambda: (0, {"fsm_name": "AI_BALANCE_STAND"}))
        plugin = self.device.SpecialMotionPlugin({}, "test", None, proxy)

        for confirm in (None, False, "false", "true", 0, 1, {}, []):
            with self.subTest(confirm=confirm):
                result = plugin.dispatch("front_flip", {"confirm": confirm})
                self.assertFalse(result["ok"])
                self.assertEqual("INVALID_ARGUMENT", result["code"])

        completed = __import__("threading").Event()
        with patch.object(
                self.device, "_acp_notify",
                side_effect=lambda *_args, **_kwargs: completed.set()):
            result = plugin.dispatch("front_flip", {"confirm": True})
            self.assertTrue(result["accepted"])
            self.assertFalse(completed.wait(0.05))
            plugin.response_sent(result["action_id"])
            self.assertTrue(completed.wait(1))

    def test_special_motion_stop_exits_sustained_posture(self):
        calls = []
        proxy = types.SimpleNamespace(
            HandStand=lambda flag: calls.append(("handstand", flag)) or 0,
            BipedStand=lambda flag: calls.append(("biped_stand", flag)) or 0,
            GetState=lambda: (0, {"fsm_name": "AI_BALANCE_STAND"}),
        )
        plugin = self.device.SpecialMotionPlugin({}, "test", None, proxy)
        completed = __import__("threading").Event()
        with patch.object(self.device, "_acp_notify", side_effect=lambda *_args, **_kwargs: completed.set()):
            result = plugin.dispatch("handstand", {"confirm": True, "enter": True})
            self.assertTrue(result["action_id"].startswith("as2w_special_motion_"))
            plugin.response_sent(result["action_id"])
            self.assertTrue(completed.wait(1))
        self.assertEqual("handstand", plugin._active_posture)
        self.assertEqual("idle", plugin.dispatch("stop", {})["state"])
        self.assertEqual([("handstand", 1), ("handstand", 0)], calls)

    def test_special_motion_stop_cancels_inflight_posture_enter(self):
        for action, method_name in (
                ("handstand", "HandStand"),
                ("biped_stand", "BipedStand")):
            with self.subTest(action=action):
                entered = __import__("threading").Event()
                release = __import__("threading").Event()
                exited = __import__("threading").Event()
                notified = []
                calls = []

                def posture(flag):
                    calls.append(flag)
                    if flag:
                        entered.set()
                        release.wait(1)
                    else:
                        exited.set()
                    return 0

                proxy = types.SimpleNamespace(
                    **{method_name: posture},
                    GetState=lambda: (0, {"fsm_name": "AI_BALANCE_STAND"}))
                plugin = self.device.SpecialMotionPlugin(
                    {}, "test", None, proxy)
                with patch.object(
                        self.device, "_acp_notify",
                        side_effect=lambda *args, **kwargs:
                        notified.append((args, kwargs))):
                    result = plugin.dispatch(
                        action, {"confirm": True, "enter": True})
                    self.assertTrue(entered.wait(1))
                    plugin.response_sent(result["action_id"])

                    stopped = plugin.dispatch("stop", {})
                    self.assertEqual("idle", stopped["state"])
                    self.assertEqual([1], calls)

                    release.set()
                    self.assertTrue(exited.wait(1))
                    for _ in range(100):
                        if notified:
                            break
                        __import__("time").sleep(.01)

                self.assertEqual([1, 0], calls)
                self.assertIsNone(plugin._active_posture)
                self.assertEqual(1, len(notified))
                args, kwargs = notified[0]
                self.assertEqual(result["action_id"], args[0])
                self.assertEqual("cancelled", args[1])
                self.assertTrue(args[2]["cancelled"])
                self.assertEqual(0, args[2]["cancel_ret"])
                self.assertEqual("special_motion", kwargs["tool"])

    def test_special_motion_returns_immediately_and_reports_acp_completion(self):
        entered = __import__("threading").Event()
        release = __import__("threading").Event()
        notified = []

        def front_flip():
            entered.set()
            release.wait(1)
            return 0

        proxy = types.SimpleNamespace(
            FrontFlip=front_flip,
            GetState=lambda: (0, {"fsm_name": "AI_BALANCE_STAND"}))
        plugin = self.device.SpecialMotionPlugin({}, "test", None, proxy)
        with patch.object(
                self.device, "_acp_notify",
                side_effect=lambda *args, **kwargs: notified.append((args, kwargs))):
            result = plugin.dispatch("front_flip", {"confirm": True})
            self.assertTrue(result["accepted"])
            self.assertEqual("running", result["status"])
            self.assertTrue(result["queued"])
            self.assertTrue(result["action_id"].startswith("as2w_special_motion_"))
            self.assertTrue(entered.wait(1))
            self.assertEqual([], notified)
            self.assertIn("error", plugin.dispatch("back_flip", {"confirm": True}))
            release.set()
            __import__("time").sleep(.05)
            self.assertEqual([], notified)
            plugin.response_sent(result["action_id"])
            for _ in range(100):
                if notified:
                    break
                __import__("time").sleep(.01)

        self.assertEqual(1, len(notified))
        args, kwargs = notified[0]
        self.assertEqual(result["action_id"], args[0])
        self.assertEqual("completed", args[1])
        self.assertEqual(0, args[2]["ret"])
        self.assertEqual("sport_client_rpc_accepted",
                         args[2]["completion_scope"])
        self.assertEqual("special_motion", kwargs["tool"])

    def test_special_motion_exception_reports_error_and_releases_slot(self):
        notified = []
        completed = __import__("threading").Event()

        def fail():
            raise RuntimeError("motion failed")

        proxy = types.SimpleNamespace(
            FrontFlip=fail,
            GetState=lambda: (0, {"fsm_name": "AI_BALANCE_STAND"}))
        plugin = self.device.SpecialMotionPlugin({}, "test", None, proxy)
        with patch.object(
                self.device, "_acp_notify",
                side_effect=lambda *args, **kwargs: (notified.append((args, kwargs)), completed.set())):
            first = plugin.dispatch("front_flip", {"confirm": True})
            self.assertFalse(completed.wait(.05))
            plugin.response_sent(first["action_id"])
            self.assertTrue(completed.wait(1))
            self.assertEqual(first["action_id"], notified[0][0][0])
            self.assertEqual("error", notified[0][0][1])
            self.assertIn("RuntimeError", notified[0][0][2]["error"])

            proxy.FrontFlip = lambda: 0
            completed.clear()
            second = plugin.dispatch("front_flip", {"confirm": True})
            self.assertTrue(second["accepted"])
            self.assertNotEqual(first["action_id"], second["action_id"])
            plugin.response_sent(second["action_id"])
            self.assertTrue(completed.wait(1))
            self.assertEqual("completed", notified[1][0][1])

    def test_bundle_forwards_action_response_to_async_plugin(self):
        seen = []
        plugin = types.SimpleNamespace(
            response_sent=lambda action_id: seen.append(action_id))
        bundle = self.main.Bundle.__new__(self.main.Bundle)
        bundle.plugins = [object(), plugin]
        bundle.action_response_sent("as2w_special_motion_test")
        self.assertEqual(["as2w_special_motion_test"], seen)

    def test_tools_call_notifies_action_only_after_http_response(self):
        import io

        order = []
        action_id = "vision_capture_record_video_test"

        def call(name, arguments):
            self.assertEqual("vision_capture", name)
            self.assertEqual(
                {"action": "record_video", "duration_s": 5}, arguments)
            return {"ok": True, "action_id": action_id}

        def action_response_sent(received_action_id):
            order.append(("notified", received_action_id))

        bundle = types.SimpleNamespace(
            call=call, action_response_sent=action_response_sent)
        handler_class = self.main.handler(bundle)
        request_body = json.dumps({
            "jsonrpc": "2.0", "id": 7,
            "method": "tools/call",
            "params": {
                "name": "vision_capture",
                "arguments": {
                    "action": "record_video", "duration_s": 5},
            },
        }).encode()
        request_handler = handler_class.__new__(handler_class)
        request_handler.path = "/mcp"
        request_handler.headers = {"Content-Length": str(len(request_body))}
        request_handler.rfile = io.BytesIO(request_body)
        request_handler._send_json = lambda status, payload: order.append(
            ("responded", payload["id"]))

        request_handler.do_POST()

        self.assertEqual([
            ("responded", 7),
            ("notified", action_id),
        ], order)

    def test_multimedia_card_contracts_match_verified_hardware(self):
        mic = self.multimedia.MicPlugin.__new__(self.multimedia.MicPlugin)
        mic._topic = "/test/mic/audio"
        speaker = self.multimedia.SpeakerPlugin.__new__(self.multimedia.SpeakerPlugin)
        camera = self.multimedia.CameraPlugin.__new__(self.multimedia.CameraPlugin)
        camera._topic = "/test/camera/front"

        self.assertEqual("audio/pcm-16k", mic.get_tool()["topic_out"][0]["format"])
        self.assertEqual("audio/pcm-16k", speaker.get_tool()["topic_in"][0]["format"])
        self.assertEqual("camera", camera.get_tool()["name"])
        self.assertEqual("image/jpeg", camera.get_tool()["topic_out"][0]["format"])
        camera_actions = camera.get_tool()["inputSchema"]["x-action-descriptions"]
        self.assertIn("publication continues", camera_actions["stop"])

    def test_camera_declares_resolution_without_guessing_lens_geometry(self):
        declaration = self.camera_specs.declare(
            "/test/camera/front", "image/jpeg")[0]
        parsed = __import__("common.camera_info", fromlist=["parse"]).parse(
            declaration)
        self.assertEqual("unitree/as2w/camera_front", parsed.id)
        self.assertEqual((1920, 1080), (parsed.width, parsed.height))
        self.assertIsNone(parsed.half_fov_rad)
        self.assertEqual("unknown", parsed.source)

    def test_camera_accepts_a_measured_half_fov(self):
        declaration = self.camera_specs.declare(
            "/test/camera/front", "image/jpeg", {
                "half_fov_rad": 0.75,
                "source": "measured",
                "measured_on": "as2w-test, 2026-10-16",
            })[0]
        parsed = __import__("common.camera_info", fromlist=["parse"]).parse(
            declaration)
        self.assertAlmostEqual(0.75, parsed.half_fov_rad)
        self.assertEqual("measured", parsed.source)

    def test_degraded_bundle_omits_microphone_card(self):
        created = []

        class FakeMicPlugin:
            def __init__(self, *_args):
                created.append("mic")

        class FakeVisionCapturePlugin:
            def __init__(self, *_args):
                created.append("vision_capture")

        device = types.ModuleType("device")
        device.StatePlugin = device.LocoPlugin = device.SpecialMotionPlugin = object
        device.LedPlugin = object
        multimedia = types.ModuleType("multimedia")
        multimedia.CameraPlugin = multimedia.SpeakerPlugin = object
        multimedia.MicPlugin = FakeMicPlugin
        lidar = types.ModuleType("lidar")
        lidar.LidarPlugin = object
        spatial = types.ModuleType("controlled_spatial")
        spatial.ControlledSpatialPlugin = object
        mapping = types.ModuleType("slam_mapping")
        mapping.SlamMappingPlugin = object
        vision = types.ModuleType("vision_capture")
        vision.VisionCapturePlugin = FakeVisionCapturePlugin
        config = {"plugins": {
            "state": {"enabled": False},
            "loco": {"enabled": False},
            "special_motion": {"enabled": False},
            "mic": {"enabled": True},
            "speaker": {"enabled": False},
            "led": {"enabled": False},
            "camera": {"enabled": False},
            "vision_capture": {"enabled": True},
            "lidar": {"enabled": False},
            "controlled_spatial": {"enabled": False},
            "slam_mapping": {"enabled": False},
        }}

        modules = {
            "device": device,
            "multimedia": multimedia,
            "lidar": lidar,
            "controlled_spatial": spatial,
            "slam_mapping": mapping,
            "vision_capture": vision,
        }
        with patch.dict(sys.modules, modules):
            degraded = self.main.Bundle(
                config, "test", object(), object(), None, dds_ready=False)
            ready = self.main.Bundle(
                config, "test", object(), object(), "eth0", dds_ready=True)

        self.assertEqual([], degraded.plugins)
        self.assertEqual(["mic", "vision_capture"], created)
        self.assertEqual(2, len(ready.plugins))

    def test_camera_start_returns_running_with_async_readiness(self):
        plugin = self.multimedia.CameraPlugin.__new__(self.multimedia.CameraPlugin)
        plugin._topic = "/test/camera/front"
        plugin._camera_info_config = {}
        node = types.SimpleNamespace(state="idle")

        def start_capture():
            node.state = "starting"

        node.start_capture = start_capture
        node.status = lambda: {
            "state": node.state,
            "frames": 0,
            "last_frame_ago_ms": -1,
            "last_error": "",
        }
        plugin._node = node

        result = plugin.dispatch("start", {})

        self.assertEqual("running", result["state"])
        self.assertEqual("starting", result["readiness"])
        self.assertEqual("starting", result["stream_state"])
        self.assertEqual("logical", result["lifecycle"])
        info = plugin.dispatch("info", {})
        self.assertEqual("starting", info["state"])
        self.assertEqual("starting", info["stream_state"])
        self.assertTrue(info["always_on"])
        self.assertEqual(1920, info["camera_info"][0]["width"])
        self.assertEqual(1080, info["camera_info"][0]["height"])

    def test_camera_start_preserves_backend_failure(self):
        plugin = self.multimedia.CameraPlugin.__new__(self.multimedia.CameraPlugin)
        plugin._topic = "/test/camera/front"
        plugin._node = types.SimpleNamespace(
            start_capture=lambda: {
                "ok": False, "state": "error", "error": "videohub unavailable"},
            status=lambda: {
                "ok": False,
                "state": "error",
                "frames": 0,
                "last_frame_ago_ms": -1,
                "last_error": "videohub unavailable",
            },
        )

        result = plugin.dispatch("start", {})

        self.assertEqual("error", result["state"])
        self.assertEqual("error", result["readiness"])
        self.assertEqual("videohub unavailable", result["last_error"])

    def test_camera_canvas_stop_keeps_state_stream_running(self):
        plugin = self.multimedia.CameraPlugin.__new__(self.multimedia.CameraPlugin)
        plugin._topic = "/test/camera/front"
        stopped = []
        plugin._node = types.SimpleNamespace(
            status=lambda: {
                "ok": True,
                "state": "running",
                "frames": 42,
                "last_frame_ago_ms": 10,
                "last_error": "",
            },
            stop_capture=lambda: stopped.append(True),
        )

        result = plugin.dispatch("stop", {})

        self.assertEqual([], stopped)
        self.assertEqual("idle", result["state"])
        self.assertEqual("running", result["stream_state"])
        self.assertTrue(result["always_on"])
        self.assertEqual("logical", result["lifecycle"])
        self.assertEqual("detach_only", result["stop_behavior"])
        self.assertEqual("driver_bundle_stop", result["physical_shutdown"])
        self.assertEqual(42, result["frames"])

        plugin.stop()
        self.assertEqual([True], stopped)

    def test_camera_repeated_start_reuses_live_backend(self):
        calls = []
        backend = types.SimpleNamespace(
            is_available=lambda: True,
            status=lambda: {
                "ok": True, "state": "running", "frames": 12,
                "last_frame_ago_ms": 5, "last_error": ""},
            call=lambda *_args: calls.append(_args),
        )
        node = self.multimedia._CameraNode(
            "/test/camera/front", "eth0", 10, 1, 2)
        node._backend = backend

        result = node.start_capture()

        self.assertEqual([], calls)
        self.assertEqual(12, result["frames"])

    def test_zero_pcm_has_no_variation(self):
        self.assertFalse(self.multimedia._pcm_has_variation(b"\x00" * 1024))

    def test_constant_nonzero_pcm_has_no_variation(self):
        pcm = struct.pack("<512h", *([123] * 512))
        self.assertFalse(self.multimedia._pcm_has_variation(pcm))

    def test_pcm_with_a_different_sample_has_variation(self):
        pcm = struct.pack("<512h", *([0] * 511 + [1]))
        self.assertTrue(self.multimedia._pcm_has_variation(pcm))

    def test_mic_start_fails_when_received_pcm_stays_flat(self):
        plugin = self.multimedia.MicPlugin.__new__(self.multimedia.MicPlugin)
        plugin._node = types.SimpleNamespace(
            packet_count=1,
            varying_chunk_count=0,
            state="waiting",
            last_error="",
        )
        now = [0.0]

        def monotonic():
            now[0] += 0.1
            return now[0]

        with patch.object(self.multimedia.time, "monotonic", side_effect=monotonic), \
                patch.object(self.multimedia.time, "sleep", return_value=None):
            state, message = plugin._self_check()

        self.assertEqual("error", state)
        self.assertEqual("error", plugin._node.state)
        self.assertEqual(
            "收到静音数据，请稍等后重新开启智能控制；"
            "若仍为静音，请同时按下 L1+L2 切换为唤醒模式后再试。",
            message,
        )

    def test_mic_start_without_multicast_returns_wakeup_hint(self):
        plugin = self.multimedia.MicPlugin.__new__(self.multimedia.MicPlugin)
        plugin._node = types.SimpleNamespace(
            packet_count=0,
            varying_chunk_count=0,
            state="waiting",
            last_error="",
        )
        now = [0.0]

        def monotonic():
            now[0] += 0.1
            return now[0]

        with patch.object(self.multimedia.time, "monotonic", side_effect=monotonic), \
                patch.object(self.multimedia.time, "sleep", return_value=None):
            state, message = plugin._self_check()

        self.assertEqual("error", state)
        self.assertEqual("error", plugin._node.state)
        self.assertEqual(
            "暂未收到麦克风数据，请稍等后重新开启智能控制；"
            "若仍无数据，请同时按下 L1+L2 切换为唤醒模式后再试。",
            message,
        )

    def test_speaker_info_returns_authoritative_input_topic(self):
        plugin = self.multimedia.SpeakerPlugin.__new__(self.multimedia.SpeakerPlugin)
        plugin._node = types.SimpleNamespace(
            state="ready",
            topic="/current/audio",
            _backend=types.SimpleNamespace(
                is_available=lambda: True,
                status=lambda: {"ok": True, "queue_drops": 0},
            ),
        )
        inferred = plugin.dispatch("info", {"input_topic": "/wired/audio"})
        self.assertEqual(
            [{"topic": "/wired/audio", "format": "audio/pcm-16k"}],
            inferred["topic_in"],
        )
        current = plugin.dispatch("info", {})
        self.assertEqual("/current/audio", current["topic_in"][0]["topic"])

        plugin._node.topic = ""
        unwired = plugin.dispatch("info", {})
        self.assertEqual([{"format": "audio/pcm-16k"}], unwired["topic_in"])

    def test_speaker_lifecycle_recreates_backend_after_stop(self):
        created = []

        class FakeBackend:
            def __init__(self, interface, block_bytes, startup_prefill_bytes,
                         rebuffer_prefill_bytes, max_lead_s):
                self.interface = interface
                self.block_bytes = block_bytes
                self.startup_prefill_bytes = startup_prefill_bytes
                self.rebuffer_prefill_bytes = rebuffer_prefill_bytes
                self.max_lead_s = max_lead_s
                self.error = ""
                self.alive = True
                created.append(self)
            def is_available(self): return self.alive
            def close(self): self.alive = False
            def call(self, *_args, **_kwargs): return {"ok": True}
            def put(self, _pcm): pass

        executor = types.SimpleNamespace(add_node=lambda _node: None)
        with patch.object(self.multimedia, "_SpeakerBackend", FakeBackend):
            plugin = self.multimedia.SpeakerPlugin(
                {"block_ms": 300, "startup_prefill_ms": 300,
                 "rebuffer_prefill_ms": 500, "max_lead_ms": 240},
                "test", executor, "eth0")
            self.assertIsNone(plugin._node._backend)
            self.assertTrue(plugin.start()["ok"])
            first = plugin._node._backend
            self.assertEqual(9600, first.block_bytes)
            self.assertEqual(9600, first.startup_prefill_bytes)
            self.assertEqual(16000, first.rebuffer_prefill_bytes)
            self.assertEqual(.24, first.max_lead_s)
            self.assertEqual("ready", plugin._node.state)
            plugin.stop()
            self.assertIsNone(plugin._node._backend)
            self.assertEqual("idle", plugin._node.state)
            self.assertTrue(plugin.start()["ok"])
            second = plugin._node._backend
            self.assertIsNot(first, second)
            self.assertFalse(first.alive)
            self.assertTrue(second.alive)
            self.assertEqual(2, len(created))

    def test_speaker_lifecycle_start_without_topic_returns_ready(self):
        created = []

        class FakeBackend:
            def __init__(self, *_args):
                self.error = ""
                self.alive = True
                created.append(self)
            def is_available(self): return self.alive
            def close(self): self.alive = False
            def call(self, *_args, **_kwargs): return {"ok": True}

        executor = types.SimpleNamespace(add_node=lambda _node: None)
        with patch.object(self.multimedia, "_SpeakerBackend", FakeBackend):
            plugin = self.multimedia.SpeakerPlugin({}, "test", executor, "eth0")
            self.assertEqual(
                ["input_topic"],
                plugin.get_tool()["inputSchema"]["x-action-params"]["start"]["params"],
            )
            result = plugin.dispatch("start", {})

        self.assertEqual(1, len(created))
        self.assertIs(plugin._node._backend, created[0])
        self.assertEqual({"ok": True, "state": "ready", "topic": ""}, result)

    def test_docker_image_builds_and_validates_owned_audio_msgs(self):
        dockerfile = (ROOT / "Dockerfile").read_text()
        audio_message = (ROOT / "vendor/audio_msgs/msg/AudioChunk.msg").read_text()
        self.assertIn("COPY vendor/audio_msgs/", dockerfile)
        self.assertIn("colcon build --packages-select audio_msgs", dockerfile)
        self.assertIn("test -f /as2w_ws/install/setup.bash", dockerfile)
        self.assertNotIn("/ros_ws/install/setup.bash", dockerfile)
        self.assertIn("from audio_msgs.msg import AudioChunk", dockerfile)
        self.assertIn("CYCLONEDDS_SHA256=", dockerfile)
        self.assertIn("sha256sum -c -", dockerfile)
        self.assertIn("--proto '=https' --tlsv1.2", dockerfile)
        self.assertIn("du -sh /as2w_ws/install", dockerfile)
        self.assertEqual(
            ["std_msgs/Header header", "string format", "uint8[] data"],
            audio_message.splitlines(),
        )

    def test_camera_worker_is_pinned_to_verified_videohub_client(self):
        source = (ROOT / "multimedia.py").read_text()
        self.assertIn("unitree_sdk2py.go2.video.video_client", source)
        self.assertNotIn("unitree_sdk2py.b2.front_video.front_video_client", source)

    def test_camera_capture_writes_valid_jpeg_to_shared_latest_frame(self):
        channel = sys.modules["unitree_sdk2py.core.channel"]
        channel.ChannelFactoryInitialize = lambda *_: None
        video_pkg = types.ModuleType("unitree_sdk2py.go2.video")
        video_client = types.ModuleType("unitree_sdk2py.go2.video.video_client")

        class FakeVideoClient:
            def SetTimeout(self, _timeout): pass
            def Init(self): pass
            def GetImageSample(self): return 0, list(b"\xff\xd8frame\xff\xd9")

        video_client.VideoClient = FakeVideoClient
        sys.modules["unitree_sdk2py.go2.video"] = video_pkg
        sys.modules["unitree_sdk2py.go2.video.video_client"] = video_client
        multiprocessing = __import__("multiprocessing")
        context = multiprocessing.get_context("spawn")
        max_frame_bytes = 1024
        shared_frames = context.RawArray("B", max_frame_bytes * 2)
        frame_lock = context.Lock()
        sequence = context.Value("Q", 0)
        active_slot = context.Value("i", 0)
        slot_lengths = context.Array("Q", [0, 0])
        slot_capture_times = context.Array("d", [0.0, 0.0])
        frame_event = context.Event()
        stopped = context.Event()
        statuses = __import__("queue").Queue(4)
        metrics = {
            name: context.Value("d", 0.0)
            for name in (
                "capture_frames", "captured_bytes", "rpc_total_ms",
                "rpc_max_ms", "convert_total_ms", "convert_max_ms",
            )
        }
        thread = __import__("threading").Thread(
            target=self.multimedia._camera_capture_process,
            args=(
                shared_frames, max_frame_bytes, frame_lock, sequence,
                active_slot, slot_lengths, slot_capture_times, frame_event,
                stopped, statuses, metrics, "eth0", 10, 1, .1,
            ),
            daemon=True,
        )
        thread.start()
        self.assertTrue(frame_event.wait(1))
        _sequence, frame, captured_at = self.multimedia._shared_camera_read(
            shared_frames, max_frame_bytes, frame_lock, sequence,
            active_slot, slot_lengths, slot_capture_times,
        )
        self.assertEqual(b"\xff\xd8frame\xff\xd9", frame)
        self.assertGreater(captured_at, 0)
        self.assertGreaterEqual(metrics["capture_frames"].value, 1)
        stopped.set()
        thread.join(timeout=1)
        self.assertFalse(thread.is_alive())

    def test_camera_publish_process_builds_and_publishes_shared_frame(self):
        published = []

        class FakeMessage:
            def __init__(self):
                self.header = types.SimpleNamespace(stamp=None)
                self.format = ""
                self.data = None

        class FakeNode:
            def __init__(self, _name): pass
            def create_publisher(self, *_args):
                def publish(message):
                    published.append(message)
                    stopped.set()
                return types.SimpleNamespace(publish=publish)
            def get_clock(self):
                stamp = types.SimpleNamespace(to_msg=lambda: "stamp")
                return types.SimpleNamespace(now=lambda: stamp)
            def destroy_node(self): pass

        multiprocessing = __import__("multiprocessing")
        context = multiprocessing.get_context("spawn")
        max_frame_bytes = 1024
        shared_frames = context.RawArray("B", max_frame_bytes * 2)
        frame_lock = context.Lock()
        sequence = context.Value("Q", 0)
        active_slot = context.Value("i", 0)
        slot_lengths = context.Array("Q", [0, 0])
        slot_capture_times = context.Array("d", [0.0, 0.0])
        frame_event = context.Event()
        stopped = context.Event()
        statuses = __import__("queue").Queue(4)
        metrics = {
            name: context.Value("d", 0.0)
            for name in (
                "frames", "queue_drops", "last_frame_ts",
                "build_total_ms", "build_max_ms", "publish_total_ms",
                "publish_max_ms", "frame_age_total_ms", "frame_age_max_ms",
                "last_published_frame_age_ms", "stale_frame_drops",
            )
        }
        self.multimedia._shared_camera_write(
            shared_frames, max_frame_bytes, frame_lock, sequence,
            active_slot, slot_lengths, slot_capture_times,
            b"\xff\xd8frame\xff\xd9",
        )
        frame_event.set()
        rclpy = sys.modules["rclpy"]
        with patch.object(self.multimedia, "Node", FakeNode), \
                patch.object(self.multimedia, "CompressedImage", FakeMessage), \
                patch.object(rclpy, "init", create=True), \
                patch.object(rclpy, "shutdown", create=True):
            thread = __import__("threading").Thread(
                target=self.multimedia._camera_publish_process,
                args=(
                    shared_frames, max_frame_bytes, frame_lock, sequence,
                    active_slot, slot_lengths, slot_capture_times, frame_event,
                    stopped, statuses, metrics, "/test/camera", 5.0, 500.0,
                ),
                daemon=True,
            )
            thread.start()
            thread.join(timeout=1)
            self.assertFalse(thread.is_alive())
            self.assertEqual(1, int(metrics["frames"].value))
            self.assertEqual("jpeg", published[0].format)
            self.assertEqual(b"\xff\xd8frame\xff\xd9", bytes(published[0].data))

    def test_camera_shared_buffer_rejects_oversized_jpeg(self):
        multiprocessing = __import__("multiprocessing")
        context = multiprocessing.get_context("spawn")
        shared_frames = context.RawArray("B", 16)
        with self.assertRaisesRegex(RuntimeError, "max_frame_bytes"):
            self.multimedia._shared_camera_write(
                shared_frames, 8, context.Lock(), context.Value("Q", 0),
                context.Value("i", 0), context.Array("Q", [0, 0]),
                context.Array("d", [0.0, 0.0]), b"123456789",
            )

    def test_camera_shared_buffer_exposes_only_newest_frame(self):
        multiprocessing = __import__("multiprocessing")
        context = multiprocessing.get_context("spawn")
        max_frame_bytes = 32
        shared_frames = context.RawArray("B", max_frame_bytes * 2)
        frame_lock = context.Lock()
        sequence = context.Value("Q", 0)
        active_slot = context.Value("i", 0)
        slot_lengths = context.Array("Q", [0, 0])
        slot_capture_times = context.Array("d", [0.0, 0.0])

        self.multimedia._shared_camera_write(
            shared_frames, max_frame_bytes, frame_lock, sequence,
            active_slot, slot_lengths, slot_capture_times, b"old",
        )
        self.multimedia._shared_camera_write(
            shared_frames, max_frame_bytes, frame_lock, sequence,
            active_slot, slot_lengths, slot_capture_times, b"newest",
        )
        current_sequence, frame, captured_at = self.multimedia._shared_camera_read(
            shared_frames, max_frame_bytes, frame_lock, sequence,
            active_slot, slot_lengths, slot_capture_times,
        )

        self.assertEqual(2, current_sequence)
        self.assertEqual(b"newest", frame)
        self.assertGreater(captured_at, 0)

    def test_speaker_worker_uses_a2_voice_service(self):
        channel = sys.modules["unitree_sdk2py.core.channel"]
        channel.ChannelFactoryInitialize = lambda *_: None
        for name in ("unitree_sdk2py.a2", "unitree_sdk2py.a2.audio"):
            sys.modules[name] = types.ModuleType(name)
        audio_client = types.ModuleType("unitree_sdk2py.a2.audio.audio_client")

        class FakeAudioClient:
            instance = None
            def __init__(self):
                self.played = []
                FakeAudioClient.instance = self
            def SetTimeout(self, _timeout): pass
            def Init(self): pass
            def PlayStop(self, _app): return 0
            def PlayStream(self, _app, _stream, pcm):
                self.played.append(pcm)
                return 0, None
            def GetVolume(self): return 0, {"volume": 100}
            def SetVolume(self, _volume): return 0

        audio_client.AudioClient = FakeAudioClient
        sys.modules["unitree_sdk2py.a2.audio.audio_client"] = audio_client
        q = __import__("queue")
        control, results, pcm = q.Queue(), q.Queue(), q.Queue()
        thread = __import__("threading").Thread(
            target=self.multimedia._speaker_worker,
            args=(control, results, pcm, "eth0", 9600, 9600, 16000, .24),
            daemon=True)
        thread.start()
        self.assertTrue(results.get(timeout=1)["ok"])
        pcm.put(b"\x00" * 6400)
        # Playback waits for the configured 300ms startup prefill.
        __import__("time").sleep(.05)
        self.assertEqual([], FakeAudioClient.instance.played)
        pcm.put(b"\x00" * 3200)
        for _ in range(100):
            if len(FakeAudioClient.instance.played) == 1:
                break
            __import__("time").sleep(.01)
        self.assertEqual(
            [b"\x00" * 9600],
            FakeAudioClient.instance.played,
        )
        control.put(("status", "status", None))
        status = results.get(timeout=1)
        self.assertEqual(1, status["play_calls"])
        self.assertEqual(0, status["play_errors"])
        self.assertEqual(9600, status["played_bytes"])
        self.assertEqual(0, status["buffered_bytes"])
        self.assertEqual(9600, status["block_bytes"])
        self.assertEqual(9600, status["startup_prefill_bytes"])
        self.assertEqual(16000, status["rebuffer_prefill_bytes"])
        self.assertEqual(6400, status["first_input_bytes"])
        self.assertGreaterEqual(status["first_input_to_play_ms"], 0)
        self.assertGreaterEqual(status["first_play_rpc_ms"], 0)
        control.put(("volume", "get_volume", None))
        self.assertEqual((0, {"volume": 100}), results.get(timeout=1)["result"])
        control.put(("close", "close", None))
        self.assertTrue(results.get(timeout=1)["ok"])
        thread.join(timeout=1)
        self.assertFalse(thread.is_alive())

    def test_speaker_rebuffers_after_underflow_but_continues_across_tts_eof(self):
        channel = sys.modules["unitree_sdk2py.core.channel"]
        channel.ChannelFactoryInitialize = lambda *_: None
        for name in ("unitree_sdk2py.a2", "unitree_sdk2py.a2.audio"):
            sys.modules[name] = types.ModuleType(name)
        audio_client = types.ModuleType("unitree_sdk2py.a2.audio.audio_client")

        class FakeAudioClient:
            instance = None
            def __init__(self):
                self.played = []
                FakeAudioClient.instance = self
            def SetTimeout(self, _timeout): pass
            def Init(self): pass
            def PlayStop(self, _app): return 0
            def PlayStream(self, _app, _stream, pcm):
                self.played.append(pcm)
                return 0, None
            def GetVolume(self): return 0, {"volume": 100}
            def SetVolume(self, _volume): return 0

        audio_client.AudioClient = FakeAudioClient
        sys.modules["unitree_sdk2py.a2.audio.audio_client"] = audio_client
        q = __import__("queue")
        control, results, pcm = q.Queue(), q.Queue(), q.Queue()

        def status():
            control.put(("status", "status", None))
            return results.get(timeout=1)

        with patch.object(self.multimedia, "_SPEAKER_EMPTY_POLL_S", .01), \
                patch.object(self.multimedia, "_SPEAKER_FLUSH_AFTER_IDLE", 1000), \
                patch.object(self.multimedia, "_SPEAKER_PREFILL_FALLBACK_IDLE", 1000):
            thread = __import__("threading").Thread(
                target=self.multimedia._speaker_worker,
                args=(control, results, pcm, "eth0", 320, 640, 960, 0),
                daemon=True)
            thread.start()
            self.assertTrue(results.get(timeout=1)["ok"])

            pcm.put(b"\x00" * 640)
            current = None
            for _ in range(100):
                current = status()
                if current["underflows"]:
                    break
                __import__("time").sleep(.01)
            self.assertEqual(1, current["underflows"])
            self.assertFalse(current["draining"])
            self.assertEqual(960, current["prefill_target_bytes"])

            # One block after starvation must wait for a complete rebuffer.
            played_before = current["play_calls"]
            pcm.put(b"\x00" * 320)
            __import__("time").sleep(.03)
            current = status()
            self.assertEqual(played_before, current["play_calls"])
            self.assertEqual(320, current["buffered_bytes"])

            # Completing the full prefill resumes smoothly.  TTS may already
            # have queued its next internally split segment, so put the EOF and
            # continuation together: it must play without another fixed
            # continuation prefill.
            pcm.put(b"\x00" * 640)
            pcm.put(self.multimedia._AUDIO_EOF_MAGIC)
            pcm.put(b"\x00" * 320)
            pcm.put(self.multimedia._AUDIO_EOF_MAGIC)
            for _ in range(100):
                current = status()
                if (current["rebuffer_count"] and current["eof_count"] == 2
                        and current["continuation_resumes"]):
                    break
                __import__("time").sleep(.01)
            self.assertEqual(1, current["rebuffer_count"])
            self.assertEqual(1, current["continuation_resumes"])
            # With zero allowed playback lead in this accelerated test, the
            # second EOF can immediately expire its deadline and enter the
            # configured recovery buffer again.
            self.assertEqual(960, current["prefill_target_bytes"])
            self.assertGreaterEqual(current["last_rebuffer_wait_ms"], 0)

            control.put(("close", "close", None))
            self.assertTrue(results.get(timeout=1)["ok"])
            thread.join(timeout=1)
            self.assertFalse(thread.is_alive())

    def test_speaker_worker_reports_playstream_errors_and_flushes_eof(self):
        channel = sys.modules["unitree_sdk2py.core.channel"]
        channel.ChannelFactoryInitialize = lambda *_: None
        for name in ("unitree_sdk2py.a2", "unitree_sdk2py.a2.audio"):
            sys.modules[name] = types.ModuleType(name)
        audio_client = types.ModuleType("unitree_sdk2py.a2.audio.audio_client")

        class FailingAudioClient:
            def SetTimeout(self, _timeout): pass
            def Init(self): pass
            def PlayStop(self, _app): return 0
            def PlayStream(self, _app, _stream, _pcm): return 7, None
            def GetVolume(self): return 0, {"volume": 100}
            def SetVolume(self, _volume): return 0

        audio_client.AudioClient = FailingAudioClient
        sys.modules["unitree_sdk2py.a2.audio.audio_client"] = audio_client
        q = __import__("queue")
        control, results, pcm = q.Queue(), q.Queue(), q.Queue()
        thread = __import__("threading").Thread(
            target=self.multimedia._speaker_worker,
            args=(control, results, pcm, "eth0", 9600, 22400, 16000, .24),
            daemon=True)
        thread.start()
        self.assertTrue(results.get(timeout=1)["ok"])
        pcm.put(b"\x01" * 3200)
        pcm.put(self.multimedia._AUDIO_EOF_MAGIC)
        status = None
        for _ in range(100):
            control.put(("status", "status", None))
            status = results.get(timeout=1)
            if status["play_calls"]:
                break
            __import__("time").sleep(.01)
        self.assertEqual(1, status["play_calls"])
        self.assertEqual(1, status["play_errors"])
        self.assertEqual(1, status["eof_count"])
        self.assertEqual(3200, status["attempted_bytes"])
        self.assertEqual(0, status["played_bytes"])
        self.assertFalse(status["draining"])
        self.assertIn("7", status["last_play_error"])
        control.put(("close", "close", None))
        self.assertTrue(results.get(timeout=1)["ok"])
        thread.join(timeout=1)
        self.assertFalse(thread.is_alive())

    def test_speaker_deadline_reanchors_after_slow_rpc(self):
        advance = self.multimedia._next_speaker_deadline
        self.assertAlmostEqual(1.3, advance(None, 1.0, 1.02, .3))
        self.assertAlmostEqual(5.0, advance(1.3, 1.4, 5.0, .3))

    def test_speaker_queue_overflow_is_counted(self):
        stats_lock = __import__("threading").Lock()
        stats = {
            "received_chunks": 0,
            "received_bytes": 0,
            "queue_drops": 0,
            "last_input_ts": 0.0,
            "max_input_gap_ms": 0.0,
        }

        class FullOnceQueue:
            def __init__(self):
                self.puts = 0
                self.items = [b"old"]
            def put_nowait(self, value):
                self.puts += 1
                if self.puts == 1:
                    raise __import__("queue").Full
                self.items.append(value)
            def get_nowait(self):
                return self.items.pop(0)

        pcm = FullOnceQueue()
        self.multimedia._put_speaker_pcm(pcm, b"new", stats, stats_lock)

        self.assertEqual(1, stats["queue_drops"])
        self.assertEqual(1, stats["received_chunks"])
        self.assertEqual(3, stats["received_bytes"])
        self.assertEqual([b"new"], pcm.items)

    def test_camera_and_speaker_data_paths_are_isolated_from_main_executor(self):
        import inspect

        speaker_process = inspect.getsource(self.multimedia._speaker_process)
        speaker_backend = inspect.getsource(self.multimedia._SpeakerBackend)
        camera_capture = inspect.getsource(self.multimedia._camera_capture_process)
        camera_publish = inspect.getsource(self.multimedia._camera_publish_process)
        camera_backend = inspect.getsource(self.multimedia._CameraBackend)

        self.assertIn("create_subscription", speaker_process)
        self.assertIn("_put_speaker_pcm", speaker_process)
        self.assertNotIn("self._pcm", speaker_backend)
        self.assertIn("GetImageSample", camera_capture)
        self.assertNotIn("create_publisher", camera_capture)
        self.assertIn('array("B", frame)', camera_publish)
        self.assertIn("publisher.publish(message)", camera_publish)
        self.assertIn("max_frame_age_ms", camera_publish)
        self.assertIn("next_publish_at", camera_publish)
        self.assertIn('RawArray("B", max_frame_bytes * 2)', camera_backend)
        self.assertIn("as2w_camera_capture", camera_backend)
        self.assertIn("as2w_camera_publish", camera_backend)

    def test_camera_plugin_does_not_register_with_main_executor(self):
        added = []
        executor = types.SimpleNamespace(add_node=added.append)

        plugin = self.multimedia.CameraPlugin(
            {"backend": "videohub", "fps": 10}, "test", executor, "eth0")

        self.assertEqual([], added)
        self.assertEqual("/test/camera/front", plugin._topic)
        self.assertEqual(8.0, plugin._node.publish_fps)
        self.assertEqual(300.0, plugin._node.max_frame_age_ms)

    def test_mic_waiting_state_explains_retry_and_wakeup_mode(self):
        node = self.multimedia._MicNode.__new__(self.multimedia._MicNode)
        node.state = "waiting"
        node._started_at = self.multimedia.time.monotonic() - 10
        node.startup_grace_s = 3
        node.last_error = ""
        node.packet_count = 0
        node.last_packet_ts = 0
        result = node.status()
        self.assertEqual("waiting", result["state"])
        self.assertEqual(
            "暂未收到麦克风数据，请稍等后重新开启智能控制；"
            "若仍无数据，请同时按下 L1+L2 切换为唤醒模式后再试。",
            result["message"],
        )

    def test_navigation_declares_completion(self):
        plugin = self.spatial.ControlledSpatialPlugin.__new__(self.spatial.ControlledSpatialPlugin)
        schema = plugin.get_tool()["inputSchema"]
        self.assertIn("navigate_to", schema["x-completion"]["actions"])
        self.assertEqual(180, schema["x-completion"]["timeout"])

    def test_navigation_returns_action_id_without_waiting_for_arrival(self):
        plugin = self.spatial.ControlledSpatialPlugin.__new__(self.spatial.ControlledSpatialPlugin)
        plugin._client = types.SimpleNamespace(call=lambda *_: {"code": 0, "response": "{}"})
        plugin._nav_done = self.spatial.threading.Event()
        plugin._nav_result = None
        plugin._nav_action_id = None
        plugin._nav_lock = self.spatial.threading.Lock()
        with patch.object(self.spatial.threading, "Thread") as thread:
            result = plugin.dispatch("navigate_to", {"x": 1, "y": 2})
        self.assertEqual("navigating", result["status"])
        self.assertTrue(result["action_id"].startswith("as2w_nav_"))
        thread.assert_called_once()

    def test_navigation_buffers_task_result_arriving_during_rpc(self):
        plugin = self.spatial.ControlledSpatialPlugin.__new__(self.spatial.ControlledSpatialPlugin)
        plugin._nav_done = self.spatial.threading.Event()
        plugin._nav_result = None
        plugin._nav_action_id = None
        plugin._nav_lock = self.spatial.threading.Lock()
        def call(action, data):
            plugin._on_slam_key_info(types.SimpleNamespace(data='{"type":"task_result","errorCode":0,"data":{"is_arrived":true}}'))
            return {"code": 0, "response": "{}"}
        plugin._client = types.SimpleNamespace(call=call)
        with patch.object(self.spatial.threading, "Thread") as thread:
            result = plugin.dispatch("navigate_to", {"x": 1, "y": 2})
        self.assertTrue(result["action_id"].startswith("as2w_nav_"))
        self.assertTrue(plugin._nav_done.is_set())
        self.assertTrue(plugin._nav_result["data"]["is_arrived"])
        thread.assert_called_once()

    def test_model_resource_is_textual_urdf(self):
        urdf = (ROOT / "resource" / "as2w.urdf").read_text()
        self.assertIn('<robot name="As2W">', urdf)
        self.assertNotIn("meshes/", urdf)
        self.assertEqual(2, urdf.count(
            '<visual><origin xyz="0 0 -0.16915" rpy="0 0 0"/>'))
        self.assertEqual(2, urdf.count(
            '<visual><origin xyz="0 0 -0.18449" rpy="0 0 0"/>'))
        for name in ("FL_foot", "FR_foot", "RL_foot", "RR_foot"):
            self.assertIn(f'<joint name="{name}_joint" type="continuous">', urdf)

    def test_state_sensor_info_includes_topic(self):
        plugin = self.device.StatePlugin.__new__(self.device.StatePlugin)
        plugin._namespace = "test"
        for name in ("imu", "joints", "joint_state", "battery", "loco_state"):
            result = plugin.dispatch(name, {})
            self.assertEqual("running", result["state"])
            self.assertTrue(result["topic_out"][0]["topic"].startswith("/test/"))

    def test_loco_state_keeps_vendor_stream_and_adds_standard_odom(self):
        plugin = self.device.StatePlugin.__new__(self.device.StatePlugin)
        plugin._namespace = "test"
        tool = next(item for item in plugin.get_tools()
                    if item["name"] == "loco_state")
        self.assertEqual([
            {"topic": "/test/loco/state", "format": "data/json"},
            {"topic": "/test/state/odom", "format": "state/odom"},
        ], tool["topic_out"])
        info = plugin.dispatch("info", {"_tool_name": "loco_state"})
        self.assertEqual(tool["topic_out"], info["topic_out"])
        self.assertEqual("motus.odom/1", info["odom_interface"]["schema"])
        self.assertEqual(["vx", "vy", "wz"],
                         info["odom_interface"]["provides"])
        self.assertEqual(10, info["odom_interface"]["rate_hz"])
        self.assertEqual("unbounded", info["odom_interface"]["pose_drift"])

    @staticmethod
    def _odom_node(published):
        node = TestDriverContracts.device._StateNode.__new__(
            TestDriverContracts.device._StateNode)
        node.odom = types.SimpleNamespace(
            publish=lambda message: published.append(json.loads(message.data)))
        node.loco = types.SimpleNamespace(publish=lambda message: None)
        node._odom_lock = threading.Lock()
        node._odom_burst = []
        node._odom_burst_size = 0
        node._odom_stamp_ms = 0
        node._odom_stamp_provenance = {}
        node._last_odom_time = 0.0
        node._latest_lock = threading.Lock()
        node._latest_sport = None
        return node

    @staticmethod
    def _imu(yaw_deg=0.0, gyro_z=0.0):
        math = __import__("math")
        half = math.radians(yaw_deg) / 2.0
        return types.SimpleNamespace(
            quaternion=[math.cos(half), 0.0, 0.0, math.sin(half)],
            gyroscope=[0.0, 0.0, gyro_z])

    def test_sport_state_keeps_named_vendor_world_axes(self):
        node = self.device._StateNode.__new__(self.device._StateNode)
        vendor = []
        node.loco = types.SimpleNamespace(
            publish=lambda message: vendor.append(json.loads(message.data)))
        node._publish_sport(types.SimpleNamespace(
            mode=2, gait_type=3, velocity=[0.4, -0.2, 0.0],
            yaw_speed=0.6, position=[0.291, 0.216, 0.3], body_height=0.0))
        self.assertEqual({
            "mode": 2,
            "body_height": 0.3,
            "velocity_x": 0.4,
            "velocity_y": -0.2,
            "velocity_z": 0.0,
            "position_x": 0.291,
            "position_y": 0.216,
            "position_z": 0.3,
        }, vendor[0])
        self.assertNotIn("velocity_0", vendor[0])
        self.assertNotIn("position_2", vendor[0])

    def test_standard_odom_matches_measured_body_frame_and_gyro(self):
        samples = []
        node = self._odom_node(samples)
        msg = types.SimpleNamespace(
            mode=2, gait_type=3, velocity=[0.1818, 0.2839, 0.0],
            yaw_speed=123.0, position=[0.291, 0.216, 0.3],
            imu_state=self._imu(yaw_deg=57.5, gyro_z=-0.88), stamp=None)
        node._accumulate_odom(msg)
        node._publish_odom(msg)
        self.assertEqual("motus.odom/1", samples[0]["schema"])
        vx, vy, vz, wx, wy, wz = samples[0]["twist"]
        self.assertAlmostEqual(0.336, vx, places=2)
        self.assertAlmostEqual(0.0, vy, places=2)
        self.assertEqual([None, None, None], [vz, wx, wy])
        self.assertAlmostEqual(-0.88, wz)
        self.assertEqual(0.3, samples[0]["vendor"]["body_height"])
        self.assertIsNone(samples[0]["pose"])

    def test_sport_state_body_height_tracks_position_z_boundaries(self):
        node = self.device._StateNode.__new__(self.device._StateNode)
        published = []
        node.loco = types.SimpleNamespace(
            publish=lambda message: published.append(json.loads(message.data)))
        for height in (0.0, 0.4):
            node._publish_sport(types.SimpleNamespace(
                mode=2, velocity=[0.0, 0.0, 0.0], yaw_speed=0.0,
                position=[0.0, 0.0, height], body_height=0.0))
        self.assertEqual([0.0, 0.4], [
            item["body_height"] for item in published])
        self.assertEqual(0.0, published[0]["velocity_x"])
        self.assertEqual(0.0, published[0]["velocity_y"])

    def test_loco_state_card_documents_normalised_axes_and_height(self):
        plugin = self.device.StatePlugin.__new__(self.device.StatePlugin)
        plugin._namespace = "test"
        tool = next(item for item in plugin.get_tools()
                    if item["name"] == "loco_state")
        description = tool["description"]
        for phrase in ("+X is forward", "+Y is left", "+Z is up",
                       "odometry-world", "0 m", "0.4 m"):
            self.assertIn(phrase, description)

    def test_loco_servo_descriptor_and_card_contract(self):
        descriptor = self.loco_servo.build_descriptor()
        parsed = __import__("common.control", fromlist=["parse_descriptor"])
        parsed.parse_descriptor(descriptor)
        self.assertEqual("twist", descriptor["mode"])
        self.assertEqual([0.0, 0.0, 0.0], [
            descriptor["limits"]["upper"][2],
            descriptor["limits"]["upper"][3],
            descriptor["limits"]["upper"][4],
        ])
        self.assertEqual(
            [-0.30, -0.10, 0.0, 0.0, 0.0, -0.40],
            descriptor["limits"]["lower"],
        )
        self.assertEqual(
            [0.30, 0.10, 0.0, 0.0, 0.0, 0.40],
            descriptor["limits"]["upper"],
        )
        self.assertEqual(
            [0.03, 0.02, self.loco_servo.PINNED_STEP,
             self.loco_servo.PINNED_STEP, self.loco_servo.PINNED_STEP, 0.05],
            descriptor["limits"]["max_delta_per_step"],
        )
        plugin = self.loco_servo.LocoServoPlugin(
            {}, "test", None, _Proxy())
        tool = plugin.get_tool()
        self.assertEqual("loco_servo", tool["name"])
        self.assertEqual("control/velocity", tool["topic_in"][0]["format"])
        self.assertEqual(["base"], tool["inputSchema"]["x-resource"])
        action_params = tool["inputSchema"]["x-action-params"]
        self.assertEqual(
            {"start", "stop", "pause", "resume", "info", "config"},
            set(action_params))
        self.assertEqual(["input_topic"], action_params["start"]["params"])
        self.assertEqual([], action_params["stop"]["params"])
        self.assertEqual([], action_params["info"]["params"])
        self.assertTrue(plugin._dry_run)
        self.assertIn("confirm", tool["inputSchema"]["properties"])
        footprint = descriptor["footprint"]
        self.assertEqual("box", footprint["shape"])
        self.assertEqual("vendor-spec", footprint["source"])
        self.assertAlmostEqual(0.2465, footprint["half_width"])
        self.assertAlmostEqual(0.3605, footprint["front"])
        self.assertAlmostEqual(0.3605, footprint["rear"])
        self.assertAlmostEqual(0.521, footprint["height"])

    def test_loco_servo_applies_twist_and_explicit_loco_preempts_it(self):
        proxy = _Proxy()
        loco = self.device.LocoPlugin({}, "test", None, proxy)
        servo, _ = self._started_servo(proxy, loco)
        for seq in range(1, 8):
            servo._on_message(self._velocity_message(seq, values=[0.2, -0.1, 0, 0, 0, 0.3]))
        self.assertEqual(7, len(proxy.moves))
        self.assertEqual((.03, -.02, .05), proxy.moves[0])
        self.assertEqual((0.2, -0.1, 0.3), proxy.moves[-1])
        result = loco.dispatch(
            "move", {"vx": 0.1, "vy": 0.0, "vyaw": 0.0})
        self.assertTrue(result["preempted_loco_servo"])
        self.assertTrue(servo._paused)
        self.assertGreaterEqual(proxy.stops, 1)

    def _started_servo(self, proxy=None, loco=None, **plugins):
        proxy = proxy or _Proxy()
        servo = self.loco_servo.LocoServoPlugin(
            {"dry_run": False}, "test", object(), proxy,
            loco_plugin=loco, **plugins)
        with patch.object(servo, "_open"):
            result = servo.dispatch("start", {"input_topic": "/test/velocity"})
        self.assertEqual("running", result["state"])
        return servo, proxy

    def _velocity_message(self, seq=1, **changes):
        command = {"schema": "motus.control/1", "mode": "twist", "dof": 6,
                   "values": [0.1, -0.1, 0, 0, 0, 0.2], "source": "navigation",
                   "seq": seq, "stamp_ms": int(time.time() * 1000), "ttl_ms": 300}
        command.update(changes)
        command.setdefault("obs_stamp_ms", command["stamp_ms"])
        return types.SimpleNamespace(data=json.dumps(command))

    def test_loco_servo_start_is_inert_and_requires_wiring(self):
        servo = self.loco_servo.LocoServoPlugin({}, "test", object(), _Proxy())
        servo.start()
        self.assertFalse(servo._running)
        self.assertEqual([], servo._proxy.moves)
        self.assertEqual("error", servo.dispatch("start", {})["state"])
        with patch.object(servo, "_open", side_effect=RuntimeError("ROS failed")):
            self.assertEqual("error", servo.dispatch(
                "start", {"input_topic": "/velocity"})["state"])
        self.assertIsNone(servo._sink)
        self.assertFalse(servo._running)

    def test_loco_servo_start_fails_closed_before_opening_subscription(self):
        proxy = _Proxy()
        proxy.state = "AI_STAND_DOWN"
        servo = self.loco_servo.LocoServoPlugin(
            {}, "test", object(), proxy)
        with patch.object(servo, "_open") as opened:
            result = servo.dispatch(
                "start", {"input_topic": "/test/velocity"})
        self.assertEqual("error", result["state"])
        self.assertIn("AI_STAND_DOWN", result["message"])
        opened.assert_not_called()
        self.assertFalse(servo._running)

        with patch.object(proxy, "GetState",
                          side_effect=RuntimeError("state unavailable")), \
                patch.object(servo, "_open") as opened:
            result = servo.dispatch(
                "start", {"input_topic": "/test/velocity"})
        self.assertEqual("error", result["state"])
        self.assertIn("读不到运动状态", result["message"])
        opened.assert_not_called()

    def test_loco_servo_stop_reports_idle_and_is_restartable(self):
        servo = self.loco_servo.LocoServoPlugin(
            {}, "test", object(), _Proxy())
        with patch.object(servo, "_open"):
            self.assertEqual("running", servo.dispatch(
                "start", {"input_topic": "/test/velocity"})["state"])
            self.assertEqual("idle", servo.dispatch("stop", {})["state"])
            self.assertEqual("running", servo.dispatch(
                "start", {"input_topic": "/test/velocity"})["state"])
        servo.dispatch("stop", {})

    def test_loco_servo_live_control_requires_literal_confirmation(self):
        servo = self.loco_servo.LocoServoPlugin(
            {}, "test", object(), _Proxy())
        for confirm in (None, False, "true", 1):
            with self.subTest(confirm=confirm):
                result = servo.dispatch(
                    "config", {"dry_run": False, "confirm": confirm})
                self.assertEqual("CONFIRM_REQUIRED", result["code"])
                self.assertTrue(servo._dry_run)
        result = servo.dispatch(
            "config", {"dry_run": False, "confirm": True})
        self.assertTrue(result["ok"])
        self.assertFalse(servo._dry_run)

        protected = self.loco_servo.LocoServoPlugin(
            {}, "test", object(), _Proxy())
        result = protected.dispatch(
            "config", {"require_standing": False})
        self.assertEqual("CONFIRM_REQUIRED", result["code"])
        self.assertTrue(protected._require_standing)
        result = protected.dispatch(
            "config", {"require_standing": False, "confirm": True})
        self.assertTrue(result["ok"])
        self.assertFalse(protected._require_standing)

    def test_loco_servo_live_enable_and_resume_recheck_posture(self):
        proxy = _Proxy()
        servo = self.loco_servo.LocoServoPlugin(
            {}, "test", object(), proxy)
        with patch.object(servo, "_open"):
            self.assertEqual("running", servo.dispatch(
                "start", {"input_topic": "/test/velocity"})["state"])

        proxy.state = "AI_STAND_DOWN"
        enabled = servo.dispatch(
            "config", {"dry_run": False, "confirm": True})
        self.assertEqual("MOTION_GATE_REJECTED", enabled["code"])
        self.assertTrue(servo._dry_run)

        self.assertEqual("paused", servo.dispatch("pause", {})["state"])
        with patch("builtins.print") as logged:
            refused = servo.dispatch("resume", {})
            self.assertEqual("paused", refused["state"])
            logged.assert_not_called()

            proxy.state = "AI_STAND_UP"
            resumed = servo.dispatch("resume", {})
            self.assertEqual("running", resumed["state"])
            self.assertEqual(1, logged.call_count)
            self.assertIn("resumed", logged.call_args.args[0])

            # Calling resume on an already-running card is not a transition.
            self.assertEqual("running", servo.dispatch("resume", {})["state"])
            self.assertEqual(1, logged.call_count)
        servo.dispatch("stop", {})

    def test_loco_servo_refuses_other_chassis_owners(self):
        special = types.SimpleNamespace(is_running=lambda: True)
        spatial = types.SimpleNamespace(is_navigating=lambda: False)
        servo = self.loco_servo.LocoServoPlugin(
            {"dry_run": False}, "test", object(), _Proxy(),
            special_motion_plugin=special,
            controlled_spatial_plugin=spatial)
        result = servo.dispatch("start", {"input_topic": "/velocity"})
        self.assertEqual("error", result["state"])
        self.assertIn("special_motion", result["message"])

        special.is_running = lambda: False
        spatial.is_navigating = lambda: True
        result = servo.dispatch("start", {"input_topic": "/velocity"})
        self.assertEqual("error", result["state"])
        self.assertIn("controlled_spatial", result["message"])

    def test_loco_servo_watchdog_stops_after_stream_silence(self):
        servo, proxy = self._started_servo()
        now = [1000]
        servo._sink._clock = lambda: now[0]
        servo._on_message(self._velocity_message())
        self.assertEqual(1, len(proxy.moves))
        now[0] += 301
        servo._tick()
        self.assertEqual(1, proxy.stops)
        self.assertTrue(servo._sink.holding)

    def test_loco_servo_rejects_expired_and_unsupported_axis_commands(self):
        for changes in ({"stamp_ms": 1}, {"values": [0, 0, 1, 0, 0, 0]},
                        {"values": [float("nan"), 0, 0, 0, 0, 0]}, {"dof": 3}):
            with self.subTest(changes=changes):
                servo, proxy = self._started_servo()
                servo._on_message(self._velocity_message(**changes))
                self.assertEqual([], proxy.moves)
                self.assertNotEqual("APPLIED", servo._last_command["verdict"])

    def test_loco_servo_pause_and_stop_do_not_interrupt_manual_move(self):
        proxy = _Proxy()
        loco = self.device.LocoPlugin({}, "test", None, proxy)
        servo, _ = self._started_servo(proxy, loco)
        servo._on_message(self._velocity_message())
        loco.dispatch("move", {"vx": 0.2, "vy": 0, "vyaw": 0})
        count = len(proxy.moves)
        stops = proxy.stops
        servo._on_message(self._velocity_message(seq=2))
        servo._tick()
        self.assertEqual("error", servo.dispatch("resume", {})["state"])
        servo.dispatch("stop", {})
        self.assertEqual(count, len(proxy.moves))
        self.assertEqual(stops, proxy.stops)
        self.assertEqual("error", servo.dispatch(
            "start", {"input_topic": "/velocity"})["state"])

    def test_loco_servo_refuses_bad_posture_and_stops_on_sdk_failure(self):
        servo, proxy = self._started_servo()
        proxy.state = "AI_STAND_DOWN"
        servo._on_message(self._velocity_message())
        self.assertEqual([], proxy.moves)
        self.assertEqual("REFUSED", servo._last_command["verdict"])
        self.assertEqual(1, proxy.stops)
        proxy.state = "AI_STAND_UP"
        servo.dispatch("config", {"require_standing": True})
        with patch.object(proxy, "Move", side_effect=RuntimeError("RPC failed")):
            servo._on_message(self._velocity_message(seq=2))
        self.assertEqual("SDK_ERROR", servo._last_command["verdict"])
        self.assertEqual(0, servo._applied)
        self.assertEqual(2, proxy.stops)

    def test_loco_servo_config_dry_run_halts_existing_motion(self):
        servo, proxy = self._started_servo()
        servo._on_message(self._velocity_message())
        servo.dispatch("config", {"dry_run": True})
        self.assertEqual(1, proxy.stops)
        servo._on_message(self._velocity_message(seq=2))
        self.assertEqual(1, len(proxy.moves))
        denied = servo.dispatch("config", {"dry_run": False,
                                             "rotate_only": True})
        self.assertEqual("CONFIRM_REQUIRED", denied["code"])
        servo.dispatch("config", {"dry_run": False, "rotate_only": True,
                                  "confirm": True})
        servo._on_message(self._velocity_message(seq=3))
        self.assertEqual((0.0, 0.0), proxy.moves[-1][:2])
        self.assertGreater(proxy.moves[-1][2], 0)

    def test_loco_servo_preemption_waits_for_inflight_callback(self):
        proxy = _Proxy()
        loco = self.device.LocoPlugin({}, "test", None, proxy)
        servo, _ = self._started_servo(proxy, loco)
        entered, release, paused = threading.Event(), threading.Event(), threading.Event()
        def blocked_move(*args):
            entered.set()
            release.wait(2)
            proxy.moves.append(args)
            return 0
        def preempt():
            servo.pause_for_explicit_command("test")
            paused.set()
        with patch.object(proxy, "Move", side_effect=blocked_move):
            callback = threading.Thread(target=servo._on_message,
                                        args=(self._velocity_message(),))
            callback.start()
            self.assertTrue(entered.wait(1))
            takeover = threading.Thread(target=preempt)
            takeover.start()
            try:
                self.assertFalse(paused.wait(0.05))
            finally:
                release.set()
                callback.join(2)
                takeover.join(2)
        self.assertTrue(paused.is_set())
        servo._on_message(self._velocity_message(seq=2))
        self.assertEqual(1, len(proxy.moves))
        self.assertEqual(1, proxy.stops)

    def test_standard_odom_reports_missing_or_invalid_axes_as_null(self):
        samples = []
        node = self._odom_node(samples)
        msg = types.SimpleNamespace(
            velocity=[float("nan")], position=[], imu_state=None, stamp=None)
        node._accumulate_odom(msg)
        node._publish_odom(msg)
        self.assertEqual([None] * 6, samples[0]["twist"])

    def test_standard_odom_uses_fixed_10_hz_due_times(self):
        samples = []
        node = self._odom_node(samples)
        msg = types.SimpleNamespace(
            mode=2, gait_type=0, velocity=[0.1, 0.0, 0.0],
            position=[0.0, 0.0, 0.3], imu_state=self._imu(), stamp=None)
        node._latest_sport = msg
        node._accumulate_odom(msg)
        clock = {"now": 1000.0}
        with patch.object(self.device.time, "monotonic",
                          side_effect=lambda: clock["now"]):
            node._maybe_publish_odom()
            self.assertEqual(1, len(samples))
            clock["now"] = 1000.05
            node._maybe_publish_odom()
            self.assertEqual(1, len(samples))
            clock["now"] = 1000.1187
            node._maybe_publish_odom()
            self.assertEqual(2, len(samples))
        self.assertAlmostEqual(1000.1, node._last_odom_time)

    def test_odom_failure_does_not_stop_vendor_loco_state(self):
        node = self.device._StateNode.__new__(self.device._StateNode)
        vendor = []
        node.loco = types.SimpleNamespace(
            publish=lambda message: vendor.append(json.loads(message.data)))
        node.odom = types.SimpleNamespace(
            publish=lambda _message: (_ for _ in ()).throw(RuntimeError("bad odom")))
        node._odom_lock = None
        msg = types.SimpleNamespace(
            mode=2, velocity=[0.1, 0.0, 0.0], position=[0.0, 0.0, 0.3],
            imu_state=self._imu(), stamp=None)
        node._on_sport(msg)
        self.assertEqual(1, len(vendor))
        self.assertEqual(0.3, vendor[0]["body_height"])

    def test_special_and_vendor_navigation_preempt_loco_servo(self):
        proxy = _Proxy()
        servo, _ = self._started_servo(proxy)
        special = self.device.SpecialMotionPlugin({}, "test", None, proxy)
        special.attach_servo(servo)
        servo.attach_special_motion(special)
        with patch.object(special, "_start_motion",
                          return_value={"accepted": True}):
            result = special.dispatch("front_flip", {"confirm": True})
        self.assertTrue(result["accepted"])
        self.assertTrue(servo._paused)
        self.assertEqual(1, proxy.stops)

        servo._paused = False
        spatial = self.spatial.ControlledSpatialPlugin.__new__(
            self.spatial.ControlledSpatialPlugin)
        spatial._client = types.SimpleNamespace(
            call=lambda *_args: {"code": 0, "response": "{}"})
        spatial._nav_done = threading.Event()
        spatial._nav_result = None
        spatial._nav_action_id = None
        spatial._navigation_active = False
        spatial._nav_lock = threading.Lock()
        spatial._servo = servo
        servo.attach_controlled_spatial(spatial)
        with patch.object(self.spatial.threading, "Thread"):
            result = spatial.dispatch("navigate_to", {"x": 1, "y": 2})
        self.assertEqual("navigating", result["status"])
        self.assertTrue(servo._paused)
        self.assertTrue(spatial.is_navigating())
        self.assertEqual(2, proxy.stops)
        self.assertEqual("error", servo.dispatch("resume", {})["state"])

    def test_all_non_servo_chassis_owners_are_mutually_exclusive(self):
        proxy = _Proxy()
        loco = self.device.LocoPlugin({}, "test", None, proxy)
        special_busy = types.SimpleNamespace(is_running=lambda: True)
        spatial_idle = types.SimpleNamespace(is_navigating=lambda: False)
        loco.attach_special_motion(special_busy)
        loco.attach_controlled_spatial(spatial_idle)
        result = loco.dispatch(
            "move", {"vx": 0.1, "vy": 0.0, "vyaw": 0.0})
        self.assertFalse(result["accepted"])
        self.assertIn("special_motion", result["reason"])
        self.assertEqual([], proxy.moves)

        special = self.device.SpecialMotionPlugin({}, "test", None, proxy)
        special.attach_loco(types.SimpleNamespace(
            is_moving=lambda: True, motion_lock=threading.RLock()))
        result = special.dispatch("front_flip", {"confirm": True})
        self.assertFalse(result["accepted"])
        self.assertIn("loco", result["reason"])

        spatial = self.spatial.ControlledSpatialPlugin.__new__(
            self.spatial.ControlledSpatialPlugin)
        called = []
        spatial._client = types.SimpleNamespace(
            call=lambda *args: called.append(args) or {"code": 0, "response": "{}"})
        spatial._nav_done = threading.Event()
        spatial._nav_result = None
        spatial._nav_action_id = None
        spatial._navigation_active = False
        spatial._nav_lock = threading.Lock()
        spatial._servo = None
        spatial._loco = types.SimpleNamespace(is_moving=lambda: True)
        spatial._special_motion = None
        result = spatial.dispatch("navigate_to", {"x": 1, "y": 2})
        self.assertEqual(-1, result["ret"])
        self.assertIn("loco", result["reason"])
        self.assertEqual([], called)

    def test_old_loco_worker_cannot_stop_or_release_new_motion(self):
        proxy = _Proxy()
        loco = self.device.LocoPlugin({}, "test", None, proxy)
        old_event = threading.Event()
        loco._moving_owner = old_event
        loco._moving = True
        loco.dispatch("move", {"vx": 0.2, "vy": 0, "vyaw": 0})
        moves, stops = len(proxy.moves), proxy.stops
        old_event.set()
        loco._worker_move(old_event, 1.0, 0, 0)
        loco._release_move(old_event, stop=True)
        self.assertTrue(loco.is_moving())
        self.assertEqual(moves, len(proxy.moves))
        self.assertEqual(stops, proxy.stops)

    def test_invalid_loco_request_does_not_pause_navigation(self):
        proxy = _Proxy()
        loco = self.device.LocoPlugin({}, "test", None, proxy)
        servo, _ = self._started_servo(proxy, loco)
        result = loco.dispatch("move", {"vx": float("nan"), "vy": 0, "vyaw": 0})
        self.assertFalse(result["accepted"])
        self.assertFalse(servo._paused)
        self.assertEqual(0, proxy.stops)

    def test_loco_state_start_returns_both_ports_and_interface(self):
        plugin = self.device.StatePlugin.__new__(self.device.StatePlugin)
        plugin._namespace = "test"
        with patch.object(plugin, "start"):
            result = plugin.dispatch("start", {"_tool_name": "loco_state"})
        self.assertEqual(2, len(result["topic_out"]))
        self.assertEqual("motus.odom/1", result["odom_interface"]["schema"])

    def test_loco_workers_release_ownership_on_completion_and_rpc_failure(self):
        for timed in (True, False):
            with self.subTest(timed=timed):
                proxy = _Proxy()
                loco = self.device.LocoPlugin({}, "test", None, proxy)
                event = threading.Event()
                loco._moving = True
                loco._moving_owner = event
                if timed:
                    loco._transition_stop = event
                else:
                    loco._stop = event
                with patch.object(self.device, "_acp_notify"), \
                        patch.object(proxy, "Move", return_value=1):
                    if timed:
                        loco._run_timed_move("test", 0.1, 0, 0, 0.01, event)
                    else:
                        loco._run_continuous_move("test", 0.1, 0, 0, event)
                self.assertFalse(loco.is_moving())
                self.assertEqual(1, proxy.stops)

    def test_loco_servo_is_packaged_and_listed(self):
        self.assertIn("loco_servo.py", (ROOT / "Dockerfile").read_text())
        self.assertIn("camera_specs.py", (ROOT / "Dockerfile").read_text())
        self.assertIn("name: loco_servo", (ROOT / "driver.yaml").read_text())
        self.assertIn("loco_servo:", (ROOT / "config.yaml").read_text())

    def test_navi_legacy_discovery_is_inert_and_respects_disables(self):
        modules = {"device": self.device, "multimedia": self.multimedia,
                   "loco_servo": self.loco_servo, "controlled_spatial": self.spatial,
                   "slam_mapping": self.mapping, "lidar": types.SimpleNamespace(LidarPlugin=object)}
        for flags, expected in [
            ({}, True),
            ({"loco_servo": {"enabled": True}}, True),
            ({"loco_servo": {"dry_run": False, "require_standing": False}}, True),
            ({"loco_servo": {"enabled": False}}, False),
            ({"loco_servo": {"enabled": "false"}}, False),
            ({"loco": {"enabled": False}}, False),
        ]:
            with self.subTest(flags=flags), patch.dict(sys.modules, modules):
                proxy = _Proxy()
                b = self.main.Bundle({"plugins": flags}, "test", object(), proxy,
                                     None, dds_ready=False)
                names = [t["name"] for t in b.tools()]
                self.assertEqual(int(expected), names.count("loco_servo"))
                if expected:
                    info = b.call("loco_servo", {"action": "info"})
                    self.assertTrue(info["dry_run"] and info["require_standing"])
                    self.assertEqual("idle", info["state"])
                self.assertEqual(([], 0), (proxy.moves, proxy.stops))

    def test_navi_one_topic_and_pre_start_descriptor(self):
        s = self.loco_servo.LocoServoPlugin({}, "test", object(), _Proxy())
        info = s.dispatch("info", {})
        d = info["control_interface"]
        self.assertFalse(d["limits"]["zero_immediate"])
        self.assertAlmostEqual(.721, 2 * d["footprint"]["half_length"])
        self.assertEqual([], info["topic_in"])
        self.assertNotIn("confirm", s.get_tool()["inputSchema"]["x-action-params"]["config"]["params"])
        self.assertEqual(["rotate_only"], s.get_tool()["inputSchema"]["x-action-params"]["config"]["params"])
        properties = s.get_tool()["configSchema"]["properties"]
        self.assertNotIn("confirm", properties)
        for key in ("dry_run", "require_standing"):
            self.assertEqual([True], properties[key]["enum"])
            self.assertIs(True, properties[key]["default"])
        with patch.object(s, "_open") as opened:
            for args in ({"input_topics": "/a"}, {"input_topics": [None]},
                         {"input_topics": ["/a", "/b"]},
                         {"input_topic": "/a", "input_topics": ["/b"]}):
                self.assertEqual("error", s.dispatch("start", args)["state"])
            opened.assert_not_called()
            result = s.dispatch("start", {"input_topic": "/a", "input_topics": ["/a"]})
            self.assertEqual(d, result["control_interface"])
            opened.assert_called_once_with("/a")
        self.assertEqual([{"topic": "/a", "format": "control/velocity"}],
                         s.dispatch("info", {})["topic_in"])
        s.dispatch("stop", {})
        self.assertEqual([], s.dispatch("info", {})["topic_in"])
        self.assertEqual("", s.dispatch("info", {})["input"])

    def test_navi_mixed_twist_group_does_not_label_yaw_as_linear_speed(self):
        from common.control import parse_descriptor
        servo = self.loco_servo.LocoServoPlugin({}, "test", object(), _Proxy())
        desc = servo.dispatch("info", {})["control_interface"]
        self.assertEqual(["vx", "vy", "vz", "wx", "wy", "wz"], desc["joint_names"])
        self.assertEqual("m/s", desc["units"]["linear"])
        self.assertEqual("rad/s", desc["units"]["angular"])
        group, = parse_descriptor(desc).groups
        self.assertEqual(("base", 0, 6), (group.resource, group.offset, group.count))
        self.assertFalse(group.unit, "a mixed twist cannot have a single group unit")

    def test_navi_zero_axes_and_full_stop_survive_slew_limits(self):
        s, proxy = self._started_servo()
        for seq in range(1, 6):
            s._on_message(self._velocity_message(seq))
        self.assertEqual((.03, -.02, .05), proxy.moves[0])
        self.assertEqual((.10, -.10, .20), proxy.moves[-1])
        s._on_message(self._velocity_message(6, values=[0, 0, 0, 0, 0, .20]))
        # A large cancellation must neither retain forward motion nor issue a
        # Move with a raw step above the declared limit. Brake, then re-ramp.
        self.assertEqual((5, 1), (len(proxy.moves), proxy.stops))
        self.assertEqual([0.] * 6, s.dispatch("info", {})["last"]["output"])
        s._on_message(self._velocity_message(7, values=[0, 0, 0, 0, 0, .20]))
        self.assertEqual((0., 0., .05), proxy.moves[-1])
        self.assertEqual((6, 1), (len(proxy.moves), proxy.stops))
        s._on_message(self._velocity_message(8, values=[0] * 6))
        self.assertEqual((6, 2), (len(proxy.moves), proxy.stops))
        self.assertEqual([0.] * 6, s.dispatch("info", {})["last"]["output"])
        s._on_message(self._velocity_message(9))
        self.assertEqual((.03, -.02, .05), proxy.moves[-1])
        s._on_message(self._velocity_message(10, values=[0, 0, 0, 0, 0, .10]))
        self.assertEqual((0., 0., .10), proxy.moves[-1])
        self.assertEqual(2, proxy.stops)

    def test_navi_large_partial_zero_stops_once_and_latches_vendor_failure(self):
        s, proxy = self._started_servo()
        for seq in range(1, 9):
            s._on_message(self._velocity_message(seq, values=[.2, 0, 0, 0, 0, .2]))
        with patch.object(proxy, "StopMove", return_value=3104) as brake:
            for seq in (9, 10, 11):
                s._on_message(self._velocity_message(seq, values=[0, 0, 0, 0, 0, .2]))
            brake.assert_called_once()
            self.assertEqual(8, len(proxy.moves))
            info = s.dispatch("info", {})
            self.assertEqual("paused", info["state"])
            self.assertEqual("SDK_ERROR", info["last"]["verdict"])
            self.assertNotIn("output", info["last"])
            self.assertIn("3104", info["stop_error"])

    def test_navi_idle_zero_stream_does_not_flood_stop_rpc(self):
        s, proxy = self._started_servo()
        for seq in range(1, 21):
            s._on_message(self._velocity_message(seq, values=[0] * 6))
        self.assertEqual(([], 0), (proxy.moves, proxy.stops))
        for seq in range(21, 26):
            s._on_message(self._velocity_message(seq))
        for seq in range(26, 46):
            s._on_message(self._velocity_message(seq, values=[0] * 6))
        self.assertEqual((5, 1), (len(proxy.moves), proxy.stops))
        info = s.dispatch("info", {})
        self.assertEqual(1, info["holds"])
        self.assertEqual(45, info["last"]["seq"])
        self.assertEqual([0.] * 6, info["last"]["output"])
        s._on_message(self._velocity_message(46))
        self.assertEqual((.03, -.02, .05), proxy.moves[-1])

    def test_navi_slow_live_config_cannot_block_pause_or_arm_changed_session(self):
        proxy = _Proxy()
        s = self.loco_servo.LocoServoPlugin({}, "test", object(), proxy)
        with patch.object(s, "_open"):
            s.dispatch("start", {"input_topic": "/cmd"})
        entered, release, paused = threading.Event(), threading.Event(), threading.Event()
        results = []

        def slow_state():
            entered.set()
            release.wait(3)
            return 0, {"fsm_name": "AI_STAND_UP"}

        def configure():
            results.append(s.dispatch("config", {"dry_run": False, "confirm": True}))

        def halt():
            s.dispatch("pause", {})
            paused.set()

        with patch.object(proxy, "GetState", side_effect=slow_state):
            worker = threading.Thread(target=configure)
            worker.start()
            self.assertTrue(entered.wait(1))
            interrupt = threading.Thread(target=halt)
            interrupt.start()
            try:
                self.assertTrue(paused.wait(1))
            finally:
                release.set()
                worker.join(2)
                interrupt.join(2)
        self.assertFalse(results[0]["ok"])
        self.assertEqual("SESSION_CHANGED", results[0]["code"])
        self.assertEqual("paused", results[0]["state"])
        self.assertTrue(s.dispatch("info", {})["dry_run"])
        self.assertEqual("paused", s.dispatch("info", {})["state"])
        self.assertEqual(([], 0), (proxy.moves, proxy.stops))

    def test_navi_untrusted_zero_cannot_override_arbitration(self):
        s, proxy = self._started_servo()
        s._on_message(self._velocity_message(2, priority=50))
        for seq, kwargs in [(2, {}), (3, {"stamp_ms": 1}), (4, {"mode": "other"}),
                            (5, {"source": "secondary", "priority": 1})]:
            s._on_message(self._velocity_message(seq, values=[0] * 6, **kwargs))
            self.assertIn(s._last_command["verdict"], {"REJECTED", "DROPPED"})
        self.assertEqual((1, 0), (len(proxy.moves), proxy.stops))

    def test_navi_rejects_invalid_raw_axes_before_slew(self):
        s, proxy = self._started_servo()
        s._on_message(self._velocity_message())
        for value in (.31, True, 10 ** 400, float("nan"), None):
            s._on_message(self._velocity_message(2, values=[value, 0, 0, 0, 0, 0]))
            self.assertEqual("REJECTED", s._last_command["verdict"])
        self.assertEqual(1, len(proxy.moves))

    def test_navi_expiry_uses_shorter_of_observation_and_ttl(self):
        for age, expiry in [(0, 200), (470, 30)]:
            with self.subTest(age=age):
                s, proxy = self._started_servo()
                stamp, clock = int(time.time() * 1000), [1000]
                s._sink._clock = lambda: clock[0]
                s._sink._wall_clock = lambda: stamp
                with patch.object(time, "time", return_value=stamp / 1000):
                    for seq in (1, 2, 3):
                        s._on_message(self._velocity_message(
                            seq, stamp_ms=stamp, obs_stamp_ms=stamp - age, ttl_ms=200))
                    clock[0] += expiry - 1
                    s._tick()
                    self.assertEqual(0, proxy.stops)
                    clock[0] += 1
                    s._tick()
                    self.assertEqual(1, proxy.stops)
                    s._on_message(self._velocity_message(4, stamp_ms=stamp))
                    self.assertEqual((.03, -.02, .05), proxy.moves[-1])

    def test_navi_delayed_posture_rpc_cannot_revive_a_command(self):
        s, proxy = self._started_servo()
        stamp = int(time.time() * 1000)
        s._sink._wall_clock = lambda: stamp
        with patch.object(time, "time", return_value=(stamp + 250) / 1000):
            s._on_message(self._velocity_message(1, stamp_ms=stamp, ttl_ms=200))
        self.assertEqual(([], 1), (proxy.moves, proxy.stops))
        self.assertEqual("REFUSED", s._last_command["verdict"])

    def test_navi_expiry_cannot_be_overwritten_by_the_next_message(self):
        s, proxy = self._started_servo()
        clock = [1000]
        s._sink._clock = lambda: clock[0]
        for seq in range(1, 5):
            s._on_message(self._velocity_message(seq, ttl_ms=200))
        clock[0] += 201
        s._on_message(self._velocity_message(5))
        self.assertEqual(1, proxy.stops)
        self.assertEqual((.03, -.02, .05), proxy.moves[-1])

    def test_navi_expired_dry_run_has_no_live_side_effect(self):
        proxy = _Proxy()
        s = self.loco_servo.LocoServoPlugin({}, "test", object(), proxy)
        with patch.object(s, "_open"):
            s.dispatch("start", {"input_topic": "/test"})
        clock = [1000]
        s._sink._clock = lambda: clock[0]
        s._on_message(self._velocity_message())
        self.assertTrue(s.dispatch("config", {"dry_run": False, "confirm": True})["ok"])
        clock[0] += 301
        s._tick()
        self.assertEqual(([], 0), (proxy.moves, proxy.stops))

    def test_navi_failed_timer_or_executor_leaves_no_active_callback(self):
        for failure in ("timer", "add"):
            with self.subTest(failure=failure):
                callbacks = []
                destroyed = []
                node = types.SimpleNamespace(
                    create_subscription=lambda _, topic, cb, depth: callbacks.append(cb) or object(),
                    create_timer=lambda period, cb, **kw: None if failure == "timer" else object(),
                    destroy_node=lambda: destroyed.append(True))
                executor = types.SimpleNamespace(add_node=lambda _: False, remove_node=lambda _: None)
                proxy = _Proxy()
                s = self.loco_servo.LocoServoPlugin({"dry_run": False}, "test", executor, proxy)
                with patch("rclpy.node.Node", return_value=node):
                    self.assertEqual("error", s.dispatch("start", {"input_topic": "/a"})["state"])
                self.assertEqual([True], destroyed)
                self.assertEqual("idle", s.dispatch("info", {})["state"])
                with patch.object(s, "_open"):
                    s.dispatch("start", {"input_topic": "/b"})
                callbacks[0](self._velocity_message())
                self.assertEqual([], proxy.moves)

    def test_navi_rechecks_exact_posture_for_each_move(self):
        s, proxy = self._started_servo()
        s._on_message(self._velocity_message())
        for seq, name in enumerate(("AI_FALL", "NOT_WALKING", "MOVE_ERROR"), 2):
            proxy.state = name
            s._on_message(self._velocity_message(seq))
            self.assertEqual("REFUSED", s._last_command["verdict"])
        self.assertEqual(1, len(proxy.moves))
        self.assertEqual(1, proxy.stops)
        proxy.state = "AI_STAND_UP"
        s._on_message(self._velocity_message(5))
        self.assertEqual(2, len(proxy.moves))
        proxy.state = "AI_FALL"
        s._on_message(self._velocity_message(6))
        self.assertEqual(2, proxy.stops)

    def test_navi_persistent_refusal_only_brakes_once_per_live_window(self):
        s, proxy = self._started_servo()
        with patch.object(proxy, "GetState", return_value=(3104, {})) as read:
            for seq in range(1, 21):
                s._on_message(self._velocity_message(seq))
            self.assertEqual(20, read.call_count)
        self.assertEqual(([], 1), (proxy.moves, proxy.stops))
        self.assertEqual(20, s.dispatch("info", {})["refused"])
        s.dispatch("pause", {})
        self.assertEqual(2, proxy.stops)
        s.dispatch("resume", {})
        proxy.state = "AI_FALL"
        with patch.object(proxy, "StopMove", return_value=3104) as stop:
            s._on_message(self._velocity_message(21))
            s._on_message(self._velocity_message(22))
            stop.assert_called_once()
        self.assertEqual("paused", s.dispatch("info", {})["state"])
        self.assertIn("3104", s._stop_error)

    def test_navi_expiry_pause_counts_triggering_frame_once(self):
        s, proxy = self._started_servo()
        clock = [1000]
        s._sink._clock = lambda: clock[0]
        s._on_message(self._velocity_message(ttl_ms=200))
        clock[0] += 205
        with patch.object(proxy, "StopMove", return_value=3104) as stop:
            s._on_message(self._velocity_message(2))
            stop.assert_called_once()
        self.assertEqual(1, s.dispatch("info", {})["dropped_while_paused"])
        self.assertEqual("SDK_ERROR", s._last_command["verdict"])

    def test_navi_no_replay_across_pause_and_restart(self):
        s, proxy = self._started_servo()
        for seq in range(1, 5):
            s._on_message(self._velocity_message(seq))
        old = s._sink
        s.dispatch("pause", {})
        s.dispatch("pause", {})
        self.assertEqual(1, proxy.stops)
        stamp = int(time.time() * 1000)
        with patch.object(time, "time", return_value=(stamp + 50) / 1000):
            s.dispatch("resume", {})
            s._on_message(self._velocity_message(5, stamp_ms=stamp))
            self.assertEqual(4, len(proxy.moves))
            self.assertEqual("REJECTED", s._last_command["verdict"])
            self.assertIn("predates", s._last_command["reason"])
            self.assertEqual(5, s._last_command["seq"])
            self.assertEqual(1, s._sink.stats()["counters"]["rejected"])
            s._on_message(self._velocity_message(4))
            self.assertEqual(4, len(proxy.moves))
            self.assertEqual("DROPPED", s._last_command["verdict"])
            self.assertIn("seq", s._last_command["reason"])
            s._on_message(self._velocity_message(6))
            self.assertEqual((.03, -.02, .05), proxy.moves[-1])
        s.dispatch("stop", {})
        with patch.object(s, "_open"):
            s.dispatch("start", {"input_topics": ["/new"]})
        s._on_message(self._velocity_message(9), old)
        self.assertEqual(5, len(proxy.moves))
        with patch.object(s._sink, "tick") as tick:
            s._tick(old)
            tick.assert_not_called()
        s._on_message(self._velocity_message(1))
        self.assertEqual(6, len(proxy.moves))

    def test_navi_stop_rpc_failure_is_visible_and_blocks_new_motion(self):
        s, proxy = self._started_servo()
        s._on_message(self._velocity_message())
        with patch.object(proxy, "StopMove", return_value=3104):
            s._on_message(self._velocity_message(2, values=[0] * 6))
            info = s.dispatch("info", {})
            self.assertIn("3104", info["stop_error"])
            self.assertEqual("SDK_ERROR", info["last"]["verdict"])
            self.assertEqual("error", s.dispatch("resume", {})["state"])
            self.assertEqual("error", s.dispatch("stop", {})["state"])
            s._on_message(self._velocity_message(3))
        self.assertEqual(1, len(proxy.moves))
        self.assertEqual("idle", s.dispatch("stop", {})["state"])

    def test_navi_refuses_malformed_payload_and_missing_observation(self):
        s, proxy = self._started_servo()
        source = "mcp__actucore__navi"
        for producer in (source, "mcp__actucore__vla", "another-policy"):
            with self.subTest(producer=producer):
                msg = self._velocity_message(source=producer)
                command = json.loads(msg.data)
                del command["obs_stamp_ms"]
                msg.data = json.dumps(command)
                s._on_message(msg)
                self.assertEqual("REJECTED", s._last_command["verdict"])
        for args in ({"source": source, "obs_stamp_ms": None}, {"gripper": {}}, {"gripper": .3}):
            with self.subTest(args=args):
                s._on_message(self._velocity_message(**args))
                self.assertEqual("REJECTED", s._last_command["verdict"])
        self.assertEqual(([], 0), (proxy.moves, proxy.stops))
        s._on_message(self._velocity_message(source=source, obs_stamp_ms=int(time.time() * 1000)))
        self.assertEqual(1, len(proxy.moves))

    def test_navi_live_filter_change_stops_first_and_rolls_back_on_failure(self):
        for ret in (0, 3104):
            with self.subTest(ret=ret):
                s, proxy = self._started_servo()
                s._on_message(self._velocity_message())
                before = []

                def stop():
                    before.append(s._rotate_only)
                    return ret

                with patch.object(proxy, "StopMove", side_effect=stop):
                    result = s.dispatch("config", {"rotate_only": True})
                self.assertEqual([False], before)
                self.assertTrue(result["stop_requested"])
                self.assertEqual(ret == 0, result["ok"])
                self.assertEqual(ret == 0, s._rotate_only)
                s._on_message(self._velocity_message(2))
                self.assertEqual(1 if ret else 2, len(proxy.moves))
                if ret == 0:
                    self.assertEqual((0., 0., .05), proxy.moves[-1])

    def test_navi_slow_posture_cannot_block_watchdog_or_cross_pause(self):
        for pause in (True, False):
            with self.subTest(pause=pause):
                s, proxy = self._started_servo()
                now = [1000]
                s._sink._clock = lambda: now[0]
                s._on_message(self._velocity_message(ttl_ms=200))
                entered, release, done = threading.Event(), threading.Event(), threading.Event()

                def read():
                    entered.set()
                    release.wait(3)
                    return 0, {"fsm_name": "AI_STAND_UP"}

                def interrupt():
                    if pause:
                        s.dispatch("pause", {})
                    else:
                        now[0] += 201
                        s._tick()
                    done.set()

                with patch.object(proxy, "GetState", side_effect=read):
                    reader = threading.Thread(target=s._on_message, args=(self._velocity_message(2),))
                    reader.start()
                    self.assertTrue(entered.wait(1))
                    other = threading.Thread(target=interrupt)
                    other.start()
                    try:
                        self.assertTrue(done.wait(1))
                        self.assertEqual(1, proxy.stops)
                    finally:
                        release.set()
                        reader.join(2)
                        other.join(2)
                self.assertEqual(1, len(proxy.moves))
                self.assertEqual(1, proxy.stops)

    def test_navi_failed_stop_denies_handoff_before_issuing_other_actions(self):
        for first in ("move", "front_flip", "navigate_to", "resume_navigation"):
            with self.subTest(first=first):
                proxy = _Proxy()
                loco = self.device.LocoPlugin({}, "test", None, proxy)
                s, _ = self._started_servo(proxy, loco)
                special = self.device.SpecialMotionPlugin({}, "test", None, proxy)
                special.attach_servo(s)
                s.attach_special_motion(special)
                nav = self.spatial.ControlledSpatialPlugin.__new__(self.spatial.ControlledSpatialPlugin)
                nav._nav_lock = threading.Lock()
                nav._nav_done = threading.Event()
                nav._nav_action_id = None
                nav._navigation_active = False
                nav._loco = None
                nav._client = types.SimpleNamespace(call=lambda *args: self.fail("unexpected nav RPC"))
                nav.attach_servo(s)
                s.attach_controlled_spatial(nav)
                s._on_message(self._velocity_message())
                calls = {
                    "move": (loco, {"vx": .1, "vy": 0, "vyaw": 0}),
                    "front_flip": (special, {"confirm": True}),
                    "navigate_to": (nav, {"x": 1, "y": 1}),
                    "resume_navigation": (nav, {}),
                }
                with patch.object(proxy, "StopMove", return_value=3104) as stop, \
                        patch.object(special, "_start_motion") as start_motion:
                    for action in (first, *calls):
                        target, args = calls[action]
                        result = target.dispatch(action, args)
                        self.assertIs(result["accepted"], False)
                        self.assertIn("3104", result["reason"])
                        self.assertNotIn("action_id", result)
                    start_motion.assert_not_called()
                    self.assertEqual(1, stop.call_count)
                    self.assertEqual(1, len(proxy.moves))
                    self.assertFalse(nav.is_navigating())
                    self.assertIsNone(nav._nav_action_id)
                    self.assertFalse(loco.is_moving())
                    self.assertEqual(0, loco.dispatch("get_state", {})["ret"])
                self.assertEqual("idle", s.dispatch("stop", {})["state"])
                self.assertTrue(loco.dispatch("move", calls["move"][1])["accepted"])

    def test_navi_posture_owns_chassis_until_matching_completion(self):
        for initial in ("AI_FREE_WALK", "AI_STAND_UP"):
            with self.subTest(initial=initial):
                proxy = _Proxy()
                loco = self.device.LocoPlugin({}, "test", None, proxy)
                s, _ = self._started_servo(proxy, loco)
                s._on_message(self._velocity_message(1))
                proxy.state = initial
                nav = self.spatial.ControlledSpatialPlugin.__new__(self.spatial.ControlledSpatialPlugin)
                nav.attach_loco(loco)
                nav._special_motion = None
                nav._client = types.SimpleNamespace(call=lambda *a: self.fail("unexpected nav RPC"))
                checked = []

                def interleave(delay):
                    if checked:
                        return
                    checked.append(delay)
                    self.assertTrue(loco.is_moving())
                    self.assertEqual("paused", s.dispatch("info", {})["state"])
                    self.assertEqual("error", s.dispatch("resume", {})["state"])
                    s._on_message(self._velocity_message(2))
                    self.assertEqual(1, len(proxy.moves))
                    self.assertEqual(-1, nav.dispatch("navigate_to", {"x": 1})["ret"])
                    self.assertFalse(loco.dispatch("move", {"vx": .1, "vy": 0, "vyaw": 0})["accepted"])
                    self.assertEqual(0, loco.dispatch("get_state", {})["ret"])

                with patch.object(threading.Thread, "start", autospec=True) as start, \
                        patch.object(time, "sleep", side_effect=interleave), \
                        patch.object(self.device, "_acp_notify") as notify:
                    result = loco.dispatch("stand_down", {})
                    self.assertTrue(result["accepted"])
                    self.assertTrue(loco.is_moving())
                    start.call_args.args[0].run()
                self.assertEqual([.2 if initial == "AI_FREE_WALK" else .25], checked)
                self.assertEqual(1, proxy.stops)
                self.assertEqual("AI_STAND_DOWN", proxy.state)
                self.assertFalse(loco.is_moving())
                notify.assert_called_once()
                self.assertEqual((result["action_id"], "completed"), notify.call_args.args[:2])

    def test_navi_posture_cancellation_cannot_drive_or_release_new_owner(self):
        for cancel_before_start in (False, True):
            with self.subTest(cancel_before_start=cancel_before_start):
                proxy = _Proxy()
                loco = self.device.LocoPlugin({}, "test", None, proxy)
                s, _ = self._started_servo(proxy, loco)
                proxy.state = "AI_FREE_WALK"
                newer = []

                def cancel_and_replace(*_):
                    loco.dispatch("stop", {})
                    newer.append(loco.dispatch("balance_stand", {}))

                with patch.object(threading.Thread, "start", autospec=True) as start, \
                        patch.object(self.device, "_acp_notify") as notify, \
                        patch.object(proxy, "StandDown") as down:
                    result = loco.dispatch("stand_down", {})
                    worker = start.call_args.args[0]
                    if cancel_before_start:
                        cancel_and_replace()
                    with patch.object(time, "sleep", side_effect=cancel_and_replace):
                        worker.run()
                    down.assert_not_called()
                    self.assertEqual(1, len(newer))
                    self.assertTrue(loco.is_moving())
                    self.assertEqual("error", s.dispatch("resume", {})["state"])
                    self.assertEqual((result["action_id"], "cancelled"), notify.call_args.args[:2])
                    with patch.object(time, "sleep"):
                        start.call_args.args[0].run()
                    self.assertEqual((newer[0]["action_id"], "completed"), notify.call_args.args[:2])
                    self.assertEqual(2, notify.call_count)
                    self.assertFalse(loco.is_moving())

    def test_navi_posture_validates_before_preemption_and_refuses_failed_stop(self):
        proxy = _Proxy()
        loco = self.device.LocoPlugin({}, "test", None, proxy)
        s, _ = self._started_servo(proxy, loco)
        s._on_message(self._velocity_message(1))
        self.assertFalse(loco.dispatch("stand_up", {})["accepted"])
        self.assertEqual("running", s.dispatch("info", {})["state"])
        self.assertEqual(0, proxy.stops)
        with patch.object(proxy, "StopMove", return_value=3104), \
                patch.object(proxy, "StandDown") as down, patch.object(threading.Thread, "start") as start:
            result = loco.dispatch("stand_down", {})
            self.assertFalse(result["accepted"])
            self.assertEqual("SERVO_STOP_FAILED", result["error"])
            self.assertNotIn("action_id", result)
            down.assert_not_called()
            start.assert_not_called()
            self.assertFalse(loco.is_moving())

    def test_navi_posture_dry_pause_cannot_substitute_for_vendor_stop(self):
        for stop_result in (3104, False, TimeoutError("unavailable")):
            with self.subTest(stop_result=stop_result):
                proxy = _Proxy()
                loco = self.device.LocoPlugin({}, "test", None, proxy)
                s = self.loco_servo.LocoServoPlugin({}, "test", object(), proxy, loco_plugin=loco)
                with patch.object(s, "_open"):
                    s.dispatch("start", {"input_topic": "/test/velocity"})
                proxy.state = "AI_FREE_WALK"
                with patch.object(threading.Thread, "start", autospec=True) as start, \
                        patch.object(self.device, "_acp_notify") as notify, \
                        patch.object(proxy, "StopMove", side_effect=[stop_result]) as stop, \
                        patch.object(proxy, "StandDown") as down:
                    result = loco.dispatch("stand_down", {})
                    start.call_args.args[0].run()
                    stop.assert_called_once()
                    down.assert_not_called()
                    notify.assert_called_once()
                    self.assertEqual((result["action_id"], "error"), notify.call_args.args[:2])
                    self.assertEqual("paused", s.dispatch("info", {})["state"])
                    self.assertEqual("error", s.dispatch("resume", {})["state"])
                    self.assertTrue(loco.is_moving())
                    self.assertEqual("error", loco.dispatch("info", {})["state"])

    def test_navi_posture_cancel_by_stop_move_prevents_delayed_stand_down(self):
        proxy = _Proxy()
        loco = self.device.LocoPlugin({}, "test", None, proxy)
        s, _ = self._started_servo(proxy, loco)
        proxy.state = "AI_FREE_WALK"
        with patch.object(threading.Thread, "start", autospec=True) as start, \
                patch.object(self.device, "_acp_notify") as notify, \
                patch.object(proxy, "StandDown") as down:
            result = loco.dispatch("stand_down", {})
            posture = start.call_args.args[0]
            stop = loco.dispatch("stop_move", {})
            posture.run()
            down.assert_not_called()
            self.assertEqual((result["action_id"], "cancelled"), notify.call_args.args[:2])
            self.assertEqual("error", s.dispatch("resume", {})["state"])
            start.call_args.args[0].run()
            self.assertEqual((stop["action_id"], "completed"), notify.call_args.args[:2])
            self.assertEqual(2, notify.call_count)
            self.assertFalse(loco.is_moving())

    def test_navi_posture_failed_cancel_blocks_motion_until_stop_succeeds(self):
        proxy = _Proxy()
        loco = self.device.LocoPlugin({}, "test", None, proxy)
        s, _ = self._started_servo(proxy, loco)
        proxy.state = "AI_FREE_WALK"
        with patch.object(threading.Thread, "start", autospec=True) as start, \
                patch.object(self.device, "_acp_notify") as notify:
            result = loco.dispatch("stand_down", {})
            with patch.object(proxy, "StopMove", return_value=3104):
                stopped = loco.dispatch("stop", {})
            start.call_args.args[0].run()
            self.assertEqual((result["action_id"], "cancelled"), notify.call_args.args[:2])
            self.assertEqual("error", stopped["state"])
            self.assertEqual(3104, stopped["ret"])
            self.assertTrue(loco.is_moving())
            self.assertEqual("error", s.dispatch("resume", {})["state"])
            self.assertFalse(loco.dispatch("move", {"vx": .1, "vy": 0, "vyaw": 0})["accepted"])
            self.assertEqual("idle", loco.dispatch("stop", {})["state"])
            self.assertFalse(loco.is_moving())
            self.assertEqual("running", s.dispatch("resume", {})["state"])

    def test_navi_posture_stale_stop_worker_cannot_stabilize_over_new_owner(self):
        proxy = _Proxy()
        loco = self.device.LocoPlugin({}, "test", None, proxy)
        s, _ = self._started_servo(proxy, loco)
        s.dispatch("pause", {})
        seen = []

        def replace_during_confirmation():
            seen.append(s.dispatch("resume", {})["state"])
            loco.dispatch("stop", {})
            seen.append(s.dispatch("resume", {})["state"])
            return "AI_FREE_WALK", {}, None

        with patch.object(threading.Thread, "start", autospec=True) as start, \
                patch.object(self.device, "_acp_notify") as notify, \
                patch.object(loco, "_read_state", side_effect=replace_during_confirmation):
            result = loco.dispatch("stop_move", {})
            start.call_args.args[0].run()
            self.assertEqual(["error", "running"], seen)
            self.assertEqual(0, proxy.balance_stands)
            self.assertEqual((result["action_id"], "cancelled"), notify.call_args.args[:2])
            self.assertFalse(loco.is_moving())

    def test_navi_posture_worker_start_failure_does_not_leave_orphan_action(self):
        for initial in ("AI_STAND_UP", "AI_FREE_WALK"):
            with self.subTest(initial=initial):
                proxy = _Proxy()
                loco = self.device.LocoPlugin({}, "test", None, proxy)
                s, _ = self._started_servo(proxy, loco)
                proxy.state = initial
                with patch.object(threading.Thread, "start", side_effect=RuntimeError("unavailable")):
                    result = loco.dispatch("stand_down", {})
                self.assertFalse(result["accepted"])
                self.assertNotIn("action_id", result)
                self.assertIn("unavailable", result["reason"])
                self.assertEqual(initial == "AI_STAND_UP", loco.is_moving())
                self.assertEqual("paused", s.dispatch("info", {})["state"])
                self.assertEqual("idle", loco.dispatch("stop", {})["state"])
                self.assertFalse(loco.is_moving())

    def test_navi_posture_timed_move_stop_error_cannot_release_servo(self):
        proxy = _Proxy()
        loco = self.device.LocoPlugin({}, "test", None, proxy)
        s, _ = self._started_servo(proxy, loco)
        with patch.object(threading.Thread, "start", autospec=True) as start, \
                patch.object(self.device, "_acp_notify") as notify:
            result = loco.dispatch("move", {"vx": .1, "vy": 0, "vyaw": 0, "duration": .01})
            with patch.object(proxy, "StopMove", return_value=3104):
                start.call_args.args[0].run()
            notify.assert_called_once()
            self.assertEqual((result["action_id"], "error"), notify.call_args.args[:2])
            self.assertIn("3104", loco.dispatch("info", {})["stop_error"])
            self.assertEqual("error", s.dispatch("resume", {})["state"])
            self.assertEqual("idle", loco.dispatch("stop", {})["state"])
            self.assertEqual("running", s.dispatch("resume", {})["state"])

    def test_navi_posture_thread_failure_stops_displaced_move_once(self):
        for action in ("stop_move", "stand_down"):
            for stop_ret in (0, 3104):
                with self.subTest(action=action, stop_ret=stop_ret):
                    proxy = _Proxy()
                    loco = self.device.LocoPlugin({}, "test", None, proxy)
                    with patch.object(threading.Thread, "start", autospec=True) as start, \
                            patch.object(self.device, "_acp_notify") as notify, \
                            patch.object(proxy, "StopMove", return_value=stop_ret) as stop, \
                            patch.object(proxy, "StandDown") as down:
                        moving = loco.dispatch("move", {"vx": .1, "vy": 0, "vyaw": 0, "duration": 1})
                        worker = start.call_args.args[0]
                        proxy.state = "AI_FREE_WALK"
                        start.side_effect = RuntimeError("unavailable")
                        result = loco.dispatch(action, {})
                        self.assertFalse(result["accepted"])
                        worker.run()
                        stop.assert_called_once()
                        down.assert_not_called()
                        self.assertEqual(stop_ret, result["stop_ret"])
                        self.assertEqual(bool(stop_ret), loco.is_moving())
                        self.assertEqual((moving["action_id"], "cancelled"), notify.call_args.args[:2])

    def test_navi_posture_poll_retries_a_read_without_reissuing_motion(self):
        proxy = _Proxy()
        loco = self.device.LocoPlugin({}, "test", None, proxy)
        good = (0, {"fsm_name": "AI_STAND_DOWN"})
        for failure in ((3104, {}), RuntimeError("RPC"), None):
            with self.subTest(failure=failure), patch.object(time, "sleep"), \
                    patch.object(proxy, "GetState", side_effect=[good, failure, good, good]) as read, \
                    patch.object(proxy, "StandDown") as down, patch.object(self.device, "_acp_notify") as notify:
                loco._chassis_action_id = "posture"
                loco._run_chassis_action("posture", "stand_down", loco._await_posture,
                                         ("stand_down", "STAND_DOWN"))
                notify.assert_called_once()
                self.assertEqual(("posture", "completed"), notify.call_args.args[:2])
                self.assertEqual(4, read.call_count)
                down.assert_not_called()
                self.assertFalse(loco.is_moving())

    def test_navi_posture_poll_cancel_or_deadline_cannot_confirm_from_late_sample(self):
        for cancel in (True, False):
            with self.subTest(cancel=cancel):
                proxy = _Proxy()
                loco = self.device.LocoPlugin({}, "test", None, proxy)
                loco._chassis_action_id = "first"
                clock = [0.]
                def wait(_seconds):
                    if cancel:
                        loco._chassis_action_id = "other"
                    else:
                        clock[0] = 20.
                with patch.object(time, "monotonic", side_effect=lambda: clock[0]), \
                        patch.object(time, "sleep", side_effect=wait), \
                        patch.object(proxy, "GetState", return_value=(3104, {})) as read, \
                        patch.object(self.device, "_acp_notify") as notify:
                    loco._run_chassis_action("first", "stand_down", loco._await_posture,
                                             ("stand_down", "STAND_DOWN"))
                    read.assert_called_once()
                    self.assertEqual(("first", "cancelled" if cancel else "error"), notify.call_args.args[:2])
                    self.assertEqual(not cancel, bool(loco._stop_error))

    def test_navi_posture_after_stop_requires_raw_stationary_posture(self):
        for reading in ((0, {"fsm_name": "AI_FREE_WALK"}), (0, {"fsm_name": "AI_FALL"}),
                        (0, {"fsm_name": "NOT_STANDING"}), (3104, {})):
            with self.subTest(reading=reading):
                proxy = _Proxy()
                loco = self.device.LocoPlugin({}, "test", None, proxy)
                proxy.state = "AI_FREE_WALK"
                loco._state_hint = "BALANCE_STAND"
                with patch.object(threading.Thread, "start", autospec=True) as start, \
                        patch.object(self.device, "_acp_notify") as notify, patch.object(time, "sleep"), \
                        patch.object(proxy, "StandDown", return_value=0) as down:
                    result = loco.dispatch("stand_down", {})
                    down.assert_not_called()
                    with patch.object(proxy, "GetState", return_value=reading):
                        start.call_args.args[0].run()
                    self.assertEqual(1, proxy.stops)
                    down.assert_not_called()
                    self.assertEqual((result["action_id"], "error"), notify.call_args.args[:2])
                    self.assertTrue(loco._stop_error)

    def test_navi_posture_unknown_result_blocks_stale_standing_feedback(self):
        proxy = _Proxy()
        loco = self.device.LocoPlugin({}, "test", None, proxy)
        s, _ = self._started_servo(proxy, loco)
        with patch.object(threading.Thread, "start", autospec=True) as start, \
                patch.object(self.device, "_acp_notify") as notify:
            result = loco.dispatch("stand_down", {})
            with patch.object(proxy, "GetState", return_value=(3104, {})) as read:
                start.call_args.args[0].run()
            self.assertEqual(2, read.call_count)
            self.assertEqual((result["action_id"], "error"), notify.call_args.args[:2])
            proxy.state = "AI_STAND_UP"
            self.assertEqual("error", s.dispatch("resume", {})["state"])
            s._on_message(self._velocity_message(1))
            self.assertEqual([], proxy.moves)
            self.assertEqual("error", loco.dispatch("info", {})["state"])
            self.assertEqual("idle", loco.dispatch("stop", {})["state"])
            self.assertFalse(loco.is_moving())

    def test_navi_operator_sees_serial_rpc_limits_and_counted_rejections(self):
        p = _Proxy()
        s, _ = self._started_servo(p)
        with patch.object(_Proxy, "SPORT_TIMEOUT_S", 7., create=True), \
                patch.object(_Proxy, "SPORT_SDK_TIMEOUT_S", 5., create=True):
            timing = s.dispatch("info", {})["timing"]
            self.assertEqual(7000, timing["sport_timeout_ms"])
            self.assertEqual(5000, timing["sport_sdk_timeout_ms"])
            self.assertEqual(14000, timing["one_query_then_stop_budget_ms"])
            self.assertIsNone(timing["stop_latency_upper_bound_ms"])
            self.assertEqual(300, timing["watchdog_ms"])
            self.assertEqual(500, timing["max_obs_age_ms"])
        s._on_message(self._velocity_message(values=[.31, 0, 0, 0, 0, 0]))
        info = s.dispatch("info", {})
        self.assertEqual("REJECTED", info["last"]["verdict"])
        self.assertEqual(1, sum(info["sink_counters"].values()))
        self.assertEqual([], p.moves)

    def test_navi_exact_states_agree_with_loco_and_unknown_is_not_stopped(self):
        p = _Proxy()
        loco = self.device.LocoPlugin({}, "test", None, p)
        # Probe both gates with the same FSM. A handover would call the fake
        # StopMove and change its state to AI_STAND_UP before the second check.
        s, _ = self._started_servo(p)
        for state in ("NOT_WALKING", "MOVE_ERROR", "RUN_FAULT", "AI_WALKING"):
            p.state = state
            self.assertTrue(s._posture_problem())
            self.assertFalse(loco.dispatch("move", {"vx": .1, "vy": 0, "vyaw": 0})["accepted"])
            self.assertFalse(loco.dispatch("stand_down", {})["accepted"])
        self.assertEqual([], p.moves)
        self.assertEqual(0, p.stops)
        for state in ("STANDING", "AI_FREE_WALK", "AI_STAND_UP"):
            p.state = state
            self.assertFalse(s._posture_problem())
            self.assertTrue(state in loco._STANDING or loco._is_moving(state))
        s.dispatch("stop", {})
        with patch.object(threading.Thread, "start", autospec=True) as start, \
                patch.object(self.device, "_acp_notify") as notify:
            result = loco.dispatch("stop_move", {})
            p.state = "NOT_WALKING"
            with patch.object(p, "StopMove", return_value=0):
                start.call_args.args[0].run()
            self.assertEqual((result["action_id"], "error"), notify.call_args.args[:2])
            self.assertEqual(0, p.balance_stands)

    def test_navi_joystick_only_explicit_enable_survives_latched_stop_errors(self):
        for origin in ("loco", "servo", "both"):
            with self.subTest(origin=origin):
                proxy = _Proxy()
                loco = self.device.LocoPlugin({}, "test", None, proxy)
                s, _ = self._started_servo(proxy, loco)
                if origin == "loco":
                    s.dispatch("pause", {})
                with patch.object(proxy, "StopMove", return_value=3104):
                    if origin != "loco":
                        self.assertEqual("error", s.dispatch("pause", {})["state"])
                    if origin != "servo":
                        self.assertEqual("error", loco.dispatch("stop", {})["state"])
                faults = (loco._stop_error, s._stop_error)
                self.assertEqual((origin != "servo", origin != "loco"), tuple(map(bool, faults)))
                with patch.object(proxy, "SwitchJoystick", create=True, return_value=0) as switch:
                    for args in ({}, {"flag": False}, {"flag": 1}, {"flag": "true"}):
                        self.assertFalse(loco.dispatch("switch_joystick", args)["accepted"])
                    self.assertFalse(loco.dispatch("auto_recovery", {"flag": True})["accepted"])
                    switch.assert_not_called()
                    result = loco.dispatch("switch_joystick", {"flag": True})
                    self.assertEqual(0, result["ret"])
                    switch.assert_called_once_with(1)
                    switch.return_value = 3104
                    self.assertEqual(3104, loco.dispatch("switch_joystick", {"flag": True})["ret"])
                self.assertEqual(faults, (loco._stop_error, s._stop_error))
                self.assertEqual("error", s.dispatch("resume", {})["state"])
                self.assertFalse(loco.dispatch("move", {"vx": .1, "vy": 0, "vyaw": 0})["accepted"])
                s._on_message(self._velocity_message())
                self.assertEqual([], proxy.moves)

    def test_navi_joystick_never_bypasses_active_controller_or_action(self):
        proxy = _Proxy()
        loco = self.device.LocoPlugin({}, "test", None, proxy)
        loco._stop_error = "StopMove 返回 3104"
        with patch.object(proxy, "SwitchJoystick", create=True) as switch:
            loco._chassis_action_id = "pending"
            self.assertFalse(loco.dispatch("switch_joystick", {"flag": True})["accepted"])
            loco._chassis_action_id = None
            loco.attach_special_motion(types.SimpleNamespace(is_running=lambda: True))
            self.assertFalse(loco.dispatch("switch_joystick", {"flag": True})["accepted"])
            loco.attach_special_motion(None)
            loco.attach_controlled_spatial(types.SimpleNamespace(is_navigating=lambda: True))
            self.assertFalse(loco.dispatch("switch_joystick", {"flag": True})["accepted"])
            switch.assert_not_called()

    def test_navi_joystick_cannot_be_interrupted_by_cancelled_move_cleanup(self):
        proxy = _Proxy()
        loco = self.device.LocoPlugin({}, "test", None, proxy)
        event = threading.Event()
        loco._moving, loco._moving_owner, loco._stop = True, event, event
        with patch.object(proxy, "StopMove", return_value=3104) as stop:
            self.assertEqual("error", loco.dispatch("stop", {})["state"])
            self.assertTrue(event.is_set())
            with patch.object(proxy, "SwitchJoystick", create=True, return_value=0) as switch:
                loco.dispatch("switch_joystick", {"flag": True})
                switch.assert_called_once_with(1)
            loco._release_move(event, stop=True)
            stop.assert_called_once()
        self.assertTrue(loco._stop_error)

    def test_navi_existing_loco_fault_requires_loco_brake_even_with_live_servo(self):
        for action in ("stop", "stop_move"):
            for ret in (0, 3104):
                with self.subTest(action=action, ret=ret):
                    proxy = _Proxy()
                    loco = self.device.LocoPlugin({}, "test", None, proxy)
                    s, _ = self._started_servo(proxy, loco)
                    s._on_message(self._velocity_message())
                    loco._stop_error = "prior unconfirmed stop"
                    with patch.object(proxy, "StopMove", return_value=ret) as stop, \
                            patch.object(loco, "_request_stop", wraps=loco._request_stop) as retry, \
                            patch.object(threading.Thread, "start", autospec=True) as start, \
                            patch.object(self.device, "_acp_notify") as notify:
                        result = loco.dispatch(action, {})
                        self.assertEqual("paused", s.dispatch("info", {})["state"])
                        if action == "stop_move":
                            self.assertEqual("prior unconfirmed stop", loco._stop_error)
                            stop.assert_not_called()
                            self.assertEqual("error", s.dispatch("resume", {})["state"])
                            start.call_args.args[0].run()
                            self.assertEqual((result["action_id"], "error" if ret else "completed"),
                                             notify.call_args.args[:2])
                        else:
                            self.assertEqual(ret, result["ret"])
                        retry.assert_called_once()
                        stop.assert_called_once()
                    self.assertFalse(s._stop_error)
                    self.assertEqual(bool(ret), bool(loco._stop_error))
                    self.assertEqual("error" if ret else "running", s.dispatch("resume", {})["state"])
                    self.assertEqual(1, len(proxy.moves))

    def test_navi_shared_stop_uses_one_vendor_call_and_preserves_failure(self):
        for action in ("stop", "stop_move"):
            for ret in (0, 3104):
                with self.subTest(action=action, ret=ret):
                    proxy = _Proxy()
                    loco = self.device.LocoPlugin({}, "test", None, proxy)
                    s, _ = self._started_servo(proxy, loco)
                    s._on_message(self._velocity_message())
                    with patch.object(proxy, "StopMove", return_value=ret) as stop, \
                            patch.object(threading.Thread, "start", autospec=True) as start, \
                            patch.object(self.device, "_acp_notify") as notify:
                        result = loco.dispatch(action, {})
                        if action == "stop_move":
                            self.assertTrue(result["preempted_loco_servo"])
                            start.call_args.args[0].run()
                            self.assertEqual((result["action_id"], "error" if ret else "completed"),
                                             notify.call_args.args[:2])
                        else:
                            self.assertEqual(ret, result["ret"])
                        stop.assert_called_once()
                    self.assertEqual(bool(ret), bool(loco._stop_error))
                    self.assertEqual(bool(ret), bool(s._stop_error))
                    self.assertEqual("paused", s.dispatch("info", {})["state"])

    def test_navi_shared_stop_handles_empty_reply_dry_pause_and_worker_failure(self):
        for dry_run, ret in ((True, 0), (False, 0), (False, None), (False, False), (False, 3104)):
            with self.subTest(dry_run=dry_run, ret=ret):
                proxy = _Proxy()
                loco = self.device.LocoPlugin({}, "test", None, proxy)
                s, _ = self._started_servo(proxy, loco)
                if dry_run:
                    s.dispatch("config", {"dry_run": True})
                with patch.object(proxy, "StopMove", return_value=ret) as stop, \
                        patch.object(threading.Thread, "start", side_effect=RuntimeError("unavailable")):
                    result = loco.dispatch("stop_move", {})
                    stop.assert_called_once()
                self.assertFalse(result["accepted"])
                self.assertEqual(ret if type(ret) is int else 3104, result["stop_ret"])
                self.assertIsNone(loco._chassis_action_id)
                self.assertEqual(not dry_run, bool(loco._stop_error))
                self.assertEqual(type(ret) is not int or ret != 0, bool(s._stop_error))

    def test_navi_paused_messages_count_without_hiding_the_stop_failure(self):
        s, proxy = self._started_servo()
        with patch.object(proxy, "StopMove", return_value=3104):
            s.dispatch("pause", {})
        s._on_message(self._velocity_message(), object())
        s._on_message(self._velocity_message())
        s._on_message(self._velocity_message(2))
        info = s.dispatch("info", {})
        self.assertEqual(2, info["dropped_while_paused"])
        self.assertEqual("SDK_ERROR", info["last"]["verdict"])
        self.assertIn("3104", info["stop_error"])
        self.assertEqual([], proxy.moves)

    def test_navi_explicit_pause_log_distinguishes_stop_refusal_and_dry_run(self):
        for mode, text, stops in (("owned", "未发出伺服停车请求", 0),
                                  ("dry", "空跑，未发送停车请求", 0),
                                  ("live", "StopMove 请求已受理", 1),
                                  ("failed", "StopMove 返回 3104", 1)):
            with self.subTest(mode=mode):
                s, proxy = self._started_servo()
                if mode == "owned":
                    s.attach_special_motion(types.SimpleNamespace(is_running=lambda: True))
                if mode == "dry":
                    s.dispatch("config", {"dry_run": True})
                with patch.object(proxy, "StopMove", return_value=3104 if mode == "failed" else 0) as stop:
                    with patch("builtins.print") as log:
                        held = s.pause_for_explicit_command("test")
                self.assertEqual(mode in ("dry", "live"), held)
                self.assertEqual(stops, stop.call_count)
                self.assertIn(text, log.call_args.args[0])

    def test_navi_missing_terminal_result_reports_error_and_blocks_motion(self):
        proxy = _Proxy()
        loco = self.device.LocoPlugin({}, "test", None, proxy)
        loco._chassis_action_id = "pending"
        with patch.object(self.device, "_acp_notify") as notify:
            loco._run_chassis_action("pending", "stand_down", lambda *_: None, ())
        notify.assert_called_once()
        self.assertEqual(("pending", "error"), notify.call_args.args[:2])
        self.assertTrue(notify.call_args.args[2]["unconfirmed"])
        self.assertIsNone(loco._chassis_action_id)
        self.assertTrue(loco.is_moving())
        self.assertIn("终态未确认", loco._stop_error)
        self.assertEqual([], proxy.moves)

    def test_navi_loco_stop_error_explains_start_and_resume_refusal(self):
        proxy = _Proxy()
        loco = self.device.LocoPlugin({}, "test", None, proxy)
        s, _ = self._started_servo(proxy, loco)
        s.dispatch("pause", {})
        with patch.object(proxy, "StopMove", return_value=3104):
            loco.dispatch("stop", {})
        self.assertIn("3104", s.dispatch("resume", {})["message"])
        s.dispatch("stop", {})
        self.assertIn("3104", s.dispatch("start", {"input_topic": "/cmd"})["message"])
        self.assertEqual([], proxy.moves)

    def test_navi_brake_expiry_survives_loco_stop_error_without_owner(self):
        proxy = _Proxy()
        loco = self.device.LocoPlugin({}, "test", None, proxy)
        s, _ = self._started_servo(proxy, loco)
        clock = [1000]
        s._sink._clock = lambda: clock[0]
        s._on_message(self._velocity_message(ttl_ms=200))
        loco._stop_error = "StopMove 返回 3104"
        clock[0] += 201
        s._tick()
        self.assertEqual(1, proxy.stops)
        self.assertFalse(any(s._last_output))
        self.assertEqual("paused", s.dispatch("info", {})["state"])
        self.assertIn("3104", s.dispatch("resume", {})["message"])
        s._on_message(self._velocity_message(2))
        self.assertEqual(1, len(proxy.moves))

    def test_navi_brake_retries_only_when_explicitly_stopped_after_two_failures(self):
        proxy = _Proxy()
        loco = self.device.LocoPlugin({}, "test", None, proxy)
        s, _ = self._started_servo(proxy, loco)
        s._on_message(self._velocity_message())
        with patch.object(proxy, "StopMove", return_value=3104) as stop:
            self.assertEqual("error", loco.dispatch("stop", {})["state"])
            calls = stop.call_count
            self.assertEqual("paused", s.dispatch("info", {})["state"])
            self.assertIn("3104", s.dispatch("info", {})["stop_error"])
            s._tick()
            self.assertEqual(calls, stop.call_count)
        self.assertEqual("idle", s.dispatch("stop", {})["state"])
        self.assertEqual(1, proxy.stops)
        self.assertTrue(loco.is_moving())
        self.assertIn("3104", s.dispatch("start", {"input_topic": "/cmd"})["message"])
        self.assertEqual("idle", loco.dispatch("stop", {})["state"])
        self.assertFalse(loco.is_moving())

    def test_navi_brake_denied_by_owner_does_not_acknowledge_zero(self):
        for owner in ("loco", "special_motion", "controlled_spatial"):
            with self.subTest(owner=owner):
                proxy = _Proxy()
                loco = self.device.LocoPlugin({}, "test", None, proxy)
                s, _ = self._started_servo(proxy, loco)
                s._on_message(self._velocity_message())
                if owner == "loco":
                    loco._chassis_action_id = "other"
                elif owner == "special_motion":
                    s.attach_special_motion(types.SimpleNamespace(is_running=lambda: True))
                else:
                    s.attach_controlled_spatial(types.SimpleNamespace(is_navigating=lambda: True))
                before = s.dispatch("info", {})
                s._on_message(self._velocity_message(2, values=[0] * 6))
                info = s.dispatch("info", {})
                self.assertEqual(0, proxy.stops)
                self.assertEqual(before["applied"], info["applied"])
                self.assertEqual(before["holds"], info["holds"])
                self.assertEqual("REFUSED", info["last"]["verdict"])
                self.assertIn(owner, info["last"]["reason"])
                self.assertNotIn("output", info["last"])
                self.assertFalse(any(s._last_output))
                self.assertEqual("paused", info["state"])

    def test_navi_brake_flat_and_package_imports_use_same_motion_table(self):
        with patch.dict(sys.modules, device=self.device):
            flat = _load("flat_loco_servo", ROOT / "loco_servo.py")
            with patch.object(self.device.LocoPlugin, "motion_allowed", return_value=False) as gate:
                for module in (flat, self.loco_servo):
                    card = module.LocoServoPlugin({}, "test", None, _Proxy())
                    self.assertTrue(card._posture_problem())
                self.assertEqual(2, gate.call_count)

    def test_navi_announces_stream_restart_only_once_after_expiry(self):
        s, proxy = self._started_servo()
        clock = [1000]
        s._sink._clock = lambda: clock[0]
        with patch("builtins.print") as log:
            s._on_message(self._velocity_message(ttl_ms=200))
            clock[0] += 201
            s._tick()
            self.assertEqual(1, proxy.stops)
            s._on_message(self._velocity_message(2, values=[0] * 6))
            s._on_message(self._velocity_message(3, values=[.31, 0, 0, 0, 0, 0]))
            log.assert_not_called()
            s._on_message(self._velocity_message(4))
            s._on_message(self._velocity_message(5))
            self.assertEqual(3, len(proxy.moves))
            log.assert_called_once()
            self.assertIn("seq=4", log.call_args.args[0])
            clock[0] += 301
            s._tick()
            s._on_message(self._velocity_message(6))
            self.assertEqual(2, log.call_count)
            self.assertIn("seq=6", log.call_args.args[0])

    def test_navi_stop_retry_cannot_interrupt_a_different_owner(self):
        s, proxy = self._started_servo()
        with patch.object(proxy, "StopMove", return_value=3104):
            s.dispatch("pause", {})
        s.attach_special_motion(types.SimpleNamespace(is_running=lambda: True))
        before = s.dispatch("info", {})["holds"]
        self.assertEqual("error", s.dispatch("stop", {})["state"])
        self.assertEqual(before, s.dispatch("info", {})["holds"])
        self.assertEqual(0, proxy.stops)
        s.attach_special_motion(None)
        self.assertEqual("idle", s.dispatch("stop", {})["state"])

    def test_remote_controller_button_map_and_reserved_bit(self):
        mappings = {
            "LT": (2, 5), "RT": (2, 4), "start": (2, 2),
            "LB": (2, 1), "RB": (2, 0), "left": (3, 7),
            "down": (3, 6), "right": (3, 5), "up": (3, 4),
            "Y": (3, 3), "X": (3, 2), "B": (3, 1), "A": (3, 0),
        }
        for expected, (offset, bit) in mappings.items():
            with self.subTest(button=expected):
                raw = bytearray(40)
                raw[:2] = b"\x55\x51"
                raw[offset] = 1 << bit
                result = self.device._parse_wireless_remote(raw)
                self.assertTrue(result["available"])
                self.assertEqual([expected], [
                    name for name, pressed in result["buttons"].items()
                    if pressed])
                self.assertTrue(result["active"])
        reserved = bytearray(40)
        reserved[:2] = b"\x55\x51"
        reserved[2] = 1 << 3
        result = self.device._parse_wireless_remote(reserved)
        self.assertEqual(13, len(result["buttons"]))
        self.assertNotIn("back", result["buttons"])
        self.assertFalse(result["active"])

    def test_remote_controller_axes_offsets_signs_and_deadzone(self):
        raw = bytearray(40)
        raw[:2] = b"\x55\x51"
        raw[4:8] = struct.pack("<f", -0.05)
        raw[8:12] = struct.pack("<f", -0.25)
        raw[12:16] = struct.pack("<f", 0.5)
        raw[20:24] = struct.pack("<f", -0.75)
        result = self.device._parse_wireless_remote(raw)
        self.assertAlmostEqual(-0.05, result["axes"]["lx"], places=5)
        self.assertAlmostEqual(-0.25, result["axes"]["rx"], places=5)
        self.assertAlmostEqual(0.5, result["axes"]["ry"], places=5)
        self.assertAlmostEqual(-0.75, result["axes"]["ly"], places=5)
        self.assertTrue(result["active"])
        quiet = bytearray(40)
        quiet[:2] = b"\x55\x51"
        quiet[4:8] = struct.pack("<f", 0.1)
        self.assertFalse(
            self.device._parse_wireless_remote(quiet)["active"])
        quiet[4:8] = struct.pack("<f", 0.1001)
        self.assertTrue(self.device._parse_wireless_remote(quiet)["active"])

    def test_remote_controller_short_input_and_freshness(self):
        self.assertEqual(
            {"available": False, "fresh": False,
             "control_level": "LOWLEVEL"},
            self.device._parse_wireless_remote(bytes(23)))
        node = self.device._StateNode.__new__(self.device._StateNode)
        node._remote_lock = threading.Lock()
        node._remote = self.device._unavailable_remote()
        node._remote_received_mono = None
        neutral = bytearray(40)
        neutral[:2] = b"\x55\x51"
        with patch.object(self.device.time, "monotonic",
                          side_effect=[10.0, 10.4, 10.6]):
            node._cache_remote(neutral)
            self.assertTrue(node.remote_snapshot()["fresh"])
            self.assertFalse(node.remote_snapshot()["fresh"])

    def test_remote_controller_json_is_limited_to_ten_hz(self):
        node = self.device._StateNode.__new__(self.device._StateNode)
        published = []
        node.remote = types.SimpleNamespace(
            publish=lambda message: published.append(json.loads(message.data)))
        node._remote_lock = threading.Lock()
        neutral = bytearray(40)
        neutral[:2] = b"\x55\x51"
        node._remote = self.device._parse_wireless_remote(neutral)
        node._remote_received_mono = 1.0
        node._remote_enabled = True
        node._remote_last_publish_mono = 0.0
        with patch.object(self.device.time, "monotonic",
                          side_effect=[1.0, 1.0, 1.05, 1.11, 1.11]):
            node._maybe_publish_remote()
            node._maybe_publish_remote()
            node._maybe_publish_remote()
        self.assertEqual(2, len(published))
        self.assertTrue(all(isinstance(item, dict) for item in published))
        self.assertEqual("LOWLEVEL", published[0]["control_level"])

    def test_remote_controller_rejects_zero_placeholder_but_accepts_real_neutral_frame(self):
        placeholder = self.device._parse_wireless_remote(bytearray(40))
        self.assertFalse(placeholder["available"])
        self.assertFalse(placeholder["fresh"])

        neutral = bytearray(40)
        neutral[:2] = b"\x55\x51"
        parsed = self.device._parse_wireless_remote(neutral)
        self.assertTrue(parsed["available"])
        self.assertFalse(parsed["active"])

    def test_remote_controller_decodes_observed_as2w_wire_bytes(self):
        # Captured on AS2W: lx reached +1.0 and start set byte 2 bit 2.
        raw = bytearray.fromhex(
            "55 51 04 00 00 00 80 3f 00 00 00 00 "
            "a1 81 d0 bd 00 00 00 00 00 00 00 00 "
            "00 00 00 00 00 00 00 00 00 00 00 00 00 00 00 00")
        parsed = self.device._parse_wireless_remote(raw)
        self.assertTrue(parsed["available"])
        self.assertTrue(parsed["active"])
        self.assertTrue(parsed["buttons"]["start"])
        self.assertAlmostEqual(1.0, parsed["axes"]["lx"], places=4)
        self.assertLess(parsed["axes"]["ry"], 0)

    def test_remote_controller_read_and_stop_are_logical_only(self):
        class SharedState:
            def __init__(self):
                self.enabled = True
                self.closed = False
            def set_remote_enabled(self, enabled):
                self.enabled = enabled
            def remote_enabled(self):
                return self.enabled
            def remote_snapshot(self):
                return {"available": True, "fresh": True,
                        "control_level": "LOWLEVEL"}
            def close(self):
                self.closed = True

        plugin = self.device.StatePlugin.__new__(self.device.StatePlugin)
        plugin._namespace = "test"
        plugin._executor = object()
        plugin._state = SharedState()
        result = plugin.dispatch(
            "read", {"_tool_name": "remote_controller"})
        self.assertTrue(result["fresh"])
        stopped = plugin.dispatch(
            "stop", {"_tool_name": "remote_controller"})
        self.assertEqual("idle", stopped["state"])
        self.assertFalse(plugin._state.enabled)
        self.assertFalse(plugin._state.closed)
        self.assertEqual(
            "running", plugin.dispatch(
                "start", {"_tool_name": "remote_controller"})["state"])
        self.assertTrue(plugin._state.enabled)

    def test_remote_controller_schema_and_driver_card(self):
        plugin = self.device.StatePlugin.__new__(self.device.StatePlugin)
        plugin._namespace = "test"
        tool = next(item for item in plugin.get_tools()
                    if item["name"] == "remote_controller")
        self.assertEqual("sensor", tool["type"])
        self.assertEqual({}, tool["inputSchema"]["properties"])
        self.assertNotIn("required", tool["inputSchema"])
        self.assertEqual(
            "/test/state/remote_controller",
            tool["topic_out"][0]["topic"])
        self.assertIn("name: remote_controller", (ROOT / "driver.yaml").read_text())

    @staticmethod
    def _vision_plugin(output_dir):
        plugin = TestDriverContracts.vision.VisionCapturePlugin.__new__(
            TestDriverContracts.vision.VisionCapturePlugin)
        plugin._topic = "/test/camera/front"
        plugin._output_dir = Path(output_dir)
        plugin._fps = 8
        plugin._max_duration_s = 30
        plugin._condition = threading.Condition()
        plugin._latest = None
        plugin._sequence = 0
        plugin._recording_lock = threading.Lock()
        plugin._active_recording = None
        plugin._last_recording = None
        plugin._response_events = {}
        plugin._response_lock = threading.Lock()
        plugin._executor = None
        plugin._subscription = None
        plugin._closed = False
        now_ns = int(time.time() * 1e9)
        plugin._node = types.SimpleNamespace(
            get_clock=lambda: types.SimpleNamespace(
                now=lambda: types.SimpleNamespace(nanoseconds=now_ns)))
        return plugin

    @staticmethod
    def _jpeg_message(data=b"\xff\xd8payload\xff\xd9", image_format="jpeg",
                      timestamp=None):
        timestamp = time.time() if timestamp is None else timestamp
        seconds = int(timestamp)
        stamp = types.SimpleNamespace(
            sec=seconds, nanosec=int((timestamp - seconds) * 1e9))
        return types.SimpleNamespace(
            data=data, format=image_format,
            header=types.SimpleNamespace(stamp=stamp))

    def test_vision_capture_schema_exposes_timed_recording_and_lifecycle(self):
        plugin = self._vision_plugin("/tmp/unused")
        tool = plugin.get_tool()
        self.assertEqual("actuator", tool["type"])
        self.assertEqual(
            ["capture_photo", "record_video", "list", "delete", "info",
             "start", "stop"],
            tool["inputSchema"]["properties"]["action"]["enum"])
        self.assertEqual(["record_video"],
                         tool["inputSchema"]["x-completion"]["actions"])
        self.assertEqual(55, tool["inputSchema"]["x-completion"]["timeout"])
        self.assertEqual("front", plugin._source()["camera"])
        self.assertIn("tpad=stop_mode=clone:stop=-1",
                      plugin._video_filter(5))

    def test_vision_capture_named_media_list_and_delete(self):
        with tempfile.TemporaryDirectory() as output:
            plugin = self._vision_plugin(output)
            photos = Path(output) / "photos"
            videos = Path(output) / "videos"
            photos.mkdir()
            videos.mkdir()
            (photos / "desk.jpg").write_bytes(b"jpeg")
            (videos / "walk.mp4").write_bytes(b"video")
            (photos / "ignore.txt").write_text("ignore")

            listed = plugin.dispatch("list", {})
            self.assertEqual(
                {"desk.jpg", "walk.mp4"},
                {item["filename"] for item in listed["files"]})
            deleted = plugin.dispatch("delete", {"name": "desk.jpg"})
            self.assertEqual("deleted", deleted["state"])
            self.assertFalse((photos / "desk.jpg").exists())
            self.assertEqual(
                "INVALID_MEDIA_NAME",
                plugin.dispatch("delete", {"name": "../walk.mp4"})["code"])

    def test_continuous_recording_actions_are_not_dispatched(self):
        plugin = self._vision_plugin("/tmp/unused")
        self.assertIsNone(plugin.dispatch("start_recording", {}))
        self.assertIsNone(plugin.dispatch("stop_recording", {}))

    def test_vision_capture_filters_invalid_and_stale_jpegs(self):
        plugin = self._vision_plugin("/tmp/unused")
        plugin._on_frame(self._jpeg_message(image_format="png"))
        plugin._on_frame(self._jpeg_message(data=b"not-a-jpeg"))
        plugin._on_frame(self._jpeg_message(timestamp=time.time() - 4))
        self.assertEqual(0, plugin._sequence)
        plugin._on_frame(self._jpeg_message())
        self.assertEqual(1, plugin._sequence)

    def test_photo_waits_for_post_request_frame_and_names_are_unique(self):
        with tempfile.TemporaryDirectory() as output:
            plugin = self._vision_plugin(output)
            plugin._on_frame(self._jpeg_message(data=b"\xff\xd8old\xff\xd9"))
            results = []

            def capture_once(payload):
                worker = threading.Thread(
                    target=lambda: results.append(plugin._capture_photo()))
                worker.start()
                time.sleep(0.03)
                self.assertTrue(worker.is_alive())
                plugin._on_frame(self._jpeg_message(data=payload))
                worker.join(1)
                self.assertFalse(worker.is_alive())

            capture_once(b"\xff\xd8new-one\xff\xd9")
            capture_once(b"\xff\xd8new-two\xff\xd9")
            self.assertTrue(all(item["ok"] for item in results))
            paths = [Path(item["file_path"]) for item in results]
            self.assertNotEqual(paths[0].name, paths[1].name)
            self.assertEqual(b"\xff\xd8new-one\xff\xd9", paths[0].read_bytes())
            self.assertTrue((Path(output) / "photos").is_dir())
            self.assertIn("captured_at", results[0])
            self.assertIn("frame_age_s", results[0])

    def test_photo_without_camera_returns_structured_error(self):
        plugin = self._vision_plugin("/tmp/unused")
        with patch.object(plugin, "_frame",
                          side_effect=RuntimeError("No fresh JPEG frame")):
            result = plugin.dispatch("capture_photo", {})
        self.assertFalse(result["ok"])
        self.assertEqual("CAPTURE_FAILED", result["code"])

    def test_video_duration_validation_and_missing_tools(self):
        with tempfile.TemporaryDirectory() as output:
            plugin = self._vision_plugin(output)
            for value in (True, 1.5, "5", 0, 31):
                with self.subTest(value=value):
                    result = plugin.dispatch(
                        "record_video", {"duration_s": value})
                    self.assertEqual("INVALID_DURATION", result["code"])
            with patch.object(self.vision.shutil, "which", return_value=None):
                result = plugin.dispatch("record_video", {"duration_s": 5})
            self.assertEqual("ENCODER_UNAVAILABLE", result["code"])
            self.assertIn("ffmpeg", result["message"])
            with patch.object(
                    self.vision.shutil, "which",
                    side_effect=lambda name: "/bin/ffmpeg" if name == "ffmpeg" else None):
                result = plugin.dispatch("record_video", {"duration_s": 5})
            self.assertEqual("ENCODER_UNAVAILABLE", result["code"])
            self.assertIn("ffprobe", result["message"])

    def test_video_probe_requires_h264_without_audio(self):
        good = {
            "format": {"duration": "5.000"},
            "streams": [{"codec_type": "video", "codec_name": "h264",
                         "duration": "5.000", "nb_frames": "40"}],
        }
        with patch.object(self.vision.subprocess, "check_output",
                          return_value=json.dumps(good).encode()):
            result = self.vision.VisionCapturePlugin._probe_video(
                Path("video.mp4"), 5, 8)
        self.assertEqual(5.0, result["duration_s"])
        bad = {**good, "streams": good["streams"] + [
            {"codec_type": "audio", "codec_name": "aac"}]}
        with patch.object(self.vision.subprocess, "check_output",
                          return_value=json.dumps(bad).encode()):
            with self.assertRaisesRegex(RuntimeError, "no audio"):
                self.vision.VisionCapturePlugin._probe_video(
                    Path("video.mp4"), 5, 8)

    def test_video_admission_is_immediate_and_rejects_concurrency(self):
        class DeferredThread:
            def __init__(self, *args, **kwargs):
                self.started = False
            def start(self):
                self.started = True
            def join(self, timeout=None):
                return None

        with tempfile.TemporaryDirectory() as output, \
                patch.object(self.vision.shutil, "which", return_value="/bin/tool"), \
                patch.object(self.vision.threading, "Thread", DeferredThread):
            plugin = self._vision_plugin(output)
            started = time.monotonic()
            first = plugin.dispatch("record_video", {"duration_s": 5})
            self.assertLess(time.monotonic() - started, 0.5)
            self.assertTrue(first["action_id"])
            self.assertTrue(first["file_path"].endswith(".mp4"))
            self.assertTrue((Path(output) / "videos").is_dir())
            second = plugin.dispatch("record_video", {"duration_s": 5})
            self.assertEqual("RECORD_IN_PROGRESS", second["code"])
            stopped = plugin.dispatch("stop", {})
            self.assertEqual(first["action_id"], stopped["action_id"])
            self.assertTrue(plugin._active_recording["cancel"].is_set())

    def test_vision_capture_bundle_stop_tears_down_ros_once(self):
        calls = []
        plugin = self._vision_plugin("/tmp/unused")
        plugin._subscription = object()
        plugin._node = types.SimpleNamespace(
            destroy_subscription=lambda subscription: calls.append(
                ("destroy_subscription", subscription)),
            destroy_node=lambda: calls.append(("destroy_node",)),
        )
        plugin._executor = types.SimpleNamespace(
            remove_node=lambda node: calls.append(("remove_node", node)))

        # Canvas stop cancels recordings but retains the ROS source.
        self.assertEqual("idle", plugin.dispatch("stop", {})["state"])
        self.assertEqual([], calls)

        first = plugin.stop()
        second = plugin.stop()

        self.assertEqual("complete", first["teardown"])
        self.assertNotIn("teardown", second)
        self.assertEqual([
            ("remove_node", plugin._node),
            ("destroy_subscription", plugin._subscription),
            ("destroy_node",),
        ], calls)

    def test_video_completion_posts_acp_and_cancel_removes_file(self):
        with tempfile.TemporaryDirectory() as output:
            plugin = self._vision_plugin(output)
            path = Path(output) / "partial.mp4"
            path.write_bytes(b"partial")
            notifications = []
            active = {
                "action_id": "action-1", "cancel": threading.Event(),
                "path": path, "state": "recording", "process": None,
                "response_event": threading.Event(),
            }
            active["response_event"].set()
            plugin._active_recording = active
            success = {"ok": True, "file_path": str(path),
                       "media_type": "video"}
            with patch.object(plugin, "_record_video", return_value=success), \
                    patch.object(plugin, "_notify_complete",
                                 side_effect=lambda *args: notifications.append(args)):
                plugin._record_video_async(active)
            self.assertEqual("completed", notifications[0][1])

            path.write_bytes(b"partial")
            active = {
                "action_id": "action-2", "cancel": threading.Event(),
                "path": path, "state": "recording", "process": None,
                "response_event": threading.Event(),
            }
            active["response_event"].set()
            active["cancel"].set()
            plugin._active_recording = active
            with patch.object(plugin, "_record_video", return_value=success), \
                    patch.object(plugin, "_notify_complete",
                                 side_effect=lambda *args: notifications.append(args)):
                plugin._record_video_async(active)
            self.assertFalse(path.exists())
            self.assertEqual("cancelled", notifications[-1][1])

    def test_video_completion_waits_until_action_response_is_sent(self):
        plugin = self._vision_plugin("/tmp/unused")
        completed = threading.Event()
        response_event = threading.Event()
        active = {
            "action_id": "action-order", "cancel": threading.Event(),
            "path": Path("/tmp/video.mp4"), "state": "recording",
            "process": None, "notify_acp": True,
            "response_event": response_event,
        }
        plugin._active_recording = active
        plugin._response_events[active["action_id"]] = response_event
        success = {"ok": True, "file_path": str(active["path"]),
                   "media_type": "video"}
        with patch.object(plugin, "_record_video", return_value=success), \
                patch.object(plugin, "_notify_complete",
                             side_effect=lambda *_args: completed.set()):
            worker = threading.Thread(
                target=plugin._record_video_async, args=(active,))
            worker.start()
            self.assertFalse(completed.wait(0.05))
            plugin.response_sent(active["action_id"])
            self.assertTrue(completed.wait(1))
            worker.join(1)
        self.assertNotIn(active["action_id"], plugin._response_events)

    def test_video_start_failure_removes_partial_file(self):
        with tempfile.TemporaryDirectory() as output:
            plugin = self._vision_plugin(output)
            path = Path(output) / "failed.mp4"
            path.write_bytes(b"partial")
            active = {
                "action_id": "action-3", "cancel": threading.Event(),
                "path": path, "duration_s": 1, "process": None,
                "source": plugin._source(),
            }
            with patch.object(plugin, "_frame",
                              return_value=(b"\xff\xd8x\xff\xd9", 0.0, 1)), \
                    patch.object(self.vision.subprocess, "Popen",
                                 side_effect=OSError("ffmpeg unavailable")):
                result = plugin._record_video(active)
            self.assertEqual("RECORD_FAILED", result["code"])
            self.assertFalse(path.exists())

    def test_vision_capture_is_registered_and_declared(self):
        source = (ROOT / "main.py").read_text()
        driver = (ROOT / "driver.yaml").read_text()
        dockerfile = (ROOT / "Dockerfile").read_text()
        self.assertIn("VisionCapturePlugin", source)
        self.assertIn("name: vision_capture", driver)
        self.assertIn("ffmpeg", dockerfile)
        self.assertIn("--no-install-recommends ffmpeg", dockerfile)
        self.assertIn("FFmpeg runtime filesystem increase:", dockerfile)
        self.assertIn("vision_capture.py", dockerfile)

    def test_lowstate_extra_motor_slots_are_ignored(self):
        node = self.device._StateNode.__new__(self.device._StateNode)
        published = []
        node.imu = node.joints = node.joint_state = node.battery = types.SimpleNamespace(
            publish=lambda message: published.append(message.data))
        motors = [types.SimpleNamespace(q=float(i), dq=0, tau_est=0, temperature=0) for i in range(20)]
        imu = types.SimpleNamespace(quaternion=[], gyroscope=[], accelerometer=[], rpy=[])
        node._on_low(types.SimpleNamespace(imu_state=imu, motor_state=motors, bms_state=None))
        self.assertEqual(3, len(published))
        joint_state = __import__("json").loads(published[1])
        self.assertEqual(12, len([key for key in joint_state if key.endswith("_q")]))
        self.assertIn("FR_hip_joint_q", joint_state)

    def test_joints_payload_keeps_skeleton_contract(self):
        node = self.device._StateNode.__new__(self.device._StateNode)
        published = []
        node.imu = node.joint_state = node.battery = types.SimpleNamespace(publish=lambda message: None)
        node.joints = types.SimpleNamespace(publish=lambda message: published.append(message.data))
        motors = [types.SimpleNamespace(q=float(i), dq=0, tau_est=0, temperature=[0, 0]) for i in range(16)]
        imu = types.SimpleNamespace(quaternion=[1, 0, 0, 0], gyroscope=[], accelerometer=[], rpy=[])
        node._on_low(types.SimpleNamespace(imu_state=imu, motor_state=motors))
        payload = __import__("json").loads(published[0])
        self.assertEqual({"joints", "imu_quat"}, set(payload))
        self.assertEqual(12, len(payload["joints"]))
        self.assertEqual([1, 0, 0, 0], payload["imu_quat"])
        self.assertEqual({"idx", "name", "q", "dq", "tau", "temperature"},
                         set(payload["joints"][0]))

    def test_battery_current_is_explicitly_exposed_in_ma_and_a(self):
        node = self.device._StateNode.__new__(self.device._StateNode)
        published = []
        node.battery = types.SimpleNamespace(publish=lambda message: published.append(message.data))
        node._on_bms(types.SimpleNamespace(soc=87, current=325, cycle=4, temperature=[]))
        payload = __import__("json").loads(published[0])
        self.assertEqual(325, payload["current_ma"])
        self.assertNotIn("current", payload)
        self.assertNotIn("current_a", payload)

    @staticmethod
    def _bms(current_ma=-2000, pack_mv=48000, soc=50, soh=100, cells=None):
        return types.SimpleNamespace(soc=soc, soh=soh, current=current_ma, cycle=1, temperature=[],
                                     bmsvoltage=[pack_mv, pack_mv, 0], cell_vol=cells or [])

    def test_battery_power_integrates_discharge_and_estimates_runtime(self):
        power = self.device._BatteryPower()
        now = 0.0
        while now <= 179.95:
            result = power.update(self._bms(), now)
            self.assertIsNone(result["remaining_runtime_minutes"])
            now = round(now + 0.05, 2)
        result = power.update(self._bms(), now)
        self.assertEqual((48.0, 96.0, True), (result["voltage_v"], result["power_w"], result["fresh"]))
        self.assertAlmostEqual(96.0, result["average_power_w_180s"])
        self.assertAlmostEqual(96.0 * 180 / 3600, result["discharged_energy_wh"], places=6)
        self.assertEqual(180.0, result["average_power_duration_s"])
        # 648 Wh x 50 % SOC at 96 W.
        self.assertAlmostEqual(648 * 0.5 / 96 * 60, result["remaining_runtime_minutes"])
        result = power.update(self._bms(soh=80), now + 0.05)
        self.assertAlmostEqual(648 * 0.8 * 0.5 / 96 * 60, result["remaining_runtime_minutes"])

    def test_battery_power_restarts_the_average_but_keeps_energy(self):
        power = self.device._BatteryPower()
        for index in range(21):
            power.update(self._bms(), index * 0.05)
        energy = power.energy_wh
        self.assertGreater(energy, 0)
        for gap, sample in (("gap", self._bms()), ("charging", self._bms(current_ma=500)),
                            ("implausible voltage", self._bms(pack_mv=60000)),
                            ("cells disagree", self._bms(cells=[3000] * 12))):
            with self.subTest(gap):
                result = power.update(sample, 10.0 if gap == "gap" else power._last[0] + 0.05)
                self.assertIsNone(result["remaining_runtime_minutes"])
                self.assertGreaterEqual(power.energy_wh, energy)
        self.assertFalse(power.update(self._bms(pack_mv=60000), 20.0)["fresh"])
        self.assertEqual(0.0, power.update(self._bms(current_ma=500), 20.05)["power_w"])
        self.assertEqual(96.0, power.update(self._bms(cells=[4000] * 12), 20.1)["power_w"])
        stale = power.stale()
        self.assertEqual((None, False), (stale["power_w"], stale["fresh"]))
        self.assertEqual(power.energy_wh, stale["discharged_energy_wh"])

    def test_battery_goes_stale_once_after_a_second_without_bms(self):
        node = self.device._StateNode.__new__(self.device._StateNode)
        published = []
        node.battery = types.SimpleNamespace(publish=lambda message: published.append(message.data))
        node._latest_lock = threading.Lock()
        node._battery_power = self.device._BatteryPower()
        node._bms_generation, node._bms_stale = 0, False
        node._on_bms(self._bms())
        fresh = json.loads(published[-1])
        self.assertTrue(fresh["fresh"])
        node._maybe_publish_stale_bms()
        self.assertEqual(1, len(published))
        bms, power, received = node._latest_bms
        node._latest_bms = (bms, power, received - 1.5)
        node._maybe_publish_stale_bms()
        node._maybe_publish_stale_bms()
        self.assertEqual(2, len(published))
        stale = json.loads(published[-1])
        self.assertEqual((False, None), (stale["fresh"], stale["power_w"]))
        self.assertEqual(50, stale["soc"])
        self.assertLess(stale["timestamp_ms"], fresh["timestamp_ms"])

    def test_loco_state_does_not_duplicate_imu(self):
        node = self.device._StateNode.__new__(self.device._StateNode)
        published = []
        node.loco = types.SimpleNamespace(publish=lambda message: published.append(message.data))
        node._on_sport(types.SimpleNamespace(mode=2, velocity=[1, 2, 3], position=[4, 5, 6], body_height=0.2,
                                              imu_state=types.SimpleNamespace(rpy=[7, 8, 9])))
        self.assertNotIn("imu_rpy_0", __import__("json").loads(published[0]))

    def test_loco_uses_presets_and_acp_completion(self):
        plugin = self.device.LocoPlugin({}, "test", None, _Proxy())
        schema = plugin.get_tool()["inputSchema"]
        self.assertEqual(["slow", "normal", "fast"], schema["properties"]["speed_preset"]["enum"])
        self.assertIn("stop_move", schema["x-completion"]["actions"])
        self.assertIn("stand_up", schema["x-completion"]["actions"])
        self.assertNotIn("switch_gait", schema["properties"]["action"]["enum"])

    def test_state_stop_then_start_recreates_shared_node(self):
        plugin = self.device.StatePlugin.__new__(self.device.StatePlugin)
        old_state = types.SimpleNamespace(close=lambda: setattr(plugin, "closed", True))
        plugin._namespace = "test"
        plugin._executor = object()
        plugin._state = old_state
        plugin.closed = False
        self.assertEqual("idle", plugin.dispatch("stop", {})["state"])
        self.assertTrue(plugin.closed)
        self.assertIsNone(plugin._state)
        replacement = object()
        with patch.object(self.device, "_StateNode", return_value=replacement) as node:
            self.assertEqual("running", plugin.dispatch("start", {})["state"])
        node.assert_called_once_with("test", plugin._executor)
        self.assertIs(replacement, plugin._state)

    def test_lidar_stop_then_start_recreates_node(self):
        lidar = _load("as2w_lidar_lifecycle_test", ROOT / "lidar.py")
        plugin = lidar.LidarPlugin.__new__(lidar.LidarPlugin)
        plugin.topic = "/test/lidar/cloud"
        plugin._executor = object()
        plugin._config = {"source_topics": ["rt/test"]}
        plugin.node = types.SimpleNamespace(close=lambda: setattr(plugin, "closed", True))
        plugin.closed = False
        self.assertEqual("idle", plugin.dispatch("stop", {})["state"])
        self.assertTrue(plugin.closed)
        self.assertIsNone(plugin.node)
        replacement = object()
        with patch.object(lidar, "_LidarNode", return_value=replacement) as node:
            self.assertEqual("running", plugin.dispatch("start", {})["state"])
        node.assert_called_once_with("/test/lidar/cloud", plugin._executor, ["rt/test"])
        self.assertIs(replacement, plugin.node)

    def test_mcp_supports_sse_and_never_falls_back_to_wifi(self):
        source = (ROOT / "main.py").read_text()
        self.assertIn('parsed.path != "/mcp/sse"', source)
        self.assertIn('"/mcp/messages"', source)
        self.assertIn("must never silently bind to the office Wi-Fi", source)

    def test_lidar_uses_direct_sensor_topics_not_conditional_slam_clouds(self):
        source = (ROOT / "lidar.py").read_text()
        self.assertIn('"rt/utlidar/cloud_deskewed"', source)
        self.assertIn('"rt/utlidar/cloud"', source)
        self.assertNotIn('"rt/unitree/slam_mapping/points"', source)

    def test_lidar_render_budget_is_bounded(self):
        lidar = _load("as2w_lidar_budget_test", ROOT / "lidar.py")
        self.assertEqual(2000, lidar._MAX_RENDER_POINTS)

    def test_lidar_process_and_optional_backend_are_shipped(self):
        config = (ROOT / "config.yaml").read_text()
        dockerfile = (ROOT / "Dockerfile").read_text()
        worker = (ROOT / "sensor_worker.py").read_text()
        self.assertIn("process: true", config)
        self.assertIn("max_render_points: 12000", config)
        self.assertIn("lidar_backend.py", dockerfile)
        self.assertIn("sensor_worker.py", dockerfile)
        self.assertIn("def run_lidar", worker)
        self.assertNotIn("def run_camera", worker)

    def test_lidar_backend_falls_back_when_cupy_is_unavailable(self):
        backend = _load("as2w_lidar_backend_test", ROOT / "lidar_backend.py")
        with patch.object(backend.importlib.util, "find_spec", return_value=None):
            instance = backend.PointCloudBackend()
        self.assertEqual("cpu", instance.kind)
        self.assertIn("not installed", instance.reason)

    def test_slam_mapping_card_uses_shared_mapping_contract(self):
        plugin = self.mapping.SlamMappingPlugin.__new__(self.mapping.SlamMappingPlugin)
        plugin._topic = "/test/spatial/mapping"
        tool = plugin.get_tool()
        self.assertEqual("slam_mapping", tool["name"])
        self.assertEqual("sensor", tool["type"])
        self.assertEqual(
            [{"topic": "/test/spatial/mapping", "format": "sensor/mapping"}],
            tool["topic_out"],
        )

    def test_slam_mapping_decodes_offset_and_big_endian_xyz(self):
        raw = b"HEAD" + struct.pack(">fff", 1.25, -2.5, 3.75) + b"TAIL"
        points = self.mapping._SlamMappingNode._decode_points(
            raw, 20, 1, {"x": 4, "y": 8, "z": 12}, True, 100)
        self.assertEqual(1, len(points))
        self.assertAlmostEqual(1.25, points[0][0])
        self.assertAlmostEqual(-2.5, points[0][1])
        self.assertAlmostEqual(3.75, points[0][2])

    def test_slam_mapping_packet_matches_g1_go2_wire_format(self):
        payload = self.mapping._SlamMappingNode._build_payload(
            [(1.0, 2.0, 3.0)], {"x": 4.0, "y": 5.0, "yaw": 0.25})
        x, y, yaw, flags, count = struct.unpack_from("<fffBI", payload, 0)
        self.assertEqual((4.0, 5.0), (x, y))
        self.assertAlmostEqual(-0.25, yaw)
        self.assertEqual(0x03, flags)
        self.assertEqual(1, count)
        self.assertEqual((1.0, 2.0, 3.0), struct.unpack_from("<fff", payload, 17))

    def test_lidar_normalizes_pointcloud_fields_for_renderer(self):
        import struct
        node = self.device  # keep the test module's SDK stubs loaded
        del node
        lidar = _load("as2w_lidar_under_test", ROOT / "lidar.py")
        raw = b"\x00\x00\x00\x00" + struct.pack("<fff", 1.0, 2.0, 3.0) + b"\x00\x00\x00\x00"
        normalized = lidar._LidarNode._to_xyz(raw, 20, 1,
                                               {"x": 4, "y": 8, "z": 12}, False)
        x, y, z = struct.unpack("<fff", normalized)
        self.assertAlmostEqual(1.308, x, places=2)
        self.assertAlmostEqual(2.879, y, places=2)
        self.assertAlmostEqual(-2.0, z, places=3)

    def test_lidar_normalizes_big_endian_xyz(self):
        import struct
        lidar = _load("as2w_lidar_endian_test", ROOT / "lidar.py")
        raw = struct.pack(">fff", 1.0, -2.0, 3.0)
        normalized = lidar._LidarNode._to_xyz(raw, 12, 1,
                                               {"x": 0, "y": 4, "z": 8}, True)
        x, y, z = struct.unpack("<fff", normalized)
        self.assertAlmostEqual(1.308, x, places=2)
        self.assertAlmostEqual(2.879, y, places=2)
        self.assertAlmostEqual(2.0, z, places=3)

    def test_lidar_applies_as2w_jt128_mount_rotation(self):
        import struct
        lidar = _load("as2w_lidar_mount_test", ROOT / "lidar.py")
        raw = struct.pack("<fff", 1.0, 0.0, 0.0)
        normalized = lidar._LidarNode._to_xyz(raw, 12, 1,
                                               {"x": 0, "y": 4, "z": 8}, False)
        x, y, z = struct.unpack("<fff", normalized)
        self.assertAlmostEqual(0.9945, x, places=3)
        self.assertAlmostEqual(-0.1045, y, places=3)
        self.assertAlmostEqual(0.0, z, places=3)


if __name__ == "__main__":
    unittest.main()
