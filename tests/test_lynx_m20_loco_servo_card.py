from __future__ import annotations

import ast
import importlib.util
import sys
import threading
import time
import types
import unittest
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
DRIVER = ROOT / "deep_robotics/lynx_m20"
sys.path.insert(0, str(ROOT))
sys.path.insert(0, str(DRIVER))


def load(name, path):
    spec = importlib.util.spec_from_file_location(name, path)
    module = importlib.util.module_from_spec(spec)
    assert spec.loader
    spec.loader.exec_module(module)
    return module


spec = load("lynx_m20_loco_servo_spec", DRIVER / "loco_servo_spec.py")
plugin_mod = load("lynx_m20_loco_servo_plugin", DRIVER / "loco_servo_plugin.py")
m20 = load("lynx_m20_loco_servo_device", DRIVER / "device.py")


class FakeNative:
    def __init__(self): self.sent = []
    def send_velocity(self, command, items):
        self.sent.append((command, dict(items)))
        return {"ErrorCode": 0}


class FakeCore:
    def __init__(self): self.added = []; self.removed = []; self.timers = []; self.destroyed = []
    def add_node(self, node): self.added.append(node)
    def remove_node(self, node): self.removed.append(node)
    def create_timer(self, period, callback): self.timers.append((period, callback)); return object()
    def destroy_timer(self, timer): self.destroyed.append(timer)


class FakeRos2:
    def __init__(self): self.executor_core = FakeCore()


class FakeNodes:
    """替身：servo 流/导航租约都按 M20Nodes 的新接口记账。"""

    def __init__(self):
        self.native = FakeNative()
        self.core = FakeCore()
        self._motion_command = None
        self.stopped = []
        self.stream_calls = []
        self.active_stream = None
        self.nav_active = False

    def stop_velocity(self, reason="command"):
        self.stopped.append(reason)

    def open_servo_stream(self, command, values):
        self.stream_calls.append((command, dict(values)))
        self.active_stream = {"command": command, "values": dict(values)}
        return {"state": "streaming", "command": command}

    def close_servo_stream(self, reason="loco_servo_silence"):
        if self.active_stream is None:
            return False
        self.stopped.append(reason)
        self.active_stream = None
        return True

    def mark_navigation(self, active=True):
        self.nav_active = bool(active)

    def navigation_active(self):
        return self.nav_active


class SpecTests(unittest.TestCase):
    def test_descriptor_is_twist_with_pinned_axes_and_force_torque(self):
        from common.control import parse_descriptor
        d = spec.build_descriptor()
        parsed = parse_descriptor(d)
        self.assertEqual("twist", parsed.mode)
        self.assertEqual(6, parsed.dof)
        self.assertEqual([0.0, 0.0, 0.0], [d["limits"]["lower"][i] for i in (2, 3, 4)])
        self.assertEqual([0.0, 0.0, 0.0], [d["limits"]["upper"][i] for i in (2, 3, 4)])
        self.assertIsNone(d["force_torque"])
        self.assertEqual(500, d["rate"]["watchdog_ms"])
        self.assertNotIn("max_velocity", d["limits"])

    def test_speed_argument_range(self):
        self.assertEqual(0.5, spec.validate_speed_argument(0.5, name="vx"))
        for bad in (2, -1.1, "x", None, float("nan")):
            with self.assertRaises(ValueError, msg=f"{bad!r} should be rejected"):
                spec.validate_speed_argument(bad, name="vx")

    def test_dry_run_confirmation(self):
        self.assertEqual((True, None), spec.resolve_dry_run({"dry_run": True}, True))
        self.assertEqual((True, "CONFIRM_REQUIRED"), spec.resolve_dry_run({"dry_run": False}, True))
        self.assertEqual((False, None), spec.resolve_dry_run({"dry_run": False, "confirm": True}, True))
        self.assertEqual((True, "INVALID_ARGUMENT"), spec.resolve_dry_run({"dry_run": "no"}, True))
        self.assertEqual((True, None), spec.resolve_dry_run({}, True))

    def test_native_payload_maps_only_three_axes(self):
        payload = spec.native_axis_payload([0.3, -0.2, 0, 0, 0, 0.8])
        self.assertEqual({"X": 0.3, "Y": -0.2, "Z": 0.0, "Roll": 0.0, "Pitch": 0.0, "Yaw": 0.8}, payload)


class PluginTests(unittest.TestCase):
    def make_plugin(self, nodes=None):
        nodes = nodes or FakeNodes()
        # 单测注入假订阅/定时器工厂，绕开 rclpy（生产走 _open_subscription/_open_timer）。
        factory = lambda topic, callback: (object(), object())
        timers = []

        def timer_factory(period, callback):
            timers.append((period, callback))
            return object()

        plugin = plugin_mod.M20LocoServoPlugin(nodes, ros2=FakeRos2(),
                                               subscription_factory=factory,
                                               timer_factory=timer_factory)
        plugin.test_timers = timers
        return plugin, nodes

    def test_tool_is_actuator_with_base_resource_and_velocity_input(self):
        plugin, _ = self.make_plugin()
        definition = plugin.get_tool()
        self.assertEqual("loco_servo", definition["name"])
        self.assertEqual("actuator", definition["type"])
        self.assertEqual(["base"], definition["inputSchema"]["x-resource"])
        self.assertTrue(definition["inputSchema"]["x-is-dangerous"])
        self.assertEqual("control/velocity", definition["topic_in"][0]["format"])

    def test_start_requires_topic_and_starts_dry_run(self):
        plugin, _ = self.make_plugin()
        self.assertEqual("INVALID_ARGUMENT", plugin.dispatch("start", {})["code"])
        result = plugin.dispatch("start", {"input_topic": "/ctrl", "dry_run": True})
        self.assertEqual("ready", result["state"])
        self.assertTrue(result["dry_run"])
        self.assertEqual("running", plugin.dispatch("info", {})["state"])

    def test_live_mode_requires_confirm(self):
        plugin, _ = self.make_plugin()
        result = plugin.dispatch("start", {"input_topic": "/ctrl", "dry_run": False})
        self.assertEqual("CONFIRM_REQUIRED", result["code"])
        self.assertEqual("idle", plugin.dispatch("info", {})["state"])

    def test_stop_is_idle_and_holds(self):
        plugin, nodes = self.make_plugin()
        plugin.dispatch("start", {"input_topic": "/ctrl", "dry_run": True})
        self.assertEqual({"state": "idle"}, plugin.dispatch("stop", {}))
        self.assertEqual("idle", plugin.dispatch("info", {})["state"])

    def test_apply_is_dry_run_until_confirmed(self):
        plugin, nodes = self.make_plugin()
        plugin.dispatch("start", {"input_topic": "/ctrl", "dry_run": True})
        plugin._apply((0.5, 0, 0, 0, 0, 0))
        self.assertEqual([], nodes.stream_calls)
        plugin.dispatch("config", {"dry_run": False, "confirm": True})
        plugin._apply((0.5, 0, 0, 0, 0, 0))
        self.assertEqual([(spec.NATIVE_AXIS_COMMAND, {"X": 0.5, "Y": 0.0, "Z": 0.0,
                                                      "Roll": 0.0, "Pitch": 0.0, "Yaw": 0.0})],
                         nodes.stream_calls)
        # 不走裸帧：原生单帧发送必须为空，停止才由流的零帧负责。
        self.assertEqual([], nodes.native.sent)

    def test_silence_holds_the_stream(self):
        plugin, nodes = self.make_plugin()
        plugin.dispatch("start", {"input_topic": "/ctrl", "dry_run": False, "confirm": True})
        plugin._apply((0.5, 0, 0, 0, 0, 0))
        plugin._hold()
        self.assertEqual(["loco_servo_silence"], nodes.stopped)
        self.assertIsNone(nodes.active_stream)

    def test_watchdog_timer_fires_without_any_new_message(self):
        """报文停了以后，只有定时器能发现静默——这正是机审 blocking ①。"""
        plugin, nodes = self.make_plugin()
        plugin.dispatch("start", {"input_topic": "/ctrl", "dry_run": False, "confirm": True})
        self.assertEqual(1, len(plugin.test_timers))
        period, tick_callback = plugin.test_timers[0]
        self.assertAlmostEqual(spec.WATCHDOG_MS / 2000.0, period)

        plugin._on_message(_StringMessage(command_message()))
        self.assertEqual(1, len(nodes.stream_calls))

        # 推进时钟但不再投递任何报文：定时器回调必须自己把流停掉。
        real_clock = plugin._sink._clock
        plugin._sink._clock = lambda: real_clock() + spec.WATCHDOG_MS + 1
        tick_callback()
        self.assertEqual(["loco_servo_silence"], nodes.stopped)

    def test_timer_failure_refuses_start(self):
        nodes = FakeNodes()

        def broken_timer(period, callback):
            raise RuntimeError("no executor")

        plugin = plugin_mod.M20LocoServoPlugin(
            nodes, ros2=FakeRos2(),
            subscription_factory=lambda t, c: (object(), object()),
            timer_factory=broken_timer)
        result = plugin.dispatch("start", {"input_topic": "/ctrl", "dry_run": True})
        self.assertEqual("error", result["state"])
        self.assertIn("定时器", result["message"])
        self.assertEqual("idle", plugin.dispatch("info", {})["state"])

    def test_stop_destroys_timer_and_closes_stream(self):
        plugin, nodes = self.make_plugin()
        plugin.dispatch("start", {"input_topic": "/ctrl", "dry_run": False, "confirm": True})
        plugin._apply((0.3, 0, 0, 0, 0, 0))
        self.assertEqual({"state": "idle"}, plugin.dispatch("stop", {}))
        self.assertEqual(["loco_servo_silence"], nodes.stopped)
        self.assertEqual(1, len(nodes.core.destroyed))
        self.assertFalse(plugin.dispatch("info", {})["watchdog_timer"])

    def test_refuses_start_while_motion_in_flight(self):
        plugin, nodes = self.make_plugin()
        nodes._motion_command = {"transport": "native"}
        result = plugin.dispatch("start", {"input_topic": "/ctrl", "dry_run": True})
        self.assertEqual("error", result["state"])
        self.assertIn("motion", result["message"])

    def test_refuses_start_while_navigation_lease_active(self):
        """导航不写 _motion_command，必须靠租约挡住 servo（机审 blocking ③）。"""
        plugin, nodes = self.make_plugin()
        nodes.mark_navigation(True)
        result = plugin.dispatch("start", {"input_topic": "/ctrl", "dry_run": True})
        self.assertEqual("error", result["state"])
        self.assertIn("navigation", result["message"])
        nodes.mark_navigation(False)
        self.assertEqual("ready", plugin.dispatch("start", {"input_topic": "/ctrl", "dry_run": True})["state"])

    def test_explicit_motion_pauses_running_stream(self):
        plugin, nodes = self.make_plugin()
        plugin.dispatch("start", {"input_topic": "/ctrl", "dry_run": True})
        self.assertTrue(plugin.pause_for_explicit_command(reason="motion.stand"))
        self.assertEqual("paused", plugin.dispatch("info", {})["state"])


class _StringMessage:
    """std_msgs/String 的最小替身：插件只读 .data。"""

    def __init__(self, payload):
        import json
        self.data = json.dumps(payload)


def command_message(values=(0.5, 0.0, 0.0, 0.0, 0.0, 0.0), seq=1):
    """一条能通过契约/时效检查的 motus.control/1 twist 报文。"""
    return {
        "schema": "motus.control/1",
        "mode": "twist",
        "dof": 6,
        "values": list(values),
        "seq": seq,
        "source": "unit-test",
        "ttl_ms": 500,
        "stamp_ms": int(time.time() * 1000),
    }


class ServoStreamTests(unittest.TestCase):
    """直接测 M20Nodes 的 servo 流接口：零帧必须走 Cmd=21（机审 blocking ②）。"""

    def make_nodes(self):
        nodes = object.__new__(m20.M20Nodes)
        nodes.native = FakeNative()
        nodes._motion_condition = threading.Condition(threading.Lock())
        nodes._motion_command = None
        nodes._active_motion = None
        nodes._motion_shutdown = True          # 不起后台流线程，只验同步接口
        nodes.native_velocity_command = 25
        nodes.navigation_lease_seconds = 600.0
        nodes._navigation_at = None
        nodes.events = []
        nodes.publish_motion_event = lambda event, **data: nodes.events.append((event, data))
        return nodes

    @staticmethod
    def payload(x):
        return {"X": x, "Y": 0.0, "Z": 0.0, "Roll": 0.0, "Pitch": 0.0, "Yaw": 0.0}

    def test_open_updates_in_place_and_stop_uses_cmd21_zero_frames(self):
        nodes = self.make_nodes()
        nodes.open_servo_stream(21, self.payload(0.5))
        self.assertEqual(21, nodes.native.sent[0][0])
        self.assertEqual("loco_servo", nodes._motion_command["owner"])
        # 关键：stop_velocity 的回落命令已被跟踪成 21，而不是默认的 25。
        self.assertEqual(21, nodes.native_velocity_command)

        before = len(nodes.native.sent)
        nodes.open_servo_stream(21, self.payload(0.2))
        self.assertEqual(before, len(nodes.native.sent),
                         "同一路流内更新不应重发帧、也不应重启流")
        self.assertEqual(0.2, nodes._motion_command["values"]["X"])

        self.assertTrue(nodes.close_servo_stream())
        tail = nodes.native.sent[-3:]
        self.assertEqual([21, 21, 21], [command for command, _ in tail])
        self.assertTrue(all(value == 0 for _, values in tail for value in values.values()))
        self.assertIsNone(nodes._motion_command)
        self.assertFalse(nodes.close_servo_stream(), "没有在飞的 servo 流时不应再发零帧")

    def test_navigation_lease_is_bounded_and_clearable(self):
        nodes = self.make_nodes()
        nodes.navigation_lease_seconds = 0.05
        self.assertFalse(nodes.navigation_active())
        nodes.mark_navigation(True)
        self.assertTrue(nodes.navigation_active())
        time.sleep(0.08)
        self.assertFalse(nodes.navigation_active(), "租约必须自己过期，不能把底盘永久锁死")
        nodes.mark_navigation(True)
        nodes.mark_navigation(False)
        self.assertFalse(nodes.navigation_active())


class FakeServo:
    def __init__(self):
        self.paused = []

    def pause_for_explicit_command(self, reason=""):
        self.paused.append(reason)
        return True


class NavNodes:
    """navigation 卡的替身：记录请求、租约与 servo 暂停。"""

    def __init__(self):
        self.loco_servo = FakeServo()
        self.requests = []
        self.leases = []
        self.native = types.SimpleNamespace(request=self._request)

    def _request(self, message_type, command, items=None):
        self.requests.append((message_type, command, items))
        return {"ErrorCode": 0}

    def mark_navigation(self, active=True):
        self.leases.append(active)

    def navigation_active(self):
        return bool(self.leases and self.leases[-1])


class NavigationArbitrationTests(unittest.TestCase):
    def make_nodes(self):
        return NavNodes()

    def test_goal_pauses_servo_and_takes_the_lease(self):
        nodes = self.make_nodes()
        plugin = m20.M20ProNavigationPlugin(nodes)
        plugin.dispatch("goal", {"x": 1.0, "y": 2.0, "yaw": 0.0})
        self.assertEqual(["navigation goal"], nodes.loco_servo.paused)
        self.assertEqual([True], nodes.leases)
        self.assertEqual((1003, 1), nodes.requests[-1][:2])

    def test_cancel_pauses_servo_and_releases_the_lease(self):
        nodes = self.make_nodes()
        plugin = m20.M20ProNavigationPlugin(nodes)
        plugin.dispatch("goal", {"x": 1.0, "y": 2.0, "yaw": 0.0})
        plugin.dispatch("cancel", {})
        self.assertEqual(["navigation goal", "navigation cancel"], nodes.loco_servo.paused)
        self.assertFalse(nodes.leases[-1])
        self.assertEqual((1004, 1), nodes.requests[-1][:2])

    def test_status_does_not_create_a_lease_from_nothing(self):
        nodes = self.make_nodes()
        plugin = m20.M20ProNavigationPlugin(nodes)
        plugin.dispatch("status", {})
        self.assertEqual([], nodes.leases)
        plugin.dispatch("goal", {"x": 1.0, "y": 2.0, "yaw": 0.0})
        plugin.dispatch("status", {})
        self.assertEqual([True, True], nodes.leases, "已有租约时应续租")


class BundleTests(unittest.TestCase):
    def test_registration_guard_and_copy_lines(self):
        source = (DRIVER / "device.py").read_text(encoding="utf-8")
        self.assertIn('cards_cfg.get("loco_servo", {}).get("enabled", False)', source)
        dockerfile = (DRIVER / "Dockerfile").read_text(encoding="utf-8")
        self.assertIn("loco_servo_spec.py", dockerfile)
        self.assertIn("loco_servo_plugin.py", dockerfile)
        manifest = (DRIVER / "driver.yaml").read_text(encoding="utf-8")
        self.assertIn("{ name: loco_servo,            type: actuator }", manifest)

    def test_motion_card_pauses_servo_before_acting(self):
        source = (DRIVER / "device.py").read_text(encoding="utf-8")
        tree = ast.parse(source)
        motion = next(n for n in tree.body if isinstance(n, ast.ClassDef) and n.name == "M20MotionPlugin")
        dispatch = next(n for n in motion.body if isinstance(n, ast.FunctionDef) and n.name == "dispatch")
        self.assertIn("pause_for_explicit_command", ast.unparse(dispatch))

    def test_navigation_card_pauses_servo_before_acting(self):
        source = (DRIVER / "device.py").read_text(encoding="utf-8")
        tree = ast.parse(source)
        navigation = next(n for n in tree.body
                          if isinstance(n, ast.ClassDef) and n.name == "M20ProNavigationPlugin")
        unparsed = ast.unparse(navigation)
        self.assertIn("pause_for_explicit_command", unparsed)
        self.assertIn("mark_navigation", unparsed)


if __name__ == "__main__":
    unittest.main()
