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


class CountingLock:
    """可重入锁 + 持有计数。

    ``threading.RLock`` 在同一线程里可重入，所以「从回调里再 acquire 一次」永远成功，
    测不出「当前是否被持有」。这里额外记一层深度，让用例能直接断言临界区。
    """

    def __init__(self):
        self._lock = threading.RLock()
        self._depth = 0

    def acquire(self, blocking=True, timeout=-1):
        got = self._lock.acquire(blocking, timeout) if blocking else self._lock.acquire(False)
        if got:
            self._depth += 1
        return got

    def release(self):
        self._depth = max(0, self._depth - 1)
        self._lock.release()

    def __enter__(self):
        self.acquire()
        return self

    def __exit__(self, *exc_info):
        self.release()
        return False

    def held(self):
        return self._depth > 0


class FakeNative:
    def __init__(self):
        self.sent = []
        self.enabled = True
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
        # 与 M20Nodes 一样有底盘仲裁锁，才能测「检查与激活是否原子」。
        self.chassis_lock = CountingLock()
        # 默认机器人已经站好：实时控制的闸门要能通过，否则所有 live 用例都会被拦。
        self.motion_state = 1
        self.events = []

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

    def motion_summary(self):
        return {"state": self.motion_state}

    def publish_motion_event(self, event, **data):
        self.events.append((event, data))
        return {"event": event, **data}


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

    def test_posture_change_after_start_stops_the_stream(self):
        """start 时站着不代表现在还站着：闸门必须每帧过，不能只在 start 过。"""
        plugin, nodes = self.make_plugin()
        plugin.dispatch("start", {"input_topic": "/ctrl", "dry_run": False, "confirm": True})
        plugin._on_message(_StringMessage(command_message()))
        self.assertEqual(1, len(nodes.stream_calls))

        nodes.motion_state = 4  # lie：策略还在按 20 Hz 发指令，但底盘已经不能动
        plugin._on_message(_StringMessage(command_message(seq=2)))
        self.assertEqual(1, len(nodes.stream_calls), "姿态变了就不能再写流")
        self.assertIsNone(nodes.active_stream, "已有流必须被停掉，而不是留在那儿")
        self.assertIn("loco_servo_silence", nodes.stopped)
        self.assertGreaterEqual(plugin.dispatch("info", {})["refused"], 1)
        self.assertIn("loco_servo_gate_refused", [event for event, _ in nodes.events])

    def test_native_channel_disabled_mid_stream_stops_the_stream(self):
        plugin, nodes = self.make_plugin()
        plugin.dispatch("start", {"input_topic": "/ctrl", "dry_run": False, "confirm": True})
        plugin._on_message(_StringMessage(command_message()))
        self.assertEqual(1, len(nodes.stream_calls))

        nodes.native.enabled = False
        plugin._on_message(_StringMessage(command_message(seq=2)))
        self.assertEqual(1, len(nodes.stream_calls))
        self.assertIsNone(nodes.active_stream)
        self.assertEqual("NATIVE_DISABLED", nodes.events[-1][1]["code"])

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

    def test_live_start_is_refused_unless_the_robot_can_move(self):
        """confirm=true 只是调用方的声明，不是机器人的姿态。"""
        for state, code in ((4, "MOTION_NOT_PERMITTED"),      # lie
                            (2, "MOTION_NOT_PERMITTED"),      # soft_estop
                            (0, "MOTION_NOT_PERMITTED"),      # idle
                            (None, "MOTION_STATE_UNKNOWN")):
            plugin, nodes = self.make_plugin()
            nodes.motion_state = state
            result = plugin.dispatch("start", {"input_topic": "/ctrl", "dry_run": False, "confirm": True})
            self.assertEqual("error", result["state"], f"state={state} 不该放行")
            self.assertEqual(code, result["code"])
            self.assertEqual("idle", plugin.dispatch("info", {})["state"])
            self.assertEqual([], nodes.stream_calls, "被拒时不能下发任何速度")

    def test_live_start_is_refused_when_the_native_channel_is_disabled(self):
        plugin, nodes = self.make_plugin()
        nodes.native.enabled = False
        result = plugin.dispatch("start", {"input_topic": "/ctrl", "dry_run": False, "confirm": True})
        self.assertEqual("NATIVE_DISABLED", result["code"])

    def test_dry_run_start_ignores_the_motion_gate(self):
        """空跑不驱动底盘，不该被姿态挡住。"""
        plugin, nodes = self.make_plugin()
        nodes.motion_state = None
        self.assertEqual("ready", plugin.dispatch("start", {"input_topic": "/ctrl", "dry_run": True})["state"])

    def test_runtime_transition_to_live_also_goes_through_the_gate(self):
        plugin, nodes = self.make_plugin()
        plugin.dispatch("start", {"input_topic": "/ctrl", "dry_run": True})
        nodes.motion_state = 4                          # 机器人在此刻趴下了
        result = plugin.dispatch("config", {"dry_run": False, "confirm": True})
        self.assertFalse(result["ok"])
        self.assertEqual("MOTION_NOT_PERMITTED", result["code"])
        self.assertTrue(plugin.dispatch("info", {})["dry_run"], "被拒后必须仍是空跑")
        nodes.motion_state = 1
        okay = plugin.dispatch("config", {"dry_run": False, "confirm": True})
        self.assertTrue(okay["ok"])
        self.assertFalse(okay["dry_run"])

    def test_info_reports_topic_in_for_canvas_wiring(self):
        plugin, _ = self.make_plugin()
        idle = plugin.dispatch("info", {})
        self.assertEqual([], idle["topic_in"], "还没启动时没有可接的话题")
        self.assertEqual([{"topic": "/probe", "format": "control/velocity"}],
                         plugin.dispatch("info", {"input_topic": "/probe"})["topic_in"])
        plugin.dispatch("start", {"input_topic": "/ctrl", "dry_run": True})
        self.assertEqual([{"topic": "/ctrl", "format": "control/velocity"}],
                         plugin.dispatch("info", {})["topic_in"])

    def test_resume_after_hold_publishes_one_event_not_one_per_frame(self):
        """底盘在被停流之后重新动起来必须报一声，但不能每帧都报。"""
        plugin, nodes = self.make_plugin()
        plugin.dispatch("start", {"input_topic": "/ctrl", "dry_run": True})
        plugin.dispatch("config", {"dry_run": False, "confirm": True})
        plugin._apply((0.2, 0, 0, 0, 0, 0))
        plugin._apply((0.2, 0, 0, 0, 0, 0))
        self.assertEqual(["loco_servo_motion_resumed"], [event for event, _ in nodes.events])
        plugin._hold()
        plugin._apply((0.2, 0, 0, 0, 0, 0))
        self.assertEqual(["loco_servo_motion_resumed", "loco_servo_motion_resumed"],
                         [event for event, _ in nodes.events])

    def test_explicit_motion_pauses_running_stream(self):
        plugin, nodes = self.make_plugin()
        plugin.dispatch("start", {"input_topic": "/ctrl", "dry_run": True})
        self.assertTrue(plugin.pause_for_explicit_command(reason="motion.stand"))
        self.assertEqual("paused", plugin.dispatch("info", {})["state"])

    def test_resume_is_refused_while_motion_owns_the_chassis(self):
        """暂停期间 motion 拿走了底盘，恢复就等于把它的指令顶掉。"""
        plugin, nodes = self.make_plugin()
        plugin.dispatch("start", {"input_topic": "/ctrl", "dry_run": True})
        plugin.pause_for_explicit_command(reason="motion.stand")
        nodes._motion_command = {"owner": "motion", "command": 21}
        result = plugin.dispatch("resume", {})
        self.assertEqual("error", result["state"])
        self.assertEqual("CHASSIS_BUSY", result["code"])
        self.assertIn("motion", result["message"])
        self.assertEqual("paused", plugin.dispatch("info", {})["state"], "被拒后必须仍是暂停态")
        # 占用者退出后可以正常恢复。
        nodes._motion_command = None
        self.assertEqual("running", plugin.dispatch("resume", {})["state"])

    def test_resume_is_refused_while_navigation_holds_the_lease(self):
        plugin, nodes = self.make_plugin()
        plugin.dispatch("start", {"input_topic": "/ctrl", "dry_run": True})
        plugin.pause_for_explicit_command(reason="navigation goal")
        nodes.nav_active = True
        result = plugin.dispatch("resume", {})
        self.assertEqual("error", result["state"])
        self.assertIn("navigation", result["message"])
        self.assertEqual("paused", plugin.dispatch("info", {})["state"])

    def test_pause_is_still_allowed_while_another_card_owns_the_chassis(self):
        """暂停只会让底盘更安全，不该被仲裁拦下。"""
        plugin, nodes = self.make_plugin()
        plugin.dispatch("start", {"input_topic": "/ctrl", "dry_run": True})
        nodes._motion_command = {"owner": "motion", "command": 21}
        self.assertEqual("paused", plugin.dispatch("pause", {})["state"])

    def test_start_holds_the_chassis_lock_through_activation(self):
        """检查占用与置 running 必须在同一临界区，否则中间能被 motion 插进来。"""
        nodes = FakeNodes()
        observed = {}
        timers = []

        def factory(topic, callback):
            observed["locked"] = nodes.chassis_lock.held()
            return object(), object()

        plugin = plugin_mod.M20LocoServoPlugin(
            nodes, ros2=FakeRos2(), subscription_factory=factory,
            timer_factory=lambda period, callback: timers.append(period) or object(),
        )
        self.assertEqual("ready", plugin.dispatch("start", {"input_topic": "/ctrl", "dry_run": True})["state"])
        self.assertTrue(observed["locked"], "订阅（激活）阶段必须仍持有底盘锁")
        self.assertFalse(nodes.chassis_lock.held(), "返回后必须释放")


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
        self.reply = {"ErrorCode": 0}
        self.raise_on_request = False
        self.lock_held_during_request = None
        self.chassis_lock = CountingLock()
        self.native = types.SimpleNamespace(request=self._request)

    def _request(self, message_type, command, items=None):
        self.requests.append((message_type, command, items))
        # 请求发出时底盘锁是否被派发方持有：这就是「暂停 + 下发」在同一个临界区里。
        self.lock_held_during_request = self.chassis_lock.held()
        if self.raise_on_request:
            raise TimeoutError("basic_server TCP 响应超时")
        return dict(self.reply)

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

    def test_disabled_basic_server_does_not_take_the_lease(self):
        """请求根本没出门（原生通道关闭）时记租约，等于白锁底盘 600 秒。"""
        nodes = self.make_nodes()
        nodes.reply = {"state": "disabled"}
        plugin = m20.M20ProNavigationPlugin(nodes)
        plugin.dispatch("goal", {"x": 1.0, "y": 2.0, "yaw": 0.0})
        self.assertEqual([], nodes.leases)
        self.assertFalse(nodes.navigation_active())

    def test_rejected_goal_does_not_take_the_lease(self):
        """回执带非零错误时导航没跑起来，不该把底盘锁 600 秒。"""
        nodes = self.make_nodes()
        nodes.reply = {"ErrorCode": 7}
        plugin = m20.M20ProNavigationPlugin(nodes)
        plugin.dispatch("goal", {"x": 1.0, "y": 2.0, "yaw": 0.0})
        self.assertEqual([], nodes.leases)
        self.assertFalse(nodes.navigation_active())

    def test_rejected_localize_does_not_take_the_lease(self):
        nodes = self.make_nodes()
        nodes.reply = {"PatrolDevice": {"Type": 2101, "Command": 1, "Items": {"Result": 2}}}
        plugin = m20.M20ProNavigationPlugin(nodes)
        plugin.dispatch("localize", {"x": 0.0, "y": 0.0, "yaw": 0.0})
        self.assertEqual([], nodes.leases)

    def test_goal_that_throws_takes_no_lease(self):
        nodes = self.make_nodes()
        nodes.raise_on_request = True
        plugin = m20.M20ProNavigationPlugin(nodes)
        with self.assertRaises(TimeoutError):
            plugin.dispatch("goal", {"x": 1.0, "y": 2.0, "yaw": 0.0})
        self.assertEqual([], nodes.leases)

    def test_cancel_rejected_by_device_keeps_the_lease(self):
        """取消被拒时导航可能还在跑，这时松手会让 servo 抢到底盘。"""
        nodes = self.make_nodes()
        plugin = m20.M20ProNavigationPlugin(nodes)
        plugin.dispatch("goal", {"x": 1.0, "y": 2.0, "yaw": 0.0})
        nodes.reply = {"ErrorCode": 3}
        plugin.dispatch("cancel", {})
        self.assertEqual((1004, 1), nodes.requests[-1][:2])
        self.assertTrue(nodes.navigation_active(), "取消失败必须保留租约")
        self.assertNotIn(False, nodes.leases)

    def test_cancel_that_throws_keeps_the_lease(self):
        nodes = self.make_nodes()
        plugin = m20.M20ProNavigationPlugin(nodes)
        plugin.dispatch("goal", {"x": 1.0, "y": 2.0, "yaw": 0.0})
        nodes.raise_on_request = True
        with self.assertRaises(TimeoutError):
            plugin.dispatch("cancel", {})
        self.assertTrue(nodes.navigation_active(), "取消超时不能当成取消成功")

    def test_navigation_dispatch_holds_the_chassis_lock_while_acting(self):
        nodes = self.make_nodes()
        plugin = m20.M20ProNavigationPlugin(nodes)
        plugin.dispatch("goal", {"x": 1.0, "y": 2.0, "yaw": 0.0})
        self.assertTrue(nodes.lock_held_during_request,
                        "pause + 下发必须在底盘锁内完成，否则 servo 能插进中间")


class MotionArbitrationTests(unittest.TestCase):
    """motion 卡的抢占也必须在底盘锁内：否则暂停之后、下发之前能被 servo 插进来。"""

    def make_nodes(self):
        class SpyServo:
            def __init__(self, lock):
                self.lock = lock
                self.paused = []
                self.lock_held_when_pausing = None

            def pause_for_explicit_command(self, reason=""):
                self.paused.append(reason)
                self.lock_held_when_pausing = self.lock.held()
                return True

        lock = CountingLock()
        nodes = types.SimpleNamespace(
            chassis_lock=lock,
            native=types.SimpleNamespace(request=lambda t, c, i=None: {"ErrorCode": 0}),
            publish_motion_event=lambda *a, **k: None,
        )
        nodes.loco_servo = SpyServo(lock)
        return nodes

    def test_motion_dispatch_holds_the_chassis_lock_while_preempting(self):
        nodes = self.make_nodes()
        plugin = m20.M20MotionPlugin(nodes)
        plugin.dispatch("stand", {"transport": "native"})
        self.assertEqual(["motion.stand"], nodes.loco_servo.paused)
        self.assertTrue(nodes.loco_servo.lock_held_when_pausing,
                        "抢占 servo 时必须已经握住底盘锁")
        self.assertFalse(nodes.chassis_lock.held(), "返回后必须释放")

    def test_motion_dispatch_works_without_a_servo_card(self):
        """没启用 loco_servo 时不能因为缺锁/缺插件就走不通。"""
        nodes = types.SimpleNamespace(
            chassis_lock=CountingLock(),
            native=types.SimpleNamespace(request=lambda t, c, i=None: {"ErrorCode": 0}),
            publish_motion_event=lambda *a, **k: None,
        )
        plugin = m20.M20MotionPlugin(nodes)
        self.assertEqual({"ErrorCode": 0}, plugin.dispatch("stand", {"transport": "native"}))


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
