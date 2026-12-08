from __future__ import annotations

import ast
import importlib.util
import sys
import threading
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
    def __init__(self): self.added = []; self.removed = []
    def add_node(self, node): self.added.append(node)
    def remove_node(self, node): self.removed.append(node)


class FakeRos2:
    def __init__(self): self.executor_core = FakeCore()


class FakeNodes:
    def __init__(self):
        self.native = FakeNative()
        self.core = object()
        self._motion_command = None
        self.stopped = []
    def stop_velocity(self, reason="command"):
        self.stopped.append(reason)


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
        # 单测注入假订阅工厂，绕开 rclpy（生产走 _open_subscription）。
        factory = lambda topic, callback: (object(), object())
        return plugin_mod.M20LocoServoPlugin(nodes, ros2=FakeRos2(),
                                             subscription_factory=factory), nodes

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
        self.assertEqual([], nodes.native.sent)
        plugin.dispatch("config", {"dry_run": False, "confirm": True})
        plugin._apply((0.5, 0, 0, 0, 0, 0))
        self.assertEqual([(spec.NATIVE_AXIS_COMMAND, {"X": 0.5, "Y": 0.0, "Z": 0.0,
                                                      "Roll": 0.0, "Pitch": 0.0, "Yaw": 0.0})],
                         nodes.native.sent)

    def test_silence_holds_via_stop_velocity(self):
        plugin, nodes = self.make_plugin()
        plugin.dispatch("start", {"input_topic": "/ctrl", "dry_run": False, "confirm": True})
        plugin._hold()
        self.assertEqual(["loco_servo_silence"], nodes.stopped)

    def test_refuses_start_while_motion_in_flight(self):
        plugin, nodes = self.make_plugin()
        nodes._motion_command = {"transport": "native"}
        result = plugin.dispatch("start", {"input_topic": "/ctrl", "dry_run": True})
        self.assertEqual("error", result["state"])
        self.assertIn("motion", result["message"])

    def test_explicit_motion_pauses_running_stream(self):
        plugin, nodes = self.make_plugin()
        plugin.dispatch("start", {"input_topic": "/ctrl", "dry_run": True})
        self.assertTrue(plugin.pause_for_explicit_command(reason="motion.stand"))
        self.assertEqual("paused", plugin.dispatch("info", {})["state"])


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


if __name__ == "__main__":
    unittest.main()
