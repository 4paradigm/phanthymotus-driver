from __future__ import annotations

import ast
import importlib.util
import sys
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


led_spec = load("lynx_m20_led_spec", DRIVER / "led_spec.py")
m20 = load("lynx_m20_led_device", DRIVER / "device.py")


class FakeNative:
    def __init__(self): self.calls = []
    def request(self, message_type, command, items=None):
        self.calls.append((message_type, command, dict(items or {})))
        return {"ErrorCode": 0, "type": message_type, "command": command}


class FakeNodes:
    def __init__(self): self.native = FakeNative()


class LedSpecTests(unittest.TestCase):
    def test_switch_accepts_bool_and_01_only(self):
        self.assertEqual(1, led_spec.validate_switch(True))
        self.assertEqual(0, led_spec.validate_switch(False))
        self.assertEqual(1, led_spec.validate_switch(1))
        self.assertEqual(0, led_spec.validate_switch(0))
        for bad in (2, -1, 0.5, "1", None):
            with self.assertRaises(ValueError, msg=f"{bad!r} should be rejected"):
                led_spec.validate_switch(bad)

    def test_build_items_validates_both_channels_before_return(self):
        self.assertEqual({"Front": 1, "Back": 0}, led_spec.build_light_items(True, False))
        with self.assertRaises(ValueError):
            led_spec.build_light_items(True, 2)

    def test_payload_is_flat_and_reports_native_error(self):
        ok = led_spec.build_led_payload({"Front": 1, "Back": 0}, {"ErrorCode": 0})
        self.assertEqual("ready", ok["state"])
        self.assertEqual(1, ok["front"])
        self.assertEqual(0, ok["rear"])
        self.assertTrue(ok["ok"])
        bad = led_spec.build_led_payload({"Front": 1, "Back": 0}, {"ErrorCode": 42})
        self.assertFalse(bad["ok"])
        self.assertIn("42", bad["error"])

    def test_input_schema_declares_actuator_resource_and_actions(self):
        schema = led_spec.input_schema()
        self.assertEqual("lights", schema["x-resource"])
        self.assertEqual({"start", "stop", "set", "info"}, set(schema["properties"]["action"]["enum"]))
        self.assertIn("front", schema["x-action-params"]["set"]["params"])


class LedPluginTests(unittest.TestCase):
    def test_start_stop_states(self):
        plugin = m20.M20LedPlugin(FakeNodes())
        self.assertEqual({"state": "ready"}, plugin.dispatch("start", {}))
        self.assertEqual({"state": "idle"}, plugin.dispatch("stop", {}))

    def test_set_sends_1101_cmd2_and_returns_flat_payload(self):
        nodes = FakeNodes()
        plugin = m20.M20LedPlugin(nodes)
        result = plugin.dispatch("set", {"front": True, "rear": False})
        self.assertEqual([(1101, 2, {"Front": 1, "Back": 0})], nodes.native.calls)
        self.assertEqual(1, result["front"])
        self.assertEqual(0, result["rear"])
        self.assertTrue(result["ok"])

    def test_invalid_value_raises_without_sending(self):
        nodes = FakeNodes()
        plugin = m20.M20LedPlugin(nodes)
        with self.assertRaises(ValueError):
            plugin.dispatch("set", {"front": True, "rear": 9})
        self.assertEqual([], nodes.native.calls)

    def test_stop_clears_state(self):
        nodes = FakeNodes()
        plugin = m20.M20LedPlugin(nodes)
        plugin.dispatch("set", {"front": True, "rear": True})
        plugin.dispatch("stop", {})
        info = plugin.dispatch("info", {})
        self.assertEqual(0, info["front"])
        self.assertEqual(0, info["rear"])

    def test_get_tool_is_actuator_with_resource(self):
        definition = m20.M20LedPlugin(FakeNodes()).get_tool()
        self.assertEqual("led", definition["name"])
        self.assertEqual("actuator", definition["type"])
        self.assertEqual("lights", definition["inputSchema"]["x-resource"])


class LedBundleTests(unittest.TestCase):
    def test_led_registered_when_enabled(self):
        source = (DRIVER / "device.py").read_text(encoding="utf-8")
        tree = ast.parse(source)
        classes = {node.name for node in ast.walk(tree) if isinstance(node, ast.ClassDef)}
        self.assertIn("M20LedPlugin", classes)
        self.assertIn("config.yaml", (DRIVER / "Dockerfile").read_text(encoding="utf-8"))
        self.assertIn("led_spec.py", (DRIVER / "Dockerfile").read_text(encoding="utf-8"))

    def test_manifest_lists_led_as_actuator(self):
        manifest = (DRIVER / "driver.yaml").read_text(encoding="utf-8")
        self.assertIn("{ name: led,                   type: actuator }", manifest)

    def test_build_plugins_gates_led_by_config(self):
        source = (DRIVER / "device.py").read_text(encoding="utf-8")
        self.assertIn('cards_cfg.get("led", {}).get("enabled", False)', source)


if __name__ == "__main__":
    unittest.main()
