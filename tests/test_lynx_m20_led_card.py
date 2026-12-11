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
    """按 BasicServerClient.request() 的真实返回形状给回执：整包 PatrolDevice 信封。"""

    def __init__(self, error_code=0):
        self.calls = []
        self.error_code = error_code

    def request(self, message_type, command, items=None):
        self.calls.append((message_type, command, dict(items or {})))
        return {
            "PatrolDevice": {
                "Type": message_type,
                "Command": command,
                "Items": {"ErrorCode": self.error_code},
            }
        }


class FakeNodes:
    def __init__(self, error_code=0): self.native = FakeNative(error_code)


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

    def _envelope(self, error_code, *, where="Items"):
        body = {"Type": 1101, "Command": 2}
        if where == "Items":
            body["Items"] = {"ErrorCode": error_code}
        elif where == "body":
            body["ErrorCode"] = error_code
        return {"PatrolDevice": body}

    def test_nested_error_code_inside_the_envelope_is_honoured(self):
        # request() 返回的是整包 {"PatrolDevice": {"Items": {"ErrorCode": n}}}。
        # 只看顶层的话，设备明确拒绝也会被报成 ok=true，画布上就是「灯已打开」。
        for where in ("Items", "body"):
            for code in (5, "5", -1):
                payload = led_spec.build_led_payload(
                    {"Front": 1, "Back": 1}, self._envelope(code, where=where))
                self.assertFalse(payload["ok"], f"{where} {code} should be a failure")
                self.assertEqual(str(code), payload["native_error_code"])
                self.assertIn(str(code), payload["error"])
                self.assertEqual(1, payload["front"], "失败时要保留下发值，不能报成 0")

    def test_zero_and_absent_error_code_are_both_success(self):
        zero = led_spec.build_led_payload({"Front": 1, "Back": 0}, self._envelope(0))
        self.assertTrue(zero["ok"])
        self.assertEqual("0", zero["native_error_code"])
        silent = led_spec.build_led_payload(
            {"Front": 1, "Back": 0}, self._envelope(0, where="none"))
        self.assertTrue(silent["ok"], "回执没声明错误就是成功，不能凭空判失败")
        self.assertIsNone(silent["native_error_code"])

    def test_payload_stays_flat_for_the_renderer(self):
        payload = led_spec.build_led_payload({"Front": 1, "Back": 0}, self._envelope(9))
        self.assertTrue(all(not isinstance(v, (dict, list)) for v in payload.values()),
                        "整包回执不能塞进 payload：topic_out 是 data/json，要全标量")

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

    def test_stop_does_not_claim_the_lights_went_off(self):
        # stop 只结束卡的生命周期，不发原生命令。以前这里把 _items 重置成 0，
        # 于是 info 报 front=0/rear=0 而灯还亮着——正是操作者最容易被骗的那种状态。
        nodes = FakeNodes()
        plugin = m20.M20LedPlugin(nodes)
        plugin.dispatch("set", {"front": True, "rear": True})
        self.assertEqual({"state": "idle"}, plugin.dispatch("stop", {}))
        info = plugin.dispatch("info", {})
        self.assertEqual(1, info["front"])
        self.assertEqual(1, info["rear"])
        self.assertEqual([(1101, 2, {"Front": 1, "Back": 1})], nodes.native.calls,
                         "stop 不该发原生命令，灯的状态只能由 set 改变")

    def test_rejected_native_reply_surfaces_as_not_ok(self):
        nodes = FakeNodes(error_code=7)
        result = m20.M20LedPlugin(nodes).dispatch("set", {"front": True, "rear": False})
        self.assertFalse(result["ok"])
        self.assertEqual("7", result["native_error_code"])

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
