"""Contract tests for read-only diagnostics."""
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import Mock
import sys
import unittest

ROOT = Path(__file__).resolve().parents[1]
DRIVER = ROOT / "deep_robotics" / "lynx_m20"
sys.path[:0] = [str(ROOT), str(DRIVER)]
from diagnostics import DiagnosticsPlugin, parse_native_errors, FaultStatusCache, FAULT_FIELDS


def reply(items):
    return {"PatrolDevice": {"Type": 1002, "Command": 3, "Items": items}}


class DiagnosticsTests(unittest.TestCase):
    def test_empty_list_is_valid_only_for_query(self):
        r = parse_native_errors(reply({"ErrorList": []}))
        self.assertEqual(("valid", 0, []), (r["status"], r["error_count"], r["errors"]))
        self.assertNotIn("safe", r)

    def test_error_and_bad_schema_never_equal_empty(self):
        for raw in [reply({"ErrorCode": 57347, "ErrorList": []}), reply({}),
                    reply({"ErrorList": None}), {}, {"state": "disabled"},
                    {"PatrolDevice": {"Type": 1002, "Command": 5, "Items": {"ErrorList": []}}}]:
            with self.subTest(raw=raw):
                r = parse_native_errors(raw)
                self.assertNotEqual("valid", r["status"])
                self.assertIsNone(r["error_count"])
                self.assertIsNone(r["errors"])

    def test_nonempty_preserved(self):
        errors = [{"ErrorCode": 12, "ErrorMessage": "fixture"}]
        self.assertEqual(errors, parse_native_errors(reply({"ErrorList": errors}))["errors"])

    def test_fault_cache_waiting_unavailable_invalid_and_stale(self):
        clock = Mock(return_value=10)
        cache = FaultStatusCache(clock=clock)
        self.assertEqual("unavailable", cache.snapshot()["status"])
        cache.available()
        self.assertEqual("waiting", cache.snapshot()["status"])
        cache.update(SimpleNamespace(data=SimpleNamespace(imu_error=False)))
        self.assertEqual("invalid", cache.snapshot()["status"])
        sample = {name: False if name.endswith("_error") and name in ("imu_error", "wifi_error") else 0 for name in FAULT_FIELDS}
        sample["motor_heat_warn"] = 2
        cache.update(SimpleNamespace(data=SimpleNamespace(**sample)))
        self.assertEqual("fresh", cache.snapshot()["status"])
        self.assertEqual(2, cache.snapshot()["values"]["motor_heat_warn"])
        clock.return_value = 13.01
        self.assertEqual("stale", cache.snapshot()["status"])
        self.assertIsNone(cache.snapshot()["values"])

    def test_query_read_only_and_failure_clears_cache(self):
        nodes = SimpleNamespace(native=Mock(), robot=Mock(), config={})
        nodes.native.request.side_effect = [reply({"ErrorList": []}), TimeoutError()]
        plugin = DiagnosticsPlugin(nodes)
        self.assertEqual("diagnostics", plugin.get_tool()["name"])
        self.assertEqual("waiting", plugin.dispatch("info", {})["native"]["status"])
        self.assertEqual("valid", plugin.dispatch("diagnostics", {})["native"]["status"])
        self.assertEqual("transport_error", plugin.dispatch("diagnostics", {})["native"]["status"])
        self.assertIsNone(plugin.dispatch("info", {})["native"]["errors"])
        self.assertEqual([(1002, 3), (1002, 3)], [c.args for c in nodes.native.request.call_args_list])
        self.assertEqual("idle", plugin.dispatch("stop", {})["state"])

    def test_fault_subscription_optional_and_cleaned(self):
        from unittest.mock import patch
        nodes = SimpleNamespace(native=Mock(), robot=Mock(), config={})
        plugin = DiagnosticsPlugin(nodes)
        with patch("diagnostics._fault_message", return_value=None):
            plugin.start()
        self.assertEqual("unavailable", plugin.faults.snapshot()["status"])
        nodes.robot.create_subscription.assert_not_called()
        with patch("diagnostics._fault_message", return_value=object()):
            plugin.start()
            plugin.start()
        self.assertEqual(1, nodes.robot.create_subscription.call_count)
        plugin.stop()
        nodes.robot.destroy_subscription.assert_called_once()

    def test_manifest_and_registry_no_duplicate_errors(self):
        from device import M20StatePlugin
        nodes = SimpleNamespace(streams={}, rtsp_streams={})
        names = [x["name"] for x in M20StatePlugin(nodes).get_tools()]
        self.assertNotIn("errors", names)
        manifest = (DRIVER / "driver.yaml").read_text(encoding="utf-8")
        self.assertIn("name: diagnostics,", manifest)
        self.assertNotIn("name: errors,", manifest)
