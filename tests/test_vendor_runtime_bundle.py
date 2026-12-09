"""Shared DriverBundle accepts ordered plugin collections and mappings."""

from __future__ import annotations

import io
import json
import sys
import unittest
from collections import OrderedDict
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import Mock

ROOT = Path(__file__).resolve().parents[1]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

from common.vendor_runtime import DriverBundle  # noqa: E402


class DriverBundleCollectionTests(unittest.TestCase):
    def test_mapping_registers_plugin_values_not_string_keys(self):
        first, second = object(), object()
        bundle = DriverBundle(OrderedDict((('first', first), ('second', second))))
        self.assertEqual(bundle.plugins, [first, second])

    def test_list_registration_remains_unchanged(self):
        plugin = object()
        bundle = DriverBundle([plugin])
        self.assertEqual(bundle.plugins, [plugin])


class ToolDiscoveryTests(unittest.TestCase):
    def test_discovery_hook_is_opt_in_and_dispatch_uses_static_definitions(self):
        plain_tool = {"name": "plain", "type": "actuator"}
        static_tool = {"name": "live", "type": "actuator"}
        discovered_tool = {**static_tool, "inputSchema": {"properties": {"choice": {"enum": ["one"]}}}}
        multi_tool = {"name": "multi", "type": "actuator"}
        plain = SimpleNamespace(get_tool=Mock(return_value=plain_tool))
        live = SimpleNamespace(
            get_tool=Mock(return_value=static_tool),
            get_tool_for_discovery=Mock(return_value=discovered_tool),
            dispatch=Mock(return_value={"ok": True}),
        )
        multi = SimpleNamespace(
            get_tools=Mock(return_value=[multi_tool]),
            get_tool_for_discovery=Mock(),
        )
        bundle = DriverBundle([plain, live, multi])

        self.assertEqual(bundle.get_all_tools(), [plain_tool, discovered_tool, multi_tool])
        plain.get_tool.assert_called_once_with()
        multi.get_tools.assert_called_once_with()
        multi.get_tool_for_discovery.assert_not_called()
        live.get_tool.assert_not_called()
        self.assertEqual(bundle.dispatch("live", {"action": "play"}), {"ok": True})
        live.get_tool.assert_called_once_with()
        live.get_tool_for_discovery.assert_called_once_with()
        live.dispatch.assert_called_once_with("play", {"_tool_name": "live"})


class ActionResponseHookTests(unittest.TestCase):
    def test_hook_reaches_only_plugins_that_define_it(self):
        class WithHook:
            def __init__(self):
                self.seen = []

            def response_sent(self, action_id):
                self.seen.append(action_id)

        hook, plain = WithHook(), object()
        DriverBundle([hook, plain]).action_response_sent("aid")
        self.assertEqual(hook.seen, ["aid"])

    def test_hook_exception_does_not_escape(self):
        class Bad:
            def response_sent(self, action_id):
                raise RuntimeError("boom")

        DriverBundle([Bad()]).action_response_sent("aid")  # must not raise

    def test_failed_write_preserves_the_legacy_response_hook(self):
        from common.snapshot_archive import AdmittedAction

        plugin = SimpleNamespace(response_sent=Mock(), response_failed=Mock())
        action_id = AdmittedAction("recording")
        DriverBundle([plugin]).action_response_sent(action_id, delivered=False)
        plugin.response_sent.assert_called_once_with(action_id)
        plugin.response_failed.assert_not_called()

    def test_empty_action_id_is_ignored(self):
        class WithHook:
            def __init__(self):
                self.seen = []

            def response_sent(self, action_id):
                self.seen.append(action_id)

        hook = WithHook()
        DriverBundle([hook]).action_response_sent(None)
        self.assertEqual(hook.seen, [])


class ResponseGateMarkerTests(unittest.TestCase):
    """Only an admission response may release an async completion gate."""

    def _post(self, result):
        from common.vendor_runtime import make_handler

        class Bundle:
            released = []

            def dispatch(self, name, arguments):
                return dict(result)

            def action_response_sent(self, action_id):
                self.released.append(action_id)

        bundle = Bundle()
        handler_type = make_handler(lambda: bundle, "test", "test-driver")
        handler = handler_type.__new__(handler_type)
        handler.path = "/mcp"
        body = json.dumps({"jsonrpc": "2.0", "id": 1, "method": "tools/call",
                           "params": {"name": "x", "arguments": {}}}).encode()
        handler.headers = {"Content-Length": str(len(body))}
        handler.rfile = io.BytesIO(body)
        handler.wfile = io.BytesIO()
        handler.send_response = lambda *args, **kwargs: None
        handler.send_header = lambda *args, **kwargs: None
        handler.end_headers = lambda: None
        handler.do_POST()
        raw = handler.wfile.getvalue().decode()
        outer = json.loads(raw)
        inner = json.loads(outer["result"]["content"][0]["text"])
        return bundle, inner, raw

    def test_an_admitted_action_id_is_returned_after_the_write(self):
        from common.snapshot_archive import AdmittedAction

        bundle, result, raw = self._post({"ok": True, "action_id": AdmittedAction("aid")})
        self.assertEqual(bundle.released, ["aid"])
        self.assertEqual(result["action_id"], "aid")  # the reply holds the plain id
        self.assertNotIn("response_mark", raw)
        self.assertEqual(json.loads(raw)["result"]["content"][0]["text"],
                         '{"ok": true, "action_id": "aid"}')

    def test_a_marked_value_nested_in_the_result_is_found(self):
        from common.snapshot_archive import AdmittedAction

        bundle, _, _ = self._post({"ok": True, "items": [{"action_id": AdmittedAction("aid")}]})
        self.assertEqual(bundle.released, ["aid"])

    def test_an_unmarked_response_returns_nothing(self):
        bundle, _, _ = self._post({"ok": True, "action_id": "aid"})
        self.assertEqual(bundle.released, [])

    def test_busy_response_does_not_release(self):
        bundle, result, _ = self._post({"ok": False, "code": "RECORD_IN_PROGRESS",
                                        "action_id": "aid"})
        self.assertEqual(bundle.released, [])
        self.assertEqual(result["action_id"], "aid")


if __name__ == "__main__":
    unittest.main()
