"""Shared vendor bundle and driver lifecycle contracts."""

from __future__ import annotations

import io
import json
import sys
import unittest
from collections import OrderedDict
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import Mock, call, patch, sentinel

ROOT = Path(__file__).resolve().parents[1]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

from common import vendor_runtime  # noqa: E402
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


class DriverLifecycleTests(unittest.TestCase):
    def test_driver_binds_before_registering_and_stops_plugins_once(self):
        sequence = Mock()
        plugin = SimpleNamespace(start=sequence.start_plugin, stop=sequence.stop_plugin)
        ros2 = SimpleNamespace(start_spin=sequence.start_spin, shutdown=sequence.shutdown_ros)
        handlers = {}

        def serve():
            sequence.serve()
            for signum in (vendor_runtime.signal.SIGTERM, vendor_runtime.signal.SIGINT):
                handlers[signum](signum, None)

        def bind(_address, _handler):
            sequence.bind()
            return SimpleNamespace(serve_forever=serve, shutdown=sequence.shutdown_http)

        with (patch.object(vendor_runtime, "load_config", return_value={"mcp_port": 9000}),
              patch.object(vendor_runtime, "configure_cyclonedds", return_value="test"),
              patch.object(vendor_runtime, "DualDomainROS2", return_value=ros2),
              patch.object(vendor_runtime, "ThreadingHTTPServer", side_effect=bind),
              patch.object(vendor_runtime, "start_registration", side_effect=lambda *_: sequence.register()),
              patch.object(vendor_runtime.signal, "signal", side_effect=handlers.__setitem__),
              patch.object(vendor_runtime.threading, "Thread",
                           side_effect=lambda target, daemon: SimpleNamespace(start=target)),
              patch("common.logsafe.install")):
            vendor_runtime.run_driver(__file__, "test-driver", "test-server", lambda *_: [plugin])

        self.assertEqual([
            call.start_spin(), call.start_plugin(), call.bind(), call.register(), call.serve(),
            call.shutdown_http(), call.stop_plugin(), call.shutdown_ros(),
        ], sequence.mock_calls)

    def test_ros_shutdown_stops_executors_and_contexts_before_joining_threads(self):
        sequence = Mock()
        ros2 = object.__new__(vendor_runtime.DualDomainROS2)
        ros2.ctx_robot, ros2.ctx_core = sentinel.robot, sentinel.core
        ros2.rclpy = sequence.rclpy
        ros2.rclpy.ok.return_value = True
        ros2.executor_robot, ros2.executor_core = sequence.robot_executor, sequence.core_executor
        ros2._threads = [sequence.robot_thread, sequence.core_thread]

        ros2.shutdown()

        self.assertEqual([
            call.robot_executor.shutdown(), call.core_executor.shutdown(),
            call.rclpy.ok(context=sentinel.robot), call.rclpy.shutdown(context=sentinel.robot),
            call.rclpy.ok(context=sentinel.core), call.rclpy.shutdown(context=sentinel.core),
            call.robot_thread.join(timeout=1), call.core_thread.join(timeout=1),
        ], sequence.mock_calls)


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
