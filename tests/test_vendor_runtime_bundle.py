"""Shared vendor bundle and driver lifecycle contracts."""

from __future__ import annotations

import io
import json
import sys
import threading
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


class RegistrationTests(unittest.TestCase):
    def test_refresh_event_wakes_registration_before_heartbeat_timeout(self):
        refresh = threading.Event()
        waiting = threading.Event()
        posted_again = threading.Event()
        workers = []
        requests = []
        wait = refresh.wait

        def tracked_wait(timeout):
            self.assertEqual(timeout, 30)
            waiting.set()
            return wait(timeout)

        def post(request, **_kwargs):
            requests.append(request)
            if len(requests) == 2:
                posted_again.set()
                raise SystemExit
            return io.BytesIO()

        def start_worker(*args, **kwargs):
            target = kwargs.pop("target")

            def run():
                try:
                    target()
                except SystemExit:
                    pass

            worker = threading.Thread(*args, target=run, **kwargs)
            workers.append(worker)
            return worker

        with (patch.object(refresh, "wait", side_effect=tracked_wait),
              patch.object(vendor_runtime, "threading", SimpleNamespace(Thread=start_worker)),
              patch("urllib.request.urlopen", side_effect=post)):
            vendor_runtime.start_registration(
                9000, {}, "armcafe", refresh_event=refresh, min_refresh_interval_s=0,
            )
            try:
                self.assertTrue(waiting.wait(2))
                self.assertEqual(len(requests), 1)
                refresh.set()
                self.assertTrue(posted_again.wait(2))
            finally:
                refresh.set()
                workers[0].join(timeout=2)
        self.assertFalse(workers[0].is_alive())
        self.assertEqual([request.get_method() for request in requests], ["POST", "POST"])

    def test_refresh_event_coalesces_bursts_and_retains_trailing_update(self):
        import time

        refresh = threading.Event()
        first_waiting = threading.Event()
        done = threading.Event()
        workers = []
        timestamps = []
        wait = refresh.wait

        def tracked_wait(timeout):
            if len(timestamps) == 1:
                first_waiting.set()
            return wait(timeout)

        def post(request, **_kwargs):
            timestamps.append(time.monotonic())
            if len(timestamps) == 2:
                # Trigger another update while POST #2 is in flight; it must not be lost.
                refresh.set()
            elif len(timestamps) == 3:
                done.set()
                raise SystemExit
            return io.BytesIO()

        def start_worker(*args, **kwargs):
            target = kwargs.pop("target")

            def run():
                try:
                    target()
                except SystemExit:
                    pass

            worker = threading.Thread(*args, target=run, **kwargs)
            workers.append(worker)
            return worker

        with (patch.object(refresh, "wait", side_effect=tracked_wait),
              patch.object(vendor_runtime, "threading", SimpleNamespace(Thread=start_worker)),
              patch("urllib.request.urlopen", side_effect=post)):
            vendor_runtime.start_registration(
                9000, {}, "armcafe", refresh_event=refresh, min_refresh_interval_s=0.12,
            )
            try:
                self.assertTrue(first_waiting.wait(2))
                # Burst of rapid menu updates within the cooldown window coalesces into POST #2.
                for _ in range(5):
                    refresh.set()
                self.assertTrue(done.wait(2))
            finally:
                refresh.set()
                workers[0].join(timeout=2)
        self.assertFalse(workers[0].is_alive())
        self.assertEqual(len(timestamps), 3)
        self.assertGreaterEqual(timestamps[1] - timestamps[0], 0.1)
        self.assertGreaterEqual(timestamps[2] - timestamps[1], 0.1)


class DriverLifecycleTests(unittest.TestCase):
    def test_bind_before_registration_and_stop_once(self):
        events, handlers = Mock(), {}
        server = events.bind.return_value

        def serve():
            for signum in (vendor_runtime.signal.SIGTERM, vendor_runtime.signal.SIGINT):
                handlers[signum](signum, None)

        server.serve_forever.side_effect = serve
        with (patch.multiple(vendor_runtime, load_config=lambda _: {"mcp_port": 9000},
                             configure_cyclonedds=Mock(), DualDomainROS2=events.ros,
                             ThreadingHTTPServer=events.bind, start_registration=events.register),
              patch.object(vendor_runtime.signal, "signal", handlers.__setitem__),
              patch("threading.Thread", side_effect=lambda target, daemon: SimpleNamespace(start=target)),
              patch("common.logsafe.install")):
            vendor_runtime.run_driver(__file__, "driver", "server", lambda *_: [events.plugin])
        self.assertEqual([c[0] for c in events.mock_calls], [
            "ros", "ros().start_spin", "plugin.start", "bind", "register", "bind().serve_forever",
            "plugin.stop", "bind().shutdown", "ros().shutdown",
        ])

    def test_isolated_driver_skips_core_executor_and_cleans_up_on_server_error(self):
        events = Mock()
        config = {"mcp_port": 9000, "ros": {"core_domain_id": None}}
        events.server.return_value.serve_forever.side_effect = OSError
        with (patch.multiple(vendor_runtime, load_config=Mock(side_effect=AssertionError),
                             configure_cyclonedds=Mock(), DualDomainROS2=events.ros,
                             ThreadingHTTPServer=events.server, start_registration=events.register),
              patch.object(vendor_runtime.signal, "signal"), patch("common.logsafe.install"),
              self.assertRaises(OSError)):
            vendor_runtime.run_driver(__file__, "driver", "server", lambda *_: [events.plugin], config=config)
        events.ros.assert_called_once_with(0, None)
        events.plugin.stop.assert_called_once()
        events.ros.return_value.shutdown.assert_called_once()

    def test_request_while_stopping_is_refused_without_traceback(self):
        import contextlib
        import threading
        import urllib.request
        from http.server import ThreadingHTTPServer

        def stopping():
            raise vendor_runtime.DriverStopping("Driver is stopping")

        server = ThreadingHTTPServer(("127.0.0.1", 0), vendor_runtime.make_handler(stopping, "server", "driver"))
        threading.Thread(target=server.serve_forever, daemon=True).start()
        self.addCleanup(server.server_close)
        self.addCleanup(server.shutdown)
        body = json.dumps({"jsonrpc": "2.0", "id": 1, "method": "tools/list"}).encode()
        request = urllib.request.Request(f"http://127.0.0.1:{server.server_port}/mcp", body,
                                         {"Content-Type": "application/json"})
        stderr = io.StringIO()
        with contextlib.redirect_stderr(stderr), contextlib.redirect_stdout(io.StringIO()):
            reply = json.loads(urllib.request.urlopen(request, timeout=5).read())
        self.assertEqual({"code": -32000, "message": "Driver is stopping"}, reply["error"])
        self.assertNotIn("Traceback", stderr.getvalue())

    def test_shutdown_joins_threads_after_both_contexts(self):
        events = Mock()
        ros = object.__new__(vendor_runtime.DualDomainROS2)
        ros.rclpy, ros.ctx_robot, ros.ctx_core = events, sentinel.robot, sentinel.core
        ros.executor_robot, ros.executor_core = events.robot, events.core
        ros._threads = [events.first, events.second]
        ros.shutdown()
        self.assertEqual(events.mock_calls, [
            call.robot.shutdown(), call.core.shutdown(),
            call.ok(context=sentinel.robot), call.shutdown(context=sentinel.robot),
            call.ok(context=sentinel.core), call.shutdown(context=sentinel.core),
            call.first.join(timeout=1), call.second.join(timeout=1),
        ])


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

    def _post(self, result, *, bundle=None, fail=False):
        from common.vendor_runtime import make_handler

        class Bundle:
            released = []

            def dispatch(self, name, arguments):
                return dict(result)

            def action_response_sent(self, action_id):
                self.released.append(action_id)

        if bundle is None:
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
        if fail:
            send = handler.send_json

            def fail_result(status, payload):
                if "result" in payload:
                    raise BrokenPipeError("simulated write failure")
                send(status, payload)

            handler.send_json = fail_result
            with patch("traceback.print_exc"):
                handler.do_POST()
            return bundle, None, None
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

    def test_failed_write_notifies_opted_in_plugins_and_preserves_legacy_hooks(self):
        from common.snapshot_archive import AdmittedAction

        result = {"action_id": AdmittedAction("aid")}
        calls = []
        aware = SimpleNamespace(response_sent=lambda key: calls.append(("sent", key)),
                                response_failed=lambda key: calls.append(("failed", key)))
        legacy = SimpleNamespace(response_sent=lambda key: calls.append(("legacy", key)))
        bundle = DriverBundle([aware, legacy])
        bundle.dispatch = lambda name, args: result
        self._post(result, bundle=bundle, fail=True)
        self.assertEqual(calls, [("failed", "aid"), ("legacy", "aid")])
        calls.clear()
        self._post(result, bundle=bundle)
        self.assertEqual(calls, [("sent", "aid"), ("legacy", "aid")])
        old_bundle, _, _ = self._post(result, fail=True)
        self.assertEqual(old_bundle.released, ["aid"])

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


class BrowserOriginBlockingTests(unittest.TestCase):
    """Contract tests for `vendor_runtime.make_handler(..., block_browser=...)`."""

    def _start_server(self, *, block_browser: bool, upload_max_bytes: int | None = None):
        from http.server import ThreadingHTTPServer

        class _StubBundle:
            def get_all_tools(self):
                return []

            def dispatch(self, name, args):
                return {"ok": True}

        bundle = _StubBundle()
        handler_cls = vendor_runtime.make_handler(
            lambda: bundle,
            "test-server",
            "test-driver",
            upload_max_bytes=upload_max_bytes,
            block_browser=block_browser,
        )
        server = ThreadingHTTPServer(("127.0.0.1", 0), handler_cls)
        thread = threading.Thread(target=server.serve_forever, daemon=True)
        thread.start()
        self.addCleanup(server.server_close)
        self.addCleanup(server.shutdown)
        return server.server_port

    def _request(self, port: int, method: str, path: str, *, body: bytes = b"", headers: dict | None = None):
        import http.client

        conn = http.client.HTTPConnection("127.0.0.1", port, timeout=5)
        try:
            conn.request(method, path, body=body, headers=headers or {})
            resp = conn.getresponse()
            raw = resp.read()
            hdrs = {k.lower(): v for k, v in resp.getheaders()}
            return resp.status, hdrs, raw
        finally:
            conn.close()

    def test_block_browser_rejects_origin_and_options_without_cors(self):
        port = self._start_server(block_browser=True, upload_max_bytes=1024)
        rpc_body = json.dumps({"jsonrpc": "2.0", "id": 1, "method": "tools/list"}).encode()

        # Non-browser loopback calls succeed and emit no wildcard CORS headers
        st, hdrs, _ = self._request(port, "GET", "/health")
        self.assertEqual(st, 200)
        self.assertNotIn("access-control-allow-origin", hdrs)

        st, hdrs, _ = self._request(
            port, "POST", "/mcp", body=rpc_body, headers={"Content-Type": "application/json"},
        )
        self.assertEqual(st, 200)
        self.assertNotIn("access-control-allow-origin", hdrs)

        # Any browser Origin header is rejected with 403 on GET, /mcp, and /file/upload
        for method, path, body in (
            ("GET", "/health", b""),
            ("POST", "/mcp", rpc_body),
            ("POST", "/file/upload", b"x"),
        ):
            st, hdrs, _ = self._request(
                port,
                method,
                path,
                body=body,
                headers={"Origin": "https://evil.example", "Content-Type": "application/json"},
            )
            self.assertEqual(st, 403, f"{method} {path} with Origin must be 403")
            self.assertNotIn("access-control-allow-origin", hdrs)

        # Preflight OPTIONS is refused with 405 and no CORS headers
        st, hdrs, _ = self._request(
            port, "OPTIONS", "/mcp", headers={"Origin": "https://evil.example"},
        )
        self.assertEqual(st, 405)
        self.assertNotIn("access-control-allow-origin", hdrs)

    def test_default_block_browser_false_preserves_wildcard_cors(self):
        port = self._start_server(block_browser=False)

        st, hdrs, _ = self._request(port, "OPTIONS", "/mcp", headers={"Origin": "https://ui.example"})
        self.assertEqual(st, 204)
        self.assertEqual(hdrs.get("access-control-allow-origin"), "*")

        st, hdrs, _ = self._request(port, "GET", "/health", headers={"Origin": "https://ui.example"})
        self.assertEqual(st, 200)
        self.assertEqual(hdrs.get("access-control-allow-origin"), "*")


if __name__ == "__main__":
    unittest.main()
