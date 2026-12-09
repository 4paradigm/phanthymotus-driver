"""Offline regression tests. All Webhook and ACP calls are mocked."""
import base64
from contextlib import ExitStack, nullcontext
import importlib.util
from http.client import HTTPConnection
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
import json
from pathlib import Path
import sys
import tempfile
import threading
import time
from types import SimpleNamespace
import unittest
from unittest.mock import Mock, patch
from urllib.error import HTTPError
from urllib.request import Request, urlopen

ROOT = Path(__file__).resolve().parents[1]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))
DRIVER = ROOT / "phanthy" / "office"


def load_module(name, filename):
    spec = importlib.util.spec_from_file_location(name, DRIVER / filename)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


callback = sys.modules.setdefault("fanshi_callback", load_module("fanshi_callback", "fanshi_callback.py"))
sys.modules.setdefault("fanshi_http", load_module("fanshi_http", "fanshi_http.py"))
card = load_module("office_fanshi_under_test", "fanshi_message_send.py")
sensor = load_module("office_fanshi_sensor_under_test", "fanshi_message_receive.py")
GOOD = (200, b'{"errcode":0,"errmsg":"ok","data":{"fail":{}}}')
BAD_GROUP = (200, b'{"errcode":0,"data":{"fail":{"123456":40000}}}')
PNG = base64.b64decode(
    "iVBORw0KGgoAAAANSUhEUgAAAAEAAAABCAQAAAC1HAwCAAAAC0lEQVR42mP8/x8AAwMCAO+jQioAAAAASUVORK5CYII=")


class SplitSendTests(unittest.TestCase):
    def setUp(self):
        self.tmp = tempfile.TemporaryDirectory()
        self.addCleanup(self.tmp.cleanup)
        self.photo = Path(self.tmp.name) / "photo.png"
        self.photo.write_bytes(PNG)
        self.plugin = card.FanshiMessageSendPlugin({})
        self.plugin._image_roots = (Path(self.tmp.name),)
        self.config = {"webhook_url": "https://example.invalid/hook?token=TEST_ONLY",
                       "group_id": "123456"}
        self._patches = ExitStack()
        self.addCleanup(self._patches.close)
        self.post = self._patches.enter_context(patch.object(card, "_post_json", return_value=GOOD))
        self.complete = self._patches.enter_context(patch.object(card, "_complete"))
        self.printed = self._patches.enter_context(patch.object(card, "print", create=True))
        self.plugin.dispatch("config", self.config)
        self.plugin.dispatch("start", {})

    def send(self, **args):
        reply = self.plugin.dispatch("send", {"text": "test notice", **args})
        if reply["status"] == "queued":
            self.plugin.response_sent(reply["action_id"])
        return reply

    def finish(self, queued):
        self.assertEqual(queued["status"], "queued", queued)
        self.plugin._worker_thread.join(3)
        self.assertFalse(self.plugin._worker_thread.is_alive())
        return self.plugin.dispatch("result", {"action_id": queued["action_id"]})

    def pair(self, **args):
        return self.send(image_path=str(self.photo), **args)

    def types(self):
        return [[item["type"] for item in call.args[1]["message"]["body"]]
                for call in self.post.call_args_list]

    def test_text_only_keeps_one_request(self):
        result = self.finish(self.send())
        self.assertEqual(self.types(), [["TEXT"]])
        self.assertEqual(result["status"], "accepted")
        self.assertEqual(result["request_count"], 1)

    def test_image_only_keeps_one_request_and_original_bytes(self):
        result = self.finish(self.pair(text=""))
        self.assertEqual(result["status"], "accepted")
        self.assertEqual(self.types(), [["IMAGE"]])
        image = self.post.call_args.args[1]["message"]["body"][0]["content"]
        self.assertEqual(base64.b64decode(image), PNG)

    def test_pair_uses_two_requests_one_action_and_one_callback(self):
        queued = self.pair(group_id=999, webhook_url="https://other.invalid")
        result = self.finish(queued)
        self.assertEqual(self.types(), [["TEXT"], ["IMAGE"]])
        self.assertEqual(result["status"], "accepted")
        self.assertEqual(result["accepted_parts"], 2)
        self.assertEqual(result["total_parts"], 2)
        self.assertEqual(result["action_id"], queued["action_id"])
        for call in self.post.call_args_list:
            self.assertEqual(call.args[0], self.config["webhook_url"])
            self.assertEqual(call.args[1]["message"]["header"]["toid"], [123456])
        self.complete.assert_called_once_with(queued["action_id"], result)

    def test_pair_mentions_member_only_once_with_text(self):
        self.finish(self.pair(at_userid="manager"))
        self.assertEqual(self.types(), [["TEXT", "AT"], ["IMAGE"]])
        at = self.post.call_args_list[0].args[1]["message"]["body"][-1]
        self.assertEqual(at, {"type": "AT", "atuserids": ["manager"], "atall": False})

    def test_image_only_can_keep_its_mention(self):
        self.finish(self.pair(text="", at_userid="manager"))
        self.assertEqual(self.types(), [["IMAGE", "AT"]])

    def test_invalid_image_prevents_even_text_submission(self):
        self.photo.write_bytes(b"not an image")
        self.assertEqual(self.pair()["status"], "failed")
        self.post.assert_not_called()

    def test_oversized_image_is_rejected_before_text(self):
        self.photo.write_bytes(b"\x89PNG\r\n\x1a\n" + b"0" * 750000)
        self.assertEqual(self.pair()["status"], "failed")
        self.post.assert_not_called()

    def test_first_failure_stops_image_and_retains_group_code(self):
        self.post.return_value = BAD_GROUP
        result = self.finish(self.pair())
        self.assertEqual(result["status"], "failed")
        self.assertEqual(self.post.call_count, 1)
        self.assertEqual(result["parts"][0]["failed_groups"], {"123456": 40000})
        self.assertEqual(result["parts"][1]["status"], "not_sent")
        self.assertFalse(result["parts"][1]["attempted"])

    def test_first_unknown_stops_image_without_retry(self):
        self.post.side_effect = TimeoutError("TEST_ONLY")
        result = self.finish(self.pair())
        self.assertEqual(result["status"], "unknown")
        self.assertEqual(self.post.call_count, 1)
        self.assertEqual(result["parts"][1]["status"], "not_sent")
        self.assertNotIn("TEST_ONLY", json.dumps(result))

    def test_second_failure_reports_partial_without_retry(self):
        self.post.side_effect = [GOOD, BAD_GROUP]
        result = self.finish(self.pair())
        self.assertEqual(result["status"], "partial")
        self.assertFalse(result["ok"])
        self.assertEqual(result["accepted_parts"], 1)
        self.assertEqual([p["status"] for p in result["parts"]], ["accepted", "failed"])
        self.assertEqual(result["parts"][1]["failed_groups"], {"123456": 40000})
        self.assertEqual(self.post.call_count, 2)

    def test_second_unknown_preserves_text_success_without_retry(self):
        self.post.side_effect = [GOOD, TimeoutError("TEST_ONLY")]
        result = self.finish(self.pair())
        self.assertEqual(result["status"], "unknown")
        self.assertEqual(result["parts"][0]["status"], "accepted")
        self.assertEqual(result["parts"][1]["status"], "unknown")
        self.assertEqual(result["accepted_parts"], 1)
        self.assertEqual(self.post.call_count, 2)
        self.assertNotIn("TEST_ONLY", json.dumps(result))

    def test_stop_between_parts_prevents_image(self):
        def stop_after_text(*args):
            self.plugin.stop()
            return GOOD
        self.post.side_effect = stop_after_text
        result = self.finish(self.pair())
        self.assertEqual(result["status"], "partial")
        self.assertEqual(result["parts"][1]["status"], "cancelled")
        self.assertFalse(result["parts"][1]["attempted"])
        self.assertEqual(self.post.call_count, 1)

    def test_config_change_between_parts_prevents_new_target_submission(self):
        def change_target(*args):
            self.plugin.dispatch("config", {**self.config, "group_id": "789"})
            self.plugin.dispatch("start", {})
            return GOOD
        self.post.side_effect = change_target
        result = self.finish(self.pair())
        self.assertEqual(result["status"], "partial")
        self.assertEqual(self.post.call_count, 1)
        self.assertFalse(result["parts"][1]["attempted"])

    def test_only_queued_reply_releases_fast_acp_completion(self):
        from common.vendor_runtime import DriverBundle, marked_strings
        bundle = DriverBundle([self.plugin])
        for platform_reply, status in ((GOOD, "accepted"), (BAD_GROUP, "failed")):
            with self.subTest(status=status):
                finished = threading.Event()
                self.post.return_value = platform_reply
                # The worker logs after saving the terminal result, just before ACP.
                self.printed.side_effect = lambda *args, **kwargs: finished.set()
                queued = bundle.dispatch(self.plugin.PREFIX, {"action": "send", "text": "test"})
                self.assertTrue(finished.wait(2))
                result = bundle.dispatch(self.plugin.PREFIX, {"action": "result", "action_id": queued["action_id"]})
                self.assertEqual(result["status"], status)
                self.assertEqual(marked_strings(result), [])
                self.complete.assert_not_called()
                marked, = marked_strings(queued)
                bundle.action_response_sent(marked)
                self.assertEqual(self.finish(queued)["status"], status)
                self.complete.assert_called_once_with(str(marked), result)
                self.complete.reset_mock()

    def test_worker_start_failure_does_not_consume_rate_slots(self):
        with patch.object(card.threading.Thread, "start", side_effect=RuntimeError):
            self.assertEqual(self.pair()["status"], "failed")
        self.assertEqual(len(self.plugin._recent), 0)
        self.assertEqual(self.finish(self.send())["status"], "accepted")

    def test_stop_before_worker_prevents_submission(self):
        with patch.object(card.threading.Thread, "start"):
            queued = self.send()
        generation = self.plugin._generation
        self.plugin.stop()
        self.plugin._worker(queued["action_id"], self.plugin._settings, generation, {})
        self.post.assert_not_called()
        result = self.plugin.dispatch("result", {"action_id": queued["action_id"]})
        self.assertEqual(result["status"], "cancelled")

    def test_busy_is_held_until_both_parts_finish(self):
        entered, release = threading.Event(), threading.Event()
        def wait_for_image(url, payload):
            if payload["message"]["body"][0]["type"] == "IMAGE":
                entered.set()
                if not release.wait(3):
                    raise TimeoutError()
            return GOOD
        self.post.side_effect = wait_for_image
        queued = self.pair()
        try:
            self.assertTrue(entered.wait(2))
            progress = self.plugin.dispatch("result", {"action_id": queued["action_id"]})
            self.assertEqual(progress["status"], "sending")
            self.assertEqual(progress["parts"][0]["status"], "accepted")
            self.assertEqual(self.send()["status"], "failed")
        finally:
            release.set()
        self.assertEqual(self.finish(queued)["status"], "accepted")
        self.assertEqual(self.post.call_count, 2)

    def test_pair_reserves_two_rate_slots(self):
        self.plugin._recent.extend([time.monotonic()] * 28)
        self.assertEqual(self.finish(self.pair())["status"], "accepted")
        self.assertEqual(len(self.plugin._recent), 30)
        self.assertEqual(self.send()["status"], "failed")
        self.assertEqual(self.post.call_count, 2)

    def test_pair_rejected_at_29_without_partial_send(self):
        self.plugin._recent.extend([time.monotonic()] * 29)
        self.assertEqual(self.pair()["status"], "failed")
        self.post.assert_not_called()
        self.assertEqual(self.finish(self.send())["status"], "accepted")

    def test_expired_rate_slots_are_released(self):
        self.plugin._recent.extend([time.monotonic() - 61] * 30)
        self.assertEqual(self.finish(self.pair())["status"], "accepted")
        self.assertEqual(len(self.plugin._recent), 2)

    def test_callback_failure_preserves_queryable_result(self):
        self.complete.side_effect = ValueError("TEST_ONLY")
        result = self.finish(self.pair())
        self.assertEqual(result["status"], "accepted")
        self.assertEqual(self.post.call_count, 2)
        self.assertNotIn("TEST_ONLY", str(self.printed.call_args_list))

    def test_results_are_deep_copied_and_contain_no_request_payload(self):
        queued = self.pair()
        result = self.finish(queued)
        result["parts"][0]["status"] = "changed by caller"
        stored = self.plugin.dispatch("result", {"action_id": queued["action_id"]})
        self.assertEqual(stored["parts"][0]["status"], "accepted")
        encoded = json.dumps(stored)
        self.assertNotIn("TEST_ONLY", encoded)
        self.assertNotIn(base64.b64encode(PNG).decode(), encoded)
        self.assertNotIn("test notice", encoded)

    def test_interpret_zero_does_not_hide_target_failure(self):
        result = card._interpret(*BAD_GROUP)
        self.assertEqual(result["status"], "failed")
        self.assertEqual(result["platform_code"], 0)
        self.assertEqual(result["failed_groups"], {"123456": 40000})
        self.assertTrue(result["has_group_failures"])

    def test_interpret_does_not_echo_arbitrary_failure_text(self):
        result = card._interpret(200, json.dumps({"errcode": 0, "data": {"fail": {
            "123456": "https://example.invalid/?token=TEST_ONLY",
            "https://example.invalid/?token=TEST_ONLY": 1}}}).encode())
        self.assertNotIn("TEST_ONLY", json.dumps(result))
        self.assertEqual(result["failed_groups"], {"123456": "detail_unavailable"})

    def test_response_variants_and_unknown_cases(self):
        for raw, expected in [
            (b'{"errorcode":0}', "accepted"),
            (b'{"errcode":0,"errorcode":-1}', "unknown"),
            (b'{"errcode":false}', "unknown"),
            (b'{"errcode":-1}', "failed"),
            (b'<html/>', "unknown"),
        ]:
            with self.subTest(raw=raw):
                self.assertEqual(card._interpret(200, raw)["status"], expected)

    def test_schema_keeps_tool_name_and_calling_parameters(self):
        tool = self.plugin.get_tool()
        self.assertEqual(tool["name"], "fanshi_message_send")
        self.assertEqual(tool["inputSchema"]["properties"]["action"]["enum"],
                         ["send", "result", "config", "start", "stop", "info"])
        self.assertEqual(tool["inputSchema"]["properties"]["image_path"]["uploadTo"], "mcp")
        self.assertEqual(tool["inputSchema"]["x-completion"]["actions"], ["send"])
        self.assertEqual(tool["inputSchema"]["x-action-params"]["config"]["params"],
                         ["webhook_url", "group_id"])

    def test_yaml_configuration_still_requires_explicit_start(self):
        plugin = card.FanshiMessageSendPlugin(self.config)
        plugin.start()
        self.assertFalse(plugin.dispatch("send", {"text": "test"})["ok"])
        self.assertTrue(plugin.dispatch("info", {})["configured"])
        self.assertEqual(plugin.dispatch("start", {})["state"], "ready")
        self.post.assert_not_called()

    def test_bad_configuration_blocks_send_and_never_echoes_webhook(self):
        bad_values = [
            {"group_id": ""}, {"group_id": "0"}, {"group_id": True},
            {"group_id": "123|456"}, {"group_id": "nickname"},
            {"webhook_url": "http://example.invalid"},
            {"webhook_url": "https://[bad"},
            {"webhook_url": "https://example.invalid:bad/hook"},
            {"webhook_url": "https://example.invalid:0/hook"},
            {"webhook_url": "https://name:secret@example.invalid/hook"},
            {"webhook_url": "https://example.invalid/a b"},
        ]
        for bad in bad_values:
            with self.subTest(bad=bad):
                self.plugin.dispatch("config", self.config)
                self.plugin.dispatch("start", {})
                reply = self.plugin.dispatch("config", {**self.config, **bad})
                self.assertFalse(reply["ok"])
                self.assertNotIn("TEST_ONLY", json.dumps(reply))
                self.assertFalse(self.send()["ok"])
        self.post.assert_not_called()

    def test_image_path_cannot_escape_allowed_root(self):
        with tempfile.TemporaryDirectory() as other:
            outside = Path(other) / "outside.png"
            outside.write_bytes(PNG)
            link = Path(self.tmp.name) / "link.png"
            link.symlink_to(outside)
            for value in (str(outside), str(link), "relative.png"):
                with self.subTest(value=value):
                    self.assertFalse(self.send(image_path=value)["ok"])
        self.post.assert_not_called()

    def test_invalid_payload_does_not_submit(self):
        for args in ({"text": " "}, {"text": False}, {"image_path": 0},
                     {"at_userid": []}, {"text": None}):
            with self.subTest(args=args):
                self.assertFalse(self.send(**args)["ok"])
        self.post.assert_not_called()

    def test_restart_retains_config_but_does_not_send(self):
        self.plugin.dispatch("stop", {})
        self.assertFalse(self.send()["ok"])
        self.plugin.dispatch("start", {})
        self.post.assert_not_called()
        self.assertEqual(self.finish(self.send())["status"], "accepted")


def load_office():
    """Load the real Office entry point without affecting other device imports."""
    frontdesk = load_module("office_test_frontdesk", "frontdesk.py")
    with patch.dict(sys.modules, {"frontdesk": frontdesk, "fanshi_message_send": card,
                                  "fanshi_message_receive": sensor}):
        device = load_module("office_test_device", "device.py")
        with patch.dict(sys.modules, {"device": device}):
            main = load_module("office_test_main", "main.py")
    return main, device, frontdesk


class OfficeIntegrationTests(unittest.TestCase):
    def test_real_office_mcp_routes_three_cards_and_uploads_to_sender(self):
        from common import file_intake
        main, device, frontdesk = load_office()
        bundle = main.DriverBundle(device.build_plugins({}))
        sender = next(p for p in bundle.plugins if isinstance(p, card.FanshiMessageSendPlugin))
        with tempfile.TemporaryDirectory() as directory, ExitStack() as stack:
            stack.enter_context(patch.dict(sys.modules, {"fanshi_message_send": card}))
            stack.enter_context(patch.object(file_intake, "DEFAULT_BASE_DIR", directory))
            stack.enter_context(patch.object(file_intake, "access_token", return_value="local-test"))
            sender._image_roots = (Path(directory),)
            post = stack.enter_context(patch.object(card, "_post_json", return_value=GOOD))
            complete = stack.enter_context(patch.object(card, "_complete"))
            desk = stack.enter_context(patch.object(frontdesk.FrontDesk, "job",
                                                    side_effect=AssertionError("unexpected SSH")))
            httpd = ThreadingHTTPServer(("127.0.0.1", 0), main.make_office_handler(lambda: bundle))
            thread = threading.Thread(target=httpd.serve_forever, daemon=True)
            thread.start()
            base = f"http://127.0.0.1:{httpd.server_port}"

            def request(path, raw, ctype="application/json", token="local-test"):
                req = Request(base + path, data=raw, headers={
                    "Content-Type": ctype, "X-Access-Token": token}, method="POST")
                try:
                    response = urlopen(req, timeout=3)
                except HTTPError as error:
                    response = error
                with response:
                    return response.status, json.loads(response.read())

            def rpc(method, params=None):
                status, response = request("/mcp", json.dumps({
                    "jsonrpc": "2.0", "id": 1, "method": method, "params": params or {}}).encode())
                self.assertEqual(status, 200)
                self.assertNotIn("error", response)
                return response["result"]

            def call(action, **args):
                result = rpc("tools/call", {"name": "fanshi_message_send",
                                            "arguments": {"action": action, **args}})
                return json.loads(result["content"][0]["text"])

            try:
                tools = rpc("tools/list")["tools"]
                self.assertEqual({t["name"] for t in tools}, {"visitor_badge", "fanshi_message_send", "fanshi_message_receive"})
                self.assertFalse(call("start")["ok"])
                config = {"webhook_url": "https://example.invalid/hook?token=TEST_ONLY", "group_id": "123456"}
                self.assertTrue(call("config", **config)["ok"])
                self.assertEqual(call("start")["state"], "ready")
                post.assert_not_called()
                boundary = "----office-test"
                body = (f'--{boundary}\r\nContent-Disposition: form-data; name="file"; '
                        'filename="photo.png"\r\nContent-Type: image/png\r\n\r\n').encode()
                body += PNG + f"\r\n--{boundary}--\r\n".encode()
                ctype = f"multipart/form-data; boundary={boundary}"
                status, rejected = request("/file/upload", body, ctype, token="wrong")
                self.assertEqual(status, 401)
                self.assertFalse(rejected["ok"])
                status, uploaded = request("/file/upload", body, ctype)
                self.assertEqual(status, 200)
                self.assertEqual(Path(uploaded["path"]).read_bytes(), PNG)
                queued = call("send", text="hello", image_path=uploaded["path"])
                self.assertEqual(queued["status"], "queued")
                sender._worker_thread.join(3)
                self.assertFalse(sender._worker_thread.is_alive())
                result = call("result", action_id=queued["action_id"])
                self.assertEqual(result["status"], "accepted")
                self.assertEqual(post.call_count, 2)
                complete.assert_called_once()
                self.assertEqual(call("stop")["state"], "idle")
                self.assertFalse(call("send", text="after stop")["ok"])
                self.assertEqual(request("/missing", b"{}")[0], 404)
                desk.assert_not_called()
            finally:
                httpd.shutdown()
                httpd.server_close()
                thread.join(3)

    def test_webhook_redirect_is_not_followed(self):
        reached = []

        class Handler(BaseHTTPRequestHandler):
            def do_POST(self):
                reached.append(self.path)
                self.rfile.read(int(self.headers["Content-Length"]))
                self.send_response(307)
                self.send_header("Location", "/other")
                self.send_header("Content-Length", "0")
                self.end_headers()

            def log_message(self, *_):
                pass

        httpd = ThreadingHTTPServer(("127.0.0.1", 0), Handler)
        thread = threading.Thread(target=httpd.serve_forever, daemon=True)
        thread.start()
        try:
            status, _ = card._post_json(f"http://127.0.0.1:{httpd.server_port}/hook", {})
            self.assertEqual(status, 307)
            self.assertEqual(reached, ["/hook"])
        finally:
            httpd.shutdown()
            httpd.server_close()
            thread.join(3)


class OfficeMCPTestCase(unittest.TestCase):
    TOOL = "fanshi_message_send"

    def setUp(self, node=None):
        # do_POST imports this module by name after load_office returns.
        module_name = "fanshi_message_send"
        if module_name in sys.modules:
            self.addCleanup(sys.modules.__setitem__, module_name, sys.modules[module_name])
        else:
            self.addCleanup(sys.modules.pop, module_name)
        sys.modules[module_name] = card
        main, device, _ = load_office()
        bundle = main.DriverBundle(device.build_plugins({"ros_namespace": "test_robot"}, node))
        self.bundle = bundle
        self.plugin = next(p for p in bundle.plugins if p.PREFIX == "fanshi_message_send")
        self.server = ThreadingHTTPServer(("127.0.0.1", 0), main.make_office_handler(lambda: bundle))
        thread = threading.Thread(target=self.server.serve_forever, kwargs={"poll_interval": 0.02}, daemon=True)
        thread.start()
        self.addCleanup(thread.join, 2)
        self.addCleanup(self.server.server_close)
        self.addCleanup(self.server.shutdown)

    def off_host(self):
        # Keep the socket local and give the real HTTP handler an off-host peer.
        accept = self.server.get_request

        def get_request():
            sock, (_, port) = accept()
            return sock, ("192.0.2.1", port)

        return patch.object(self.server, "get_request", get_request)

    def http(self, method, path, body=None, mime="application/octet-stream", headers=None):
        conn = HTTPConnection("127.0.0.1", self.server.server_port, timeout=3)
        try:
            conn.request(method, path, body, {"Content-Type": mime, **(headers or {})})
            response = conn.getresponse()
            return response.status, response.read()
        finally:
            conn.close()

    def call(self, action, headers=None, *, tool=None, **args):
        rpc = {"jsonrpc": "2.0", "id": 1, "method": "tools/call",
               "params": {"name": tool or self.TOOL, "arguments": {"action": action, **args}}}
        status, raw = self.http("POST", "/mcp", json.dumps(rpc).encode(), "application/json", headers)
        self.assertEqual(status, 200)
        return json.loads(json.loads(raw)["result"]["content"][0]["text"])


class VisitorAccessTests(OfficeMCPTestCase):
    def test_denied_calls_never_reach_the_bundle(self):
        from common import file_intake

        cases = (
            (self.off_host(), "", {"X-Access-Token": "unused"}),
            (self.off_host(), "test-token", {}),
            (self.off_host(), "test-token", {"X-Access-Token": "wrong"}),
            (nullcontext(), "test-token", {"Origin": ""}),
            (nullcontext(), "test-token", {"Origin": "https://example.invalid"}),
        )
        with patch.object(self.bundle, "dispatch", return_value={"ok": True}) as dispatch:
            for peer, expected, headers in cases:
                with peer, patch.object(file_intake, "access_token", return_value=expected):
                    for action in ("config", "list", "detect", "print"):
                        with self.subTest(action=action, headers=headers, configured=bool(expected)):
                            reply = self.call(action, tool="visitor_badge", headers=headers)
                            self.assertFalse(reply["ok"])
                            self.assertIn("X-Access-Token", reply["message"])
            dispatch.assert_not_called()

    def test_local_and_authenticated_remote_calls_reach_visitor_card(self):
        from common import file_intake

        for peer, headers in ((nullcontext(), {}), (self.off_host(), {"X-Access-Token": "test-token"})):
            with self.subTest(headers=headers), peer, patch.object(file_intake, "access_token", return_value="test-token"):
                self.assertEqual(self.call("info", tool="visitor_badge", headers=headers)["state"], "unconfigured")


class SendOnlyAccessTests(OfficeMCPTestCase):
    config = {"webhook_url": "https://example.invalid/hook", "group_id": "815"}

    def test_off_host_cannot_configure_or_operate_without_a_matching_token(self):
        from common import file_intake

        with patch.object(file_intake, "access_token", return_value="") as expected, \
                patch.object(card, "_post_json", return_value=GOOD) as post, patch.object(card, "_complete"):
            with self.off_host():
                self.assertFalse(self.call("config", **self.config)["ok"])
            self.assertFalse(self.call("info")["configured"])
            self.assertTrue(self.call("config", **self.config)["ok"])
            self.assertTrue(self.call("start")["ok"])
            actions = (("config", {**self.config, "group_id": "816"}), ("start", {}),
                       ("send", {"text": "test notice"}), ("stop", {}))
            with self.off_host():
                for configured, supplied in (("", None), ("", "test-token"),
                                             ("test-token", None), ("test-token", "wrong")):
                    expected.return_value = configured
                    headers = {} if supplied is None else {"X-Access-Token": supplied}
                    for action, args in actions:
                        with self.subTest(configured=configured, supplied=supplied, action=action):
                            reply = self.call(action, headers=headers, **args)
                            self.assertFalse(reply["ok"])
                            self.assertIn("X-Access-Token", reply["message"])
            self.assertEqual(self.call("info")["state"], "ready")
            post.assert_not_called()

    def test_loopback_agent_core_and_authenticated_remote_can_send(self):
        from common import file_intake

        for peer, configured, headers in ((nullcontext(), "", {}),
                                          (self.off_host(), "test-token", {"X-Access-Token": "test-token"})):
            with self.subTest(configured=configured), peer, \
                    patch.object(file_intake, "access_token", return_value=configured), \
                    patch.object(card, "_post_json", return_value=GOOD) as post, patch.object(card, "_complete"):
                self.assertTrue(self.call("config", headers=headers, **self.config)["ok"])
                self.assertTrue(self.call("start", headers=headers)["ok"])
                queued = self.call("send", headers=headers, text="test notice")
                self.assertEqual(queued["status"], "queued")
                self.plugin._worker_thread.join(3)
                result = self.call("result", headers=headers, action_id=queued["action_id"])
                self.assertEqual(result["status"], "accepted")
                self.assertEqual(self.call("stop", headers=headers)["state"], "idle")
                post.assert_called_once()


class GroupReceiveTests(OfficeMCPTestCase):
    TOOL = "fanshi_message_receive"

    def setUp(self):
        self.node = Mock()
        with patch.dict(sys.modules, {"std_msgs.msg": SimpleNamespace(String=SimpleNamespace)}):
            super().setUp(self.node)
        self.receiver = next(p for p in self.bundle.plugins if p.PREFIX == self.TOOL)
        self.publish = self.node.create_publisher.return_value.publish
        # Callbacks announce new messages to Agent Core; keep that offline here.
        self.notified = []
        self.notify_lock = threading.Condition()

        def notify(event):
            with self.notify_lock:
                self.notified.append(event)
                self.notify_lock.notify_all()

        patcher = patch.object(sensor, "_notify_agent", side_effect=notify)
        self.notify = patcher.start()
        self.addCleanup(patcher.stop)
        self.config = self.settings(1)
        self.assertTrue(self.call("config", **self.config)["ok"])

    def wait_notified(self, count, timeout=3):
        with self.notify_lock:
            self.assertTrue(self.notify_lock.wait_for(lambda: len(self.notified) >= count, timeout),
                            f"expected {count} Agent Core events, got {len(self.notified)}")
        return list(self.notified)

    def drain_notifier(self):
        thread = self.receiver._notifier_thread
        deadline = time.monotonic() + 3
        while not self.receiver._notices.empty() and time.monotonic() < deadline:
            time.sleep(0.01)
        # The last dequeued item may still be in flight.
        time.sleep(0.05)
        return thread

    @staticmethod
    def settings(number):
        return {"robot_account": f"test_robot_{number}", "callback_key": f"{number:048x}",
                "encoding_aes_key": base64.urlsafe_b64encode(bytes([number]) * 16).decode().rstrip("="),
                "webhook_url": f"https://example.invalid/robot/{number}", "group_id": "815"}

    @staticmethod
    def path(config):
        return "/fanshi/callback/{robot_account}/{callback_key}".format(**config)

    @staticmethod
    def encrypted(config, event):
        from cryptography.hazmat.primitives import padding
        from cryptography.hazmat.primitives.ciphers import Cipher, algorithms, modes
        data = json.dumps(event, ensure_ascii=False).encode("utf-8")
        padder = padding.PKCS7(128).padder()
        plaintext = padder.update(data) + padder.finalize()
        key = base64.urlsafe_b64decode(config["encoding_aes_key"] + "==")
        encryptor = Cipher(algorithms.AES(key), modes.ECB()).encryptor()
        return base64.urlsafe_b64encode(encryptor.update(plaintext) + encryptor.finalize()).rstrip(b"=")

    @staticmethod
    def event(msg_id=1644272439386033323, group=815):
        return {"eventtype": "MESSAGE_RECEIVE", "groupid": group,
                "message": {"header": {"fromuserid": "tester", "toid": group, "totype": "GROUP",
                                       "messageid": msg_id},
                            "body": [{"type": "AT"}, {"type": "TEXT", "content": "收到吗？"}]}}

    def test_documented_cipher_vector(self):
        # Published interoperability example from the vendor's group robot guide.
        key = callback._decode64(b"96Y9Ja02DB9ndicAimsFiD")
        self.assertEqual(callback._decrypt(b"nQlMbovD63vlbPYE_ULyxg", key), b"HelloWorld")

    def test_echo_before_start_and_no_secret_in_responses_or_logs(self):
        path = self.path(self.config)
        with patch("builtins.print") as printed:
            self.assertEqual(self.http("GET", path + "?echostr=A%2B%2F%3D"), (200, b"A+/="))
            self.assertEqual(self.http("POST", path, b"echostr=A%2B%2F%3D",
                                       "application/x-www-form-urlencoded"), (200, b"A+/="))
            self.assertEqual(self.http("GET", self.path(self.settings(2)) + "?echostr=test")[0], 404)
            self.assertEqual(self.http("POST", path, self.encrypted(self.config, self.event()))[0], 503)
        diagnostics = str(printed.call_args_list) + str(self.call("info")) + str(self.call("receive"))
        for field in ("encoding_aes_key", "callback_key", "webhook_url"):
            self.assertNotIn(self.config[field], diagnostics)

    def test_sensor_declares_topic_and_runs_without_starting_sender(self):
        topic = "/test_robot/office/fanshi_message_receive"
        definition = self.receiver.get_tool()
        self.assertEqual(definition["type"], "sensor")
        self.assertEqual(definition["topic_out"], [{"topic": topic, "format": "data/json"}])
        self.node.create_publisher.assert_called_once_with(SimpleNamespace, topic, 10)
        self.assertFalse(self.call("info")["ros_publishing"])
        self.assertEqual(self.call("start")["state"], "running")
        self.assertTrue(self.call("info")["ros_publishing"])
        self.assertEqual(self.call("info", tool=card.FanshiMessageSendPlugin.PREFIX)["state"], "idle")
        self.assertFalse(self.call("receive", tool=card.FanshiMessageSendPlugin.PREFIX)["ok"])
        self.assertEqual(self.call("stop")["state"], "idle")
        self.assertFalse(self.call("info")["ros_publishing"])

    def test_sensor_settings_take_precedence_over_legacy_yaml_binding(self):
        _, device, _ = load_office()
        legacy = {"fanshi_message_send": self.config}
        for receive_config, expected in (({}, self.config), (self.settings(2), self.settings(2))):
            with self.subTest(account=expected["robot_account"]):
                config = {"plugins": {**legacy, "fanshi_message_receive": receive_config}}
                receiver = next(p for p in device.build_plugins(config) if p.PREFIX == self.TOOL)
                self.assertIsNotNone(receiver.callback_binding(self.path(expected)))
                self.assertEqual(receiver.dispatch("start", {})["state"], "running")

    def test_container_hostname_starting_with_digit_has_valid_ros_topic(self):
        receiver = sensor.FanshiMessageReceivePlugin({}, "3container")
        self.assertEqual(receiver.get_tool()["topic_out"][0]["topic"],
                         "/robot_3container/office/fanshi_message_receive")

    def test_five_bindings_own_their_webhook_and_inbox(self):
        with patch.object(card, "_post_json", return_value=GOOD) as post, patch.object(card, "_complete"):
            prev = None
            for n in range(1, 6):
                cfg = self.settings(n)
                with self.subTest(robot=n):
                    self.assertTrue(self.call("config", **cfg)["ok"])
                    self.assertTrue(self.call("start")["ok"])
                    self.assertTrue(self.call("config", tool=card.FanshiMessageSendPlugin.PREFIX, **cfg)["ok"])
                    self.assertTrue(self.call("start", tool=card.FanshiMessageSendPlugin.PREFIX)["ok"])
                    self.assertEqual(self.call("receive")["messages"], [])
                    raw = self.encrypted(cfg, self.event())
                    if prev:
                        self.assertEqual(self.http("POST", self.path(prev), raw)[0], 404)
                        self.assertEqual(self.http("POST", self.path(cfg), self.encrypted(prev, self.event()))[0], 400)
                    for _ in range(2):
                        self.assertEqual(self.http("POST", self.path(cfg), raw), (200, b""))
                    page = self.call("receive", robot_account="other")
                    self.assertEqual(page["robot_account"], cfg["robot_account"])
                    self.assertEqual(page["messages"], [{"message_id": "1644272439386033323", "group_id": "815",
                                      "from_userid": "tester", "text": "收到吗？", "text_truncated": False,
                                      "types": ["AT", "TEXT"]}])
                    self.assertEqual(self.call("receive", after_id=page["next_after_id"])["messages"], [])
                    queued = self.call("send", tool=card.FanshiMessageSendPlugin.PREFIX, text="reply", group_id=1)
                    self.plugin._worker_thread.join(2)
                    self.assertEqual(self.call("result", tool=card.FanshiMessageSendPlugin.PREFIX, action_id=queued["action_id"])["status"], "accepted")
                    self.assertEqual(post.call_args.args[0], cfg["webhook_url"])
                    self.assertEqual(post.call_args.args[1]["message"]["header"]["toid"], [815])
                    prev = cfg

    def test_wrong_group_bad_payload_and_oversized_headers(self):
        self.call("start")
        path = self.path(self.config)
        self.assertEqual(self.http("POST", path, self.encrypted(self.config, self.event(group=999)))[0], 200)
        conflict = self.event()
        conflict["message"]["header"]["toid"] = 999
        self.assertEqual(self.http("POST", path, self.encrypted(self.config, conflict))[0], 200)
        for raw in (b"!", self.encrypted(self.config, {"eventtype": "MESSAGE_RECEIVE", "groupid": 815})):
            self.assertEqual(self.http("POST", path, raw)[0], 400)
        self.assertEqual(self.http("POST", path, b"", headers={"Content-Length": "999999999"})[0], 413)
        self.assertEqual(self.call("receive")["messages"], [])

    def test_only_addressed_robot_accepts_a_callback_in_a_shared_group(self):
        configs = [self.settings(n) for n in range(1, 6)]
        robots = [sensor.FanshiMessageReceivePlugin(cfg, "test_robot") for cfg in configs]
        for plugin in robots:
            self.assertTrue(plugin.dispatch("start", {})["ok"])
        for index, cfg in enumerate(configs):
            raw = self.encrypted(cfg, self.event(msg_id=index + 100))
            for recipient, plugin in enumerate(robots):
                snapshot = plugin.callback_binding(self.path(cfg))
                if recipient != index:
                    self.assertIsNone(snapshot)
                    continue
                binding, generation = snapshot
                self.assertEqual(plugin.accept_callback(generation, callback.decode_event(raw, binding.aes_key)), 200)
        for index, plugin in enumerate(robots):
            messages = plugin.dispatch("receive", {})["messages"]
            self.assertEqual([m["message_id"] for m in messages], [str(index + 100)])

    def test_bounded_cursor_and_reconfigure_while_callback_in_flight(self):
        self.call("start")
        _, generation = self.receiver.callback_binding(self.path(self.config))
        self.assertEqual(self.receiver.accept_callback(generation, self.event(0)), 200)
        self.assertEqual(self.call("receive")["next_after_id"], "0")
        for n in range(1, sensor.INBOX_SIZE + 1):
            self.assertEqual(self.receiver.accept_callback(generation, self.event(n)), 200)
        self.assertEqual(self.call("receive")["status"], "cursor_expired")
        page = self.call("receive", after_id="", limit=2)
        self.assertEqual([item["message_id"] for item in page["messages"]], ["1", "2"])
        self.assertTrue(page["has_more"])
        self.assertEqual(self.call("receive", limit=1)["next_after_id"], "3")
        self.assertFalse(self.call("receive", limit=-1)["ok"])
        self.assertEqual(self.call("stop")["state"], "idle")
        self.assertTrue(self.call("config", **self.settings(2))["ok"])
        self.call("start")
        self.assertEqual(self.receiver.accept_callback(generation, self.event()), 503)
        self.assertEqual(self.call("receive")["messages"], [])

    def test_receive_auto_advances_without_an_explicit_after_id(self):
        self.call("start")
        path = self.path(self.config)
        for msg_id in (101, 102, 103):
            self.assertEqual(self.http("POST", path, self.encrypted(self.config, self.event(msg_id)))[0], 200)
        # No after_id: each call continues from where the previous one left off.
        first = self.call("receive", limit=2)
        self.assertEqual([m["message_id"] for m in first["messages"]], ["101", "102"])
        self.assertTrue(first["has_more"])
        second = self.call("receive")
        self.assertEqual([m["message_id"] for m in second["messages"]], ["103"])
        self.assertEqual(self.call("receive")["messages"], [])
        # An explicit after_id still overrides the stored cursor, e.g. to resync.
        self.assertEqual([m["message_id"] for m in self.call("receive", after_id="101", limit=1)["messages"]],
                         ["102"])
        self.assertEqual(self.call("receive")["messages"], [],
                         "an explicit after_id must not move the auto cursor backwards")
        # Reconfiguring clears the inbox, so the auto cursor must not outlive it.
        self.assertTrue(self.call("config", **self.settings(2))["ok"])
        self.call("start")
        raw = self.encrypted(self.settings(2), self.event(201))
        self.assertEqual(self.http("POST", self.path(self.settings(2)), raw)[0], 200)
        self.assertEqual([m["message_id"] for m in self.call("receive")["messages"]], ["201"])

    def test_remote_mcp_requires_auth_for_bound_card(self):
        from common import file_intake
        self.call("start")
        with patch.object(file_intake, "access_token", return_value="local-test-token"):
            for origin in ("https://example.invalid", ""):
                with self.subTest(origin=origin):
                    self.assertFalse(self.call("receive", headers={"Origin": origin})["ok"])
            with self.off_host():
                for action in ("receive", "info", "stop"):
                    self.assertFalse(self.call(action)["ok"])
                self.assertTrue(self.call("receive", headers={"X-Access-Token": "local-test-token"})["ok"])

    def test_incomplete_binding_fails_closed(self):
        self.call("start")
        for changes in ({"encoding_aes_key": ""}, {"callback_key": "too_short"}, {"robot_account": "../other"}):
            self.assertFalse(self.call("config", **{**self.config, **changes})["ok"])
            self.assertFalse(self.call("start")["ok"])
            self.assertEqual(self.http("GET", self.path(self.config) + "?echostr=x")[0], 404)

    def test_new_group_message_wakes_agent_once_in_arrival_order(self):
        self.call("start")
        path = self.path(self.config)
        first, second = self.event(msg_id=11), self.event(msg_id=12)
        second["message"]["body"] = [{"type": "AT"}, {"type": "TEXT", "content": " /拍一张现场照片 "}]
        for event in (first, first, second):
            self.assertEqual(self.http("POST", path, self.encrypted(self.config, event)), (200, b""))
        events = self.wait_notified(2)
        self.drain_notifier()
        self.assertEqual(len(self.notified), 2, "a repeated callback must not start a second turn")
        self.assertEqual([e["payload"]["message_id"] for e in events], ["11", "12"])
        self.assertEqual([json.loads(call.args[0].data) for call in self.publish.call_args_list],
                         [event["payload"] for event in events])
        event = events[1]
        # Agent Core sends sources containing "message" to the main agent.
        self.assertEqual(event["source"], "mcp:fanshi_message_receive")
        self.assertIn("message", event["source"])
        self.assertIn("/拍一张现场照片\n", event["text"])
        self.assertIn('at_userid="tester"', event["text"])
        self.assertEqual(event["payload"], {"type": "fanshi_group_message", "robot_account": "test_robot_1",
                                            "message_id": "12", "group_id": "815", "from_userid": "tester",
                                            "text": " /拍一张现场照片 ", "text_truncated": False,
                                            "types": ["AT", "TEXT"]})
        for field in ("encoding_aes_key", "callback_key", "webhook_url"):
            self.assertNotIn(self.config[field], json.dumps(events, ensure_ascii=False))
        # receive keeps working as a catch-up path for the same messages.
        self.assertEqual([m["message_id"] for m in self.call("receive")["messages"]], ["11", "12"])
        self.assertEqual(self.call("info")["agent_notify"], {"sent": 2, "failed": 0, "dropped": 0})

    def test_bare_mention_and_unrelated_events_do_not_wake_agent(self):
        self.call("start")
        path = self.path(self.config)
        bare = self.event(msg_id=21)
        bare["message"]["body"] = [{"type": "AT"}, {"type": "TEXT", "content": " "}]
        for event in (bare, self.event(msg_id=22, group=999)):
            self.assertEqual(self.http("POST", path, self.encrypted(self.config, event))[0], 200)
        self.drain_notifier()
        self.notify.assert_not_called()
        self.assertEqual([m["message_id"] for m in self.call("receive")["messages"]], ["21"])
        self.publish.assert_called_once()
        self.assertEqual(json.loads(self.publish.call_args.args[0].data)["message_id"], "21")

    def test_stop_before_delivery_drops_pending_announcement(self):
        self.call("start")
        _, generation = self.receiver.callback_binding(self.path(self.config))
        with patch.object(card.threading.Thread, "start"):
            self.assertEqual(self.receiver.accept_callback(generation, self.event(31)), 200)
        self.assertEqual(self.call("stop")["state"], "idle")
        self.receiver._notifier_thread = None
        self.call("start")
        self.assertEqual(self.receiver.accept_callback(self.receiver._generation, self.event(32)), 200)
        events = self.wait_notified(1)
        self.drain_notifier()
        self.assertEqual([e["payload"]["message_id"] for e in self.notified], ["32"])
        self.assertEqual(events[0]["payload"]["message_id"], "32")

    def test_core_failure_is_logged_and_message_stays_readable(self):
        self.call("start")
        self.notify.side_effect = OSError("connection refused")
        with patch("builtins.print") as printed:
            self.assertEqual(self.http("POST", self.path(self.config),
                                       self.encrypted(self.config, self.event(41)))[0], 200)
            deadline = time.monotonic() + 3
            while self.call("info")["agent_notify"]["failed"] < 1 and time.monotonic() < deadline:
                time.sleep(0.02)
        self.assertEqual(self.call("info")["agent_notify"], {"sent": 0, "failed": 1, "dropped": 0})
        self.assertIn("message_id=41 agent_notify_failed", str(printed.call_args_list))
        self.assertEqual([m["message_id"] for m in self.call("receive")["messages"]], ["41"])


class AgentCoreEventTests(unittest.TestCase):
    """_notify_agent against a real loopback HTTP server standing in for Core."""

    def serve(self, status=200):
        received = []

        class Core(BaseHTTPRequestHandler):
            def do_POST(self):
                body = self.rfile.read(int(self.headers["Content-Length"]))
                received.append((self.path, self.headers.get("Authorization"), json.loads(body)))
                self.send_response(status)
                self.send_header("Content-Length", "2")
                self.end_headers()
                self.wfile.write(b"{}")

            def log_message(self, *args):
                pass

        server = ThreadingHTTPServer(("127.0.0.1", 0), Core)
        thread = threading.Thread(target=server.serve_forever, kwargs={"poll_interval": 0.02}, daemon=True)
        thread.start()
        self.addCleanup(thread.join, 2)
        self.addCleanup(server.server_close)
        self.addCleanup(server.shutdown)
        return f"http://127.0.0.1:{server.server_port}", received

    def event(self):
        return sensor._message_event({
            "type": "fanshi_group_message", "robot_account": "test_robot_1",
            "message_id": "51", "group_id": "815", "from_userid": "tester", "text": "你好",
            "text_truncated": False, "types": ["AT", "TEXT"]})

    def test_posts_event_with_core_token(self):
        from common import file_intake
        url, received = self.serve()
        for token, expected in (("core-token", "Bearer core-token"), ("", None)):
            with self.subTest(token=token), patch.dict("os.environ", {"AGENT_CORE_URL": url}), \
                    patch.object(file_intake, "access_token", return_value=token):
                sensor._notify_agent(self.event())
                path, auth, body = received.pop()
                self.assertEqual((path, auth), ("/api/event", expected))
                self.assertEqual(body["source"], "mcp:fanshi_message_receive")
                self.assertEqual(body["payload"]["text"], "你好")

    def test_rejects_non_loopback_core_and_error_status(self):
        from common import file_intake
        with patch.dict("os.environ", {"AGENT_CORE_URL": "https://192.0.2.1:15678"}):
            with self.assertRaises(ValueError):
                sensor._notify_agent(self.event())
        url, _ = self.serve(status=401)
        with patch.dict("os.environ", {"AGENT_CORE_URL": url}), \
                patch.object(file_intake, "access_token", return_value=""):
            with self.assertRaises(ValueError):
                sensor._notify_agent(self.event())


class OfficeUploadTests(unittest.TestCase):
    def setUp(self):
        from common import file_intake
        self.intake = file_intake
        self.tmp = tempfile.TemporaryDirectory()
        self.addCleanup(self.tmp.cleanup)
        self.root = Path(self.tmp.name)
        self.stack = ExitStack()
        self.addCleanup(self.stack.close)
        self.stack.enter_context(patch.dict(sys.modules, {"fanshi_message_send": card}))
        self.stack.enter_context(patch.object(file_intake, "DEFAULT_BASE_DIR", self.tmp.name))
        # Exercise the default deployment without ACCESS_TOKEN too.
        self.stack.enter_context(patch.object(file_intake, "access_token", return_value=""))
        self.store = self.stack.enter_context(patch.object(
            file_intake, "store_stream", wraps=file_intake.store_stream))
        main, device, _ = load_office()
        bundle = main.DriverBundle(device.build_plugins({}))
        self.sender = next(p for p in bundle.plugins if isinstance(p, card.FanshiMessageSendPlugin))
        self.sender._image_roots = (self.root,)
        self.httpd = ThreadingHTTPServer(("127.0.0.1", 0), main.make_office_handler(lambda: bundle))
        self.thread = threading.Thread(target=self.httpd.serve_forever, daemon=True)
        self.thread.start()
        self.addCleanup(self.close_server)

    def close_server(self):
        self.httpd.shutdown()
        self.httpd.server_close()
        self.thread.join(3)

    def upload(self, filename, payload, mime="image/png"):
        boundary = "----office-size-test"
        body = (f'--{boundary}\r\nContent-Disposition: form-data; name="file"; '
                f'filename="{filename}"\r\nContent-Type: {mime}\r\n\r\n').encode()
        body += payload + f"\r\n--{boundary}--\r\n".encode()
        connection = HTTPConnection("127.0.0.1", self.httpd.server_port, timeout=3)
        try:
            connection.request("POST", "/file/upload", body=body, headers={
                "Content-Type": f"multipart/form-data; boundary={boundary}"})
            response = connection.getresponse()
            return response.status, json.loads(response.read())
        finally:
            connection.close()

    def test_oversized_declared_body_is_rejected_before_read_or_storage(self):
        # Send headers only. Waiting for any body byte would cause a timeout.
        connection = HTTPConnection("127.0.0.1", self.httpd.server_port, timeout=3)
        try:
            connection.putrequest("POST", "/file/upload")
            connection.putheader("Content-Type", "multipart/form-data; boundary=test")
            connection.putheader("Content-Length", str(64 * 1024 * 1024))
            connection.endheaders()
            response = connection.getresponse()
            self.assertEqual(response.status, 413)
            self.assertFalse(json.loads(response.read())["ok"])
        finally:
            connection.close()
        self.store.assert_not_called()
        self.assertEqual(list(self.root.iterdir()), [])

    def test_file_one_byte_over_limit_is_rejected_before_storage(self):
        payload = PNG + b"\0" * (card.MAX_IMAGE_BYTES + 1 - len(PNG))
        status, result = self.upload("large.png", payload)
        self.assertEqual(status, 413)
        self.assertFalse(result["ok"])
        self.store.assert_not_called()
        self.assertEqual(list(self.root.iterdir()), [])

    def test_non_image_or_mismatched_extension_is_rejected_before_storage(self):
        for name, raw, mime in [
            ("fake.png", b"not an image", "image/png"),
            ("fake.jpg", b"not an image", "image/jpeg"),
            ("script.txt", b"arbitrary file", "text/plain"),
            ("mismatch.jpg", PNG, "image/jpeg"),
            ("hidden.png.txt", PNG, "image/png"),
            ("empty.png", b"", "image/png"),
        ]:
            with self.subTest(name=name):
                status, result = self.upload(name, raw, mime)
                self.assertEqual(status, 415)
                self.assertFalse(result["ok"])
                self.store.assert_not_called()
                self.assertEqual(list(self.root.iterdir()), [])

    def test_exact_file_limit_allows_multipart_overhead_and_preserves_bytes(self):
        payload = PNG + b"\0" * (card.MAX_IMAGE_BYTES - len(PNG))
        status, result = self.upload("boundary.png", payload)
        self.assertEqual(status, 200, result)
        self.assertEqual(result["bytes"], card.MAX_IMAGE_BYTES)
        self.assertEqual(Path(result["path"]).read_bytes(), payload)
        encoded = self.sender._image_base64(result["path"])
        self.assertLess(len(encoded), 1_000_000)
        self.assertEqual(base64.b64decode(encoded), payload)
        self.store.assert_called_once()

    def test_valid_png_survives_upload_validation_unchanged(self):
        status, result = self.upload("photo.png", PNG)
        self.assertEqual(status, 200, result)
        self.assertEqual(Path(result["path"]).read_bytes(), PNG)
        self.assertEqual(base64.b64decode(self.sender._image_base64(result["path"])), PNG)


if __name__ == "__main__":
    unittest.main()
