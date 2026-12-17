"""Offline regression tests. Callbacks and Agent Core use local fixtures."""
import base64
import importlib.util
from http.client import HTTPConnection
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
import json
from pathlib import Path
import sys
import threading
import time
from types import SimpleNamespace
import unittest
from unittest.mock import Mock, patch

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
sensor = load_module("office_fanshi_sensor_under_test", "fanshi_message_receive.py")
def load_office():
    """Load the real Office entry point without affecting other device imports."""
    frontdesk = load_module("office_test_frontdesk", "frontdesk.py")
    with patch.dict(sys.modules, {"frontdesk": frontdesk, "fanshi_message_receive": sensor}):
        device = load_module("office_test_device", "device.py")
        with patch.dict(sys.modules, {"device": device}):
            main = load_module("office_test_main", "main.py")
    return main, device, frontdesk


class OfficeMCPTestCase(unittest.TestCase):
    TOOL = "fanshi_message_receive"

    def setUp(self, node=None):
        main, device, _ = load_office()
        bundle = main.DriverBundle(device.build_plugins({"ros_namespace": "test_robot"}, node))
        self.bundle = bundle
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
                "group_id": "815"}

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
        for field in ("encoding_aes_key", "callback_key"):
            self.assertNotIn(self.config[field], diagnostics)

    def test_sensor_declares_topic_and_runs_independently(self):
        topic = "/test_robot/office/fanshi_message_receive"
        definition = self.receiver.get_tool()
        self.assertEqual(definition["type"], "sensor")
        self.assertEqual(definition["topic_out"], [{"topic": topic, "format": "data/json"}])
        self.node.create_publisher.assert_called_once_with(SimpleNamespace, topic, 10)
        self.assertFalse(self.call("info")["ros_publishing"])
        self.assertEqual(self.call("start")["state"], "running")
        self.assertTrue(self.call("info")["ros_publishing"])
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

    def test_replacing_one_of_five_bindings_resets_and_deduplicates_inbox(self):
        prev = None
        for n in range(1, 6):
            cfg = self.settings(n)
            with self.subTest(robot=n):
                self.assertTrue(self.call("config", **cfg)["ok"])
                self.assertTrue(self.call("start")["ok"])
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
        for field in ("encoding_aes_key", "callback_key"):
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
        with patch.object(sensor.threading.Thread, "start"):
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


if __name__ == "__main__":
    unittest.main()
