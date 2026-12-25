import unittest
from unittest.mock import Mock, patch
from common.vendor_runtime import DriverBundle
from deep_robotics.lynx_m20.ptz_preset import Presets, build, parse

EMPTY = b'<PTZPresetList/>'
ONE = b'<PTZPresetList xmlns="urn:test"><PTZPreset><id>2</id><presetName>A</presetName></PTZPreset></PTZPresetList>'
OK = b'<ResponseStatus><statusCode>1</statusCode></ResponseStatus>'


class TestPresets(unittest.TestCase):
    def setUp(self):
        self.send = Mock()
        self.card = Presets(self.send, {2}, True, True)
        self.bundle = DriverBundle([self.card])

    def call(self, action, **kw):
        return self.bundle.dispatch("ptz_preset", dict(action=action, **kw))

    def test_pro_opt_in(self):
        self.assertIsNone(build(False, {"M20_PTZ_PRESET": "1"}))
        self.assertIsNone(build(True, {}))
        with self.assertRaises(ValueError):
            build(True, {"M20_PTZ_PRESET": "1"})

    def test_list(self):
        self.send.return_value = ONE
        self.assertEqual(self.call("list")["presets"], [{"id": 2, "name": "A"}])

    def test_save(self):
        self.send.side_effect = [EMPTY, OK, ONE]
        self.assertTrue(self.call("save", id=2, name="A", confirm=True)["verified"])
        self.assertEqual(self.send.call_args_list[1].args[:2], ("PUT", "/2"))

    def test_no_overwrite_or_wrong_name(self):
        self.send.return_value = ONE
        for action in ("save", "delete", "goto"):
            with self.assertRaises(ValueError):
                self.call(action, id=2, name="B", confirm=True)
        self.assertTrue(all(c.args[0] == "GET" for c in self.send.call_args_list))

    def test_goto(self):
        self.send.side_effect = [ONE, OK]
        self.assertIsNone(self.call("goto", id=2, name="A", confirm=True)["arrived"])
        self.assertEqual(self.send.call_args.args[:2], ("PUT", "/2/goto"))

    def test_delete(self):
        self.send.side_effect = [ONE, OK, EMPTY]
        self.assertTrue(self.call("delete", id=2, name="A", confirm=True)["verified"])
        self.assertEqual(self.send.call_args_list[1].args[:2], ("DELETE", "/2"))

    def test_rejected(self):
        self.send.side_effect = [ONE, OK.replace(b"1", b"4")]
        with self.assertRaises(RuntimeError):
            self.call("goto", id=2, name="A", confirm=True)

    def test_gates(self):
        for i, confirm in [(True, True), (3, True), (2, "true"), (2, False)]:
            with self.assertRaises(ValueError):
                self.call("goto", id=i, name="A", confirm=confirm)
        for action in ("save", "delete", "goto"):
            with self.assertRaises(ValueError):
                Presets(self.send, {2}, False, False).dispatch(action, dict(id=2,name="A",confirm=True))
        self.send.assert_not_called()

    def test_malformed(self):
        for body in [b'<html/>', b'<!DOCTYPE test><PTZPresetList/>', b'<broken', b'x'*70000]:
            with self.assertRaises(ValueError):
                parse(body, "PTZPresetList")

    def test_readback_failed(self):
        self.send.side_effect = [EMPTY, OK, EMPTY]
        with self.assertRaises(RuntimeError):
            self.call("save", id=2, name="A", confirm=True)
        self.assertEqual(self.send.call_count, 3)

    def test_topic(self):
        import sys
        from types import SimpleNamespace
        core = Mock()
        with patch.dict(sys.modules, {"std_msgs.msg": SimpleNamespace(String=SimpleNamespace)}):
            self.card.attach(core, "lynx")
            self.send.return_value = ONE
            self.call("list")
        self.assertEqual(core.create_publisher.call_args.args[1], "/lynx/state/ptz_preset")
        self.assertIn('"action": "list"', core.create_publisher.return_value.publish.call_args.args[0].data)

    def test_http_digest(self):
        from http.server import BaseHTTPRequestHandler, HTTPServer
        from threading import Thread
        from deep_robotics.lynx_m20.ptz_preset import transport
        import socket
        requests = []

        class Camera(BaseHTTPRequestHandler):
            def do_PUT(self):
                body = self.rfile.read(int(self.headers.get("Content-Length", "0")))
                if not self.headers.get("Authorization", "").startswith("Digest "):
                    self.send_response(401)
                    self.send_header("WWW-Authenticate", 'Digest realm="cam", nonce="abc", qop="auth"')
                    self.end_headers()
                    return
                requests.append((self.path, body))
                self.send_response(200)
                self.end_headers()
                self.wfile.write(OK)

        with HTTPServer(("127.0.0.1", 0), Camera) as server:
            thread = Thread(target=server.serve_forever, daemon=True)
            thread.start()
            connect = socket.create_connection
            try:
                send = transport("http://192.168.1.2", "1", "test", "dummy")
                with patch("socket.create_connection", side_effect=lambda *a, **kw: connect(server.server_address, 2)):
                    self.assertEqual(send("PUT", "/2", b"<test/>"), OK)
            finally:
                server.shutdown()
                thread.join()
        self.assertEqual(requests, [("/ISAPI/PTZCtrl/channels/1/presets/2", b"<test/>")])

    def test_opt_in_read_only(self):
        env = dict(M20_PTZ_PRESET="1", M20_PTZ_ORIGIN="https://192.168.1.2",
                   M20_PTZ_USER="demo", M20_PTZ_PASSWORD="test", M20_PTZ_SLOTS="2",
                   M20_PTZ_EDIT="1", M20_PTZ_MOVE="1")
        card = build(True, env)
        self.assertFalse(card.edit or card.move)
        with self.assertRaises(ValueError):
            build(True, dict(env, M20_PTZ_ORIGIN="http://127.0.0.1"))
