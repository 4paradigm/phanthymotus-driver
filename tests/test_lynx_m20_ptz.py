"""Tests for the Lynx M20 Pro Hikvision PTZ rotation control actuator card."""

from __future__ import annotations

import hashlib
import json
import re
import threading
import time
import unittest
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from types import SimpleNamespace
from unittest.mock import Mock

from common.vendor_runtime import DriverBundle
from deep_robotics.lynx_m20.ptz_control import (
    HikvisionPtzControlClient,
    PtzControlConfig,
    build_absolute_xml,
    build_continuous_xml,
    parse_response_status_xml,
)
from deep_robotics.lynx_m20.ptz_plugin import M20PtzPlugin

OK_REPLY_XML = b"""<?xml version="1.0" encoding="UTF-8"?>
<ResponseStatus version="2.0" xmlns="http://www.hikvision.com/ver20/XMLSchema">
  <requestURL>/ISAPI/PTZCtrl/channels/1/continuous</requestURL>
  <statusCode>1</statusCode>
  <statusString>OK</statusString>
  <subStatusCode>ok</subStatusCode>
</ResponseStatus>
"""

REJECT_REPLY_XML = b"""<?xml version="1.0" encoding="UTF-8"?>
<ResponseStatus version="2.0" xmlns="http://www.hikvision.com/ver20/XMLSchema">
  <statusCode>6</statusCode>
  <statusString>Invalid XML Content</statusString>
  <subStatusCode>badXmlContent</subStatusCode>
</ResponseStatus>
"""


def _start_ptz_digest_server(
    username: str,
    password: str,
    *,
    reply_body: bytes = OK_REPLY_XML,
    reply_status: int = 200,
):
    realm = "HikvisionPTZ"
    nonce = "1234567890abcdef"
    recorded: list[tuple[str, bytes]] = []

    class Handler(BaseHTTPRequestHandler):
        def log_message(self, fmt, *args):
            pass

        def do_PUT(self):
            length = int(self.headers.get("Content-Length", "0"))
            body = self.rfile.read(length) if length > 0 else b""
            auth = self.headers.get("Authorization", "")
            if not auth.startswith("Digest "):
                self.send_response(401)
                self.send_header(
                    "WWW-Authenticate",
                    f'Digest realm="{realm}", nonce="{nonce}", qop="auth"',
                )
                self.end_headers()
                return
            parsed = {
                k: (v1 or v2)
                for k, v1, v2 in re.findall(r'(\w+)=(?:"([^"]*)"|([^,\s]+))', auth)
            }
            ha1 = hashlib.md5(f"{username}:{realm}:{password}".encode()).hexdigest()
            ha2 = hashlib.md5(f"PUT:{parsed.get('uri', self.path)}".encode()).hexdigest()
            if "qop" in parsed:
                expected = hashlib.md5(
                    f"{ha1}:{nonce}:{parsed.get('nc', '')}:{parsed.get('cnonce', '')}:{parsed['qop']}:{ha2}".encode()
                ).hexdigest()
            else:
                expected = hashlib.md5(f"{ha1}:{nonce}:{ha2}".encode()).hexdigest()
            if parsed.get("username") != username or parsed.get("response") != expected:
                self.send_response(401)
                self.send_header("WWW-Authenticate", f'Digest realm="{realm}", nonce="{nonce}", qop="auth"')
                self.end_headers()
                return
            recorded.append((self.path, body))
            self.send_response(reply_status)
            self.send_header("Content-Type", "application/xml")
            self.send_header("Content-Length", str(len(reply_body)))
            self.end_headers()
            self.wfile.write(reply_body)

    server = ThreadingHTTPServer(("127.0.0.1", 0), Handler)
    thread = threading.Thread(target=server.serve_forever, daemon=True)
    thread.start()
    return server, thread, recorded


class PtzCodecTests(unittest.TestCase):
    def test_xml_builders_and_bounds(self):
        cont = build_continuous_xml(-50, 0, 25)
        self.assertIn(b"<pan>-50</pan><tilt>0</tilt><zoom>25</zoom>", cont)
        abs_xml = build_absolute_xml(905, -150, 20)
        self.assertIn(b"<elevation>-150</elevation><azimuth>905</azimuth><absoluteZoom>20</absoluteZoom>", abs_xml)
        for bad in ((101, 0, 0), (True, 0, 0), (0, -101, 0)):
            with self.assertRaises(ValueError):
                build_continuous_xml(*bad)
        for bad in ((3601, 0, 10), (0, 901, 10), (0, 0, 9)):
            with self.assertRaises(ValueError):
                build_absolute_xml(*bad)

    def test_response_status_parser_handles_ok_reject_and_unsafe_xml(self):
        ok = parse_response_status_xml(OK_REPLY_XML)
        self.assertEqual(("acknowledged", 1), (ok["state"], ok["vendor_status_code"]))
        rej = parse_response_status_xml(REJECT_REPLY_XML)
        self.assertEqual(("rejected", 6), (rej["state"], rej["vendor_status_code"]))
        for bad in (
            b"",
            b"<!DOCTYPE x [<!ENTITY a 'b'>]><ResponseStatus/>",
            b"<PTZStatus/>",
        ):
            with self.assertRaises(ValueError):
                parse_response_status_xml(bad)


class PtzPluginTests(unittest.TestCase):
    def test_schema_exposes_dropdowns_and_marks_sensitive_config_fields(self):
        plugin = M20PtzPlugin(SimpleNamespace(), {})
        definition = plugin.get_tool()
        self.assertEqual("ptz", definition["name"])
        self.assertEqual("actuator", definition["type"])
        schema = definition["inputSchema"]
        self.assertEqual(["rotate", "stop_ptz", "move_to"], list(schema["x-action-params"]))
        for field in ("direction", "speed", "duration_s"):
            prop = schema["properties"][field]
            self.assertEqual("string", prop["type"])
            self.assertIn("enum", prop)
            self.assertIn("oneOf", prop)
        cfg_props = definition["configSchema"]["properties"]
        self.assertEqual("password", cfg_props["password"]["format"])
        for sensitive in ("host", "username", "tls_ca_file", "tls_server_name"):
            self.assertTrue(cfg_props[sensitive].get("x-sensitive"))
        self.assertEqual(["off", "on"], cfg_props["allow_insecure_tls"]["enum"])

    def test_lifecycle_and_validation_never_send_ptz_commands(self):
        client = Mock(spec=HikvisionPtzControlClient)
        client.get_config.return_value = PtzControlConfig(username="u", password="p")
        client.config_summary.return_value = PtzControlConfig(username="u", password="p").summary()
        bundle = DriverBundle([M20PtzPlugin(SimpleNamespace(), {}, client=client)])
        self.assertEqual("ready", bundle.dispatch("ptz", {"action": "start"})["state"])
        self.assertEqual("ready", bundle.dispatch("ptz", {"action": "info"})["state"])
        self.assertEqual("idle", bundle.dispatch("ptz", {"action": "stop"})["state"])
        for bad_args in (
            {"action": "unknown"},
            {"action": "rotate", "direction": "spin"},
            {"action": "rotate", "direction": "left", "speed": "turbo"},
            {"action": "rotate", "direction": "left", "duration_s": 0.01},
            {"action": "rotate", "direction": "left", "duration_s": 10},
            {"action": "rotate", "direction": "left", "duration_s": True},
            {"action": "move_to", "pan_deg": 400, "tilt_deg": 0},
            {"action": "move_to", "pan_deg": 90, "tilt_deg": -95},
            {"action": "move_to", "pan_deg": 90, "tilt_deg": 0, "zoom": 0.5},
        ):
            with self.subTest(args=bad_args):
                with self.assertRaises(ValueError):
                    bundle.dispatch("ptz", bad_args)
        client.send_continuous.assert_not_called()
        client.send_absolute.assert_not_called()
        client.send_stop.assert_not_called()

    def test_live_digest_rotate_auto_stops_and_move_to_and_auth_fail(self):
        server, thread, recorded = _start_ptz_digest_server("admin", "secret-pw")
        port = server.server_address[1]
        try:
            plugin = M20PtzPlugin(
                SimpleNamespace(),
                {"ptz": {"host": "127.0.0.1", "scheme": "http", "port": port, "channel": 1}},
            )
            bundle = DriverBundle([plugin])
            cfg = bundle.dispatch("ptz", {"action": "config", "username": "admin", "password": "secret-pw"})
            self.assertEqual("ready", cfg["state"])
            self.assertNotIn("secret-pw", json.dumps(cfg))

            rot = bundle.dispatch(
                "ptz",
                {"action": "rotate", "direction": "right", "speed": "medium", "duration_s": 0.1},
            )
            self.assertEqual("acknowledged", rot["state"])
            self.assertTrue(rot["stop_confirmed"])
            self.assertFalse(rot["physical_stop_confirmed"])
            self.assertEqual(2, len(recorded))
            self.assertEqual("/ISAPI/PTZCtrl/channels/1/continuous", recorded[0][0])
            self.assertIn(b"<pan>50</pan><tilt>0</tilt><zoom>0</zoom>", recorded[0][1])
            self.assertIn(b"<pan>0</pan><tilt>0</tilt><zoom>0</zoom>", recorded[1][1])

            moved = bundle.dispatch("ptz", {"action": "move_to", "pan_deg": 90.5, "tilt_deg": -15.0, "zoom": 2.0})
            self.assertEqual("acknowledged", moved["state"])
            self.assertFalse(moved["physical_arrival_confirmed"])
            self.assertEqual("/ISAPI/PTZCtrl/channels/1/absolute", recorded[2][0])
            self.assertIn(b"<elevation>-150</elevation><azimuth>905</azimuth><absoluteZoom>20</absoluteZoom>", recorded[2][1])

            bundle.dispatch("ptz", {"action": "config", "password": "wrong"})
            auth_fail = bundle.dispatch("ptz", {"action": "stop_ptz"})
            self.assertEqual("auth_failed", auth_fail["state"])
            self.assertEqual(401, auth_fail["http_status"])
            self.assertNotIn("wrong", json.dumps(auth_fail))
        finally:
            server.shutdown()
            server.server_close()
            thread.join(timeout=2)

    def test_stop_unconfirmed_latches_motion_until_stop_ptz_succeeds(self):
        client = Mock(spec=HikvisionPtzControlClient)
        client.get_config.return_value = PtzControlConfig(username="u", password="p")
        client.config_summary.return_value = PtzControlConfig(username="u", password="p").summary()
        client.send_continuous.return_value = {"state": "acknowledged", "vendor_status_code": 1}
        client.send_stop.side_effect = [
            {"state": "unconfirmed", "reason": "reply_timeout"},
            {"state": "acknowledged", "vendor_status_code": 1},
        ]
        bundle = DriverBundle([M20PtzPlugin(SimpleNamespace(), {}, client=client)])
        first = bundle.dispatch("ptz", {"action": "rotate", "direction": "left", "speed": "slow", "duration_s": 0.1})
        self.assertEqual(("unconfirmed", "stop_unconfirmed"), (first["state"], first["reason"]))
        self.assertFalse(first["stop_confirmed"])
        self.assertTrue(bundle.dispatch("ptz", {"action": "info"})["stop_unconfirmed_lock"])

        blocked_rot = bundle.dispatch("ptz", {"action": "rotate", "direction": "right", "duration_s": 0.1})
        blocked_abs = bundle.dispatch("ptz", {"action": "move_to", "pan_deg": 10, "tilt_deg": 0})
        self.assertEqual(("locked", "stop_unconfirmed"), (blocked_rot["state"], blocked_rot["reason"]))
        self.assertEqual(("locked", "stop_unconfirmed"), (blocked_abs["state"], blocked_abs["reason"]))
        self.assertEqual(1, client.send_continuous.call_count)
        client.send_absolute.assert_not_called()

        cleared = bundle.dispatch("ptz", {"action": "stop_ptz"})
        self.assertTrue(cleared["stop_confirmed"])
        self.assertFalse(bundle.dispatch("ptz", {"action": "info"})["stop_unconfirmed_lock"])

    def test_stop_ptz_cancels_active_rotation_early(self):
        entered_wait = threading.Event()
        client = Mock(spec=HikvisionPtzControlClient)
        client.get_config.return_value = PtzControlConfig(username="u", password="p")
        client.config_summary.return_value = PtzControlConfig(username="u", password="p").summary()

        def on_continuous(*_args):
            entered_wait.set()
            return {"state": "acknowledged", "vendor_status_code": 1}

        client.send_continuous.side_effect = on_continuous
        client.send_stop.return_value = {"state": "acknowledged", "vendor_status_code": 1}
        bundle = DriverBundle([M20PtzPlugin(SimpleNamespace(), {}, client=client)])
        holder: dict = {}

        def worker():
            holder["result"] = bundle.dispatch(
                "ptz",
                {"action": "rotate", "direction": "up", "speed": "slow", "duration_s": 3.0},
            )

        t0 = time.monotonic()
        thread = threading.Thread(target=worker, daemon=True)
        thread.start()
        self.assertTrue(entered_wait.wait(1.0))
        time.sleep(0.05)
        bundle.dispatch("ptz", {"action": "stop_ptz"})
        thread.join(timeout=1.5)
        elapsed = time.monotonic() - t0
        self.assertFalse(thread.is_alive())
        self.assertLess(elapsed, 1.0)
        self.assertTrue(holder["result"]["cancelled"])


if __name__ == "__main__":
    unittest.main()
