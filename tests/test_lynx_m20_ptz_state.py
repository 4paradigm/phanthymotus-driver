"""Tests for the read-only Lynx M20 Pro Hikvision PTZ state sensor card."""

from __future__ import annotations

import hashlib
import json
import re
import sys
import tempfile
import threading
import time
import unittest
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import Mock, patch

from common.vendor_runtime import DriverBundle
from deep_robotics.lynx_m20.ptz_isapi import (
    HikvisionPtzStatusClient,
    PtzConnectionConfig,
    parse_ptz_status_xml,
)
from deep_robotics.lynx_m20.ptz_state_plugin import M20PtzStatePlugin

VALID_STATUS_XML = b"""<?xml version="1.0" encoding="UTF-8"?>
<PTZStatus version="2.0" xmlns="http://www.hikvision.com/ver20/XMLSchema">
  <AbsoluteHigh>
    <elevation>155</elevation>
    <azimuth>1825</azimuth>
    <absoluteZoom>25</absoluteZoom>
  </AbsoluteHigh>
  <MoveStatus>
    <pan>IDLE</pan>
    <tilt>IDLE</tilt>
    <zoom>IDLE</zoom>
  </MoveStatus>
</PTZStatus>
"""


def _start_digest_server(
    username: str,
    password: str,
    response_body: bytes = VALID_STATUS_XML,
    status_code: int = 200,
):
    realm = "HikvisionPTZ"
    nonce = "abcdef1234567890"
    requests_seen: list[tuple[str, str]] = []

    class Handler(BaseHTTPRequestHandler):
        def log_message(self, fmt, *args):
            pass

        def do_GET(self):
            requests_seen.append(("GET", self.path))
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
            ha2 = hashlib.md5(f"GET:{parsed.get('uri', self.path)}".encode()).hexdigest()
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
            self.send_response(status_code)
            self.send_header("Content-Type", "application/xml")
            self.send_header("Content-Length", str(len(response_body)))
            self.end_headers()
            self.wfile.write(response_body)

    server = ThreadingHTTPServer(("127.0.0.1", 0), Handler)
    thread = threading.Thread(target=server.serve_forever, daemon=True)
    thread.start()
    return server, thread, requests_seen


class PtzIsapiParsingTests(unittest.TestCase):
    def test_parses_standard_hikvision_ptz_status_xml(self):
        parsed = parse_ptz_status_xml(VALID_STATUS_XML, 1, tls_verified=True)
        self.assertEqual("ok", parsed["state"])
        self.assertEqual(1825, parsed["azimuth_raw"])
        self.assertEqual(155, parsed["elevation_raw"])
        self.assertEqual(25, parsed["zoom_raw"])
        self.assertEqual(182.5, parsed["pan_deg"])
        self.assertEqual(15.5, parsed["tilt_deg"])
        self.assertEqual(2.5, parsed["zoom_x"])
        self.assertFalse(parsed["scale_verified"])
        self.assertEqual({"pan": "IDLE", "tilt": "IDLE", "zoom": "IDLE"}, parsed["move_status"])
        self.assertTrue(parsed["tls_verified"])

    def test_rejects_dtd_entity_malformed_or_incomplete_xml(self):
        for payload in (
            b"",
            b"not xml",
            b"<!DOCTYPE foo [<!ENTITY xxe 'bad'>]><PTZStatus/>",
            b"<ResponseStatus><statusCode>1</statusCode></ResponseStatus>",
            b"<PTZStatus><AbsoluteHigh><azimuth>100</azimuth></AbsoluteHigh></PTZStatus>",
        ):
            with self.subTest(payload=payload[:40]):
                with self.assertRaises(ValueError):
                    parse_ptz_status_xml(payload, 1, tls_verified=False)

    def test_config_rejects_url_injection_and_redacts_secrets(self):
        for bad_host in ("10.21.31.64/ISAPI", "admin@10.21.31.64", "http://10.21.31.64", ""):
            with self.subTest(host=bad_host):
                with self.assertRaises(ValueError):
                    PtzConnectionConfig.from_config({"host": bad_host}, env={})
        cfg = PtzConnectionConfig.from_config(
            {"host": "10.21.31.64", "username": "admin", "password": "secret-value"},
            env={},
        )
        summary = json.dumps(cfg.summary())
        self.assertNotIn("secret-value", summary)
        self.assertNotIn("admin", summary)
        self.assertNotIn("10.21.31.64", summary)
        self.assertTrue(cfg.summary()["credentials_configured"])

    def test_loads_credentials_from_secret_file_and_env(self):
        with tempfile.TemporaryDirectory() as tmp:
            secret = Path(tmp) / "hik.json"
            secret.write_text(json.dumps({"username": "file_user", "password": "file_pass"}), encoding="utf-8")
            cfg = PtzConnectionConfig.from_config({"credential_file": str(secret)}, env={})
            self.assertEqual(("file_user", "file_pass"), (cfg.username, cfg.password))
            cfg_env = PtzConnectionConfig.from_config(
                {"credential_file": str(secret)},
                env={"M20_PTZ_USERNAME": "env_user", "M20_PTZ_PASSWORD": "env_pass", "M20_PTZ_SCHEME": "http"},
            )
            self.assertEqual(("env_user", "env_pass", "http", 80), (cfg_env.username, cfg_env.password, cfg_env.scheme, cfg_env.port))


class PtzStatePluginTests(unittest.TestCase):
    def _make_plugin(self, config=None, *, client=None, monotonic=time.monotonic):
        publisher = Mock()
        nodes = SimpleNamespace(core=Mock(create_publisher=Mock(return_value=publisher)))
        plugin = M20PtzStatePlugin(nodes, config or {}, "lynx_m20", client=client, monotonic=monotonic)
        with patch.dict(sys.modules, {"std_msgs.msg": SimpleNamespace(String=lambda: SimpleNamespace(data=""))}):
            plugin.prepare_publisher()
        return plugin, publisher

    def test_schema_marks_all_sensitive_fields_and_avoids_boolean_text_inputs(self):
        plugin, _ = self._make_plugin()
        definition = plugin.get_tool()
        self.assertEqual("ptz_state", definition["name"])
        self.assertEqual("sensor", definition["type"])
        self.assertEqual([{"topic": "/lynx_m20/lynx_m20/ptz_state", "format": "data/json"}], definition["topic_out"])
        cfg_props = definition["configSchema"]["properties"]
        self.assertEqual("password", cfg_props["password"]["format"])
        for sensitive in ("host", "username", "tls_ca_file", "tls_server_name"):
            self.assertTrue(cfg_props[sensitive].get("x-sensitive"), f"{sensitive} must be marked x-sensitive")
        self.assertEqual(["off", "on"], cfg_props["allow_insecure_tls"]["enum"])

    def test_unconfigured_query_and_info_make_no_network_calls(self):
        plugin, _ = self._make_plugin({"ptz": {"host": "127.0.0.1", "scheme": "http", "port": 1}})
        bundle = DriverBundle([plugin])
        info = bundle.dispatch("ptz_state", {"action": "info"})
        self.assertEqual("ready", info["state"])
        self.assertEqual("unconfigured", info["data_state"])
        query = bundle.dispatch("ptz_state", {"action": "query"})
        self.assertEqual("unconfigured", query["state"])
        self.assertEqual("missing_credentials", query["reason"])
        with self.assertRaises(ValueError):
            bundle.dispatch("ptz_state", {"action": "unknown"})

    def test_live_digest_auth_query_and_auth_failure(self):
        server, thread, seen = _start_digest_server("admin", "top-secret-pw")
        port = server.server_address[1]
        try:
            plugin, _ = self._make_plugin(
                {"ptz": {"host": "127.0.0.1", "scheme": "http", "port": port, "channel": 1}}
            )
            bundle = DriverBundle([plugin])
            cfg_res = bundle.dispatch("ptz_state", {"action": "config", "username": "admin", "password": "top-secret-pw"})
            self.assertEqual("ready", cfg_res["state"])
            self.assertNotIn("top-secret-pw", json.dumps(cfg_res))

            result = bundle.dispatch("ptz_state", {"action": "query"})
            self.assertEqual("ok", result["state"])
            self.assertEqual((1825, 155, 25), (result["azimuth_raw"], result["elevation_raw"], result["zoom_raw"]))
            self.assertEqual((182.5, 15.5, 2.5), (result["pan_deg"], result["tilt_deg"], result["zoom_x"]))
            self.assertTrue(any(path == "/ISAPI/PTZCtrl/channels/1/status" for _, path in seen))

            bundle.dispatch("ptz_state", {"action": "config", "password": "wrong-password"})
            failed = bundle.dispatch("ptz_state", {"action": "query"})
            self.assertEqual("auth_failed", failed["state"])
            self.assertEqual(401, failed["http_status"])
            self.assertNotIn("wrong-password", json.dumps(failed))
        finally:
            server.shutdown()
            server.server_close()
            thread.join(timeout=2)

    def test_stream_publish_lifecycle_and_stale_expiration(self):
        clock = [10.0]
        fake_client = Mock(spec=HikvisionPtzStatusClient)
        fake_client.get_config.return_value = PtzConnectionConfig(username="u", password="p")
        fake_client.config_summary.return_value = PtzConnectionConfig(username="u", password="p").summary()
        fake_client.get_status.return_value = parse_ptz_status_xml(VALID_STATUS_XML, 1, tls_verified=True)
        plugin, publisher = self._make_plugin(
            {"ptz_state": {"poll_interval_s": 0.2, "stale_after_s": 3.0}},
            client=fake_client,
            monotonic=lambda: clock[0],
        )
        bundle = DriverBundle([plugin])
        with patch.dict(sys.modules, {"std_msgs.msg": SimpleNamespace(String=lambda: SimpleNamespace(data=""))}):
            started = bundle.dispatch("ptz_state", {"action": "start"})
            self.assertEqual("running", started["state"])
            deadline = time.monotonic() + 2.0
            while publisher.publish.call_count < 1 and time.monotonic() < deadline:
                time.sleep(0.02)
            self.assertGreaterEqual(publisher.publish.call_count, 1)
            published = json.loads(publisher.publish.call_args.args[0].data)
            self.assertEqual("ok", published["state"])
            self.assertEqual(182.5, published["pan_deg"])
            self.assertEqual("IDLE", published["move_pan"])

            stopped = bundle.dispatch("ptz_state", {"action": "stop"})
            self.assertEqual("idle", stopped["state"])

        clock[0] = 14.0
        stale_info = bundle.dispatch("ptz_state", {"action": "info"})
        self.assertEqual("ready", stale_info["state"])
        self.assertEqual("stale", stale_info["data_state"])
        view, _ = plugin._cached_view(clock[0])
        self.assertEqual("stale", view["state"])
        self.assertIsNone(view["pan_deg"])
        self.assertIsNone(view["azimuth_raw"])


if __name__ == "__main__":
    unittest.main()
