"""Offline security and transport tests for the Lynx M20 Hikvision ISAPI client."""

from __future__ import annotations

import hashlib
import io
import json
import re
import threading
import unittest
import urllib.error
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from unittest.mock import Mock, patch

from deep_robotics.lynx_m20.hikvision_client import (
    Client,
    DeviceHTTPSConnection,
    credentials_from_config,
    parse_xml,
    positive_id,
    tls_settings,
)


def _start_digest_server(
    username: str,
    password: str,
    *,
    reply_body: bytes = b"<ResponseStatus><statusCode>1</statusCode><subStatusCode>ok</subStatusCode></ResponseStatus>",
    redirect_to: str | None = None,
):
    realm = "HikvisionPTZ"
    nonce = "1234567890abcdef"
    recorded: list[tuple[str, str, bytes]] = []

    class Handler(BaseHTTPRequestHandler):
        def log_message(self, fmt, *args):
            pass

        def _handle(self, method: str):
            length = int(self.headers.get("Content-Length", "0"))
            body = self.rfile.read(length) if length > 0 else b""
            if redirect_to is not None:
                self.send_response(302)
                self.send_header("Location", redirect_to)
                self.end_headers()
                return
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
                key: (v1 or v2)
                for key, v1, v2 in re.findall(r'(\w+)=(?:"([^"]*)"|([^,\s]+))', auth)
            }
            ha1 = hashlib.md5(f"{username}:{realm}:{password}".encode()).hexdigest()
            ha2 = hashlib.md5(f"{method}:{parsed.get('uri', self.path)}".encode()).hexdigest()
            expected = hashlib.md5(
                f"{ha1}:{nonce}:{parsed.get('nc', '')}:{parsed.get('cnonce', '')}:{parsed['qop']}:{ha2}".encode()
            ).hexdigest()
            if parsed.get("username") != username or parsed.get("response") != expected:
                self.send_response(401)
                self.send_header(
                    "WWW-Authenticate",
                    f'Digest realm="{realm}", nonce="{nonce}", qop="auth"',
                )
                self.end_headers()
                return
            recorded.append((method, self.path, body))
            self.send_response(200)
            self.send_header("Content-Type", "application/xml")
            self.send_header("Content-Length", str(len(reply_body)))
            self.end_headers()
            self.wfile.write(reply_body)

        def do_GET(self):
            self._handle("GET")

        def do_PUT(self):
            self._handle("PUT")

    server = ThreadingHTTPServer(("127.0.0.1", 0), Handler)
    thread = threading.Thread(target=server.serve_forever, daemon=True)
    thread.start()
    return server, thread, recorded


class HikvisionClientTests(unittest.TestCase):
    def test_secret_loader_bounds_size_path_and_schema(self):
        cfg = {"credential_file": "/run/secrets/m20_hikvision.json"}
        for body in (b"x" * 8193, b"[]", b'{"username":"demo","password":""}', b'{"invalid":'):
            with (
                self.subTest(size=len(body)),
                patch("deep_robotics.lynx_m20.hikvision_client.Path.open", return_value=io.BytesIO(body)),
            ):
                with self.assertRaises(ValueError):
                    credentials_from_config(cfg)

        valid = json.dumps({"username": "synthetic", "password": "secret"}).encode()
        with patch("deep_robotics.lynx_m20.hikvision_client.Path.open", return_value=io.BytesIO(valid)):
            self.assertEqual(("synthetic", "secret"), credentials_from_config(cfg))

        for bad_path in ("/tmp/secret.json", "/run/secrets/sub/a.json", "/run/secrets/..", "relative.json"):
            with self.subTest(path=bad_path), self.assertRaises(ValueError):
                credentials_from_config({"credential_file": bad_path})

    def test_tls_validation_and_timeout_bounds(self):
        for bad_cfg in (
            {"tls_server_name": "bad/name"},
            {"tls_server_name": "custom-cn"},
            {"tls_ca_file": "/tmp/cert.pem"},
            {},
        ):
            with self.subTest(cfg=bad_cfg), self.assertRaises(ValueError):
                tls_settings(bad_cfg, require_ca=True)

        self.assertEqual(
            ("device-cn", "/run/secrets/ca.pem"),
            tls_settings({"host": "10.21.31.64", "tls_server_name": "device-cn", "tls_ca_file": "/run/secrets/ca.pem"}),
        )

        for timeout in (True, 0, -1, 4, float("nan")):
            with self.subTest(timeout=timeout), self.assertRaises(ValueError):
                Client({"host": "10.21.31.64"}).request("/ISAPI/test", timeout=timeout)

        for bad_path in ("/etc/passwd", "ISAPI/test", ""):
            with self.subTest(path=bad_path), self.assertRaises(ValueError):
                Client({"host": "10.21.31.64"}).request(bad_path)

    def test_https_connects_to_device_ip_and_verifies_configured_name(self):
        raw = Mock()
        wrapped = Mock()
        context = Mock()
        context.wrap_socket.return_value = wrapped
        connection = DeviceHTTPSConnection(
            "device-certificate-name",
            connect_host="10.21.31.64",
            port=18443,
            timeout=2,
            context=context,
        )
        with patch("deep_robotics.lynx_m20.hikvision_client.socket.create_connection", return_value=raw) as create:
            connection.connect()
        create.assert_called_once_with(("10.21.31.64", 18443), 2, None)
        context.wrap_socket.assert_called_once_with(raw, server_hostname="device-certificate-name")
        self.assertIs(connection.sock, wrapped)

        # Socket is closed cleanly if TLS handshake raises.
        raw_fail = Mock()
        context_fail = Mock()
        context_fail.wrap_socket.side_effect = OSError("handshake failed")
        failing = DeviceHTTPSConnection("cn", connect_host="10.21.31.64", port=443, context=context_fail)
        with patch("deep_robotics.lynx_m20.hikvision_client.socket.create_connection", return_value=raw_fail):
            with self.assertRaises(OSError):
                failing.connect()
        raw_fail.close.assert_called_once()

    def test_http_fails_closed_and_port_validated_before_secret_read(self):
        client = Client({"host": "10.21.31.64", "scheme": "http", "allow_plain_http": False})
        with self.assertRaisesRegex(ValueError, "explicit isolated HTTP authorization"):
            client.request_response("/ISAPI/System/deviceInfo")

        bad_port = Client({"host": "10.21.31.64", "scheme": "https", "https_port": 70000})
        with self.assertRaisesRegex(ValueError, "invalid device service port"):
            bad_port.request_response("/ISAPI/System/deviceInfo")

        http_with_tls = Client({
            "host": "10.21.31.64",
            "scheme": "http",
            "allow_plain_http": True,
            "tls_ca_file": "/run/secrets/ca.pem",
        })
        creds = json.dumps({"username": "u", "password": "p"}).encode()
        with patch("deep_robotics.lynx_m20.hikvision_client.Path.open", return_value=io.BytesIO(creds)):
            with self.assertRaisesRegex(ValueError, "TLS options require HTTPS"):
                http_with_tls.request_response("/ISAPI/System/deviceInfo")

    def test_digest_auth_redirect_rejection_and_response_size_limit(self):
        creds = json.dumps({"username": "admin", "password": "secret-pw"}).encode()

        server, thread, recorded = _start_digest_server("admin", "secret-pw")
        port = server.server_address[1]
        try:
            client = Client({"host": "127.0.0.1", "scheme": "http", "http_port": port, "allow_plain_http": True})
            with patch("deep_robotics.lynx_m20.hikvision_client.Path.open", side_effect=lambda *a, **k: io.BytesIO(creds)):
                raw = client.request("/ISAPI/PTZCtrl/channels/1/continuous", method="PUT", data=b"<PTZData/>", timeout=2)
                self.assertIn(b"<statusCode>1</statusCode>", raw)
                self.assertEqual([("PUT", "/ISAPI/PTZCtrl/channels/1/continuous", b"<PTZData/>")], recorded)

                with self.assertRaisesRegex(ValueError, "response too large"):
                    client.request("/ISAPI/PTZCtrl/channels/1/status", max_bytes=10, timeout=2)
        finally:
            server.shutdown()
            server.server_close()
            thread.join(timeout=2)

        redir_server, redir_thread, _ = _start_digest_server("admin", "secret-pw", redirect_to="http://127.0.0.1/evil")
        redir_port = redir_server.server_address[1]
        try:
            client = Client({"host": "127.0.0.1", "scheme": "http", "http_port": redir_port, "allow_plain_http": True})
            with patch("deep_robotics.lynx_m20.hikvision_client.Path.open", return_value=io.BytesIO(creds)):
                with self.assertRaises(urllib.error.HTTPError) as ctx:
                    client.request("/ISAPI/PTZCtrl/channels/1/status", timeout=2)
                self.assertEqual(302, ctx.exception.code)
                ctx.exception.close()
        finally:
            redir_server.shutdown()
            redir_server.server_close()
            redir_thread.join(timeout=2)

    def test_channel_ids_and_xml_parser_reject_malformed_inputs(self):
        self.assertEqual(1, positive_id(1))
        for value in (True, False, 0, -1, 65536, "101"):
            with self.subTest(value=value), self.assertRaises(ValueError):
                positive_id(value)

        with self.assertRaisesRegex(ValueError, "DTD not supported"):
            parse_xml(b"<!DOCTYPE x [<!ENTITY e 'x'>]><DeviceInfo>&e;</DeviceInfo>", "DeviceInfo")
        with self.assertRaisesRegex(ValueError, "unexpected XML response"):
            parse_xml(b"<Wrong/>", "DeviceInfo")
        self.assertEqual("DeviceInfo", parse_xml(b"<DeviceInfo/>", "DeviceInfo").tag)


if __name__ == "__main__":
    unittest.main()
