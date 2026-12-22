import io
import json
import unittest
from pathlib import Path
from unittest.mock import Mock, patch

DRIVER = Path(__file__).resolve().parents[1] / "deep_robotics" / "lynx_m20"

from deep_robotics.lynx_m20.hikvision_client import (
    Client,
    DeviceHTTPSConnection,
    credentials_from_config,
    positive_id,
    tls_settings,
)


class HikvisionClientTests(unittest.TestCase):
    def test_http_protocol_errors_become_recoverable_io_errors(self):
        import http.client

        client = Client({"host": "127.0.0.1", "scheme": "http", "allow_plain_http": True})
        for stage, exc in [
            ("open", http.client.BadStatusLine("private detail")),
            ("read", http.client.IncompleteRead(b"private detail")),
        ]:
            with (
                self.subTest(stage=stage),
                patch.object(client, "credentials", return_value=("u", "p")),
                patch("urllib.request.build_opener") as build,
            ):
                opened = build.return_value.open
                if stage == "open":
                    opened.side_effect = exc
                else:
                    opened.return_value.__enter__.return_value.read.side_effect = exc
                with self.assertRaisesRegex(OSError, "invalid camera HTTP response"):
                    client.request("/ISAPI/test")

    def test_shared_secret_loader_is_bounded_and_rejects_invalid_pairs(self):
        cfg = {"credential_file": "/run/secrets/hikvision/m20_hikvision.json"}
        for body in (b"x" * 8193, b"[]", b'{"username":"demo","password":""}', b'{"invalid":'):
            with (
                self.subTest(size=len(body)),
                patch(
                    "deep_robotics.lynx_m20.hikvision_client.Path.open",
                    return_value=io.BytesIO(body),
                ),
            ):
                with self.assertRaises(ValueError):
                    credentials_from_config(cfg)
        body = json.dumps({"username": "synthetic", "password": "synthetic"}).encode()
        with patch(
            "deep_robotics.lynx_m20.hikvision_client.Path.open", return_value=io.BytesIO(body)
        ):
            self.assertEqual(("synthetic", "synthetic"), credentials_from_config(cfg))
        with self.assertRaises(ValueError):
            credentials_from_config({"credential_file": "/tmp/secret"})

    def test_shared_tls_validation_and_request_timeout(self):
        for cfg in ({"tls_server_name": "bad/name"}, {"tls_ca_file": "/tmp/cert"}, {}):
            with self.assertRaises(ValueError):
                tls_settings({"host": "127.0.0.1", **cfg} if cfg else {})
        for timeout in (True, 0, 4, float("nan")):
            with self.assertRaises(ValueError):
                Client({}).request("/ISAPI/test", timeout=timeout)

    def test_unset_tls_name_verifies_the_device_ip(self):
        for name in (None, ""):
            self.assertEqual(
                ("10.21.31.64", None),
                tls_settings({"host": "10.21.31.64", "tls_server_name": name}),
            )
        with self.assertRaises(ValueError):
            tls_settings({"host": "10.21.31.64", "tls_server_name": "device-cert-name"})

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
        with patch(
            "deep_robotics.lynx_m20.hikvision_client.socket.create_connection", return_value=raw
        ) as create:
            connection.connect()
        create.assert_called_once_with(("10.21.31.64", 18443), 2, None)
        context.wrap_socket.assert_called_once_with(raw, server_hostname="device-certificate-name")
        self.assertIs(connection.sock, wrapped)

    def test_http_fails_closed_without_explicit_authorization(self):
        client = Client(
            {
                "host": "10.21.31.64",
                "scheme": "http",
                "allow_plain_http": False,
            }
        )
        with self.assertRaisesRegex(ValueError, "explicit isolated HTTP authorization"):
            client.request("/ISAPI/System/deviceInfo")

    def test_invalid_service_port_rejected_before_secret_read(self):
        client = Client(
            {
                "host": "10.21.31.64",
                "scheme": "https",
                "https_port": 70000,
            }
        )
        with self.assertRaisesRegex(ValueError, "invalid device service port"):
            client.request("/ISAPI/System/deviceInfo")

    def test_channel_ids_reject_bool_and_out_of_range(self):
        self.assertEqual(1, positive_id(1))
        for value in (True, False, 0, -1, 65536, "101"):
            with self.subTest(value=value), self.assertRaises(ValueError):
                positive_id(value)


if __name__ == "__main__":
    unittest.main()
