import io
import json
import unittest
from pathlib import Path
from unittest.mock import patch

DRIVER = Path(__file__).resolve().parents[1] / "deep_robotics" / "lynx_m20"

from deep_robotics.lynx_m20.hikvision_audio import DeviceTLSAdapter, credentials_from_config, tls_settings


class HikvisionAudioAuthTests(unittest.TestCase):
    def test_shared_secret_loader_is_bounded_and_rejects_invalid_pairs(self):
        cfg = {"credential_file": "/run/secrets/hikvision/m20_hikvision.json"}
        for body in (b"x"*8193, b"[]", b'{"username":"demo","password":""}', b'{"invalid":'):
            with self.subTest(size=len(body)), patch("deep_robotics.lynx_m20.hikvision_client.Path.open", return_value=io.BytesIO(body)):
                with self.assertRaises(ValueError):
                    credentials_from_config(cfg)
        body=json.dumps({"username":"synthetic","password":"synthetic"}).encode()
        with patch("deep_robotics.lynx_m20.hikvision_client.Path.open", return_value=io.BytesIO(body)):
            self.assertEqual(("synthetic","synthetic"),credentials_from_config(cfg))
        with self.assertRaises(ValueError):
            credentials_from_config({"credential_file":"/tmp/secret"})

    def test_shared_tls_validation(self):
        for cfg in ({"tls_server_name":"bad/name"}, {"tls_ca_file":"/tmp/cert"}, {}):
            with self.assertRaises(ValueError):
                tls_settings({"host": "127.0.0.1", **cfg})

    def test_image_default_does_not_embed_device_certificate_identity(self):
        import yaml
        defaults = yaml.safe_load((DRIVER / "config.yaml").read_text(encoding="utf-8"))
        self.assertIsNone(defaults["audio"]["hikvision"]["tls_server_name"])
        with self.assertRaises(ValueError):
            tls_settings({"host": "10.21.31.64", "tls_ca_file": "/run/secrets/hikvision/cert.pem"})


    def test_cn_only_tls_handshake_accepts_only_expected_identity(self):
        import os
        import shutil
        import ssl
        import subprocess
        import threading
        from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

        import requests

        if not hasattr(os, "memfd_create") or not shutil.which("openssl"):
            self.skipTest("Linux image with OpenSSL required for anonymous certificate files")

        class Handler(BaseHTTPRequestHandler):
            def log_message(self, *args):
                pass

            def do_GET(self):
                self.send_response(204)
                self.end_headers()

        # Keep the synthetic key in anonymous memory, never in the checkout.
        with os.fdopen(os.memfd_create("key"), "rb") as key, os.fdopen(os.memfd_create("ca"), "rb") as ca:
            key_path, ca_path = (f"/proc/self/fd/{f.fileno()}" for f in (key, ca))
            subprocess.run(["openssl", "req", "-x509", "-newkey", "rsa:2048", "-nodes", "-days", "1",
                            "-subj", "/CN=audio.test", "-keyout", key_path, "-out", ca_path],
                           pass_fds=(key.fileno(), ca.fileno()), check=True, capture_output=True, timeout=15)
            context = ssl.SSLContext(ssl.PROTOCOL_TLS_SERVER)
            context.load_cert_chain(ca_path, key_path)
            with ThreadingHTTPServer(("127.0.0.1", 0), Handler) as server, requests.Session() as client:
                client.trust_env = False
                client.verify = ca_path
                server.socket = context.wrap_socket(server.socket, server_side=True)
                thread = threading.Thread(target=server.serve_forever, daemon=True)
                thread.start()
                url = f"https://127.0.0.1:{server.server_port}/"
                try:
                    client.mount(url, DeviceTLSAdapter("audio.test"))
                    self.assertEqual(204, client.get(url, timeout=2).status_code)
                    client.get_adapter(url).close()
                    client.mount(url, DeviceTLSAdapter("wrong.test"))
                    with self.assertRaises(requests.exceptions.SSLError):
                        client.get(url, timeout=2)
                finally:
                    server.shutdown()
                    thread.join(2)

if __name__ == "__main__":
    unittest.main()
