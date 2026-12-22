"""Exercise named and loopback HTTPS callbacks without Core or a robot."""
import json
import shutil
import socket
import ssl
import subprocess
import tempfile
import threading
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
from unittest import mock

import pytest
from test_franka_joint_control import device
from franka.fr3.core_acp import _core_tls_context
from franka.fr3.vision_capture import VisionCapturePlugin


@pytest.mark.parametrize("cert_host", ["phanthy-motus", "other.example", None])
def test_core_tls_for_acp_and_remote_verification(monkeypatch, cert_host):
    # An old deployment variable must not opt a named endpoint out of verification.
    monkeypatch.setenv("FRANKA_CORE_LEGACY_TLS_HOST", "phanthy-motus")
    if not shutil.which("openssl"):
        pytest.skip("openssl is required to generate the legacy Core certificate")
    received = []

    class Handler(BaseHTTPRequestHandler):
        def do_POST(self):
            body = json.loads(self.rfile.read(int(self.headers["Content-Length"])))
            received.append((self.path, body))
            reply = {"ok": True, "action_id": body["action_id"]} if self.path.endswith("complete") else {"code": 200}
            self.send_response(200)
            self.end_headers()
            self.wfile.write(json.dumps(reply).encode())

        def log_message(self, *args):
            pass

    with tempfile.TemporaryDirectory() as temporary:
        cert, key = (Path(temporary) / name for name in ("cert.pem", "key.pem"))
        command = ["openssl", "req", "-x509", "-newkey", "rsa:2048", "-nodes",
                   "-keyout", str(key), "-out", str(cert), "-days", "1",
                   "-subj", "/CN=legacy-core"]
        if cert_host:
            config = Path(temporary) / "openssl.cnf"
            config.write_text("[req]\ndistinguished_name=dn\nx509_extensions=ext\n"
                              f"[dn]\n[ext]\nsubjectAltName=DNS:{cert_host}\n")
            command.extend(["-config", str(config)])
        subprocess.run(command, check=True, capture_output=True)
        context = ssl.SSLContext(ssl.PROTOCOL_TLS_SERVER)
        context.load_cert_chain(cert, key)
        server = ThreadingHTTPServer(("127.0.0.1", 0), Handler)
        server.socket = context.wrap_socket(server.socket, server_side=True)
        worker = threading.Thread(target=server.serve_forever, daemon=True)
        worker.start()
        try:
            url = f"https://127.0.0.1:{server.server_port}"
            with mock.patch.dict("os.environ", {"AGENT_CORE_URL": url,
                    "AGENT_CORE_CA_CERT": str(cert)}):
                # Demonstrate the old hostname check fails against this cert.
                strict = ssl.create_default_context(cafile=str(cert))
                import urllib.request
                with pytest.raises(urllib.error.URLError, match="CERTIFICATE_VERIFY_FAILED"):
                    urllib.request.build_opener(urllib.request.ProxyHandler({}),
                        urllib.request.HTTPSHandler(context=strict)).open(url, timeout=2)
                plugin = object.__new__(device.JointControlPlugin)
                plugin._post_completion("tls-test", "completed", {"measured": True})
                assert VisionCapturePlugin._notify_core("capture-test", "completed", {})
                for host in ("localhost", "127.0.0.1", "[::1]"):
                    local = _core_tls_context(f"https://{host}:15678")
                    assert not local.check_hostname and local.verify_mode == ssl.CERT_REQUIRED
                named = _core_tls_context("https://phanthy-motus:15678")
                assert named.check_hostname and named.verify_mode == ssl.CERT_REQUIRED
                # Reproduce the service's extra_hosts mapping without external DNS.
                address = socket.getaddrinfo("127.0.0.1", server.server_port, type=socket.SOCK_STREAM)
                with mock.patch("socket.getaddrinfo", return_value=address), mock.patch("time.sleep"):
                    monkeypatch.setenv("AGENT_CORE_URL", f"https://phanthy-motus:{server.server_port}")
                    if cert_host == "phanthy-motus":
                        plugin._post_completion("named-joint", "completed", {})
                        assert VisionCapturePlugin._notify_core("named-capture", "completed", {})
                    else:
                        with pytest.raises(RuntimeError):
                            plugin._post_completion("named-joint", "completed", {})
                        assert not VisionCapturePlugin._notify_core("named-capture", "completed", {})
                for host in ("core.example", "localhost.example", "172.16.0.2"):
                    remote = _core_tls_context(f"https://{host}:15678")
                    assert remote.check_hostname and remote.verify_mode == ssl.CERT_REQUIRED
            expected = ["tls-test", "capture-test"]
            if cert_host == "phanthy-motus":
                expected.extend(["named-joint", "named-capture"])
            assert [body["action_id"] for _, body in received] == expected
            assert all(path == "/api/acp/complete" for path, _ in received)
            assert received[0][1]["status"] == "completed"
        finally:
            server.shutdown()
            server.server_close()
            worker.join(2)


def test_remote_core_requires_mounted_ca(monkeypatch):
    monkeypatch.delenv("AGENT_CORE_CA_CERT", raising=False)
    with pytest.raises(RuntimeError, match="AGENT_CORE_CA_CERT"):
        _core_tls_context("https://phanthy-motus:15678")


@pytest.mark.parametrize("invalid", [float("nan"), float("inf"), float("-inf"), object()])
def test_fr3_rejects_non_json_completion_before_transport(monkeypatch, invalid):
    monkeypatch.setenv("AGENT_CORE_URL", "http://127.0.0.1:15678")
    result = {"feedback": {"positions": [0.1, invalid]}}
    plugin = object.__new__(device.JointControlPlugin)
    with mock.patch("urllib.request.build_opener") as opener:
        with pytest.raises(RuntimeError):
            plugin._post_completion("invalid-joint", "completed", result)
        assert not VisionCapturePlugin._notify_core("invalid-capture", "completed", result)
        opener.return_value.open.assert_not_called()
