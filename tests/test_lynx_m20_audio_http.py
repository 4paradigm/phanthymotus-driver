"""Loopback TLS identity, HTTP Digest streaming and rollback without a device."""
from contextlib import contextmanager
import hashlib
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
import struct
import sys
import threading
import time
from types import SimpleNamespace
from urllib.request import parse_http_list, parse_keqv_list

import requests
import unittest

from deep_robotics.lynx_m20.hikvision_audio import AudioSession, HikvisionTransport, CHANNEL, ulaw_to_pcm

ORIGINAL = (b"<TwoWayAudioChannel><enabled>false</enabled>"
            b"<audioCompressionType>G.711ulaw</audioCompressionType>"
            b"<audioInputType>LineIn</audioInputType><audioOutputType>LineOut</audioOutputType>"
            b"<speakerVolume>50</speakerVolume></TwoWayAudioChannel>")
CAPS = (b'<TwoWayAudioChannel><audioInputType opt="MicIn,LineIn"/>'
        b'<audioOutputType opt="Speaker,LineOut"/></TwoWayAudioChannel>')


def until(predicate, timeout=4):
    end = time.monotonic() + timeout
    while time.monotonic() < end:
        if predicate():
            return
        time.sleep(.005)
    assert predicate(), "audio condition timed out"


@contextmanager
def device_server():
    state = SimpleNamespace(config=ORIGINAL, opens=0, closes=0, rx=0,
                            end=threading.Event(), challenges=0)

    class Handler(BaseHTTPRequestHandler):
        protocol_version = "HTTP/1.1"

        def log_message(self, *args):
            pass

        def reply(self, body):
            self.send_response(200)
            self.send_header("Content-Length", str(len(body)))
            self.send_header("Content-Type", "application/xml")
            self.end_headers()
            self.wfile.write(body)

        def authorized(self):
            auth = self.headers.get("Authorization", "")
            fields = parse_keqv_list(parse_http_list(auth[7:])) if auth.startswith("Digest ") else {}
            digest = lambda value: hashlib.md5(value.encode()).hexdigest()
            if fields:
                a1 = digest("offline:audio-tests:test-only")
                a2 = digest(self.command + ":" + self.path)
                expected = digest(":".join((a1, "fixed-test-nonce", fields.get("nc", ""),
                                            fields.get("cnonce", ""), "auth", a2)))
                if fields.get("response") == expected and fields.get("uri") == self.path:
                    return True
            state.challenges += 1
            # Reject and close so an unauthenticated streamed body is never replayed in place.
            self.send_response(401)
            self.send_header("WWW-Authenticate",
                             'Digest realm="audio-tests", nonce="fixed-test-nonce", qop="auth"')
            self.send_header("Content-Length", "0")
            self.send_header("Connection", "close")
            self.end_headers()
            self.close_connection = True
            return False

        def do_GET(self):
            if not self.authorized():
                return
            if self.path.endswith("/deviceInfo"):
                return self.reply(b"<DeviceInfo><model>HM-TD5767T-7/W</model></DeviceInfo>")
            if self.path.endswith("/capabilities"):
                return self.reply(CAPS)
            if self.path == CHANNEL:
                return self.reply(state.config)
            assert self.path == CHANNEL + "/audioData"
            state.rx += 1
            self.send_response(200)
            self.send_header("Content-Type", "audio/basic")
            self.send_header("Transfer-Encoding", "chunked")
            self.send_header("Connection", "close")
            self.end_headers()
            try:
                while not state.end.wait(.02):
                    data = bytes([160]) * 160
                    self.wfile.write(b"a0\r\n" + data + b"\r\n")
                    self.wfile.flush()
                    if state.rx == 1:
                        # End the first real HTTP stream to exercise the reconnect path.
                        self.wfile.write(b"0\r\n\r\n")
                        self.wfile.flush()
                        break
            except (BrokenPipeError, ConnectionResetError, ConnectionAbortedError):
                self.close_connection = True

        def do_PUT(self):
            if not self.authorized():
                return
            data = self.rfile.read(int(self.headers.get("Content-Length", 0)))
            if self.path == CHANNEL:
                state.config = data
            elif self.path.endswith("/open"):
                state.opens += 1
                return self.reply(b'<TwoWayAudioSession xmlns="urn:device"><sessionId>1</sessionId></TwoWayAudioSession>')
            elif self.path.endswith("/close"):
                state.closes += 1
            else:
                raise AssertionError(self.path)
            self.reply(b"<ResponseStatus><statusCode>1</statusCode></ResponseStatus>")

    class Transport(HikvisionTransport):
        def _session(self):
            # Only the test substitutes a loopback endpoint and test-only credentials.
            self.base = f"http://127.0.0.1:{server.server_port}"
            session = requests.Session()
            session.trust_env = False
            session.auth = requests.auth.HTTPDigestAuth("offline", "test-only")
            return session

    server = ThreadingHTTPServer(("127.0.0.1", 0), Handler)
    worker = threading.Thread(target=server.serve_forever, daemon=True)
    worker.start()
    transport = Transport({"exclusive": True, "host": "127.0.0.1"})
    try:
        yield state, AudioSession(transport)
    finally:
        state.end.set()
        server.shutdown()
        server.server_close()
        worker.join(2)


class StreamingTests(unittest.TestCase):
    def test_cn_only_tls_handshake_accepts_only_expected_identity(self):
        import os
        import shutil
        import ssl
        import subprocess
        from deep_robotics.lynx_m20.hikvision_audio import DeviceTLSAdapter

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

    def test_cancel_between_control_requests_runs_only_remaining_rollback(self):
        from concurrent.futures import CancelledError
        from unittest.mock import patch
        with device_server() as (state, audio):
            transport = audio.transport
            request = transport._xml
            for step in range(1, 7):
                cancel, calls = threading.Event(), []

                def cancel_after_step(method, path, data=None):
                    result = request(method, path, data)
                    calls.append((method, path))
                    if len(calls) == step:
                        cancel.set()
                    return result

                with self.subTest(step=step), patch.object(transport, "_xml", cancel_after_step):
                    with self.assertRaises(CancelledError):
                        transport.open(cancel)
                    cleanup = [("PUT", CHANNEL + "/close")] if step == 6 else []
                    if step >= 4:
                        cleanup += [("PUT", CHANNEL), ("GET", CHANNEL)]
                    self.assertEqual(cleanup, calls[step:])
                    self.assertEqual(state.opens, state.closes)
                    self.assertEqual(ORIGINAL, state.config)
                    self.assertIsNone(transport.control)

    @contextmanager
    def _audio_bundle(self):
        from unittest.mock import Mock, patch
        from common.vendor_runtime import DriverBundle
        from deep_robotics.lynx_m20 import device

        with device_server() as (state, audio), patch.dict(
                sys.modules, {"audio_msgs.msg": SimpleNamespace(AudioChunk=Mock())}):
            cfg = {"audio": {"backend": "hikvision", "hikvision": {}}, "microphone": {"enabled": True}}
            plugins = []
            device._register_audio(plugins, Mock(is_pro=True), "test", cfg)
            self.assertEqual(1, len(plugins))
            bundle = DriverBundle(plugins)
            for card in plugins:
                card.audio = audio
            yield state, audio, bundle

    def test_overlapping_stops_share_one_retry_after_open_rollback_fails(self):
        from unittest.mock import patch

        with self._audio_bundle() as (state, audio, bundle):
            plugins = bundle.plugins
            card = plugins[0]
            opened, release = threading.Event(), threading.Event()
            request = audio.transport._xml

            writes = []

            def lose_replies(method, path, data=None):
                if method == "PUT" and path == CHANNEL and state.closes:
                    writes.append(data)
                response = request(method, path, data)
                if path.endswith("/open"):
                    opened.set()
                    release.wait(2)
                if path.endswith("/close") or (state.closes and method == "GET"):
                    raise TimeoutError
                return response

            with patch.object(audio.transport, "_xml", lose_replies):
                start = threading.Thread(target=card.dispatch, args=("start", {}))
                stop = threading.Thread(target=card.dispatch, args=("stop", {}))
                start.start()
                self.assertTrue(opened.wait(2))
                stop.start()
                self.assertTrue(card._start_cancel.wait(2))
                release.set()
                bundle.stop_all()
                start.join(2)
                stop.join(2)
                self.assertFalse(start.is_alive() or stop.is_alive())
                self.assertEqual(["close", "restore"], card.dispatch("info", {})["cleanup_failures"])
                self.assertEqual((1, 2), (state.opens, state.closes))
                self.assertEqual([ORIGINAL], writes)
            self.assertFalse(card.dispatch("stop", {})["session_open"])
            self.assertIsNone(audio.transport.original)
            self.assertEqual(ORIGINAL, state.config)

    def test_bundle_shutdown_after_profile_put_skips_channel_open_and_restores(self):
        from unittest.mock import patch

        with self._audio_bundle() as (state, audio, bundle):
            plugins = bundle.plugins
            request = audio.transport._xml
            for card in plugins:
                applied = threading.Event()
                cancelled = []

                def pause(method, path, data=None):
                    result = request(method, path, data)
                    if path == CHANNEL and method == "PUT" and data != ORIGINAL:
                        applied.set()
                        cancelled.append(card._start_cancel.wait(2))
                    return result

                # The MCP stop action and whole-Driver shutdown must both cancel open.
                for stop_all in (False, True):
                    applied.clear()
                    cancelled.clear()
                    with patch.object(audio.transport, "_xml", pause):
                        start = threading.Thread(target=card.dispatch, args=("start", {}))
                        start.start()
                        self.assertTrue(applied.wait(2))
                        if stop_all:
                            bundle.stop_all()
                        else:
                            self.assertEqual("idle", card.dispatch("stop", {})["state"])
                        start.join(2)
                    self.assertFalse(start.is_alive())
                    self.assertEqual([True], cancelled)
                    self.assertEqual((0, 0, ORIGINAL), (state.opens, state.closes, state.config))
                    self.assertIsNone(audio.transport.original)
                # An MCP handler may have obtained the bundle before shutdown.
                with patch.object(audio.transport, "open", side_effect=AssertionError) as opened:
                    for plugin in plugins:
                        late = bundle.dispatch(plugin.PREFIX, {"action": "start"})
                        self.assertEqual("error", late["state"])
                    opened.assert_not_called()
                bundle.start_all()

            state.config = ORIGINAL.replace(b"LineIn", b"MicIn")
            for card in plugins:
                result = card.dispatch("start", {})
                self.assertIn("baseline", result["last_error"])
                self.assertEqual(0, state.opens)
                with patch.object(audio.transport, "_session", side_effect=OSError("private")):
                    result = card.dispatch("start", {})
                    self.assertEqual("OSError", result["last_error"])

    def test_http_microphone_digest_reconnect_and_restore(self):
        with device_server() as (state, audio):
            captured = []
            try:
                audio.start(captured.append)
                until(lambda: state.rx >= 2 and len(captured) >= 4)
                assert captured[0] == ulaw_to_pcm(bytes([160]) * 160)
                assert struct.unpack("<h", captured[0][:2])[0] != 0
                assert audio.info()["reconnect_attempts"] == 1
                audio.stop()
                assert audio.info()["state"] == "idle"
                assert not audio.info()["session_open"]
                assert state.config == ORIGINAL and state.opens == state.closes == 1
                audio.start(captured.append)
                previous = len(captured)
                until(lambda: len(captured) > previous)
                audio.stop()
                assert state.config == ORIGINAL and state.opens == state.closes == 2
                assert state.challenges >= 4
            finally:
                audio.stop()
