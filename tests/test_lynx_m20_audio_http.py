"""Real loopback HTTP/Digest streaming; no device, ALSA or persisted audio."""
from contextlib import contextmanager
import hashlib
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
import struct
import sys
import threading
import time
from types import SimpleNamespace
from urllib.request import parse_http_list, parse_keqv_list

import requests

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "deep_robotics/lynx_m20"))
from hikvision_audio import AudioSession, HikvisionTransport, CHANNEL, pcm_to_ulaw, ulaw_to_pcm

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
                            tx=[], end=threading.Event(), challenges=0)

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
                pass

        def do_PUT(self):
            if not self.authorized():
                return
            if self.path == CHANNEL + "/audioData":
                assert self.headers.get("Transfer-Encoding") == "chunked"
                frames = []
                state.tx.append(frames)
                while True:
                    size = int(self.rfile.readline().strip(), 16)
                    if not size:
                        self.rfile.readline()
                        break
                    frames.append(self.rfile.read(size))
                    assert self.rfile.read(2) == b"\r\n"
                return self.reply(b"")
            data = self.rfile.read(int(self.headers.get("Content-Length", 0)))
            if self.path == CHANNEL:
                state.config = data
            elif self.path.endswith("/open"):
                state.opens += 1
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
    transport = Transport({"exclusive": True, "scheme": "http", "allow_http": True,
                           "host": "127.0.0.1"})
    try:
        yield state, AudioSession(transport)
    finally:
        state.end.set()
        server.shutdown()
        server.server_close()
        worker.join(2)


def test_http_duplex_reconnect_independent_stops_and_no_pcm_replay():
    with device_server() as (state, audio):
        captured = []
        try:
            audio.start("rx", captured.append)
            audio.start("tx")
            until(lambda: state.rx >= 2 and len(captured) >= 4 and state.tx)
            assert captured[0] == ulaw_to_pcm(bytes([160]) * 160)
            assert struct.unpack("<h", captured[0][:2])[0] != 0
            assert audio.info("rx")["reconnect_attempts"] == 1
            first = struct.pack("<h", 1000) * 320
            second = struct.pack("<h", 3000) * 320
            assert audio.offer(first)
            assert audio.offer(second)
            until(lambda: pcm_to_ulaw(second) in state.tx[0])
            played = [frame for frame in state.tx[0] if frame != b"\xff" * 160]
            assert played == [pcm_to_ulaw(first), pcm_to_ulaw(second)]
            audio.stop("rx")
            stopped_count = len(captured)
            assert audio.info("tx")["session_open"]
            assert state.closes == 0
            audio.stop("tx")
            assert len(captured) == stopped_count
            assert not audio.info("tx")["session_open"]
            assert state.config == ORIGINAL and state.opens == state.closes == 1
            audio.start("rx", captured.append)
            audio.start("tx")
            until(lambda: len(state.tx) == 2 and len(state.tx[1]) >= 3)
            assert all(frame == b"\xff" * 160 for frame in state.tx[1])
            audio.stop("tx")
            previous = len(captured)
            until(lambda: len(captured) > previous)
            assert state.closes == 1
            audio.stop("rx")
            assert state.config == ORIGINAL and state.opens == state.closes == 2
            assert state.challenges >= 4
        finally:
            audio.stop("rx")
            audio.stop("tx")
