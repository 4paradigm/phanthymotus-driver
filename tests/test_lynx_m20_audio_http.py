"""Exercise the Driver and its wire protocol with a loopback device and no ROS daemon."""
import hashlib
import io
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
import json
import os
from pathlib import Path
import ssl
import sys
import threading
import time
from types import SimpleNamespace
import unittest
from unittest.mock import Mock, patch
import xml.etree.ElementTree as ET

import requests
import yaml

from common.vendor_runtime import DriverBundle
from deep_robotics.lynx_m20 import audio_common as audio, device
from deep_robotics.lynx_m20.domain_bridge import CoreBridge
from deep_robotics.lynx_m20.hikvision_audio import CHANNEL, HikvisionTransport

DRIVER = Path(device.__file__).parent
CARDS = ("speaker",)
PARAMS = {"speaker": {"input_topic": "/speech"}}
ORIGINAL = (b"<TwoWayAudioChannel><enabled>false</enabled><audioCompressionType>G.711ulaw</audioCompressionType>"
            b"<audioInputType>LineIn</audioInputType><audioOutputType>LineOut</audioOutputType>"
            b"<speakerVolume>50</speakerVolume></TwoWayAudioChannel>")
SESSION = b'<TwoWayAudioSession xmlns="urn:device"><sessionId>1</sessionId></TwoWayAudioSession>'


def wait_for(condition):
    deadline = time.monotonic() + 4
    while not condition():
        if time.monotonic() >= deadline:
            raise AssertionError("audio progress timed out")
        time.sleep(.01)


class Camera(BaseHTTPRequestHandler):
    def log_message(self, *args):
        pass

    def reply(self, data):
        self.send_response(200)
        self.send_header("Content-Length", str(len(data)))
        self.end_headers()
        self.wfile.write(data)

    def authorized(self):
        if self.headers.get("Authorization", "").startswith("Digest "):
            return True
        self.send_response(401)
        self.send_header("WWW-Authenticate", 'Digest realm="test", nonce="local", qop="auth"')
        self.end_headers()
        return False

    def do_GET(self):
        if not self.authorized():
            return
        if self.path.endswith("/deviceInfo"):
            return self.reply(b"<DeviceInfo><model>HM-TD5767T-7/W</model></DeviceInfo>")
        if self.path.endswith("/capabilities"):
            return self.reply(b'<Caps><audioInputType opt="MicIn"/><audioOutputType opt="Speaker"/>'
                              b'<speakerVolume min="0" max="60"/></Caps>')
        if self.path == CHANNEL:
            return self.reply(self.server.profile)

    def do_PUT(self):
        if not self.authorized():
            return
        s = self.server
        if self.path == CHANNEL + "/audioData":
            s.headers_seen = self.headers
            self.reply(b"")
            while frame := self.rfile.read(160):
                s.frames.append(frame)
            return
        s.operations.append(self.path)
        if self.path == CHANNEL:
            s.profile = self.rfile.read(int(self.headers["Content-Length"]))
        elif self.path == CHANNEL + "/open":
            return self.reply(s.session)
        else:
            assert self.path == CHANNEL + "/close"
        self.reply(b"<ResponseStatus><statusCode>1</statusCode></ResponseStatus>")


class AudioTests(unittest.TestCase):
    def setUp(self):
        self.cfg = yaml.safe_load((DRIVER / "config.yaml").read_text(encoding="utf-8"))
        self.cfg.update(battery={"enabled": False}, gas_sensor={"enabled": False})
        self.nodes = Mock(is_pro=True, streams={}, rtsp_streams={}, state_output=[])
        self.core = self.nodes.core
        clean = {k: v for k, v in os.environ.items() if not k.startswith(("M20_", "AGENT_CORE_"))}
        env = patch.dict(os.environ, clean, clear=True)
        env.start()
        self.addCleanup(env.stop)

    def cards(self):
        with patch.object(device, "M20Nodes", return_value=self.nodes):
            plugins = device.build_plugins(self.cfg, "test", Mock())
        return {p.PREFIX: p for p in plugins if hasattr(p, "audio")}

    def test_opt_in_and_deployment(self):
        self.assertEqual({}, self.cards())
        service = yaml.safe_load((DRIVER / "deploy/service.yml").read_text())["deep-robotics-lynx-m20"]
        self.assertEqual("60s", service["stop_grace_period"])
        self.assertTrue(any(isinstance(v, dict) and v["target"] == "/run/secrets/hikvision" and v["read_only"]
                            for v in service["volumes"]))
        for card in CARDS:
            self.cfg.pop(card)
            self.assertEqual({}, self.cards())
            flag = f"M20_{card.upper()}_ENABLED"
            self.assertIn(flag, service["environment"])
            self.cfg[card] = {"enabled": True}
            with patch.dict(os.environ, {flag: "false"}):
                self.assertEqual({}, self.cards())
            self.nodes.is_pro = False
            self.assertEqual({}, self.cards())
            self.nodes.is_pro = True
            self.cfg[card]["enabled"] = False
            with patch.dict(os.environ, {flag: " TRUE "}):
                self.assertEqual([card], list(self.cards()))

    def test_remote_core_rejected_before_io_even_with_a_valid_ca(self):
        self.connect()
        with patch.dict(os.environ, AGENT_CORE_URL="https://core.test", AGENT_CORE_CA_CERT=requests.certs.where()):
            for name in CARDS:
                reply = self.call(name, "start", **PARAMS.get(name, {}))
                self.assertEqual("error", reply["state"])
                self.assertEqual("idle", self.call(name, "stop")["state"])
        self.assertFalse(self.server.operations)

    def test_transport_requires_exclusive_https_and_mounted_trust(self):
        cfg = self.cfg["audio"]["hikvision"]
        cfg.update(host="127.0.0.1", tls_server_name="device.test")
        transport = HikvisionTransport(cfg, capture="microphone" in CARDS, playback="speaker" in CARDS)
        with self.assertRaisesRegex(ValueError, "exclusive"):
            transport.open()
        with self.assertRaises(ValueError):
            audio.tls_settings(dict(cfg, tls_ca_file="/tmp/key"))
        with patch("pathlib.Path.open", return_value=io.BytesIO(b'{"username":"a","password":"b"}')):
            with transport._session() as session:
                adapter = session.get_adapter("https://127.0.0.1/")
                self.assertEqual("device.test", adapter.server_name)
                self.assertEqual(ssl.CERT_REQUIRED, adapter.device_context.verify_mode)
                self.assertEqual(cfg["tls_ca_file"], session.verify)
                self.assertFalse(session.trust_env)

    def connect(self):
        s = self.server = ThreadingHTTPServer(("127.0.0.1", 0), Camera)
        self.addCleanup(s.server_close)
        s.profile, s.session, s.operations = ORIGINAL, SESSION, []
        s.frames = []
        threading.Thread(target=s.serve_forever, args=(.03,), daemon=True).start()
        self.addCleanup(s.shutdown)
        modules = patch.dict(sys.modules, {"audio_msgs.msg": SimpleNamespace(AudioChunk=Mock)})
        modules.start()
        self.addCleanup(modules.stop)
        self.cfg["audio"]["hikvision"].update(host="127.0.0.1", exclusive=True)
        for name in CARDS:
            self.cfg[name]["enabled"] = True
        self.bundle = DriverBundle(list(self.cards().values()))
        self.addCleanup(self.bundle.stop_all)
        session_obj, = {c.audio for c in self.bundle.plugins}
        transport = session_obj.transport
        self.assertEqual(("microphone" in CARDS, "speaker" in CARDS), (transport.capture, transport.playback))

        def session():
            transport.base = f"http://127.0.0.1:{s.server_port}"
            client = requests.Session()
            client.trust_env = False
            client.auth = requests.auth.HTTPDigestAuth("offline", "test-only")
            return client

        transport._session = session
        return transport

    def call(self, name, action, **args):
        return self.bundle.dispatch(name, {"action": action, **args})

    def start(self, name):
        result = self.call(name, "start", **PARAMS.get(name, {}))
        self.assertIn(result["state"], ("running", "ready"), result)

    def test_stream_stop_and_restart(self):
        self.connect()
        s = self.server
        name, = CARDS
        for _ in range(2):
            s.operations.clear()
            self.start(name)
            self.start(name)
            self.progress(name)
            self.assertEqual("idle", self.call(name, "stop")["state"])
            self.assertEqual("idle", self.call(name, "stop")["state"])
            self.assertEqual([CHANNEL, CHANNEL + "/open", CHANNEL + "/close", CHANNEL], s.operations)
            self.assertEqual(ORIGINAL, s.profile)
            self.assertFalse(any(self.call(n, "info")["session_open"] for n in CARDS))

    def test_async_completion_waits_for_mcp_response(self):
        self.connect()
        name = CARDS[0]
        with patch.object(audio, "SYNC_WAIT", 0), patch.object(audio, "acp_notify", return_value=True) as send:
            action = self.call(name, "start", **PARAMS.get(name, {}))["action_id"]
            wait_for(lambda: self.call(name, "info")["state"] == "running")
            send.assert_not_called()
            self.bundle.action_response_sent(action)
            wait_for(lambda: self.call(name, "info").get("last_completion"))
            self.assertEqual((action, "completed"), send.call_args.args[:2])
            send.assert_called_once()

    def progress(self, name):
        receive = self.core.create_subscription.call_args.args[2]
        pcm = b"\x00\x10" * 320
        before = len(self.server.frames)
        receive(SimpleNamespace(format=audio.FORMAT, data=pcm))
        wait_for(lambda: audio.pcm_to_ulaw(pcm) in self.server.frames[before:])
        self.assertEqual("0", self.server.headers_seen["Content-Length"])
        self.assertNotIn("Transfer-Encoding", self.server.headers_seen)

    def test_unwired_and_stale_speaker_inputs(self):
        self.connect()
        with self.assertRaisesRegex(ValueError, "invalid Core audio"):
            CoreBridge(__file__).create_subscription(Mock, "bad", Mock(), 1)
        self.assertEqual("idle", self.call("speaker", "start")["state"])
        self.assertEqual("error", self.call("speaker", "start", input_topic="bad")["state"])
        self.assertEqual([], self.server.operations)
        self.start("speaker")
        old = self.core.create_subscription.call_args.args[2]
        self.call("speaker", "start", input_topic="/second")
        invalid = SimpleNamespace(format=audio.FORMAT, data=b"x")
        old(invalid)
        self.assertEqual(0, self.call("speaker", "info")["chunks_rejected"])
        self.core.create_subscription.call_args.args[2](invalid)
        self.assertEqual(1, self.call("speaker", "info")["chunks_rejected"])
        self.progress("speaker")

    def test_unconfirmed_profile_is_never_adopted(self):
        transport = self.connect()
        s = self.server
        approved = ORIGINAL.replace(b"LineIn", b"MicIn").replace(b"LineOut", b"Speaker")
        s.profile = approved
        with self.assertRaisesRegex(ValueError, "baseline"):
            transport.open()
        fields = {n.tag: n.text for n in ET.fromstring(approved)}
        transport.config["baseline_sha256"] = hashlib.sha256(json.dumps(fields, sort_keys=True).encode()).hexdigest()
        transport.open()
        s.profile = ORIGINAL
        for _ in range(2):
            with self.assertRaisesRegex(OSError, "restore"):
                transport.close()
        s.profile = approved
        transport.close()
        self.assertEqual([CHANNEL + "/open", CHANNEL + "/close"], s.operations)
        self.assertIsNone(transport.original)

    def test_invalid_open_rolls_back(self):
        transport = self.connect()
        self.server.session = SESSION.replace(b">1<", b"><")
        with self.assertRaises(OSError):
            transport.open()
        self.assertEqual(ORIGINAL, self.server.profile)
        self.assertEqual([CHANNEL, CHANNEL + "/open", CHANNEL + "/close", CHANNEL], self.server.operations)
        self.assertIsNone(transport.original)
