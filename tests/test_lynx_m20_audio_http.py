"""Exercise the Driver with synthetic responses at the Requests adapter boundary."""

import hashlib
import io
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
from urllib3.response import HTTPResponse
import yaml

from common.vendor_runtime import DriverBundle
from deep_robotics.lynx_m20 import audio_common as audio, device, hikvision_audio as hw
from deep_robotics.lynx_m20.speaker import AUDIO_EOF_MAGIC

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


class Camera:
    def __init__(self):
        self.profile, self.session, self.operations = ORIGINAL, SESSION, []
        self.frames = []

    def send(self, request, **kwargs):
        def reply(data=b""):
            r = requests.Response()
            r.status_code, r.request, r.connection = 200, request, self
            r.raw = HTTPResponse(body=io.BytesIO(data), preload_content=False)
            return r

        path = request.path_url
        if not request.headers.get("Authorization", "").startswith("Digest "):
            r = reply()
            r.status_code = 401
            r.headers["WWW-Authenticate"] = 'Digest realm="test", nonce="local", qop="auth"'
            return r
        if request.method == "GET":
            if path.endswith("/deviceInfo"):
                return reply(b"<DeviceInfo><model>HM-TD5767T-7/W</model></DeviceInfo>")
            if path.endswith("/capabilities"):
                return reply(b'<Caps><audioInputType opt="MicIn"/><audioOutputType opt="Speaker"/></Caps>')
            if path == hw.CHANNEL:
                return reply(self.profile)
        if path == hw.CHANNEL + "/audioData":
            self.headers = request.headers
            self.frames.extend(request.body)
            return reply()
        self.operations.append(path)
        if path == hw.CHANNEL:
            self.profile = request.body
        elif path.endswith("/open"):
            return reply(self.session)
        else:
            assert path.endswith("/close")
        return reply(b"<ResponseStatus><statusCode>1</statusCode></ResponseStatus>")


class AudioTests(unittest.TestCase):
    def setUp(self):
        self.cfg = yaml.safe_load((DRIVER / "config.yaml").read_text(encoding="utf-8"))
        self.cfg.update(battery={"enabled": False}, gas_sensor={"enabled": False})
        self.nodes = Mock(is_pro=True, streams={}, rtsp_streams={}, state_output=[])
        self.core = self.nodes.core
        self.cam = Camera()
        clean = {k: v for k, v in os.environ.items() if not k.startswith(("M20_", "AGENT_CORE_"))}
        for p in (patch.dict(os.environ, clean, clear=True),
                  patch.dict(sys.modules, {"audio_msgs.msg": SimpleNamespace(AudioChunk=Mock)}),
                  patch.object(hw, "credentials_from_config", return_value=("offline", "test-only")),
                  patch.object(requests.adapters.HTTPAdapter, "send", self.cam.send)):
            p.start()
            self.addCleanup(p.stop)

    def cards(self):
        with patch.object(device, "M20Nodes", return_value=self.nodes):
            plugins = device.build_plugins(self.cfg, "test", Mock())
        return {p.PREFIX: p for p in plugins if hasattr(p, "audio")}

    def connect(self):
        self.cfg["audio"]["hikvision"].update(host="127.0.0.1", tls_server_name="device.test", exclusive=True)
        for name in CARDS:
            self.cfg[name]["enabled"] = True
        self.bundle = DriverBundle(list(self.cards().values()))
        self.addCleanup(self.bundle.stop_all)
        session, = {p.audio for p in self.bundle.plugins}
        return session.transport

    def call(self, name, action, **args):
        return self.bundle.dispatch(name, {"action": action, **args})

    def start(self, name):
        result = self.call(name, "start", **PARAMS.get(name, {}))
        self.assertIn(result["state"], ("running", "ready"), result)

    def test_opt_in_and_deployment(self):
        self.assertEqual({}, self.cards())
        service = yaml.safe_load((DRIVER / "deploy/service.yml").read_text())["deep-robotics-lynx-m20"]
        self.assertEqual("60s", service["stop_grace_period"])
        self.assertTrue(any(isinstance(v, dict) and v["target"] == "/run/secrets/hikvision" and v["read_only"]
                            for v in service["volumes"]))
        for name in CARDS:
            self.cfg.pop(name)
            self.assertEqual({}, self.cards())
            flag = f"M20_{name.upper()}_ENABLED"
            self.assertIn(flag, service["environment"])
            with patch.dict(os.environ, {flag: " TRUE "}):
                self.assertEqual([name], list(self.cards()))
                self.nodes.is_pro = False
                self.assertEqual({}, self.cards())
                self.nodes.is_pro = True
            self.cfg[name] = {"enabled": True}
            with patch.dict(os.environ, {flag: "false"}):
                self.assertEqual({}, self.cards())
            self.cfg[name]["enabled"] = False

    def test_authorization_before_io(self):
        transport = self.connect()
        with patch.dict(os.environ, AGENT_CORE_URL="https://core.test", AGENT_CORE_CA_CERT=requests.certs.where()):
            for name in CARDS:
                self.assertEqual("error", self.call(name, "start", **PARAMS.get(name, {}))["state"])
        transport.config["exclusive"] = False
        with self.assertRaisesRegex(ValueError, "exclusive"):
            transport.open()
        self.assertFalse(self.cam.operations)
        with transport.session() as client:
            adapter = client.get_adapter("https://127.0.0.1/")
            self.assertEqual("device.test", adapter.server_name)
            self.assertEqual(ssl.CERT_REQUIRED, adapter.device_context.verify_mode)
            self.assertEqual(transport.config["tls_ca_file"], client.verify)
            self.assertFalse(client.trust_env)

    def test_stream_stop_and_restart(self):
        self.connect()
        name, = CARDS
        for _ in range(2):
            self.cam.operations.clear()
            self.start(name)
            self.start(name)
            self.progress(name)
            self.assertEqual("idle", self.call(name, "stop")["state"])
            self.assertEqual("idle", self.call(name, "stop")["state"])
            self.assertEqual([hw.CHANNEL, hw.CHANNEL+"/open", hw.CHANNEL+"/close", hw.CHANNEL], self.cam.operations)
            self.assertEqual(ORIGINAL, self.cam.profile)
            self.assertFalse(any(self.call(n, "info")["session_open"] for n in CARDS))

    def test_async_completion_waits_for_mcp_response(self):
        transport = self.connect()
        name = CARDS[0]
        release, begin = threading.Event(), transport.open
        with patch.object(audio, "SYNC_WAIT", 0), patch.object(audio, "acp_notify", return_value=True) as send:
            with patch.object(transport, "open", side_effect=lambda cancel: release.wait(2) and begin(cancel)):
                action = self.call(name, "start", **PARAMS.get(name, {}))["action_id"]
                release.set()
                wait_for(lambda: self.call(name, "info")["state"] == "running")
            send.assert_not_called()
            self.bundle.action_response_sent(action)
            wait_for(lambda: self.call(name, "info").get("last_completion"))
            self.assertEqual((action, "completed"), send.call_args.args[:2])
            send.assert_called_once()

    def progress(self, name):
        receive = self.core.create_subscription.call_args.args[2]
        before = len(self.cam.frames)
        receive(SimpleNamespace(format=audio.FORMAT, data=b"\x00\x10" * 320))
        wait_for(lambda: b"\xaf" * 160 in self.cam.frames[before:])
        self.assertEqual("0", self.cam.headers["Content-Length"])
        self.assertNotIn("Transfer-Encoding", self.cam.headers)

    def test_gain_eof_and_stale_input(self):
        self.connect()
        def speaker(action, **args):
            return self.call("speaker", action, **args)
        self.assertEqual("idle", speaker("start")["state"])
        self.assertEqual("error", speaker("start", input_topic="bad")["state"])
        self.assertFalse(self.cam.operations)
        self.start("speaker")
        old = self.core.create_subscription.call_args.args[2]
        speaker("start", input_topic="/new")
        receive = self.core.create_subscription.call_args.args[2]
        old(SimpleNamespace(format=audio.FORMAT, data=b"x"))
        receive(SimpleNamespace(format=audio.FORMAT, data=AUDIO_EOF_MAGIC))
        for value in (-1, 101, True):
            self.assertEqual("error", speaker("set_volume", volume=value)["state"])
        speaker("set_volume", volume=0)
        self.assertEqual(0, speaker("get_volume")["volume"])
        receive(SimpleNamespace(format=audio.FORMAT, data=b"\x00\x10" * 320))
        wait_for(lambda: speaker("info")["frames_written"] >= 1)
        self.assertEqual(1, speaker("info")["frames_written"])
        self.assertEqual(0, speaker("info")["chunks_rejected"])
        self.assertEqual({b"\xff" * 160}, set(self.cam.frames))
        speaker("set_volume", volume=100)
        self.progress("speaker")

    def test_unconfirmed_profile_is_never_adopted(self):
        transport = self.connect()
        approved = ORIGINAL.replace(b"LineIn", b"MicIn").replace(b"LineOut", b"Speaker")
        self.cam.profile = approved
        with self.assertRaisesRegex(ValueError, "baseline"):
            transport.open()
        fields = {n.tag: n.text for n in ET.fromstring(approved)}
        transport.config["baseline_sha256"] = hashlib.sha256(json.dumps(fields, sort_keys=True).encode()).hexdigest()
        transport.open()
        self.cam.profile = ORIGINAL
        with self.assertRaisesRegex(OSError, "restore"):
            transport.close()
        self.cam.profile = approved
        transport.close()
        self.assertEqual([hw.CHANNEL+"/open", hw.CHANNEL+"/close"], self.cam.operations)
        self.assertIsNone(transport.original)

    def test_invalid_open_rolls_back(self):
        transport = self.connect()
        self.cam.session = SESSION.replace(b">1<", b"><")
        with self.assertRaises(OSError):
            transport.open()
        self.assertEqual(ORIGINAL, self.cam.profile)
        self.assertEqual([hw.CHANNEL, hw.CHANNEL+"/open", hw.CHANNEL+"/close", hw.CHANNEL], self.cam.operations)
        self.assertIsNone(transport.original)
