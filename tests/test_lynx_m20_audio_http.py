"""M20 audio over a synthetic Digest camera and local Core IPC queues."""

import io
import os
from pathlib import Path
from queue import Queue
import ssl
import sys
import threading
import time
from types import SimpleNamespace
import unittest
from unittest.mock import ANY, Mock, patch

import requests
from urllib3.response import HTTPResponse
import yaml

from common.vendor_runtime import DriverBundle
from deep_robotics.lynx_m20 import audio_common as audio, device, domain_bridge as bridge, hikvision_audio as hw
from deep_robotics.lynx_m20.speaker import AUDIO_EOF_MAGIC

DRIVER = Path(device.__file__).parent
CARDS = {"speaker": (["mouth", "two_way_audio"], 120)}
PARAMS = {"speaker": {"input_topic": "/speech"}}
ORIGINAL = (b"<TwoWayAudioChannel><enabled>false</enabled><audioCompressionType>G.711ulaw</audioCompressionType>"
            b"<audioInputType>LineIn</audioInputType><audioOutputType>LineOut</audioOutputType>"
            b"<speakerVolume>50</speakerVolume></TwoWayAudioChannel>")


def wait_for(condition):
    deadline = time.monotonic() + 4
    while not condition():
        if time.monotonic() >= deadline:
            raise AssertionError("audio progress timed out")
        time.sleep(.01)


class Camera(SimpleNamespace):
    session = b'<TwoWayAudioSession xmlns="urn:device"><sessionId>1</sessionId></TwoWayAudioSession>'

    def send(self, request, **kwargs):
        r = requests.Response()
        r.status_code, r.request, r.connection = 200, request, self
        path, data = request.path_url, b""
        if not request.headers.get("Authorization", "").startswith("Digest "):
            r.status_code = 401
            r.headers["WWW-Authenticate"] = 'Digest realm="test", nonce="local", qop="auth"'
        elif request.method == "GET":
            data = {"/ISAPI/System/deviceInfo": b"<DeviceInfo><model>HM-TD5767T-7/W</model></DeviceInfo>",
                    hw.CHANNEL + "/capabilities": b'<Caps><audioInputType opt="MicIn"/><audioOutputType opt="Speaker"/></Caps>',
                    hw.CHANNEL: self.profile}[path]
        elif path == hw.CHANNEL + "/audioData":
            self.framing = request.headers["Content-Length"], request.headers.get("Transfer-Encoding")
            self.frames.extend(request.body)
        else:
            self.operations.append(path)
            if path == hw.CHANNEL:
                self.profile = request.body
            data = self.session if path.endswith("/open") else b"<ResponseStatus><statusCode>1</statusCode></ResponseStatus>"
        r.raw = HTTPResponse(body=io.BytesIO(data), preload_content=False)
        return r


class AudioTests(unittest.TestCase):
    def setUp(self):
        self.cfg = yaml.safe_load((DRIVER / "config.yaml").read_text(encoding="utf-8"))
        self.cfg.update(battery={"enabled": False}, gas_sensor={"enabled": False})
        self.nodes = Mock(is_pro=True, streams={}, rtsp_streams={}, state_output=[])
        self.cam = Camera(profile=ORIGINAL, operations=[], frames=[])
        modules = {"audio_msgs.msg": Mock(AudioChunk=Mock),
                   "rclpy.serialization": Mock(serialize_message=str, deserialize_message=lambda b, cls: b)}
        clean = {k: v for k, v in os.environ.items() if not k.startswith(("M20_", "AGENT_CORE_"))}
        clean.update(M20_AUDIO_HOST=" ", M20_AUDIO_TLS_SERVER_NAME="", M20_AUDIO_BASELINE_SHA256=" ")
        files = {".pem": Path(requests.certs.where()).read_bytes(), ".json": b'{"username":"u","password":"p"}'}
        for p in (patch.dict(os.environ, clean, clear=True), patch.dict(sys.modules, modules),
                  patch.object(hw, "_mounted_file", side_effect=lambda p: io.BytesIO(files[Path(p).suffix])),
                  patch.object(requests.adapters.HTTPAdapter, "send", self.cam.send)):
            p.start()
            self.addCleanup(p.stop)

    def cards(self):
        with patch.object(device, "M20Nodes", return_value=self.nodes):
            return {p.PREFIX: p for p in device.build_plugins(self.cfg, "test", Mock()) if hasattr(p, "audio")}

    def connect(self):
        self.cfg["audio"]["hikvision"].update(host="127.0.0.1", tls_server_name="device.test", exclusive=True)
        self.cfg.update({name: {"enabled": True} for name in CARDS})
        self.bundle = DriverBundle(self.cards())
        self.addCleanup(self.bundle.stop_all)
        session, = {p.audio for p in self.bundle.plugins}
        return session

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
        for name, (resource, timeout) in CARDS.items():
            self.cfg.pop(name)
            self.assertEqual({}, self.cards())
            flag = f"M20_{name.upper()}_ENABLED"
            self.assertIn(flag, service["environment"])
            with patch.dict(os.environ, {flag: " TRUE "}):
                schema = self.cards()[name].get_tool()["inputSchema"]
                self.assertEqual(resource, schema["x-resource"])
                self.assertEqual({"actions": ["start", "stop"], "timeout": timeout}, schema["x-completion"])
                with patch.object(self.nodes, "is_pro", False), self.assertLogs(device.__name__, "WARNING"):
                    self.assertFalse(self.cards())
            with patch.dict(self.cfg, {name: {"enabled": True}}), patch.dict(os.environ, {flag: "false"}):
                self.assertFalse(self.cards())

    def test_authorization_before_io(self):
        transport = self.connect().transport
        with patch.dict(os.environ, AGENT_CORE_URL="https://core.test", AGENT_CORE_CA_CERT=requests.certs.where()):
            for name in CARDS:
                self.assertEqual("error", self.call(name, "start", **PARAMS.get(name, {}))["state"])
        transport.config["exclusive"] = False
        self.assertRaisesRegex(ValueError, "exclusive", transport.open)
        self.assertFalse(self.cam.operations)
        with transport.session() as client:
            adapter = client.get_adapter("https://127.0.0.1/")
            self.assertEqual(("device.test", ssl.CERT_REQUIRED), (adapter.server_name, adapter.device_context.verify_mode))
            self.assertTrue(client.verify and not client.trust_env)

    def test_stream_stop_and_restart(self):
        self.connect()
        name, = CARDS
        for _ in range(2):
            self.cam.operations.clear()
            for _ in range(2):
                self.start(name)
            self.progress(name)
            self.assertEqual(["idle", "idle"], [self.call(name, "stop")["state"] for _ in range(2)])
            self.assertEqual([hw.CHANNEL, hw.CHANNEL+"/open", hw.CHANNEL+"/close", hw.CHANNEL], self.cam.operations)
            self.assertEqual(ORIGINAL, self.cam.profile)
            self.assertFalse(any(self.call(n, "info")["session_open"] for n in CARDS))

    def test_async_completion_waits_for_mcp_response(self):
        transport = self.connect().transport
        name, release, begin = next(iter(CARDS)), threading.Event(), transport.open
        with (patch.object(audio, "SYNC_WAIT", 0), patch.object(audio, "acp_notify", return_value=True) as send,
              patch.object(transport, "open", side_effect=lambda cancel: release.wait(2) and begin(cancel))):
            action = self.call(name, "start", **PARAMS.get(name, {}))["action_id"]
            release.set()
            wait_for(lambda: self.call(name, "info")["state"] == "running")
            send.assert_not_called()
            self.bundle.action_response_sent(action)
            wait_for(lambda: self.call(name, "info").get("last_completion"))
            send.assert_called_once_with(action, "completed", ANY, name, retries=2, verify_hostname=True)

    def progress(self, name):
        receive = self.nodes.core.create_subscription.call_args.args[2]
        before = len(self.cam.frames)
        edges = (0, 1, -1, 123, 124, 379, 380, 891, 892, 1915, 1916, 3963, 3964,
                 8059, 8060, 16251, 16252, 32767, -32768, -16252)
        pcm = b"".join(x.to_bytes(2, "little", signed=True) * 2 for x in edges)
        ulaw = bytes.fromhex("ff ff 7f f0 ef e0 df d0 cf c0 bf b0 af a0 9f 90 8f 80 00 0f")
        receive(Mock(format=audio.FORMAT, data=pcm * 8))
        wait_for(lambda: ulaw * 8 in self.cam.frames[before:])
        self.assertEqual(("0", None), self.cam.framing)

    @patch.dict(os.environ, M20_AUDIO_SPEAKER_VOLUME=" ")
    def test_gain_eof_and_stale_input(self):
        self.connect()
        self.assertEqual("idle", self.call("speaker", "start")["state"])
        self.assertEqual("error", self.call("speaker", "start", input_topic="bad")["state"])
        self.assertFalse(self.cam.operations)
        self.start("speaker")
        old = self.nodes.core.create_subscription.call_args.args[2]
        self.call("speaker", "start", input_topic="/new")
        receive = self.nodes.core.create_subscription.call_args.args[2]
        old(Mock(format=audio.FORMAT, data=b"x"))
        receive(Mock(format=audio.FORMAT, data=AUDIO_EOF_MAGIC))
        for value in (-1, 101, True):
            self.assertEqual("error", self.call("speaker", "set_volume", volume=value)["state"])
        self.call("speaker", "set_volume", volume=0)
        self.assertEqual(0, self.call("speaker", "get_volume")["volume"])
        receive(Mock(format=audio.FORMAT, data=b"\x00\x10" * 320))
        wait_for(lambda: self.call("speaker", "info")["frames_written"] >= 1)
        self.assertEqual(0, self.call("speaker", "info")["chunks_rejected"])
        self.assertEqual({b"\xff" * 160}, set(self.cam.frames))
        self.call("speaker", "set_volume", volume=100)
        self.progress("speaker")

    def test_unconfirmed_profile_and_open_rollback(self):
        session = self.connect()
        device_io = session.transport
        direction = next(iter(device_io.profiles))
        self.cam.profile = approved = ORIGINAL.replace(b"LineIn", b"MicIn").replace(b"LineOut", b"Speaker")
        self.assertRaisesRegex(ValueError, "baseline", device_io.open)
        # Digest of the five synthetic fields above.
        device_io.config["baseline_sha256"] = "8bb6f7b3ff2b551841fa97b9977344ef55e9eec1609b824c8c72685169b47edb"
        self.cam.session = self.cam.session.replace(b">1<", b"><")
        with patch.object(device_io, "close", side_effect=OSError):
            self.assertRaises(OSError, session.start, direction, Mock())
        self.assertEqual("open_rollback_unconfirmed", session.info(direction)["session_error"])
        self.cam.profile = ORIGINAL
        self.assertTrue(session.stop(direction)["session_open"])
        self.cam.profile = approved
        session.request_cleanup_retry()
        self.assertFalse(session.stop(direction)["session_open"])
        self.assertEqual([hw.CHANNEL+"/open", hw.CHANNEL+"/close"], self.cam.operations)

    def test_subscription_generation_age_and_unknown_removal(self):
        core, received = bridge.CoreBridge(__file__), []
        with patch.object(core._context, "Queue", Queue):
            core.prepare_audio_input()
        core._worker = Mock()
        core._replies.put(("subscribe", 1, True))
        token = core.create_subscription(Mock, "/play", received.append, 4)
        core._audio_in.get = Mock(side_effect=[(0, 10.2, "old"), (token, 10, "expired"), (token, 10.2, "fresh"), EOFError])
        with patch.object(time, "monotonic", return_value=10.201):
            core._receive_audio()
        self.assertEqual((["fresh"], 2), (received, core.audio_in_dropped()))
        core._replies.put(None)
        self.assertRaisesRegex(RuntimeError, "restart", core.destroy_subscription, token)
        self.assertTrue(core.audio_subscription_fault())
        self.assertRaisesRegex(RuntimeError, "restart", core.create_subscription, Mock, "/new", received.append, 4)
