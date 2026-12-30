import io
import os
import sys
import threading
import time
import unittest
from pathlib import Path
from queue import Queue
from tempfile import TemporaryDirectory
from types import SimpleNamespace
from unittest.mock import ANY, Mock, patch

import requests
import yaml
from urllib3.response import HTTPResponse

from common.vendor_runtime import DriverBundle
from deep_robotics.lynx_m20 import audio_common as audio, device, domain_bridge as bridge, hikvision_audio as hw
from deep_robotics.lynx_m20.hikvision_audio import _mounted_file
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
                if self.profile == ORIGINAL and getattr(self, "lose_restore_ack", False):
                    raise requests.ReadTimeout
            data = self.session if path.endswith("/open") else b"<ResponseStatus><statusCode>1</statusCode></ResponseStatus>"
        r.raw = HTTPResponse(body=io.BytesIO(data), preload_content=False)
        return r


class AudioTests(unittest.TestCase):
    def setUp(self):
        self.cfg = yaml.safe_load((DRIVER / "config.yaml").read_text(encoding="utf-8"))
        self.cfg.update(battery={"enabled": False}, gas_sensor={"enabled": False})
        self.nodes = Mock(is_pro=True, streams={}, **{"core.destroy_subscription.return_value": True})
        self.cam = Camera(profile=ORIGINAL, operations=[], frames=[])
        modules = {"audio_msgs.msg": Mock(AudioChunk=Mock),
                   "rclpy.serialization": Mock(serialize_message=str, deserialize_message=lambda b, cls: b)}
        clean = {k: v for k, v in os.environ.items() if not k.startswith(("M20_", "AGENT_CORE_"))}
        clean.update(M20_AUDIO_HOST=" ", M20_AUDIO_TLS_SERVER_NAME="", M20_AUDIO_BASELINE_SHA256=" ")
        tmp = TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        self.key = Path(tmp.name) / "test.json"
        self.key.write_bytes(b'{"username":"u","password":"p"}')
        files = {".pem": requests.certs.where(), ".json": self.key}
        for p in (patch.dict(os.environ, {**clean, "M20_AUDIO_SPEAKER_VOLUME": " "}, clear=True), patch.dict(sys.modules, modules),
                  patch.object(hw, "_mounted_file", lambda p: _mounted_file(files[Path(p).suffix])),
                  patch.object(requests.adapters.HTTPAdapter, "send", self.cam.send)):
            p.start()
            self.addCleanup(p.stop)
        with (patch.dict(self.cfg["audio"]["hikvision"], host="127.0.0.1", tls_server_name="device.test", exclusive=True,
                         baseline_sha256="122a2fc347320d55acbdec1d7354afd9a25e8742321f0c32d663b2ae06d739d9"),
              patch.dict(self.cfg, {name: {"enabled": True} for name in CARDS})):
            self.plugins = self.cards()
        self.bundle = DriverBundle(self.plugins)
        self.addCleanup(self.bundle.stop_all)
        self.session, = {p.audio for p in self.plugins.values()}
        self.direction = next(iter(self.session.transport.profiles))

    def cards(self):
        with patch.object(device, "M20Nodes", return_value=self.nodes):
            return {p.PREFIX: p for p in device.build_plugins(self.cfg, "test", Mock()) if hasattr(p, "audio")}

    def test_mounted_secrets(self):
        self.assertRaises(ValueError, hw.credentials_from_config, {"credential_file": "/tmp/key"})
        for raw in (b"[]", b'{"username":1,"password":"p"}'):
            self.key.write_bytes(raw)
            self.assertRaises(ValueError, hw.credentials_from_config, {}, open_secret=hw._mounted_file)
        self.key.write_bytes(Path(requests.certs.where()).read_bytes().ljust(1_048_577))
        self.assertRaisesRegex(ValueError, "certificate", hw.DeviceTLSAdapter, "device.test", str(self.key))
        if hasattr(os, "mkfifo"):
            link, fifo = self.key.with_suffix(".link"), self.key.with_suffix(".fifo")
            link.symlink_to(self.key)
            os.mkfifo(fifo)
            for path in (link, fifo):
                with self.assertRaisesRegex(ValueError, "regular file"):
                    hw.credentials_from_config({}, open_secret=lambda _: _mounted_file(path))

    def call(self, name, action, **args):
        return self.bundle.dispatch(name, {"action": action, **args})

    def start(self, name):
        result = self.call(name, "start", **PARAMS.get(name, {}))
        self.assertIn(result["state"], ("running", "ready"), result)

    def test_opt_in_and_deployment(self):
        self.assertFalse(self.cards())
        service = yaml.safe_load((DRIVER / "deploy/service.yml").read_text())["deep-robotics-lynx-m20"]
        self.assertEqual("30s", service["stop_grace_period"])
        mounts = [v["target"] for v in service["volumes"] if isinstance(v, dict) and v["read_only"]]
        self.assertIn("/run/secrets/hikvision", mounts)
        for name, (resource, timeout) in CARDS.items():
            self.assertFalse(audio.card_enabled({name: "true"}, name))
            self.cfg.pop(name)
            self.assertEqual({}, self.cards())
            flag = f"M20_{name.upper()}_ENABLED"
            with patch.dict(os.environ, {flag: " TRUE "}):
                schema = self.cards()[name].get_tool()["inputSchema"]
                self.assertEqual(resource, schema["x-resource"])
                self.assertEqual({"actions": ["start", "stop"], "timeout": timeout}, schema["x-completion"])
                with patch.object(self.nodes, "is_pro", False), self.assertLogs(device.__name__, "WARNING"):
                    self.assertFalse(self.cards())
            with patch.dict(self.cfg, {name: {"enabled": True}}), patch.dict(os.environ, {flag: "false"}):
                self.assertFalse(self.cards())
        self.nodes.core.prepare_audio_input.side_effect = RuntimeError
        with patch.dict(os.environ, M20_SPEAKER_ENABLED="true"):
            self.assertIn("playback input unavailable", self.cards()["speaker"].config_error)

    def test_authorization_before_io(self):
        transport = self.session.transport
        with patch.dict(os.environ, AGENT_CORE_URL="https://core.test", AGENT_CORE_CA_CERT=requests.certs.where()):
            for name in CARDS:
                self.assertEqual("error", self.call(name, "start", **PARAMS.get(name, {}))["state"])
        transport.config["exclusive"] = False
        self.assertRaisesRegex(ValueError, "exclusive", transport.open)
        self.assertFalse(self.cam.operations)
        with transport.session() as client:
            adapter = client.get_adapter("https://127.0.0.1/")
            for verify, cert in ((False, None), (True, "other")):
                self.assertRaises(ValueError, adapter.cert_verify, Mock(), "https://test", verify, cert)
            request = requests.Request("GET", "https://127.0.0.1/").prepare()
            _, opts = adapter.build_connection_pool_key_attributes(request, True)
            self.assertEqual(("device.test",) * 2, (opts["server_hostname"], opts["assert_hostname"]))
            self.assertIs(adapter.device_context, opts["ssl_context"])
            self.assertTrue(client.verify and not client.trust_env)

    def test_stream_stop_and_restart(self):
        self.cam.lose_restore_ack = True
        name, = CARDS
        for _ in range(2):
            self.cam.operations.clear()
            for _ in range(2):
                self.start(name)
            self.progress(name)
            self.assertEqual(["idle", "idle"], [self.call(name, "stop")["state"] for _ in range(2)])
            self.assertEqual([hw.CHANNEL, hw.CHANNEL+"/open", hw.CHANNEL+"/close", hw.CHANNEL], self.cam.operations)
            self.assertEqual(ORIGINAL, self.cam.profile)

    def test_async_completion_waits_for_mcp_response(self):
        name = next(iter(CARDS))
        with patch.object(audio, "SYNC_WAIT", 0), patch.object(audio, "acp_notify", return_value=True) as send:
            with self.plugins[name].lock:
                action = self.call(name, "start", **PARAMS.get(name, {}))["action_id"]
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

    def test_gain_eof_and_stale_input(self):
        queue = self.plugins["speaker"]._output
        queue.offer(bytes(40 * 640))
        queue.offer(bytes(640))
        with patch.object(time, "monotonic", return_value=float("inf")):
            self.assertIsNone(queue._frame())
        self.assertEqual((41, 40), (queue.info()["frames_dropped"], queue.info()["frames_expired"]))
        self.assertEqual("idle", self.call("speaker", "start")["state"])
        self.assertEqual("error", self.call("speaker", "start", input_topic="bad")["state"])
        self.start("speaker")
        old = self.nodes.core.create_subscription.call_args.args[2]
        self.call("speaker", "start", input_topic="/new")
        receive = self.nodes.core.create_subscription.call_args.args[2]
        old(Mock(format=audio.FORMAT, data=b"x"))
        receive(Mock(format=audio.FORMAT, data=AUDIO_EOF_MAGIC))
        self.assertEqual({"state": "ready", "volume": 0}, self.call("speaker", "set_volume", volume=0))
        receive(Mock(format=audio.FORMAT, data=b"\x00\x10" * 320))
        wait_for(lambda: self.call("speaker", "info")["frames_written"] >= 1)
        self.assertEqual(0, self.call("speaker", "info")["chunks_rejected"])
        self.assertEqual({b"\xff" * 160}, set(self.cam.frames))

    def test_unconfirmed_profile_and_open_rollback(self):
        self.cam.profile = ORIGINAL.replace(b"LineIn", b"MicIn")
        self.assertRaisesRegex(ValueError, "baseline", self.session.transport.open)
        self.cam.profile, self.cam.session = ORIGINAL, b"<TwoWayAudioSession><sessionId/></TwoWayAudioSession>"
        self.cam.lose_restore_ack = True
        self.assertRaises(OSError, self.session.start, self.direction, Mock())
        self.assertEqual("open_rollback_unconfirmed", self.session.info(self.direction)["session_error"])
        self.assertFalse(self.session.stop(self.direction)["session_open"])
        self.assertEqual(2, self.cam.operations.count(hw.CHANNEL))

    def test_worker_stop_timeout(self):
        release = threading.Event()
        self.addCleanup(release.set)
        blocked = Mock(side_effect=lambda *_: release.wait(2))
        self.session.start(self.direction, blocked)
        wait_for(lambda: blocked.called)
        with patch("deep_robotics.lynx_m20.audio_session.WORKER_JOIN_TIMEOUT", .01):
            self.assertEqual("worker_stop_timeout", self.session.stop(self.direction)["last_error"])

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
        self.nodes.core, self.plugins["speaker"].subscription = core, token
        for action in ("stop", "stop", "info"):
            self.assertEqual("error", self.call("speaker", action)["state"])
        self.assertRaisesRegex(RuntimeError, "restart", core.create_subscription, Mock, "/new", received.append, 4)
