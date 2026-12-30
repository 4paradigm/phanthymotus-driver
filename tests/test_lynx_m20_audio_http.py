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

DRIVER = Path(device.__file__).parent
CARDS = {"microphone": ("two_way_audio", 90)}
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

    def chunks(self, chunk_size):
        for _ in range(1 if self.streams == 1 else 500):  # Reconnect after one half-chunk.
            time.sleep(.01)
            yield b"\xaf" * chunk_size

    def send(self, request, **kwargs):
        r = requests.Response()
        r.status_code, r.request, r.connection = 200, request, self
        path, data = request.path_url, b""
        if not request.headers.get("Authorization", "").startswith("Digest "):
            r.status_code = 401
            r.headers["WWW-Authenticate"] = 'Digest realm="test", nonce="local", qop="auth"'
        elif path.endswith("/audioData") and request.method == "GET":
            self.streams += 1
            r.headers["Content-Type"] = "audio/basic"
            r.iter_content = self.chunks
        elif request.method == "GET":
            data = {"/ISAPI/System/deviceInfo": b"<DeviceInfo><model>HM-TD5767T-7/W</model></DeviceInfo>",
                    hw.CHANNEL + "/capabilities": b'<Caps><audioInputType opt="MicIn"/><audioOutputType opt="Speaker"/></Caps>',
                    hw.CHANNEL: self.profile}[path]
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
        self.cam = Camera(profile=ORIGINAL, operations=[], streams=0)
        modules = {"audio_msgs.msg": Mock(AudioChunk=Mock),
                   "rclpy.serialization": Mock(serialize_message=str, deserialize_message=lambda b, cls: b)}
        clean = {k: v for k, v in os.environ.items() if not k.startswith(("M20_", "AGENT_CORE_"))}
        tmp = TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        self.key = Path(tmp.name) / "test.json"
        self.key.write_bytes(b'{"username":"u","password":"p"}')
        files = {".pem": requests.certs.where(), ".json": self.key}
        for p in (patch.dict(os.environ, clean, clear=True), patch.dict(sys.modules, modules),
                  patch.object(hw, "_mounted_file", lambda p: _mounted_file(files[Path(p).suffix])),
                  patch.object(requests.adapters.HTTPAdapter, "send", self.cam.send)):
            p.start()
            self.addCleanup(p.stop)
        with (patch.dict(self.cfg["audio"]["hikvision"], host="127.0.0.1", tls_server_name="device.test", exclusive=True),
              patch.dict(self.cfg, {name: {"enabled": True} for name in CARDS})):
            self.plugins = self.cards()
        self.bundle = DriverBundle(self.plugins)
        self.addCleanup(self.bundle.stop_all)
        self.session, = {p.audio for p in self.plugins.values()}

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
        result = self.call(name, "start")
        self.assertIn(result["state"], ("running", "ready"), result)

    def test_opt_in_and_deployment(self):
        self.assertFalse(self.cards())
        service = yaml.safe_load((DRIVER / "deploy/service.yml").read_text())["deep-robotics-lynx-m20"]
        self.assertEqual("30s", service["stop_grace_period"])
        mounts = [v["target"] for v in service["volumes"] if isinstance(v, dict) and v["read_only"]]
        self.assertIn("/run/secrets/hikvision", mounts)
        for name, (resource, timeout) in CARDS.items():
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

    def test_authorization_before_io(self):
        transport = self.session.transport
        with patch.dict(os.environ, AGENT_CORE_URL="https://core.test", AGENT_CORE_CA_CERT=requests.certs.where()):
            for name in CARDS:
                self.assertEqual("error", self.call(name, "start")["state"])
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
                action = self.call(name, "start")["action_id"]
            wait_for(lambda: self.call(name, "info")["state"] == "running")
            send.assert_not_called()
            self.bundle.action_response_sent(action)
            wait_for(lambda: self.call(name, "info").get("last_completion"))
            send.assert_called_once_with(action, "completed", ANY, name, retries=2, verify_hostname=True)

    def progress(self, name):
        publish = self.nodes.core.create_publisher.return_value.publish
        before = publish.call_count
        wait_for(lambda: publish.call_count > before)
        packet = publish.call_args.args[0]
        self.assertEqual(("audio/pcm-16k", b"\xfc\x0f" * 640), (packet.format, packet.data))

    def test_unconfirmed_profile_and_open_rollback(self):
        session, device_io = self.session, self.session.transport
        direction = next(iter(device_io.profiles))
        self.cam.profile = approved = ORIGINAL.replace(b"LineIn", b"MicIn").replace(b"LineOut", b"Speaker")
        self.assertRaisesRegex(ValueError, "baseline", device_io.open)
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

    def test_capture_and_stop_timeouts(self):
        self.cam.chunks = Mock(return_value=iter(()))
        with patch("deep_robotics.lynx_m20.microphone.FIRST_CHUNK_TIMEOUT", .01):
            self.assertEqual("first audio chunk timed out", self.call("microphone", "start")["last_error"])
        self.assertIsNone(self.call("microphone", "stop")["last_error"])

        def blocked(chunk_size):
            yield b"\xaf" * (chunk_size * 2)
            release.wait(2)
            raise OSError("terminal")
        self.cam.chunks = blocked
        card = self.plugins["microphone"]
        for failure_first in (True, False):
            release = threading.Event()
            self.start("microphone")
            worker = self.session._workers["rx"][0]
            with card.lock, patch("deep_robotics.lynx_m20.audio_session.WORKER_JOIN_TIMEOUT", .01):
                if failure_first:
                    release.set()
                    wait_for(lambda: self.session.info("rx")["state"] == "error" and not self.session._lifecycle.locked())
                result = card.stop(cancel_pending=False)
                self.assertEqual("idle" if failure_first else "error", result["state"])
                if not failure_first:
                    self.assertEqual("worker_stop_timeout", result["last_error"])
                    release.set()
                    wait_for(lambda: not worker.is_alive())

    def test_audio_epoch_and_expiration_reject_stale_packets(self):
        core, node, stop = bridge.CoreBridge(__file__), Mock(), Mock()
        with patch.object(core._context, "Queue", Queue):
            lane = core.create_publisher(str, "/mic", 4, ordered_audio=True)
        with core._lanes[0][4].publishing:
            self.assertFalse(lane.set_active(True))
        with patch.object(bridge.time, "monotonic", return_value=10):
            self.assertTrue(lane.set_active(True) and lane.publish("old"))
            self.assertTrue(lane.set_active(False) and not lane.publish("stopped"))
            self.assertTrue(lane.set_active(True) and lane.publish("expired"))
        modules = {"rclpy": Mock(), "rclpy.node": Mock(Node=Mock(return_value=node)), "rosidl_runtime_py.utilities": Mock()}
        stop.is_set.side_effect = [False, False, False, True]
        with (patch.dict(sys.modules, modules), patch("common.logsafe.install"),
              patch.object(time, "monotonic", return_value=10.201)):
            self.assertTrue(lane.publish("fresh"))
            bridge._publish_core("core.xml", 42, core._lanes, stop, Mock())
        node.create_publisher.return_value.publish.assert_called_once_with("fresh")
        self.assertEqual((1, 201), (lane.expired(), lane.max_wait_ms()))
