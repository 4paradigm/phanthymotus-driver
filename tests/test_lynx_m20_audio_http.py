import io
import os
import struct
import sys
import threading
import time
import unittest
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path
from queue import Queue
from tempfile import TemporaryDirectory
from types import SimpleNamespace
from unittest.mock import Mock, patch

import requests
import yaml
from urllib3.response import HTTPResponse

from common.vendor_runtime import DriverBundle
from deep_robotics.lynx_m20 import audio_common as audio, device, domain_bridge as bridge, hikvision_audio as hw
from deep_robotics.lynx_m20.hikvision_audio import _mounted_file
from deep_robotics.lynx_m20.hikvision_capture import ulaw_to_pcm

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
        assert request.url.startswith("https://127.0.0.1/")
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
                if self.profile == ORIGINAL and self.lose_restore_ack:
                    raise requests.ReadTimeout
            data = self.session if path.endswith("/open") else b"<ResponseStatus><statusCode>1</statusCode></ResponseStatus>"
            if path.endswith("/open"):
                self.on_open()
        r.raw = HTTPResponse(body=io.BytesIO(data), preload_content=False)
        return r


class CaptureTests(unittest.TestCase):
    def test_ulaw_to_pcm(self):
        frame = b"\xff" * 154 + bytes.fromhex("7f fe 7e 80 00 af")
        expected = (0, 4, 8, 0, -8, 16058, 32124, 0, -32124, -14016, 4092, 4092)
        self.assertEqual((0,) * 308 + expected, struct.unpack("<320h", ulaw_to_pcm(frame)))
        for invalid in (frame[:-1], frame + b"\xff"):
            self.assertRaises(ValueError, ulaw_to_pcm, invalid)


class AudioTests(unittest.TestCase):
    def setUp(self):
        self.cfg = yaml.safe_load((DRIVER / "config.yaml").read_text(encoding="utf-8"))
        self.cfg.update(battery={"enabled": False}, gas_sensor={"enabled": False})
        self.nodes = Mock(is_pro=True, streams={})
        self.cam = Camera(profile=ORIGINAL, operations=[], streams=0, on_open=Mock(), lose_restore_ack=False)
        modules = {"audio_msgs.msg": Mock(AudioChunk=lambda: Mock(**{"header.stamp": SimpleNamespace(sec=0, nanosec=0)})),
                   "rclpy.serialization": Mock(serialize_message=str, deserialize_message=lambda b, cls: b)}
        clean = {k: v for k, v in os.environ.items() if not k.startswith(("M20_", "AGENT_CORE_"))}
        clean.update(M20_AUDIO_HOST=" ", M20_AUDIO_TLS_SERVER_NAME="", M20_AUDIO_BASELINE_SHA256=" ")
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
        with (patch.dict(self.cfg["audio"]["hikvision"], host="127.0.0.1", tls_server_name="device.test", exclusive=True,
                         baseline_sha256="122a2fc347320d55acbdec1d7354afd9a25e8742321f0c32d663b2ae06d739d9"),
              patch.dict(self.cfg, {name: {"enabled": True} for name in CARDS})):
            self.plugins = self.cards()
        self.bundle = DriverBundle(self.plugins)
        self.addCleanup(self.bundle.stop_all)
        self.session, = {p.audio for p in self.plugins.values()}
        self.name, self.direction = next(iter(CARDS)), next(iter(self.session.transport.profiles))

    def cards(self):
        with patch.object(device, "M20Nodes", return_value=self.nodes):
            return {p.PREFIX: p for p in device.build_plugins(self.cfg, "test", Mock()) if hasattr(p, "audio")}

    def test_mounted_secrets(self):
        self.assertRaises(ValueError, hw.credentials_from_config, {"credential_file": "/tmp"}, open_secret=_mounted_file)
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

    def test_opt_in_and_ports(self):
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

    def test_local_completion_contract(self):
        for origin in ("http://127.0.0.1:15678", "https://localhost", "https://[::1]"):
            with patch.dict(os.environ, AGENT_CORE_URL=origin), patch("urllib.request.urlopen") as post:
                self.assertIsNone(audio._callback_error())
                self.assertTrue(audio.acp_notify("test", "completed", {}, self.name, verify_hostname=True))
                self.assertEqual(origin + "/api/acp/complete", post.call_args.args[0].full_url)
        for origin in ("http://127.0.0.2", "https://localhost@remote", "https://[::1]bad"):
            with patch.dict(os.environ, AGENT_CORE_URL=origin):
                self.assertTrue(audio._callback_error())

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

    def test_stop_during_open_waits_for_mcp_response(self):
        with patch.object(audio, "SYNC_WAIT", 0), patch.object(audio, "acp_notify", return_value=True) as send:
            self.cam.on_open = lambda: self.bundle.action_response_sent(self.call(self.name, "stop")["action_id"])
            action = self.call(self.name, "start")["action_id"]
            wait_for(lambda: send.called)
            self.assertEqual("completed", send.call_args.args[1])
            self.bundle.action_response_sent(action)
            wait_for(lambda: send.call_count == 2)
            self.assertEqual((action, "cancelled"), send.call_args.args[:2])
            self.assertTrue(send.call_args.kwargs["verify_hostname"])
            self.assertEqual(ORIGINAL, self.cam.profile)

    def test_foreign_profile_blocks_restore(self):
        self.start(self.name)
        self.cam.profile = self.cam.profile.replace(b">50<", b">17<")
        self.assertEqual("error", self.call(self.name, "stop")["state"])
        self.assertEqual(1, self.cam.operations.count(hw.CHANNEL))
        self.cam.profile = ORIGINAL
        self.assertEqual("idle", self.call(self.name, "stop")["state"])

    def progress(self, name):
        publish = self.nodes.core.create_publisher.return_value.publish
        wait_for(lambda before=publish.call_count: publish.call_count > before)
        packet = publish.call_args.args[0]
        self.assertEqual((0, 0), (packet.header.stamp.sec, packet.header.stamp.nanosec))
        self.assertEqual(("audio/pcm-16k", b"\xfc\x0f" * 640), (packet.format, packet.data))

    def test_unconfirmed_profile_and_open_rollback(self):
        self.cam.profile = ORIGINAL.replace(b"LineIn", b"MicIn")
        self.assertRaisesRegex(ValueError, "baseline", self.session.transport.open)
        self.cam.profile = ORIGINAL
        self.cam.lose_restore_ack, self.cam.session = True, b"<TwoWayAudioSession><sessionId/></TwoWayAudioSession>"
        self.assertRaises(OSError, self.session.start, self.direction, Mock())
        self.assertEqual("open_rollback_unconfirmed", self.session.info(self.direction)["session_error"])
        self.assertFalse(self.session.stop(self.direction)["session_open"])
        self.assertEqual(2, self.cam.operations.count(hw.CHANNEL))

    def test_driver_stop_during_first_packet_wait_joins_once(self):
        release = threading.Event()
        self.addCleanup(release.set)
        with (ThreadPoolExecutor(1) as pool, patch("deep_robotics.lynx_m20.audio_session.WORKER_JOIN_TIMEOUT", .05),
              patch("deep_robotics.lynx_m20.hikvision_capture.capture", side_effect=lambda *_: release.wait(3)) as stream,
              patch.object(self.session, "stop", wraps=self.session.stop) as stop):
            start = pool.submit(self.call, "microphone", "start")
            wait_for(lambda: stream.called)
            self.assertEqual("worker_stop_timeout", self.plugins["microphone"].stop()["last_error"])
            stop.assert_called_once_with("rx")
            self.assertEqual("Driver is stopping", start.result()["error"])

    def test_capture_timeout(self):
        self.cam.chunks = Mock(return_value=iter(()))
        with patch("deep_robotics.lynx_m20.microphone.FIRST_CHUNK_TIMEOUT", 0):
            self.assertEqual("first audio chunk timed out", self.call("microphone", "start")["last_error"])
        self.assertIsNone(self.call("microphone", "stop")["last_error"])

    def test_publish_lock_timeout_and_stale_packets(self):
        core, node, stop = bridge.CoreBridge(__file__), Mock(), Mock()
        with patch.object(core._context, "Queue", Queue):
            lane = self.plugins["microphone"].publisher = core.create_publisher(str, "/mic", 4, ordered_audio=True)
        with core._lanes[0][4].publishing:
            self.assertEqual("core_publication_unconfirmed", self.call("microphone", "start")["last_error"])
            self.assertGreater(lane.max_lock_wait_ms(), 0)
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
