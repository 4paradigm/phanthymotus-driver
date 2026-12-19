"""Thermal lane contracts and coexistence with the visible lane on one HIKMICRO device."""
import importlib.util
import os
import sys
import threading
import time
import unittest
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import Mock, patch

import yaml

DRIVER = Path(__file__).resolve().parents[1] / "deep_robotics/lynx_m20"
sys.path.insert(0, str(DRIVER))
from hikvision_camera import Camera
from hikvision_video import video_settings
from thermal_camera import build, camera_config

JPEG = bytes.fromhex("ffd8ffc0000b080002000301011100ffd9")
IMAGE = yaml.safe_load((DRIVER / "config.yaml").read_text(encoding="utf-8"))


def m20_device():
    # Other drivers' tests leave their own top-level `device` in sys.modules.
    spec = importlib.util.spec_from_file_location("lynx_m20_thermal_device", DRIVER / "device.py")
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


def lane(name, rtsp, snapshot):
    client = Mock()
    client.credentials.return_value = ("synthetic-user", "synthetic-password")
    client.request.return_value = JPEG
    cfg = {"enabled": True, "host": "127.0.0.1", "rtsp_channel_id": rtsp,
           "snapshot_channel_id": snapshot, "allow_insecure_rtsp": True}
    card = Camera(None, "test", name, cfg, client)
    card.pub = Mock()
    card._message = lambda frame: frame
    return card


class Stream:
    """Synthetic decoder recording which RTSP channel each lane opened."""
    opened = []

    def __init__(self, cfg, credentials):
        self.channel = cfg["rtsp_channel_id"]
        Stream.opened.append(self.channel)
        self.closed = threading.Event()
        self.frames = self.overwritten = 0

    def next_frame(self):
        if self.closed.wait(.005):
            return None
        self.frames += 1
        return JPEG, time.monotonic()

    def close(self):
        self.closed.set()


def wait_frames(card, count=3):
    deadline = time.monotonic() + 2
    while card.info()["frames"] < count and time.monotonic() < deadline:
        time.sleep(.01)
    return card.info()["frames"]


class ThermalConfigTests(unittest.TestCase):
    def test_image_defaults_are_disabled_thermal_lane(self):
        defaults = IMAGE["thermal_camera"]
        self.assertIs(False, defaults["enabled"])
        self.assertIs(False, defaults["allow_insecure_rtsp"])
        self.assertIs(False, defaults["allow_plain_http"])
        self.assertIsNone(defaults["tls_server_name"])
        self.assertEqual((202, 201), (defaults["rtsp_channel_id"], defaults["snapshot_channel_id"]))
        self.assertEqual("https", defaults["scheme"])
        self.assertEqual("/run/secrets/m20_hikvision.json", defaults["credential_file"])
        self.assertEqual("/run/secrets/m20_hikvision_device_cert.pem", defaults["tls_ca_file"])
        self.assertNotIn("temperature", " ".join(defaults))

    def test_env_file_overlays_only_the_thermal_section(self):
        defaults = IMAGE["thermal_camera"]
        for env, enabled, rtsp in [
            ({}, False, False),
            ({"M20_THERMAL_CAMERA_ENABLED": "true", "M20_HIKVISION_ALLOW_INSECURE_RTSP": "true"}, True, True),
            ({"M20_THERMAL_CAMERA_ENABLED": " TRUE "}, True, False),
            ({"M20_THERMAL_CAMERA_ENABLED": "1", "M20_HIKVISION_ALLOW_INSECURE_RTSP": "yes"}, False, False),
            ({"M20_THERMAL_CAMERA_ENABLED": "false"}, False, False),
            ({"M20_INSPECTION_CAMERA_ENABLED": "true"}, False, False),
        ]:
            with self.subTest(env=env), patch.dict(os.environ, env, clear=True):
                cfg = camera_config(IMAGE)
                self.assertIs(enabled, cfg["enabled"])
                self.assertIs(rtsp, cfg["allow_insecure_rtsp"])
                self.assertEqual({k: v for k, v in defaults.items() if k not in ("enabled", "allow_insecure_rtsp")},
                                 {k: v for k, v in cfg.items() if k not in ("enabled", "allow_insecure_rtsp")})
        with patch.dict(os.environ, {"M20_HIKVISION_TLS_SERVER_NAME": " device-cert-name "}, clear=True):
            self.assertEqual("device-cert-name", camera_config(IMAGE)["tls_server_name"])
        with patch.dict(os.environ, {"M20_THERMAL_CAMERA_ENABLED": "false"}, clear=True):
            self.assertIs(False, camera_config({"thermal_camera": {"enabled": True}})["enabled"])
        self.assertIs(False, IMAGE["thermal_camera"]["enabled"])

    def test_lanes_accept_only_their_own_physical_input(self):
        base = {"host": "127.0.0.1", "allow_insecure_rtsp": True}
        self.assertEqual(202, video_settings({**base, "camera_name": "thermal_camera", "rtsp_channel_id": 202})[3])
        for name, channel in (("thermal_camera", 102), ("thermal_camera", 101),
                              ("inspection_camera", 202), ("unknown_camera", 202), (None, 102)):
            with self.subTest(name=name, channel=channel), self.assertRaises(ValueError):
                video_settings({**base, "camera_name": name, "rtsp_channel_id": channel})
        card = lane("thermal_camera", 202, 101)
        with self.assertRaises(ValueError):
            card._read()
        card.client.request.assert_not_called()
        card.cfg["snapshot_channel_id"] = 201
        card._read()
        self.assertIn("/channels/201/picture", card.client.request.call_args.args[0])

    def test_tool_is_live_jpeg_without_snapshot(self):
        card = build(None, "test", IMAGE["thermal_camera"])
        definition = card.get_tool()
        self.assertEqual("thermal_camera", definition["name"])
        self.assertEqual([{"topic": "/test/lynx_m20/thermal_camera", "format": "image/jpeg"}],
                         definition["topic_out"])
        self.assertEqual(["config", "info", "start", "stop"],
                         sorted(definition["inputSchema"]["properties"]["action"]["enum"]))
        card.client.request = Mock()
        self.assertIsNone(card.dispatch("snapshot", {}))
        self.assertEqual("error", card.dispatch("start", {})["state"])
        card.client.request.assert_not_called()


class ThermalLifecycleTests(unittest.TestCase):
    def test_info_start_stop_idempotent_and_releases_decoder(self):
        card = lane("thermal_camera", 202, 201)
        self.assertEqual("ready", card.info()["state"])
        with patch("hikvision_camera.Video", Stream):
            try:
                self.assertEqual("running", card.dispatch("start", {})["state"])
                worker = card.worker
                card.dispatch("start", {})
                self.assertIs(worker, card.worker)
                self.assertGreaterEqual(wait_frames(card), 3)
                self.assertEqual(202, card.info()["rtsp_channel_id"])
                self.assertEqual("rtsp", card.info()["source"])
                video = card.video
                self.assertEqual("idle", card.dispatch("stop", {})["state"])
                self.assertEqual("idle", card.dispatch("stop", {})["state"])
                self.assertTrue(video.closed.is_set())
                self.assertFalse(worker.is_alive())
                self.assertIsNone(card.worker)
                self.assertIsNone(card.video)
            finally:
                card.stop()
        card.client.request.assert_not_called()

    def test_unapproved_rtsp_and_secret_errors_never_spawn_decoder(self):
        card = lane("thermal_camera", 202, 201)
        card.cfg["allow_insecure_rtsp"] = False
        with patch("hikvision_camera.Video") as spawn:
            self.assertEqual("error", card.dispatch("start", {})["state"])
            spawn.assert_not_called()
        card.client.credentials.assert_not_called()
        for error in (OSError("missing credential file"), ValueError("bad credential JSON"),
                      KeyError("password")):
            card = lane("thermal_camera", 202, 201)
            card.client.credentials.side_effect = error
            with self.subTest(error=type(error).__name__), patch("hikvision_camera.Video") as spawn:
                result = card.dispatch("start", {})
                self.assertEqual("error", result["state"])
                self.assertNotIn("synthetic", str(result))
                spawn.assert_not_called()

    def test_decoder_failure_reconnects(self):
        card = lane("thermal_camera", 202, 201)
        attempts = []
        def flaky(cfg, credentials):
            attempts.append(cfg["rtsp_channel_id"])
            if len(attempts) < 3:
                raise RuntimeError("synthetic RTSP failure")
            card.cancel.set()
            raise RuntimeError("stop loop")
        with patch("hikvision_camera.Video", side_effect=flaky), \
             patch.object(card.cancel, "wait", side_effect=lambda _: card.cancel.is_set()):
            card._loop()
        self.assertEqual([202, 202, 202], attempts)
        self.assertEqual(2, card.retries)
        card.client.request.assert_not_called()


class DualLaneTests(unittest.TestCase):
    def test_lanes_have_separate_decoders_topics_and_lifecycles(self):
        visible = lane("inspection_camera", 102, 101)
        thermal = lane("thermal_camera", 202, 201)
        self.assertNotEqual(visible.topic, thermal.topic)
        Stream.opened = []
        with patch("hikvision_camera.Video", Stream):
            try:
                visible.dispatch("start", {})
                thermal.dispatch("start", {})
                wait_frames(visible), wait_frames(thermal)
                self.assertEqual({102, 202}, set(Stream.opened))
                self.assertIsNot(visible.video, thermal.video)
                for stopped, running in ((thermal, visible), (visible, thermal)):
                    with self.subTest(stopped=stopped.name):
                        self.assertEqual("idle", stopped.dispatch("stop", {})["state"])
                        before = running.info()["frames"]
                        self.assertEqual("running", running.info()["state"])
                        self.assertGreater(wait_frames(running, before + 3), before)
                        self.assertEqual("running", stopped.dispatch("start", {})["state"])
            finally:
                visible.stop()
                thermal.stop()
        self.assertEqual("idle", visible.info()["state"])
        self.assertEqual("idle", thermal.info()["state"])

    def test_failing_lane_does_not_affect_the_other(self):
        for broken in ("thermal_camera", "inspection_camera"):
            visible = lane("inspection_camera", 102, 101)
            thermal = lane("thermal_camera", 202, 201)
            bad = {"thermal_camera": 202, "inspection_camera": 102}[broken]
            def factory(cfg, credentials):
                if cfg["rtsp_channel_id"] == bad:
                    raise RuntimeError("synthetic RTSP failure")
                return Stream(cfg, credentials)
            healthy = visible if broken == "thermal_camera" else thermal
            failing = thermal if healthy is visible else visible
            with self.subTest(broken=broken), patch("hikvision_camera.Video", side_effect=factory):
                try:
                    healthy.dispatch("start", {})
                    failing.dispatch("start", {})
                    self.assertGreaterEqual(wait_frames(healthy, 5), 5)
                    self.assertEqual(0, failing.info()["frames"])
                    self.assertGreaterEqual(failing.info()["retries"], 1)
                    self.assertIsNone(healthy.info()["error"])
                    self.assertEqual("idle", failing.dispatch("stop", {})["state"])
                    self.assertEqual("running", healthy.info()["state"])
                finally:
                    healthy.stop()
                    failing.stop()


class ThermalRegistrationTests(unittest.TestCase):
    def test_standard_flow_registration_matrix(self):
        device = m20_device()
        cases = [
            ("pro", {}, set()),
            ("pro", {"M20_THERMAL_CAMERA_ENABLED": "true"}, {"thermal_camera"}),
            ("pro", {"M20_THERMAL_CAMERA_ENABLED": "false"}, set()),
            ("pro", {"M20_THERMAL_CAMERA_ENABLED": "typo"}, set()),
            ("pro", {"M20_THERMAL_CAMERA_ENABLED": "true", "M20_INSPECTION_CAMERA_ENABLED": "true"},
             {"thermal_camera", "inspection_camera"}),
            ("pro", {"M20_INSPECTION_CAMERA_ENABLED": "true"}, {"inspection_camera"}),
            ("standard", {"M20_THERMAL_CAMERA_ENABLED": "true"}, set()),
            ("standard", {}, set()),
        ]
        for variant, env, expected in cases:
            core = Mock()
            nodes = SimpleNamespace(core=core, is_pro=variant == "pro", robot=Mock(), close=Mock())
            with self.subTest(variant=variant, env=env), patch.object(device, "M20Nodes", return_value=nodes), \
                    patch.dict(os.environ, {"M20_MODEL_VARIANT": variant, **env}, clear=True), \
                    patch.dict(sys.modules, {"sensor_msgs.msg": SimpleNamespace(
                        CompressedImage=type("CompressedImage", (), {}))}):
                plugins = device.build_plugins({**IMAGE, "battery": {"enabled": False}}, "test", Mock())
                self.assertEqual(expected, {p.name for p in plugins if isinstance(p, Camera)})
                self.assertEqual({f"/test/lynx_m20/{name}" for name in expected},
                                 {c.args[1] for c in core.create_publisher.call_args_list})
                self.assertEqual("start", core.method_calls[-1][0])

    def test_deployment_packaging(self):
        service = yaml.safe_load((DRIVER / "deploy/service.yml").read_text(encoding="utf-8"))["deep-robotics-lynx-m20"]
        self.assertIn("/opt/phanthy-motus/.env", service["env_file"])
        self.assertFalse(any(key.split("=", 1)[0] == "M20_THERMAL_CAMERA_ENABLED" for key in service["environment"]))
        self.assertNotIn("thermal", (DRIVER / "deploy/service.yml").read_text(encoding="utf-8"))
        copies = " ".join(line for line in (DRIVER / "Dockerfile").read_text(encoding="utf-8").splitlines()
                          if line.startswith("COPY"))
        for module in ("thermal_camera.py", "hikvision_camera.py", "hikvision_video.py", "hikvision_client.py"):
            self.assertIn(module, copies)
        self.assertNotIn("name: thermal_camera", (DRIVER / "driver.yaml").read_text(encoding="utf-8"))
