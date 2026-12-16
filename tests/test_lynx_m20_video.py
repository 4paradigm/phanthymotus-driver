"""Physical-source, secret transport and independent video lifecycle contracts."""
import io
import json
import os
import sys
import threading
import time
import unittest
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import Mock, patch

DRIVER = Path(__file__).resolve().parents[1] / "deep_robotics/lynx_m20"
sys.path.insert(0, str(DRIVER))
from hikvision_camera import Camera, jpeg_dimensions
from hikvision_video import Video, video_settings

JPEG = bytes.fromhex("ffd8ffc0000b080002000301011100ffd9")


def config(name="inspection_camera"):
    return {"enabled": True, "host": "127.0.0.1", "camera_name": name,
            "rtsp_channel_id": 102 if name == "inspection_camera" else 202,
            "snapshot_channel_id": 101 if name == "inspection_camera" else 201,
            "allow_insecure_rtsp": True}


class Stream:
    """Finite cadence without involving camera requests or shared resources."""
    def __init__(self, *args):
        self.closed = threading.Event()
        self.frames = self.overwritten = 0

    def next_frame(self):
        if self.closed.wait(.005):
            return None
        self.frames += 1
        return JPEG, time.monotonic()

    def close(self):
        self.closed.set()


class VideoTests(unittest.TestCase):
    def test_each_camera_exposes_only_its_own_live_video_port(self):
        from inspection_camera import build as visible
        from thermal_camera import build as thermal

        for build, name in ((visible, "inspection_camera"), (thermal, "thermal_camera")):
            card = build(None, "test", config(name))
            definition = card.get_tool()
            self.assertEqual([{"topic": f"/test/lynx_m20/{name}", "format": "image/jpeg"}],
                             definition["topic_out"])
            self.assertNotIn("snapshot", definition["inputSchema"]["properties"]["action"]["enum"])
            card.client.request = Mock()
            self.assertIsNone(card.dispatch("snapshot", {}))
            card.client.request.assert_not_called()

    def card(self, name="inspection_camera"):
        client = Mock()
        client.credentials.return_value = ("synthetic-user", "synthetic-password")
        client.request.return_value = JPEG
        card = Camera(None, "test", name, config(name), client)
        card.pub = Mock()
        card._message = lambda frame: frame
        return card

    def test_physical_lanes_cannot_alias(self):
        for name, wrong in (("inspection_camera", 202), ("thermal_camera", 102)):
            with self.subTest(name=name):
                with self.assertRaises(ValueError):
                    video_settings({**config(name), "rtsp_channel_id": wrong})
                card = self.card(name)
                card.cfg["snapshot_channel_id"] = wrong
                with self.assertRaises(ValueError):
                    card._read()
                card.client.request.assert_not_called()

    def test_invalid_configuration_rejected(self):
        for key, value in (("target_fps", 0), ("target_fps", True), ("preview_width", 1),
                           ("preview_height", 10000), ("rtsp_port", False), ("jpeg_fallback", "yes")):
            with self.subTest(key=key, value=value), self.assertRaises(ValueError):
                video_settings({**config(), key: value})

    def test_plaintext_rtsp_requires_separate_explicit_approval(self):
        for approval in (None, False, 1, "true"):
            cfg = {**config(), "allow_insecure_rtsp": approval}
            with self.subTest(approval=approval), self.assertRaises(ValueError):
                video_settings(cfg)
            with patch("hikvision_video.subprocess.Popen") as spawn:
                with self.assertRaises(ValueError):
                    Video(cfg, ("synthetic-user", "synthetic-password"))
                spawn.assert_not_called()
        card = self.card()
        card.cfg["allow_insecure_rtsp"] = False
        with patch("hikvision_camera.Video") as spawn:
            self.assertEqual("error", card.dispatch("start", {})["state"])
            spawn.assert_not_called()
        card.client.credentials.assert_not_called()

    def test_credentials_are_stdin_only_and_logs_discarded(self):
        process = Mock()
        process.stdin = io.BytesIO()
        manifest = []
        process.stdin.close = lambda: manifest.append(process.stdin.getvalue())
        process.stdout = io.BytesIO()
        process.poll.return_value = 0
        with patch("hikvision_video.subprocess.Popen", return_value=process) as spawn:
            video = Video(config(), ("synthetic-user", "p@ss'word"))
            video.close()
        command = spawn.call_args.args[0]
        self.assertNotIn("synthetic-user", " ".join(command))
        self.assertNotIn("rtsp://", " ".join(command))
        self.assertEqual("p@ss'word", json.loads(manifest[0])["credentials"][1])
        self.assertIsNotNone(spawn.call_args.kwargs["stderr"])
        self.assertEqual("--decode", command[-1])

    def test_latest_frame_slot_is_bounded(self):
        process = Mock()
        process.stdin = io.BytesIO()
        process.stdin.close = lambda: None
        process.stdout = io.BytesIO(JPEG*20)
        process.poll.return_value = 0
        with patch("hikvision_video.subprocess.Popen", return_value=process):
            video = Video(config(), ("user", "password"))
            video.reader.join(1)
            self.assertEqual(1, video.pending.qsize())
            self.assertEqual(20, video.frames)
            self.assertEqual(19, video.overwritten)
            self.assertEqual(JPEG, video.next_frame()[0])
            video.close()

    def test_start_stop_idempotent_and_lanes_independent(self):
        visible, thermal = self.card(), self.card("thermal_camera")
        with patch("hikvision_camera.Video", Stream):
            try:
                visible.dispatch("start", {})
                thermal.dispatch("start", {})
                worker = visible.worker
                visible.dispatch("start", {})
                self.assertIs(worker, visible.worker)
                time.sleep(.05)
                before = thermal.count
                self.assertEqual("idle", visible.stop()["state"])
                self.assertEqual("idle", visible.stop()["state"])
                time.sleep(.03)
                self.assertGreater(thermal.count, before)
                self.assertTrue(thermal.info()["ready"])
                self.assertIsNone(visible.worker)
                self.assertIsNone(visible.video)
                visible.dispatch("start", {})
                self.assertIsNot(worker, visible.worker)
            finally:
                visible.stop()
                thermal.stop()
        visible.client.request.assert_not_called()
        thermal.client.request.assert_not_called()

    def test_reconnect_and_explicit_degraded_fallback(self):
        card = self.card()
        card.cfg["jpeg_fallback"] = True
        published = []
        def publish(frame, captured, source):
            published.append(source)
            card.cancel.set()
        card._publish = publish
        with patch("hikvision_camera.Video", side_effect=RuntimeError("synthetic failure")), \
             patch.object(card.cancel, "wait", side_effect=lambda _: card.cancel.is_set()):
            card._loop()
        self.assertEqual(3, card.retries)
        self.assertEqual(["jpeg_fallback"], published)
        self.assertFalse(card.info()["ready"])

    def test_preview_dimensions_and_no_snapshot_configuration_required(self):
        self.assertEqual((3, 2), jpeg_dimensions(JPEG))
        card = self.card("thermal_camera")
        card.cfg.pop("snapshot_channel_id")
        with patch("hikvision_camera.Video", Stream):
            try:
                self.assertEqual("running", card.dispatch("start", {})["state"])
            finally:
                card.stop()
        card.client.request.assert_not_called()

    def test_core_config_call_applies_only_valid_preview_settings(self):
        card = self.card()
        fields = card.get_tool()["configSchema"]["properties"]
        self.assertIn("target_fps", fields)
        with patch("hikvision_camera.Video", Stream):
            try:
                self.assertEqual("configured", card.dispatch("config", {"target_fps": 15})["state"])
                card.dispatch("start", {})
                worker = card.worker
                self.assertEqual("error", card.dispatch("config", {"target_fps": True})["state"])
                self.assertIs(worker, card.worker)
                config_result = card.dispatch("config", {"preview_width": 352, "rtsp_channel_id": 202})
                self.assertEqual(352, config_result["config"]["preview_width"])
                self.assertEqual(102, card.cfg["rtsp_channel_id"])
                self.assertIsNot(worker, card.worker)
            finally:
                card.stop()

    def test_failed_stop_blocks_restart(self):
        card = self.card()
        with patch.object(card, "stop", return_value={"state": "error"}), patch("hikvision_camera.Video") as spawn:
            self.assertEqual("error", card.dispatch("start", {})["state"])
            spawn.assert_not_called()

    def test_disabled_does_not_read_credentials_or_open_stream(self):
        card = self.card()
        card.cfg["enabled"] = False
        with patch("hikvision_camera.Video") as spawn:
            self.assertEqual("error", card.dispatch("start", {})["state"])
            spawn.assert_not_called()
        card.client.credentials.assert_not_called()
        card.client.request.assert_not_called()

    def test_camera_ports_register_before_bridge_only_when_enabled(self):
        import yaml
        from device import build_plugins

        defaults = yaml.safe_load((DRIVER / "config.yaml").read_text(encoding="utf-8"))
        for enabled in (set(), {"inspection_camera"}, {"thermal_camera"},
                        {"inspection_camera", "thermal_camera"}):
            with self.subTest(enabled=enabled):
                core = Mock()
                nodes = SimpleNamespace(core=core, core_bridge=core, is_pro=True, robot=Mock(), close=Mock())
                cfg = {**defaults}
                enabled = enabled & defaults.keys()
                cfg["battery"] = {"enabled": False}
                for name in ("inspection_camera", "thermal_camera"):
                    if name not in defaults:
                        continue
                    cfg[name] = {**cfg[name], "enabled": name in enabled}
                image = SimpleNamespace(CompressedImage=type("CompressedImage", (), {}))
                with patch("device.M20Nodes", return_value=nodes), \
                     patch.dict(os.environ, {"M20_MODEL_VARIANT": "pro"}, clear=True), \
                     patch.dict(sys.modules, {"sensor_msgs.msg": image}):
                    plugins = build_plugins(cfg, "test", Mock())
                ports = {call.args[1] for call in core.create_publisher.call_args_list}
                self.assertEqual({f"/test/lynx_m20/{name}" for name in enabled}, ports)
                self.assertEqual(enabled, {p.name for p in plugins if isinstance(p, Camera)})
                self.assertEqual("start", core.method_calls[-1][0])

    def test_pro_cameras_do_not_register_on_standard_model(self):
        import yaml
        from device import build_plugins

        cfg = yaml.safe_load((DRIVER / "config.yaml").read_text(encoding="utf-8"))
        cfg["battery"] = {"enabled": False}
        for name in ("inspection_camera", "thermal_camera"):
            if name in cfg:
                cfg[name]["enabled"] = True
        core = Mock()
        nodes = SimpleNamespace(core=core, core_bridge=core, is_pro=False,
                                robot=Mock(), close=Mock())
        with patch("device.M20Nodes", return_value=nodes), \
             patch.dict(os.environ, {"M20_MODEL_VARIANT": "standard"}, clear=True):
            plugins = build_plugins(cfg, "test", Mock())
        self.assertFalse(any(isinstance(plugin, Camera) for plugin in plugins))
        core.create_publisher.assert_not_called()
        core.start.assert_called_once()
