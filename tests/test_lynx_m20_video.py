"""Physical-source, secret transport and independent video lifecycle contracts."""

import io
import json
import os
import struct
import sys
import threading
import time
import unittest
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import Mock, patch

DRIVER = Path(__file__).resolve().parents[1] / "deep_robotics/lynx_m20"
from deep_robotics.lynx_m20.hikvision_camera import Camera, jpeg_dimensions
from deep_robotics.lynx_m20.hikvision_video import Video, video_settings

JPEG = bytes.fromhex("ffd8ffc0000b080002000301011100ffd9")


from deep_robotics.lynx_m20 import device


def config():
    return {
        "enabled": True,
        "host": "127.0.0.1",
        "camera_name": "inspection_camera",
        "rtsp_channel_id": 102,
        "snapshot_channel_id": 101,
        "allow_insecure_rtsp": True,
    }


class Stream:
    """Finite cadence without involving camera requests or shared resources."""

    def __init__(self, *args):
        self.closed = threading.Event()
        self.frames = self.overwritten = 0

    def next_frame(self):
        if self.closed.wait(0.005):
            return None
        self.frames += 1
        return JPEG, time.monotonic()

    def close(self):
        self.closed.set()


class VideoTests(unittest.TestCase):
    def test_visible_camera_exposes_one_live_video_port(self):
        card = Camera(None, "test", Camera.PREFIX, config())
        definition = card.get_tool()
        self.assertEqual(
            [{"topic": "/test/lynx_m20/inspection_camera", "format": "image/jpeg"}],
            definition["topic_out"],
        )
        self.assertNotIn("snapshot", definition["inputSchema"]["properties"]["action"]["enum"])
        card.client.request = Mock()
        with self.assertRaises(ValueError):
            card.dispatch("snapshot", {})
        card.client.request.assert_not_called()

    def card(self):
        client = Mock()
        client.credentials.return_value = ("synthetic-user", "synthetic-password")
        client.request.return_value = JPEG
        card = Camera(None, "test", "inspection_camera", config(), client)
        card.pub = Mock()
        card._message = lambda frame: frame
        return card

    def test_physical_lanes_cannot_alias(self):
        with self.assertRaises(ValueError):
            video_settings({**config(), "rtsp_channel_id": 202})
        card = self.card()
        card.cfg["snapshot_channel_id"] = 201
        with self.assertRaises(ValueError):
            card._read()
        card.client.request.assert_not_called()

    def test_invalid_configuration_rejected(self):
        for key, value in (
            ("target_fps", 0),
            ("target_fps", True),
            ("preview_width", 1),
            ("preview_height", 10000),
            ("rtsp_port", False),
            ("jpeg_fallback", "yes"),
        ):
            with self.subTest(key=key, value=value), self.assertRaises(ValueError):
                video_settings({**config(), key: value})

    def test_plaintext_rtsp_requires_separate_explicit_approval(self):
        for approval in (None, False, 1, "true"):
            cfg = {**config(), "allow_insecure_rtsp": approval}
            with self.subTest(approval=approval), self.assertRaises(ValueError):
                video_settings(cfg)
            with patch("deep_robotics.lynx_m20.hikvision_video.subprocess.Popen") as spawn:
                with self.assertRaises(ValueError):
                    Video(cfg, ("synthetic-user", "synthetic-password"))
                spawn.assert_not_called()
        card = self.card()
        card.cfg["allow_insecure_rtsp"] = False
        with patch("deep_robotics.lynx_m20.hikvision_camera.Video") as spawn:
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
        with patch(
            "deep_robotics.lynx_m20.hikvision_video.subprocess.Popen", return_value=process
        ) as spawn:
            video = Video(config(), ("synthetic-user", "p@ss'word"))
            video.close()
        command = spawn.call_args.args[0]
        self.assertNotIn("synthetic-user", " ".join(command))
        self.assertNotIn("rtsp://", " ".join(command))
        self.assertEqual("p@ss'word", json.loads(manifest[0])["credentials"][1])
        self.assertIsNotNone(spawn.call_args.kwargs["stderr"])
        self.assertEqual(["-m", "deep_robotics.lynx_m20.hikvision_video"], command[-2:])

    def test_start_diagnostics_are_bounded(self):
        for changes, reason in [
            ({"allow_insecure_rtsp": False}, "RTSP not authorized"),
            ({"rtsp_channel_id": 201}, "invalid preview settings"),
            (
                {"jpeg_fallback": True, "tls_server_name": "bad/name"},
                "invalid fallback TLS settings",
            ),
        ]:
            card = self.card()
            card.cfg.update(changes)
            self.assertEqual(reason, card.dispatch("start", {})["error"])
            card.client.credentials.assert_not_called()
        card = self.card()
        card.client.credentials.side_effect = FileNotFoundError("private detail")
        self.assertEqual("camera credentials unavailable", card.dispatch("start", {})["error"])

    def test_stop_waits_only_for_worker_while_it_owns_decoder(self):
        card = self.card()
        card.worker = Mock()
        card.worker.is_alive.return_value = True
        card.video = Mock(frames=0, overwritten=0)
        self.assertEqual("error", card.stop()["state"])
        card.video.close.assert_not_called()
        self.assertLessEqual(card.worker.join.call_args.args[0], 3)
        self.assertEqual("preview worker did not stop", card.info()["error"])

    def test_failed_stop_info_keeps_decoder_error_visible(self):
        card = self.card()
        card.worker = Mock()
        card.worker.is_alive.return_value = True
        card.video = Mock(frames=0, overwritten=0)
        card.stop()
        info = card.info()
        self.assertEqual("error", info["state"])
        self.assertEqual("preview worker did not stop", info["error"])

    def test_preview_defaults_match_schema(self):
        card = self.card()
        fields = card.get_tool()["configSchema"]["properties"]
        settings, *_ = video_settings(config())
        self.assertEqual(fields["jpeg_quality"]["default"], settings["jpeg_quality"])
        for key in settings:
            self.assertEqual(fields[key]["default"], settings[key])
        with self.assertRaises(ValueError):
            card.dispatch("config", {"jpeg_quality": 32})
        self.assertEqual(7, card.dispatch("config", {"jpeg_quality": 7})["config"]["jpeg_quality"])

    def test_camera_info_tracks_published_size(self):
        from common.camera_info import parse

        card = self.card()
        before = parse(card.dispatch(card.PREFIX, {})["camera_info"][0])
        self.assertIsNone(before.width)
        card.started_at = time.monotonic()
        card._publish(JPEG, time.monotonic(), "rtsp")
        after = parse(card.info()["camera_info"][0])
        self.assertEqual((3, 2), (after.width, after.height))
        self.assertEqual(card.topic, after.topic)

    def test_partial_reads_embedded_markers_and_invalid_length(self):
        class Partial(io.BytesIO):
            def read(self, size):
                return super().read(min(2, size))

        payload = JPEG[:2] + JPEG + JPEG[2:]
        for suffix in (
            b"\x00",
            struct.pack("!I", 10) + b"bad",
            struct.pack("!I", 0),
            struct.pack("!I", 2**30),
        ):
            process = Mock(
                stdin=io.BytesIO(),
                stdout=Partial(struct.pack("!I", len(payload)) + payload + suffix),
            )
            process.poll.return_value = 0
            with patch(
                "deep_robotics.lynx_m20.hikvision_video.subprocess.Popen", return_value=process
            ):
                video = Video(config(), ("user", "password"))
                video.reader.join(1)
                self.assertEqual(1, video.frames)
                self.assertEqual(payload, video.next_frame()[0])
                video.close()

    def test_cancel_during_reconnect_credentials_does_not_create_decoder(self):
        card = self.card()
        card.client.credentials.side_effect = lambda: card.cancel.set()
        with patch("deep_robotics.lynx_m20.hikvision_camera.Video") as spawn:
            card._loop()
            spawn.assert_not_called()

    def test_stop_during_open_retains_failed_close_for_retry(self):
        card = self.card()
        opening = threading.Event()
        release = threading.Event()

        class Slow(Stream):
            attempts = 0

            def __init__(self, *args):
                super().__init__()
                opening.set()
                release.wait(2)

            def close(self):
                Slow.attempts += 1
                if Slow.attempts == 1:
                    raise RuntimeError("stuck")
                super().close()

        with patch("deep_robotics.lynx_m20.hikvision_camera.Video", Slow):
            card.dispatch("start", {})
            self.assertTrue(opening.wait(1))
            card.cancel.set()
            release.set()
            card.worker.join(1)
            self.assertEqual(1, Slow.attempts)
            self.assertIsNotNone(card.video)
            self.assertEqual("idle", card.stop()["state"])
            self.assertEqual(2, Slow.attempts)

    def test_close_releases_pipes_on_join_timeout(self):
        video = Video.__new__(Video)
        video.closed = threading.Event()
        video.reader = Mock()
        video.process = Mock(stdin=io.BytesIO(), stdout=io.BytesIO())
        with self.assertRaises(RuntimeError):
            video._close()
        self.assertTrue(video.process.stdout.closed)
        self.assertTrue(video.process.stdin.closed)

    def test_config_validation_does_not_grant_transport(self):
        card = self.card()
        card.cfg["allow_insecure_rtsp"] = False
        self.assertEqual("configured", card.dispatch("config", {"target_fps": 10})["state"])
        self.assertEqual("error", card.dispatch("start", {})["state"])

    def test_decode_encodes_real_jpeg_with_length(self):
        try:
            import av
        except ImportError:
            self.skipTest("PyAV not installed outside the driver image")
        from fractions import Fraction

        from deep_robotics.lynx_m20.hikvision_video import decode

        settings, host, port, channel = video_settings(config())
        manifest = json.dumps(
            dict(
                settings=settings,
                host=host,
                port=port,
                channel=channel,
                credentials=["user", "气" * 3000],
            )
        )
        source = Mock()
        source.streams.video = [Mock()]
        frame = av.VideoFrame(64, 48, "yuv420p")
        for plane in frame.planes:
            plane.update(bytes([128]) * plane.buffer_size)
        frame.pts, frame.time_base = 0, Fraction(1, 25)
        # The middle frame has no PTS, but all three arrive in one output interval.
        missing = av.VideoFrame(64, 48, "yuv420p")
        source.decode.return_value = [frame, missing, frame, frame]
        output = io.BytesIO()
        level = av.logging.get_level()
        self.addCleanup(av.logging.set_level, level)
        with (
            patch("av.open") as connect,
            patch("deep_robotics.lynx_m20.hikvision_video.time") as clock,
            patch.object(sys, "stdin", SimpleNamespace(buffer=io.BytesIO(manifest.encode()))),
            patch.object(sys, "stdout", SimpleNamespace(buffer=output)),
        ):
            clock.monotonic_ns.side_effect = [0, 0, 1_000_000, 2_000_000, 40_000_000]
            connect.return_value.__enter__.return_value = source
            decode()
        output.seek(0)
        for _ in range(2):
            (size,) = struct.unpack("!I", output.read(4))
            data = output.read(size)
            self.assertEqual(len(data), size)
            self.assertEqual((64, 48), jpeg_dimensions(data))
        self.assertEqual(b"", output.read())

    def test_latest_frame_slot_is_bounded(self):
        process = Mock()
        process.stdin = io.BytesIO()
        process.stdin.close = lambda: None
        process.stdout = io.BytesIO((struct.pack("!I", len(JPEG)) + JPEG) * 20)
        process.poll.return_value = 0
        with patch("deep_robotics.lynx_m20.hikvision_video.subprocess.Popen", return_value=process):
            video = Video(config(), ("user", "password"))
            video.reader.join(1)
            self.assertEqual(1, video.pending.qsize())
            self.assertEqual(20, video.frames)
            self.assertEqual(19, video.overwritten)
            self.assertEqual(JPEG, video.next_frame()[0])
            video.close()

    def test_start_stop_idempotent_and_restart(self):
        visible = self.card()
        with patch("deep_robotics.lynx_m20.hikvision_camera.Video", Stream):
            try:
                visible.dispatch("start", {})
                worker = visible.worker
                visible.dispatch("start", {})
                self.assertIs(worker, visible.worker)
                time.sleep(0.05)
                self.assertEqual("idle", visible.stop()["state"])
                self.assertEqual("idle", visible.stop()["state"])
                self.assertIsNone(visible.worker)
                self.assertIsNone(visible.video)
                self.assertIsNone(visible.source)
                self.assertIsNone(visible.dimensions)
                visible.dispatch("start", {})
                self.assertIsNot(worker, visible.worker)
            finally:
                visible.stop()
        visible.client.request.assert_not_called()

    def test_reconnect_and_explicit_degraded_fallback(self):
        card = self.card()
        card.cfg["jpeg_fallback"] = True
        card.client.request.side_effect = [OSError("truncated"), JPEG]
        published = []

        def publish(frame, captured, source):
            published.append(source)
            card.cancel.set()

        card._publish = publish
        with (
            patch(
                "deep_robotics.lynx_m20.hikvision_camera.Video",
                side_effect=RuntimeError("synthetic failure"),
            ),
            patch.object(card.cancel, "wait", side_effect=lambda _: card.cancel.is_set()),
        ):
            card._loop()
        self.assertEqual(3, card.retries)
        self.assertEqual(["jpeg_fallback"], published)
        self.assertFalse(card.info()["ready"])

    def test_preview_dimensions_and_no_snapshot_configuration_required(self):
        self.assertEqual((3, 2), jpeg_dimensions(JPEG))
        card = self.card()
        card.cfg.pop("snapshot_channel_id")
        with patch("deep_robotics.lynx_m20.hikvision_camera.Video", Stream):
            try:
                self.assertEqual("running", card.dispatch("start", {})["state"])
            finally:
                card.stop()
        card.client.request.assert_not_called()

    def test_failed_live_config_preserves_previous_settings_and_stream(self):
        card = self.card()
        with patch("deep_robotics.lynx_m20.hikvision_camera.Video", Stream):
            try:
                card.dispatch("start", {})
                before = dict(card.cfg)
                card.client.credentials.side_effect = OSError("cannot read")
                with self.assertRaisesRegex(ValueError, "credentials"):
                    card.dispatch("config", {"target_fps": 12})
                self.assertEqual(before, card.cfg)
                self.assertEqual("running", card.info()["state"])
            finally:
                card.stop()

    def test_config_rejects_failed_restart_and_rolls_back(self):
        card = self.card()
        with patch("deep_robotics.lynx_m20.hikvision_camera.Video", Stream):
            try:
                card.dispatch("start", {})
                before = dict(card.cfg)
                with patch.object(threading.Thread, "start", side_effect=RuntimeError):
                    with self.assertRaisesRegex(ValueError, "could not start"):
                        card.dispatch("config", {"target_fps": 13})
                self.assertEqual(before, card.cfg)
                self.assertEqual("error", card.info()["state"])
                self.assertEqual("running", card.dispatch("start", {})["state"])
            finally:
                card.stop()

    def test_stop_cancels_pending_credentials_before_decoder_creation(self):
        card = self.card()
        entered, release, stopped = threading.Event(), threading.Event(), threading.Event()

        def read():
            entered.set()
            release.wait(3)
            return ("test", "test")

        def stop():
            card.dispatch("stop", {})
            stopped.set()

        card.client.credentials.side_effect = read
        with patch("deep_robotics.lynx_m20.hikvision_camera.Video", wraps=Stream) as spawn:
            start = threading.Thread(target=card.dispatch, args=("start", {}))
            start.start()
            self.assertTrue(entered.wait(1))
            cancel = threading.Thread(target=stop)
            cancel.start()
            try:
                self.assertTrue(stopped.wait(1))
            finally:
                release.set()
                start.join(2)
                cancel.join(2)
                card.stop()
            spawn.assert_not_called()

    def test_core_config_call_applies_only_valid_preview_settings(self):
        card = self.card()
        fields = card.get_tool()["configSchema"]["properties"]
        self.assertIn("target_fps", fields)
        with patch("deep_robotics.lynx_m20.hikvision_camera.Video", Stream):
            try:
                self.assertEqual("configured", card.dispatch("config", {"target_fps": 15})["state"])
                card.dispatch("start", {})
                worker = card.worker
                with self.assertRaises(ValueError):
                    card.dispatch("config", {"target_fps": True})
                self.assertIs(worker, card.worker)
                config_result = card.dispatch(
                    "config", {"preview_width": 352, "rtsp_channel_id": 202}
                )
                self.assertEqual(352, config_result["config"]["preview_width"])
                self.assertEqual(102, card.cfg["rtsp_channel_id"])
                self.assertIsNot(worker, card.worker)
            finally:
                card.stop()

    def test_decoder_close_failure_is_reported_and_stop_recovers(self):
        card = self.card()

        class Stuck(Stream):
            attempts = 0

            def next_frame(self):
                raise RuntimeError("RTSP decoder exited")

            def close(self):
                Stuck.attempts += 1
                if Stuck.attempts == 1:
                    raise RuntimeError("RTSP reader did not stop")

        with patch("deep_robotics.lynx_m20.hikvision_camera.Video", Stuck):
            self.assertEqual("running", card.dispatch("start", {})["state"])
            card.worker.join(1)
        info = card.info()
        self.assertEqual("error", info["state"])
        self.assertEqual("RTSP decoder did not stop", info["error"])
        self.assertIsNotNone(card.video)
        self.assertEqual("idle", card.dispatch("stop", {})["state"])
        self.assertEqual(2, Stuck.attempts)
        self.assertIsNone(card.worker)
        self.assertIsNone(card.video)

    def test_failed_stop_blocks_restart(self):
        card = self.card()
        with (
            patch.object(card, "stop", return_value={"state": "error"}),
            patch("deep_robotics.lynx_m20.hikvision_camera.Video") as spawn,
        ):
            self.assertEqual("error", card.dispatch("start", {})["state"])
            spawn.assert_not_called()

    def test_disabled_does_not_read_credentials_or_open_stream(self):
        card = self.card()
        card.cfg["enabled"] = False
        with patch("deep_robotics.lynx_m20.hikvision_camera.Video") as spawn:
            self.assertEqual("error", card.dispatch("start", {})["state"])
            spawn.assert_not_called()
        card.client.credentials.assert_not_called()
        card.client.request.assert_not_called()

    def test_camera_ports_register_before_bridge_only_when_enabled(self):
        import yaml

        defaults = yaml.safe_load((DRIVER / "config.yaml").read_text(encoding="utf-8"))
        for enabled in (False, True):
            with self.subTest(enabled=enabled):
                core = Mock()
                nodes = SimpleNamespace(
                    core=core, core_bridge=core, streams={}, is_pro=True, robot=Mock(), close=Mock()
                )
                cfg = {**defaults}
                cfg["battery"] = {"enabled": False}
                cfg["inspection_camera"] = {**cfg["inspection_camera"], "enabled": enabled}
                image = SimpleNamespace(CompressedImage=type("CompressedImage", (), {}))
                with (
                    patch.object(device, "M20Nodes", return_value=nodes),
                    patch.dict(
                        os.environ,
                        {"M20_MODEL_VARIANT": "pro", "M20_GAS_SENSOR_ENABLED": "false"},
                        clear=True,
                    ),
                    patch.dict(sys.modules, {"sensor_msgs.msg": image}),
                ):
                    plugins = device.build_plugins(cfg, "test", Mock())
                ports = {call.args[1] for call in core.create_publisher.call_args_list}
                self.assertEqual({"/test/lynx_m20/inspection_camera"} if enabled else set(), ports)
                self.assertEqual(
                    {"inspection_camera"} if enabled else set(),
                    {p.name for p in plugins if isinstance(p, Camera)},
                )
                self.assertEqual("start", core.method_calls[-1][0])

    def test_pro_cameras_do_not_register_on_standard_model(self):
        import yaml

        cfg = yaml.safe_load((DRIVER / "config.yaml").read_text(encoding="utf-8"))
        cfg["battery"] = {"enabled": False}
        cfg["inspection_camera"]["enabled"] = True
        core = Mock()
        nodes = SimpleNamespace(
            core=core, core_bridge=core, streams={}, is_pro=False, robot=Mock(), close=Mock()
        )
        with (
            patch.object(device, "M20Nodes", return_value=nodes),
            patch.dict(os.environ, {"M20_MODEL_VARIANT": "standard"}, clear=True),
        ):
            plugins = device.build_plugins(cfg, "test", Mock())
        self.assertFalse(any(isinstance(plugin, Camera) for plugin in plugins))
        core.create_publisher.assert_not_called()
        core.start.assert_called_once()
