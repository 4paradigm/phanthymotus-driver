"""Offline Y1 media integration: real preview threads/encoder, fake reader and ROS."""
import json
import subprocess
import sys
import threading
import time
import unittest
from collections import Counter
from concurrent.futures import ThreadPoolExecutor
from contextlib import nullcontext
from http.server import ThreadingHTTPServer
from pathlib import Path
from tempfile import TemporaryDirectory
from types import SimpleNamespace
from unittest.mock import MagicMock, Mock, patch
from urllib.request import Request, urlopen

import vision_capture as media
from camera import CameraCard
from canvas_lifecycle import CanvasCard
from device import CameraPlugin, WorkerError, build_plugins
from factory_ros import RECORD_COLOR
from PIL import Image

from common.vendor_runtime import DriverBundle, make_handler

# YUY2 primaries in the order expected at the centre of a decoded RGB image.
DEVICES = {"head": "camera-head-rgbd", "left_wrist": "camera-left-arm-rgbd",
           "right_wrist": "camera-right-arm-rgbd"}
COLORS = {"camera-head-rgbd": (82, 90, 240), "camera-left-arm-rgbd": (145, 54, 34),
          "camera-right-arm-rgbd": (41, 240, 110)}


class Reader:
    def __init__(self):
        self.starts = Counter()
        self.stops = Counter()
        self.frozen = False

    def call(self, method, camera_id, **kwargs):
        if method == "camera.start":
            self.starts[camera_id] += 1
            return {"streams": [kwargs["stream_type"]]}
        if method == "camera.stop_streams":
            self.stops[camera_id] += 1
            return {"accepted": True}
        if method != "camera.capture_frame":
            raise AssertionError(method)
        if self.frozen:
            return {"frame_unchanged": True}
        y, u, v = COLORS[camera_id]
        return {"source": "factory_rosbridge", "width": 640, "height": 360, "step": 1280,
                "encoding": "yuy2", "data_bytes": bytes((y, u, y, v)) * (320 * 360),
                "stream_id": "color", "source_stamp_ns": time.time_ns()}


class MediaTests(unittest.TestCase):
    def setUp(self):
        folder = TemporaryDirectory()
        self.addCleanup(folder.cleanup)
        self.reader = Reader()
        self.camera = CameraCard({"hz": 10}, "test", self.reader, None)
        self.card = media.VisionCapture(self.camera, folder.name)
        self.bundle = DriverBundle([CanvasCard(self.camera), CanvasCard(self.card)])
        self.events = []
        self.completed = threading.Event()

        def notify(*args):
            self.events.append(args)
            self.completed.set()
        self.card.slot._notify = notify

        def publisher(node):
            node._publisher = Mock()
        ros = {"std_msgs.msg": SimpleNamespace(Header=lambda: SimpleNamespace(stamp=SimpleNamespace())),
               "sensor_msgs.msg": SimpleNamespace(CompressedImage=SimpleNamespace)}
        for p in (patch.dict(sys.modules, ros), patch.object(CameraPlugin, "_ensure_ros", publisher)):
            p.start()
            self.addCleanup(p.stop)
        self.addCleanup(self.bundle.stop_all)
        self.assertEqual("ready", self.call("start")["state"])

    def call(self, action, **kwargs):
        return self.bundle.dispatch("vision_capture", {"action": action, **kwargs})

    def preview(self, key="head", ident=None, channel="rgb"):
        reply = self.bundle.dispatch("camera", {"action": "start", "instance_id": ident or key,
                                                "device_path": DEVICES[key], "channel": channel})
        self.assertEqual("running", reply["state"], reply)

    def await_slot(self):
        self.assertTrue(self.completed.wait(5))
        deadline = time.monotonic() + 1
        while self.card.slot.active_action_id and time.monotonic() < deadline:
            time.sleep(.01)
        self.assertIsNone(self.card.slot.active_action_id)
        return self.events[-1]

    def test_disabled_and_schema(self):
        for camera, capture in ((False, True), (True, False), (True, True)):
            config = {"plugins": {"camera": {"enabled": camera}, "vision_capture": {"enabled": capture}}}
            tools = {p.get_tool()["name"]: p.get_tool() for p in build_plugins(config, "test", None)}
            self.assertEqual(capture, "vision_capture" in tools)
            self.assertEqual(camera, "camera" in tools)
        schema = tools["vision_capture"]["inputSchema"]
        self.assertEqual(["record_video"], schema["x-completion"]["actions"])
        self.assertEqual(list(DEVICES), schema["properties"]["camera"]["enum"])
        for field in ("camera", "action"):
            prop = schema["properties"][field]
            self.assertEqual(prop["enum"], [opt["const"] for opt in prop["oneOf"]])
            self.assertTrue(all(opt["title"].isascii() for opt in prop["oneOf"]))
        self.assertEqual(["name"], schema["x-action-params"]["delete"]["required"])

    def test_three_rgb_sources_identity_names_and_shared_ownership(self):
        for key in DEVICES:
            self.preview(key)
        self.preview("head", "duplicate")
        self.bundle.dispatch("camera", {"action": "stop", "instance_id": "head"})
        for index, key in enumerate(DEVICES):
            result = self.call("capture_photo", camera=key, image_name=key)
            self.assertEqual("captured", result["state"], result)
            with Image.open(result["file_path"]) as im:
                self.assertEqual(("JPEG", (640, 480)), (im.format, im.size))
                self.assertGreater(im.getpixel((320, 240))[index], 230)
            self.assertEqual("FILE_EXISTS", self.call("capture_photo", camera=key, image_name=key)["code"])
            self.assertTrue(result["channel_reply_path"].endswith(f"/cruzr_y1/photos/{key}.jpg"))
        self.assertEqual(3, len(self.call("list")["files"]))
        self.assertEqual("INVALID_ARGUMENT", self.call("delete", name="../head.jpg")["code"])
        self.assertEqual("INVALID_ARGUMENT", self.call("capture_photo", image_name="../bad")["code"])
        self.assertEqual("deleted", self.call("delete", name="head.jpg")["state"])
        self.assertEqual(2, len(self.call("list")["files"]))
        self.assertEqual("idle", self.call("stop")["state"])
        self.assertEqual(Counter(DEVICES.values()), self.reader.starts)
        self.assertFalse(self.reader.stops)
        self.assertTrue(self.camera.rgb_source("head").latest_rgb()[0])
        self.assertIn("card_not_started", self.call("capture_photo")["error"])

    def test_standalone_photos_open_only_selected_rgb_and_release(self):
        with patch.object(CameraPlugin, "_ensure_ros", side_effect=AssertionError("Unexpected publisher")):
            self.assertFalse(self.reader.starts)
            for index, key in enumerate(DEVICES):
                result = self.call("capture_photo", camera=key)
                self.assertEqual("captured", result["state"], result)
                with Image.open(result["file_path"]) as image:
                    self.assertGreater(image.getpixel((320, 240))[index], 230)
                self.assertEqual(self.reader.starts, self.reader.stops)
                self.assertFalse(self.camera.shared.streams)
            self.assertEqual(Counter(DEVICES.values()), self.reader.starts)
            self.assertFalse(self.camera.nodes)

    def test_standalone_recording_throttle_isolated_from_preview(self):
        from factory_ros import FactorySensors
        from native_backend import NativeBackend
        factory = FactorySensors()
        backend = NativeBackend(Mock(), rpc=Mock(), factory=factory)
        device = DEVICES["head"]
        with patch("factory_ros.Subscription.start", lambda self: self):
            for kind in (RECORD_COLOR, "color", "depth"):
                reply = backend.call("camera.start", {"camera_id": device, "stream_type": kind})
                self.assertEqual([kind], reply["streams"])
        fast, preview, depth = [factory.readers[device, k] for k in (RECORD_COLOR, "color", "depth")]
        self.assertEqual(preview.topics, fast.topics)
        self.assertEqual((33, 167, 167), (fast.throttle_ms, preview.throttle_ms, depth.throttle_ms))
        backend.call("camera.stop_streams", {"camera_id": device, "streams": [RECORD_COLOR]})
        self.assertTrue(fast.stop_event.is_set())
        self.assertFalse(preview.stop_event.is_set())
        self.assertFalse(depth.stop_event.is_set())
        factory.close()

    @unittest.skipUnless(media.ffmpeg_executable(), "requires ffmpeg")
    def test_slow_source_reports_repeats_and_late_preview_survives(self):
        original = self.reader.call
        opened = threading.Event()

        def slow(method, camera_id, **kwargs):
            if method == "camera.capture_frame" and kwargs["stream_id"] == RECORD_COLOR:
                opened.set()
                time.sleep(.08)
            return original(method, camera_id, **kwargs)

        with patch.object(self.reader, "call", slow):
            reply = self.call("record_video", camera="head", duration_s=1)
            self.bundle.action_response_sent(reply["action_id"])
            self.assertTrue(opened.wait(2))
            self.preview("head")
            _, status, result = self.await_slot()
        self.assertEqual("completed", status, result)
        self.assertEqual(30, result["frames"])
        self.assertGreater(result["repeated_frames"], 0)
        self.assertLess(result["source_fps"], 30)
        saved, = self.call("list")["files"]
        self.assertEqual(result["source_fps"], saved["source_fps"])
        self.assertEqual(result["repeated_frames"], saved["repeated_frames"])
        self.assertTrue(self.camera.rgb_source("head").latest_rgb()[0])
        self.assertEqual(1, self.reader.stops[DEVICES["head"]])
        self.assertTrue(self.call("capture_photo")["ok"])

    def test_failed_temporary_stop_does_not_pin_a_dead_owner(self):
        original = self.reader.call

        def fail_stop(method, **kwargs):
            if method == "camera.stop_streams":
                raise WorkerError("reader restarted")
            return original(method, **kwargs)

        with patch.object(self.reader, "call", fail_stop):
            result = self.call("capture_photo")
        self.assertFalse(result["ok"])
        self.assertFalse(self.camera.shared.streams)
        self.assertTrue(self.call("capture_photo")["ok"])
        self.assertEqual(2, self.reader.starts[DEVICES["head"]])
        self.assertFalse(self.camera.shared.streams)

    def test_only_cold_stream_allows_first_frame_after_three_seconds(self):
        node = Mock()
        node.latest_rgb.return_value = (True, (3.2, b"fresh"))
        cameras = Mock()
        cameras.temporary_rgb.return_value = nullcontext(node)
        clock = Mock()
        with patch.object(media, "time", clock):
            clock.monotonic.return_value = 0.
            preview = media._Source("head", node, threading.Event(), cameras)
            cold = media._Source("head", None, threading.Event(), cameras)
            with cold.connected() as active:
                clock.monotonic.return_value = 3.25
                self.assertEqual(b"fresh", active.wait_new()[1])
                with self.assertRaises(media.archive.FrameUnavailable):
                    preview.wait_new()

    def test_standalone_cancel_timeout_and_retry(self):
        self.reader.frozen = True
        with patch.object(media, "COLD_FIRST_FRAME_S", .12):
            self.assertEqual("CAMERA_UNAVAILABLE", self.call("capture_photo")["code"])
        self.assertEqual(self.reader.starts, self.reader.stops)
        self.card.encoder = "unused"
        reply = self.call("record_video", camera="right_wrist")
        self.bundle.action_response_sent(reply["action_id"])
        self.assertEqual(30, reply["target_fps"])
        self.assertEqual("idle", self.call("cancel")["state"])
        self.assertEqual("cancelled", self.await_slot()[1])
        self.assertFalse(self.camera.shared.streams)
        self.assertEqual(self.reader.starts, self.reader.stops)
        self.assertEqual([], self.call("list")["files"])
        self.reader.frozen = False
        self.assertTrue(self.call("capture_photo")["ok"])

    def test_excludes_depth_wrong_camera_and_stale_image(self):
        self.preview("left_wrist", channel="depth")
        with patch.object(self.reader, "frozen", True), patch.object(media, "COLD_FIRST_FRAME_S", .12):
            self.assertEqual("CAMERA_UNAVAILABLE", self.call("capture_photo", camera="left_wrist")["code"])
        self.assertEqual(2, self.reader.starts[DEVICES["left_wrist"]])
        self.assertEqual(1, self.reader.stops[DEVICES["left_wrist"]])
        self.assertEqual("INVALID_CAMERA", self.call("capture_photo", camera="tof")["code"])
        self.preview()
        self.assertTrue(self.call("capture_photo")["ok"])
        self.reader.frozen = True
        time.sleep(.16)
        with patch.object(media, "FIRST_FRAME_S", .12):
            self.assertEqual("CAMERA_UNAVAILABLE", self.call("capture_photo")["code"])
        self.assertEqual(1, len(self.call("list")["files"]))

    def test_delayed_encode_does_not_make_an_old_frame_fresh(self):
        node = Mock()
        timer = threading.Event()
        with patch.object(media, "time") as clock:
            clock.monotonic.side_effect = [1., 2.5, 2.5, 2.6, 2.6]
            source = media._Source("head", node, timer, self.camera)
            node.latest_rgb.side_effect = [(True, (1.1, b"old")), (True, (2.55, b"new"))]
            self.assertEqual(b"new", source.take_frame().data)

    def test_capture_only_ignores_non_jpeg_then_accepts_jpeg(self):
        node = CameraPlugin({"capture_only": True}, "test", self.reader, None)
        with patch.object(node, "_encode_frame", side_effect=[
                ("depth", b"depth", None), ("jpeg", b"rgb", None)]):
            node._publish_frame({"source_stamp_ns": 1})
            self.assertIsNone(node.latest_rgb()[1])
            node._publish_frame({"source_stamp_ns": 2})
            self.assertEqual(b"rgb", node.latest_rgb()[1][1])

    def test_video_directory_replaced_after_admission(self):
        self.card.encoder = "unused"
        original = self.card._record
        folder = self.card.output / "videos"
        other = self.card.root / "other"
        other.mkdir()

        def replace_then_record(*args):
            folder.parent.mkdir(exist_ok=True)
            folder.symlink_to(other, target_is_directory=True)
            return original(*args)

        with patch.object(self.card, "_record", replace_then_record):
            reply = self.call("record_video")
            self.bundle.action_response_sent(reply["action_id"])
            _, status, result = self.await_slot()
        self.assertEqual(("error", "STORAGE_ERROR"), (status, result["code"]))
        self.assertFalse(self.reader.starts)
        self.assertEqual([], list(other.iterdir()))
        folder.unlink()
        self.assertTrue(self.call("capture_photo")["ok"])

    def test_encoder_write_timeout_reports_encoder_and_releases_stream(self):
        self.card.encoder = "unused"
        with patch.object(media, "socket") as sockets, patch.object(media, "subprocess"):
            writer = MagicMock()
            writer.sendall.side_effect = TimeoutError
            sockets.socketpair.return_value = (MagicMock(), writer)
            reply = self.call("record_video", duration_s=1)
            self.bundle.action_response_sent(reply["action_id"])
            _, status, result = self.await_slot()
        self.assertEqual(("error", "RECORD_FAILED"), (status, result["code"]))
        self.assertIn("FFmpeg", result["message"])
        self.assertFalse(self.camera.shared.streams)
        self.assertEqual([], list((self.card.output / "videos").iterdir()))

    def test_switching_wrist_keeps_recording_pinned_and_allows_new_capture(self):
        self.preview("left_wrist", ident="wrist")
        self.reader.frozen = True
        self.card.encoder = "unused"
        reply = self.call("record_video", camera="left_wrist")
        self.bundle.action_response_sent(reply["action_id"])
        self.preview("right_wrist", ident="wrist")
        _, status, result = self.await_slot()
        self.assertEqual(("error", "CAMERA_UNAVAILABLE"), (status, result["code"]))
        self.assertEqual([], self.call("list")["files"])
        self.reader.frozen = False
        saved = self.call("capture_photo", camera="right_wrist")
        self.assertEqual("captured", saved["state"])
        with Image.open(saved["file_path"]) as im:
            self.assertGreater(im.getpixel((320, 240))[2], 230)
        self.assertEqual("captured", self.call("capture_photo", camera="left_wrist")["state"])

    def test_stop_interrupts_wait_and_allows_restart(self):
        self.reader.frozen = True
        self.preview()
        entered = threading.Event()
        original = media._Source.wait_new

        def waiting(source):
            entered.set()
            return original(source)
        with patch.object(media._Source, "wait_new", waiting), ThreadPoolExecutor(1) as pool:
            photo = pool.submit(self.call, "capture_photo")
            self.assertTrue(entered.wait(1))
            self.assertEqual("CAPTURE_IN_PROGRESS", self.call("capture_photo")["code"])
            self.assertEqual("idle", self.call("stop")["state"])
            self.assertFalse(photo.result(1)["ok"])
        self.reader.frozen = False
        self.call("start")
        self.assertTrue(self.call("capture_photo")["ok"])
        self.assertEqual(1, len(self.call("list")["files"]))

    def test_recording_parameters_and_unavailable_encoder(self):
        self.preview()
        for bad in (0, -1, True, 1.1, 31, "1"):
            self.assertEqual("INVALID_DURATION", self.call("record_video", duration_s=bad)["code"])
        self.card.encoder = None
        self.assertEqual("ENCODER_UNAVAILABLE", self.call("record_video")["code"])
        self.assertTrue(self.call("capture_photo")["ok"])
        self.assertFalse(self.events)

    def test_encoder_failure_waits_for_admission_and_removes_partial(self):
        self.preview()
        self.card.encoder = "/no/such/ffmpeg"
        reply = self.call("record_video", duration_s=1)
        self.assertEqual("queued", reply["state"])
        self.assertFalse(self.completed.wait(.25))
        self.bundle.action_response_sent(reply["action_id"])
        ident, status, result = self.await_slot()
        self.assertEqual((str(reply["action_id"]), "error", "RECORD_FAILED"), (ident, status, result["code"]))
        self.assertEqual([], list((self.card.output / "videos").iterdir()))

    def test_busy_cancel_only_recorder_and_no_orphan(self):
        self.preview()
        self.reader.frozen = True
        self.card.encoder = "unused"
        accepted = self.call("record_video", camera="head")
        self.bundle.action_response_sent(accepted["action_id"])
        busy = self.call("record_video")
        self.assertNotIn("action_id", busy)
        self.assertEqual("RECORD_IN_PROGRESS", busy["code"])
        self.assertEqual("idle", self.call("cancel")["state"])
        self.assertEqual("cancelled", self.await_slot()[1])
        self.assertEqual(1, len(self.events))
        self.assertEqual([], self.call("list")["files"])
        self.assertFalse(self.reader.stops)

    @unittest.skipUnless(media.ffmpeg_executable(), "requires ffmpeg")
    def test_real_video_through_mcp_and_acp(self):
        for key in DEVICES:
            self.preview(key)
        handler = make_handler(lambda: self.bundle, "test", "y1")
        server = ThreadingHTTPServer(("127.0.0.1", 0), handler)
        self.addCleanup(server.server_close)
        threading.Thread(target=server.serve_forever, daemon=True).start()
        self.addCleanup(server.shutdown)
        for index, key in enumerate(DEVICES):
            with self.subTest(camera=key):
                self.verify_clip(server.server_port, key, index)
        self.assertEqual(Counter(DEVICES.values()), self.reader.starts)
        self.assertFalse(self.reader.stops)

    @unittest.skipUnless(media.ffmpeg_executable(), "requires ffmpeg")
    def test_record_standalone_without_camera_or_ros(self):
        bundle = DriverBundle([CanvasCard(self.card)])
        handler = make_handler(lambda: bundle, "test", "y1")
        server = ThreadingHTTPServer(("127.0.0.1", 0), handler)
        self.addCleanup(server.server_close)
        threading.Thread(target=server.serve_forever, daemon=True).start()
        self.addCleanup(server.shutdown)
        bundle.dispatch("vision_capture", {"action": "start"})
        with patch.object(CameraPlugin, "_ensure_ros", side_effect=AssertionError("Unexpected publisher")):
            for index, key in enumerate(DEVICES):
                with self.subTest(camera=key):
                    self.verify_clip(server.server_port, key, index, fps=30)
                    self.assertFalse(self.camera.shared.streams)
        self.assertEqual(Counter(DEVICES.values()), self.reader.starts)
        self.assertEqual(self.reader.starts, self.reader.stops)

    def verify_clip(self, port, key, index, fps=6):
        self.completed.clear()
        rpc = {"jsonrpc": "2.0", "id": index + 1, "method": "tools/call",
               "params": {"name": "vision_capture", "arguments": {
                   "action": "record_video", "camera": key, "duration_s": 1}}}
        req = Request(f"http://127.0.0.1:{port}/mcp", data=json.dumps(rpc).encode())
        with urlopen(req, timeout=3) as resp:
            reply = json.loads(json.load(resp)["result"]["content"][0]["text"])
        self.assertEqual("queued", reply["state"])
        ident, status, result = self.await_slot()
        self.assertEqual((reply["action_id"], "completed"), (ident, status), result)
        self.assertEqual(key, result["camera"])
        self.assertEqual(fps, reply["target_fps"])
        self.assertEqual(fps, result["fps"])
        self.assertEqual(fps, result["source_frames"] + result["repeated_frames"])
        self.assertEqual(result["source_frames"], result["source_fps"])
        self.assertEqual(result, self.call("info")["last_recording"]["result"])
        path = result["file_path"]
        # The image ships FFmpeg alone. Decode once, without duplicating or dropping frames.
        decoded = subprocess.run([
            self.card.encoder, "-hide_banner", "-nostats", "-xerror", "-i", path,
            "-map", "0:v:0", "-vf", "crop=4:4", "-fps_mode", "passthrough",
            "-pix_fmt", "rgb24", "-f", "rawvideo", "-",
        ], check=False, capture_output=True)
        log = decoded.stderr.decode(errors="replace")
        self.assertEqual(0, decoded.returncode, log)
        info = log.partition("Stream mapping:")[0]
        streams = [line for line in info.splitlines() if line.strip().startswith("Stream #0:")]
        self.assertEqual(1, len(streams), info)
        self.assertRegex(streams[0], r"\bVideo: h264\b.*\b640x480\b")
        self.assertIn("Duration: 00:00:01.00,", info)
        raw = decoded.stdout
        self.assertEqual(fps * 4 * 4 * 3, len(raw))
        self.assertGreater(min(raw[index::3]), 230)
        for channel in ({0, 1, 2} - {index}):
            self.assertLess(max(raw[channel::3]), 30)
        self.assertGreater(result["source_frames"], 1)
        saved, = self.call("list")["files"]
        self.assertEqual(result["channel_reply_path"], saved["channel_reply_path"])
        self.assertEqual(result["source_fps"], saved["source_fps"])
        self.assertTrue(self.call("delete", name=result["filename"])["ok"])
        self.assertFalse(Path(path).exists())

    @unittest.skipUnless(media.ffmpeg_executable(), "requires ffmpeg")
    def test_stalled_camera_fails_without_publishing_a_clip(self):
        self.preview("left_wrist")
        reply = self.call("record_video", camera="left_wrist", duration_s=3)
        self.bundle.action_response_sent(reply["action_id"])
        time.sleep(.45)
        self.reader.frozen = True
        _, status, result = self.await_slot()
        self.assertEqual(("error", "CAMERA_UNAVAILABLE"), (status, result["code"]))
        self.assertEqual([], self.call("list")["files"])
        self.assertFalse(list((self.card.output / "videos").iterdir()))

    @unittest.skipUnless(media.ffmpeg_executable(), "requires ffmpeg")
    def test_cancelling_live_encoder_and_source_loss(self):
        self.preview()
        for stop in (True, False):
            self.completed.clear()
            r = self.call("record_video", duration_s=4)
            self.bundle.action_response_sent(r["action_id"])
            time.sleep(.35)
            if stop:
                self.assertEqual("idle", self.call("stop")["state"])
                self.assertEqual("cancelled", self.await_slot()[1])
                self.call("start")
            else:
                self.bundle.dispatch("camera", {"action": "stop", "instance_id": "head"})
                _, status, res = self.await_slot()
                self.assertEqual(("error", "CAMERA_UNAVAILABLE"), (status, res["code"]))
            self.assertFalse(list((self.card.output / "videos").iterdir()))
