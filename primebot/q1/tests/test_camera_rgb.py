"""Check camera lifecycle, metadata and framing without opening a device."""

import os
import sys
import time
import unittest
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path
from threading import Condition, Event, Lock
from types import SimpleNamespace
from unittest.mock import Mock, patch

import yaml

from common.camera_info import parse
from common.vendor_runtime import DriverBundle

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

import camera_rgb
from camera_rgb import CameraRgbCard, JpegPipe, MjpegPipe, jpeg_size


JPEG_640X464 = bytes.fromhex("ffd8 ffc0 000b 08 01d0 0280 01 011100 ffd9")


class CameraLifecycleTest(unittest.TestCase):
    def test_dispatch_reports_camera_metadata_and_state(self):
        config_path = Path(camera_rgb.__file__).with_name("config.yaml")
        config = yaml.safe_load(config_path.read_text(encoding="utf-8"))
        ros = SimpleNamespace(ctx_core=None, executor_core=Mock())
        modules = {
            "rclpy.node": SimpleNamespace(Node=Mock()),
            "rclpy.qos": SimpleNamespace(QoSProfile=Mock(), ReliabilityPolicy=Mock()),
            "sensor_msgs.msg": SimpleNamespace(CompressedImage=Mock()),
            "std_msgs.msg": SimpleNamespace(String=Mock()),
        }
        with patch.dict(sys.modules, modules), patch.dict(os.environ, {"Q1_CAMERA_ISP_DEVICE": ""}):
            from primebot.q1.main import build_plugins

            bundle = DriverBundle(build_plugins(config, "test_q1", ros))

        card = next(plugin for plugin in bundle.plugins if plugin.PREFIX == "camera_rgb")
        definition, = [tool for tool in bundle.get_all_tools() if tool["name"] == card.PREFIX]
        self.assertEqual(definition["type"], "sensor")
        self.assertEqual(definition["topic_out"], [{"topic": "/test_q1/camera_rgb", "format": "image/jpeg"}])

        with patch.object(camera_rgb, "Thread") as worker:
            worker.return_value.is_alive.return_value = False
            started = bundle.dispatch("camera_rgb", {"action": "start"})
            self.assertIsInstance(started, dict)
            self.assertEqual(started["state"], "running")
            self.assertFalse(started["available"])
            self.assertEqual(card.dispatch("info", {})["state"], "starting")
            card._clear_frame("capture interrupted")
            self.assertEqual(card.dispatch("info", {})["state"], "reconnecting")

            stamp = SimpleNamespace(sec=123, nanosec=456)
            card.node.get_clock().now().to_msg.return_value = stamp
            card._accept_frame(JPEG_640X464, jpeg_size(JPEG_640X464))
            self.assertTrue(card._publish_latest())
            card.publisher.publish.assert_called_once()
            message, = card.publisher.publish.call_args.args
            self.assertEqual(message.format, "jpeg")
            self.assertEqual(message.header.frame_id, "primebot_q1_head_camera_optical")
            self.assertIs(message.header.stamp, stamp)
            self.assertEqual(bytes(message.data), JPEG_640X464)

            info = card.dispatch("info", {})
            self.assertEqual(info["state"], "running")
            declaration = parse(info["camera_info"][0])
            self.assertEqual((declaration.topic, declaration.format), ("/test_q1/camera_rgb", "image/jpeg"))
            self.assertEqual((declaration.width, declaration.height), (640, 464))
            stopped = bundle.dispatch("camera_rgb", {"action": "stop"})
            self.assertIsInstance(stopped, dict)
            self.assertEqual(stopped["state"], "idle")

    def test_mjpeg_framing_and_jpeg_dimensions(self):
        jpeg = JPEG_640X464
        header = b"--ffmpeg\r\nContent-Type: image/jpeg\r\nContent-Length: "
        pipe = MjpegPipe(-1, Event())
        pipe.buffer.extend(header + str(len(jpeg)).encode() + b"\r\n\r\n" + jpeg)
        self.assertEqual(jpeg_size(pipe.next_frame(0)), (640, 464))

        pipe.buffer.extend(header + b"invalid\r\n\r\n")
        with self.assertRaises(ValueError):
            pipe.next_frame(0)
        with self.assertRaises(ValueError):
            jpeg_size(jpeg[:-2])

    def test_native_jpeg_framing_handles_split_markers_and_multiple_frames(self):
        pipe = JpegPipe(-1, Event())
        jpeg = JPEG_640X464
        chunks = iter([b"noise\xff", jpeg[1:-1], jpeg[-1:] + jpeg])

        def fill(_deadline):
            pipe.buffer.extend(next(chunks))

        with patch.object(pipe, "_fill", side_effect=fill):
            self.assertEqual(pipe.next_frame(1), jpeg)
            self.assertEqual(pipe.next_frame(1), jpeg)
        self.assertFalse(pipe.buffer)
        pipe.buffer.extend(b"\xff\xd8" + b"x" * 32 + b"\xff\xd9")
        with patch.object(camera_rgb, "FRAME_LIMIT", 16):
            with self.assertRaises(ValueError):
                pipe.next_frame(1)

    def test_native_isp_publishes_directly_and_stops(self):
        config = yaml.safe_load(Path(camera_rgb.__file__).with_name("config.yaml").read_text(encoding="utf-8"))
        modules = {
            "rclpy.node": SimpleNamespace(Node=Mock()),
            "rclpy.qos": SimpleNamespace(QoSProfile=Mock(), ReliabilityPolicy=Mock()),
            "sensor_msgs.msg": SimpleNamespace(CompressedImage=Mock()),
        }
        with patch.dict(sys.modules, modules), patch.dict(os.environ, {"Q1_CAMERA_ISP_DEVICE": "/dev/q1-camera"}):
            card = CameraRgbCard("test_q1", SimpleNamespace(ctx_core=None, executor_core=Mock()), config["camera_rgb"])

        self.assertNotIn("multipartmux", card.command)
        with patch.object(camera_rgb, "Thread") as worker:
            worker.return_value.is_alive.return_value = False
            card.dispatch("start", {})
            worker.assert_called_once()
            self.assertIsNone(card.publish_thread)
            card._accept_frame(JPEG_640X464, (640, 464))
            card.publisher.publish.assert_called_once()
            self.assertIsNone(card.pending_frame)
            self.assertEqual(card.info()["frame_count"], 1)
            self.assertEqual(card.dispatch("stop", {})["state"], "idle")

    def test_capture_retries_after_read_timeout(self):
        card = CameraRgbCard.__new__(CameraRgbCard)
        card.data_lock = Lock()
        card.stopping = Event()
        card.frame_generation = 0
        card.pending_frame = b"old frame"
        card.last_frame = time.monotonic()

        with patch.object(card.stopping, "wait", return_value=False) as backoff:
            def read_frame():
                if not backoff.called:
                    raise TimeoutError("camera read timed out")
                self.assertEqual(card.error, "camera read timed out")
                self.assertIsNone(card.pending_frame)
                self.assertIsNone(card.last_frame)
                card.stopping.set()

            card._read_stream = read_frame
            card._stream()

        backoff.assert_called_once()
        self.assertTrue(card.stopping.is_set())

    def test_capture_failure_can_clear_state_during_dds_publish(self):
        entered = Event()
        release = Event()

        def publish(_):
            entered.set()
            if not release.wait(timeout=3):
                raise TimeoutError("test did not release publish")

        card = CameraRgbCard.__new__(CameraRgbCard)
        card.data_lock = Lock()
        card.stopping = Event()
        card.frame_generation = 0
        card.frame_count = 0
        card.pending_frame = (b"jpeg", (960, 696), time.monotonic(), None)
        card.message_type = lambda: SimpleNamespace(header=SimpleNamespace())
        card.publisher = SimpleNamespace(publish=publish)

        with ThreadPoolExecutor(max_workers=2) as workers:
            result = workers.submit(card._publish_latest)
            try:
                self.assertTrue(entered.wait(timeout=2))
                workers.submit(card._clear_frame, "capture interrupted").result(timeout=1)
            finally:
                release.set()
            self.assertFalse(result.result(timeout=2))

        self.assertEqual(card.error, "capture interrupted")
        self.assertIsNone(card.last_frame)
        self.assertEqual(card.dimensions, (None, None))

    def test_stop_shares_one_timeout_between_workers(self):
        class Worker:
            def __init__(self, clock, elapsed):
                self.clock = clock
                self.elapsed = elapsed
                self.waited = None

            def join(self, timeout):
                self.waited = timeout
                self.clock.now += min(timeout, self.elapsed)

            def is_alive(self):
                return self.waited < self.elapsed

        card = CameraRgbCard.__new__(CameraRgbCard)
        card.data_lock = Lock()
        card.frame_ready = Condition(card.data_lock)
        card.stopping = Event()
        clock = SimpleNamespace(now=0)
        card.thread = Worker(clock, 3)
        card.publish_thread = Worker(clock, 5)

        with patch.object(camera_rgb, "time", SimpleNamespace(monotonic=lambda: clock.now)):
            with self.assertRaisesRegex(RuntimeError, "仍在停止"):
                card._pause()

        self.assertEqual(clock.now, camera_rgb.STOP_TIMEOUT)
        self.assertEqual(card.publish_thread.waited, 1)
