"""Check camera lifecycle, metadata and framing without opening a device."""

import importlib.util
import json
import os
import subprocess
import sys
import tempfile
import time
import unittest
from io import BytesIO
from pathlib import Path
from threading import Event, Lock
from types import SimpleNamespace
from unittest.mock import Mock, patch

import yaml

from common.camera_info import parse, resolve_half_fov
from common.vendor_runtime import DriverBundle, make_handler
from primebot.q1.camera_calibration import load_calibration

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

import camera_rgb
from camera_rgb import CameraRgbCard, JpegPipe


JPEG_640X464 = bytes.fromhex("ffd8 ffc0 000b 08 01d0 0280 01 011100 ffd9")


def stamped(ns, seq=42, event="E"):
    payload = f"Q1TS1:{ns:016x}:{seq:08x}:{event}".encode("ascii")
    tag = b"\xff\xef" + (2 + len(payload)).to_bytes(2, "big") + payload
    return JPEG_640X464[:2] + tag + JPEG_640X464[2:]


def example_calibration():
    return {
        "camera_name": camera_rgb.FRAME_ID, "image_width": 640, "image_height": 464,
        "camera_matrix": {"rows": 3, "cols": 3, "data": [450, 0, 320, 0, 455, 232, 0, 0, 1]},
        "distortion_model": "plumb_bob",
        "distortion_coefficients": {"rows": 1, "cols": 5, "data": [-0.1, 0.02, 0, 0, 0]},
        "checkerboard": {"measured_on": "2026-01-01", "inner_corners": [9, 6], "square_mm": 25,
                         "train_views": 20, "test_views": 5,
                         "train_rms_px": 0.3, "worst_test_rms_px": 0.5},
    }


class CameraLifecycleTest(unittest.TestCase):
    def test_untrusted_calibration_files_do_not_supply_geometry(self):
        with tempfile.TemporaryDirectory() as tmp:
            path = Path(tmp) / "camera_rgb.yaml"
            for key, value in (
                ("camera_name", "another_camera"), ("image_width", True),
                ("distortion_model", "fisheye"), ("camera_matrix.data", [0] * 9),
                ("camera_matrix.data", [float("inf"), 0, 320, 0, 450, 232, 0, 0, 1]),
                ("distortion_coefficients.data", [0] * 4),
                ("distortion_coefficients.data", [float("nan")] * 5),
                ("distortion_coefficients.data", [-0.4, 0.01, 0, 0, 0]),
                ("checkerboard", None), ("checkerboard.train_views", 5),
                ("checkerboard.test_views", 0), ("checkerboard.worst_test_rms_px", 1.01),
            ):
                with self.subTest(key=key, value=value):
                    doc = example_calibration()
                    parent, _, field = key.rpartition(".")
                    (doc[parent] if parent else doc)[field] = value
                    path.write_text(yaml.safe_dump(doc))
                    self.assertEqual(load_calibration(path), (None, "invalid"))

    def test_calibration_declared_before_stream_and_checked_at_each_frame(self):
        modules = {
            "rclpy.node": SimpleNamespace(Node=Mock()),
            "rclpy.qos": SimpleNamespace(QoSProfile=Mock(), ReliabilityPolicy=Mock()),
            "sensor_msgs.msg": SimpleNamespace(CompressedImage=Mock()),
        }
        with tempfile.TemporaryDirectory() as tmp, patch.dict(sys.modules, modules), patch.dict(
                os.environ, {"Q1_CAMERA_ISP_DEVICE": "/dev/q1-camera", "Q1_CAMERA_ISP_TCP": ""}), \
                patch.object(camera_rgb, "Thread") as worker:
            worker.return_value.is_alive.return_value = False
            path = Path(tmp) / "camera_rgb.yaml"
            card = CameraRgbCard("test", SimpleNamespace(ctx_core=None, executor_core=Mock()),
                                 {"calibration_file": str(path)})
            card.start()
            card._publish_frame(JPEG_640X464)
            self.assertEqual(card.info()["calibration_status"], "missing")
            self.assertEqual(card.info()["intrinsics_error"], "camera_intrinsics_missing")
            card.dispatch("stop", {})

            doc = example_calibration()
            doc["distortion_coefficients"]["data"] = [0.] * 5
            path.write_text(yaml.safe_dump(doc))
            idle = CameraRgbCard("test", SimpleNamespace(ctx_core=None, executor_core=Mock()),
                                 {"calibration_file": str(path), "max_width": 960})
            self.assertEqual(idle.info()["calibration_status"], "resolution_mismatch")
            self.assertEqual(idle.info()["intrinsics_error"], "camera_intrinsics_resolution_mismatch")
            self.assertIsNone(idle.info()["camera_info"][0]["K"])
            idle.stop()
            card.dispatch("start", {})
            initial = card.info()
            self.assertFalse(initial["available"])
            self.assertIsNone(initial["timestamp_error"])
            self.assertEqual(initial["calibration_status"], "valid")
            self.assertEqual(initial["camera_info"][0]["K"], doc["camera_matrix"]["data"])
            self.assertIsNone(initial["intrinsics_error"])
            card._publish_frame(JPEG_640X464)
            info = card.info()
            self.assertEqual(info["calibration_status"], "valid")
            self.assertIsNone(info["intrinsics_error"])
            self.assertIsNone(info["capture_event"])
            self.assertEqual(info["timestamp_error"], "rgb_depth_frame_unverified")
            decl = parse(info["camera_info"][0])
            self.assertEqual(decl.source, "measured")
            self.assertFalse(info["rectified"])
            self.assertEqual(bytes(card.publisher.publish.call_args.args[0].data), JPEG_640X464)
            self.assertEqual(decl.K, tuple(doc["camera_matrix"]["data"]))
            self.assertEqual(decl.D, tuple(doc["distortion_coefficients"]["data"]))
            self.assertEqual(decl.distortion_model, "pinhole")
            self.assertEqual(resolve_half_fov(decl)[1], "derived-from-K")
            self.assertEqual(decl.vendor["undistortion"], {"state": "raw"})
            self.assertEqual(decl.vendor["frame_id"], camera_rgb.FRAME_ID)
            self.assertEqual(info["camera_info"], initial["camera_info"])
            published = card.publisher.publish.call_count
            card._publish_frame(JPEG_640X464.replace(bytes.fromhex("01d0"), bytes.fromhex("01e0")))
            info = card.info()
            self.assertEqual(card.publisher.publish.call_count, published)
            self.assertFalse(info["available"])
            self.assertEqual(info["calibration_status"], "resolution_mismatch")
            self.assertEqual(info["intrinsics_error"], "camera_intrinsics_resolution_mismatch")
            self.assertIsNone(info["timestamp_error"])
            self.assertIn("expected 640x464", info["error"])
            self.assertIn("received 640x480", info["error"])
            self.assertIn("camera_rgb.max_width", info["error"])
            self.assertIsNone(info["camera_info"][0]["K"])
            self.assertEqual(info["camera_info"][0]["source"], "unknown")
            card._clear_frame("relay disconnected")
            disconnected = card.info()
            self.assertFalse(disconnected["available"])
            self.assertEqual(disconnected["error"], "relay disconnected")
            self.assertEqual(disconnected["calibration_status"], "valid")
            self.assertIsNone(disconnected["intrinsics_error"])
            self.assertEqual(disconnected["camera_info"], initial["camera_info"])
            # A relay running max_width=800 sends 800x580 even if Orin expects 640x464.
            card._publish_frame(JPEG_640X464.replace(bytes.fromhex("01d0 0280"), bytes.fromhex("0244 0320")))
            self.assertIn("received 800x580", card.info()["error"])
            self.assertEqual(card.publisher.publish.call_count, published)
            card._publish_frame(JPEG_640X464)
            self.assertIsNone(card.info()["error"])
            self.assertIsNone(card.info()["intrinsics_error"])
            self.assertEqual(card.publisher.publish.call_count, published + 1)
            self.assertEqual(card.info()["camera_info"], initial["camera_info"])
            card.dispatch("stop", {})
            path.write_text("[bad yaml")
            card.dispatch("start", {})
            card._publish_frame(JPEG_640X464)
            self.assertTrue(card.info()["available"])
            self.assertEqual(card.info()["calibration_status"], "invalid")
            self.assertEqual(card.info()["intrinsics_error"], "camera_intrinsics_invalid")
            self.assertIsNone(card.info()["camera_info"][0]["D"])
            card.stop()

    def test_standard_image_publishes_raw_but_never_fakes_correction(self):
        modules = {
            "rclpy.node": SimpleNamespace(Node=Mock()),
            "rclpy.qos": SimpleNamespace(QoSProfile=Mock(), ReliabilityPolicy=Mock()),
            "sensor_msgs.msg": SimpleNamespace(CompressedImage=Mock),
            "cv2": None,
        }
        with tempfile.TemporaryDirectory() as tmp, patch.dict(sys.modules, modules), patch.dict(
                os.environ, {"Q1_CAMERA_ISP_DEVICE": "/dev/q1-camera", "Q1_CAMERA_ISP_TCP": ""}), \
                patch.object(camera_rgb, "Thread") as worker:
            worker.return_value.is_alive.return_value = False
            ros = SimpleNamespace(ctx_core=None, executor_core=Mock())
            path = Path(tmp) / "camera_rgb.yaml"
            path.write_text(yaml.safe_dump(example_calibration()))
            cfg = {"calibration_file": str(path)}
            raw = CameraRgbCard("test", ros, cfg)
            initial = raw.info()["camera_info"][0]
            self.assertEqual(resolve_half_fov(parse(initial)), (None, "unknown"))
            raw.start()
            raw._publish_frame(JPEG_640X464)
            self.assertEqual(bytes(raw.publisher.publish.call_args.args[0].data), JPEG_640X464)
            info = raw.info()
            self.assertEqual(info["camera_info"][0], initial)
            self.assertEqual(info["calibration_status"], "rectification_required")
            self.assertEqual(info["intrinsics_error"], "camera_intrinsics_rectification_required")
            decl = parse(initial)
            self.assertIsNone(decl.K)
            self.assertIsNone(decl.D)
            self.assertEqual((decl.source, decl.distortion_model), ("unknown", "unknown"))
            self.assertEqual(decl.vendor["undistortion"], {"state": "raw"})
            self.assertEqual(load_calibration(path), (example_calibration(), "loaded"))
            raw.stop()
            worker.reset_mock()
            requested = CameraRgbCard("test", ros, dict(cfg, rectify=True))
            with self.assertRaisesRegex(ValueError, "Dockerfile.rectify"):
                requested.dispatch("start", {})
            # Exercise the real tools/call error mapping without opening a port.
            rpc = json.dumps({"jsonrpc": "2.0", "id": 1, "method": "tools/call",
                              "params": {"name": "camera_rgb", "arguments": {"action": "start"}}}).encode()
            bundle = DriverBundle([requested])
            handler_type = make_handler(lambda: bundle, "test", "test")
            handler = handler_type.__new__(handler_type)
            handler.path = "/mcp"
            handler.headers = {"Content-Length": str(len(rpc))}
            handler.rfile = BytesIO(rpc)
            handler.send_json = Mock()
            with patch("traceback.print_exc") as trace:
                handler.do_POST()
            trace.assert_not_called()
            error = handler.send_json.call_args.args[1]["error"]
            self.assertEqual(error["code"], -32602)
            self.assertIn("Dockerfile.rectify", error["message"])
            worker.assert_not_called()
            info = requested.info()
            self.assertFalse(info["available"])
            self.assertFalse(info["rectified"])
            self.assertEqual(info["calibration_status"], "rectification_failed")
            self.assertEqual(info["intrinsics_error"], "camera_intrinsics_rectification_failed")
            self.assertIsNone(info["timestamp_error"])
            self.assertIn("Dockerfile.rectify", info["error"])
            self.assertIsNone(info["camera_info"][0]["K"])
            requested.stop()

    @unittest.skipUnless(importlib.util.find_spec("cv2"), "needs OpenCV")
    def test_rectification_matches_published_pixels_and_keeps_capture_time(self):
        import cv2
        import numpy as np

        modules = {
            "rclpy.node": SimpleNamespace(Node=Mock()),
            "rclpy.qos": SimpleNamespace(QoSProfile=Mock(), ReliabilityPolicy=Mock()),
            "sensor_msgs.msg": SimpleNamespace(CompressedImage=Mock()),
        }
        doc = example_calibration()
        doc["distortion_coefficients"]["data"] = [-0.32, 0.10, 0.001, -0.003, 0]
        k = np.array(doc["camera_matrix"]["data"], float).reshape(3, 3)
        d = np.array(doc["distortion_coefficients"]["data"])
        marker = np.zeros((464, 640), np.uint8)
        cv2.circle(marker, (98, 95), 5, 255, -1)
        jpeg = cv2.imencode(".jpg", marker)[1].tobytes()
        tagged = stamped(123_456_789_000).replace(JPEG_640X464[2:], jpeg[2:])
        with tempfile.TemporaryDirectory() as tmp, patch.dict(sys.modules, modules), patch.dict(
                os.environ, {"Q1_CAMERA_ISP_DEVICE": "", "Q1_CAMERA_ISP_TCP": "10.1.1.100:15749"}), \
                patch.object(camera_rgb, "Thread") as worker:
            worker.return_value.is_alive.return_value = False
            path = Path(tmp) / "camera_rgb.yaml"
            cfg = {"calibration_file": str(path), "rectify": True}
            card = CameraRgbCard("test", SimpleNamespace(ctx_core=None, executor_core=Mock()), cfg)
            card.start()
            card._publish_frame(jpeg)
            self.assertEqual(bytes(card.publisher.publish.call_args.args[0].data), jpeg)
            self.assertEqual(card.info()["calibration_status"], "missing")
            self.assertFalse(card.info()["rectified"])
            card.dispatch("stop", {})
            path.write_text(yaml.safe_dump(doc))
            card.dispatch("start", {})
            before = card.info()["camera_info"][0]
            self.assertEqual(before["D"], [0.] * 5)
            self.assertEqual(before["vendor"]["undistortion"], {"state": "rectified"})
            card.clock_offset_ns = 10_000_000_000
            with patch.object(time, "monotonic_ns", return_value=134_000_000_000), \
                    patch.object(time, "time_ns", return_value=1_800_000_000_000_000_000):
                card._publish_frame(tagged)
            msg, = card.publisher.publish.call_args.args
            info = card.info()
            decl = parse(info["camera_info"][0])
            self.assertEqual(before, info["camera_info"][0])
            self.assertEqual(decl.pipeline[-3:], ("jpegdec", "primebot/q1/undistort", "jpegenc"))
            self.assertTrue(info["rectified"])
            self.assertEqual(decl.source, "derived-from-K")
            self.assertEqual(resolve_half_fov(decl)[1], "derived-from-K")
            self.assertIsNone(info["intrinsics_error"])
            self.assertEqual(decl.D, (0.,) * 5)
            self.assertEqual(decl.vendor["frame_id"], msg.header.frame_id)
            self.assertEqual((msg.header.stamp.sec, msg.header.stamp.nanosec), (1_799_999_999, 456789000))
            self.assertEqual(info["capture_stamp_ns"], 123_456_789_000)
            self.assertEqual(info["header_stamp_ms"], 1_799_999_999_456)
            self.assertEqual(decl.vendor["clock_reference"]["timestamp_basis"], "host_realtime")
            self.assertEqual(info["capture_sequence"], 42)
            self.assertEqual(info["capture_event"], "end_of_frame")
            new_k = np.array(decl.K).reshape(3, 3)
            self.assertAlmostEqual(new_k[0, 0] / k[0, 0], new_k[1, 1] / k[1, 1])
            expected = cv2.undistortPoints(np.array([[[98., 95.]]]), k, d, P=new_k).reshape(2)
            img = cv2.imdecode(np.frombuffer(msg.data, np.uint8), cv2.IMREAD_GRAYSCALE)
            self.assertEqual(img.shape, (464, 640))
            y, x = np.where(img > 128)
            np.testing.assert_allclose([x.mean(), y.mean()], expected, atol=0.7)
            card._publish_frame(JPEG_640X464)
            self.assertIn("Cannot decode", card.info()["error"])
            self.assertFalse(card.info()["available"])
            self.assertEqual(card.publisher.publish.call_count, 2)
            card._publish_frame(cv2.imencode(".jpg", marker[:320])[1].tobytes())
            self.assertEqual(card.info()["calibration_status"], "resolution_mismatch")
            self.assertEqual(card.publisher.publish.call_count, 2)
            card._publish_frame(jpeg)
            self.assertEqual(card.info()["timestamp_error"], "rgb_depth_frame_unverified")
            self.assertIsNone(card.info()["error"])
            card.dispatch("stop", {})
            self.assertEqual(card.info()["camera_info"][0], before)
            path.write_text(yaml.safe_dump(example_calibration()))
            card.dispatch("start", {})
            card._publish_frame(jpeg)
            self.assertNotEqual(parse(card.info()["camera_info"][0]).K, decl.K)
            card.stop()

    def test_dispatch_reports_camera_metadata_and_state(self):
        config_path = Path(camera_rgb.__file__).with_name("config.yaml")
        config = yaml.safe_load(config_path.read_text(encoding="utf-8"))
        self.assertFalse(config["camera_rgb"]["rectify"])
        ros = SimpleNamespace(ctx_core=None, executor_core=Mock())
        modules = {
            "rclpy.node": SimpleNamespace(Node=Mock()),
            "rclpy.qos": SimpleNamespace(QoSProfile=Mock(), ReliabilityPolicy=Mock()),
            "sensor_msgs.msg": SimpleNamespace(CompressedImage=Mock()),
        }
        source = {"Q1_CAMERA_ISP_DEVICE": "/dev/q1-camera", "Q1_CAMERA_ISP_TCP": "auto"}
        with patch.dict(sys.modules, modules), patch.dict(os.environ, source):
            card = CameraRgbCard("test_q1", ros, config["camera_rgb"])
            bundle = DriverBundle([card])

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

            worker.assert_called_once()
            with patch.object(time, "monotonic_ns", return_value=123_500_000_000), \
                    patch.object(time, "time_ns", return_value=1_800_000_000_000_000_000):
                card._publish_frame(stamped(123_456_789_000, 0xffffffff, "S"))
            card.publisher.publish.assert_called_once()
            message, = card.publisher.publish.call_args.args
            self.assertEqual(message.format, "jpeg")
            self.assertEqual(message.header.frame_id, "primebot_q1_head_camera_optical")
            self.assertEqual((message.header.stamp.sec, message.header.stamp.nanosec), (1_799_999_999, 956789000))
            card.node.get_clock.assert_not_called()
            self.assertEqual(bytes(message.data), JPEG_640X464)

            info = card.dispatch("info", {})
            self.assertEqual(info["state"], "running")
            self.assertEqual(info["capture_stamp_ns"], 123_456_789_000)
            self.assertEqual(info["capture_sequence"], 0xffffffff)
            self.assertEqual(info["capture_event"], "start_of_exposure")
            self.assertIsNone(info["timestamp_error"])
            declaration = parse(info["camera_info"][0])
            self.assertEqual(declaration.vendor["clock_id"], "host_realtime")
            self.assertEqual(declaration.vendor["timestamp_semantics"], "source_capture_mapped")
            self.assertEqual(declaration.vendor["clock_reference"], {
                "domain_id": "test_q1", "clock_id": "host_realtime", "timestamp_basis": "host_realtime",
            })
            self.assertEqual(started["camera_info"][0]["vendor"], declaration.vendor)
            self.assertNotIn("body_mount", declaration.vendor)
            self.assertEqual((declaration.topic, declaration.format), ("/test_q1/camera_rgb", "image/jpeg"))
            self.assertEqual((declaration.width, declaration.height), (640, 464))
            card._clear_frame("reconnecting")
            self.assertIsNone(card.info()["capture_stamp_ns"])
            for frame in [stamped(123_456_789_000), stamped(120_000_000_000), JPEG_640X464]:
                card._publish_frame(frame)
                msg, = card.publisher.publish.call_args.args
                self.assertEqual((msg.header.stamp.sec, msg.header.stamp.nanosec), (0, 0))
                self.assertEqual(bytes(msg.data), JPEG_640X464)
                self.assertEqual(card.info()["timestamp_error"], "rgb_depth_frame_unverified")
                self.assertIsNone(card.info()["capture_event"])
                self.assertIsNone(card.info()["header_stamp_ms"])
            with patch.object(time, "monotonic_ns", return_value=124_010_000_000), \
                    patch.object(time, "time_ns", return_value=1_800_000_000_510_000_000):
                card._publish_frame(stamped(124_000_000_000, 0))
            self.assertEqual(card.info()["capture_sequence"], 0)
            self.assertEqual(card.info()["capture_event"], "end_of_frame")
            stopped = bundle.dispatch("camera_rgb", {"action": "stop"})
            self.assertIsInstance(stopped, dict)
            self.assertEqual(stopped["state"], "idle")
            self.assertIsNone(stopped["capture_stamp_ns"])

    def relay_card(self):
        modules = {
            "rclpy.node": SimpleNamespace(Node=Mock()),
            "rclpy.qos": SimpleNamespace(QoSProfile=Mock(), ReliabilityPolicy=Mock()),
            "sensor_msgs.msg": SimpleNamespace(CompressedImage=Mock),
        }
        with patch.dict(sys.modules, modules), patch.dict(
                os.environ, {"Q1_CAMERA_ISP_DEVICE": "", "Q1_CAMERA_ISP_TCP": "10.1.1.100:15749"}):
            card = CameraRgbCard("test", SimpleNamespace(ctx_core=None, executor_core=Mock()), {})
        card.thread = Mock()
        card.thread.is_alive.return_value = False
        self.addCleanup(card.stop)
        return card

    def test_corrupt_frames_do_not_restart_a_healthy_clock_session(self):
        card = self.relay_card()
        card.rectifier = Mock()
        card.rectifier.apply.side_effect = [JPEG_640X464, ValueError("bad JPEG"), JPEG_640X464]
        frames = [stamped(1_010_000_000), b"\xff\xd8\xff\xd9", stamped(1_020_000_000),
                  stamped(1_030_000_000), EOFError]
        with patch.object(JpegPipe, "relay_clock", return_value=(9_000_000_000, 1_000_000_000, 1_000_000)) as hello, \
                patch.object(JpegPipe, "next_frame", side_effect=frames), \
                patch.object(time, "monotonic_ns", return_value=10_050_000_000), \
                patch.object(time, "time_ns", return_value=1_800_000_000_050_000_000), self.assertRaises(EOFError):
            card._read_frames(-1, connected_ns=10_000_000_000)
        hello.assert_called_once()
        stamps = [call.args[0].header.stamp for call in card.publisher.publish.call_args_list]
        self.assertEqual([(s.sec, s.nanosec) for s in stamps],
                         [(1_800_000_000, 10_000_000), (1_800_000_000, 30_000_000)])
        self.assertIsNone(card.info()["error"])
        self.assertEqual(card.info()["frame_count"], 2)

    def test_relay_reboot_reanchors_time_and_legacy_stream_remains_unverified(self):
        card = self.relay_card()
        card.last_capture_ns = 999_000_000_000
        hello = b"Q1CLK1:000000003b9aca00\n"  # ISP boot clock at 1 s
        frame = stamped(1_015_000_000)
        chunks = iter([hello[:6], hello[6:] + frame + frame, b"", frame, b""])
        with patch.object(JpegPipe, "_fill", autospec=True) as fill, \
                patch.object(time, "monotonic_ns", side_effect=[
                    10_001_000_000, 10_025_000_000, 10_025_000_000, 10_026_000_000]), \
                patch.object(time, "time_ns", return_value=1_800_000_000_000_000_000):
            def feed(pipe, deadline):
                data = next(chunks)
                if not data:
                    raise EOFError
                pipe.buffer.extend(data)
            fill.side_effect = feed
            with self.assertRaises(EOFError):
                card._read_frames(-1, connected_ns=10_000_000_000)
            first, duplicate = [call.args[0] for call in card.publisher.publish.call_args_list]
            self.assertEqual((first.header.stamp.sec, first.header.stamp.nanosec), (1_799_999_999, 990000000))
            self.assertEqual((duplicate.header.stamp.sec, duplicate.header.stamp.nanosec), (0, 0))
            self.assertEqual(card.info()["handshake_ms"], 1.0)
            with patch.object(JpegPipe, "relay_clock", side_effect=TimeoutError), self.assertRaises(TimeoutError):
                card._read_frames(-1, connected_ns=10_018_000_000)
            self.assertIsNone(card.clock_offset_ns)
            self.assertIsNone(card.handshake_ns)
            self.assertEqual(card.last_capture_ns, 0)
            self.assertEqual(card.last_header_ns, 1_799_999_999_990_000_000)
            with self.assertRaises(EOFError):
                card._read_frames(-1, connected_ns=10_020_000_000)
            self.assertEqual(card.info()["capture_stamp_ns"], 1_015_000_000)
            self.assertIsNone(card.info()["header_stamp_ms"])
            self.assertEqual(card.info()["capture_event"], "end_of_frame")
            self.assertEqual(card.info()["timestamp_error"], "rgb_depth_frame_unverified")
            self.assertEqual(bytes(card.publisher.publish.call_args.args[0].data), JPEG_640X464)

    def replay_relay(self, frames, probe, setup_ns=0):
        """Replay (elapsed seconds, V4L2 ns) on a single stream with a separate clock socket."""
        card = self.relay_card()
        card.message_type = lambda: SimpleNamespace(header=SimpleNamespace(stamp=SimpleNamespace()))
        host, unix = 10**12, 1_800_000_000 * 10**9
        elapsed = setup_ns
        hello = b"Q1CLK1:000000003b9aca00\n"  # Board starts at 1 second.
        initial = True
        samples = iter(frames)
        readings = []

        def feed(pipe, deadline):
            nonlocal elapsed, initial
            self.assertFalse(card.data_lock.locked(), "reading the wire must not block info()")
            if pipe.fd == 2:
                reply, delay = probe(hello, elapsed)
                elapsed += delay
                pipe.buffer.extend(reply)
            elif initial:
                initial = False
                pipe.buffer.extend(hello)
            else:
                item = next(samples, None)
                if item is None:
                    raise EOFError
                seconds, stamp = item
                elapsed = seconds * 10**9
                pipe.buffer.extend(stamped(stamp))

        clock = SimpleNamespace(monotonic_ns=lambda: host + elapsed, monotonic=lambda: (host + elapsed) / 1e9,
                                time_ns=lambda: unix + elapsed)
        publish = card._publish_frame

        def record(frame):
            publish(frame)
            info = card.info()
            self.assertTrue(info["available"])
            header = card.publisher.publish.call_args.args[0].header.stamp
            readings.append((header.sec * 10**9 + header.nanosec, info["timestamp_error"], info["capture_stamp_ns"]))

        with patch.object(camera_rgb, "time", clock), patch.object(camera_rgb.socket, "create_connection") as dial, \
                patch.object(JpegPipe, "_fill", autospec=True, side_effect=feed), patch.object(card, "_publish_frame", record):
            dial.return_value.__enter__.return_value.fileno.return_value = 2
            with self.assertRaises(EOFError):
                card._read_frames(1, connected_ns=host)
        self.assertEqual(dial.call_count, dial.return_value.__exit__.call_count)
        probe = dial.return_value.__enter__.return_value
        self.assertEqual(probe.sendall.call_count, dial.call_count)
        probe.sendall.assert_called_with(b"?")
        return readings

    def test_long_lived_relay_tracks_both_clock_directions_without_hiding_frame_age(self):
        for ppm in (100, -100):
            with self.subTest(ppm=ppm):
                def board(ns):
                    return 10**9 + ns + ns * ppm // 10**6

                def probe(hello, elapsed):
                    return hello + f"Q1CLK1:{board(elapsed):016x}\n".encode(), 1_000_000

                # Two hours of drift (720 ms) with a 60 ms encoding and transit delay.
                frames = [(s, board(s * 10**9 - 60_000_000)) for s in range(2, 7201, 2)]
                readings = self.replay_relay(frames, probe)
                self.assertEqual(len(readings), len(frames))
                previous = 0
                for (s, raw), (header, error, stamp) in zip(frames, readings):
                    self.assertEqual((error, stamp), (None, raw))
                    self.assertGreater(header, previous)
                    self.assertAlmostEqual(header, (1_800_000_000 + s) * 10**9 - 60_000_000, delta=1_000_000)
                    previous = header

    def test_clock_probe_failures_expire_then_recover_without_resetting_capture_guard(self):
        def probe(hello, elapsed):
            fresh = f"Q1CLK1:{elapsed + 10**9:016x}\n".encode()
            if elapsed == 10 * 10**9:
                raise TimeoutError
            if elapsed == 20 * 10**9:
                return fresh + fresh, 0  # Different capture session.
            return hello + fresh, 10_000_001 if elapsed == 30 * 10**9 else 0

        # A repeated JPEG at 40 s remains unverified even after a successful probe.
        frames = [(s, (30 if s == 40 else s) * 10**9) for s in (10, 20, 30, 40, 41)]
        readings = self.replay_relay(frames, probe)
        self.assertEqual([error for _, error, _ in readings],
                         [None, None, "rgb_depth_frame_unverified", "rgb_depth_frame_unverified", None])
        self.assertEqual(readings[2], (0, "rgb_depth_frame_unverified", 30 * 10**9))
        self.assertEqual(readings[3], (0, "rgb_depth_frame_unverified", None))
        self.assertEqual(readings[4][0], 1_800_000_040 * 10**9)

    def test_slow_initial_handshake_recovers_on_first_valid_probe(self):
        frames = [(1, 1_900_000_000), (10, 10_900_000_000)]
        readings = self.replay_relay(frames, lambda hello, _: (hello + b"Q1CLK1:000000028fa6ae00\n", 0),
                                     setup_ns=10_000_001)
        self.assertEqual(readings[0], (0, "rgb_depth_frame_unverified", 1_900_000_000))
        self.assertEqual(readings[1], (1_800_000_009_900_000_000, None, 10_900_000_000))

    @unittest.skipUnless(Path("/usr/local/bin/q1-isp").is_file(), "requires the installed Q1 capture helper")
    def test_capture_helper_and_driver_agree_on_the_app15_marker(self):
        frame = subprocess.check_output(["/usr/local/bin/q1-isp", "--selftest"], timeout=5)
        self.assertEqual(camera_rgb.capture_metadata(frame, 0),
                         (bytes.fromhex("ffd8 ffd9"), 1_234_567_000, 42, "start_of_exposure"))

    def test_invalid_timestamps_do_not_block_preview(self):
        for jpeg in (stamped(0), stamped(1), stamped(2**31 * 10**9), stamped(1000, event="X"),
                     stamped(1000).replace(b"Q1TS1", b"Q1TS2"), JPEG_640X464):
            frame, ns, seq, event = camera_rgb.capture_metadata(jpeg, 0)
            self.assertEqual((ns, seq, event), (0, None, None))
            self.assertEqual(camera_rgb.jpeg_size(frame), (640, 464))

    def test_initial_clock_budget_includes_connection_time(self):
        for elapsed, accepted in ((1_620_245, True), (10_000_000, True), (10_000_001, False)):
            with self.subTest(elapsed=elapsed), patch.object(time, "monotonic_ns", return_value=2_000_000_000 + elapsed):
                pipe = JpegPipe(-1, Event())
                pipe.buffer.extend(b"Q1CLK1:000000003b9aca00\n" + JPEG_640X464)
                sample = pipe.relay_clock(2_000_000_000)
                expected = (1_000_000_000, 1_000_000_000, elapsed) if accepted else (None, 0, elapsed)
                self.assertEqual(sample, expected)
                self.assertEqual(pipe.next_frame(1), JPEG_640X464)

    def test_unsuitable_clock_sample_never_relabels_preview_as_host_time(self):
        for prefix in (b"Q1CLK1:000000003b9aca00\n", b"Q1CLK1:0000000000000000\n",
                       b"Q1CLK1:bad\n", b""):
            pipe = JpegPipe(-1, Event())
            pipe.buffer.extend(prefix + JPEG_640X464)
            with patch.object(time, "monotonic_ns", return_value=100_000_001):
                offset, guard, span = pipe.relay_clock(50_000_000)
                self.assertEqual((offset, guard), (None, 0))
                self.assertEqual(span, 50_000_001 if len(prefix) == 24 else None)
            self.assertEqual(pipe.next_frame(1), JPEG_640X464)

    def test_future_clock_and_host_rollback_are_unverified(self):
        card = CameraRgbCard.__new__(CameraRgbCard)
        card.clock_offset_ns = 0
        card.last_header_ns = 1_800_000_000_000_000_000
        with patch.object(time, "monotonic_ns", return_value=2000), \
                patch.object(time, "time_ns", return_value=card.last_header_ns):
            self.assertEqual(card._host_stamp(3000), 0)
            self.assertEqual(card._host_stamp(1000), 0)

    def test_unverified_stamp_only_applies_to_a_live_frame(self):
        card = self.relay_card()
        card.dispatch("stop", {})
        self.assertIsNone(card.info()["timestamp_error"])
        with patch.object(camera_rgb, "Thread") as worker:
            worker.return_value.is_alive.return_value = False
            card.dispatch("start", {})
        with patch.object(time, "monotonic", return_value=10):
            card._publish_frame(JPEG_640X464)
            self.assertEqual(card.info()["timestamp_error"], "rgb_depth_frame_unverified")
        with patch.object(time, "monotonic", return_value=10 + camera_rgb.FRAME_TIMEOUT):
            self.assertFalse(card.info()["available"])
            self.assertIsNone(card.info()["timestamp_error"])
        self.assertIsNone(card.dispatch("stop", {})["timestamp_error"])

    def test_jpeg_boundaries_keep_source_time_through_skips_and_partial_reads(self):
        first = stamped(1_000_000_000, 1)
        later = stamped(1_133_333_000, 5)
        pipe = JpegPipe(-1, Event())
        chunks = iter([first[:7], first[7:21], first[21:] + later[:3], later[3:]])
        with patch.object(pipe, "_fill", side_effect=lambda _: pipe.buffer.extend(next(chunks))):
            self.assertEqual(camera_rgb.capture_metadata(pipe.next_frame(1), 0),
                             (JPEG_640X464, 1_000_000_000, 1, "end_of_frame"))
            self.assertEqual(camera_rgb.capture_metadata(pipe.next_frame(1), 1_000_000_000),
                             (JPEG_640X464, 1_133_333_000, 5, "end_of_frame"))

    def test_external_config_without_camera_section_uses_default_settings(self):
        with patch.dict(os.environ, {}, clear=True):
            self.assertEqual(camera_rgb.isp_settings({}, connected=True, captures=True), (15, 80, 640))
            with patch("primebot.q1.sdk_network.wired_endpoint", return_value=("eth0", "10.1.1.99")):
                self.assertEqual(camera_rgb.routed_isp_relay({})[0], ("10.1.1.100", 15848))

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

    def test_missing_isp_device_keeps_card_idle_and_rejects_start(self):
        config = yaml.safe_load(Path(camera_rgb.__file__).with_name("config.yaml").read_text(encoding="utf-8"))
        modules = {
            "rclpy.node": SimpleNamespace(Node=Mock()),
            "rclpy.qos": SimpleNamespace(QoSProfile=Mock(), ReliabilityPolicy=Mock()),
            "sensor_msgs.msg": SimpleNamespace(CompressedImage=Mock()),
        }
        source = {"Q1_CAMERA_ISP_DEVICE": "", "Q1_CAMERA_ISP_TCP": ""}
        with patch.dict(sys.modules, modules), patch.dict(os.environ, source):
            card = CameraRgbCard("test_q1", SimpleNamespace(ctx_core=None, executor_core=Mock()), config["camera_rgb"])

        with patch.object(camera_rgb, "Thread") as worker:
            card.start()
            worker.assert_not_called()
            self.assertEqual(card.info()["state"], "idle")
            self.assertFalse(card.info()["available"])
            self.assertIn("Q1_CAMERA_ISP_DEVICE", card.info()["error"])
            with self.assertRaisesRegex(ValueError, "Q1_CAMERA_ISP_DEVICE"):
                card.dispatch("start", {})
            self.assertEqual(card.dispatch("stop", {})["state"], "idle")

    def test_capture_retries_after_read_timeout(self):
        card = CameraRgbCard.__new__(CameraRgbCard)
        card.data_lock = Lock()
        card.stopping = Event()
        card.last_frame = time.monotonic()
        card.dimensions = (640, 464)

        with patch.object(card.stopping, "wait", return_value=False) as backoff:
            def read_frame():
                if not backoff.called:
                    raise TimeoutError("camera read timed out")
                self.assertEqual(card.error, "camera read timed out")
                self.assertIsNone(card.last_frame)
                self.assertEqual(card.dimensions, (None, None))
                card.stopping.set()
                raise InterruptedError

            card._read_stream = read_frame
            card._stream()

        backoff.assert_called_once_with(1)
        self.assertTrue(card.stopping.is_set())
        self.assertEqual(card.error, "camera read timed out")

    def test_read_stream_uses_wired_relay(self):
        card = CameraRgbCard.__new__(CameraRgbCard)
        card.isp_tcp = camera_rgb.isp_tcp_address("10.1.1.100:15848")
        card.isp_source_address = ("10.1.1.99", 0)
        connection = Mock()
        connection.fileno.return_value = 17
        with patch.object(camera_rgb.socket, "create_connection") as connect, patch.object(card, "_read_frames") as read, \
                patch.object(time, "monotonic_ns", return_value=12345):
            connect.return_value.__enter__.return_value = connection
            card._read_stream()
        connect.assert_called_once_with(("10.1.1.100", 15848), timeout=2, source_address=("10.1.1.99", 0))
        read.assert_called_once_with(17, connected_ns=12345)
        connect.return_value.__exit__.assert_called_once()

    def test_auto_relay_requires_q1_wired_route_and_non_mcp_port(self):
        repo_root = Path(__file__).resolve().parents[3]
        relay_port = yaml.safe_load(
            Path(camera_rgb.__file__).with_name("config.yaml").read_text(encoding="utf-8")
        )["camera_rgb"]["relay_port"]
        self.assertFalse(15700 <= relay_port <= 15799)
        allocated = {
            yaml.safe_load(manifest.read_text(encoding="utf-8")).get("port")
            for manifest in repo_root.glob("*/*/driver.yaml")
        }
        self.assertNotIn(relay_port, allocated)

        config = {"relay_port": relay_port}
        wired_endpoint = Mock(return_value=("eno1", "10.1.1.99"))
        module = {"primebot.q1.sdk_network": SimpleNamespace(wired_endpoint=wired_endpoint)}
        with patch.dict(sys.modules, module), patch.dict(os.environ, {"Q1_ROBOT_IP": "10.1.1.100"}):
            self.assertEqual(camera_rgb.routed_isp_relay(config), (("10.1.1.100", relay_port), ("10.1.1.99", 0)))
            wired_endpoint.assert_called_once_with("10.1.1.100")
            wired_endpoint.return_value = None
            self.assertEqual(camera_rgb.routed_isp_relay(config), (None, None))
            wired_endpoint.side_effect = RuntimeError("No direct Ethernet link")
            self.assertEqual(camera_rgb.routed_isp_relay(config), (None, None))

    def test_relay_uses_validated_capture_overrides(self):
        config = {"isp_fps": 15, "isp_jpeg_quality": 80, "max_width": 640}
        with patch.dict(os.environ, {"Q1_CAMERA_ISP_FPS": "20", "Q1_CAMERA_ISP_JPEG_QUALITY": "75"}):
            self.assertEqual(camera_rgb.isp_settings(config, connected=True, captures=True), (20, 75, 640))
            self.assertEqual(camera_rgb.isp_settings(config, connected=True, captures=False), (20, 80, 640))
        with self.assertRaises(ValueError):
            camera_rgb.isp_tcp_address("0.0.0.0:15848")

    def test_local_capture_surfaces_gstreamer_stderr_and_closes_pipes(self):
        out_r, out_w = os.pipe()
        err_r, err_w = os.pipe()
        try:
            os.write(err_w, b"ERROR: v4l2 device /dev/q1-camera is busy\n")
            os.close(err_w)
            err_w = -1
            os.close(out_w)
            out_w = -1
            pipe = JpegPipe(out_r, Event(), err_r)
            with self.assertRaisesRegex(EOFError, "device /dev/q1-camera is busy"):
                pipe.next_frame(1)
        finally:
            for fd in (out_r, out_w, err_r, err_w):
                if fd >= 0:
                    os.close(fd)

        source = Mock(stdout=Mock(), stderr=Mock())
        source.poll.return_value = None
        source.wait.side_effect = [camera_rgb.subprocess.TimeoutExpired("gst", 1), 0]
        camera_rgb.stop_capture(source)
        source.terminate.assert_called_once_with()
        source.kill.assert_called_once_with()
        source.stdout.close.assert_called_once_with()
        source.stderr.close.assert_called_once_with()

    def test_stop_uses_one_worker_deadline(self):
        card = CameraRgbCard.__new__(CameraRgbCard)
        card.stopping = Event()
        card.thread = Mock()
        card.thread.is_alive.return_value = True

        with self.assertRaisesRegex(RuntimeError, "仍在停止"):
            card._pause()

        self.assertTrue(card.stopping.is_set())
        card.thread.join.assert_called_once_with(timeout=camera_rgb.STOP_TIMEOUT)
