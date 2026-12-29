"""Check camera lifecycle, metadata and framing without opening a device."""

import os
import sys
import time
import unittest
from pathlib import Path
from threading import Event, Lock
from types import SimpleNamespace
from unittest.mock import Mock, patch

import yaml

from common.camera_info import parse
from common.vendor_runtime import DriverBundle

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

import camera_rgb
from camera_rgb import CameraRgbCard, JpegPipe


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
            declaration = parse(card.dispatch("info", {})["camera_info"][0])
            self.assertEqual((declaration.width, declaration.height), (640, 464))
            card._clear_frame("capture interrupted")
            self.assertEqual(card.dispatch("info", {})["state"], "reconnecting")

            stamp = SimpleNamespace(sec=123, nanosec=456)
            card.node.get_clock().now().to_msg.return_value = stamp
            worker.assert_called_once()
            card._publish_frame(JPEG_640X464)
            card.publisher.publish.assert_called_once()
            message, = card.publisher.publish.call_args.args
            self.assertEqual(message.format, "jpeg")
            self.assertEqual(message.header.frame_id, "primebot_q1_head_camera_optical")
            self.assertIs(message.header.stamp, stamp)
            self.assertEqual(bytes(message.data), JPEG_640X464)

            info = card.dispatch("info", {})
            self.assertEqual(info["state"], "running")
            self.assertIsNone(info["error"])
            declaration = parse(info["camera_info"][0])
            self.assertEqual((declaration.topic, declaration.format), ("/test_q1/camera_rgb", "image/jpeg"))
            self.assertEqual((declaration.width, declaration.height), (640, 464))
            stopped = bundle.dispatch("camera_rgb", {"action": "stop"})
            self.assertIsInstance(stopped, dict)
            self.assertEqual(stopped["state"], "idle")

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

    def test_auto_relay_retries_after_route_is_unavailable_at_startup(self):
        config = yaml.safe_load(Path(camera_rgb.__file__).with_name("config.yaml").read_text(encoding="utf-8"))
        modules = {
            "rclpy.node": SimpleNamespace(Node=Mock()),
            "rclpy.qos": SimpleNamespace(QoSProfile=Mock(), ReliabilityPolicy=Mock()),
            "sensor_msgs.msg": SimpleNamespace(CompressedImage=Mock()),
        }
        routes = iter(((None, None), (("10.1.1.100", 15848), ("10.1.1.99", 0))))
        source = {"Q1_CAMERA_ISP_DEVICE": "", "Q1_CAMERA_ISP_TCP": "auto"}
        with patch.dict(sys.modules, modules), patch.dict(os.environ, source), \
                patch.object(camera_rgb, "routed_isp_relay", side_effect=lambda _config: next(routes)):
            card = CameraRgbCard("test_q1", SimpleNamespace(ctx_core=None, executor_core=Mock()), config["camera_rgb"])
            self.assertFalse(card.has_source)
            self.assertEqual(card.info()["source_mode"], "relay")
            self.assertEqual(card.info()["error"], camera_rgb.RELAY_WAITING)

            with patch.object(camera_rgb, "Thread") as worker:
                card.start()
                worker.assert_called_once()
                self.assertTrue(card.info()["thread"])

            card._read_frames = Mock()
            connection = Mock()
            connection.fileno.return_value = 17
            with patch.object(camera_rgb.socket, "create_connection") as connect:
                connect.return_value.__enter__.return_value = connection
                card._read_stream()

            self.assertEqual(card.isp_tcp, ("10.1.1.100", 15848))
            connect.assert_called_once_with(
                ("10.1.1.100", 15848), timeout=2, source_address=("10.1.1.99", 0))
            card._read_frames.assert_called_once_with(17)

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
        with patch.object(camera_rgb.socket, "create_connection") as connect, patch.object(card, "_read_frames") as read:
            connect.return_value.__enter__.return_value = connection
            card._read_stream()
        connect.assert_called_once_with(("10.1.1.100", 15848), timeout=2, source_address=("10.1.1.99", 0))
        read.assert_called_once_with(17)
        connect.return_value.__exit__.assert_called_once()

    def test_auto_relay_connects_to_existing_onboard_port_after_each_restart(self):
        # A bare image deployment restores "auto" and has no endpoint override.
        for _ in range(2):
            card = CameraRgbCard.__new__(CameraRgbCard)
            card.auto_relay = True
            card.isp_tcp = ("10.1.1.100", camera_rgb.RELAY_PORT)
            card.isp_source_address = ("10.1.1.99", 0)
            stream = Mock()
            stream.__enter__ = Mock(return_value=stream)
            stream.__exit__ = Mock(return_value=False)
            stream.fileno.return_value = 17
            with patch.object(camera_rgb.socket, "create_connection", side_effect=[
                ConnectionRefusedError("standard relay unavailable"), stream,
            ]) as connect, patch.object(card, "_read_frames") as read:
                card._read_stream()
            self.assertEqual([call.args[0] for call in connect.call_args_list], [
                ("10.1.1.100", camera_rgb.RELAY_PORT),
                ("10.1.1.100", camera_rgb.LEGACY_RELAY_PORT),
            ])
            for call in connect.call_args_list:
                self.assertEqual(call.kwargs, {"timeout": 2, "source_address": ("10.1.1.99", 0)})
            self.assertEqual(card.isp_tcp, ("10.1.1.100", camera_rgb.LEGACY_RELAY_PORT))
            read.assert_called_once_with(17)
            stream.__exit__.assert_called_once()

    def test_relay_fallback_preserves_explicit_endpoints_and_capture_errors(self):
        for auto, port, error in [
            (False, camera_rgb.RELAY_PORT, ConnectionRefusedError("explicit endpoint")),
            (True, 16000, ConnectionRefusedError("custom port")),
            (True, camera_rgb.RELAY_PORT, TimeoutError("connection timed out")),
        ]:
            with self.subTest(auto=auto, port=port, error=error):
                card = CameraRgbCard.__new__(CameraRgbCard)
                card.auto_relay = auto
                card.isp_tcp = ("10.1.1.100", port)
                card.isp_source_address = ("10.1.1.99", 0)
                with patch.object(camera_rgb.socket, "create_connection", side_effect=error) as connect:
                    with self.assertRaises(type(error)):
                        card._read_stream()
                connect.assert_called_once()
                self.assertEqual(card.isp_tcp, ("10.1.1.100", port))

    def test_connected_relay_capture_failure_does_not_select_another_port(self):
        card = CameraRgbCard.__new__(CameraRgbCard)
        card.auto_relay = True
        card.isp_tcp = ("10.1.1.100", camera_rgb.RELAY_PORT)
        card.isp_source_address = ("10.1.1.99", 0)
        with patch.object(camera_rgb.socket, "create_connection") as connect, \
                patch.object(card, "_read_frames", side_effect=EOFError("capture stopped")):
            with self.assertRaisesRegex(EOFError, "capture stopped"):
                card._read_stream()
        connect.assert_called_once()
        connect.return_value.__exit__.assert_called_once()
        self.assertEqual(card.isp_tcp, ("10.1.1.100", camera_rgb.RELAY_PORT))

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
