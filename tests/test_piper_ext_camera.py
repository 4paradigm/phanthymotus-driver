"""Offline unit & contract tests for AgileX PiPER multi-instance ext_camera card."""
from __future__ import annotations

import os
from pathlib import Path
import sys
import tempfile
import threading
import time
import unittest
from unittest.mock import MagicMock, patch

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

from agilex.piper import ext_camera as camera
from agilex.piper.ext_camera import DEPTH_ENCODING, PiperExtCameraPlugin, encode_depth
from franka.fr3.camera_contract import stream_semantics


class FakeCameraSession:
    def __init__(self, namespace: str, serial_number: str, ros=None):
        self.namespace = namespace
        self.serial_number = serial_number
        self.routes: dict[str, str] = {}
        self.closed = False

    def is_empty(self) -> bool:
        return not self.routes

    def register(self, instance_id: str, channel: str) -> None:
        self.routes[instance_id] = channel

    def unregister(self, instance_id: str) -> None:
        self.routes.pop(instance_id, None)

    def status_for(self, instance_id: str) -> dict:
        active = instance_id in self.routes
        return {
            "state": "running" if active else "idle",
            "fresh": active,
            "frames_published": 10 if active else 0,
            "width": 640,
            "height": 480,
            "fps": 15 if active else 0,
            "metadata": (
                {"K": [600.0, 0, 320.0, 0, 600.0, 240.0, 0, 0, 1], "D": [0.0] * 5, "distortion_model": "pinhole"}
                if active
                else {}
            ),
            "error": None,
        }

    def close(self) -> None:
        self.routes.clear()
        self.closed = True


class CaptureTests(unittest.TestCase):
    def setUp(self):
        self.session = camera.SharedRealSenseSession("piper", "A-1", MagicMock())
        self.worker = MagicMock()
        self.worker.is_alive.return_value = True
        self.session._thread = self.worker
        self.plugin = PiperExtCameraPlugin(enumerator=lambda: [], session_factory=lambda *args: self.session)
        self.addCleanup(self.plugin.stop)

    def start(self, channel):
        return self.plugin.dispatch("start", dict(instance_id=channel, channel=channel, device_path="realsense://A-1"))

    def test_channel_change_requires_new_frames(self):
        self.start("rgb")
        self.session._routes["rgb"].frames = 12
        self.session._routes["rgb"].last_frame = time.monotonic()
        result = self.plugin.dispatch("config", dict(instance_id="rgb", channel="depth"))
        self.assertEqual(result["state"], "starting")
        self.assertFalse(result["fresh"])
        self.assertEqual(result["frames_published"], 0)
        self.session._routes["rgb"].requested -= camera.STARTUP_SECONDS
        self.assertEqual(self.session.status_for("rgb")["state"], "error")
        self.session._routes["rgb"].last_frame = time.monotonic() - camera.STALE_SECONDS
        self.assertIn("stalled", self.session.status_for("rgb")["error"])

    def test_stop_join_cannot_remove_a_new_route(self):
        self.start("rgb")
        joining, release = threading.Event(), threading.Event()

        def join(timeout):
            joining.set()
            release.wait(timeout)

        self.worker.join.side_effect = join
        stop = threading.Thread(target=self.plugin.dispatch, args=("stop", {"instance_id": "rgb"}))
        stop.start()
        try:
            self.assertTrue(joining.wait(2))
            with self.assertRaisesRegex(RuntimeError, "still stopping"):
                self.start("rgb")
            self.assertFalse(self.session._routes)
            self.worker.is_alive.return_value = False
            with patch.object(camera.threading, "Thread") as worker:
                self.start("rgb")
                worker.return_value.start.assert_called_once()
        finally:
            release.set()
            stop.join(3)
        self.assertFalse(stop.is_alive())
        self.assertEqual(self.session._routes["rgb"].channel, "rgb")
        self.assertIs(self.plugin._sessions["A-1"], self.session)

    def test_three_channels_and_missing_depth_reconnect(self):
        sdk, cv, ros, msgs = MagicMock(), MagicMock(), MagicMock(), MagicMock()
        device = MagicMock()
        sdk.context.return_value.query_devices.return_value = [device]
        device.get_info.side_effect = lambda field: "A-1" if field == sdk.camera_info.serial_number else "2.1"
        device.first_depth_sensor.return_value.get_depth_scale.return_value = 0.001
        pipeline = sdk.pipeline.return_value
        node = ros.create_node.return_value
        outputs = {}
        node.create_publisher.side_effect = lambda _, topic, qos: outputs.setdefault(topic, MagicMock())
        msgs.CompressedImage.side_effect = MagicMock
        cv.imencode.return_value = True, np.array([1], dtype=np.uint8)
        frame = MagicMock()
        frame.get_depth_frame.return_value.get_data.return_value = np.ones((480, 640), dtype=np.uint16)
        frame.get_color_frame.return_value.get_data.return_value = np.ones((2, 2, 3), dtype=np.uint8)
        frame.get_infrared_frame.return_value.get_data.return_value = np.ones((2, 2), dtype=np.uint8)
        for channel in camera.CHANNELS:
            info = self.start(channel)
            for key, value in stream_semantics("piper", "A-1", channel).items():
                self.assertEqual(info[key], value)

        def frames(timeout):
            self.assertLessEqual(pipeline.wait_for_frames.call_count, 2)
            if self.session._routes["rgb"].frames:
                self.session._routes["depth"].last_frame -= camera.STALE_SECONDS
                frame.get_depth_frame.return_value = None
            return frame

        pipeline.wait_for_frames.side_effect = frames
        modules = {"pyrealsense2": sdk, "cv2": cv, "rclpy": ros, "rclpy.qos": MagicMock(),
                   "sensor_msgs.msg": msgs}
        with patch.dict(sys.modules, modules), patch.object(camera, "extract_intrinsics", return_value={}):
            with self.assertRaisesRegex(RuntimeError, "depth stream stalled"):
                self.session._capture_once()
            pipeline.stop.assert_called_once()
            node.destroy_node.assert_called_once()
            sdk.config.return_value.enable_device.assert_called_with("A-1")
            for call in sdk.config.return_value.enable_stream.call_args_list:
                self.assertEqual(call.args[-1], 6)
            for channel in camera.CHANNELS:
                publisher = outputs[f"/piper/ext_camera/{channel}/{channel}"]
                msg = publisher.publish.call_args.args[0]
                self.assertEqual(msg.header.frame_id, stream_semantics("piper", "A-1", channel)["frame_id"])
                self.assertEqual(msg.format, DEPTH_ENCODING if channel == "depth" else "jpeg")
            ros.create_node.side_effect = RuntimeError("node failed")
            with self.assertRaisesRegex(RuntimeError, "node failed"):
                self.session._capture_once()
            self.assertEqual(pipeline.stop.call_count, 2)

    def test_reconnect_keeps_routes_and_invalidates_previous_frames(self):
        self.start("rgb")
        self.start("depth")
        self.session._routes["rgb"].last_frame = time.monotonic()
        attempts = []

        def capture():
            attempts.append({k: v.channel for k, v in self.session._routes.items()})
            if len(attempts) == 1:
                raise RuntimeError("disconnected")
            self.session._stop.set()

        with patch.object(self.session, "_capture_once", side_effect=capture):
            with patch.object(self.session._stop, "wait", return_value=False):
                self.session._run()
        self.assertEqual(attempts, [{"rgb": "rgb", "depth": "depth"}] * 2)
        self.assertFalse(self.session.status_for("rgb")["fresh"])

    def test_stop_during_reconnect_prevents_retry(self):
        with patch.object(self.session, "_capture_once", side_effect=RuntimeError("offline")) as capture:
            with patch.object(self.session._stop, "wait", return_value=True):
                self.session._run()
        capture.assert_called_once()


class PiperExtCameraTests(unittest.TestCase):
    def test_multi_instance_shared_session_and_topics(self):
        devices = [{"path": "realsense://263122075308", "serial_number": "263122075308", "name": "Intel RealSense D435"}]
        sessions: list[FakeCameraSession] = []

        def factory(ns, serial, ros):
            sess = FakeCameraSession(ns, serial, ros)
            sessions.append(sess)
            return sess

        plugin = PiperExtCameraPlugin(
            namespace="piper", enumerator=lambda: list(devices), session_factory=factory, enum_cache_ttl_s=0.0
        )
        card = plugin.get_tools()[0]
        self.assertEqual(card["name"], "ext_camera")
        self.assertEqual(card["type"], "sensor")
        self.assertTrue(card["multiInstance"])

        rgb = plugin.dispatch(
            "start",
            {"_tool_name": "ext_camera", "instance_id": "cam_rgb", "device_path": "realsense://263122075308", "channel": "rgb"},
        )
        depth = plugin.dispatch(
            "start",
            {"_tool_name": "ext_camera", "instance_id": "cam_depth", "device_path": "realsense://263122075308", "channel": "depth"},
        )
        ir = plugin.dispatch(
            "start",
            {"_tool_name": "ext_camera", "instance_id": "cam_ir", "device_path": "realsense://263122075308", "channel": "infrared"},
        )
        self.assertEqual(len(sessions), 1)
        self.assertEqual(rgb["topic_out"][0], {"topic": "/piper/ext_camera/cam_rgb/rgb", "format": "image/jpeg"})
        self.assertEqual(depth["topic_out"][0], {"topic": "/piper/ext_camera/cam_depth/depth", "format": "image/depth-zlib"})
        self.assertEqual(ir["topic_out"][0], {"topic": "/piper/ext_camera/cam_ir/infrared", "format": "image/jpeg"})
        self.assertEqual(depth["camera_info"][0]["source"], "derived-from-K")
        self.assertEqual(len(depth["camera_info"][0]["K"]), 9)

        # Hyphen/underscore topic collision rejected
        with self.assertRaisesRegex(ValueError, "collides"):
            plugin.dispatch(
                "start",
                {"_tool_name": "ext_camera", "instance_id": "cam-rgb", "device_path": "realsense://263122075308", "channel": "rgb"},
            )

        # Offline serial stays selectable without silently swapping
        devices.clear()
        opts = {item["const"] for item in plugin.get_tools()[0]["configSchema"]["properties"]["device_path"]["oneOf"]}
        self.assertIn("realsense://263122075308", opts)

        plugin.stop()
        self.assertTrue(sessions[0].closed)

    def test_active_config_switch_channel_and_device(self):
        sessions: dict[str, FakeCameraSession] = {}

        def factory(ns, serial, ros):
            sess = FakeCameraSession(ns, serial, ros)
            sessions[serial] = sess
            return sess

        plugin = PiperExtCameraPlugin(namespace="piper", enumerator=lambda: [], session_factory=factory)
        plugin.dispatch(
            "start",
            {"_tool_name": "ext_camera", "instance_id": "cam1", "device_path": "realsense://AAA", "channel": "rgb"},
        )
        self.assertEqual(sessions["AAA"].routes, {"cam1": "rgb"})

        # Channel-only change keeps the same shared session
        res = plugin.dispatch(
            "config",
            {"_tool_name": "ext_camera", "instance_id": "cam1", "channel": "infrared"},
        )
        self.assertEqual(list(sessions), ["AAA"])
        self.assertEqual(sessions["AAA"].routes, {"cam1": "infrared"})
        self.assertEqual(res["topic_out"][0]["topic"], "/piper/ext_camera/cam1/infrared")

        # Device change detaches from AAA and attaches to BBB
        res2 = plugin.dispatch(
            "config",
            {"_tool_name": "ext_camera", "instance_id": "cam1", "device_path": "realsense://BBB", "channel": "depth"},
        )
        self.assertEqual(sessions["AAA"].routes, {})
        self.assertEqual(sessions["BBB"].routes, {"cam1": "depth"})
        self.assertEqual(res2["device_path"], "realsense://BBB")
        plugin.stop()

    def test_depth_wire_format_and_encoding_contract(self):
        self.assertEqual(DEPTH_ENCODING, "16UC1; compressedDepth zlib")
        raw = np.full((480, 640), 600, dtype=np.uint16)
        blob = encode_depth(raw, 0.001)
        self.assertIsInstance(blob, bytes)
        self.assertGreater(len(blob), 0)
        with self.assertRaises(ValueError):
            encode_depth(np.zeros((10, 10), dtype=np.uint16), 0.001)

    @unittest.skipIf(sys.platform == "win32", "agilex.piper.runtime requires POSIX fcntl")
    def test_build_plugins_registers_ext_camera_by_default(self):
        from agilex.piper.device import build_plugins

        with tempfile.TemporaryDirectory() as tmp:
            with patch.dict(os.environ, {"PIPER_MOTION_ENABLED": "0"}):
                plugins = build_plugins({"data_dir": tmp, "async_actions": False}, "piper", None)
                try:
                    names = {t["name"] for p in plugins for t in p.get_tools()}
                    self.assertIn("ext_camera", names)
                finally:
                    for p in plugins:
                        p.stop()


if __name__ == "__main__":
    unittest.main()
