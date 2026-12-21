"""Offline unit & contract tests for AgileX PiPER multi-instance ext_camera card."""
from __future__ import annotations

import os
from pathlib import Path
import sys
import tempfile
import unittest
from unittest.mock import patch

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

from agilex.piper.ext_camera import DEPTH_ENCODING, PiperExtCameraPlugin, encode_depth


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
