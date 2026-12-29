"""Tests for multi-instance ext_camera (UVC RGB + shared-session RealSense RGB/Depth/IR)."""

from __future__ import annotations

import unittest
import zlib

import numpy as np

from common.camera_info import parse as parse_camera_info
from nvidia.jetson_orin.ext_camera import (
    DEPTH_HEIGHT,
    DEPTH_WIDTH,
    ExtCameraPlugin,
    SharedRealSenseSession,
    _extract_realsense_intrinsics,
    encode_depth,
    parse_v4l2_formats,
)


class _FakeRealSenseSession:
    def __init__(self, serial: str):
        self.serial = serial
        self.routes = {}
        self.shutdown_called = False

    def start(self, instance_id: str, channel: str):
        self.routes[instance_id] = channel
        return self.info(instance_id, channel)

    def stop(self, instance_id: str):
        self.routes.pop(instance_id, None)

    def shutdown(self):
        self.routes.clear()
        self.shutdown_called = True

    def is_empty(self):
        return not self.routes

    def info(self, instance_id: str, channel: str):
        fmt = "image/depth-zlib" if channel == "depth" else "image/jpeg"
        return {
            "state": "running" if instance_id in self.routes else "idle",
            "fresh": instance_id in self.routes,
            "frames": 5 if instance_id in self.routes else 0,
            "channel": channel,
            "device_kind": "realsense",
            "serial_number": self.serial,
            "topic_in": [],
            "topic_out": [{"topic": f"/jetson_orin/ext_camera/{instance_id}/{channel}", "format": fmt}],
        }


class _FakeUvcHandle:
    def __init__(self, device, instance_id, cfg):
        self.device = device
        self.instance_id = instance_id
        self.cfg = cfg
        self.running = False

    def start(self):
        self.running = True
        return self.info()

    def stop(self):
        self.running = False

    def info(self):
        return {
            "state": "running" if self.running else "idle",
            "fresh": self.running,
            "frames": 3 if self.running else 0,
            "channel": "rgb",
            "device_kind": "uvc",
            "topic_in": [],
            "topic_out": [{"topic": f"/jetson_orin/ext_camera/{self.instance_id}/rgb", "format": "image/jpeg"}],
        }


class ExtCameraTests(unittest.TestCase):
    def test_encode_depth_contract(self):
        raw = np.zeros((DEPTH_HEIGHT, DEPTH_WIDTH), dtype=np.uint16)
        raw[0, 0] = 1000  # 1.0 m at scale 0.001 -> 1000 mm
        raw[0, 1] = 65535  # 65.535 m -> valid
        payload = encode_depth(raw, 0.001)
        decoded = np.frombuffer(zlib.decompress(payload), dtype="<u2").reshape(DEPTH_HEIGHT, DEPTH_WIDTH)
        self.assertEqual(int(decoded[0, 0]), 1000)
        self.assertEqual(int(decoded[0, 1]), 65535)
        self.assertEqual(int(decoded[1, 0]), 0)

        # Out-of-range measurements clamp to 0 (invalid), never wrap around.
        huge = np.full((DEPTH_HEIGHT, DEPTH_WIDTH), 50000, dtype=np.uint16)
        decoded_huge = np.frombuffer(zlib.decompress(encode_depth(huge, 0.01)), dtype="<u2")
        self.assertTrue(np.all(decoded_huge == 0))

        with self.assertRaises(ValueError):
            encode_depth(np.zeros((10, 10), dtype=np.uint16), 0.001)

    def test_realsense_intrinsics_and_session_info_satisfy_camera_info_contract(self):
        from types import SimpleNamespace

        class _FakeProfile:
            def __init__(self, model):
                self._intr = SimpleNamespace(
                    width=640,
                    height=480,
                    fx=386.5,
                    fy=386.5,
                    ppx=321.2,
                    ppy=240.8,
                    coeffs=[0.0, 0.0, 0.0, 0.0, 0.0],
                    model=model,
                )

            def get_intrinsics(self):
                return self._intr

        intr_bc = _extract_realsense_intrinsics(_FakeProfile("distortion.inverse_brown_conrady"))
        self.assertEqual(intr_bc["distortion_model"], "unknown")
        self.assertEqual(intr_bc["vendor"]["realsense_distortion_model"], "inverse_brown_conrady")

        intr_none = _extract_realsense_intrinsics(_FakeProfile("distortion.none"))
        self.assertEqual(intr_none["distortion_model"], "pinhole")
        self.assertEqual(intr_none["vendor"]["realsense_distortion_model"], "none")

        # Exercise the real SharedRealSenseSession.info() (not _FakeRealSenseSession) with intrinsics.
        session = SharedRealSenseSession("jetson_orin", "12345678")
        session._status = {
            "routes": {"cam_depth": {"channel": "depth", "frames": 3, "generation": 1, "last_frame": 1e12}},
            "metadata": {"depth": intr_bc, "rgb": intr_none},
            "profiles": {
                "depth": {"width": 640, "height": 480, "fps": 15},
                "rgb": {"width": 1280, "height": 720, "fps": 15},
            },
            "device_name": "Intel RealSense D435I",
            "usb_type": "3.2",
            "depth_scale_m": 0.001,
            "error": None,
        }
        depth_info = session.info("cam_depth", "depth")
        self.assertEqual(len(depth_info["camera_info"]), 1)
        parsed = parse_camera_info(depth_info["camera_info"][0])
        self.assertEqual(parsed.distortion_model, "unknown")
        self.assertEqual(parsed.source, "vendor-spec")
        self.assertEqual(parsed.vendor["realsense_distortion_model"], "inverse_brown_conrady")
        self.assertEqual(depth_info["topic_out"][0]["format"], "image/depth-zlib")

        rgb_info = session.info("cam_rgb", "rgb")
        parsed_rgb = parse_camera_info(rgb_info["camera_info"][0])
        self.assertEqual(parsed_rgb.distortion_model, "pinhole")

    def test_parse_v4l2_formats(self):
        sample = """
        [0]: 'MJPG' (Motion-JPEG, compressed)
                Size: Discrete 1280x720
                Size: Discrete 640x480
        [1]: 'YUYV' (YUYV 4:2:2)
                Size: Discrete 640x480
        """
        fmts, ress = parse_v4l2_formats(sample)
        self.assertEqual(fmts, ["MJPG", "YUYV"])
        self.assertEqual(ress, ["1280x720", "640x480"])

    def test_realsense_shared_session_and_uvc_constraints(self):
        devices = [
            {
                "path": "realsense://12345678",
                "kind": "realsense",
                "serial_number": "12345678",
                "name": "Intel RealSense D435I",
                "channels": ["rgb", "depth", "infrared"],
                "formats": ["BGR8"],
                "resolutions": ["1280x720", "640x480"],
            },
            {
                "path": "uvc://2-1.2",
                "video_node": "/dev/video2",
                "kind": "uvc",
                "name": "Logitech C920",
                "channels": ["rgb"],
                "formats": ["MJPG", "YUYV"],
                "resolutions": ["1280x720", "640x480"],
            },
        ]
        created_rs = []

        def _rs_factory(serial):
            s = _FakeRealSenseSession(serial)
            created_rs.append(s)
            return s

        plugin = ExtCameraPlugin(
            {},
            "jetson_orin",
            enumerator=lambda: list(devices),
            realsense_session_factory=_rs_factory,
            uvc_handle_factory=lambda dev, iid, cfg: _FakeUvcHandle(dev, iid, cfg),
        )
        plugin.start()

        # Detect updates options in place.
        det = plugin.dispatch("detect", {"instance_id": "cam_rgb"})
        self.assertEqual(len(det["options"]["device_path"]), 2)
        self.assertIn("RealSense", det["help"]["device_path"])

        # UVC rejects depth channel.
        with self.assertRaises(ValueError):
            plugin.dispatch("start", {"instance_id": "uvc_bad", "device_path": "uvc://2-1.2", "channel": "depth"})

        # UVC RGB starts cleanly; second instance on same UVC is rejected.
        uvc_res = plugin.dispatch("start", {"instance_id": "uvc_1", "device_path": "uvc://2-1.2", "channel": "rgb"})
        self.assertEqual(uvc_res["state"], "running")
        self.assertEqual(uvc_res["topic_out"][0]["format"], "image/jpeg")
        with self.assertRaises(ValueError):
            plugin.dispatch("start", {"instance_id": "uvc_2", "device_path": "uvc://2-1.2", "channel": "rgb"})

        # RealSense RGB + Depth share a SINGLE child session!
        rs_rgb = plugin.dispatch("start", {"instance_id": "rs_rgb", "device_path": "realsense://12345678", "channel": "rgb"})
        rs_dep = plugin.dispatch("start", {"instance_id": "rs_dep", "device_path": "realsense://12345678", "channel": "depth"})
        self.assertEqual(len(created_rs), 1)
        self.assertEqual(rs_rgb["topic_out"][0]["format"], "image/jpeg")
        self.assertEqual(rs_dep["topic_out"][0]["format"], "image/depth-zlib")
        self.assertEqual(set(created_rs[0].routes.keys()), {"rs_rgb", "rs_dep"})

        # Stopping RGB leaves Depth active; stopping Depth prunes the session.
        plugin.dispatch("stop", {"instance_id": "rs_rgb"})
        self.assertEqual(set(created_rs[0].routes.keys()), {"rs_dep"})
        plugin.dispatch("stop", {"instance_id": "rs_dep"})
        self.assertTrue(created_rs[0].is_empty())
        plugin.stop()

    def test_camera_hotplug_updates_options_and_triggers_refresh_event(self):
        import threading
        import time

        current_devices = []
        current_fp = [([], [])]
        refresh_event = threading.Event()

        plugin = ExtCameraPlugin(
            {"hotplug_poll_s": 0.05},
            "jetson_orin",
            enumerator=lambda: list(current_devices),
            refresh_event=refresh_event,
            fingerprint_fn=lambda: current_fp[0],
        )
        plugin.start()
        try:
            self.assertEqual(plugin.get_tool()["configSchema"]["properties"]["device_path"]["oneOf"][0]["const"], "")
            self.assertFalse(refresh_event.is_set())

            # Simulate plugging in a USB camera after container startup.
            current_devices.append(
                {
                    "path": "uvc://2-1.4",
                    "video_node": "/dev/video0",
                    "kind": "uvc",
                    "name": "USB 2K Camera",
                    "channels": ["rgb"],
                    "formats": ["MJPG"],
                    "resolutions": ["1280x720"],
                }
            )
            current_fp[0] = (["/dev/video0"], ["2-1.4:046d:082d"])

            self.assertTrue(refresh_event.wait(timeout=3.0))
            opts = plugin.get_tool()["configSchema"]["properties"]["device_path"]["oneOf"]
            self.assertEqual([o["const"] for o in opts], ["uvc://2-1.4"])
        finally:
            plugin.stop()

    def test_tool_level_topic_out_omits_fixed_format_and_dispatch_does_not_block_get_tool(self):
        import threading

        enum_entered = threading.Event()
        enum_release = threading.Event()
        calls = [0]

        def _slow_enum():
            calls[0] += 1
            if calls[0] == 1:
                return []
            enum_entered.set()
            enum_release.wait(timeout=3.0)
            return [
                {
                    "path": "uvc://2-1.2",
                    "video_node": "/dev/video0",
                    "kind": "uvc",
                    "name": "Slow Cam",
                    "channels": ["rgb"],
                    "formats": ["MJPG"],
                    "resolutions": ["1280x720"],
                }
            ]

        plugin = ExtCameraPlugin(
            {"hotplug_poll_s": 0},
            "jetson_orin",
            enumerator=_slow_enum,
            uvc_handle_factory=lambda dev, iid, cfg: _FakeUvcHandle(dev, iid, cfg),
        )
        plugin.start()
        tool = plugin.get_tool()
        self.assertNotIn("format", tool["topic_out"][0])

        # Start slow camera dispatch (cache miss forces enum) and ensure get_tool() responds immediately.
        worker = threading.Thread(
            target=lambda: plugin.dispatch("start", {"instance_id": "c1", "device_path": "uvc://2-1.2", "channel": "rgb"}),
            daemon=True,
        )
        worker.start()
        self.assertTrue(enum_entered.wait(timeout=2.0))
        try:
            # Must not deadlock/block waiting on _slow_enum.
            t = plugin.get_tool()
            self.assertEqual(t["name"], "ext_camera")
        finally:
            enum_release.set()
            worker.join(timeout=2.0)
            # Second start hits the warm cache without re-running _slow_enum!
            before_calls = calls[0]
            plugin.dispatch("config", {"instance_id": "c1", "device_path": "uvc://2-1.2", "channel": "rgb"})
            self.assertEqual(calls[0], before_calls)
            plugin.stop()


if __name__ == "__main__":
    unittest.main()
