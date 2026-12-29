"""Pure tests for agibot/A3/cameras.py: inventory and camera_info declarations."""
from __future__ import annotations

import ast
import math
import struct
import sys
import unittest
import xml.etree.ElementTree as ET
from pathlib import Path

DEVICE_DIR = Path(__file__).resolve().parent.parent
REPO_ROOT = DEVICE_DIR.parent.parent
for path in (str(REPO_ROOT), str(DEVICE_DIR)):
    if path not in sys.path:
        sys.path.insert(0, path)

import cameras  # noqa: E402
from common.camera_info import parse, resolve_half_fov  # noqa: E402


def _jpeg(width, height, sof=0xC0):
    app0 = b"\xff\xe0" + struct.pack(">H", 16) + b"JFIF\x00\x01\x01\x00\x00\x01\x00\x01\x00\x00"
    dqt = b"\xff\xdb" + struct.pack(">H", 67) + bytes(65)
    sof_body = struct.pack(">BHHB", 8, height, width, 3) + bytes(9)
    sof_seg = bytes([0xFF, sof]) + struct.pack(">H", 2 + len(sof_body)) + sof_body
    return b"\xff\xd8" + app0 + dqt + sof_seg + b"\xff\xd9"


def _relay_camera_literal():
    tree = ast.parse((DEVICE_DIR / "jazzy_relay.py").read_text(encoding="utf-8"))
    for node in tree.body:
        if isinstance(node, ast.Assign) and any(
                isinstance(t, ast.Name) and t.id == "CAMERAS" for t in node.targets):
            return ast.literal_eval(node.value)
    raise AssertionError("jazzy_relay.CAMERAS literal not found")


class InventoryTests(unittest.TestCase):
    def test_inventory_matches_relay_formats_ids_and_urdf(self):
        self.assertEqual(len(cameras.STREAMS), 10)
        self.assertEqual(len(cameras.PHYSICAL), 8)
        self.assertEqual({s["camera"] for s in cameras.STREAMS.values()}, set(cameras.PHYSICAL))
        self.assertFalse(any("wrist" in key for key in cameras.STREAMS))
        self.assertEqual(_relay_camera_literal(),
                         {k: s["robot_topic"] for k, s in cameras.STREAMS.items()})
        ids = [cameras.stream_id(k) for k in cameras.STREAMS]
        self.assertEqual(len(ids), len(set(ids)))
        self.assertEqual(cameras.stream_id("chest_front_d457_depth"),
                         "agibot/a3/chest_front_d457/depth")
        for key, spec in cameras.STREAMS.items():
            expected = "image/depth-zlib" if spec["channel"] == "depth" else "image/jpeg"
            self.assertEqual(spec["format"], expected, key)
        links = {link.get("name") for link in ET.parse(DEVICE_DIR / "resource" / "a3_ultra.urdf").getroot().iter("link")}
        for name, cam in cameras.PHYSICAL.items():
            if cam["urdf_link"]:
                self.assertIn(cam["urdf_link"], links, name)

    def test_config_streams_are_known(self):
        import yaml
        config = yaml.safe_load((DEVICE_DIR / "config.yaml").read_text(encoding="utf-8"))
        for key in config["plugins"]["camera"]["streams"]:
            self.assertIn(key, cameras.STREAMS)


class FrameAndDepthTests(unittest.TestCase):
    def test_jpeg_size_parses_sof_and_rejects_invalid(self):
        self.assertEqual(cameras.jpeg_size(_jpeg(384, 240)), (384, 240))
        self.assertEqual(cameras.jpeg_size(_jpeg(384, 216, sof=0xC2)), (384, 216))
        for bad in (b"", b"not a jpeg", _jpeg(384, 240)[:30]):
            self.assertIsNone(cameras.jpeg_size(bad))
        try:
            import cv2
            import numpy as np
        except ImportError:
            return
        ok, data = cv2.imencode(".jpg", np.zeros((216, 384, 3), np.uint8))
        self.assertTrue(ok)
        self.assertEqual(cameras.jpeg_size(data.tobytes()), (384, 216))

    def test_depth_to_contract_resizes_nearest_and_matches_relay(self):
        try:
            import numpy as np
        except ImportError:
            self.skipTest("numpy not installed")
        from agibot.A3 import jazzy_relay
        for width, height in ((848, 480), (1280, 720), (424, 240), (640, 480)):
            depth = np.arange(width * height, dtype=np.uint16).reshape(height, width)
            out = cameras.depth_to_contract(depth)
            self.assertEqual((out.shape, out.dtype), ((480, 640), np.uint16))
            if (width, height) == (640, 480):
                self.assertIs(out, depth)
        edge = np.zeros((480, 848), dtype=np.uint16)
        edge[:, 424:] = 3000
        self.assertEqual(set(np.unique(cameras.depth_to_contract(edge)).tolist()), {0, 3000})
        self.assertEqual(jazzy_relay.DEPTH_CONTRACT, cameras.DEPTH_CONTRACT)
        sample = np.random.default_rng(1).integers(0, 9000, (720, 1280), dtype=np.uint16)
        self.assertTrue(np.array_equal(jazzy_relay._depth_to_contract(sample),
                                       cameras.depth_to_contract(sample)))


class DeclarationTests(unittest.TestCase):
    def _one(self, key, observed=None, source_size=None, pipeline_extra=(), calibration=None):
        declarations = cameras.declare(key, f"/agibot_a3/camera_{key}", observed=observed,
                                       source_size=source_size, pipeline_extra=pipeline_extra,
                                       calibration=calibration)
        self.assertEqual(len(declarations), 1)
        return parse(declarations[0])

    def test_calibration_rescales_realsense_depth_and_rgb(self):
        depth_cal = {
            "width": 848,
            "height": 480,
            "distortion_model": "plumb_bob",
            "K": [424.0, 0.0, 424.0, 0.0, 424.0, 240.0, 0.0, 0.0, 1.0],
            "D": [0.0, 0.0, 0.0, 0.0, 0.0],
            "measured_on": "a3-d457-hal",
        }
        depth_info = self._one("chest_front_d457_depth", source_size=(848, 480), calibration=depth_cal)
        self.assertEqual((depth_info.width, depth_info.height), (640, 480))
        self.assertEqual(depth_info.distortion_model, "pinhole")
        self.assertEqual(depth_info.source, "derived-from-K")
        self.assertEqual(depth_info.measured_on, "a3-d457-hal")
        self.assertEqual(depth_info.vendor["native_distortion_model"], "plumb_bob")
        sx, sy = 640.0 / 848.0, 1.0
        self.assertAlmostEqual(depth_info.K[0], 424.0 * sx)
        self.assertAlmostEqual(depth_info.K[2], 424.0 * sx)
        self.assertAlmostEqual(depth_info.K[4], 424.0 * sy)
        self.assertAlmostEqual(depth_info.K[5], 240.0 * sy)
        self.assertAlmostEqual(depth_info.half_fov_rad, math.atan(320.0 / (424.0 * sx)))
        self.assertAlmostEqual(depth_info.half_fov_v_rad, math.atan(240.0 / 424.0))

        rgb_cal = {
            "width": 1280,
            "height": 800,
            "distortion_model": "plumb_bob",
            "K": [640.0, 0.0, 640.0, 0.0, 640.0, 400.0, 0.0, 0.0, 1.0],
            "D": [0.0, 0.0, 0.0, 0.0, 0.0],
        }
        rgb_info = self._one("chest_front_d457_rgb", observed=(384, 240),
                             source_size=(1280, 800), calibration=rgb_cal)
        scale = 384.0 / 1280.0
        self.assertEqual(rgb_info.source, "derived-from-K")
        self.assertAlmostEqual(rgb_info.K[0], 640.0 * scale)
        self.assertAlmostEqual(rgb_info.K[2], 640.0 * scale)

    def test_calibration_preserves_fisheye_and_waits_for_observed_rgb_size(self):
        fisheye_cal = {
            "width": 1920,
            "height": 1536,
            "distortion_model": "equidistant",
            "K": [500.0, 0.0, 960.0, 0.0, 500.0, 768.0, 0.0, 0.0, 1.0],
            "D": [0.02, -0.005, 0.001, -0.0002],
        }
        info = self._one("head_left_fisheye", observed=(384, 307),
                         source_size=(1920, 1536), calibration=fisheye_cal)
        self.assertEqual(info.distortion_model, "equidistant")
        self.assertEqual(info.source, "derived-from-K")
        self.assertIsNone(info.half_fov_rad)
        self.assertEqual(list(info.D), [0.02, -0.005, 0.001, -0.0002])
        self.assertAlmostEqual(info.K[0], 500.0 * (384.0 / 1920.0))
        self.assertAlmostEqual(info.K[4], 500.0 * (307.0 / 1536.0))

        # Before an RGB frame is observed, output size is unknown -> never emit native K.
        unobserved = self._one("head_left_fisheye", observed=None, calibration=fisheye_cal)
        self.assertIsNone(unobserved.K)
        self.assertIsNone(unobserved.D)
        self.assertEqual((unobserved.width, unobserved.height, unobserved.source), (None, None, "unknown"))
        self.assertTrue(unobserved.vendor["native_calibration_ready"])

    def test_invalid_calibration_degrades_to_fallback(self):
        bad_cases = (
            {"width": 1280, "height": 800, "K": [math.nan, 0, 640, 0, 640, 400, 0, 0, 1]},
            {"width": 1280, "height": 800, "K": [1, 2, 3]},
            {"width": 1280, "height": 800, "K": [0.0, 0, 640, 0, 640, 400, 0, 0, 1]},
        )
        for bad in bad_cases:
            info = self._one("chest_front_d457_rgb", observed=(384, 240),
                             source_size=(1280, 800), calibration=bad)
            self.assertIsNone(info.K)
            self.assertEqual(info.source, "vendor-spec")

    def test_every_stream_parses_and_depth_declares_contract_size(self):
        for key, spec in cameras.STREAMS.items():
            for observed in (None, (384, 240), (640, 480)):
                for source_size in (None, (1280, 800), (848, 480)):
                    info = self._one(key, observed, source_size)
                    self.assertEqual((info.id, info.format, info.K, info.D),
                                     (cameras.stream_id(key), spec["format"], None, None))
                    if spec["channel"] == "depth":
                        self.assertEqual((info.width, info.height), cameras.DEPTH_CONTRACT)

    def test_distortion_models_and_fisheye_bounds(self):
        before = self._one("head_left_fisheye")
        self.assertEqual((before.width, before.height, before.source), (None, None, "unknown"))
        for key, spec in cameras.STREAMS.items():
            if cameras.PHYSICAL[spec["camera"]]["lens"] == "fisheye":
                info = self._one(key, (384, 240), (1920, 1200))
                self.assertEqual((info.distortion_model, info.half_fov_rad, info.source), ("fisheye", None, "unknown"))
                self.assertEqual(info.vendor["source_size"], [1920, 1200])
        self.assertEqual(self._one("chest_front_d457_depth").distortion_model, "pinhole")
        self.assertEqual(self._one("chest_front_d457_rgb", (384, 240)).distortion_model, "unknown")

    def test_fov_validation_requires_matching_native_aspect(self):
        d457_rgb = self._one("chest_front_d457_rgb", (384, 240), (1280, 800))
        self.assertEqual(d457_rgb.source, "vendor-spec")
        self.assertAlmostEqual(d457_rgb.half_fov_rad, math.radians(45.0))
        unknown_rgb = self._one("chest_front_d457_rgb", (384, 240))
        self.assertEqual((unknown_rgb.half_fov_rad, unknown_rgb.source), (None, "unknown"))
        self.assertIn("not known yet", unknown_rgb.vendor["note"])
        cropped_rgb = self._one("chest_front_d457_rgb", (384, 216), (1280, 720))
        self.assertIsNone(cropped_rgb.half_fov_rad)
        self.assertIn("1280x720", cropped_rgb.vendor["note"])

        unknown_depth = self._one("waist_front_d415_depth")
        self.assertEqual((unknown_depth.half_fov_rad, unknown_depth.source), (None, "unknown"))
        self.assertIn("not known yet", unknown_depth.vendor["note"])
        native_depth = self._one("waist_front_d415_depth", source_size=(848, 480))
        self.assertAlmostEqual(native_depth.half_fov_rad, math.radians(32.5))
        self.assertEqual(resolve_half_fov(native_depth), (native_depth.half_fov_rad, "vendor-spec"))
        self.assertIsNone(self._one("waist_front_d415_depth", source_size=(640, 480)).half_fov_rad)

    def test_resize_and_relay_recorded_in_pipeline(self):
        resized = self._one("chest_front_d457_depth", source_size=(848, 480))
        self.assertIn("848x480", resized.vendor["resized"])
        self.assertEqual(resized.pipeline[-1], "agibot/a3/depth_to_640x480")
        native = self._one("chest_front_d457_depth", source_size=(640, 480))
        self.assertNotIn("resized", native.vendor)
        self.assertEqual(native.pipeline, ("agibot/a3/chest_front_d457/depth",))
        relay = self._one("head_left_fisheye", pipeline_extra=["agibot/a3/jazzy_relay"])
        self.assertEqual(relay.pipeline, ("agibot/a3/head_left_fisheye/rgb", "agibot/a3/jazzy_relay"))


if __name__ == "__main__":
    unittest.main()
