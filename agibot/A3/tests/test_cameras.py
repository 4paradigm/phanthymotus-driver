"""Pure tests for agibot/A3/cameras.py: inventory and camera_info declarations.

No ROS needed. Run: python3 -m pytest agibot/A3/tests/test_cameras.py -q
"""
from __future__ import annotations

import ast
import math
import struct
import sys
import unittest
import xml.etree.ElementTree as ET
import zlib
from pathlib import Path

DEVICE_DIR = Path(__file__).resolve().parent.parent
REPO_ROOT = DEVICE_DIR.parent.parent
for path in (str(REPO_ROOT), str(DEVICE_DIR)):
    if path not in sys.path:
        sys.path.insert(0, path)

import cameras  # noqa: E402
from common.camera_info import parse, resolve_half_fov  # noqa: E402


def _jpeg(width, height, sof=0xC0):
    """Smallest byte string jpeg_size() must parse: SOI, APP0, DQT, SOFn."""
    app0 = b"\xff\xe0" + struct.pack(">H", 16) + b"JFIF\x00\x01\x01\x00\x00\x01\x00\x01\x00\x00"
    dqt = b"\xff\xdb" + struct.pack(">H", 67) + bytes(65)
    sof_body = struct.pack(">BHHB", 8, height, width, 3) + bytes(9)
    sof_seg = bytes([0xFF, sof]) + struct.pack(">H", 2 + len(sof_body)) + sof_body
    return b"\xff\xd8" + app0 + dqt + sof_seg + b"\xff\xd9"


def _relay_camera_literal():
    """jazzy_relay.CAMERAS as written, before the env filter is applied."""
    tree = ast.parse((DEVICE_DIR / "jazzy_relay.py").read_text(encoding="utf-8"))
    for node in tree.body:
        if isinstance(node, ast.Assign) and any(
                isinstance(t, ast.Name) and t.id == "CAMERAS" for t in node.targets):
            return ast.literal_eval(node.value)
    raise AssertionError("jazzy_relay.CAMERAS literal not found")


class InventoryTests(unittest.TestCase):
    def test_ten_streams_from_eight_physical_cameras(self):
        self.assertEqual(len(cameras.STREAMS), 10)
        self.assertEqual({s["camera"] for s in cameras.STREAMS.values()}, set(cameras.PHYSICAL))
        self.assertEqual(len(cameras.PHYSICAL), 8)

    def test_relay_list_matches_inventory(self):
        relay = _relay_camera_literal()
        self.assertEqual(relay, {key: spec["robot_topic"] for key, spec in cameras.STREAMS.items()})

    def test_config_streams_are_known(self):
        import yaml
        config = yaml.safe_load((DEVICE_DIR / "config.yaml").read_text(encoding="utf-8"))
        for key in config["plugins"]["camera"]["streams"]:
            self.assertIn(key, cameras.STREAMS)

    def test_formats_follow_channel(self):
        for key, spec in cameras.STREAMS.items():
            expected = "image/depth-zlib" if spec["channel"] == "depth" else "image/jpeg"
            self.assertEqual(spec["format"], expected, key)

    def test_ids_are_unique_and_stable(self):
        ids = [cameras.stream_id(key) for key in cameras.STREAMS]
        self.assertEqual(len(ids), len(set(ids)))
        self.assertEqual(cameras.stream_id("chest_front_d457_depth"),
                         "agibot/a3/chest_front_d457/depth")

    def test_urdf_links_exist(self):
        root = ET.parse(DEVICE_DIR / "resource" / "a3_ultra.urdf").getroot()
        links = {link.get("name") for link in root.iter("link")}
        for name, camera in cameras.PHYSICAL.items():
            if camera["urdf_link"]:
                self.assertIn(camera["urdf_link"], links, name)

    def test_wrist_cameras_absent(self):
        self.assertFalse(any("wrist" in key for key in cameras.STREAMS))


class FrameSizeTests(unittest.TestCase):
    def test_jpeg_size_reads_sof0_and_progressive(self):
        self.assertEqual(cameras.jpeg_size(_jpeg(384, 240)), (384, 240))
        self.assertEqual(cameras.jpeg_size(_jpeg(384, 216, sof=0xC2)), (384, 216))

    def test_jpeg_size_rejects_non_jpeg(self):
        self.assertIsNone(cameras.jpeg_size(b""))
        self.assertIsNone(cameras.jpeg_size(b"not a jpeg"))
        self.assertIsNone(cameras.jpeg_size(_jpeg(384, 240)[:30]))

    def test_jpeg_size_with_real_encoder(self):
        try:
            import cv2
            import numpy as np
        except ImportError:
            self.skipTest("numpy/cv2 not installed")
        ok, data = cv2.imencode(".jpg", np.zeros((216, 384, 3), np.uint8))
        self.assertTrue(ok)
        self.assertEqual(cameras.jpeg_size(data.tobytes()), (384, 216))

    def test_depth_size_matches_pixel_count(self):
        payload = zlib.compress(bytes(848 * 480 * 2), 1)
        self.assertEqual(cameras.depth_size(payload), (848, 480))
        self.assertEqual(cameras.depth_size(zlib.compress(bytes(640 * 480 * 2))), (640, 480))

    def test_depth_size_unknown_shape_is_none(self):
        self.assertIsNone(cameras.depth_size(zlib.compress(bytes(100 * 2))))
        self.assertIsNone(cameras.depth_size(b"not zlib"))


class DeclarationTests(unittest.TestCase):
    def _one(self, key, observed=None):
        declarations = cameras.declare(key, f"/agibot_a3/camera_{key}", observed=observed)
        self.assertEqual(len(declarations), 1)
        return parse(declarations[0])

    def test_every_stream_parses_with_and_without_a_frame(self):
        for key, spec in cameras.STREAMS.items():
            size = (848, 480) if spec["channel"] == "depth" else (384, 240)
            for observed in (None, size, (384, 216), (640, 480)):
                info = self._one(key, observed)
                self.assertEqual(info.id, cameras.stream_id(key))
                self.assertEqual(info.format, spec["format"])
                self.assertIsNone(info.K)
                self.assertIsNone(info.D)

    def test_unknown_size_before_first_frame(self):
        info = self._one("head_left_fisheye")
        self.assertIsNone(info.width)
        self.assertIsNone(info.height)
        self.assertEqual(info.source, "unknown")

    def test_fisheye_declares_model_but_no_angle(self):
        for key, spec in cameras.STREAMS.items():
            if cameras.PHYSICAL[spec["camera"]]["lens"] != "fisheye":
                continue
            info = self._one(key, (384, 240))
            self.assertEqual(info.distortion_model, "fisheye", key)
            self.assertIsNone(info.half_fov_rad, key)
            self.assertEqual(info.source, "unknown", key)
            self.assertEqual((info.width, info.height), (384, 240))

    def test_realsense_depth_is_pinhole_rgb_unknown(self):
        self.assertEqual(self._one("chest_front_d457_depth", (848, 480)).distortion_model, "pinhole")
        self.assertEqual(self._one("chest_front_d457_rgb", (384, 240)).distortion_model, "unknown")

    def test_datasheet_fov_only_at_matching_aspect(self):
        d457_rgb = self._one("chest_front_d457_rgb", (384, 240))      # 16:10
        self.assertEqual(d457_rgb.source, "vendor-spec")
        self.assertAlmostEqual(d457_rgb.half_fov_rad, math.radians(45.0))
        self.assertIsNone(self._one("chest_front_d457_rgb", (384, 216)).half_fov_rad)  # 16:9

        d415_depth = self._one("waist_front_d415_depth", (1280, 720))
        self.assertAlmostEqual(d415_depth.half_fov_rad, math.radians(32.5))
        self.assertEqual(resolve_half_fov(d415_depth), (d415_depth.half_fov_rad, "vendor-spec"))
        cropped = self._one("waist_front_d415_depth", (640, 480))
        self.assertIsNone(cropped.half_fov_rad)
        self.assertEqual(cropped.source, "unknown")
        self.assertIn("datasheet FOV not applied", cropped.vendor["note"])

    def test_depth_contract_mismatch_is_reported(self):
        self.assertIn("depth_contract", self._one("chest_front_d457_depth", (848, 480)).vendor)
        self.assertNotIn("depth_contract", self._one("chest_front_d457_depth", (640, 480)).vendor)

    def test_pipeline_records_relay(self):
        raw = cameras.declare("head_left_fisheye", "/t", pipeline_extra=["agibot/a3/jazzy_relay"])[0]
        self.assertEqual(raw["pipeline"], ["agibot/a3/head_left_fisheye/rgb", "agibot/a3/jazzy_relay"])


if __name__ == "__main__":
    unittest.main()
