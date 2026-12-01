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


class DepthContractTests(unittest.TestCase):
    def setUp(self):
        try:
            import numpy  # noqa: F401
        except ImportError:
            self.skipTest("numpy not installed")

    def test_resizes_any_mode_to_640x480(self):
        import numpy as np
        for width, height in ((848, 480), (1280, 720), (640, 360), (424, 240), (640, 480)):
            depth = np.arange(width * height, dtype=np.uint16).reshape(height, width)
            out = cameras.depth_to_contract(depth)
            self.assertEqual(out.shape, (480, 640), (width, height))
            self.assertEqual(out.dtype, np.uint16)

    def test_nearest_neighbour_keeps_only_real_depths(self):
        import numpy as np
        depth = np.zeros((480, 848), dtype=np.uint16)
        depth[:, 424:] = 3000          # a sharp edge: 0 mm | 3000 mm
        out = cameras.depth_to_contract(depth)
        self.assertEqual(set(np.unique(out).tolist()), {0, 3000}, "no averaged depths at the edge")

    def test_stretch_keeps_frame_edges(self):
        import numpy as np
        depth = np.zeros((720, 1280), dtype=np.uint16)
        depth[0, 0], depth[719, 1279] = 1, 2
        out = cameras.depth_to_contract(depth)
        self.assertEqual(out[0, 0], 1, "top-left kept: stretched, not cropped")
        self.assertEqual(int(out[479, 639]), 0)
        self.assertEqual(int(depth[(479 * 720) // 480, (639 * 1280) // 640]), int(out[479, 639]))

    def test_contract_size_is_returned_unchanged(self):
        import numpy as np
        depth = np.ones((480, 640), dtype=np.uint16)
        self.assertIs(cameras.depth_to_contract(depth), depth)

    def test_relay_uses_the_same_resize(self):
        """jazzy_relay cannot import cameras.py; its copy must give identical output."""
        import numpy as np
        from agibot.A3 import jazzy_relay
        self.assertEqual(jazzy_relay.DEPTH_CONTRACT, cameras.DEPTH_CONTRACT)
        depth = np.random.default_rng(1).integers(0, 9000, (720, 1280), dtype=np.uint16)
        self.assertTrue(np.array_equal(jazzy_relay._depth_to_contract(depth),
                                       cameras.depth_to_contract(depth)))


class DeclarationTests(unittest.TestCase):
    def _one(self, key, observed=None, source_size=None):
        declarations = cameras.declare(key, f"/agibot_a3/camera_{key}", observed=observed,
                                       source_size=source_size)
        self.assertEqual(len(declarations), 1)
        return parse(declarations[0])

    def test_every_stream_parses_with_and_without_a_frame(self):
        for key, spec in cameras.STREAMS.items():
            for observed in (None, (384, 240), (384, 216), (640, 480)):
                for source_size in (None, (1280, 800), (1280, 720), (848, 480)):
                    info = self._one(key, observed, source_size)
                    self.assertEqual(info.id, cameras.stream_id(key))
                    self.assertEqual(info.format, spec["format"])
                    self.assertIsNone(info.K)
                    self.assertIsNone(info.D)

    def test_depth_always_declares_the_contract_size(self):
        for key in ("chest_front_d457_depth", "waist_front_d415_depth"):
            for observed, source in ((None, None), ((848, 480), (848, 480)), (None, (1280, 720))):
                info = self._one(key, observed, source)
                self.assertEqual((info.width, info.height), cameras.DEPTH_CONTRACT, key)

    def test_unknown_size_before_first_frame(self):
        info = self._one("head_left_fisheye")
        self.assertIsNone(info.width)
        self.assertIsNone(info.height)
        self.assertEqual(info.source, "unknown")

    def test_fisheye_declares_model_but_no_angle(self):
        for key, spec in cameras.STREAMS.items():
            if cameras.PHYSICAL[spec["camera"]]["lens"] != "fisheye":
                continue
            info = self._one(key, (384, 240), (1920, 1200))
            self.assertEqual(info.distortion_model, "fisheye", key)
            self.assertIsNone(info.half_fov_rad, key)
            self.assertEqual(info.source, "unknown", key)
            self.assertEqual((info.width, info.height), (384, 240))
            self.assertEqual(info.vendor["source_size"], [1920, 1200])

    def test_realsense_depth_is_pinhole_rgb_unknown(self):
        self.assertEqual(self._one("chest_front_d457_depth").distortion_model, "pinhole")
        self.assertEqual(self._one("chest_front_d457_rgb", (384, 240)).distortion_model, "unknown")

    def test_rgb_fov_follows_native_aspect(self):
        d457_rgb = self._one("chest_front_d457_rgb", (384, 240), (1280, 800))      # 16:10
        self.assertEqual(d457_rgb.source, "vendor-spec")
        self.assertAlmostEqual(d457_rgb.half_fov_rad, math.radians(45.0))
        # Without a native size, do not infer vendor FOV from a resized preview.
        unknown = self._one("chest_front_d457_rgb", (384, 240))
        self.assertIsNone(unknown.half_fov_rad)
        self.assertEqual(unknown.source, "unknown")
        self.assertIn("not known yet", unknown.vendor["note"])
        cropped = self._one("chest_front_d457_rgb", (384, 216), (1280, 720))       # 16:9
        self.assertIsNone(cropped.half_fov_rad)
        self.assertIn("1280x720", cropped.vendor["note"])

    def test_depth_fov_needs_native_size(self):
        # Published depth is always 640x480 (4:3) after the stretch, so only
        # the native size can show which mode the camera runs in.
        unknown = self._one("waist_front_d415_depth")
        self.assertIsNone(unknown.half_fov_rad)
        self.assertEqual(unknown.source, "unknown")
        self.assertIn("not known yet", unknown.vendor["note"])

        native = self._one("waist_front_d415_depth", source_size=(848, 480))
        self.assertAlmostEqual(native.half_fov_rad, math.radians(32.5))
        self.assertEqual(resolve_half_fov(native), (native.half_fov_rad, "vendor-spec"))
        self.assertEqual((native.width, native.height), (640, 480))

        cropped = self._one("waist_front_d415_depth", source_size=(640, 480))
        self.assertIsNone(cropped.half_fov_rad)

    def test_resize_is_recorded(self):
        resized = self._one("chest_front_d457_depth", source_size=(848, 480))
        self.assertIn("848x480", resized.vendor["resized"])
        self.assertEqual(resized.pipeline[-1], "agibot/a3/depth_to_640x480")
        native = self._one("chest_front_d457_depth", source_size=(640, 480))
        self.assertNotIn("resized", native.vendor)
        self.assertEqual(native.pipeline, ("agibot/a3/chest_front_d457/depth",))

    def test_pipeline_records_relay(self):
        raw = cameras.declare("head_left_fisheye", "/t", pipeline_extra=["agibot/a3/jazzy_relay"])[0]
        self.assertEqual(raw["pipeline"], ["agibot/a3/head_left_fisheye/rgb", "agibot/a3/jazzy_relay"])


if __name__ == "__main__":
    unittest.main()
