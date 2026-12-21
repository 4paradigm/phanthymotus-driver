"""ROS-free tests for Adam ZED ``motus.camera/1`` camera_info declarations."""

from __future__ import annotations

import math
from pathlib import Path
import sys
import threading
import types
import unittest

DEVICE_DIR = Path(__file__).resolve().parent
REPO_ROOT = DEVICE_DIR.parents[1]
for path in (str(REPO_ROOT), str(DEVICE_DIR)):
    if path not in sys.path:
        sys.path.insert(0, path)

sys.modules.setdefault("numpy", types.ModuleType("numpy"))

from common.camera_info import parse  # noqa: E402
from device import (  # noqa: E402
    ZedCameraPlugin,
    _build_zed_camera_info,
    _depth_crop_box,
)


def _camera_plugin(state=None, *, resolution_name="VGA", camera_flip=True):
    """Build a minimal ZedCameraPlugin instance without ROS/ZED hardware."""
    camera = object.__new__(ZedCameraPlugin)
    camera._lock = threading.Lock()
    camera._topics = {
        "camera_head": "/adam_sp/camera/head",
        "camera_depth": "/adam_sp/camera/head/depth",
        "camera_pointcloud": "/adam_sp/camera/head/points",
    }
    camera._card_enabled = {
        "camera_head": True,
        "camera_depth": True,
        "camera_pointcloud": False,
    }
    camera._running = False
    camera._pointcloud_enabled = False
    camera._resolution_name = resolution_name
    camera._camera_flip = camera_flip
    camera._state = dict(state or {
        "state": "idle",
        "available": False,
        "source": "zed-sdk-local",
        "left_intrinsics": None,
        "stereo_baseline_m": None,
    })
    return camera


class AdamCameraInfoTests(unittest.TestCase):
    def test_idle_unopened_reports_unknown_without_guessing_optics(self):
        plugin = _camera_plugin()

        head = plugin.dispatch("info", {"_tool_name": "camera_head"})
        self.assertEqual(len(head["camera_info"]), 1)
        head_info = parse(head["camera_info"][0])
        self.assertEqual(head_info.id, "pndbotics/adam/camera_head")
        self.assertEqual((head_info.width, head_info.height), (None, None))
        self.assertIsNone(head_info.K)
        self.assertIsNone(head_info.D)
        self.assertIsNone(head_info.half_fov_rad)
        self.assertEqual((head_info.distortion_model, head_info.source), ("unknown", "unknown"))
        self.assertEqual(head_info.vendor["note"], "waiting for ZED SDK calibration")

        depth = plugin.dispatch("info", {"_tool_name": "camera_depth"})
        self.assertEqual(len(depth["camera_info"]), 1)
        depth_info = parse(depth["camera_info"][0])
        self.assertEqual(depth_info.id, "pndbotics/adam/camera_depth")
        self.assertEqual((depth_info.width, depth_info.height), (640, 480))
        self.assertIsNone(depth_info.K)
        self.assertEqual((depth_info.distortion_model, depth_info.source), ("unknown", "unknown"))
        self.assertEqual(depth_info.vendor["aligned_to"], "pndbotics/adam/camera_head")
        self.assertEqual(depth_info.vendor["unit"], "mm")

        pointcloud = plugin.dispatch("info", {"_tool_name": "camera_pointcloud"})
        self.assertNotIn("camera_info", pointcloud)

    def test_vga_and_hd720_intrinsics_and_depth_crop_resize_k_math(self):
        cases = [
            (
                "VGA",
                672,
                376,
                350.0,
                352.0,
                331.0,
                190.0,
                [0.0, 0.0, 0.0, 0.0, 0.0],
                0.063,
            ),
            (
                "HD720",
                1280,
                720,
                690.5,
                691.5,
                645.0,
                362.0,
                [0.0, 0.0, 0.0, 0.0, 0.0],
                0.063,
            ),
        ]
        for res_name, w, h, fx, fy, cx, cy, disto, baseline in cases:
            state = {
                "state": "running",
                "available": True,
                "source": "zed-sdk-local",
                "resolution": {"width": w, "height": h},
                "left_intrinsics": {
                    "fx": fx, "fy": fy, "cx": cx, "cy": cy, "distortion": disto,
                },
                "stereo_baseline_m": baseline,
            }
            plugin = _camera_plugin(state, resolution_name=res_name)

            head_info = parse(plugin.dispatch("info", {"_tool_name": "camera_head"})["camera_info"][0])
            self.assertEqual((head_info.width, head_info.height), (w, h))
            self.assertEqual(head_info.distortion_model, "pinhole")
            self.assertEqual(head_info.source, "derived-from-K")
            self.assertEqual(list(head_info.K), [fx, 0.0, cx, 0.0, fy, cy, 0.0, 0.0, 1.0])
            self.assertEqual(list(head_info.D), disto)
            self.assertEqual(head_info.pipeline, ("pndbotics/adam/camera_head",))
            expected_hfov = 0.5 * (math.atan(cx / fx) + math.atan((w - cx) / fx))
            expected_vfov = 0.5 * (math.atan(cy / fy) + math.atan((h - cy) / fy))
            self.assertAlmostEqual(head_info.half_fov_rad, expected_hfov)
            self.assertAlmostEqual(head_info.half_fov_v_rad, expected_vfov)
            self.assertAlmostEqual(head_info.vendor["stereo_baseline_m"], baseline)

            depth_info = parse(plugin.dispatch("info", {"_tool_name": "camera_depth"})["camera_info"][0])
            left, top, crop_w, crop_h = _depth_crop_box(w, h)
            sx, sy = 640.0 / crop_w, 480.0 / crop_h
            self.assertEqual((depth_info.width, depth_info.height), (640, 480))
            self.assertEqual(depth_info.distortion_model, "pinhole")
            self.assertEqual(depth_info.source, "derived-from-K")
            self.assertEqual(depth_info.pipeline, (
                "pndbotics/adam/camera_head",
                "pndbotics/adam/depth_crop_4x3",
                "pndbotics/adam/depth_resize_640x480",
            ))
            self.assertEqual(depth_info.vendor["crop_box"], [left, top, crop_w, crop_h])
            self.assertAlmostEqual(depth_info.K[0], fx * sx)
            self.assertAlmostEqual(depth_info.K[4], fy * sy)
            self.assertAlmostEqual(depth_info.K[2], (cx - left) * sx)
            self.assertAlmostEqual(depth_info.K[5], (cy - top) * sy)

    def test_depth_crop_handles_portrait_source_and_640x480_exact(self):
        # Portrait frame (width * 3 < height * 4) crops vertically.
        portrait_state = {
            "resolution": {"width": 480, "height": 800},
            "left_intrinsics": {"fx": 500.0, "fy": 500.0, "cx": 240.0, "cy": 400.0, "distortion": []},
        }
        left, top, cw, ch = _depth_crop_box(480, 800)
        self.assertEqual((left, top, cw, ch), (0, 220, 480, 360))
        depth_info = parse(_build_zed_camera_info(
            "camera_depth", "/adam_sp/camera/head/depth", "image/depth-zlib", portrait_state,
        )[0])
        self.assertAlmostEqual(depth_info.K[0], 500.0 * (640.0 / 480.0))
        self.assertAlmostEqual(depth_info.K[4], 500.0 * (480.0 / 360.0))
        self.assertAlmostEqual(depth_info.K[2], 240.0 * (640.0 / 480.0))
        self.assertAlmostEqual(depth_info.K[5], (400.0 - 220.0) * (480.0 / 360.0))

        # Exact 640x480 needs neither crop nor resize pipeline stage.
        exact_state = {
            "resolution": {"width": 640, "height": 480},
            "left_intrinsics": {"fx": 400.0, "fy": 400.0, "cx": 320.0, "cy": 240.0, "distortion": [0.0] * 5},
        }
        exact_depth = parse(_build_zed_camera_info(
            "camera_depth", "/adam_sp/camera/head/depth", "image/depth-zlib", exact_state,
        )[0])
        self.assertEqual(exact_depth.pipeline, ("pndbotics/adam/camera_head",))

    def test_nonzero_distortion_stays_unknown_and_invalid_intrinsics_degrade_safely(self):
        nonzero_state = {
            "resolution": {"width": 672, "height": 376},
            "left_intrinsics": {
                "fx": 350.0, "fy": 350.0, "cx": 336.0, "cy": 188.0,
                "distortion": [-0.04, 0.01, 0.0, 0.0, 0.0],
            },
        }
        info = parse(_build_zed_camera_info(
            "camera_head", "/adam_sp/camera/head", "image/jpeg", nonzero_state,
        )[0])
        self.assertEqual(info.distortion_model, "unknown")
        self.assertTrue(info.vendor["zed_distortion_nonzero"])
        self.assertEqual(list(info.D), [-0.04, 0.01, 0.0, 0.0, 0.0])

        bad_states = [
            {"resolution": {"width": 672, "height": 376},
             "left_intrinsics": {"fx": math.nan, "fy": 350.0, "cx": 336.0, "cy": 188.0}},
            {"resolution": {"width": True, "height": 376},
             "left_intrinsics": {"fx": 350.0, "fy": 350.0, "cx": 336.0, "cy": 188.0}},
            {"resolution": {"width": 672, "height": 376},
             "left_intrinsics": {"fx": 0.0, "fy": 350.0, "cx": 336.0, "cy": 188.0}},
            {"resolution": {"width": 672, "height": 376},
             "left_intrinsics": {"fx": 350.0, "fy": 350.0, "cx": 700.0, "cy": 188.0}},
        ]
        for bad in bad_states:
            degraded = parse(_build_zed_camera_info(
                "camera_head", "/adam_sp/camera/head", "image/jpeg", bad,
            )[0])
            self.assertEqual((degraded.source, degraded.distortion_model), ("unknown", "unknown"))
            self.assertIsNone(degraded.K)


if __name__ == "__main__":
    unittest.main()
