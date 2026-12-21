import unittest

import numpy as np

from object_localization import pixel_to_3d
from localization_plugin import LocalizationPlugin


class FakeDepthReader:

    def get_snapshot(self):
        return {
            "depth_mm": np.full(
                (480, 640), 800, dtype=np.uint16
            ),
            "K": np.array([
                [600, 0, 320],
                [0, 600, 240],
                [0, 0, 1],
            ]),
            "frame_id": "test_camera_optical_frame",
            "stamp_ns": 123456789,
            "age_ms": 10.0,
        }

    def close(self):
        pass


class TestObjectLocalization(unittest.TestCase):

    def setUp(self):
        self.reader = FakeDepthReader()
        self.snapshot = self.reader.get_snapshot()

    def test_center_pixel(self):
        result = pixel_to_3d(
            320, 240,
            self.snapshot["depth_mm"],
            self.snapshot["K"],
        )
        np.testing.assert_allclose(
            result["point_camera_m"],
            [0.0, 0.0, 0.8],
        )

    def test_offset_pixel(self):
        result = pixel_to_3d(
            380, 240,
            self.snapshot["depth_mm"],
            self.snapshot["K"],
        )
        np.testing.assert_allclose(
            result["point_camera_m"],
            [0.08, 0.0, 0.8],
        )

    def test_invalid_depth(self):
        with self.assertRaises(ValueError):
            pixel_to_3d(
                320, 240,
                np.zeros((480, 640)),
                self.snapshot["K"],
            )

    def test_out_of_bounds(self):
        with self.assertRaises(ValueError):
            pixel_to_3d(
                640, 240,
                self.snapshot["depth_mm"],
                self.snapshot["K"],
            )

    def test_plugin_lifecycle(self):
        plugin = LocalizationPlugin(FakeDepthReader)

        self.assertEqual(
            plugin.dispatch("info", {})["state"],
            "idle",
        )

        plugin.dispatch("start", {})

        result = plugin.dispatch(
            "locate",
            {"u": 380, "v": 240},
        )

        np.testing.assert_allclose(
            result["point_camera_m"],
            [0.08, 0.0, 0.8],
        )

        plugin.dispatch("stop", {})

        with self.assertRaises(RuntimeError):
            plugin.dispatch(
                "locate",
                {"u": 380, "v": 240},
            )


if __name__ == "__main__":
    unittest.main()