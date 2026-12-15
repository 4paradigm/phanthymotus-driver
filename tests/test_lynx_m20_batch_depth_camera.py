from pathlib import Path
from types import SimpleNamespace
from unittest.mock import Mock, patch
import json
import sys
import unittest

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "deep_robotics/lynx_m20"))
import device

import zlib
import depth_camera


class DepthBridgeTest(unittest.TestCase):
    def image(self, big_endian=0, padding=0):
        pixel = b"\x12\x34" if big_endian else b"\x34\x12"
        return SimpleNamespace(width=640, height=480, encoding="16UC1", is_bigendian=big_endian,
                               step=1280+padding, data=(pixel*640+b"Z"*padding)*480)

    def test_padded_big_endian_rows_are_normalized(self):
        decoded = zlib.decompress(depth_camera.depth_packet(self.image(1, 3)))
        self.assertEqual(b"\x34\x12"*(640*480), decoded)

    def test_invalid_layout_does_not_generate_a_frame(self):
        image = self.image()
        image.data = image.data[:-1]
        with self.assertRaises(ValueError):
            depth_camera.depth_packet(image)

    def test_invalid_dimensions_are_rejected_instead_of_assuming_a_scale(self):
        image = self.image()
        image.width = 320
        with self.assertRaises(ValueError):
            depth_camera.depth_packet(image)
