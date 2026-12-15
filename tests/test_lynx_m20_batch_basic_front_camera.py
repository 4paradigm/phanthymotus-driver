from pathlib import Path
from types import SimpleNamespace
from unittest.mock import Mock, patch
import json
import sys
import unittest

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "deep_robotics/lynx_m20"))
import device

from io import BytesIO
import front_camera


class FrontCameraTest(unittest.TestCase):
    def test_jpeg_frames_stay_separate(self):
        frames = [b"\xff\xd8front1\xff\xd9", b"\xff\xd8front2\xff\xd9"]
        self.assertEqual(frames, list(front_camera._jpeg_frames(BytesIO(b"".join(frames)))))

    def test_only_the_front_route_is_replaced_when_enabled(self):
        streams = {key: {"url": key} for key in ("camera_front", "camera_rear")}
        nodes = SimpleNamespace(core=Mock(), rtsp_streams=streams, is_pro=False)
        with patch.object(device, "M20Nodes", return_value=nodes), \
             patch.object(front_camera, "FrontCamera") as camera:
            plugins = device.build_plugins({"front_camera_jpeg": True}, "host", None)
        self.assertNotIn("camera_front", streams)
        self.assertIn("camera_rear", streams)
        self.assertIs(camera.return_value, plugins[-1])

    def test_invalid_frames_fail_without_emitting_an_image(self):
        with self.assertRaises(ValueError):
            list(front_camera._jpeg_frames(BytesIO(b"invalid\xff\xd9")))
