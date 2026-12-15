from io import BytesIO
from pathlib import Path
from types import ModuleType, SimpleNamespace
from unittest.mock import Mock, patch
import sys
import unittest

DRIVER = Path(__file__).resolve().parents[1] / "deep_robotics/lynx_m20"
sys.path.insert(0, str(DRIVER))
import device
import rear_camera


class RearCameraTests(unittest.TestCase):
    def test_marker_pairs_produce_distinct_images_across_reads(self):
        class Source:
            def __init__(self):
                self.chunks = iter([b"\xff", b"\xd8a\xff", b"\xd9\xff\xd8b\xff\xd9", b""])

            def read1(self, size):
                return next(self.chunks)

        self.assertEqual([b"\xff\xd8a\xff\xd9", b"\xff\xd8b\xff\xd9"],
                         list(rear_camera._jpeg_frames(Source())))

    def test_frame_buffer_rejects_unbounded_or_invalid_data(self):
        with self.assertRaises(ValueError):
            list(rear_camera._jpeg_frames(BytesIO(b"junk\xff\xd9")))
        with patch.object(rear_camera, "_JPEG_LIMIT", 4), self.assertRaises(ValueError):
            list(rear_camera._jpeg_frames(BytesIO(b"\xff\xd8abc")))

    def test_registration_replaces_only_rear_when_enabled(self):
        for enabled in (False, True):
            with self.subTest(enabled=enabled):
                streams = {name: {"url": name} for name in ("camera_front", "camera_rear")}
                nodes = SimpleNamespace(core=Mock(), rtsp_streams=streams, is_pro=False)
                with patch.object(device, "M20Nodes", return_value=nodes), \
                     patch.object(rear_camera, "RearCamera") as new_camera:
                    plugins = device.build_plugins({"rear_camera_jpeg": enabled}, "host", None)
                self.assertIn("camera_front", streams)
                self.assertEqual(not enabled, "camera_rear" in streams)
                if enabled:
                    new_camera.assert_called_once_with(nodes.core, "host", "camera_rear")
                    self.assertIs(plugins[-1], new_camera.return_value)
                else:
                    new_camera.assert_not_called()

    def test_worker_publishes_compressed_frames_without_echoing_url(self):
        class Image:
            def __init__(self):
                self.header = SimpleNamespace(stamp=None)

        sensor_messages = ModuleType("sensor_msgs.msg")
        sensor_messages.CompressedImage = Image
        node = Mock()
        raw = b"\xff\xd8rear\xff\xd9"
        process = Mock()
        process.poll.return_value = 0
        process.stdout = BytesIO(raw)
        with patch.dict(sys.modules, {"sensor_msgs.msg": sensor_messages}):
            camera = rear_camera.RearCamera(node, "host", "rtsp://private.invalid/rear")
        with patch.object(rear_camera.subprocess, "Popen", return_value=process):
            camera._capture()
        self.assertEqual(raw, node.create_publisher.return_value.publish.call_args.args[0].data)
        self.assertNotIn("private.invalid", repr(camera.dispatch("info", {})))
