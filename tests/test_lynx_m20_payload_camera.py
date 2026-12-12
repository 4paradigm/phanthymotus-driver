import sys
import time
import unittest
from pathlib import Path
from types import ModuleType
from unittest.mock import Mock, patch

DRIVER = Path(__file__).resolve().parents[1] / "deep_robotics" / "lynx_m20"
sys.path.insert(0, str(DRIVER))
from hikvision_camera import Camera, jpeg_dimensions

JPEG = bytes.fromhex("ffd8ffc0000b080002000301011100ffd9")


class PayloadCameraTests(unittest.TestCase):
    def test_image_uses_native_jpeg_without_decoder_process(self):
        docker = (DRIVER / "Dockerfile").read_text(encoding="utf-8")
        self.assertIn("hikvision_camera.py", docker)
        self.assertNotIn(" ffmpeg ", docker)
        self.assertNotIn("rtsp_url_file", (DRIVER / "config.yaml").read_text(encoding="utf-8"))

    def test_publishers_prepared_before_core_bridge_starts(self):
        sensor = ModuleType("sensor_msgs")
        msg = ModuleType("sensor_msgs.msg")
        msg.CompressedImage = type("CompressedImage", (), {})
        sensor.msg = msg
        nodes = Mock()
        card = Camera(nodes, "test", "camera", {"enabled": True})
        with patch.dict(sys.modules, {"sensor_msgs": sensor, "sensor_msgs.msg": msg}):
            card.prepare_core()
            card.prepare_core()
        self.assertEqual(2, nodes.core.create_publisher.call_count)
        self.assertEqual("/test/lynx_m20/camera", nodes.core.create_publisher.call_args_list[0].args[1])
        self.assertEqual("/test/lynx_m20/camera/snapshot", nodes.core.create_publisher.call_args_list[1].args[1])

    def test_jpeg_dimensions_and_rejection(self):
        self.assertEqual((3, 2), jpeg_dimensions(JPEG))
        for raw in (b"not image", b"\xff\xd8\xff\xd9", JPEG[:-2]):
            with self.assertRaises(ValueError):
                jpeg_dimensions(raw)

    def test_native_snapshot_independent_of_preview(self):
        client = Mock()
        client.request.return_value = JPEG
        card = Camera(None, "test", "camera", {"enabled": True, "snapshot_channel_id": 101}, client)
        card._publish_snapshot = Mock()
        result = card.dispatch("snapshot", {})
        self.assertEqual("ready", result["state"])
        self.assertEqual([3, 2], result["dimensions"])
        self.assertEqual("/test/lynx_m20/camera/snapshot", result["topic_out"][0]["topic"])
        client.request.assert_called_once_with("/ISAPI/Streaming/channels/101/picture", max_bytes=8*1024*1024)
        self.assertIsNone(card.worker)

    def test_snapshot_fails_closed_without_channel(self):
        client = Mock()
        card = Camera(None, "test", "camera", {"enabled": True}, client)
        self.assertEqual("error", card.dispatch("snapshot", {})["state"])
        client.request.assert_not_called()

    def test_disabled_and_bounded_failures(self):
        client = Mock()
        card = Camera(None, "test", "camera", {}, client)
        card.start()
        self.assertEqual("error", card.dispatch("start", {})["state"])
        client.request.assert_not_called()
        failing = Camera(None, "test", "camera", {"enabled": True, "snapshot_channel_id": 101}, client)
        client.request.side_effect = OSError()
        with patch.object(failing.cancel, "wait", return_value=False):
            failing._loop()
        self.assertEqual(3, client.request.call_count)
        self.assertEqual(3, failing.retries)
        self.assertFalse(failing.info()["ready"])

    def test_preview_publishes_new_frames_and_stops(self):
        sensor = ModuleType("sensor_msgs")
        msg = ModuleType("sensor_msgs.msg")
        msg.CompressedImage = type("CompressedImage", (), {})
        sensor.msg = msg
        client = Mock()
        client.request.return_value = JPEG
        nodes = Mock()
        card = Camera(nodes, "test", "camera", {"enabled": True, "snapshot_channel_id": 101}, client)
        with patch.dict(sys.modules, {"sensor_msgs": sensor, "sensor_msgs.msg": msg}), \
             patch.object(Camera, "_message", side_effect=lambda frame: frame):
            card.prepare_core()
            self.assertEqual("running", card.dispatch("start", {})["state"])
            deadline = time.monotonic() + 2
            while card.count < 3 and time.monotonic() < deadline:
                time.sleep(.01)
            self.assertGreaterEqual(card.count, 3)
            self.assertTrue(card.info()["ready"])
            self.assertEqual([3, 2], card.info()["preview_dimensions"])
            self.assertEqual("idle", card.dispatch("stop", {})["state"])
            self.assertIsNone(card.worker)
        self.assertGreaterEqual(nodes.core.create_publisher.return_value.publish.call_count, 3)

    def test_failed_stop_blocks_restart(self):
        card = Camera(None, "test", "camera", {"enabled": True, "snapshot_channel_id": 101})
        with patch.object(card, "stop", return_value={"state": "error"}), patch.object(card, "_read") as read:
            self.assertEqual("error", card._open()["state"])
            read.assert_not_called()
