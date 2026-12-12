import sys, unittest
from pathlib import Path
from unittest.mock import Mock,patch
from types import ModuleType
from types import SimpleNamespace as N
DRIVER=Path(__file__).resolve().parents[1]/"deep_robotics"/"lynx_m20"
sys.path.insert(0,str(DRIVER))
from rtsp_camera import Camera, jpeg_dimensions, Frames

# Minimal marker-valid SOF0 fixture; not an authenticated device frame.
JPEG=bytes.fromhex("ffd8ffc0000b080002000301011100ffd9")

class PayloadCameraTests(unittest.TestCase):
    def test_image_installs_preview_decoder(self):
        docker=(DRIVER/"Dockerfile").read_text(encoding="utf-8")
        self.assertRegex(docker,r"apt-get install -y --no-install-recommends[^\n]*\bffmpeg\b")
    def test_publishers_prepared_before_core_bridge_starts(self):
        sensor=ModuleType("sensor_msgs")
        msg=ModuleType("sensor_msgs.msg")
        msg.CompressedImage=type("CompressedImage",(),{})
        sensor.msg=msg
        nodes=Mock()
        card=Camera(nodes,"test","camera",{"enabled":True})
        with patch.dict(sys.modules,{"sensor_msgs":sensor,"sensor_msgs.msg":msg}):
            card.prepare_core()
            card.prepare_core()
        self.assertEqual(2,nodes.core.create_publisher.call_count)
        self.assertEqual("/test/lynx_m20/camera",nodes.core.create_publisher.call_args_list[0].args[1])
        self.assertEqual("/test/lynx_m20/camera/snapshot",nodes.core.create_publisher.call_args_list[1].args[1])
    def test_jpeg_dimensions_and_rejection(self):
        self.assertEqual((3,2),jpeg_dimensions(JPEG))
        for raw in (b"not image",b"\xff\xd8\xff\xd9",JPEG[:-2]):
            with self.assertRaises(ValueError):jpeg_dimensions(raw)
    def test_native_snapshot_independent_of_video(self):
        nodes=Mock()
        card=Camera(nodes,"test","camera",{"enabled":True,"snapshot_channel_id":101})
        card._publish_snapshot=Mock()
        with patch("rtsp_camera.Client") as client:
            client.return_value.request.return_value=JPEG
            r=card.dispatch("snapshot",{})
            self.assertEqual("ready",r["state"])
            self.assertEqual([3,2],r["dimensions"])
            self.assertEqual("/test/lynx_m20/camera/snapshot",r["topic_out"][0]["topic"])
            client.return_value.request.assert_called_once_with("/ISAPI/Streaming/channels/101/picture",max_bytes=8*1024*1024)
        self.assertIsNone(card.proc)
    def test_snapshot_fails_closed_without_channel(self):
        card=Camera(None,"test","camera",{"enabled":True})
        with patch("rtsp_camera.Client") as client:
            self.assertEqual("error",card.dispatch("snapshot",{})["state"])
            client.return_value.request.assert_not_called()
    def test_no_boot_or_unbounded_retry(self):
        card=Camera(None,"test","camera",{})
        self.assertEqual("error",card.dispatch("start",{})["state"])
        self.assertFalse(card.info()["ready"])
        self.assertLessEqual(card.max_retries,3)
    def test_eof_retries_are_bounded(self):
        card=Camera(None,"test","camera",{"enabled":True})
        process=Mock()
        process.stdout.read.return_value=b""
        process.poll.return_value=0
        card.proc=process
        with patch.object(card,"_spawn",return_value=process) as spawn,patch.object(card.cancel,"wait",return_value=False):
            card._loop(process)
        self.assertEqual(3,spawn.call_count)
        self.assertEqual(3,card.retries)
        self.assertIsNone(card.proc)

    def test_failed_stop_blocks_restart(self):
        card=Camera(None,"test","camera",{"enabled":True})
        with patch.object(card,"stop",return_value={"state":"error"}) as stop,patch.object(card,"_spawn") as spawn:
            self.assertEqual("error",card._open()["state"])
            stop.assert_called_once()
            spawn.assert_not_called()
