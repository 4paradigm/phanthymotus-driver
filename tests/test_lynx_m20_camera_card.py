"""山猫 M20 相机卡三层测试：纯函数 / 插件节点 / bundle 装配。

插件层用假进程替身，不启动真实 ffmpeg、也不连相机——本机没有 M20，任何依赖
真机的断言都只会变成「在我机器上绿」。真机行为在 PR 描述里如实标注未验证。
"""

from __future__ import annotations

import importlib.util
import sys
import threading
import time
import unittest
from pathlib import Path


ROOT = Path(__file__).resolve().parents[1]
DRIVER = ROOT / "deep_robotics/lynx_m20"
sys.path.insert(0, str(ROOT))
sys.path.insert(0, str(DRIVER))


def load(name, path):
    spec = importlib.util.spec_from_file_location(name, path)
    module = importlib.util.module_from_spec(spec)
    assert spec.loader
    spec.loader.exec_module(module)
    return module


camera_spec = load("lynx_m20_camera_spec", DRIVER / "camera_spec.py")
m20 = load("lynx_m20_camera_driver", DRIVER / "device.py")


def _install_sensor_msgs_stub():
    """本机没有 ROS：给 CompressedImage 一个最小替身，让发布路径可测。

    只补测试需要的字段（header.frame_id / header.stamp / format / data），不模拟
    DDS —— 发布是否真的到达订阅端，本机验不了，PR 里已标注未真机验证。
    """
    if "sensor_msgs.msg" in sys.modules:
        return

    class CompressedImage:
        def __init__(self):
            self.header = type("Header", (), {})()
            self.header.frame_id = ""
            self.header.stamp = type("Stamp", (), {"sec": 0, "nanosec": 0})()
            self.format = ""
            self.data = b""

    package = type(sys)("sensor_msgs")
    package.__path__ = []
    message_module = type(sys)("sensor_msgs.msg")
    message_module.CompressedImage = CompressedImage
    package.msg = message_module
    sys.modules["sensor_msgs"] = package
    sys.modules["sensor_msgs.msg"] = message_module


_install_sensor_msgs_stub()


def jpeg(width, height, payload=b"\x00" * 16):
    """最小可用 JPEG：SOI + SOF0 + 任意载荷 + EOI，够尺寸解析用。"""
    sof = (b"\xff\xc0\x00\x11\x08"
           + height.to_bytes(2, "big") + width.to_bytes(2, "big")
           + b"\x03" + b"\x01\x11\x00" + b"\x02\x11\x00" + b"\x03\x11\x00")
    return b"\xff\xd8" + sof + payload + b"\xff\xd9"


class SpecTests(unittest.TestCase):
    def test_rtsp_url_maps_lanes_to_vendor_paths(self):
        self.assertEqual("rtsp://10.21.31.103:8554/video1",
                         camera_spec.rtsp_url("10.21.31.103", "camera_front"))
        self.assertEqual("rtsp://10.21.31.103:8554/video2",
                         camera_spec.rtsp_url("10.21.31.103", "camera_rear"))
        self.assertEqual("rtsp://cam:9000/video2",
                         camera_spec.rtsp_url("cam", "camera_rear", 9000))

    def test_unknown_lane_and_bad_host_raise(self):
        with self.assertRaises(ValueError):
            camera_spec.rtsp_url("10.0.0.1", "camera_left")
        with self.assertRaises(ValueError):
            camera_spec.rtsp_url("", "camera_front")
        with self.assertRaises(ValueError):
            camera_spec.rtsp_url("10.0.0.1", "camera_front", 0)

    def test_options_out_of_range_raise_instead_of_clamping(self):
        self.assertEqual({"fps": 15, "max_width": 640, "quality": 5},
                         camera_spec.validate_options())
        for bad in ({"fps": 0}, {"fps": 31}, {"max_width": 100},
                    {"max_width": 4000}, {"quality": 1}, {"quality": 40},
                    {"fps": True}, {"fps": 12.5}):
            with self.assertRaises(ValueError, msg=str(bad)):
                camera_spec.validate_options(**bad)

    def test_ffmpeg_command_decodes_h265_and_emits_mjpeg_to_stdout(self):
        command = camera_spec.ffmpeg_command("rtsp://10.21.31.103:8554/video1",
                                             fps=10, max_width=480, quality=7)
        self.assertIsInstance(command, list)
        self.assertEqual("ffmpeg", command[0])
        self.assertIn("rtsp://10.21.31.103:8554/video1", command)
        # TCP 是必须的：UDP 丢包在实验室 Wi-Fi 上会直接花屏。
        self.assertEqual("tcp", command[command.index("-rtsp_transport") + 1])
        self.assertEqual("mjpeg", command[command.index("-vcodec") + 1])
        self.assertEqual("image2pipe", command[command.index("-f") + 1])
        self.assertEqual("pipe:1", command[-1])
        self.assertIn("fps=10,scale='min(480,iw)':-2", command)
        self.assertEqual("7", command[command.index("-q:v") + 1])

    def test_splitter_returns_complete_frames_and_keeps_partial_tail(self):
        first, second = jpeg(640, 480, b"\x01" * 8), jpeg(640, 480, b"\x02" * 8)
        splitter = camera_spec.MjpegSplitter()

        self.assertEqual([], splitter.feed(b"junk-before-frame"))  # 无帧头不入帧
        self.assertEqual([], splitter.feed(first[:10]))           # 半帧不发布
        self.assertGreater(splitter.pending_bytes, 0)

        frames = splitter.feed(first[10:] + second)
        self.assertEqual([first, second], frames)
        self.assertEqual(0, splitter.pending_bytes)

    def test_splitter_drops_oversized_buffer_instead_of_growing_forever(self):
        splitter = camera_spec.MjpegSplitter(max_buffer=64)
        self.assertEqual([], splitter.feed(b"\xff\xd8" + b"\x00" * 200))
        self.assertEqual(0, splitter.pending_bytes)
        self.assertGreater(splitter.dropped_bytes, 0)

    def test_jpeg_dimensions_reads_sof_and_rejects_non_jpeg(self):
        self.assertEqual((640, 480), camera_spec.jpeg_dimensions(jpeg(640, 480)))
        self.assertEqual((1280, 720), camera_spec.jpeg_dimensions(jpeg(1280, 720)))
        self.assertIsNone(camera_spec.jpeg_dimensions(b"\x00\x00not-a-jpeg"))
        self.assertIsNone(camera_spec.jpeg_dimensions(b"\xff\xd8"))

    def test_declaration_is_a_valid_motus_camera_contract(self):
        from common.camera_info import parse

        raw = camera_spec.declaration(
            "rtsp://10.21.31.103:8554/video1", "camera_front",
            "/host/lynx_m20/camera_front", width=640, height=480)
        self.assertEqual(1, len(raw))
        info = parse(raw[0])
        self.assertEqual("/host/lynx_m20/camera_front", info.topic)
        self.assertEqual("image/jpeg", info.format)
        self.assertEqual((640, 480), (info.width, info.height))
        # 出厂没给内参：声明必须诚实地是 unknown，而不是抄一个别的镜头。
        self.assertEqual("unknown", info.distortion_model)
        self.assertIsNone(info.K)
        self.assertIsNone(info.half_fov_rad)
        self.assertEqual("h265", raw[0]["vendor"]["source_codec"])
        self.assertEqual("rtsp://10.21.31.103:8554/video1", raw[0]["vendor"]["source_rtsp"])

    def test_declaration_without_measured_size_stays_null(self):
        from common.camera_info import parse

        raw = camera_spec.declaration("rtsp://h:8554/video2", "camera_rear",
                                      "/host/lynx_m20/camera_rear")
        info = parse(raw[0])
        self.assertIsNone(info.width)
        self.assertIsNone(info.height)
        self.assertEqual("unknown", info.source)


class FakePublisher:
    def __init__(self):
        self.messages = []

    def publish(self, message):
        self.messages.append(message)


class FakeCore:
    def __init__(self):
        self.publishers = {}
        self.created = []

    def create_publisher(self, msg_type, topic, depth):
        self.created.append((msg_type.__name__, topic, depth))
        publisher = FakePublisher()
        self.publishers[topic] = publisher
        return publisher


class FakeNodes:
    def __init__(self):
        self.namespace = "host"
        self.is_pro = False
        self.core = FakeCore()
        self.rtsp_streams = {
            "camera_front": {"url": "rtsp://10.21.31.103:8554/video1", "format": "video/h265"},
            "camera_rear": {"url": "rtsp://10.21.31.103:8554/video2", "format": "video/h265"},
        }
        self.streams = {
            "imu": {"topic": "/host/lynx_m20/imu", "format": "data/json"},
            "lidar": {"topic": "/host/lynx_m20/lidar", "format": "sensor/pointcloud"},
        }


class FakeStream:
    def __init__(self, chunks):
        self.chunks = list(chunks)
        self.closed = False

    def read(self, size):
        return self.chunks.pop(0) if self.chunks else b""

    def readline(self):
        return self.chunks.pop(0) if self.chunks else b""

    def close(self):
        self.closed = True


class FakeProcess:
    """假的 ffmpeg：stdout 里吐出预置字节，然后 EOF。"""

    def __init__(self, chunks, stderr_lines=None):
        self.stdout = FakeStream(chunks)
        self.stderr = FakeStream(stderr_lines or [b""])
        self.returncode = None
        self.terminated = False

    def poll(self):
        return self.returncode

    def terminate(self):
        self.terminated = True
        self.returncode = -15

    def wait(self, timeout=None):
        return self.returncode or 0

    def kill(self):
        self.returncode = -9


def wait_for(predicate, timeout=3.0):
    deadline = time.time() + timeout
    while time.time() < deadline:
        if predicate():
            return True
        time.sleep(0.01)
    return False


class PluginTests(unittest.TestCase):
    def make_plugin(self, nodes=None, **options):
        nodes = nodes or FakeNodes()
        plugin = m20.M20CameraPlugin(nodes, options)
        plugin._which_ffmpeg = lambda: "/usr/bin/ffmpeg"
        return plugin, nodes

    def test_tools_declare_image_jpeg_output_per_lane(self):
        plugin, _ = self.make_plugin()
        definitions = {definition["name"]: definition for definition in plugin.get_tools()}
        self.assertEqual({"camera_front", "camera_rear"}, set(definitions))
        for lane, definition in definitions.items():
            self.assertEqual("sensor", definition["type"])
            self.assertEqual(
                [{"topic": f"/host/lynx_m20/{lane}", "format": "image/jpeg"}],
                definition["topic_out"],
            )

    def test_start_publishes_complete_frames_and_reports_measured_size(self):
        plugin, nodes = self.make_plugin()
        frame = jpeg(640, 480, b"\x11" * 32)
        # 先把半帧喂进去，再喂剩下的：只有拼成完整 JPEG 之后才允许发布。
        plugin._popen = lambda *a, **kw: FakeProcess([frame[:12], frame[12:]])
        try:
            self.assertEqual({"state": "running"}, plugin.start())
            publisher = nodes.core.publishers["/host/lynx_m20/camera_front"]
            self.assertTrue(wait_for(lambda: len(publisher.messages) == 1))
            self.assertEqual("jpeg", publisher.messages[0].format)
            self.assertEqual(frame, publisher.messages[0].data)
            self.assertEqual("camera_front", publisher.messages[0].header.frame_id)

            info = plugin.dispatch("info", {"_tool_name": "camera_front"})
            self.assertEqual(1, info["frames"])
            self.assertEqual((640, 480), (info["width"], info["height"]))
            self.assertEqual(len(frame), info["last_frame_bytes"])
            self.assertEqual("h265", info["source_codec"])
            self.assertEqual("image/jpeg", info["output_format"])
            self.assertIsNotNone(info["last_frame_age_s"])
        finally:
            stopped = plugin.stop()
        self.assertEqual({"state": "idle"}, stopped)
        self.assertEqual(0, plugin.dispatch("info", {"_tool_name": "camera_front"})["frames"])

    def test_missing_ffmpeg_is_surfaced_not_swallowed(self):
        nodes = FakeNodes()
        plugin = m20.M20CameraPlugin(nodes, {})
        plugin._which_ffmpeg = lambda: None
        self.assertEqual({"state": "running"}, plugin.start())
        info = plugin.dispatch("info", {"_tool_name": "camera_rear"})
        self.assertEqual("idle", info["state"])
        self.assertIn("ffmpeg not found", info["last_error"])
        self.assertIsNone(info["width"])

    def test_ffmpeg_stderr_becomes_last_error(self):
        plugin, _ = self.make_plugin()
        plugin._popen = lambda *a, **kw: FakeProcess(
            [jpeg(640, 480)], [b"rtsp://...: Server returned 404 Not Found\n", b""])
        try:
            plugin.start()
            self.assertTrue(wait_for(
                lambda: plugin.dispatch("info", {"_tool_name": "camera_front"})["restarts"] >= 1))
            info = plugin.dispatch("info", {"_tool_name": "camera_front"})
            self.assertIn("404", info["last_error"])
        finally:
            plugin.stop()

    def test_unknown_card_name_is_rejected(self):
        plugin, _ = self.make_plugin()
        with self.assertRaises(ValueError):
            plugin.dispatch("info", {"_tool_name": "camera_left"})

    def test_start_and_stop_are_lane_specific(self):
        """画布上两路是两张卡：启动一路不能顺带拉起另一路。"""
        plugin, _ = self.make_plugin()
        plugin._popen = lambda *a, **kw: FakeProcess([jpeg(640, 480)])
        try:
            plugin.dispatch("start", {"_tool_name": "camera_front"})
            self.assertIsNotNone(plugin._states["camera_front"]["thread"])
            self.assertIsNone(plugin._states["camera_rear"]["thread"])
            self.assertEqual("running", plugin.dispatch("info", {"_tool_name": "camera_front"})["state"])
            self.assertEqual("idle", plugin.dispatch("info", {"_tool_name": "camera_rear"})["state"])
        finally:
            plugin.stop()

    def test_stopping_one_lane_leaves_the_other_running(self):
        plugin, _ = self.make_plugin()
        plugin._popen = lambda *a, **kw: FakeProcess([jpeg(640, 480)])
        try:
            plugin.start()
            rear_thread = plugin._states["camera_rear"]["thread"]
            self.assertIsNotNone(rear_thread)
            self.assertEqual({"state": "idle"}, plugin.dispatch("stop", {"_tool_name": "camera_front"}))
            self.assertIsNone(plugin._states["camera_front"]["thread"])
            # 停前视不能把后视的 ffmpeg 一起杀掉。
            self.assertIs(rear_thread, plugin._states["camera_rear"]["thread"])
            self.assertTrue(rear_thread.is_alive(), "后视应仍在取流")
        finally:
            plugin.stop()

    def test_spawn_failure_can_be_retried(self):
        """一次 spawn 失败留下的死线程不能让这一路永久失效。"""
        plugin, _ = self.make_plugin()
        attempts = []

        def popen(*args, **kwargs):
            attempts.append(1)
            if len(attempts) == 1:
                raise OSError("spawn failed")
            return FakeProcess([jpeg(640, 480)])

        plugin._popen = popen
        try:
            plugin.start_lanes(["camera_front"])
            self.assertTrue(wait_for(
                lambda: plugin.dispatch("info", {"_tool_name": "camera_front"})["last_error"] is not None))
            plugin.start_lanes(["camera_front"])
            self.assertTrue(wait_for(
                lambda: plugin.dispatch("info", {"_tool_name": "camera_front"})["frames"] >= 1),
                "重试后应恢复出帧")
        finally:
            plugin.stop()

    def test_oversized_options_reject_at_construction(self):
        with self.assertRaises(ValueError):
            m20.M20CameraPlugin(FakeNodes(), {"fps": 60})

    def test_topic_override_through_config(self):
        plugin, _ = self.make_plugin(rtsp={"camera_rear": "rtsp://other:8554/video9"})
        self.assertEqual("rtsp://other:8554/video9", plugin.sources["camera_rear"]["url"])
        with self.assertRaises(ValueError):
            self.make_plugin(rtsp={"camera_left": "rtsp://other/video9"})


class BundleAssemblyTests(unittest.TestCase):
    def build(self, enabled=True):
        config = {
            "plugins": {"camera": {
                "enabled": enabled, "fps": 15, "max_width": 640, "quality": 5}},
            "topics": {},
        }
        original = m20.M20Nodes
        fake = FakeNodes()
        m20.M20Nodes = lambda *_args, **_kwargs: fake
        try:
            return m20.build_plugins(config, "host", None), fake
        finally:
            m20.M20Nodes = original

    def test_camera_plugin_is_registered_and_owns_both_lanes(self):
        plugins, _ = self.build()
        self.assertTrue(any(isinstance(plugin, m20.M20CameraPlugin) for plugin in plugins))
        names = []
        for plugin in plugins:
            if hasattr(plugin, "get_tools"):
                names.extend(definition["name"] for definition in plugin.get_tools())
        self.assertEqual(1, names.count("camera_front"))
        self.assertEqual(1, names.count("camera_rear"))
        # 相机迁出 state 插件后，工具名在全 bundle 内不能重复。
        self.assertEqual(len(names), len(set(names)))

    def test_disabled_config_keeps_the_card_out_of_the_bundle(self):
        plugins, _ = self.build(enabled=False)
        self.assertFalse(any(isinstance(plugin, m20.M20CameraPlugin) for plugin in plugins))
        names = []
        for plugin in plugins:
            if hasattr(plugin, "get_tools"):
                names.extend(definition["name"] for definition in plugin.get_tools())
        self.assertNotIn("camera_front", names)

    def test_driver_manifest_matches_plugin_tool_names(self):
        import yaml

        manifest = yaml.safe_load(
            (DRIVER / "driver.yaml").read_text(encoding="utf-8"))
        declared = {card["name"] for card in manifest["cards"]}
        plugin = m20.M20CameraPlugin(FakeNodes(), {})
        for definition in plugin.get_tools():
            self.assertIn(definition["name"], declared)
            self.assertEqual("sensor", definition["type"])


if __name__ == "__main__":
    unittest.main()
