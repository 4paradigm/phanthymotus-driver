"""Contracts for the shared Lynx M20 deployment runtime (no robot required)."""
from __future__ import annotations

import importlib.util
import os
import queue
import shutil
import subprocess
import sys
import tempfile
import unittest
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import Mock, patch

import yaml

ROOT = Path(__file__).resolve().parents[1]
DRIVER = ROOT / "deep_robotics/lynx_m20"
sys.path.insert(0, str(ROOT))
sys.path.insert(0, str(DRIVER))


def load(name, path):
    spec = importlib.util.spec_from_file_location(name, path)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


device = load("lynx_m20_foundation_device", DRIVER / "device.py")
with patch.dict(sys.modules, {"device": device}):
    entry = load("lynx_m20_foundation_entry", DRIVER / "main.py")
bridge = load("lynx_m20_foundation_bridge", DRIVER / "domain_bridge.py")

class DeploymentTests(unittest.TestCase):
    def test_camera_caps_fast_input_without_duplicating_slow_frames(self):
        from deep_robotics.lynx_m20.camera import _ffmpeg_command

        exe = shutil.which("ffmpeg")
        if not exe and importlib.util.find_spec("imageio_ffmpeg"):
            import imageio_ffmpeg
            exe = imageio_ffmpeg.get_ffmpeg_exe()
        if not exe:
            self.skipTest("FFmpeg required for the JPEG rate check")

        command = _ffmpeg_command("rtsp://camera")
        output = command[command.index("-i") + 2:]
        for rate in (15, 30, 60):
            with self.subTest(fps=rate):
                source = f"testsrc2=size=320x240:rate={rate}:duration=3"
                data = subprocess.check_output([
                    exe, "-v", "error", "-filter_threads", "1", "-f", "lavfi", "-i", source, *output,
                ], timeout=15)
                self.assertEqual(3 * min(rate, 30), data.count(b"\xff\xd9"))

    def test_fragment_matches_company_runtime_and_image(self):
        svc, = yaml.safe_load((DRIVER / "deploy/service.yml").read_text()).values()
        env = dict(item.partition("=")[::2] for item in svc["environment"])
        self.assertEqual("embodied-deep-robotics-lynx-m20", svc["container_name"])
        self.assertEqual("host", svc["network_mode"])
        self.assertEqual("42", env["ROS_DOMAIN_ID"])
        self.assertEqual("lynx_m20", env["ROS_NAMESPACE"])
        self.assertIn("M20_MODEL_VARIANT", svc["environment"])
        self.assertEqual("standard", yaml.safe_load((DRIVER / "config.yaml").read_text(encoding="utf-8"))["model_variant"])
        self.assertIn("/opt/phanthy-motus/dds-local.xml:/opt/phanthy-motus/dds-local.xml:ro", svc["volumes"])
        self.assertEqual(env["FASTRTPS_DEFAULT_PROFILES_FILE"], env["M20_CORE_FASTDDS_PROFILE"])
        self.assertEqual("always", svc["restart"])
        self.assertEqual("local", svc["logging"]["driver"])
        dockerfile = (DRIVER / "Dockerfile").read_text()
        self.assertIn("domain_bridge.py", dockerfile)
        self.assertIn("fastdds-robot.xml.in", dockerfile)
        self.assertIn("battery_plugin.py", dockerfile)
        self.assertIn("odom.py", dockerfile)
        self.assertIn("camera.py", dockerfile)
        self.assertIn("camera_specs.py", dockerfile)
        self.assertRegex(dockerfile, r"ffmpeg -hide_banner -decoders \| grep .*hevc")
        self.assertIn("COPY deploy/ /deploy/", dockerfile)
        # Logging must remain safe even when started outside Compose.
        image_env = " ".join(line[4:] for line in dockerfile.splitlines() if line.startswith("ENV "))
        self.assertIn("RCUTILS_COLORIZED_OUTPUT=0", image_env.split())
        self.assertEqual("0", env["RCUTILS_COLORIZED_OUTPUT"])

    def test_model_selection_keeps_standard_and_pro_compatibility(self):
        with patch.dict(os.environ, {}, clear=True):
            self.assertEqual("standard", device.resolve_model_variant({}))
            self.assertEqual("pro", device.resolve_model_variant({"model_variant": "pro"}))
        with patch.dict(os.environ, {"M20_MODEL_VARIANT": " PRO "}, clear=True):
            self.assertEqual("pro", device.resolve_model_variant({"model_variant": "standard"}))
        for invalid in ("", "s10", "unknown"):
            with patch.dict(os.environ, {"M20_MODEL_VARIANT": invalid}, clear=True):
                with self.assertRaises(ValueError):
                    device.resolve_model_variant({"model_variant": "pro"})

    def test_body_profile_uses_kernel_route_without_lan_fallback(self):
        sock = Mock()
        sock.__enter__ = Mock(return_value=sock)
        sock.__exit__ = Mock(return_value=False)
        config = {"basic_server": {"host": "10.21.31.103", "tcp_port": 30001}}
        with tempfile.TemporaryDirectory() as td, patch.dict(os.environ, {}, clear=True), patch.object(entry.socket, "socket", return_value=sock):
            path = Path(td) / "body.xml"
            sock.getsockname.return_value = ("10.21.31.104", 12345)
            entry.configure_body_dds(path, config)
            from xml.etree import ElementTree as ET
            whitelist = ET.parse(path).findall(".//{*}interfaceWhiteList/{*}address")
            self.assertEqual(["127.0.0.1", "10.21.31.104"], [a.text for a in whitelist])
            self.assertEqual(str(path), os.environ["FASTRTPS_DEFAULT_PROFILES_FILE"])
            sock.getsockname.return_value = ("192.168.137.104", 12345)
            with self.assertRaises(RuntimeError):
                entry.configure_body_dds(path, config)

    def test_entry_keeps_parent_off_core_domain(self):
        shipped = yaml.safe_load((DRIVER / "config.yaml").read_text(encoding="utf-8"))
        self.assertIsNone(shipped["ros"]["core_domain_id"])
        with patch.dict(os.environ, {}, clear=True), patch.object(entry, "load_config", return_value=shipped), \
                patch.object(entry, "configure_body_dds") as body, patch.object(entry, "run_driver") as runtime:
            entry.main()
            body.assert_called_once()
            runtime.assert_called_once()
        # A Core context in the parent would carry the robot-facing profile.
        for ros in ({"robot_domain_id": 0, "core_domain_id": 42}, {"robot_domain_id": 42, "core_domain_id": None}):
            with self.subTest(ros=ros), patch.dict(os.environ, {}, clear=True), \
                    patch.object(entry, "load_config", return_value={"ros": ros}), patch.object(entry, "run_driver") as runtime:
                with self.assertRaises(ValueError):
                    entry.main()
                runtime.assert_not_called()

    def test_bridge_requires_the_fleet_profile(self):
        with self.assertRaises(RuntimeError):
            bridge.CoreBridge("/nonexistent/dds-local.xml")

    def test_core_queue_does_not_replace_accepted_ordered_events(self):
        pending = queue.Queue(maxsize=2)
        self.assertTrue(bridge.enqueue_sample(pending, b"a", latest_only=False))
        self.assertTrue(bridge.enqueue_sample(pending, b"b", latest_only=False))
        self.assertFalse(bridge.enqueue_sample(pending, b"c", latest_only=False))
        self.assertEqual([b"a", b"b"], [pending.get_nowait(), pending.get_nowait()])

    def test_continuous_queue_keeps_newest_sample(self):
        pending = queue.Queue(maxsize=1)
        self.assertTrue(bridge.enqueue_sample(pending, b"old", latest_only=True))
        self.assertTrue(bridge.enqueue_sample(pending, b"new", latest_only=True))
        self.assertEqual(b"new", pending.get_nowait())


class RuntimeIntegrationTests(unittest.TestCase):
    def test_factory_retains_manifest_and_pro_capabilities(self):
        from common.odom import parse_interface
        from common.vendor_runtime import DriverBundle

        config = yaml.safe_load((DRIVER / "config.yaml").read_text(encoding="utf-8"))
        manifest = yaml.safe_load((DRIVER / "driver.yaml").read_text(encoding="utf-8"))
        expected = {card["name"] for card in manifest["cards"]}
        imports = {
            "drdds.msg": SimpleNamespace(**{name: type(name, (), {}) for name in
                ("Gait", "JointsData", "MotionInfo", "MotionState", "NavCmd", "NavSat", "StdMsgInt32", "StdStatus")}),
            "nav_msgs.msg": SimpleNamespace(Odometry=type("Odometry", (), {})),
            "sensor_msgs.msg": SimpleNamespace(Imu=type("Imu", (), {}), PointCloud2=type("PointCloud2", (), {}),
                                               CompressedImage=type("CompressedImage", (), {})),
            "std_msgs.msg": SimpleNamespace(String=type("String", (), {}), UInt8MultiArray=type("UInt8MultiArray", (), {})),
            "rclpy.qos": Mock(),
        }
        cameras = ("camera_front", "camera_rear")
        for variant, disabled in (("standard", None), ("pro", None),
                                  ("standard", "camera_front"), ("pro", "camera_rear")):
            with self.subTest(variant=variant, disabled=disabled):
                robot, core, native = Mock(), Mock(), Mock(host="10.21.31.103")
                native.report.return_value = {"state": "waiting"}
                core.errors.return_value = {}
                modules = dict(imports, **{"rclpy.node": SimpleNamespace(Node=Mock(return_value=robot)),
                                          "domain_bridge": SimpleNamespace(CoreBridge=Mock(return_value=core))})
                ros2 = SimpleNamespace(ctx_robot=object(), ctx_core=None, executor_robot=Mock(), executor_core=None)
                with patch.dict(sys.modules, modules), patch.dict(os.environ, {"M20_CORE_FASTDDS_PROFILE": "/test/dds.xml", "M20_MODEL_VARIANT": variant}, clear=True), patch.object(device, "BasicServerClient", return_value=native):
                    settings = {**config, disabled: {"enabled": False}} if disabled else config
                    plugins = device.build_plugins(settings, "lynx_m20", ros2)
                    nodes = plugins[0].nodes
                    try:
                        bundle = DriverBundle(plugins)
                        cards = bundle.get_all_tools()
                        extra = {"odometry", "navigation"} if variant == "pro" else set()
                        self.assertCountEqual((expected | extra) - {disabled}, [card["name"] for card in cards])
                        capabilities = bundle.dispatch("capabilities", {})
                        self.assertIn("odom", capabilities["standard"])
                        self.assertCountEqual(extra | {"localization"} if variant == "pro" else set(),
                                              capabilities["pro_only_enabled"])
                        core.start.assert_called_once()
                        self.assertEqual("start", core.method_calls[-1][0])
                        base = "/lynx_m20/lynx_m20"
                        topics = [call.args[1] for call in core.create_publisher.call_args_list]
                        for name in ("lidar", "lidar_rear", "state", *cameras):
                            self.assertEqual(0 if name == disabled else 1, topics.count(f"{base}/{name}"), name)
                        for name in device.NATIVE_REPORTS:
                            self.assertNotIn(f"{base}/{name}", topics)
                            self.assertNotIn(name, nodes.streams)
                        self.assertEqual(1, topics.count("/lynx_m20/state/battery"))
                        self.assertEqual(f"{base}/motion_info", nodes.streams["motion_info"]["topic"])
                        port = {"topic": f"{base}/state/odom", "format": "state/odom"}
                        subscriptions = [call.args[1] for call in robot.create_subscription.call_args_list]
                        self.assertEqual(1, subscriptions.count("/MOTION_INFO"))
                        self.assertEqual(1, topics.count(port["topic"]))
                        core.create_publisher.assert_any_call(imports["std_msgs.msg"].String, port["topic"], 10)
                        query = bundle.dispatch("odom", {"action": "info"})
                        interface = parse_interface(query["odom_interface"])
                        self.assertEqual(10, interface.rate_hz)
                        self.assertEqual(("vx", "vy", "wz"), interface.provides)
                        self.assertEqual({"stamp_source": "received"}, interface.timing)
                        self.assertEqual([port], query["topic_out"])
                        self.assertEqual(port, {k: query[k] for k in port})
                        self.assertEqual("/MOTION_INFO", query["robot_topic"])
                        self.assertEqual("/MOTION_INFO", query["stream_status"]["odom"]["robot_topic"])
                        if variant == "pro":
                            self.assertEqual(1, subscriptions.count("/ODOM"))
                            core.create_publisher.assert_any_call(imports["nav_msgs.msg"].Odometry, f"{base}/odometry", 10)
                        else:
                            self.assertNotIn("/ODOM", subscriptions)
                            self.assertNotIn(f"{base}/odometry", topics)
                        with patch.object(nodes, "stop_velocity") as safe_stop, patch.object(device.M20CameraPlugin, "_run"):
                            for card in cards:
                                name = card["name"]
                                with self.subTest(card=name):
                                    start = "running" if card.get("topic_out") else "ready"
                                    if name in cameras:
                                        self.assertEqual(bundle.dispatch(name, {}), bundle.dispatch(name, {"action": "read"}))
                                        start = "loading"  # No first frame from the mocked camera worker.
                                    if name in device.NATIVE_REPORTS:
                                        self.assertNotIn("topic_out", card)
                                        self.assertEqual({"state": "waiting"}, bundle.dispatch(name, {}))
                                    if name == "odom":
                                        self.assertEqual([port], card["topic_out"])
                                    if name == "odometry":
                                        self.assertNotIn("odom_interface", bundle.dispatch(name, {"action": "info"}))
                                        self.assertEqual([{"topic": f"{base}/odometry", "format": "data/odometry"}],
                                                         card["topic_out"])
                                    for action, state in (("info", "ready"), ("start", start), ("stop", "idle")):
                                        reply = bundle.dispatch(name, {"action": action})
                                        self.assertEqual(state, reply["state"])
                                        if name in device.NATIVE_REPORTS:
                                            self.assertNotIn("topic_out", reply)
                                        if (name in ("odometry", "odom") or name in cameras) and action != "stop":
                                            self.assertEqual(card["topic_out"], reply["topic_out"])
                            safe_stop.assert_called_once_with(reason="command")
                        native.request.assert_not_called()
                        native.close.assert_not_called()
                        core.destroy_node.assert_not_called()
                        robot.destroy_node.assert_not_called()
                        nodes.charge_pub.publish.assert_not_called()
                    finally:
                        nodes.close(stop_motion=False)
                native.send_velocity.assert_not_called()
                core.destroy_node.assert_called_once()

    def test_startup_failure_cleans_up_without_sending_stop_command(self):
        nodes = Mock(is_pro=True, streams={"motion_info": {"robot_topic": "/MOTION_INFO"}})
        nodes.core.start.side_effect = RuntimeError("worker unavailable")
        with patch.dict(os.environ, {"M20_MODEL_VARIANT": "pro"}, clear=True), patch.object(device, "M20Nodes", return_value=nodes), patch.dict(
                sys.modules, {"std_msgs.msg": SimpleNamespace(String=type("String", (), {})),
                              "sensor_msgs.msg": SimpleNamespace(CompressedImage=type("CompressedImage", (), {}))}):
            with self.assertRaisesRegex(RuntimeError, "worker unavailable"):
                device.build_plugins({}, "lynx_m20", Mock())
        nodes.close.assert_called_once_with(stop_motion=False)

    def test_bridge_worker_failure_triggers_existing_shutdown_path(self):
        instance = object.__new__(bridge.CoreBridge)
        instance._stop = Mock()
        instance._stop.wait.return_value = False
        instance._stop.is_set.return_value = False
        instance._worker = Mock()
        instance._worker.is_alive.return_value = False
        with patch.object(bridge.os, "kill") as kill:
            instance._monitor_worker()
            kill.assert_called_once_with(os.getpid(), bridge.signal.SIGTERM)


if __name__ == "__main__":
    unittest.main()
