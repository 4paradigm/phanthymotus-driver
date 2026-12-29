"""Contracts for the shared Lynx M20 deployment runtime (no robot required)."""
from __future__ import annotations

import importlib.util
import json
import os
import queue
import sys
import tempfile
import unittest
from contextlib import nullcontext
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
entry = load("lynx_m20_foundation_entry", DRIVER / "main.py")
bridge = load("lynx_m20_foundation_bridge", DRIVER / "domain_bridge.py")

class DeploymentTests(unittest.TestCase):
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
        from common.vendor_runtime import DriverBundle

        config = yaml.safe_load((DRIVER / "config.yaml").read_text(encoding="utf-8"))
        manifest = yaml.safe_load((DRIVER / "driver.yaml").read_text(encoding="utf-8"))
        expected = {card["name"] for card in manifest["cards"]}
        removed = {"motion_info", "errors", "capabilities", "ros_graph", "device"}
        self.assertTrue(expected.isdisjoint(removed))
        self.assertIn("hibernation", expected)
        imports = {
            "drdds.msg": SimpleNamespace(**{name: type(name, (), {}) for name in
                ("Gait", "JointsData", "MotionInfo", "MotionState", "NavCmd", "NavSat", "StdMsgInt32", "StdStatus")}),
            "nav_msgs.msg": SimpleNamespace(Odometry=type("Odometry", (), {})),
            "sensor_msgs.msg": Mock(),
            "std_msgs.msg": SimpleNamespace(String=SimpleNamespace, UInt8MultiArray=type("UInt8MultiArray", (), {})),
            "rclpy.callback_groups": Mock(),
            "rclpy.qos": Mock(),
        }
        for variant in ("standard", "pro"):
            with self.subTest(variant=variant):
                robot, core, native = Mock(), Mock(), Mock(host="10.21.31.103")
                core.errors.return_value = {}
                modules = dict(imports, **{"rclpy.node": SimpleNamespace(Node=Mock(return_value=robot)),
                                          "deep_robotics.lynx_m20.domain_bridge": SimpleNamespace(CoreBridge=Mock(return_value=core))})
                ros2 = SimpleNamespace(ctx_robot=object(), ctx_core=None, executor_robot=Mock(), executor_core=None)
                with patch.dict(sys.modules, modules), patch.dict(os.environ, {"M20_CORE_FASTDDS_PROFILE": "/test/dds.xml", "M20_MODEL_VARIANT": variant}, clear=True), patch.object(device, "BasicServerClient", return_value=native):
                    plugins = device.build_plugins(config, "lynx_m20", ros2)
                    nodes = plugins[0].nodes
                    try:
                        bundle = DriverBundle(plugins)
                        cards = bundle.get_all_tools()
                        extra = {"odometry", "navigation", "gas_sensor"} if variant == "pro" else set()
                        self.assertCountEqual(expected | extra, [card["name"] for card in cards])
                        # Even when constructed after odom, state must not claim its tool.
                        late_state = device.M20StatePlugin(nodes)
                        self.assertNotIn("odom", {card["name"] for card in late_state.get_tools()})
                        for plugin in plugins:
                            if isinstance(plugin, (device.M20HibernatePlugin, device.M20MotionPlugin,
                                                   device.M20ProNavigationPlugin)):
                                self.assertIs(nodes, plugin.nodes)
                        nodes.sleep_interlock = True
                        self.assertEqual("sleep_not_cleared", bundle.dispatch("motion", {"action": "axis"})["reason"])
                        if variant == "pro":
                            goal = {"action": "goal", "x": 1, "y": 2, "yaw": 0}
                            self.assertEqual("sleep_not_cleared", bundle.dispatch("navigation", goal)["reason"])
                        nodes.sleep_interlock = False
                        core.start.assert_called_once()
                        self.assertEqual("start", core.method_calls[-1][0])
                        base = "/lynx_m20/lynx_m20"
                        if variant == "pro":
                            core.create_publisher.assert_any_call(SimpleNamespace, f"{base}/odometry", 10)
                            pose = {"pose": {"pose": {"position": {"x": 2.5}}}}
                            next(c.args[2] for c in robot.create_subscription.call_args_list if c.args[1] == "/ODOM")(pose)
                            self.assertEqual(pose, json.loads(core.create_publisher.return_value.publish.call_args.args[0].data))
                        topics = [call.args[1] for call in core.create_publisher.call_args_list]
                        for name in ("lidar", "lidar_rear", "state", "imu"):
                            self.assertEqual(1, topics.count(f"{base}/{name}"), name)
                        self.assertEqual(1, topics.count("/lynx_m20/state/battery"))
                        self.assertTrue(set(topics).isdisjoint(f"{base}/{name}" for name in removed))
                        self.assertIn("/MOTION_INFO", [call.args[1] for call in robot.create_subscription.call_args_list])
                        self.assertEqual(1, topics.count(f"{base}/state/joints"))
                        self.assertNotIn(f"{base}/joints", topics)
                        with patch.object(nodes, "stop_velocity") as safe_stop, patch("threading.Thread"):
                            for card in cards:
                                name = card["name"]
                                with self.subTest(card=name):
                                    if name == "gas_sensor":
                                        with patch("deep_robotics.lynx_m20.gas_sensor.socket.socket") as sock:
                                            start = bundle.dispatch(name, {"action": "start"})
                                            self.assertEqual("ready", start["state"])
                                            self.assertIn("M20_GAS_RELAY_EXCLUSIVE", start["error"])
                                            info = bundle.dispatch(name, {"action": "info"})
                                            self.assertEqual("ready", info["state"])
                                            self.assertIn("M20_GAS_RELAY_EXCLUSIVE", info["error"])
                                            self.assertFalse(info["fresh"])
                                            self.assertEqual("idle", bundle.dispatch(name, {"action":"stop"})["state"])
                                            sock.assert_not_called()
                                        continue
                                    if name == "model":
                                        self.assertIn("urdf", bundle.dispatch(name, {}))
                                        continue
                                    if name == "joints":
                                        self.assertEqual([{"topic": f"{base}/state/joints", "format": "sensor/skeleton"}],
                                                         card["topic_out"])
                                    if name == "imu":
                                        self.assertEqual([{"topic": f"{base}/imu", "format": "data/json"}], card["topic_out"])
                                    start = "running" if card.get("topic_out") else "ready"
                                    for action, state in (("info", "ready"), ("start", start), ("stop", "idle")):
                                        reply = bundle.dispatch(name, {"action": action})
                                        self.assertEqual(state, reply["state"])
                                        if name in ("camera_front", "camera_rear") and action == "info":
                                            spec, = reply["camera_info"]
                                            self.assertEqual((480, 360, None, "unknown"), (spec["width"], spec["height"], spec["half_fov_rad"], spec["source"]))
                                            self.assertEqual([{"topic": spec["topic"], "format": "image/jpeg"}], card["topic_out"])
                                        if name == "odom" and action == "info":
                                            self.assertEqual([{"topic": f"{base}/state/odom", "format": "state/odom"}], reply["topic_out"])
                                        if name in ("joints", "imu", "odometry", "camera_front", "camera_rear", *device.NATIVE_REPORTS):
                                            self.assertEqual(card["topic_out"], reply["topic_out"])
                            safe_stop.assert_called_once_with(reason="command")
                        self.assertTrue(native.request.call_count)
                        self.assertTrue(all(call.args[:2] == (1101, 7)
                                            for call in native.request.call_args_list))
                        native.close.assert_not_called()
                        core.destroy_node.assert_not_called()
                        robot.destroy_node.assert_not_called()
                        nodes.charge_pub.publish.assert_not_called()
                    finally:
                        nodes.close(stop_motion=False)
                native.send_velocity.assert_not_called()
                core.destroy_node.assert_called_once()

    def test_startup_failure_cleans_up_without_sending_stop_command(self):
        nodes = Mock(is_pro=True, streams={}, internal_streams={"motion_info": {"robot_topic": "/MOTION_INFO"}})
        nodes.core.start.side_effect = RuntimeError("worker unavailable")
        with patch.dict(os.environ, {"M20_MODEL_VARIANT": "pro"}, clear=True), patch.object(device, "M20Nodes", return_value=nodes), patch.dict(
                sys.modules, {"std_msgs.msg": Mock(), "sensor_msgs.msg": Mock()}):
            with self.assertRaisesRegex(RuntimeError, "worker unavailable"):
                device.build_plugins({}, "lynx_m20", Mock())
        nodes.close.assert_called_once_with(stop_motion=False)

    def test_optional_gas_failures_are_isolated_from_pro_registration(self):
        from common.vendor_runtime import DriverBundle

        module = "deep_robotics.lynx_m20.gas_sensor"
        failures = {
            "missing module": (patch.dict(sys.modules, {module: None}), None),
            "constructor": (patch(module + ".GasSensorPlugin", side_effect=KeyError("cfg")), None),
            "no publisher": (nullcontext(), None),
            "duplicate lane": (nullcontext(), RuntimeError("duplicate lane")),
        }
        for name, (failure, publisher_error) in failures.items():
            nodes = Mock(is_pro=True, streams={}, internal_streams={"motion_info": {"robot_topic": "/MOTION_INFO"}},
                         status_topics={key: f"/test/lynx_m20/{key}" for key in ("state", *device.NATIVE_REPORTS)})
            gas_publisher = Mock(return_value=None, side_effect=publisher_error)
            nodes.core.create_publisher.side_effect = lambda cls, topic, depth: gas_publisher() if topic.endswith("/gas_sensor") else Mock()
            with (
                self.subTest(failure=name),
                patch.dict(sys.modules, {"std_msgs.msg": Mock(), "sensor_msgs.msg": Mock()}),
                patch.dict(os.environ, {"M20_MODEL_VARIANT": "pro", "M20_GAS_RELAY_EXCLUSIVE": "true"}, clear=True),
                patch.object(device, "M20Nodes", return_value=nodes),
                failure,
                patch("socket.socket") as sock,
                self.assertLogs(level="WARNING") as logs,
            ):
                plugins = device.build_plugins({"battery": {"enabled": False}}, "test", Mock())
                bundle = DriverBundle(plugins)
                names = {tool["name"] for tool in bundle.get_all_tools()}
                self.assertNotIn("gas_sensor", names)
                self.assertTrue({"state", "motion", "navigation", "odom", "camera_front", "camera_rear"} <= names)
                self.assertIsNone(bundle.dispatch("gas_sensor", {"action": "start"}))
                nodes.core.start.assert_called_once()
                nodes.close.assert_not_called()
                sock.assert_not_called()
            self.assertTrue(any("gas_sensor" in line for line in logs.output))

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
