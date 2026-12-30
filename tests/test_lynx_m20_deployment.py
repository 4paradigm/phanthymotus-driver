"""Contracts for the shared Lynx M20 deployment runtime (no robot required)."""
from __future__ import annotations

import importlib.util
import os
import queue
import sys
import tempfile
import threading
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
        self.assertIn("COPY *.py config.yaml driver.yaml fastdds-robot.xml.in /work/deep_robotics/lynx_m20/",
                      dockerfile.splitlines())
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
    def test_pro_uses_one_bms_subscription_even_without_battery_card(self):
        from common.vendor_runtime import DriverBundle

        modules = {k: Mock() for k in ("drdds.msg", "std_msgs.msg", "rclpy.clock", "rclpy.qos")}
        for expose in (True, False):
            nodes = SimpleNamespace(is_pro=True, streams={}, rtsp_streams={}, state_output=[],
                                    native=device.BasicServerClient({}), chassis_command_lock=threading.Lock(),
                                    motion_event_topic="/events", core=Mock(), robot=Mock())
            config = {"battery": {"enabled": expose}, "auto_charge": {"enabled": True, "current_sign": 1}}
            with self.subTest(expose=expose), patch.dict(sys.modules, modules), \
                    patch.object(device, "M20Nodes", return_value=nodes), patch("threading.Thread"):
                bundle = DriverBundle(device.build_plugins(config, "test", Mock()))
                from deep_robotics.lynx_m20.auto_charge import AutoCharge
                auto_charge = next(p for p in bundle.plugins if isinstance(p, AutoCharge))
                legacy = next(p for p in bundle.plugins if isinstance(p, device.M20ChargePlugin))
                self.assertIs(auto_charge.controller, nodes.charging)
                self.assertIs(legacy.controller, nodes.charging)
                self.assertNotIn(nodes.charging, bundle.plugins)
                self.assertIn("auto_charge", {t["name"] for t in bundle.get_all_tools()})
                self.assertEqual(expose, "battery" in {t["name"] for t in bundle.get_all_tools()})
                with patch.object(nodes.robot, "create_subscription", side_effect=RuntimeError("no BMS")):
                    with self.assertRaisesRegex(RuntimeError, "no BMS"):
                        nodes.battery.start()
                    auto_charge.start()
                    self.assertFalse(nodes.charging.ready)
                nodes.battery.start()
                auto_charge.start()
                nodes.robot.create_subscription.assert_called_once()
                receive = nodes.robot.create_subscription.call_args.args[2]
                slot = SimpleNamespace(current=125, battery_level=52, voltage=7500, remaining_capacity=200,
                                       nominal_capacity=450, cycles=10)
                for data, amps in (([slot], [1.25]), ([slot, slot], [1.25, 1.25]),
                                   ([slot, None], []), ([slot] * 3, [])):
                    receive(SimpleNamespace(data=data))
                    with patch.object(nodes.battery, "dispatch", side_effect=AssertionError):
                        self.assertEqual(amps, nodes.charging.status()["currents_a"])
                auto_charge.stop()
                nodes.battery.stop()
                nodes.robot.destroy_subscription.assert_called_once()

    def test_factory_retains_manifest_and_pro_capabilities(self):
        from common.vendor_runtime import DriverBundle

        config = yaml.safe_load((DRIVER / "config.yaml").read_text(encoding="utf-8"))
        self.assertEqual({"enabled": False, "current_sign": 0}, config["auto_charge"])
        manifest = yaml.safe_load((DRIVER / "driver.yaml").read_text(encoding="utf-8"))
        expected = {card["name"] for card in manifest["cards"]}
        removed = {"motion_info", "errors", "capabilities", "ros_graph", "device"}
        self.assertTrue(expected.isdisjoint(removed))
        self.assertIn("hibernation", expected)
        imports = {
            "drdds.msg": SimpleNamespace(**{name: type(name, (), {}) for name in
                ("Gait", "JointsData", "MotionInfo", "MotionState", "NavCmd", "NavSat", "StdMsgInt32", "StdStatus")}),
            "nav_msgs.msg": SimpleNamespace(Odometry=type("Odometry", (), {})),
            "sensor_msgs.msg": SimpleNamespace(Imu=type("Imu", (), {}), PointCloud2=type("PointCloud2", (), {})),
            "std_msgs.msg": SimpleNamespace(String=type("String", (), {}), UInt8MultiArray=type("UInt8MultiArray", (), {})),
            "rclpy.qos": Mock(),
        }
        enabled = {**config, "auto_charge": {"enabled": True, "current_sign": 1}}
        for variant, cfg, direct in (("standard", config, False), ("pro", enabled, True), ("pro", config, False)):
            with self.subTest(variant=variant, direct=direct):
                robot, core, native = Mock(), Mock(), Mock(host="10.21.31.103", enabled=True)
                native.report.return_value = (None, None)
                modules = dict(imports, **{"rclpy.node": SimpleNamespace(Node=Mock(return_value=robot)),
                                          "deep_robotics.lynx_m20.domain_bridge": SimpleNamespace(CoreBridge=Mock(return_value=core))})
                ros2 = SimpleNamespace(ctx_robot=object(), ctx_core=None, executor_robot=Mock(), executor_core=None)
                with patch.dict(sys.modules, modules), patch.dict(os.environ, {"M20_CORE_FASTDDS_PROFILE": "/test/dds.xml", "M20_MODEL_VARIANT": variant}, clear=True), patch.object(device, "BasicServerClient", return_value=native):
                    plugins = device.build_plugins(cfg, "lynx_m20", ros2)
                    nodes = plugins[0].nodes
                    try:
                        bundle = DriverBundle(plugins)
                        cards = bundle.get_all_tools()
                        extra = {"odometry", "navigation", "gas_sensor", "auto_charge"} if variant == "pro" else set()
                        self.assertCountEqual(expected | extra, [card["name"] for card in cards])
                        charging_schema = next(c["inputSchema"] for c in cards if c["name"] == "charging")
                        self.assertEqual({"start_charging", "stop_charging", "reset"} if direct else {"stop_charging"},
                                         set(charging_schema["properties"]["action"]["enum"]))
                        if variant == "standard":
                            for action in ("start_charging", "reset"):
                                with self.assertRaisesRegex(RuntimeError, "unavailable on Standard"):
                                    bundle.dispatch("charging", {"action": action, "confirm_at_dock": True, "confirm": True})
                            native.request.assert_not_called()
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
                        topics = [call.args[1] for call in core.create_publisher.call_args_list]
                        for name in ("lidar", "lidar_rear", "state", "imu"):
                            self.assertEqual(1, topics.count(f"{base}/{name}"), name)
                        self.assertEqual(1, topics.count("/lynx_m20/state/battery"))
                        self.assertTrue(set(topics).isdisjoint(f"{base}/{name}" for name in removed))
                        self.assertIn("/MOTION_INFO", [call.args[1] for call in robot.create_subscription.call_args_list])
                        self.assertEqual(1, topics.count(f"{base}/state/joints"))
                        self.assertNotIn(f"{base}/joints", topics)
                        with patch.object(nodes, "stop_velocity") as safe_stop:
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
                                    if name == "auto_charge":
                                        self.assertEqual(direct, nodes.charging.enabled)
                                        self.assertEqual(nodes.charging.sign, int(direct))
                                        params = card["inputSchema"]["x-action-params"]
                                        if direct:
                                            actions = {"status", "configure", "dock", "cancel", "reset", "rearm"}
                                            self.assertEqual(actions, set(params))
                                            self.assertEqual(actions, set(card["inputSchema"]["properties"]["action"]["enum"]))
                                            self.assertIn(f"{base}/auto_charge/state", topics)
                                            for action, flag in (("dock", "confirm_at_dock"), ("reset", "confirm"),
                                                                 ("rearm", "confirm")):
                                                self.assertIn(flag, params[action]["params"])
                                                self.assertIn(flag, params[action]["required"])
                                        else:
                                            self.assertIn("configure", params)
                                            self.assertFalse(bundle.dispatch(name, {"action": "status"})["ready"])
                                            self.assertIn(f"{base}/auto_charge/state", topics)
                                        continue
                                    if name == "model":
                                        self.assertIn("urdf", bundle.dispatch(name, {}))
                                        continue
                                    if name == "joints":
                                        self.assertEqual([{"topic": f"{base}/state/joints", "format": "sensor/skeleton"}],
                                                         card["topic_out"])
                                    if name == "imu":
                                        self.assertEqual([{"topic": f"{base}/imu", "format": "data/json"}], card["topic_out"])
                                    start = "running" if card.get("topic_out") and name != "auto_charge" else "ready"
                                    for action, state in (("info", "ready"), ("start", start), ("stop", "idle")):
                                        reply = bundle.dispatch(name, {"action": action})
                                        self.assertEqual(state, reply["state"])
                                        if name in ("joints", "imu"):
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
        nodes = Mock(is_pro=True, streams={})
        nodes.core.start.side_effect = RuntimeError("worker unavailable")
        with patch.dict(os.environ, {"M20_MODEL_VARIANT": "pro"}, clear=True), patch.object(device, "M20Nodes", return_value=nodes), patch.dict(
                sys.modules, {"std_msgs.msg": SimpleNamespace(String=type("String", (), {}))}):
            with self.assertRaisesRegex(RuntimeError, "worker unavailable"):
                device.build_plugins({}, "lynx_m20", Mock())
        nodes.close.assert_called_once_with(stop_motion=False)

    def test_optional_gas_failures_are_isolated_from_pro_registration(self):
        from common.vendor_runtime import DriverBundle

        module = "deep_robotics.lynx_m20.gas_sensor"
        string_module = {"std_msgs.msg": SimpleNamespace(String=Mock())}
        failures = {
            "missing module": (patch.dict(sys.modules, {module: None}), None),
            "constructor": (patch(module + ".GasSensorPlugin", side_effect=KeyError("cfg")), None),
            "no publisher": (patch.dict(sys.modules, string_module), None),
            "duplicate lane": (patch.dict(sys.modules, string_module), RuntimeError("duplicate lane")),
        }
        for name, (failure, publisher_error) in failures.items():
            nodes = Mock(is_pro=True, streams={}, rtsp_streams={}, state_output=[])
            nodes.native.enabled = False  # Isolate the optional gas publisher from Pro charge telemetry.
            nodes.core.create_publisher.return_value = None
            nodes.core.create_publisher.side_effect = publisher_error
            with (
                self.subTest(failure=name),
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
                self.assertTrue({"state", "motion", "navigation"} <= names)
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
