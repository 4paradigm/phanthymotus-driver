"""Contracts for the shared Lynx M20 deployment runtime (no robot required)."""
from __future__ import annotations

import importlib.util
import os
import queue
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


entry = load("lynx_m20_foundation_entry", DRIVER / "main.py")
device = load("lynx_m20_foundation_device", DRIVER / "device.py")
bridge = load("lynx_m20_foundation_bridge", DRIVER / "domain_bridge.py")

PROFILE = """<dds xmlns="http://www.eprosima.com"><profiles>
<transport_descriptors><transport_descriptor>
<transport_id>lo_only</transport_id><type>UDPv4</type>
<interfaceWhiteList><address>127.0.0.1</address></interfaceWhiteList>
</transport_descriptor></transport_descriptors>
<participant profile_name="local_only" is_default_profile="true"><rtps>
<userTransports><transport_id>lo_only</transport_id></userTransports>
<useBuiltinTransports>false</useBuiltinTransports>
</rtps></participant></profiles></dds>"""


class DeploymentTests(unittest.TestCase):
    def test_fragment_matches_company_runtime_and_image(self):
        svc, = yaml.safe_load((DRIVER / "deploy/service.yml").read_text()).values()
        env = dict(item.split("=", 1) for item in svc["environment"])
        self.assertEqual("embodied-deep-robotics-lynx-m20", svc["container_name"])
        self.assertEqual("host", svc["network_mode"])
        self.assertEqual("42", env["ROS_DOMAIN_ID"])
        self.assertEqual("lynx_m20", env["ROS_NAMESPACE"])
        self.assertEqual("${M20_MODEL_VARIANT:-standard}", env["M20_MODEL_VARIANT"])
        self.assertIn("/opt/phanthy-motus/dds-local.xml:/opt/phanthy-motus/dds-local.xml:ro", svc["volumes"])
        self.assertEqual(env["FASTRTPS_DEFAULT_PROFILES_FILE"], env["M20_CORE_FASTDDS_PROFILE"])
        self.assertEqual("always", svc["restart"])
        self.assertEqual("local", svc["logging"]["driver"])
        dockerfile = (DRIVER / "Dockerfile").read_text()
        self.assertIn("domain_bridge.py", dockerfile)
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

    def test_core_profile_rejects_nonlocal_or_unisolated_transport(self):
        with tempfile.TemporaryDirectory() as td:
            profile = Path(td) / "dds.xml"
            with self.assertRaises(RuntimeError):
                entry.validate_core_profile(profile)
            profile.write_text(PROFILE, encoding="utf-8")
            entry.validate_core_profile(profile)
            for invalid in (
                PROFILE.replace("127.0.0.1", "10.21.31.104"),
                PROFILE.replace("false", "true"),
                PROFILE.replace("<address>127.0.0.1</address>", "<address>127.0.0.1</address><address>192.168.1.2</address>"),
                PROFILE.replace("<transport_id>lo_only</transport_id></userTransports>",
                                "<transport_id>other</transport_id></userTransports>"),
                "<not-a-profile/>",
            ):
                profile.write_text(invalid, encoding="utf-8")
                with self.assertRaises(RuntimeError):
                    entry.validate_core_profile(profile)

    def test_body_profile_uses_kernel_route_without_lan_fallback(self):
        sock = Mock()
        sock.__enter__ = Mock(return_value=sock)
        sock.__exit__ = Mock(return_value=False)
        config = {"basic_server": {"host": "10.21.31.103", "tcp_port": 30001}}
        with tempfile.TemporaryDirectory() as td, patch.dict(os.environ, {}, clear=True), patch.object(entry.socket, "socket", return_value=sock):
            path = Path(td) / "body.xml"
            sock.getsockname.return_value = ("10.21.31.104", 12345)
            entry.configure_body_dds(path, config)
            self.assertIn("<address>10.21.31.104</address>", path.read_text())
            self.assertNotIn("<address>127.0.0.1</address>", path.read_text())
            self.assertEqual(str(path), os.environ["FASTRTPS_DEFAULT_PROFILES_FILE"])
            sock.getsockname.return_value = ("192.168.137.104", 12345)
            with self.assertRaises(RuntimeError):
                entry.configure_body_dds(path, config)

    def test_entry_requires_valid_profile_and_disables_parent_core_context(self):
        with tempfile.TemporaryDirectory() as td:
            profile = Path(td) / "dds.xml"
            profile.write_text(PROFILE, encoding="utf-8")
            with patch.dict(os.environ, {"M20_CORE_FASTDDS_PROFILE": str(profile), "M20_MODEL_VARIANT": "pro"}, clear=True), patch.object(entry, "load_config", return_value={"ros": {"robot_domain_id": 0, "core_domain_id": 42}}), patch.object(entry, "configure_body_dds") as body, patch.object(entry, "run_driver") as runtime:
                entry.main()
                body.assert_called_once()
                self.assertIsNone(runtime.call_args.kwargs["core_domain_override"])
                self.assertEqual(str(profile), os.environ["M20_CORE_FASTDDS_PROFILE"])
            with patch.dict(os.environ, {"M20_CORE_FASTDDS_PROFILE": str(profile) + ".missing"}, clear=True), patch.object(entry, "load_config", return_value={}), patch.object(entry, "run_driver") as runtime:
                with self.assertRaises(RuntimeError):
                    entry.main()
                runtime.assert_not_called()

    def test_entry_rejects_wrong_domains_before_runtime(self):
        with patch.dict(os.environ, {}, clear=True), patch.object(entry, "load_config", return_value={"ros": {"robot_domain_id": 42, "core_domain_id": 42}}), patch.object(entry, "run_driver") as runtime:
            with self.assertRaises(ValueError):
                entry.main()
            runtime.assert_not_called()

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
        imports = {
            "drdds.msg": SimpleNamespace(**{name: type(name, (), {}) for name in
                ("Gait", "JointsData", "MotionInfo", "MotionState", "NavCmd", "NavSat", "StdMsgInt32", "StdStatus")}),
            "nav_msgs.msg": SimpleNamespace(Odometry=type("Odometry", (), {})),
            "sensor_msgs.msg": SimpleNamespace(Imu=type("Imu", (), {}), PointCloud2=type("PointCloud2", (), {})),
            "std_msgs.msg": SimpleNamespace(String=type("String", (), {})),
        }
        for variant in ("standard", "pro"):
            with self.subTest(variant=variant):
                robot, core, native = Mock(), Mock(), Mock(host="10.21.31.103")
                modules = dict(imports, **{"rclpy.node": SimpleNamespace(Node=Mock(return_value=robot)),
                                          "domain_bridge": SimpleNamespace(CoreBridge=Mock(return_value=core))})
                ros2 = SimpleNamespace(ctx_robot=object(), ctx_core=None, executor_robot=Mock(), executor_core=None)
                with patch.dict(sys.modules, modules), patch.dict(os.environ, {"M20_CORE_FASTDDS_PROFILE": "/test/dds.xml", "M20_MODEL_VARIANT": variant}, clear=True), patch.object(device, "BasicServerClient", return_value=native):
                    plugins = device.build_plugins(config, "lynx_m20", ros2)
                    nodes = plugins[0].nodes
                    try:
                        names = {card["name"] for card in DriverBundle(plugins).get_all_tools()}
                        self.assertEqual(expected | ({"odometry", "navigation"} if variant == "pro" else set()), names)
                        self.assertEqual("start", core.method_calls[-1][0])
                        self.assertEqual(1, sum(call[0] == "create_publisher" and
                                                call.args[1] == "/lynx_m20/state/battery"
                                                for call in core.method_calls[:-1]))
                        self.assertTrue(any(call[0] == "create_publisher" for call in core.method_calls[:-1]))
                        self.assertEqual("/lynx_m20/lynx_m20/motion_info", nodes.streams["motion_info"]["topic"])
                        # Exercise every actually registered Card for each model,
                        # not just representative fake state-stream names.
                        bundle = DriverBundle(plugins)
                        with patch.object(nodes, "stop_velocity") as safe_stop:
                            for card in bundle.get_all_tools():
                                name = card["name"]
                                with self.subTest(card=name):
                                    self.assertEqual("idle" if name == "gas_sensor" else "ready",
                                                     bundle.dispatch(name, {"action": "info"})["state"])
                                    start = ("error" if name == "gas_sensor" else
                                             "running" if name in ("motion_events", "battery") else "ready")
                                    self.assertEqual(start, bundle.dispatch(name, {"action": "start"})["state"])
                                    self.assertEqual("idle", bundle.dispatch(name, {"action": "stop"})["state"])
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
        nodes = Mock(is_pro=True)
        nodes.core_bridge.start.side_effect = RuntimeError("worker unavailable")
        with patch.dict(os.environ, {"M20_MODEL_VARIANT": "pro"}, clear=True), patch.object(device, "M20Nodes", return_value=nodes), patch.dict(
                sys.modules, {"std_msgs.msg": SimpleNamespace(String=type("String", (), {}))}):
            with self.assertRaisesRegex(RuntimeError, "worker unavailable"):
                device.build_plugins({}, "lynx_m20", Mock())
        nodes.close.assert_called_once_with(stop_motion=False)

    def test_shared_runtime_override_is_opt_in(self):
        from common import vendor_runtime as runtime, logsafe

        config = {"mcp_port": 15716, "ros": {"robot_domain_id": 0, "core_domain_id": 42}}
        with patch.object(logsafe, "install"), patch.object(runtime, "load_config", return_value=config), patch.object(runtime, "resolve_namespace", return_value="test"), patch.object(runtime, "configure_cyclonedds", return_value="eth0"), patch.object(runtime, "DualDomainROS2") as ros2, patch.object(runtime, "DriverBundle"), patch.object(runtime, "start_registration"), patch.object(runtime, "ThreadingHTTPServer"), patch.object(runtime.signal, "signal"):
            # Omitted override preserves the default, explicit domain and
            # null used by existing process-isolated drivers (e.g. S10 Pro).
            for configured, expected in (({}, 42), ({"core_domain_id": 42}, 42),
                                         ({"core_domain_id": 17}, 17),
                                         ({"core_domain_id": None}, None)):
                with self.subTest(configured=configured):
                    config["ros"] = {"robot_domain_id": 0, **configured}
                    runtime.run_driver("test.py", "test", "test", Mock())
                    ros2.assert_called_once_with(0, expected)
                    ros2.reset_mock()
            config["ros"] = {"robot_domain_id": 0, "core_domain_id": 42}
            runtime.run_driver("test.py", "test", "test", Mock(), core_domain_override=None)
            ros2.assert_called_once_with(0, None)
            self.assertEqual(42, config["ros"]["core_domain_id"])
            ros2.reset_mock()
            runtime.run_driver("test.py", "test", "test", Mock(), core_domain_override=17)
            ros2.assert_called_once_with(0, 17)
            self.assertEqual(42, config["ros"]["core_domain_id"])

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
