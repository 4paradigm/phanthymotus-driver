"""Offline tests for the two-process M20 DDS deployment contract."""
import importlib.util
import os
from pathlib import Path
import sys
import tempfile
import threading
import unittest
from unittest.mock import Mock, patch
from xml.etree import ElementTree as ET

import yaml

ROOT = Path(__file__).resolve().parents[1]
DRIVER = ROOT / "deep_robotics" / "lynx_m20"
sys.path.insert(0, str(DRIVER))


def load(name, path):
    spec = importlib.util.spec_from_file_location(name, path)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


entry = load("lynx_m20_deployment_main", DRIVER / "main.py")


class DeploymentTest(unittest.TestCase):
    def test_service_profile_and_logging(self):
        svc = yaml.safe_load((DRIVER / "deploy/service.yml").read_text())["deep-robotics-lynx-m20"]
        profile = "/opt/phanthy-motus/dds-local.xml"
        self.assertEqual("host", svc["network_mode"])
        self.assertIn(f"{profile}:{profile}:ro", svc["volumes"])
        env = dict(item.split("=", 1) for item in svc["environment"])
        self.assertEqual(profile, env["FASTRTPS_DEFAULT_PROFILES_FILE"])
        self.assertEqual(profile, env["M20_CORE_FASTDDS_PROFILE"])
        self.assertEqual("42", env["ROS_DOMAIN_ID"])
        self.assertEqual("${M20_MODEL_VARIANT:-standard}", env["M20_MODEL_VARIANT"])
        self.assertEqual("local", svc["logging"]["driver"])
        self.assertEqual({"max-size": "10m", "max-file": "3"}, svc["logging"]["options"])
        docker = (DRIVER / "Dockerfile").read_text()
        self.assertIn("COPY deploy/service.yml /deploy/service.yml", docker)
        self.assertIn("domain_bridge.py", docker)

    def test_body_profile_excludes_office_and_loopback(self):
        with tempfile.TemporaryDirectory() as directory, patch.dict(os.environ, {}, clear=True), patch.object(entry.socket, "socket") as factory:
            sock = factory.return_value.__enter__.return_value
            sock.getsockname.return_value = ("10.21.31.104", 12345)
            file = Path(directory) / "robot-dds.xml"
            entry.configure_body_dds(file, {"basic_server": {"host": "10.21.31.103"}})
            tree = ET.parse(file)
            ns = {"d": "http://www.eprosima.com"}
            self.assertEqual(["10.21.31.104"], [item.text for item in tree.findall(".//d:interfaceWhiteList/d:address", ns)])
            self.assertEqual("false", tree.find(".//d:useBuiltinTransports", ns).text)
            self.assertEqual(str(file), os.environ["FASTRTPS_DEFAULT_PROFILES_FILE"])
            sock.connect.assert_called_once_with(("10.21.31.103", 30001))

    def test_invalid_robot_route_fails_closed(self):
        with tempfile.TemporaryDirectory() as directory, patch.dict(os.environ, {}, clear=True), patch.object(entry.socket, "socket") as factory:
            factory.return_value.__enter__.return_value.getsockname.return_value = ("192.168.1.5", 12345)
            file = Path(directory) / "robot-dds.xml"
            with self.assertRaises(RuntimeError):
                entry.configure_body_dds(file, {})
            self.assertFalse(file.exists())
            self.assertNotIn("FASTRTPS_DEFAULT_PROFILES_FILE", os.environ)

    def test_missing_core_profile_prevents_driver_start(self):
        with tempfile.TemporaryDirectory() as directory, patch.dict(os.environ, {"M20_CORE_FASTDDS_PROFILE": str(Path(directory)/"missing.xml")}, clear=True), patch.object(entry, "run_driver") as run:
            with self.assertRaises(RuntimeError):
                entry.main()
            run.assert_not_called()

    def test_bridge_mode_does_not_create_parent_core_participant(self):
        with tempfile.TemporaryDirectory() as directory, patch.dict(os.environ, {}, clear=True), patch.object(entry, "configure_body_dds") as body, patch.object(entry, "run_driver") as run:
            profile = Path(directory) / "core.xml"
            profile.write_text("<dds/>")
            os.environ["M20_CORE_FASTDDS_PROFILE"] = str(profile)
            entry.main()
            body.assert_called_once()
            self.assertIsNone(run.call_args.kwargs["core_domain_override"])

    def test_runtime_override_omits_parent_core_participant(self):
        from common import vendor_runtime as runtime
        config = {"mcp_port": 15716, "ros": {"robot_domain_id": 0, "core_domain_id": 42}}
        with patch.object(runtime, "load_config", return_value=config), \
             patch.object(runtime, "resolve_namespace", return_value="test"), \
             patch.object(runtime, "configure_cyclonedds", return_value="eth0"), \
             patch.object(runtime, "DualDomainROS2") as ros, \
             patch.object(runtime, "DriverBundle"), \
             patch.object(runtime, "start_registration"), \
             patch.object(runtime, "ThreadingHTTPServer"), \
             patch.object(runtime, "make_handler"), \
             patch.object(runtime.signal, "signal"):
            runtime.run_driver(__file__, "test", "test", lambda *_: [], core_domain_override=None)
        ros.assert_called_once_with(0, None)

    def test_bridge_starts_before_bundle_registration(self):
        from device import build_plugins
        from types import SimpleNamespace
        nodes = SimpleNamespace(is_pro=True, streams={}, rtsp_streams={},
                                motion_event_topic="/test/motion_events", core_bridge=Mock())
        with patch.dict(os.environ, {}, clear=True), patch("device.M20Nodes", return_value=nodes):
            build_plugins({"model_variant": "pro", "host_health": {"enabled": False},
                           "network_status": {"enabled": False}}, "test", None)
        nodes.core_bridge.start.assert_called_once()

    def test_card_lane_prepared_before_bridge_start(self):
        from device import build_plugins
        from types import SimpleNamespace, ModuleType
        from unittest.mock import call
        std = ModuleType("std_msgs")
        msg = ModuleType("std_msgs.msg")
        msg.String = type("String", (), {"data": ""})
        std.msg = msg
        bridge = Mock()
        nodes = SimpleNamespace(is_pro=True, streams={}, rtsp_streams={},
                                motion_event_topic="/test/motion_events",
                                core_bridge=bridge, core=bridge)
        with patch.dict(sys.modules, {"std_msgs": std, "std_msgs.msg": msg}), patch.dict(os.environ, {}, clear=True), patch("device.M20Nodes", return_value=nodes):
            plugins = build_plugins({"model_variant": "pro"}, "test", None)
            card = next(p for p in plugins if getattr(p, "PREFIX", None) == "host_health")
            self.assertFalse(card._running())
            self.assertEqual([call.create_publisher(msg.String, "/test/lynx_m20/host_health", 10),
                              call.create_publisher(msg.String, "/test/lynx_m20/network_status", 10),
                              call.start()], bridge.method_calls)

    def test_ptz_status_topic_prepared_without_boot_sampling(self):
        from device import build_plugins
        from types import SimpleNamespace, ModuleType
        from unittest.mock import call
        std=ModuleType("std_msgs")
        msg=ModuleType("std_msgs.msg")
        msg.String=type("String",(),{"data":""})
        std.msg=msg
        bridge=Mock()
        nodes=SimpleNamespace(is_pro=True,streams={},rtsp_streams={},
            motion_event_topic="/test/events",core_bridge=bridge,core=bridge)
        config={"model_variant":"pro","host_health":{"enabled":False},
                "network_status":{"enabled":False},"ptz_state":{"enabled":True,"channel_id":1}}
        with patch.dict(sys.modules,{"std_msgs":std,"std_msgs.msg":msg}), \
             patch.dict(os.environ,{},clear=True),patch("device.M20Nodes",return_value=nodes), \
             patch("hikvision_client.Client.request") as get:
            plugins=build_plugins(config,"test",None)
            card=next(plugin for plugin in plugins if getattr(plugin,"PREFIX",None)=="ptz_state")
            card.start()
        self.assertEqual([call.create_publisher(msg.String,"/test/lynx_m20/ptz_state",10),
                          call.start()],bridge.method_calls)
        get.assert_not_called()

    def test_child_uses_core_profile_and_preserves_publisher_qos(self):
        from domain_bridge import _publish_core
        from queue import Queue
        from types import ModuleType
        from common import logsafe

        rclpy = ModuleType("rclpy")
        rclpy.init = Mock()
        rclpy.ok = Mock(return_value=True)
        rclpy.shutdown = Mock()
        node_module = ModuleType("rclpy.node")
        node_module.Node = Mock()
        node = node_module.Node.return_value
        serialization = ModuleType("rclpy.serialization")
        message = object()
        serialization.deserialize_message = Mock(return_value=message)
        utilities = ModuleType("rosidl_runtime_py.utilities")
        message_type = type("String", (), {})
        utilities.get_message = Mock(return_value=message_type)
        pending = Queue(maxsize=1)
        pending.put_nowait(b"serialized")
        stop = Mock()
        stop.is_set.side_effect = [False, True]
        ready = Mock()
        modules = {"rclpy": rclpy, "rclpy.node": node_module,
                   "rclpy.serialization": serialization,
                   "rosidl_runtime_py.utilities": utilities}
        profile = "/opt/phanthy-motus/dds-local.xml"
        with patch.dict(sys.modules, modules), patch.dict(os.environ, {
            "FASTRTPS_DEFAULT_PROFILES_FILE": "robot-dds.xml",
            "ROS_DISCOVERY_SERVER": "10.21.31.103:11811",
        }, clear=True), patch.object(logsafe, "install") as install:
            _publish_core(profile, 42, [(pending, "/test/imu", "std_msgs/msg/String", 20)], stop, ready)
            self.assertEqual(profile, os.environ["FASTRTPS_DEFAULT_PROFILES_FILE"])
            self.assertEqual("42", os.environ["ROS_DOMAIN_ID"])
            self.assertNotIn("ROS_DISCOVERY_SERVER", os.environ)
        install.assert_called_once_with(check_fd=False)
        rclpy.init.assert_called_once_with(domain_id=42)
        node.create_publisher.assert_called_once_with(message_type, "/test/imu", 20)
        node.create_publisher.return_value.publish.assert_called_once_with(message)
        ready.set.assert_called_once()
        node.destroy_node.assert_called_once()
        rclpy.shutdown.assert_called_once()

    def test_close_releases_core_bridge_worker_and_queues(self):
        from device import M20Nodes
        from domain_bridge import CoreBridge
        from unittest.mock import call

        for worker_stuck in (False, True):
            with self.subTest(worker_stuck=worker_stuck):
                with tempfile.TemporaryDirectory() as directory:
                    path = Path(directory) / "dds-local.xml"
                    path.write_text("<dds/>")
                    bridge = CoreBridge(path, 42, None)
                    worker = Mock()
                    worker.is_alive.return_value = worker_stuck
                    bridge._worker = worker
                    queues = [Mock(), Mock()]
                    bridge._lanes = [(q, "/test/imu", "std_msgs/msg/String", 20)
                                     for q in queues]
                    nodes = object.__new__(M20Nodes)
                    nodes._closed = False
                    nodes.stop_velocity = Mock()
                    nodes._motion_condition = threading.Condition()
                    nodes._motion_thread = Mock()
                    nodes._motion_thread.is_alive.return_value = True
                    nodes.native = Mock()
                    nodes.robot = Mock()
                    nodes.core = bridge

                    nodes.close()
                    nodes.close()

                    self.assertTrue(nodes._closed)
                    self.assertTrue(nodes._motion_shutdown)
                    self.assertTrue(bridge._stop.is_set())
                    nodes.stop_velocity.assert_called_once_with(reason="driver_shutdown")
                    nodes._motion_thread.join.assert_called_once_with(timeout=1.0)
                    nodes.native.close.assert_called_once_with()
                    nodes.robot.destroy_node.assert_called_once_with()
                    if worker_stuck:
                        worker.terminate.assert_called_once_with()
                        self.assertEqual([call(timeout=2), call(timeout=1)], worker.join.call_args_list)
                    else:
                        worker.terminate.assert_not_called()
                        worker.join.assert_called_once_with(timeout=2)
                    for pending in queues:
                        pending.cancel_join_thread.assert_called_once_with()
                        pending.close.assert_called_once_with()

    def test_bridge_rejects_non_core_domain(self):
        from domain_bridge import CoreBridge
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory)/"dds-local.xml"
            path.write_text("<dds/>")
            with self.assertRaises(ValueError):
                CoreBridge(path, 0, None)
