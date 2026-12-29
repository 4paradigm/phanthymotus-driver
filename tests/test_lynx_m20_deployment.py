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

    def test_spawned_preview_installs_logsafe_before_core_ros(self):
        from deep_robotics.lynx_m20.loco_servo import _listen

        calls = Mock()
        ros = Mock(init=calls.init)
        modules = {"domain_bridge": bridge, "rclpy": ros, "rclpy.qos": Mock(), "std_msgs.msg": Mock()}
        with patch.dict(sys.modules, modules), patch.dict(os.environ, {}, clear=True), \
                patch("common.logsafe.install", calls.install):
            _listen("/test/loopback.xml", "/navi/cmd", calls.writer, Mock(is_set=lambda: True))
            self.assertEqual("42", os.environ["ROS_DOMAIN_ID"])
            self.assertEqual("/test/loopback.xml", os.environ["FASTRTPS_DEFAULT_PROFILES_FILE"])
        calls.install.assert_called_once_with(check_fd=False)
        calls.init.assert_called_once_with(domain_id=42)
        self.assertEqual("install", calls.mock_calls[0][0])
        calls.writer.send.assert_called_once_with(None)
        calls.writer.close.assert_called_once_with()
        ros.create_node.return_value.destroy_node.assert_called_once_with()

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
    def test_preview_reader_callback_failure_invalidates_the_session(self):
        for failure in (RuntimeError("sink failed"), OSError("callback failed")):
            with self.subTest(failure=failure):
                self._check_preview_reader_exit(failure)

    def test_preview_reader_eof_invalidates_the_session(self):
        self._check_preview_reader_exit("eof")

    def test_preview_reader_stop_does_not_report_subscription_loss(self):
        self._check_preview_reader_exit("stop")

    def _check_preview_reader_exit(self, outcome):
        import json
        import threading
        import time
        from multiprocessing import Pipe
        from deep_robotics.lynx_m20 import loco_servo

        # Keep the actual pipe, forwarding thread and preview. Replace only
        # the child process that would otherwise create a ROS participant.
        reader, sender = Pipe(duplex=False)
        self.addCleanup(reader.close)
        self.addCleanup(sender.close)
        ctx = Mock()
        ctx.Pipe.return_value = (reader, Mock())
        ctx.Event.side_effect = threading.Event
        worker = ctx.Process.return_value
        worker.start.side_effect = lambda: sender.send(None)
        worker.is_alive.side_effect = lambda: not sender.closed
        worker.join.side_effect = lambda timeout: sender.close()
        errors, received = [], []
        finished, first = threading.Event(), threading.Event()

        class ObservedReader(threading.Thread):
            def run(self):
                try:
                    super().run()
                except Exception as exc:
                    errors.append(exc)
                finally:
                    finished.set()

        nodes = Mock(variant="pro", streams={"motion_info": {"robot_topic": "/MOTION_INFO"}})
        nodes.motion_info_snapshot.return_value = (None, None, None)
        nodes.robot.count_publishers.return_value = 0
        card = loco_servo.build_preview(nodes)
        self.addCleanup(card.stop)
        receive = card._receive

        def observed(session, raw):
            received.append(raw)
            receive(session, raw)
            first.set()

        card._receive = observed
        with patch.object(loco_servo.multiprocessing, "get_context", return_value=ctx), \
                patch.object(loco_servo, "threading", Mock(wraps=threading, Thread=ObservedReader)), \
                patch.dict(os.environ, {"M20_CORE_FASTDDS_PROFILE": __file__}):
            ready = card.dispatch("start", {"input_topic": "/navi/cmd"})
        self.assertEqual(ready["state"], "ready")
        now = time.time_ns() // 1_000_000
        frame = json.dumps(dict(schema="motus.control/1", source="mcp__actucore__navi", seq=1,
                                stamp_ms=now, obs_stamp_ms=now, ttl_ms=300, mode="twist", dof=6,
                                values=[.2, 0, 0, 0, 0, 0]))
        sender.send(frame)
        self.assertTrue(first.wait(2))
        info = card.dispatch("info", {})
        self.assertFalse(info["feedback"]["motion_authorized"])
        self.assertGreater(info["preview"][0], 0)
        if outcome == "stop":
            self.assertEqual(card.dispatch("stop", {})["state"], "idle")
        elif outcome == "eof":
            sender.close()
        else:
            card._sink.submit = Mock(side_effect=outcome)
            sender.send(frame)
        self.assertTrue(finished.wait(2))
        if outcome != "stop":
            status = card.dispatch("info", {})
            self.assertEqual(status["state"], "error")
            self.assertEqual(status["reason"], "subscription lost")
            self.assertEqual(status["topic_in"], [])
            self.assertEqual(status["preview"], [0.] * 6)
        self.assertEqual(card.dispatch("stop", {})["state"], "idle")
        self.assertEqual(received.count(None), 0 if outcome == "stop" else 1)
        self.assertEqual(errors, [outcome] if isinstance(outcome, Exception) else [])
        self.assertTrue(reader.closed)
        worker.kill.assert_not_called()

    def test_preview_registration_legacy_and_explicit_disables(self):
        from common.vendor_runtime import DriverBundle
        for options, expected in [({}, True), ({"loco_servo": {}}, True),
                                  ({"loco_servo": {"enabled": False}}, False),
                                  ({"loco_servo": {"enabled": "false"}}, False)]:
            nodes = Mock(is_pro=False, streams={}, rtsp_streams={})
            with patch.object(device, "M20Nodes", return_value=nodes):
                plugins = device.build_plugins({"battery": {"enabled": False}, **options}, "m20", Mock())
                tools = DriverBundle(plugins).get_all_tools()
                self.assertEqual(expected, "loco_servo" in {tool["name"] for tool in tools})
                nodes.native.send_velocity.assert_not_called()

    def test_motion_feedback_reads_one_public_snapshot_and_preserves_unknown_receipt(self):
        from deep_robotics.lynx_m20.loco_servo import feedback
        sample = {"header": {"stamp": {"sec": 100, "nanosec": 0}},
                  "data": {"vel_x": 0, "vel_y": 0, "vel_yaw": 0}}
        nodes = SimpleNamespace(variant="pro", streams={"motion_info": {"robot_topic": "/MOTION_INFO"}},
                                robot=Mock(), motion_info_snapshot=Mock(return_value=(sample, 10., None)))
        nodes.robot.count_publishers.return_value = 1
        with patch("time.monotonic", return_value=10.1), patch("time.time_ns", return_value=100100000000):
            report = feedback(nodes)
        nodes.motion_info_snapshot.assert_called_once_with()
        self.assertEqual("unknown_receipt", report["status"])
        self.assertFalse(report["motion_authorized"])

    def test_motion_feedback_preserves_age_conflict_and_missing_axes(self):
        import threading
        from deep_robotics.lynx_m20.loco_servo import feedback
        nodes = object.__new__(device.M20Nodes)
        nodes.variant = "pro"
        nodes.streams = {"motion_info": {"robot_topic": "/MOTION_INFO"}}
        nodes.lock, nodes.robot = threading.Lock(), Mock()
        nodes.values, nodes._received_at = {}, {}
        nodes._motion_received_ns = None
        nodes.robot.count_publishers.return_value = 1
        self.assertEqual("missing", feedback(nodes)["status"])
        data = {"vel_x": 0.02, "vel_y": 0, "vel_yaw": 0}
        stamp = {"sec": 100, "nanosec": 0}
        sample = {"header": {"stamp": stamp}, "data": data}
        with patch("time.monotonic", return_value=10.1), patch("time.time_ns", return_value=100100000000):
            nodes._record_stream("motion_info", sample, 10.)
            snapshot, received_at, received_ns = nodes.motion_info_snapshot()
            self.assertEqual((10., 100100000000), (received_at, received_ns))
            snapshot["data"]["vel_x"] = 0
            report = feedback(nodes)
            self.assertEqual("fresh", report["status"])
            self.assertEqual("above_still_limit", report["axes"]["vel_x"]["comparison"])
            for axis in report["axes"].values():
                self.assertEqual("preview_policy", axis["still_limit_source"])
                self.assertEqual(0.01, axis["still_limit"])
            self.assertFalse(report["motion_authorized"])
            self.assertFalse(report["motion_authorized"])
            nodes.robot.count_publishers.return_value = 2
            self.assertEqual("conflict", feedback(nodes)["status"])
            nodes.robot.count_publishers.return_value = 1
            nodes._record_stream("motion_info", sample, 9.8)
            self.assertEqual("stale", feedback(nodes)["status"])
            sample["data"] = {"vel_y": float("nan"), "vel_x": True}
            nodes._record_stream("motion_info", sample, 10.)
            report = feedback(nodes)
            self.assertEqual("incomplete_velocity", report["status"])
            self.assertEqual("missing", report["axes"]["vel_yaw"]["comparison"])
            self.assertEqual("invalid", report["axes"]["vel_y"]["comparison"])
            self.assertIsNone(report["axes"]["vel_x"]["value"])
            sample["data"] = data
            stamp["nanosec"] = 150000000
            nodes._record_stream("motion_info", sample, 10.1)
        with patch("time.monotonic", return_value=10.2), patch("time.time_ns", return_value=100200000000):
            self.assertEqual("future", feedback(nodes)["status"])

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
            "sensor_msgs.msg": SimpleNamespace(Imu=type("Imu", (), {}), PointCloud2=type("PointCloud2", (), {})),
            "std_msgs.msg": SimpleNamespace(String=type("String", (), {}), UInt8MultiArray=type("UInt8MultiArray", (), {})),
            "rclpy.qos": Mock(),
        }
        for variant in ("standard", "pro"):
            with self.subTest(variant=variant):
                robot, core, native = Mock(), Mock(), Mock(host="10.21.31.103")
                modules = dict(imports, **{"rclpy.node": SimpleNamespace(Node=Mock(return_value=robot)),
                                          "deep_robotics.lynx_m20.domain_bridge": SimpleNamespace(CoreBridge=Mock(return_value=core))})
                ros2 = SimpleNamespace(ctx_robot=object(), ctx_core=None, executor_robot=Mock(), executor_core=None)
                with patch.dict(sys.modules, modules), patch.dict(os.environ, {"M20_CORE_FASTDDS_PROFILE": "/test/dds.xml", "M20_MODEL_VARIANT": variant}, clear=True), patch.object(device, "BasicServerClient", return_value=native):
                    plugins = device.build_plugins(config, "lynx_m20", ros2)
                    nodes = plugins[0].nodes
                    try:
                        self.assertEqual((None, None, None), nodes.motion_info_snapshot())
                        bundle = DriverBundle(plugins)
                        cards = bundle.get_all_tools()
                        extra = {"odometry", "navigation", "gas_sensor"} if variant == "pro" else set()
                        self.assertCountEqual(expected | extra, [card["name"] for card in cards])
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
                                    if name == "model":
                                        self.assertIn("urdf", bundle.dispatch(name, {}))
                                        continue
                                    if name == "loco_servo":
                                        self.assertFalse(bundle.dispatch(name, {"action": "info"})["physical_output"])
                                        self.assertEqual("error", bundle.dispatch(name, {"action": "start"})["state"])
                                        card_plugin = next(p for p in plugins if hasattr(p, "_subscribe"))
                                        with patch.object(card_plugin, "_subscribe", return_value=Mock()) as listen:
                                            start = bundle.dispatch(name, {"action": "start", "input_topic": "/navi/cmd"})
                                            self.assertEqual("ready", start["state"])
                                            self.assertTrue(start["dry_run"])
                                            listen.assert_called_once()
                                            self.assertEqual("idle", bundle.dispatch(name, {"action": "stop"})["state"])
                                        nodes.nav_cmd_pub.publish.assert_not_called()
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
                self.assertTrue({"state", "motion", "navigation", "loco_servo"} <= names)
                nodes.native.send_velocity.assert_not_called()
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
