"""Offline unit and runtime tests for Lynx M20 read-only comm_status card."""

from __future__ import annotations

import json
import sys
import threading
import types
import unittest
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import Mock, patch

ROOT = Path(__file__).resolve().parents[1]
DRIVER = ROOT / "deep_robotics/lynx_m20"
sys.path.insert(0, str(ROOT))
sys.path.insert(0, str(DRIVER))

from common.vendor_runtime import DriverBundle
from deep_robotics.lynx_m20 import basic_server as protocol
from deep_robotics.lynx_m20 import device as m20_device
from deep_robotics.lynx_m20.comm_status import (
    format_canvas_payload,
    summarize_comm_status,
    summarize_core_bridge,
    summarize_dds_robot,
)
from deep_robotics.lynx_m20.comm_status_plugin import M20CommStatusPlugin


class FakeString:
    def __init__(self, data: str = ""):
        self.data = data


class FakeClockType:
    STEADY_TIME = "STEADY_TIME"


class FakeClock:
    def __init__(self, clock_type=None):
        self.clock_type = clock_type


class BasicServerCommTelemetryTests(unittest.TestCase):
    def test_tcp_heartbeat_counters_recovery_stale_and_states(self):
        client = protocol.BasicServerClient({})
        initial = client.comm_snapshot(now=10.0)
        self.assertEqual("waiting", initial["tcp"]["status"])
        self.assertEqual("idle", initial["udp"]["status"])
        self.assertFalse(initial["tcp"]["connected"])
        self.assertIsNone(initial["tcp"]["last_success_unix_ms"])
        self.assertIsNone(initial["tcp"]["last_response_ms"])
        self.assertIsNone(initial["tcp"]["last_success_age_ms"])

        outcomes = [{}, TimeoutError("simulated timeout"), OSError("link reset"), {}]
        with patch.object(client, "request", side_effect=outcomes):
            with patch.object(protocol.time, "monotonic", side_effect=[10.0, 10.025]):
                client._heartbeat_once()
            healthy = client.comm_snapshot(now=10.125)
            self.assertEqual("healthy", healthy["tcp"]["status"])
            self.assertEqual(25.0, healthy["tcp"]["last_response_ms"])
            self.assertEqual(100.0, healthy["tcp"]["last_success_age_ms"])
            self.assertEqual(1, healthy["tcp"]["success_count"])
            self.assertIsNone(healthy["tcp"]["last_error"])

            # Timeout failure
            client._heartbeat_once()
            timed_out = client.comm_snapshot(now=11.0)
            self.assertEqual("failed", timed_out["tcp"]["status"])
            self.assertEqual(1, timed_out["tcp"]["failure_count"])
            self.assertEqual(1, timed_out["tcp"]["timeout_count"])
            self.assertEqual(1, timed_out["tcp"]["consecutive_failures"])
            self.assertEqual("simulated timeout", timed_out["tcp"]["last_error"])

            # Non-timeout OSError increments failure and consecutive, not timeout
            client._heartbeat_once()
            link_err = client.comm_snapshot(now=12.0)
            self.assertEqual("failed", link_err["tcp"]["status"])
            self.assertEqual(2, link_err["tcp"]["failure_count"])
            self.assertEqual(1, link_err["tcp"]["timeout_count"])
            self.assertEqual(2, link_err["tcp"]["consecutive_failures"])

            # Recovery clears consecutive_failures and last_error
            with patch.object(protocol.time, "monotonic", side_effect=[20.0, 20.015]):
                client._heartbeat_once()
            recovered = client.comm_snapshot(now=20.05)
            self.assertEqual("healthy", recovered["tcp"]["status"])
            self.assertEqual(2, recovered["tcp"]["success_count"])
            self.assertEqual(2, recovered["tcp"]["failure_count"])
            self.assertEqual(0, recovered["tcp"]["consecutive_failures"])
            self.assertEqual(15.0, recovered["tcp"]["last_response_ms"])
            self.assertIsNone(recovered["tcp"]["last_error"])

            # Stale after 2 * (heartbeat_interval + timeout) = 5.0 s
            stale = client.comm_snapshot(now=26.0)
            self.assertEqual("stale", stale["tcp"]["status"])
            self.assertEqual(5985.0, stale["tcp"]["last_success_age_ms"])

        # Stopped and disabled states
        client.close()
        stopped = client.comm_snapshot(now=26.0)
        self.assertEqual("stopped", stopped["tcp"]["status"])
        self.assertEqual("stopped", stopped["udp"]["status"])

        disabled = protocol.BasicServerClient({"basic_server": {"enabled": False}})
        disabled_snap = disabled.comm_snapshot(now=1.0)
        self.assertEqual("disabled", disabled_snap["tcp"]["status"])
        self.assertEqual("disabled", disabled_snap["udp"]["status"])

    def test_tcp_peer_eof_and_connect_disconnect_and_udp_accounting(self):
        client = protocol.BasicServerClient({})
        fake_tcp = Mock()
        fake_tcp.recv.return_value = b""

        with patch.object(protocol.socket, "create_connection", return_value=fake_tcp):
            with self.assertRaises(ConnectionResetError):
                client.request(100, 100)
        after_eof = client.comm_snapshot()
        self.assertEqual(1, after_eof["tcp"]["connect_count"])
        self.assertFalse(after_eof["tcp"]["connected"])
        self.assertEqual(1, after_eof["tcp"]["disconnect_count"])

        # Frame receipt accounting in _remember
        client._remember({"PatrolDevice": {"Type": 1002, "Command": 6, "Items": {}}})
        self.assertEqual(1, client.comm_snapshot()["tcp"]["received_frame_count"])
        self.assertIsNotNone(client.comm_snapshot()["tcp"]["last_frame_age_ms"])

        # Passive UDP accounting (idle -> active -> error -> active)
        fake_udp = Mock()
        with patch.object(protocol.socket, "socket", return_value=fake_udp):
            client.send_velocity(25, {"X": 0.0, "Y": 0.0, "Yaw": 0.0})
            snap_ok = client.comm_snapshot()
            self.assertEqual("active", snap_ok["udp"]["status"])
            self.assertEqual(1, snap_ok["udp"]["send_count"])
            self.assertEqual(0, snap_ok["udp"]["error_count"])
            self.assertIsNone(snap_ok["udp"]["last_error"])

            fake_udp.sendto.side_effect = OSError("network unreachable")
            with self.assertRaises(OSError):
                client.send_velocity(25, {"X": 0.0, "Y": 0.0, "Yaw": 0.0})
            snap_err = client.comm_snapshot()
            self.assertEqual("error", snap_err["udp"]["status"])
            self.assertEqual(1, snap_err["udp"]["error_count"])
            self.assertEqual("network unreachable", snap_err["udp"]["last_error"])

            fake_udp.sendto.side_effect = None
            client.send_velocity(25, {"X": 0.0, "Y": 0.0, "Yaw": 0.0})
            snap_recovered = client.comm_snapshot()
            self.assertEqual("active", snap_recovered["udp"]["status"])
            self.assertEqual(2, snap_recovered["udp"]["send_count"])
            self.assertIsNone(snap_recovered["udp"]["last_error"])


class CommStatusAggregationTests(unittest.TestCase):
    def test_summarize_dds_and_core_bridge_states(self):
        healthy_dds = summarize_dds_robot(
            {
                "motion_info": {"robot_topic": "/MOTION_INFO", "publisher_count": 1, "sample_age_s": 0.2},
                "imu": {"robot_topic": "/IMU", "publisher_count": 1, "sample_age_s": 5.0},
            },
            stale_after_s=3.0,
        )
        self.assertEqual("healthy", healthy_dds["status"])
        self.assertEqual(1, healthy_dds["fresh_streams"])
        self.assertEqual(1, healthy_dds["stale_streams"])
        self.assertEqual(200.0, healthy_dds["last_rx_age_ms"])

        stale_dds = summarize_dds_robot(
            {"imu": {"robot_topic": "/IMU", "publisher_count": 1, "sample_age_s": 4.5}},
            stale_after_s=3.0,
        )
        self.assertEqual("stale", stale_dds["status"])

        waiting_dds = summarize_dds_robot(
            {"imu": {"robot_topic": "/IMU", "publisher_count": 1, "sample_age_s": None}},
        )
        self.assertEqual("waiting", waiting_dds["status"])

        no_pub_dds = summarize_dds_robot(
            {"imu": {"robot_topic": "/IMU", "publisher_count": 0, "sample_age_s": None}},
        )
        self.assertEqual("no_publisher", no_pub_dds["status"])
        self.assertEqual("unavailable", summarize_dds_robot({})["status"])

        self.assertEqual("healthy", summarize_core_bridge({})["status"])
        self.assertEqual(
            "degraded",
            summarize_core_bridge({"/lynx_m20/state": "publish_failed"})["status"],
        )
        self.assertEqual(
            "worker_exited",
            summarize_core_bridge({"/lynx_m20/state": "worker_exited"})["status"],
        )
        self.assertEqual("unavailable", summarize_core_bridge(None)["status"])

    def test_overall_status_and_flat_canvas_payload(self):
        native_ok = {
            "host": "10.21.31.103",
            "tcp_port": 30001,
            "udp_port": 30000,
            "tcp": {
                "status": "healthy",
                "connected": True,
                "success_count": 12,
                "failure_count": 0,
                "timeout_count": 0,
                "consecutive_failures": 0,
                "disconnect_count": 0,
                "received_frame_count": 20,
                "last_response_ms": 8.4,
                "last_success_age_ms": 120.0,
                "last_error": None,
            },
            "udp": {"status": "idle", "send_count": 0, "error_count": 0, "last_error": None},
        }
        fresh_streams = {
            "motion_info": {"robot_topic": "/MOTION_INFO", "publisher_count": 1, "sample_age_s": 0.1},
        }

        # Healthy TCP + idle UDP + fresh DDS + healthy CoreBridge -> healthy
        snap = summarize_comm_status(native_ok, fresh_streams, {})
        self.assertEqual("healthy", snap["status"])
        self.assertEqual([], snap["degraded_links"])

        canvas = format_canvas_payload(snap)
        self.assertNotIn("topic_out", canvas)
        self.assertEqual("healthy", canvas["status"])
        self.assertEqual("none", canvas["degraded_links"])
        self.assertEqual("10.21.31.103:30001", canvas["tcp_endpoint"])
        self.assertTrue(all(not isinstance(val, (dict, list)) for val in canvas.values()))

        # Healthy TCP + stale DDS -> degraded
        stale_streams = {
            "motion_info": {"robot_topic": "/MOTION_INFO", "publisher_count": 1, "sample_age_s": 8.0},
        }
        degraded = summarize_comm_status(native_ok, stale_streams, {})
        self.assertEqual("degraded", degraded["status"])
        self.assertEqual(["dds_robot"], degraded["degraded_links"])
        self.assertEqual("dds_robot", format_canvas_payload(degraded)["degraded_links"])

        # CoreBridge worker exit overrides to failed
        exited = summarize_comm_status(native_ok, fresh_streams, {"/a": "worker_exited"})
        self.assertEqual("failed", exited["status"])
        self.assertIn("core_bridge", exited["degraded_links"])

        # Both links failed -> failed
        native_failed = {
            **native_ok,
            "tcp": {**native_ok["tcp"], "status": "failed", "connected": False},
        }
        failed = summarize_comm_status(native_failed, {"imu": {"robot_topic": "/IMU", "publisher_count": 0, "sample_age_s": None}}, {})
        self.assertEqual("failed", failed["status"])
        self.assertEqual(["tcp", "dds_robot"], failed["degraded_links"])

        # Waiting initial state
        native_waiting = {
            **native_ok,
            "tcp": {**native_ok["tcp"], "status": "waiting", "connected": False},
        }
        waiting = summarize_comm_status(
            native_waiting,
            {"imu": {"robot_topic": "/IMU", "publisher_count": 1, "sample_age_s": None}},
            {},
        )
        self.assertEqual("waiting", waiting["status"])


class CommStatusPluginTests(unittest.TestCase):
    def test_plugin_lifecycle_core_bridge_contract_and_unlocked_graph_queries(self):
        now = {"t": 100.0}
        native = protocol.BasicServerClient({})
        nodes_lock = threading.Lock()
        core = Mock(spec_set=["create_publisher", "start", "errors"])
        core.errors.return_value = {}
        robot = Mock(spec_set=["create_timer", "destroy_timer", "get_publishers_info_by_topic"])

        nodes = SimpleNamespace(
            native=native,
            core=core,
            robot=robot,
            lock=nodes_lock,
            streams={"motion_info": {"robot_topic": "/MOTION_INFO"}},
            _received_at={"motion_info": 99.8},
            is_pro=False,
        )

        plugin = M20CommStatusPlugin(nodes, {}, "host", monotonic=lambda: now["t"])
        locks_held_during_graph_query = []

        def check_unlocked(topic):
            locks_held_during_graph_query.append(
                (plugin._lock.locked(), nodes_lock.locked(), topic)
            )
            return [object()]

        robot.get_publishers_info_by_topic.side_effect = check_unlocked

        std_msgs = types.ModuleType("std_msgs.msg")
        std_msgs.String = FakeString
        rclpy_clock = types.ModuleType("rclpy.clock")
        rclpy_clock.Clock = FakeClock
        rclpy_clock.ClockType = FakeClockType

        with patch.dict(sys.modules, {"std_msgs.msg": std_msgs, "rclpy.clock": rclpy_clock}):
            plugin.prepare_publisher()
            core.create_publisher.assert_called_once_with(FakeString, "/host/lynx_m20/comm_status", 10)
            plugin.start()
            period, tick = robot.create_timer.call_args.args
            self.assertEqual(1.0, period)
            self.assertEqual(FakeClockType.STEADY_TIME, robot.create_timer.call_args.kwargs["clock"].clock_type)

            bundle = DriverBundle([plugin])
            tool_def, = bundle.get_all_tools()
            self.assertEqual("comm_status", tool_def["name"])
            self.assertEqual("sensor", tool_def["type"])
            topic_out = [{"topic": "/host/lynx_m20/comm_status", "format": "data/json"}]
            self.assertEqual(topic_out, tool_def["topic_out"])

            # Idle info returns ready and does not publish on timer tick
            idle_info = bundle.dispatch("comm_status", {"action": "info"})
            self.assertEqual("ready", idle_info["state"])
            self.assertEqual("degraded", idle_info["comm_status"])
            self.assertEqual("healthy", idle_info["dds_robot_status"])
            self.assertEqual([(False, False, "/MOTION_INFO")], locks_held_during_graph_query)

            publisher = core.create_publisher.return_value
            tick()
            publisher.publish.assert_not_called()

            # Start publishes flat Canvas JSON on timer ticks
            started = bundle.dispatch("comm_status", {"action": "start"})
            self.assertEqual("running", started["state"])
            self.assertEqual(topic_out, started["topic_out"])
            tick()
            publisher.publish.assert_called_once()
            published_payload = json.loads(publisher.publish.call_args.args[0].data)
            self.assertEqual("degraded", published_payload["status"])
            self.assertEqual("healthy", published_payload["dds_robot_status"])
            self.assertNotIn("topic_out", published_payload)
            self.assertEqual(1, bundle.dispatch("comm_status", {"action": "info"})["published_messages"])

            # Publish error is recorded cleanly and clears on subsequent success
            publisher.publish.side_effect = RuntimeError("bridge queue error")
            tick()
            self.assertEqual(
                "RuntimeError",
                bundle.dispatch("comm_status", {"action": "info"})["last_publish_error"],
            )
            publisher.publish.side_effect = None
            tick()
            self.assertIsNone(bundle.dispatch("comm_status", {"action": "info"})["last_publish_error"])

            # MCP stop halts publication without closing native client or core bridge
            self.assertEqual({"state": "idle"}, bundle.dispatch("comm_status", {"action": "stop"}))
            count_before = publisher.publish.call_count
            tick()
            self.assertEqual(count_before, publisher.publish.call_count)
            self.assertEqual("healthy", bundle.dispatch("comm_status", {"action": "query"})["dds_robot"]["status"])

            # Unknown action raises ValueError
            with self.assertRaises(ValueError):
                plugin.dispatch("reset", {})

            # Bundle shutdown destroys only its own timer and blocks restart
            plugin.stop()
            robot.destroy_timer.assert_called_once()
            self.assertEqual("error", plugin.dispatch("start", {})["state"])
            self.assertEqual("closed", plugin.dispatch("info", {})["state"])

    def test_build_plugins_registration_and_config_validation(self):
        std_msgs = types.ModuleType("std_msgs.msg")
        std_msgs.String = FakeString

        # Default enabled registers comm_status before core.start()
        nodes = Mock(is_pro=False)
        nodes.core = Mock(spec_set=["create_publisher", "start", "errors"])
        nodes.robot = Mock()
        ros2 = SimpleNamespace(executor_robot=Mock())
        with (
            patch.dict(sys.modules, {"std_msgs.msg": std_msgs}),
            patch.object(m20_device, "M20Nodes", return_value=nodes),
        ):
            plugins = m20_device.build_plugins({"battery": {"enabled": False}}, "host", ros2)
        comm_plugins = [p for p in plugins if isinstance(p, M20CommStatusPlugin)]
        self.assertEqual(1, len(comm_plugins))
        self.assertEqual(["create_publisher", "start"], [call[0] for call in nodes.core.method_calls])

        # comm_status.enabled=False omits plugin cleanly
        nodes2 = Mock(is_pro=False)
        nodes2.core = Mock(spec_set=["create_publisher", "start", "errors"])
        with (
            patch.dict(sys.modules, {"std_msgs.msg": std_msgs}),
            patch.object(m20_device, "M20Nodes", return_value=nodes2),
        ):
            plugins2 = m20_device.build_plugins(
                {"battery": {"enabled": False}, "comm_status": {"enabled": False}},
                "host",
                SimpleNamespace(executor_robot=Mock()),
            )
        self.assertEqual([], [p for p in plugins2 if isinstance(p, M20CommStatusPlugin)])

        # Non-mapping or invalid numeric settings fail closed
        nodes3 = Mock(is_pro=False)
        with patch.object(m20_device, "M20Nodes", return_value=nodes3):
            with self.assertRaisesRegex(ValueError, "comm_status config must be a mapping"):
                m20_device.build_plugins(
                    {"battery": {"enabled": False}, "comm_status": "bad"},
                    "host",
                    SimpleNamespace(executor_robot=Mock()),
                )
        nodes3.close.assert_called_once_with(stop_motion=False)

        for bad_cfg in (
            {"comm_status": {"stale_after_s": 0}},
            {"comm_status": {"stale_after_s": True}},
            {"comm_status": {"stale_after_s": float("nan")}},
            {"comm_status": {"publish_interval_s": 0}},
            {"comm_status": {"publish_interval_s": 61}},
            {"comm_status": {"publish_interval_s": False}},
        ):
            with self.subTest(bad_cfg=bad_cfg):
                with self.assertRaises(ValueError):
                    M20CommStatusPlugin(nodes, bad_cfg, "host")


if __name__ == "__main__":
    unittest.main()
