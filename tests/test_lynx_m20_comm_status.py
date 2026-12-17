"""Offline unit and runtime tests for unified Lynx M20 comm_status card."""

from __future__ import annotations

import json
import sys
import tempfile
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
    M20CommStatusPlugin,
    NetworkRateTracker,
    format_canvas_payload,
    read_network_snapshot,
    summarize_comm_status,
)


class FakeString:
    def __init__(self, data: str = ""):
        self.data = data


class FakeClockType:
    STEADY_TIME = "STEADY_TIME"


class FakeClock:
    def __init__(self, clock_type=None):
        self.clock_type = clock_type


class CommStatusTests(unittest.TestCase):
    def test_basic_server_tcp_heartbeat_eof_and_udp_accounting(self):
        with self.assertRaises(ConnectionError):
            protocol.StreamDecoder().feed(b"")

        client = protocol.BasicServerClient({})
        self.assertEqual(("waiting", "idle"), (client.comm_snapshot(10.0)["tcp"]["status"], client.comm_snapshot(10.0)["udp"]["status"]))

        first, second, recovered = Mock(), Mock(), Mock()
        with (
            patch.object(protocol.socket, "create_connection", side_effect=[first, second, recovered]),
            patch.object(protocol.time, "monotonic", return_value=10.0) as clock,
        ):
            def respond(_size):
                clock.return_value += 0.025
                return protocol.encode_frame(1, 100, 100)

            first.recv.side_effect = respond
            client._heartbeat_once()
            ok = client.comm_snapshot(10.125)["tcp"]
            self.assertEqual("healthy", ok["status"])
            self.assertEqual(25.0, ok["last_response_ms"])
            self.assertEqual(100.0, ok["last_success_age_ms"])
            self.assertEqual(1, ok["success_count"])

            clock.return_value = 11.0
            first.recv.side_effect = TimeoutError("timeout")
            client._heartbeat_once()
            clock.return_value = 12.0
            second.recv.side_effect = OSError("reset")
            client._heartbeat_once()
            err = client.comm_snapshot()["tcp"]
            self.assertEqual("failed", err["status"])
            self.assertEqual(2, err["failure_count"])
            self.assertEqual(1, err["timeout_count"])
            self.assertEqual(2, err["consecutive_failures"])
            self.assertEqual(1000, err["failure_age_ms"])
            self.assertEqual("reset", err["last_failure"])
            self.assertEqual(33.3, err["success_pct_60s"])
            self.assertEqual(25, err["avg_response_ms_60s"])
            first.close.assert_called_once()
            second.close.assert_called_once()

            clock.return_value = 20.0
            recovered.recv.return_value = protocol.encode_frame(4, 100, 100)
            client._heartbeat_once()
            current = client.comm_snapshot(20.05)["tcp"]
            self.assertEqual("healthy", current["status"])
            self.assertEqual(4, current["attempts_60s"])
            self.assertEqual(50, current["success_pct_60s"])
            self.assertEqual(12.5, current["avg_response_ms_60s"])
            self.assertEqual(25, current["max_response_ms_60s"])
            self.assertEqual(9000, current["last_recovery_ms"])
            self.assertIsNone(current["failure_age_ms"])
            self.assertIsNone(current["last_error"])
            self.assertEqual("reset", current["last_failure"])
            self.assertEqual(err["last_failure_unix_ms"], current["last_failure_unix_ms"])
            self.assertEqual("stale", client.comm_snapshot(26.0)["tcp"]["status"])
            self.assertEqual(1, client.comm_snapshot(72.0)["tcp"]["attempts_60s"])
            expired = client.comm_snapshot(80.0)["tcp"]
            self.assertEqual(0, expired["attempts_60s"])
            self.assertIsNone(expired["success_pct_60s"])
            self.assertIsNone(expired["avg_response_ms_60s"])
            self.assertEqual(2, expired["success_count"])

        fake_udp = Mock()
        with patch.object(protocol.socket, "socket", return_value=fake_udp):
            client.send_velocity(25, {"X": 0.0, "Y": 0.0, "Yaw": 0.0})
            self.assertEqual("active", client.comm_snapshot()["udp"]["status"])
            later = client.comm_snapshot(client._udp_ok_at + 3.0)["udp"]
            self.assertEqual("idle", later["status"])
            self.assertEqual(3000, later["last_send_age_ms"])
            fake_udp.sendto.side_effect = OSError("unreachable")
            with self.assertRaises(OSError):
                client.send_velocity(25, {"X": 0.0, "Y": 0.0, "Yaw": 0.0})
            self.assertEqual(("error", 1), (client.comm_snapshot()["udp"]["status"], client.comm_snapshot()["udp"]["error_count"]))
            fake_udp.sendto.side_effect = None
            client.send_velocity(25, {"X": 0.0, "Y": 0.0, "Yaw": 0.0})
            self.assertEqual(("active", 2, None), (client.comm_snapshot()["udp"]["status"], client.comm_snapshot()["udp"]["send_count"], client.comm_snapshot()["udp"]["last_error"]))

        client.close()
        self.assertEqual("stopped", client.comm_snapshot()["tcp"]["status"])
        self.assertEqual("disabled", protocol.BasicServerClient({"basic_server": {"enabled": False}}).comm_snapshot()["tcp"]["status"])

    def test_query_disconnect_invalidates_health_until_new_heartbeat(self):
        client = protocol.BasicServerClient({})
        old, new = Mock(), Mock()
        old.recv.side_effect = [protocol.encode_frame(1, 100, 100), b""]
        new.recv.side_effect = [
            protocol.encode_frame(3, 1002, 5), protocol.encode_frame(4, 100, 100)
        ]
        with patch.object(protocol.socket, "create_connection", side_effect=[old, new]):
            client._heartbeat_once()
            with self.assertRaises(ConnectionError):
                client.request(1002, 5)
            comm = client.comm_snapshot()
            self.assertFalse(comm["tcp"]["connected"])
            self.assertEqual(1, comm["tcp"]["disconnect_count"])
            self.assertEqual(0, comm["tcp"]["failure_count"])
            summary = summarize_comm_status(
                {"status": "healthy"}, comm, {"imu": {"sample_age_s": 0.1}}, {}
            )
            self.assertEqual("degraded", summary["status"])
            self.assertEqual(["tcp"], summary["degraded_links"])
            self.assertEqual("failed", format_canvas_payload(summary)["tcp_status"])
            client.request(1002, 5)
            self.assertTrue(client.comm_snapshot()["tcp"]["connected"])
            self.assertNotEqual("healthy", client.comm_snapshot()["tcp"]["status"])
            client._heartbeat_once()
            self.assertEqual("healthy", client.comm_snapshot()["tcp"]["status"])
            new.close.assert_not_called()

    def test_heartbeat_exception_cannot_close_a_replacement_connection(self):
        client = protocol.BasicServerClient({})
        old, new = Mock(), Mock()
        old.recv.return_value = b""
        new.recv.return_value = protocol.encode_frame(2, 1002, 5)
        request = client.request

        def reconnect_before_error_accounting(*args):
            try:
                return request(*args)
            except ConnectionError:
                request(1002, 5)
                raise

        with (
            patch.object(protocol.socket, "create_connection", side_effect=[old, new]),
            patch.object(client, "request", side_effect=reconnect_before_error_accounting),
        ):
            client._heartbeat_once()
        old.close.assert_called_once()
        new.close.assert_not_called()
        tcp = client.comm_snapshot()["tcp"]
        self.assertTrue(tcp["connected"])
        self.assertEqual(1, tcp["disconnect_count"])
        self.assertEqual(0, tcp["success_pct_60s"])
        self.assertIsNone(tcp["max_response_ms_60s"])

    def test_expired_connect_never_uses_nonblocking_mode(self):
        client = protocol.BasicServerClient({})
        expired_tcp = Mock()
        with (
            patch.object(protocol.socket, "create_connection", return_value=expired_tcp),
            patch.object(protocol.time, "monotonic", side_effect=[100.0, 102.0, 102.0]),
            self.assertRaises(TimeoutError),
        ):
            client.request(100, 100)
        self.assertTrue(all(c.args[0] > 0 for c in expired_tcp.settimeout.call_args_list))
        expired_tcp.sendall.assert_not_called()

    def test_dds_names_distinguish_stale_waiting_and_missing_sources(self):
        streams = {
            "imu": {"sample_age_s": 0.2, "publisher_count": 1},
            "gps": {"publisher_count": 0},
            "charge_status": {"sample_age_s": 40, "publisher_count": 1, "retain_last": True},
            "joints": {"sample_age_s": 3, "publisher_count": 1},
            "motion_info": {"publisher_count": 1},
            "lidar": {"publisher_count": None},
        }
        native = {"tcp": {"status": "healthy", "connected": True}}
        snap = summarize_comm_status({"status": "healthy"}, native, streams, {})
        self.assertEqual("degraded", snap["status"])
        self.assertEqual(["dds_robot"], snap["degraded_links"])
        self.assertEqual("unknown", snap["dds_robot"]["streams"]["lidar"]["status"])
        self.assertEqual("last_known", snap["dds_robot"]["streams"]["charge_status"]["status"])
        flat = format_canvas_payload(snap)
        self.assertEqual("joints", flat["dds_robot_stale_names"])
        self.assertEqual("gps", flat["dds_robot_no_publisher_names"])
        self.assertEqual("motion_info", flat["dds_robot_waiting_names"])
        streams["joints"]["sample_age_s"] = 0
        snap = summarize_comm_status({"status": "healthy"}, native, streams, {})
        self.assertEqual("healthy", snap["status"])
        self.assertEqual([], snap["dds_robot"]["stale_names"])

    def test_network_sysfs_routes_rate_tracker_and_disconnect_reset(self):
        with tempfile.TemporaryDirectory() as td:
            root = Path(td)
            sysfs = root / "net"
            for name, state, carrier, idx, rx, tx in (("lo", "unknown", 1, 1, 10, 10), ("eth0", "up", 1, 2, 1000, 2000)):
                d = sysfs / name
                (d / "statistics").mkdir(parents=True)
                (d / "operstate").write_text(state)
                (d / "carrier").write_text(str(carrier))
                (d / "mtu").write_text("1500")
                (d / "ifindex").write_text(str(idx))
                (d / "statistics/rx_bytes").write_text(str(rx))
                (d / "statistics/tx_bytes").write_text(str(tx))
            route = root / "route"
            route.write_text("Iface\tDestination\tGateway\tFlags\tRefCnt\tUse\tMetric\tMask\neth0\t00000000\t011F150A\t0003\t0\t0\t100\t00000000\n")
            inet6 = root / "if_inet6"
            inet6.write_text("fe800000000000000000000000000001 02 40 20 80 eth0\n")

            now = {"t": 100.0}
            tracker = NetworkRateTracker(lambda: read_network_snapshot(sysfs, route, inet6), monotonic=lambda: now["t"])
            first = tracker.snapshot()
            self.assertEqual(("healthy", "eth0", "connected", "10.21.31.1", None, ["fe80::1/64"]),
                             (first["status"], first["primary_interface"], first["link"], first["gateway"], first["rx_mbps"], first["ipv6_addresses"]))

            now["t"] = 101.0
            (sysfs / "eth0/statistics/rx_bytes").write_text(str(1000 + 125_000))
            (sysfs / "eth0/statistics/tx_bytes").write_text(str(2000 + 250_000))
            second = tracker.snapshot()
            self.assertEqual((1.0, 2.0, "126.00 KB"), (second["rx_mbps"], second["tx_mbps"], second["rx_total"]))

            now["t"] = 102.0
            (sysfs / "eth0/operstate").write_text("down")
            (sysfs / "eth0/carrier").write_text("0")
            dropped = tracker.snapshot()
            self.assertEqual(("disconnected", None, None), (dropped["status"], dropped["rx_mbps"], dropped["tx_mbps"]))

        missing = NetworkRateTracker(lambda: read_network_snapshot(Path("/nonexistent/net"), Path("/nonexistent/route"))).snapshot()
        self.assertEqual(("unavailable", False), (missing["status"], missing["available"]))

    def test_unified_aggregation_ros_graph_and_canvas_payload(self):
        net_ok = {"status": "healthy", "primary_interface": "eth0", "link": "connected", "ipv4_address": "10.21.31.104", "gateway": "10.21.31.1", "rx_mbps": 1.2, "tx_mbps": 0.4, "rx_total": "1.20 MB", "tx_total": "400.00 KB"}
        native_ok = {"host": "10.21.31.103", "tcp_port": 30001, "udp_port": 30000, "tcp": {"status": "healthy", "connected": True, "success_count": 5, "failure_count": 0, "timeout_count": 0, "consecutive_failures": 0, "disconnect_count": 0, "last_response_ms": 6.5, "last_success_age_ms": 100.0, "last_error": None}, "udp": {"status": "idle", "send_count": 0, "error_count": 0}}
        dds_ok = {"motion_info": {"robot_topic": "/MOTION_INFO", "publisher_count": 1, "sample_age_s": 0.2}}
        graph = {"topics": [["/IMU", ["sensor_msgs/msg/Imu"]], ["/MOTION_INFO", ["drdds/msg/MotionInfo"]]], "nodes": [["lynx_m20", "/"]]}

        snap = summarize_comm_status(net_ok, native_ok, dds_ok, {}, ros_graph=graph)
        self.assertEqual(("healthy", [], 2, 1), (snap["status"], snap["degraded_links"], snap["dds_robot"]["ros_topic_count"], snap["dds_robot"]["ros_node_count"]))
        canvas = format_canvas_payload(snap)
        self.assertNotIn("topic_out", canvas)
        self.assertEqual(("healthy", "none", "eth0", "10.21.31.103:30001", 2, 1),
                         (canvas["status"], canvas["degraded_links"], canvas["interface"], canvas["tcp_endpoint"], canvas["ros_topic_count"], canvas["ros_node_count"]))
        self.assertTrue(all(not isinstance(v, (dict, list)) for v in canvas.values()))

        self.assertEqual(["network"], summarize_comm_status({**net_ok, "status": "disconnected"}, native_ok, dds_ok, {})["degraded_links"])
        self.assertEqual("degraded", summarize_comm_status(net_ok, native_ok, {"imu": {"robot_topic": "/IMU", "publisher_count": 1, "sample_age_s": 9.0}}, {})["status"])
        self.assertEqual("failed", summarize_comm_status(net_ok, native_ok, dds_ok, {"/s": "worker_exited"})["status"])

    def test_plugin_lifecycle_unlocked_queries_and_build_registration(self):
        native = protocol.BasicServerClient({})
        nlock = threading.Lock()
        core = Mock(spec_set=["create_publisher", "start", "errors"])
        core.errors.return_value = {}
        robot = Mock(spec_set=["create_timer", "destroy_timer", "get_publishers_info_by_topic",
                               "get_topic_names_and_types", "get_node_names_and_namespaces"])
        robot.get_topic_names_and_types.return_value = [("/IMU", ["sensor_msgs/msg/Imu"])]
        robot.get_node_names_and_namespaces.return_value = [("m20_robot", "/")]
        nodes = SimpleNamespace(native=native, core=core, robot=robot, lock=nlock, streams={"imu": {"robot_topic": "/IMU"}}, _received_at={"imu": 49.9}, is_pro=False)

        fake_net = lambda: {"scope": "driver_network_namespace", "available": True, "interfaces": {"eth0": {"operstate": "up", "carrier": 1, "ifindex": 2, "rx_bytes": 1000, "tx_bytes": 500, "ipv4_address": "10.21.31.104", "ipv6_addresses": []}}, "default_ipv4_routes": [{"interface": "eth0", "gateway": "10.21.31.1", "metric": 100}]}
        plugin = M20CommStatusPlugin(nodes, {}, "host", monotonic=lambda: 50.0, network_reader=fake_net)
        lock_checks = []
        robot.get_publishers_info_by_topic.side_effect = lambda _t: (lock_checks.append((plugin._lock.locked(), nlock.locked())), [object()])[1]

        std_msgs = types.ModuleType("std_msgs.msg")
        std_msgs.String = FakeString
        rclpy_clock = types.ModuleType("rclpy.clock")
        rclpy_clock.Clock, rclpy_clock.ClockType = FakeClock, FakeClockType

        with patch.dict(sys.modules, {"std_msgs.msg": std_msgs, "rclpy.clock": rclpy_clock}):
            plugin.prepare_publisher()
            plugin.start()
            period, tick = robot.create_timer.call_args.args
            self.assertEqual((1.0, FakeClockType.STEADY_TIME), (period, robot.create_timer.call_args.kwargs["clock"].clock_type))

            bundle = DriverBundle([plugin])
            info = bundle.dispatch("comm_status", {"action": "info"})
            self.assertEqual(("ready", 1, 1), (info["state"], info["ros_topic_count"], info["ros_node_count"]))
            self.assertEqual([(False, False)], lock_checks)
            self.assertIsNone(plugin._query_net._prev)

            pub = core.create_publisher.return_value
            tick()
            pub.publish.assert_not_called()

            self.assertEqual("running", bundle.dispatch("comm_status", {"action": "start"})["state"])
            tick()
            payload = json.loads(pub.publish.call_args.args[0].data)
            self.assertEqual(("eth0", "healthy", 1, 1), (payload["interface"], payload["dds_robot_status"], payload["ros_topic_count"], payload["ros_node_count"]))
            self.assertNotIn("topic_out", payload)
            self.assertEqual(0, payload["heartbeat_attempts_60s"])
            self.assertIsNone(payload["heartbeat_success_pct_60s"])
            self.assertEqual("none", payload["dds_robot_stale_names"])
            self.assertEqual([], info["dds_robot_stale_names"])

            pub.publish.side_effect = RuntimeError("bridge err")
            tick()
            self.assertEqual("RuntimeError", bundle.dispatch("comm_status", {"action": "info"})["last_publish_error"])
            pub.publish.side_effect = None
            tick()
            self.assertIsNone(bundle.dispatch("comm_status", {"action": "info"})["last_publish_error"])

            self.assertEqual({"state": "idle"}, bundle.dispatch("comm_status", {"action": "stop"}))
            q = bundle.dispatch("comm_status", {"action": "query"})
            self.assertIn("eth0", q["network"]["interfaces"])
            self.assertEqual([["/IMU", ["sensor_msgs/msg/Imu"]]], q["dds_robot"]["topics"])

            with self.assertRaises(ValueError):
                plugin.dispatch("invalid", {})
            plugin.stop()
            robot.destroy_timer.assert_called_once()
            self.assertEqual("error", plugin.dispatch("start", {})["state"])

        nodes_reg = Mock(is_pro=False)
        nodes_reg.core = Mock(spec_set=["create_publisher", "start", "errors"])
        with patch.dict(sys.modules, {"std_msgs.msg": std_msgs}), patch.object(m20_device, "M20Nodes", return_value=nodes_reg):
            plugins = m20_device.build_plugins({"battery": {"enabled": False}}, "host", SimpleNamespace(executor_robot=Mock()))
        self.assertEqual(["create_publisher", "start"], [c[0] for c in nodes_reg.core.method_calls])
        self.assertEqual(1, sum(isinstance(p, M20CommStatusPlugin) for p in plugins))

        with patch.dict(sys.modules, {"std_msgs.msg": std_msgs}), patch.object(m20_device, "M20Nodes", return_value=Mock(is_pro=False)):
            self.assertEqual(0, sum(isinstance(p, M20CommStatusPlugin) for p in m20_device.build_plugins(
                {"battery": {"enabled": False}, "comm_status": {"enabled": False}}, "host", SimpleNamespace(executor_robot=Mock()))))

        for bad in ({"comm_status": {"stale_after_s": 0}}, {"comm_status": "bad"}):
            with self.assertRaises(ValueError):
                M20CommStatusPlugin(nodes, bad, "host")


if __name__ == "__main__":
    unittest.main()
