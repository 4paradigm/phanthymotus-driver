"""Exercise the real Q1 info paths without ROS, DDS, audio or a robot."""
import io
import importlib.util
import json
import sys
import time
import unittest
from pathlib import Path
from types import SimpleNamespace as NS
from unittest.mock import Mock, patch

import yaml

Q1 = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(Q1.parents[1]))
sys.path.insert(0, str(Q1))

from common.vendor_runtime import DriverBundle, make_handler
from mic import Capture, STALL_TIMEOUT_S


class DriverHealthTest(unittest.TestCase):
    def setUp(self):
        modules = {"rclpy.node": NS(Node=Mock()), "rclpy.qos": NS(QoSProfile=Mock(), ReliabilityPolicy=Mock()),
                   "std_msgs.msg": NS(String=Mock()), "audio_msgs.msg": NS(AudioChunk=Mock())}
        spec = importlib.util.spec_from_file_location("q1_health_entry", Q1 / "main.py")
        entry = importlib.util.module_from_spec(spec)
        self.link = Mock()
        self.link.state.return_value = "ready"
        self.link.battery.return_value = None
        ctx = Mock()
        ctx.Pipe.return_value = (Mock(), Mock())
        ctx.Process.return_value.pid = None
        with patch.dict(sys.modules, modules):
            spec.loader.exec_module(entry)
            with patch("battery.Node"), patch("multiprocessing.get_context", return_value=ctx), \
                    patch.object(entry, "VendorLink", return_value=self.link):
                self.bundle = DriverBundle(entry.build_plugins({"ros": {"robot_domain_id": 93}}, "test", Mock()))
        self.card = next(p for p in self.bundle.plugins if isinstance(p, entry.DriverHealthCard))

    def status(self):
        return self.bundle.dispatch("driver_health", {"action": "status"})

    def live(self):
        now = time.monotonic()
        sec, ns = divmod(time.time_ns(), 10**9)
        self.link.battery.return_value = (now, {"percentage": 82})
        self.card.joints.sample = (now, {
            "stamp_valid": True, "stamp": {"sec": sec, "nanosec": ns},
            "joints": [{}] * 22, "_attitude": {"received": now, "quat": [1, 0, 0, 0]},
        })
        self.card.loco_state.latest_odom = {"stamp_ms": time.time_ns() // 10**6}
        self.card.loco_state.latest_motion = dict(self.card.loco_state.latest_odom)

    def test_manifest_and_passive_lifecycle(self):
        manifest = yaml.safe_load((Q1 / "driver.yaml").read_text(encoding="utf-8"))
        tools = self.bundle.get_all_tools()
        self.assertCountEqual([(t["name"], t["type"]) for t in tools],
                              [(t["name"], t["type"]) for t in manifest["cards"]])
        tool = next(t for t in tools if t["name"] == "driver_health")
        self.assertTrue(tool["readOnly"])
        self.assertEqual(tool["inputSchema"]["properties"]["action"]["enum"], ["status"])
        with patch("mic.Popen") as spawn:
            self.card.start()
            self.assertEqual(self.bundle.dispatch("driver_health", {"action": "start"}), {"state": "ready"})
            self.assertEqual(self.bundle.dispatch("driver_health", {"action": "info"}), {"state": "ready"})
            self.assertEqual(self.bundle.dispatch("driver_health", {"action": "stop"}), {"state": "idle"})
            self.assertIsNone(self.bundle.dispatch("driver_health", {"action": "unknown"}))
            self.live()
            report = self.status()
            direct = self.bundle.dispatch("driver_health", {})
            self.card.stop()
            spawn.assert_not_called()
        self.assertEqual(report["state"], "ok")
        self.assertEqual(direct["state"], "ok")
        self.assertEqual(report["checks"]["mic"]["state"], "idle")
        self.assertNotIn("quat", json.dumps(report, allow_nan=False))
        self.assertFalse(self.card.mic.closed)
        self.assertEqual(self.link.battery.call_count, 2)
        self.link.request.assert_not_called()
        self.link.start.assert_not_called()
        self.link.close.assert_not_called()
        self.card.joints.reader.start.assert_not_called()

    def test_mcp_http_lifecycle_and_status(self):
        handler_cls = make_handler(lambda: self.bundle, "primebot-q1-device-bundle", "primebot-q1-driver")

        def rpc(method, params=None):
            body = json.dumps({"jsonrpc": "2.0", "id": 1, "method": method, "params": params or {}}).encode()
            handler = handler_cls.__new__(handler_cls)
            handler.path = "/mcp"
            handler.headers = {"Content-Length": str(len(body))}
            handler.rfile = io.BytesIO(body)
            reply = {}
            handler.send_json = lambda status, payload: reply.update(status=status, payload=payload)
            handler.do_POST()
            return reply["status"], reply["payload"]

        status, listed = rpc("tools/list")
        self.assertEqual(status, 200)
        self.assertIn("driver_health", [t["name"] for t in listed["result"]["tools"]])
        for action, expected in (("start", "ready"), ("info", "ready"), ("stop", "idle")):
            status, resp = rpc("tools/call", {"name": "driver_health", "arguments": {"action": action}})
            self.assertEqual(status, 200)
            self.assertEqual(json.loads(resp["result"]["content"][0]["text"]), {"state": expected})
        self.live()
        status, resp = rpc("tools/call", {"name": "driver_health", "arguments": {"action": "status"}})
        self.assertEqual(status, 200)
        self.assertEqual(json.loads(resp["result"]["content"][0]["text"])["state"], "ok")
        status, bad = rpc("tools/call", {"name": "driver_health", "arguments": {"action": "bogus"}})
        self.assertEqual(status, 200)
        self.assertEqual(bad["error"]["code"], -32601)

    def test_startup_and_recovery(self):
        self.link.state.return_value = "initializing"
        report = self.status()
        self.assertEqual(report["state"], "waiting")
        self.assertEqual(report["checks"]["imu"]["state"], "unknown")
        for key in ("battery", "joints", "odom", "motion"):
            self.assertEqual(report["checks"][key]["state"], "waiting")
        self.live()
        self.link.state.return_value = "idle"
        idle_report = self.status()
        self.assertEqual(idle_report["state"], "degraded")
        self.assertIn("重连", idle_report["checks"]["link"]["hint"])
        self.link.state.return_value = "ready"
        self.assertEqual(self.status()["state"], "ok")

    def test_independent_stale_streams(self):
        self.live()
        self.link.battery.return_value = (time.monotonic() - 7, {})
        self.card.loco_state.latest_motion["stamp_ms"] -= 900
        self.card.joints.sample[1]["_attitude"]["received"] -= 2
        report = self.status()
        self.assertEqual(report["state"], "degraded")
        checks = report["checks"]
        for key in ("battery", "motion", "imu"):
            self.assertEqual(checks[key]["state"], "stale")
        self.assertEqual(checks["odom"]["state"], "live")
        self.assertEqual(checks["joints"]["state"], "live")
        self.assertGreaterEqual(checks["battery"]["age_s"], 7)

    def test_joint_receipt_vs_source_time(self):
        for skew, hint in ((-10, "偏旧"), (10, "超前"), (None, "有效")):
            with self.subTest(skew=skew):
                self.live()
                data = self.card.joints.sample[1]
                data["stamp_valid"] = skew is not None
                data["stamp"]["sec"] += skew or 0
                checks = self.status()["checks"]
                self.assertEqual(checks["joints"]["state"], "stale")
                self.assertIn(hint, checks["joints"]["hint"])
                self.assertEqual(checks["imu"]["state"], "unknown")
        self.live()
        self.card.joints.sample = (time.monotonic() - 2, self.card.joints.sample[1])
        self.assertIsNone(self.status()["checks"]["joints"]["source_age_s"])

    def test_paused_publishers_do_not_reuse_live_samples_or_restart(self):
        self.live()
        for name in ("battery", "joints", "loco_state"):
            self.bundle.dispatch(name, {"action": "stop"})
        report = self.status()
        self.assertEqual(report["state"], "partial")
        for key in ("battery", "joints", "imu", "odom", "motion"):
            self.assertEqual(report["checks"][key]["state"], "paused")
        self.assertFalse(self.card.loco_state.active or self.card.joints.enabled or self.card.battery.active)
        # A crashed joint reader must still surface as degraded even while publishing is paused.
        self.card.joints.error = "Joint reader exited"
        errored = self.status()
        self.assertEqual(errored["state"], "degraded")
        self.assertEqual(errored["checks"]["joints"]["state"], "error")
        self.assertEqual(errored["checks"]["imu"]["state"], "unknown")
        self.assertIn("hint", errored["checks"]["imu"])

    def test_mixed_summary_priority_and_waiting_imu(self):
        self.live()
        self.card.joints.sample[1]["_attitude"] = None
        report = self.status()
        self.assertEqual(report["state"], "waiting")
        self.assertEqual(report["checks"]["imu"]["state"], "waiting")
        self.live()
        self.bundle.dispatch("battery", {"action": "stop"})
        self.card.loco_state.latest_odom = None
        self.assertEqual(self.status()["state"], "waiting")
        self.card.loco_state.latest_odom = {"stamp_ms": time.time_ns() // 10**6 - 900}
        self.assertEqual(self.status()["state"], "degraded")

    def test_audio_starting_running_and_stall(self):
        self.live()
        capture = self.card.mic.capture = Capture(Mock())
        self.assertEqual(self.status()["state"], "waiting")
        capture.chunks = 1
        capture.last_chunk_at = time.monotonic()
        self.assertEqual(self.status()["state"], "ok")
        capture.last_chunk_at -= STALL_TIMEOUT_S + 1
        stalled = self.status()
        self.assertEqual(stalled["checks"]["mic"]["state"], "error")
        self.assertIn("stop", stalled["checks"]["mic"]["hint"])
        self.card.mic.capture = None
        self.card.mic.start_error = "Configure Q1_MIC_PULSE_SERVER"
        self.assertEqual(self.status()["state"], "degraded")
        self.bundle.dispatch("mic", {"action": "stop"})
        self.assertEqual(self.status()["state"], "ok")

    def test_failed_read_is_isolated_and_raw_errors_are_private(self):
        self.live()
        self.link.battery.side_effect = RuntimeError("private details")
        self.card.joints.error = self.card.mic.start_error = "private details"
        report = self.status()
        self.assertEqual(report["state"], "degraded")
        self.assertNotIn("private", json.dumps(report))
        for key in ("joints", "battery", "mic"):
            self.assertEqual(report["checks"][key]["state"], "error")
        self.assertEqual(report["checks"]["odom"]["state"], "live")

    def test_unknown_link_state_and_failed_skeleton_query(self):
        self.live()
        self.link.state.return_value = "unexpected"
        self.assertEqual(self.status()["state"], "degraded")
        with patch.object(self.card.joints, "dispatch", side_effect=RuntimeError):
            checks = self.status()["checks"]
        self.assertEqual(checks["joints"]["state"], "error")
        self.assertEqual(checks["imu"]["state"], "unknown")
        self.assertIn("hint", checks["imu"])


if __name__ == "__main__":
    unittest.main()
