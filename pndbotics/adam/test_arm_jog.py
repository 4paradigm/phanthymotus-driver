"""Offline tests and a loopback-only MCP demo for the Adam Pro jog card."""

from dataclasses import replace
import json
import math
import os
import threading
import unittest
from unittest.mock import patch
from urllib.request import Request, urlopen

from arm_jog import ArmJogPlugin, CARD, MockJogDDS, PERIOD_S, PROTOCOL, SPEED_RAD_S


def adam_joint_definitions():
    from device import ADAM_PRO_JOINTS, ARM_JOINT_CONTROLS

    return ADAM_PRO_JOINTS, ARM_JOINT_CONTROLS


class RecordingMockDDS(MockJogDDS):
    def __init__(self):
        super().__init__([0.0] * 31)
        self.writes = []
        self.freeze = self.stuck = self.repeat_sample = False
        self.feedback_fields = {}
        self.fail_write = False

    def sample(self, now, dt):
        if self.freeze:
            return self.feedback
        previous = self.feedback
        sample = super().sample(now, 0.0 if self.stuck else dt)
        if self.repeat_sample:
            sample = replace(sample, sequence=previous.sequence)
        self.feedback = replace(sample, **self.feedback_fields)
        return self.feedback

    def write(self, owner, positions):
        if self.fail_write:
            return False
        written = super().write(owner, positions)
        if written:
            self.writes.append(positions)
        return written


class ArmJogTests(unittest.TestCase):
    def setUp(self):
        self.now = 0.0
        self.dds = RecordingMockDDS()
        self.plugin = self.make_plugin(self.dds)
        self.token = None
        self.tick()

    def make_plugin(self, dds):
        patcher = patch("arm_jog.threading.Thread", autospec=True)
        plugin = ArmJogPlugin({}, *adam_joint_definitions(), mock=dds, clock=lambda: self.now)
        with patcher:
            plugin.start()
        self.addCleanup(plugin.stop)
        return plugin

    def call(self, action, **args):
        return self.plugin.dispatch(action, args)

    def tick(self, count=1):
        for _ in range(count):
            self.now += PERIOD_S
            self.plugin.tick()

    def prepare(self):
        result = self.call("prepare")
        self.assertTrue(result["success"], result)
        self.token = result["session_id"]

    def jog(self, delta=1.0, joint="right_elbow", seq=1):
        return self.call("jog", session_id=self.token, joint=joint, delta_deg=delta, seq=seq)

    def assert_state(self, state, busy):
        result = self.call("info")
        self.assertEqual(result["control_state"], state)
        self.assertIs(result["busy"], busy)
        self.assertNotIn("session_id", result)
        return result

    def test_workbench_contract_and_both_arm_mappings(self):
        schema = self.plugin.get_tool()["inputSchema"]
        workbench = schema["x-workbench"]
        self.assertEqual(set(workbench["actions"]), set(schema["properties"]["action"]["enum"]) - {"start"})
        self.assertEqual(workbench["protocol"], PROTOCOL)
        self.assertEqual(self.call("open")["protocol"], PROTOCOL)
        self.assertIn("DRY-RUN", self.call("open")["html"])
        joints = self.assert_state("IDLE", False)["joints"]
        axes = ("shoulder_pitch", "shoulder_roll", "shoulder_yaw", "elbow",
                "wrist_yaw", "wrist_pitch", "wrist_roll")
        for side, start in (("left", 17), ("right", 24)):
            for index, axis in enumerate(axes, start):
                self.assertEqual(joints[f"{side}_{axis}"]["index"], index)
        self.assertEqual(self.dds.writes, [])

    def test_relative_target_and_continuity_from_current_measured_pose(self):
        self.dds.positions = tuple(math.radians(i - 30) for i in range(31))
        self.tick()
        self.prepare()
        self.assert_state("READY", True)
        self.assertEqual(self.dds.writes, [])
        result = self.jog(-2, "left_elbow")
        self.assertAlmostEqual(result["joints"]["left_elbow"]["target_deg"], -12)
        self.assertAlmostEqual(result["joints"]["left_elbow"]["measured_deg"], -10)
        self.assert_state("MOVING", True)
        baseline = self.dds.positions
        self.tick(18)
        for commands in self.dds.writes:
            self.assertEqual(len(commands), 31)
            self.assertEqual(commands[:20], baseline[:20])
            self.assertEqual(commands[21:], baseline[21:])
        prior = baseline[20]
        for commands in self.dds.writes:
            self.assertLessEqual(abs(commands[20] - prior), SPEED_RAD_S * PERIOD_S + 1e-12)
            prior = commands[20]
        settled = self.assert_state("HOLDING", True)
        self.assertAlmostEqual(settled["joints"]["left_elbow"]["measured_deg"], -12, places=6)

    def test_jog_rejects_unarmed_oversized_invalid_and_out_of_range_requests(self):
        self.assertEqual(self.jog()["code"], "invalid_session")
        self.dds.positions = (0.0,) * 27 + (math.radians(11.8),) + (0.0,) * 3
        self.tick()
        self.prepare()
        for delta, reason in ((1, "joint_limit"), (6, "step_out_of_range"),
                              (0, "step_out_of_range"), (float("nan"), "invalid_input"),
                              (True, "invalid_input"), (10**400, "invalid_input")):
            self.assertEqual(self.jog(delta)["code"], reason)
        self.assertEqual(self.dds.writes, [])
        self.assertTrue(self.jog(-1)["success"])

    def test_restart_and_pose_change_rebuild_full_body_seed(self):
        self.prepare()
        self.jog(1)
        self.tick(2)
        self.plugin.stop()
        with patch("arm_jog.threading.Thread", autospec=True):
            self.plugin.start()
        self.assertFalse(self.assert_state("IDLE", False)["feedback_fresh"])
        self.dds.positions = (0.35,) * 31
        self.tick()
        self.prepare()
        self.dds.positions = (0.12,) * 31
        self.tick()
        self.assertAlmostEqual(self.jog(-1)["joints"]["right_elbow"]["target_deg"], math.degrees(0.12) - 1)
        self.tick()
        self.assertEqual(self.dds.writes[-1][:27], (0.12,) * 27)
        self.assertEqual(self.dds.writes[-1][28:], (0.12,) * 3)

    def test_write_ack_does_not_complete_motion_without_feedback_progress(self):
        self.dds.stuck = True
        self.prepare()
        self.jog(1)
        self.tick(12)
        self.assertAlmostEqual(math.degrees(self.dds.writes[-1][27]), 1)
        self.assertEqual(self.assert_state("MOVING", True)["joints"]["right_elbow"]["measured_deg"], 0)
        self.tick(60)
        self.assertEqual(self.assert_state("FAULT", False)["fault_code"], "motion_timeout")

    def test_duplicate_feedback_cannot_count_as_multiple_settle_samples(self):
        self.prepare()
        self.jog(0.5)
        self.tick(3)
        self.dds.repeat_sample = True
        # The angles converge in the mock plant, but the feedback sequence stays fixed.
        self.tick(8)
        self.assert_state("MOVING", True)
        self.dds.repeat_sample = False
        self.tick(3)
        self.assert_state("HOLDING", True)

    def test_replayed_sample_cannot_extend_feedback_freshness(self):
        self.prepare()
        self.dds.repeat_sample = True
        self.tick(15)
        self.assertEqual(self.assert_state("FAULT", False)["fault_code"], "feedback_stale")

    def test_stale_incomplete_and_faulted_feedback_block_motion(self):
        for fields, fault in (
            ({"q": (0.0,) * 30}, "feedback_invalid"),
            ({"received_at": -1.0}, "feedback_stale"),
            ({"encoder_fault": True}, "encoder_fault"),
            ({"actuator_fault": True}, "actuator_fault"),
            ({"developer_mode": False}, "mode_not_ready"),
        ):
            with self.subTest(fault=fault):
                self.dds.feedback_fields = fields
                self.tick()
                self.assertEqual(self.call("prepare")["code"], fault)
                self.assertEqual(self.assert_state("FAULT", False)["fault_code"], fault)
                self.assertEqual(self.call("clear_fault")["code"], fault)
                self.dds.feedback_fields = {}
                self.tick()
                self.assertTrue(self.call("clear_fault")["success"])
        self.assertEqual(self.dds.writes, [])

    def test_feedback_loss_and_tracking_error_latch_fault(self):
        self.prepare()
        self.jog(3)
        self.dds.freeze = True
        self.tick(15)
        self.assertEqual(self.assert_state("FAULT", False)["fault_code"], "feedback_stale")
        self.assertFalse(self.dds.owns(self.token))
        self.dds.freeze = False
        self.tick()
        self.call("clear_fault")
        self.prepare()
        self.jog(5)
        self.dds.stuck = True
        self.tick(20)
        self.assertEqual(self.assert_state("FAULT", False)["fault_code"], "tracking_error")

    def test_publish_failure_stops_and_blocks_the_old_session(self):
        self.prepare()
        self.dds.fail_write = True
        self.jog(1)
        self.tick()
        self.assertEqual(self.assert_state("FAULT", False)["fault_code"], "write_failed")
        self.assertFalse(self.dds.owns(self.token))
        self.assertEqual(self.jog(1, seq=2)["code"], "invalid_session")
        self.assertEqual(self.call("prepare")["code"], "not_idle")

    def test_mock_full_body_owner_is_exclusive_and_ownership_loss_faults(self):
        self.assertTrue(self.dds.acquire("other controller"))
        self.assertEqual(self.call("prepare")["code"], "resource_busy")
        self.assertTrue(self.dds.owns("other controller"))
        self.dds.release("other controller")
        self.call("clear_fault")
        self.prepare()
        self.assertEqual(self.call("prepare")["code"], "not_idle")
        self.dds.release(self.token)
        self.tick()
        self.assertEqual(self.assert_state("FAULT", False)["fault_code"], "authority_lost")

    def test_stop_revokes_lease_and_vetoes_late_requests(self):
        self.prepare()
        self.jog(2)
        self.tick(2)
        result = self.call("stop", session_id=self.token)
        self.assertEqual(result["control_state"], "STOPPING")
        self.assertTrue(result["busy"])
        last_count = len(self.dds.writes)
        self.tick()
        self.assert_state("IDLE", False)
        self.assertEqual(self.jog(-1, seq=2)["code"], "invalid_session")
        self.assertEqual(len(self.dds.writes), last_count)

    def test_sequence_and_lease_require_explicit_reacquisition(self):
        self.prepare()
        self.jog(1)
        self.tick(18)
        self.assertEqual(self.jog(1)["code"], "stale_request")
        self.tick(150)
        self.assertEqual(self.assert_state("IDLE", False)["reason"], "session_timeout")
        self.assertEqual(self.jog(1, seq=2)["code"], "invalid_session")
        self.prepare()
        self.assert_state("READY", True)

    def test_hardware_mode_is_rejected(self):
        with self.assertRaisesRegex(ValueError, "only mode=dry_run"):
            ArmJogPlugin({"mode": "hardware"}, *adam_joint_definitions())


def demo_server(port=0):
    """Use the real bundle and MCP handler, with all other plugins disabled."""
    from http.server import ThreadingHTTPServer
    from pathlib import Path
    from device import AdamDeviceBundle
    import main
    import yaml

    config = yaml.safe_load(Path(__file__).with_name("config.yaml").read_text(encoding="utf-8"))
    config["plugins"] = {
        key: settings if key == "arm_jog" else {"enabled": False}
        for key, settings in config["plugins"].items()
    }
    bundle = AdamDeviceBundle(config, "adam_jog_demo", None, None, ros2_enabled=False)
    server = ThreadingHTTPServer(("127.0.0.1", port), main.make_handler())
    return server, bundle, main


class ArmJogMCPTests(unittest.TestCase):
    def test_default_config_registers_dry_run_workbench_over_mcp(self):
        server, bundle, main = demo_server()
        with server, patch.object(main, "_bundle", bundle):
            bundle.start_all()
            thread = threading.Thread(target=server.serve_forever, kwargs={"poll_interval": 0.02})
            thread.start()
            try:
                def rpc(method, params):
                    body = json.dumps({"jsonrpc": "2.0", "method": method, "params": params, "id": 1})
                    request = Request(f"http://127.0.0.1:{server.server_port}/mcp", body.encode(),
                                      {"Content-Type": "application/json"})
                    with urlopen(request, timeout=3) as response:
                        return json.load(response)["result"]

                tools = rpc("tools/list", {})["tools"]
                self.assertEqual([tool["name"] for tool in tools], [CARD])
                workbench = tools[0]["inputSchema"]["x-workbench"]
                self.assertEqual(workbench["protocol"], PROTOCOL)
                self.assertEqual(workbench["entry"], "open")
                self.assertIn(workbench["entry"], workbench["actions"])

                reply = rpc("tools/call", {"name": CARD, "arguments": {"action": workbench["entry"]}})
                page = json.loads(reply["content"][0]["text"])
                self.assertEqual(page["protocol"], PROTOCOL)
                self.assertIn("离线模拟 / DRY-RUN", page["html"])

                reply = rpc("tools/call", {"name": CARD, "arguments": {"action": "info"}})
                info = json.loads(reply["content"][0]["text"])
                self.assertEqual(info["mode"], "dry_run")
                self.assertEqual(info["control_state"], "IDLE")
            finally:
                server.shutdown()
                thread.join()
                bundle.close_all()


if __name__ == "__main__":
    import sys

    if sys.argv[1:] == ["--serve"]:
        server, bundle, main = demo_server(int(os.environ.get("ADAM_JOG_DEMO_PORT", "15723")))
        with server, patch.object(main, "_bundle", bundle):
            bundle.start_all()
            print(f"http://127.0.0.1:{server.server_port}/mcp", flush=True)
            try:
                server.serve_forever()
            except KeyboardInterrupt:
                pass
            finally:
                bundle.close_all()
    else:
        unittest.main()
