"""Offline tests and a loopback-only MCP demo for the Adam Pro jog card."""

from contextlib import nullcontext
from dataclasses import replace
import json
import math
import os
from pathlib import Path
import sys
import threading
import time
import unittest
from types import SimpleNamespace
from unittest.mock import Mock, patch
from urllib.request import Request, urlopen

from arm_jog import ArmJogPlugin, CARD, MockJogDDS, PERIOD_S, PROTOCOL, SPEED_RAD_S


ACCEPTANCE_CONFIG = Path(__file__).parent / "deploy" / "arm-jog-read-only.yaml"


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


def lowstate(tick, motor_count=31):
    return SimpleNamespace(tick=tick, mode_pr=1, motor_state=[
        SimpleNamespace(q=math.radians(index), dq=index / 100, ddq=-index / 10,
                        tau_est=index / 2, mode=2, state=index + 100)
        for index in range(motor_count)
    ])


class FakeLowStateSubscriber:
    sample = None
    failure = None

    def Read(self, timeout):
        if self.failure:
            raise self.failure
        return self.sample


class ArmJogReadOnlyTests(unittest.TestCase):
    def setUp(self):
        self.now = 1.0
        self.subscriber = FakeLowStateSubscriber()
        self.plugin = self.make_plugin(self.subscriber)

    def make_plugin(self, subscriber):
        plugin = ArmJogPlugin({"mode": "real_read_only"}, *adam_joint_definitions(),
                              lowstate_subscriber=subscriber, clock=lambda: self.now)
        with patch("arm_jog.threading.Thread", autospec=True):
            plugin.start()
        self.addCleanup(plugin.stop)
        return plugin

    def info(self, plugin=None):
        return (plugin or self.plugin).dispatch("info", {})

    def test_real_feedback_uses_full_lowstate_and_exposes_raw_codes(self):
        self.subscriber.sample = lowstate(539)
        self.plugin.tick()
        info = self.info()
        self.assertEqual(info["mode"], "real_read_only")
        self.assertEqual(info["control_state"], "READ_ONLY")
        self.assertEqual(info["control_authority"], "unverified")
        self.assertEqual(info["device_fault_status"], "unknown")
        self.assertEqual(info["feedback_source"], "rt/lowstate")
        self.assertTrue(info["feedback_fresh"])
        self.assertEqual((info["lowstate_tick"], info["lowstate_mode_pr"]), (539, 1))
        self.assertAlmostEqual(info["joints"]["left_elbow"]["measured_deg"], 20.0)
        elbow = info["joints"]["right_elbow"]
        self.assertAlmostEqual(elbow["measured_deg"], 27.0)
        self.assertEqual((elbow["motor_mode"], elbow["motor_state"]), (2, 127))
        self.assertAlmostEqual(elbow["q_rad"], math.radians(27))
        self.assertEqual((elbow["dq_rad_s"], elbow["ddq_rad_s2"], elbow["tau_est_nm"]),
                         (0.27, -2.7, 13.5))
        self.assertEqual(info["feedback_age_ms"], 0)
        self.assertIsNone(elbow["target_deg"])
        self.assertIsNone(info["fault_code"])
        self.assertGreater(info["feedback_timestamp_ms"], 0)

    def test_missing_stale_invalid_and_failed_read_never_show_a_simulated_angle(self):
        missing_reader = self.make_plugin(None)
        missing_reader.tick()
        self.assertEqual(self.info(missing_reader)["feedback_error"], "dds_unavailable")
        self.plugin.tick()
        self.assertEqual(self.info()["feedback_error"], "feedback_missing")
        self.subscriber.sample = lowstate(1)
        self.plugin.tick()
        self.assertTrue(self.info()["feedback_fresh"])
        self.now += 0.3
        self.subscriber.sample = None
        self.plugin.tick()
        self.assertEqual(self.info()["feedback_error"], "feedback_stale")
        self.assertIsNone(self.info()["joints"]["right_elbow"]["measured_deg"])
        self.assertEqual(self.info()["feedback_age_ms"], 300)
        for sample in (lowstate(2, 30), lowstate(2, 32)):
            self.subscriber.sample = sample
            self.plugin.tick()
            self.assertEqual(self.info()["feedback_error"], "feedback_invalid")
        self.subscriber.sample = lowstate(2)
        self.subscriber.sample.motor_state[0].q = float("nan")
        self.plugin.tick()
        self.assertFalse(self.info()["feedback_fresh"])
        self.subscriber.failure = OSError("fixture read failed")
        self.plugin.tick()
        status = self.info()
        self.assertEqual(status["feedback_error"], "feedback_read_failed")
        self.assertTrue(all(joint["measured_deg"] is None for joint in status["joints"].values()))
        self.assertTrue(all(joint["dq_rad_s"] is None and joint["ddq_rad_s2"] is None
                            and joint["tau_est_nm"] is None and joint["motor_state"] is None
                            for joint in status["joints"].values()))
        self.subscriber.failure = None
        self.subscriber.sample = lowstate(3)
        self.plugin.tick()
        self.assertTrue(self.info()["feedback_fresh"])

    def test_invalid_dynamics_fields_make_the_whole_frame_unavailable(self):
        for field, value in (("dq", float("inf")), ("ddq", True), ("tau_est", None)):
            with self.subTest(field=field):
                self.subscriber.sample = lowstate(1)
                setattr(self.subscriber.sample.motor_state[-1], field, value)
                self.plugin.tick()
                status = self.info()
                self.assertEqual(status["feedback_error"], "feedback_invalid")
                self.assertIsNone(status["joints"]["left_elbow"]["q_rad"])

    def test_duplicate_and_old_tick_cannot_extend_freshness_and_wrap_can_recover(self):
        for tick in (0xFFFFFFFE, 0xFFFFFFFE, 0xFFFFFFFD):
            self.subscriber.sample = lowstate(tick)
            self.plugin.tick()
            self.now += 0.15
        self.assertEqual(self.info()["feedback_error"], "feedback_stale")
        self.assertEqual(self.info()["lowstate_tick"], 0xFFFFFFFE)
        self.subscriber.sample = lowstate(0)
        self.plugin.tick()
        self.assertTrue(self.info()["feedback_fresh"])
        self.assertEqual(self.info()["lowstate_tick"], 0)

    def test_motion_actions_are_rejected_even_with_fresh_feedback(self):
        self.subscriber.sample = lowstate(1)
        self.plugin.tick()
        self.assertTrue(self.info()["feedback_fresh"])
        schema = self.plugin.get_tool()["inputSchema"]["x-workbench"]
        self.assertEqual(schema["actions"], ["open", "info", "stop"])
        for action in ("prepare", "jog", "renew", "clear_fault", "stop", "set_mode"):
            with self.subTest(action=action):
                reply = self.plugin.dispatch(action, {"session_id": "forged", "delta_deg": 1})
                self.assertEqual(reply, {"success": False, "code": "read_only"})
        self.assertFalse(self.info()["busy"])

    def test_late_read_cannot_repopulate_cache_after_stop_and_restart(self):
        self.subscriber.sample = lowstate(44)

        def stop_and_restart(timeout):
            self.plugin.dispatch("stop", {})
            self.assertEqual(self.info()["feedback_error"], "feedback_stopped")
            self.plugin.dispatch("start", {})
            return self.subscriber.sample

        with patch.object(self.subscriber, "Read", side_effect=stop_and_restart):
            self.plugin.tick()
        self.assertEqual(self.info()["feedback_error"], "feedback_missing")
        self.subscriber.sample = lowstate(1)
        self.plugin.tick()
        self.assertTrue(self.info()["feedback_fresh"])

    def test_reopen_resumes_the_reader_but_requires_an_advancing_tick(self):
        self.subscriber.sample = lowstate(44)
        self.plugin.tick()
        self.assertTrue(self.info()["feedback_fresh"])
        self.plugin.dispatch("stop", {})
        self.plugin.dispatch("open", {})
        self.plugin.tick()
        self.assertIsNone(self.info()["joints"]["right_elbow"]["measured_deg"])
        self.subscriber.sample = lowstate(45)
        self.subscriber.sample.motor_state[27].q = math.radians(-11.25)
        self.plugin.tick()
        self.assertAlmostEqual(self.info()["joints"]["right_elbow"]["measured_deg"], -11.25)
        self.plugin.dispatch("open", {})
        self.assertTrue(self.info()["feedback_fresh"])

    def test_real_mode_requires_pro_layout(self):
        with self.assertRaisesRegex(ValueError, "requires Adam Pro"):
            ArmJogPlugin({"mode": "real_read_only"}, *adam_joint_definitions(), variant="sp")


class ArmJogAcceptanceProfileTests(unittest.TestCase):
    def test_default_bundle_reads_feedback_without_acquiring_arm_control(self):
        from arm_jog import configured_jog_mode
        from device import AdamDeviceBundle
        import yaml

        config = yaml.safe_load(Path(__file__).with_name("config.yaml").read_text())
        self.assertEqual(configured_jog_mode(config), "real_read_only")
        reader, writer = FakeLowStateSubscriber(), Mock()
        reader.sample = lowstate(1)
        for name, settings in config["plugins"].items():
            if name not in ("arm", "arm_jog"):
                settings["enabled"] = False
        bundle = AdamDeviceBundle(config, "", None, None, dds_lowcmd_pub=writer,
                                  dds_jog_lowstate_sub=reader, ros2_enabled=False)
        self.addCleanup(bundle.close_all)
        self.assertIn("arm_control", bundle._tool_map)
        with patch("arm_jog.threading.Thread", autospec=True) as thread:
            for _ in range(2):
                bundle.dispatch(CARD, {"action": "open"})
            thread.assert_called_once()
        bundle._tool_map[CARD].tick()
        status = bundle.dispatch(CARD, {"action": "info"})
        self.assertAlmostEqual(status["joints"]["right_elbow"]["measured_deg"], 27)
        self.assertEqual(bundle.dispatch(CARD, {"action": "prepare"})["code"], "read_only")
        self.assertEqual(bundle.dispatch(CARD, {"action": "jog", "delta_deg": 1})["code"], "read_only")
        writer.Write.assert_not_called()
        self.assertFalse(bundle.dispatch("arm_control", {"action": "info"})["writes"])

        config["plugins"]["arm_jog"]["enable_real_motion"] = True
        with self.assertRaisesRegex(ValueError, "requires disabling motion plugins: arm"):
            configured_jog_mode(config)

    def test_auto_control_still_checks_site_network_before_dds(self):
        import main
        import yaml

        config = yaml.safe_load(ACCEPTANCE_CONFIG.read_text())
        config["plugins"]["arm_jog"].update(mode="auto", enable_real_motion=True, official_sdk={})
        config["dds_domain_id"] = 0
        with patch.object(main, "_load_config", return_value=config), self.assertRaisesRegex(ValueError, "Domain 1"):
            main.main()

    def test_motion_plugins_block_read_only_startup_before_dds(self):
        from device import AdamDeviceBundle
        import main
        import yaml

        config = yaml.safe_load(ACCEPTANCE_CONFIG.read_text(encoding="utf-8"))
        factory = Mock(side_effect=AssertionError("DDS was initialized"))
        modules = {"pndbotics_sdk_py.core.channel": SimpleNamespace(ChannelFactoryInitialize=factory)}
        for name in ("arm", "hand", "loco", "motion", "tracking_motion"):
            with self.subTest(plugin=name):
                config["plugins"][name]["enabled"] = True
                with (
                    patch.dict(sys.modules, modules),
                    patch.object(main, "_load_config", return_value=config),
                    self.assertRaisesRegex(ValueError, f"requires disabling motion plugins: {name}"),
                ):
                    main.main()
                with self.assertRaisesRegex(ValueError, f"requires disabling motion plugins: {name}"):
                    AdamDeviceBundle(config, "test", None, None, ros2_enabled=False)
                config["plugins"][name]["enabled"] = False
        factory.assert_not_called()

    def test_acceptance_config_boot_creates_only_lowstate_subscriber_and_no_grpc(self):
        self._check_native_boot("real_read_only")

    def test_real_control_profile_without_vendor_backend_cannot_create_a_writer(self):
        self._check_native_boot("real_control")

    def _check_native_boot(self, mode):
        import main
        import yaml

        config = yaml.safe_load(ACCEPTANCE_CONFIG.read_text(encoding="utf-8"))
        config["plugins"]["arm_jog"].update(mode=mode, enable_real_motion=True)
        loader = patch.object(main, "_load_config", return_value=config) if mode == "real_control" else nullcontext()
        reader = FakeLowStateSubscriber()
        reader.Init, reader.Close = Mock(), Mock()
        factory, subscriber, publisher, grpc = Mock(), Mock(return_value=reader), Mock(), Mock()
        idl = SimpleNamespace(LowState_=object(), LowCmd_=object(), HandState_=object(), HandCmd_=object())
        modules = {
            "pndbotics_sdk_py.core.channel": SimpleNamespace(
                ChannelFactoryInitialize=factory, ChannelSubscriber=subscriber, ChannelPublisher=publisher),
            "pndbotics_sdk_py.idl.pnd_adam.msg.dds_": idl,
            "grpc_client": SimpleNamespace(AdamGrpcClient=grpc),
            "rclpy": None,
        }
        with (
            patch.dict(sys.modules, modules),
            patch.dict(os.environ, {"CONFIG_PATH": str(ACCEPTANCE_CONFIG)}, clear=True),
            loader,
            patch.object(sys, "argv", ["main.py"]),
            patch.object(main, "_start_registration"),
            patch.object(main, "_bundle", None),
            patch.object(main.signal, "signal"),
            patch.object(main, "ThreadingHTTPServer"),
        ):
            main.main()
            self.assertEqual([tool["name"] for tool in main._bundle.get_all_tools()], [CARD])
            if mode == "real_control":
                self.assertEqual(main._bundle.dispatch(CARD, {"action": "prepare"})["code"],
                                 "vendor_adapter_unavailable")
        factory.assert_called_once_with(1, "eno1")
        subscriber.assert_called_once_with("rt/lowstate", idl.LowState_)
        publisher.assert_not_called()
        grpc.assert_not_called()
        reader.Init.assert_called_once_with()
        reader.Close.assert_called_once_with()


def demo_server(port=0, *, lowstate_subscriber=None):
    """Use the real bundle and MCP handler, with all other plugins disabled."""
    from http.server import ThreadingHTTPServer
    from device import AdamDeviceBundle
    import main
    import yaml

    path = Path(__file__).with_name("config.yaml") if lowstate_subscriber is None else ACCEPTANCE_CONFIG
    config = yaml.safe_load(path.read_text(encoding="utf-8"))
    if lowstate_subscriber is None:
        config["plugins"] = {
            key: settings if key == "arm_jog" else {"enabled": False}
            for key, settings in config["plugins"].items()
        }
    bundle = AdamDeviceBundle(config, "adam_jog_demo", None, None, ros2_enabled=False,
                              dds_jog_lowstate_sub=lowstate_subscriber)
    server = ThreadingHTTPServer(("127.0.0.1", port), main.make_handler())
    return server, bundle, main


class ArmJogMCPTests(unittest.TestCase):
    def _check_loopback(self, verify, *, lowstate_subscriber=None):
        server, bundle, main = demo_server(lowstate_subscriber=lowstate_subscriber)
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

                verify(rpc)
            finally:
                server.shutdown()
                thread.join()
                bundle.close_all()

    def test_default_config_opens_live_workbench_without_simulation_over_mcp(self):
        def verify(rpc):
            tools = rpc("tools/list", {})["tools"]
            self.assertEqual([tool["name"] for tool in tools], [CARD])
            workbench = tools[0]["inputSchema"]["x-workbench"]
            self.assertEqual(workbench["protocol"], PROTOCOL)
            self.assertEqual(workbench["entry"], "open")
            self.assertIn(workbench["entry"], workbench["actions"])
            reply = rpc("tools/call", {"name": CARD, "arguments": {"action": workbench["entry"]}})
            page = json.loads(reply["content"][0]["text"])
            self.assertEqual(page["protocol"], PROTOCOL)
            self.assertIn("右肘实测角度", page["html"])
            reply = rpc("tools/call", {"name": CARD, "arguments": {"action": "info"}})
            info = json.loads(reply["content"][0]["text"])
            self.assertEqual(info["mode"], "real_read_only")
            self.assertEqual(info["control_state"], "READ_ONLY")
            self.assertIsNone(info["joints"]["right_elbow"]["measured_deg"])

        self._check_loopback(verify)

    def test_open_alone_starts_live_mcp_feedback_after_canvas_stop(self):
        reader = FakeLowStateSubscriber()

        def verify(rpc):
            def call(action):
                reply = rpc("tools/call", {"name": CARD, "arguments": {"action": action}})
                return json.loads(reply["content"][0]["text"])
            call("stop")
            reader.sample = lowstate(100)
            reader.sample.motor_state[27].q = math.radians(-22.5)
            call("open")
            deadline = time.monotonic() + 1
            while not (info := call("info"))["feedback_fresh"] and time.monotonic() < deadline:
                time.sleep(0.01)
            self.assertEqual(info["feedback_source"], "rt/lowstate")
            self.assertAlmostEqual(info["joints"]["right_elbow"]["measured_deg"], -22.5)
            self.assertFalse(info["busy"])

        self._check_loopback(verify, lowstate_subscriber=reader)

    def test_read_only_bundle_guards_direct_mcp_calls(self):
        def verify(rpc):
            tool = rpc("tools/list", {})["tools"][0]
            self.assertEqual(tool["inputSchema"]["x-workbench"]["actions"], ["open", "info", "stop"])
            reply = rpc("tools/call", {"name": CARD, "arguments": {"action": "prepare"}})
            self.assertEqual(json.loads(reply["content"][0]["text"])["code"], "read_only")
            reply = rpc("tools/call", {"name": CARD, "arguments": {"action": "info"}})
            info = json.loads(reply["content"][0]["text"])
            self.assertEqual(info["mode"], "real_read_only")
            self.assertEqual(info["feedback_source"], "rt/lowstate")
            self.assertIsNone(info["joints"]["right_elbow"]["measured_deg"])

        self._check_loopback(verify, lowstate_subscriber=FakeLowStateSubscriber())


if __name__ == "__main__":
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
