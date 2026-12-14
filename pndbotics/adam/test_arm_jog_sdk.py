"""Run the concrete PNDbotics adapter against a test SDK publisher."""

from dataclasses import asdict
from hashlib import sha256
import json
import math
from pathlib import Path
import sys
import tempfile
import time
from types import SimpleNamespace
import unittest
from unittest.mock import Mock, patch

from arm_jog import ArmJogPlugin, REAL_CONTROL
from arm_jog_sdk import REQUIRED_CHECKS, _create_sdk_publisher
from test_arm_jog import FakeLowStateSubscriber, adam_joint_definitions, lowstate
from test_arm_jog_offline import POLICY


def lowcmd(count):
    motors = [SimpleNamespace(mode=0, q=0., dq=0., tau=0., kp=0., kd=0., ki=0.) for _ in range(count)]
    return SimpleNamespace(mode_pr=0, motor_cmd=motors)


class OfficialSDKJogTests(unittest.TestCase):
    def setUp(self):
        self.now = 1.
        self.sequence = 0
        self.reader = FakeLowStateSubscriber()
        self.publisher = Mock()
        self.publisher.IsMatched.return_value = True
        self.publisher.Write.return_value = True
        self.frames = []
        self.publisher.Write.side_effect = self._record
        writer = patch("arm_jog_sdk._create_sdk_publisher", return_value=(self.publisher, lowcmd))
        self.writer_factory = writer.start()
        self.addCleanup(writer.stop)
        temp_dir = tempfile.TemporaryDirectory()
        self.addCleanup(temp_dir.cleanup)
        directory = Path(temp_dir.name)
        order, controls = adam_joint_definitions()
        config = directory / "official.json"
        self.approval = directory / "approval.json"
        self.pose = tuple(index * 0.01 for index in range(31))
        self.pd = {name.split("_")[0]: {"kp": index + 1., "kd": 0.2}
                   for index, name in enumerate(order)}
        raw = json.dumps({"control_dt": 0.02, "max_joint_velocity": POLICY.command_speed_rad_s,
                          "robots": {"adam_pro": order}, "pd": self.pd}).encode()
        config.write_bytes(raw)
        checksum = patch("arm_jog_sdk.OFFICIAL_CONFIG_SHA256", sha256(raw).hexdigest())
        checksum.start()
        self.addCleanup(checksum.stop)
        settings = asdict(POLICY)
        del settings["command_speed_rad_s"]
        settings["release_timeout_s"] = 2.5
        self.sdk_config = {
            "official_config": str(config), "approval_file": str(self.approval),
            "lease_s": 0.8, "motion_policy": settings,
        }
        self.card = ArmJogPlugin({"mode": REAL_CONTROL, "enable_real_motion": True, "official_sdk": self.sdk_config},
                                 order, controls, lowstate_subscriber=self.reader, clock=lambda: self.now)
        self.addCleanup(self.card.stop)
        with patch("arm_jog.threading.Thread", autospec=True):
            self.card.start()

    def _record(self, frame):
        self.frames.append(frame)
        return True

    def info(self):
        return self.card.dispatch("info", {})

    def approve(self, decision="authorized", **changes):
        data = {"instance": self.info()["approval_instance"], "decision": decision,
                "expires_unix": time.time() + 60, "checks": dict.fromkeys(REQUIRED_CHECKS, True)}
        self.approval.write_text(json.dumps({**data, **changes}), encoding="utf-8")

    def tick(self, positions=None, *, corrupt_state=False):
        self.now += 0.02
        self.sequence += 1
        message = lowstate(self.sequence)
        for index, motor in enumerate(message.motor_state):
            motor.q, motor.dq = (positions or self.pose)[index], 0.
        if corrupt_state:
            message.motor_state[0].state += 1
        self.reader.sample = message
        self.card.tick()

    def prepare(self):
        self.approve()
        self.tick()
        reply = self.card.dispatch("prepare", {})
        self.assertTrue(reply["success"], reply)
        return reply["session_id"]

    def test_publisher_is_lazy_and_grant_requires_this_process_health_and_expiry(self):
        self.tick()
        self.assertFalse(self.info()["motion_available"])
        self.assertEqual(self.info()["motion_readiness"], {
            "real_motion_enabled": True, "sdk_adapter_initialized": True, "sdk_publisher_initialized": False,
            "motion_policy": "validated", "missing_parameters": [], "incomplete_joint_limits": [],
            "site_authorized": False,
        })
        for changes in ({"instance": "other-process"}, {"checks": {}}, {"expires_unix": 0}):
            with self.subTest(changes=changes):
                self.approve(**changes)
                self.assertEqual(self.card.dispatch("prepare", {})["code"], "site_authorization_pending")
        self.approve()
        self.assertTrue(self.info()["motion_readiness"]["site_authorized"])
        self.assertFalse(self.info()["motion_readiness"]["sdk_publisher_initialized"])
        self.assertIsNone(self.info()["joints"]["right_elbow"]["target_deg"])
        self.writer_factory.assert_not_called()

    def test_open_does_not_spend_site_grant_or_send_an_initial_hold(self):
        self.approve()
        self.tick()
        self.card.dispatch("open", {})
        self.assertTrue(self.info()["motion_available"])
        self.assertTrue(self.info()["feedback_fresh"])
        self.assertEqual(self.info()["control_state"], "IDLE")
        self.writer_factory.assert_not_called()
        self.assertEqual(self.frames, [])

    def test_driver_cannot_open_publisher_when_flag_is_false(self):
        card = ArmJogPlugin({"mode": REAL_CONTROL, "enable_real_motion": False, "official_sdk": self.sdk_config},
                            *adam_joint_definitions(), lowstate_subscriber=self.reader)
        self.assertEqual(card.dispatch("info", {})["motion_readiness"], {
            "real_motion_enabled": False, "sdk_adapter_initialized": False, "motion_policy": "complete",
            "missing_parameters": [], "incomplete_joint_limits": [], "site_authorized": None,
        })
        self.assertEqual(card.dispatch("prepare", {})["code"], "motion_disabled")
        self.writer_factory.assert_not_called()

    def test_disabled_card_reports_unfilled_policy_without_initializing_sdk(self):
        policy = dict(self.sdk_config["motion_policy"], max_step_rad=None)
        policy["limits_rad"] = list(policy["limits_rad"])
        policy["limits_rad"][27] = [None, None]
        config = {"mode": REAL_CONTROL, "official_sdk": dict(self.sdk_config, lease_s=None, motion_policy=policy)}
        with patch("arm_jog.OfficialArmJogBackend") as backend:
            card = ArmJogPlugin(config, *adam_joint_definitions(), lowstate_subscriber=self.reader)
            status = card.dispatch("info", {})
            backend.assert_not_called()
        readiness = status["motion_readiness"]
        self.assertEqual(readiness["motion_policy"], "incomplete")
        self.assertEqual(readiness["missing_parameters"], ["official_sdk.lease_s", "motion_policy.max_step_rad"])
        self.assertEqual(readiness["incomplete_joint_limits"], [27])
        self.assertFalse(status["motion_available"])
        self.writer_factory.assert_not_called()

    def test_unreviewed_sdk_file_fails_closed(self):
        Path(self.sdk_config["official_config"]).write_text("{}", encoding="utf-8")
        with self.assertRaisesRegex(ValueError, "differs from"):
            ArmJogPlugin({"mode": REAL_CONTROL, "enable_real_motion": True, "official_sdk": self.sdk_config},
                         *adam_joint_definitions(), lowstate_subscriber=self.reader)
        self.writer_factory.assert_not_called()

    def test_startup_hold_jog_arrival_and_explicit_two_stage_handoff(self):
        owner = self.prepare()
        self.writer_factory.assert_called_once_with()
        self.publisher.Init.assert_called_once_with()
        self.assertTrue(self.info()["motion_readiness"]["sdk_publisher_initialized"])
        self.assertEqual(self.frames, [])
        self.assertTrue(self.info()["initial_hold_pending"])
        preempted = self.card.dispatch("jog", {"session_id": owner, "seq": 1,
                                                "joint": "right_elbow", "delta_deg": 1})
        self.assertEqual(preempted["code"], "initial_hold_pending")
        self.tick()
        self.assertFalse(self.info()["initial_hold_pending"])
        initial = self.frames[-1]
        self.assertEqual(tuple(m.q for m in initial.motor_cmd), self.pose)
        self.assertEqual(initial.mode_pr, 0)
        self.assertTrue(all(m.mode == 1 and m.dq == m.tau == m.ki == 0 for m in initial.motor_cmd))
        self.assertEqual(initial.motor_cmd[27].kp, self.pd["elbow"]["kp"])
        self.assertEqual(initial.motor_cmd[27].kd, self.pd["elbow"]["kd"])
        rejected = self.card.dispatch("jog", {"session_id": owner, "seq": 1,
                                               "joint": "left_elbow", "delta_deg": 1})
        self.assertEqual(rejected["code"], "invalid_input")
        jogged = self.card.dispatch("jog", {"session_id": owner, "seq": 1,
                                             "joint": "right_elbow", "delta_deg": 1})
        self.assertEqual(jogged["control_state"], "MOVING")
        for _ in range(16):
            self.tick(tuple(m.q for m in self.frames[-1].motor_cmd))
        self.assertEqual(self.info()["control_state"], "HOLDING")
        self.assertTrue(self.info()["measured_arrival"])
        last = tuple(m.q for m in self.frames[-1].motor_cmd)
        self.assertAlmostEqual(last[27], self.pose[27] + math.radians(1))
        self.assertEqual(last[:27] + last[28:], self.pose[:27] + self.pose[28:])
        self.assertEqual(self.card.dispatch("stop", {"session_id": owner})["control_state"], "STOPPING")
        self.tick(last)
        self.assertGreater(self.frames[-1].motor_cmd[27].kp, 0)
        self.assertLess(self.frames[-1].motor_cmd[27].kp, self.pd["elbow"]["kp"])
        for _ in range(80):
            self.tick(last)
        frame = self.frames[-1]
        self.assertEqual(self.info()["handoff_state"], "damping")
        self.assertFalse(self.info()["control_released"])
        self.assertTrue(all(m.kp == 0 for m in frame.motor_cmd[24:]))
        self.assertEqual(frame.motor_cmd[20].kp, initial.motor_cmd[20].kp)
        self.assertEqual(frame.motor_cmd[27].kd, initial.motor_cmd[27].kd)
        self.assertEqual(tuple(m.q for m in frame.motor_cmd), last)
        self.publisher.Close.assert_not_called()
        self.approve("stop_stream")
        count = len(self.frames)
        self.tick(last)
        self.publisher.Close.assert_called_once_with()
        self.assertFalse(self.info()["control_released"])
        self.assertEqual(self.info()["handoff_state"], "stream_closed")
        self.approve("released")
        self.tick(last)
        self.assertTrue(self.info()["control_released"])
        self.assertEqual(self.info()["release_confirmation_source"], "site_operator")
        self.assertEqual(len(self.frames), count)
        self.approve()
        self.assertEqual(self.card.dispatch("prepare", {})["code"], "site_authorization_pending")

    def test_missing_or_changed_health_during_motion_cuts_output_without_damping(self):
        self.prepare()
        self.tick()
        count = len(self.frames)
        self.tick(corrupt_state=True)
        self.assertEqual(self.info()["control_state"], "FAULT")
        self.assertFalse(self.info()["control_released"])
        self.assertEqual(len(self.frames), count)
        self.publisher.Close.assert_called_once_with()

    def test_early_release_claim_cannot_acknowledge_handoff(self):
        owner = self.prepare()
        self.tick()
        self.card.dispatch("stop", {"session_id": owner})
        self.approve("released")
        self.tick()
        self.publisher.Close.assert_called_once_with()
        self.assertFalse(self.info()["control_released"])

    def test_sdk_write_failure_latches_fault_and_closes_publisher(self):
        self.prepare()
        self.publisher.Write.side_effect = OSError("DDS write")
        self.tick()
        self.assertEqual(self.info()["fault_code"], "write_failed")
        self.assertFalse(self.info()["control_released"])
        self.publisher.Close.assert_called_once_with()


class SDKImportTests(unittest.TestCase):
    def test_actual_sdk_factory_uses_lowcmd_topic_type_and_message_constructor(self):
        publisher = Mock()
        lowcmd_type = object()
        modules = {
            "pndbotics_sdk_py.core.channel": SimpleNamespace(ChannelPublisher=publisher),
            "pndbotics_sdk_py.idl.default": SimpleNamespace(pnd_adam_msg_dds__LowCmd_=lowcmd),
            "pndbotics_sdk_py.idl.pnd_adam.msg.dds_": SimpleNamespace(LowCmd_=lowcmd_type),
        }
        with patch.dict(sys.modules, modules), patch("arm_jog_sdk.version", return_value="1.0.1"):
            writer, message = _create_sdk_publisher()
        publisher.assert_called_once_with("rt/lowcmd", lowcmd_type)
        self.assertIs(writer, publisher.return_value)
        self.assertEqual(len(message(31).motor_cmd), 31)
        with patch("arm_jog_sdk.version", return_value="1.0.2"), self.assertRaisesRegex(ValueError, "1.0.1"):
            _create_sdk_publisher()
