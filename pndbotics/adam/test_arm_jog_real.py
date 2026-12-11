"""Exercise the real-feedback/session route without a robot or DDS writer."""

import math
import unittest
from unittest.mock import patch

from arm_jog import ArmJogPlugin, REAL_CONTROL, configured_jog_mode
from arm_jog_controller import MotionInterlocks
from arm_jog_offline import RecordingJogActuator
from test_arm_jog import FakeLowStateSubscriber, adam_joint_definitions, lowstate
from test_arm_jog_offline import POLICY


class VendorDouble(RecordingJogActuator):
    motion_policy = POLICY
    period_s = 0.1
    lease_s = 0.8

    def __init__(self, clock):
        super().__init__()
        self.clock = clock
        self.authorized = self.healthy = True

    def interlocks(self, sample):
        return MotionInterlocks(sample.sequence, self.clock() + 0.2, True, self.authorized, self.healthy)


class ArmJogRealTests(unittest.TestCase):
    def setUp(self):
        self.now = 0.0
        self.sequence = 0
        self.pose = tuple(index / 100 for index in range(31))
        self.reader = FakeLowStateSubscriber()
        self.backend = VendorDouble(lambda: self.now)
        self.card = self.make_card(True, self.backend)
        self.session = None

    def make_card(self, enabled, backend):
        card = ArmJogPlugin({"mode": REAL_CONTROL, "enable_real_motion": enabled}, *adam_joint_definitions(),
                            lowstate_subscriber=self.reader, vendor_backend=backend, clock=lambda: self.now)
        with patch("arm_jog.threading.Thread", autospec=True):
            card.start()
        self.addCleanup(self.cleanup_card, card, backend)
        return card

    def cleanup_card(self, card, backend):
        card.dispatch("stop", {})
        if backend and backend.owner:
            backend.acknowledge_release(backend.owner)
        card.stop()

    def tick(self, positions=None, *, dt=0.1, follow=False, velocity=0.0, card=None):
        self.now += dt
        self.sequence += 1
        message = lowstate(self.sequence)
        if follow and self.backend.frames:
            positions = self.backend.frames[-1]
        for index, motor in enumerate(message.motor_state):
            motor.q = (positions or self.pose)[index]
            motor.dq = velocity if index == 20 else 0.0
        self.reader.sample = message
        (card or self.card).tick()

    def info(self):
        return self.card.dispatch("info", {})

    def prepare(self):
        self.tick()
        result = self.card.dispatch("prepare", {})
        self.assertTrue(result["success"], result)
        self.session = result["session_id"]
        return result

    def action(self, action, **args):
        return self.card.dispatch(action, {"session_id": self.session, **args})

    def jog(self, sequence=1, joint="left_elbow"):
        return self.action("jog", joint=joint, delta_deg=math.degrees(0.09), seq=sequence)

    def test_config_alone_or_adapter_alone_does_not_authorize_motion(self):
        for enabled, backend, blocker in (
            (True, None, "vendor_adapter_unavailable"),
            (False, self.backend, "motion_disabled"),
        ):
            with self.subTest(blocker=blocker):
                card = self.make_card(enabled, backend)
                self.tick(card=card)
                info = card.dispatch("info", {})
                self.assertTrue(info["feedback_fresh"])
                self.assertFalse(info["motion_available"])
                self.assertEqual(info["motion_blocker"], blocker)
                self.assertEqual(len(info["joints"]), 7)
                self.assertTrue(all(key.startswith("left_") for key in info["joints"]))
                self.assertEqual(card.get_tool()["inputSchema"]["x-workbench"]["actions"], ["open", "info", "stop"])
                for action in ("prepare", "jog", "renew"):
                    self.assertEqual(card.dispatch(action, {"enable_real_motion": True})["code"], blocker)
        self.assertIsNone(self.backend.owner)
        self.assertEqual(self.backend.frames, [])

    def test_real_profile_requires_isolation_and_boolean_enable(self):
        config = {"variant": "pro", "plugins": {"arm_jog": {"mode": REAL_CONTROL, "enabled": True}}}
        with self.assertRaisesRegex(ValueError, "requires disabling motion plugins"):
            configured_jog_mode(config)
        config["plugins"]["arm_jog"]["enable_real_motion"] = "true"
        with self.assertRaisesRegex(ValueError, "must be boolean"):
            configured_jog_mode(config)

    def test_left_only_closed_loop_with_identical_whole_body_hold_and_explicit_release(self):
        self.assertEqual(self.prepare()["control_state"], "READY")
        self.assertEqual(self.jog(joint="right_elbow")["code"], "invalid_input")
        self.assertEqual(self.action("renew", seq=1)["control_state"], "READY")
        self.assertEqual(self.jog(sequence=1)["code"], "stale_request")
        result = self.jog(sequence=2)
        self.assertEqual(result["control_state"], "MOVING")
        self.assertAlmostEqual(result["joints"]["left_elbow"]["target_deg"], math.degrees(0.29))
        self.assertAlmostEqual(result["joints"]["left_elbow"]["measured_deg"], math.degrees(0.2))
        self.tick()
        self.tick()
        self.assertTrue(self.info()["command_generated"])
        self.assertFalse(self.info()["measured_arrival"])
        for i in range(3):
            self.tick(follow=True, velocity=0.03 if i == 1 else 0.0)
        self.assertFalse(self.info()["measured_arrival"])
        self.assertEqual(self.action("renew", seq=3)["control_state"], "MOVING")
        for _ in range(2):
            self.tick(follow=True)
        self.assertTrue(self.info()["measured_arrival"])
        self.assertTrue(self.info()["holding"])
        for frame in self.backend.frames:
            self.assertEqual(frame[:20] + frame[21:], self.pose[:20] + self.pose[21:])
        owner = self.backend.owner
        count = len(self.backend.frames)
        stopped = self.action("stop")
        self.assertEqual(stopped["control_state"], "STOPPING")
        self.assertFalse(stopped["control_released"])
        self.assertEqual(self.jog(sequence=4)["code"], "invalid_session")
        self.assertTrue(self.backend.acknowledge_release(owner))
        self.tick()
        self.assertEqual(self.info()["control_state"], "IDLE")
        self.assertTrue(self.info()["control_released"])
        self.assertEqual(len(self.backend.frames), count)
        self.assertEqual(self.card.dispatch("prepare", {})["code"], "feedback_before_release")
        self.assertEqual(self.prepare()["control_state"], "READY")

    def test_device_denies_authority_before_acquire_and_fault_revokes_session(self):
        self.tick()
        self.backend.authorized = False
        self.assertEqual(self.card.dispatch("prepare", {})["code"], "motion_not_authorized")
        self.assertIsNone(self.backend.owner)
        self.backend.authorized = True
        self.prepare()
        self.assertTrue(self.jog()["success"])
        self.tick()
        count = len(self.backend.frames)
        self.backend.healthy = False
        self.tick()
        info = self.info()
        self.assertEqual((info["control_state"], info["fault_code"]), ("FAULT", "device_health_unverified"))
        self.assertEqual(len(self.backend.frames), count)
        self.assertEqual(self.action("renew", seq=2)["code"], "invalid_session")
        self.assertEqual(self.backend.release_requests, [self.backend.owner])

    def test_feedback_stale_revokes_control_without_new_commands(self):
        self.prepare()
        self.assertTrue(self.jog()["success"])
        self.tick()
        count = len(self.backend.frames)
        self.now += POLICY.feedback_age_s + 0.01
        self.reader.sample = None
        self.card.tick()
        info = self.info()
        self.assertEqual(info["fault_code"], "feedback_stale")
        self.assertIsNone(info["joints"]["left_elbow"]["measured_deg"])
        self.assertEqual(len(self.backend.frames), count)

    def test_lease_timeout_releases_even_when_feedback_remains_valid(self):
        self.prepare()
        self.assertTrue(self.jog()["success"])
        for _ in range(9):
            self.tick(follow=True)
        self.assertEqual(self.info()["fault_code"], "session_timeout")
        self.assertEqual(self.backend.release_requests, [self.backend.owner])

    def test_card_stop_cancels_session_and_polls_release_without_reading_dds(self):
        self.prepare()
        self.assertTrue(self.jog()["success"])
        owner = self.backend.owner
        self.card.dispatch("stop", {})
        self.assertEqual(self.info()["control_authority"], "release_pending")
        self.assertTrue(self.backend.acknowledge_release(owner))
        with patch.object(self.reader, "Read", side_effect=AssertionError("DDS was read")) as reader:
            self.card.tick()
        reader.assert_not_called()
        self.assertTrue(self.info()["control_released"])
        self.assertEqual(self.backend.frames, [])
