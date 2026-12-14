"""Exercise the real-feedback/session route without a robot or DDS writer."""

from dataclasses import replace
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
            motor.dq = velocity if index == 27 else 0.0
        self.reader.sample = message
        (card or self.card).tick()

    def info(self):
        return self.card.dispatch("info", {})

    def prepare(self):
        self.tick()
        result = self.card.dispatch("prepare", {})
        self.assertTrue(result["success"], result)
        self.session = result["session_id"]
        self.tick()
        return result

    def action(self, action, **args):
        return self.card.dispatch(action, {"session_id": self.session, **args})

    def jog(self, sequence=1, joint="right_elbow", delta=1):
        return self.action("jog", joint=joint, delta_deg=delta, seq=sequence)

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
                self.assertEqual(list(info["joints"]), ["right_elbow"])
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

    def test_policy_must_distinguish_one_degree_from_no_motion_before_acquire(self):
        for change in ({"max_step_rad": math.radians(0.5)}, {"arrival_position_rad": math.radians(1)}):
            backend = VendorDouble(lambda: self.now)
            backend.motion_policy = replace(POLICY, **change)
            card = self.make_card(True, backend)
            self.tick(card=card)
            self.assertEqual(card.dispatch("prepare", {})["code"], "one_degree_unsupported")
            self.assertIsNone(backend.owner)
            self.assertEqual(backend.frames, [])

    def test_demo_rejects_other_joints_and_steps_before_writing(self):
        schema = self.card.get_tool()["inputSchema"]
        self.assertEqual(schema["properties"]["joint"]["enum"], ["right_elbow"])
        self.assertEqual(schema["properties"]["delta_deg"]["enum"], [-1, 1])
        self.assertEqual(set(schema["x-action-params"]), set(schema["properties"]["action"]["enum"]))
        self.prepare()
        before = len(self.backend.frames)
        self.assertEqual(self.jog(joint="right_wrist_roll")["code"], "invalid_input")
        for delta in (True, None, "1", 0, 0.5, -2, float("nan"), float("inf")):
            self.assertEqual(self.jog(delta=delta)["code"], "invalid_input")
        self.assertEqual(self.info()["control_state"], "READY")
        self.assertEqual(len(self.backend.frames), before)

    def test_second_step_uses_new_measurement_even_when_previous_goal_differs(self):
        self.prepare()
        self.assertTrue(self.jog()["success"])
        self.assertEqual(self.jog(sequence=2)["code"], "not_ready")
        self.tick()
        actual = list(self.pose)
        actual[27] += math.radians(0.93)
        for _ in range(4):
            self.tick(actual)
        self.assertTrue(self.info()["measured_arrival"])
        result = self.jog(sequence=2, delta=-1)
        elbow = result["joints"]["right_elbow"]
        self.assertAlmostEqual(elbow["measured_deg"], math.degrees(actual[27]))
        self.assertAlmostEqual(elbow["target_deg"], math.degrees(actual[27]) - 1)
        self.assertFalse(result["measured_arrival"])

    def test_one_degree_step_does_not_clip_at_site_limit(self):
        pose = list(self.pose)
        pose[27] = POLICY.limits_rad[27][1] - math.radians(0.4)
        self.pose = tuple(pose)
        self.prepare()
        self.assertEqual(self.jog()["code"], "joint_limit")
        self.assertIsNone(self.info()["joints"]["right_elbow"]["target_deg"])

    def test_right_only_closed_loop_with_identical_whole_body_hold_and_explicit_release(self):
        self.assertEqual(self.prepare()["control_state"], "READY")
        self.assertEqual(self.jog(joint="left_elbow")["code"], "invalid_input")
        self.assertEqual(self.action("renew", seq=1)["control_state"], "READY")
        self.assertEqual(self.jog(sequence=1)["code"], "stale_request")
        result = self.jog(sequence=2)
        self.assertEqual(result["control_state"], "MOVING")
        self.assertAlmostEqual(result["joints"]["right_elbow"]["target_deg"], math.degrees(0.27) + 1)
        self.assertAlmostEqual(result["joints"]["right_elbow"]["measured_deg"], math.degrees(0.27))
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
            self.assertEqual(frame[:27] + frame[28:], self.pose[:27] + self.pose[28:])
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
        self.assertIsNone(info["joints"]["right_elbow"]["measured_deg"])
        self.assertEqual(len(self.backend.frames), count)

    def test_lease_timeout_releases_even_when_feedback_remains_valid(self):
        self.prepare()
        self.assertTrue(self.jog()["success"])
        for _ in range(9):
            self.tick(follow=True)
        self.assertEqual(self.info()["fault_code"], "session_timeout")
        self.assertEqual(self.backend.release_requests, [self.backend.owner])

    def test_card_stop_cancels_session_and_polls_release(self):
        self.prepare()
        initial_frames = len(self.backend.frames)
        self.assertTrue(self.jog()["success"])
        owner = self.backend.owner
        self.card.dispatch("stop", {})
        self.assertEqual(self.info()["control_authority"], "release_pending")
        self.assertTrue(self.backend.acknowledge_release(owner))
        self.card.tick()
        self.assertTrue(self.info()["control_released"])
        self.assertEqual(len(self.backend.frames), initial_frames)
