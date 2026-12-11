"""Deterministic offline jog scenarios and a Workbench diagnostic report generator."""

from dataclasses import replace
import json
import sys
import unittest

from arm_jog import configured_jog_mode
from arm_jog_feedback import DOF, RealLowState
from arm_jog_motion import arm_indices, non_target_motion, plan_jog, replace_joint
from arm_jog_offline import OfflineJogController, OfflinePolicy, SimulatedInterlocks
from device import ADAM_PRO_JOINTS


# Deliberately synthetic, including limits and every threshold. Never hardware settings.
POLICY = OfflinePolicy(
    limits_rad=((-1.0, 1.0),) * DOF, max_step_rad=0.4, command_speed_rad_s=0.5,
    max_cycle_s=0.13, feedback_age_s=0.25, motion_timeout_s=2.0, release_timeout_s=0.25,
    target_tracking_rad=0.3, hold_position_rad=0.04, hold_speed_rad_s=0.1,
    arrival_position_rad=0.01, arrival_speed_rad_s=0.02, arrival_samples=3, arrival_time_s=0.15,
)
JOINT = "elbow_Right"
INDEX = 27


class Scenario:
    def __init__(self, policy=POLICY):
        self.now = 0.0
        self.sequence = 0
        self.pose = (0.0,) * DOF
        self.controller = OfflineJogController(ADAM_PRO_JOINTS, policy, clock=lambda: self.now)
        self.last = None

    def sample(self, *, follow=False, **changes):
        self.sequence = (self.sequence + 1) & 0xFFFFFFFF
        frames = self.controller.recorder.frames
        positions = frames[-1] if follow and frames else self.pose
        self.last = replace(RealLowState(
            positions, self.sequence, self.now, int(self.now * 1000), 0, (1,) * DOF,
            (100,) * DOF, (0.0,) * DOF, (0.0,) * DOF, (0.0,) * DOF,
        ), **changes)
        return self.last

    def interlocks(self, sample=None, **changes):
        selected = sample if sample is not None else self.last
        return replace(SimulatedInterlocks(selected.sequence, self.now + 0.2, True, True, True), **changes)

    def prepare(self, **changes):
        sample = self.sample(**changes)
        return self.controller.prepare(sample, self.interlocks())

    def jog(self, delta=0.1, joint=JOINT):
        return self.controller.jog(joint, delta, self.interlocks())

    def tick(self, *, follow=True, seconds=0.1, **changes):
        self.now += seconds
        sample = self.sample(follow=follow, **changes)
        self.controller.tick(sample, self.interlocks())

    def arrive(self):
        for _ in range(10):
            self.tick()
            if self.controller.state == "HOLDING":
                break


class OfflineJogTests(unittest.TestCase):
    def setUp(self):
        self.scenario = Scenario()
        self.jog = self.scenario.controller
        self.recorder = self.jog.recorder

    def start(self):
        self.assertIsNone(self.scenario.prepare())
        self.assertIsNone(self.scenario.jog())

    def test_validates_whole_layout_and_legacy_indices(self):
        self.assertEqual(arm_indices(ADAM_PRO_JOINTS)["elbow_Left"], 20)
        self.assertEqual(arm_indices(ADAM_PRO_JOINTS)[JOINT], INDEX)
        legacy = ADAM_PRO_JOINTS[:15] + ADAM_PRO_JOINTS[17:] + ADAM_PRO_JOINTS[15:17]
        reordered_legs = ADAM_PRO_JOINTS[1::-1] + ADAM_PRO_JOINTS[2:]
        for order in (legacy, ADAM_PRO_JOINTS[:-1], reordered_legs):
            with self.subTest(order=order):
                with self.assertRaisesRegex(ValueError, "joint layout"):
                    arm_indices(order)

    def test_plan_relative_to_measured_pose_and_bounded(self):
        pose = replace_joint(self.scenario.pose, INDEX, -0.5)
        plan = plan_jog(INDEX, -0.2, pose, -1.0, 1.0, 0.4)
        self.assertAlmostEqual(plan.target, -0.7)
        self.assertEqual(plan.next_frame(pose, 0.05), replace_joint(pose, INDEX, -0.55))
        for delta, reason in ((-0.55, "invalid_step"), (-0.2, "joint_limit"),
                              (0.0, "invalid_step"), (True, "invalid_step"), (float("nan"), "invalid_step")):
            with self.subTest(delta=delta):
                with self.assertRaisesRegex(ValueError, reason):
                    plan_jog(INDEX, delta, pose, -0.6, 1.0, 0.4)

    def test_frames_hold_whole_pose_and_limit_selected_increment(self):
        reference = tuple(index / 100 for index in range(DOF))
        self.scenario.pose = reference
        self.start()
        self.scenario.arrive()
        self.assertEqual(self.jog.state, "HOLDING")
        previous = reference
        for frame in self.recorder.frames:
            self.assertEqual(frame[:INDEX] + frame[INDEX + 1:], reference[:INDEX] + reference[INDEX + 1:])
            self.assertLessEqual(abs(frame[INDEX] - previous[INDEX]), 0.05 + 1e-10)
            previous = frame
        self.assertAlmostEqual(previous[INDEX], reference[INDEX] + 0.1)
        self.scenario.tick()
        self.assertEqual(self.recorder.frames[-2], self.recorder.frames[-1])
        self.assertIsNone(self.scenario.jog(-0.1, "elbow_Left"))
        self.scenario.tick()
        self.assertEqual(self.recorder.frames[-1][INDEX], previous[INDEX])

    def test_rejects_failed_interlocks_and_busy_owner_before_writes(self):
        checks = (("motion_authorized", "motion_not_authorized"), ("mode_allowed", "mode_not_allowed"),
                  ("device_healthy", "device_health_unverified"), ("valid_until", "interlocks_unverified"))
        for field, reason in checks:
            with self.subTest(field=field):
                sample = self.scenario.sample()
                self.scenario.now += 0.01
                self.assertEqual(self.jog.prepare(sample, self.scenario.interlocks(sample, **{field: False})), reason)
        self.assertTrue(self.recorder.acquire("other-session"))
        self.scenario.now += 0.01
        self.assertEqual(self.scenario.prepare(), "resource_busy")
        self.assertEqual(self.recorder.frames, [])

    def test_prepare_rejects_unhealthy_feedback_and_moving_body(self):
        checks = (({"q": None}, "feedback_invalid"), ({"tau_est": (float("inf"),) * DOF}, "feedback_invalid"),
                  ({"received_at": -1}, "feedback_stale"), ({"q": (2.0,) * DOF}, "measured_joint_limit"),
                  ({"dq": (0.2,) * DOF}, "body_not_still"))
        self.assertEqual(self.jog.prepare(None, None), "feedback_missing")
        for values, reason in checks:
            with self.subTest(values=values):
                self.scenario.now += 0.1
                self.assertEqual(self.scenario.prepare(**values), reason)
        self.assertIsNone(self.recorder.owner)

    def test_command_generation_does_not_imply_measured_arrival(self):
        self.start()
        for _ in range(5):
            self.scenario.tick(follow=False)
        self.assertTrue(self.jog.command_generated)
        self.assertFalse(self.jog.measured_arrival)
        self.assertEqual(self.jog.state, "MOVING")
        while self.jog.state == "MOVING":
            self.scenario.tick(follow=False)
        self.assertEqual(self.jog.fault, "motion_timeout")

    def test_arrival_uses_distinct_post_command_samples_velocity_and_stability(self):
        self.start()
        self.scenario.tick()
        self.scenario.tick()
        self.assertTrue(self.jog.command_generated)
        self.assertFalse(self.jog.measured_arrival)
        self.scenario.tick()
        self.assertEqual(self.jog.arrival.count, 1)
        self.scenario.now += 0.05
        replay = replace(self.scenario.last, received_at=self.scenario.now)
        self.jog.tick(replay, self.scenario.interlocks(replay))
        self.assertEqual(self.jog.arrival.count, 1)
        self.scenario.tick(dq=replace_joint(self.scenario.pose, INDEX, 0.05))
        self.assertEqual(self.jog.arrival.count, 0)
        self.scenario.tick(seconds=0.02)
        self.scenario.tick(seconds=0.02)
        self.scenario.tick(seconds=0.02)
        self.assertEqual(self.jog.arrival.count, 3)
        self.assertEqual(self.jog.state, "MOVING")
        self.scenario.tick(seconds=0.115)
        self.assertTrue(self.jog.measured_arrival)
        self.assertEqual(self.jog.state, "HOLDING")

    def test_replayed_and_reordered_feedback_cannot_extend_freshness(self):
        self.start()
        accepted = self.scenario.last
        for sequence in (accepted.sequence, (accepted.sequence - 1) & 0xFFFFFFFF, accepted.sequence):
            self.scenario.now += 0.1
            replay = replace(accepted, sequence=sequence, received_at=self.scenario.now)
            self.jog.tick(replay, self.scenario.interlocks(accepted))
        self.assertEqual(self.jog.fault, "feedback_stale")

    def test_forward_tick_wrap_remains_valid(self):
        self.scenario.sequence = 0xFFFFFFFE
        self.start()
        self.scenario.tick()
        self.assertEqual(self.jog.sample.sequence, 0)
        self.assertEqual(self.jog.state, "MOVING")

    def test_non_target_position_and_speed_are_monitored(self):
        pose = self.scenario.pose
        sample = self.scenario.sample(q=replace_joint(pose, 0, 0.05),
                                      dq=replace_joint(pose, 16, 0.11))
        self.assertEqual(non_target_motion(sample, pose, INDEX, 0.04, 0.1), (0, 16))
        self.scenario.now += 0.01
        self.start()
        self.scenario.arrive()
        before = len(self.recorder.frames)
        self.scenario.tick(dq=replace_joint(pose, 16, 0.11))
        self.assertEqual(self.jog.fault, "non_target_motion")
        self.assertEqual(self.jog.diagnostic(JOINT)["non_target_joints"], ["neckPitch"])
        self.assertEqual(len(self.recorder.frames), before)

    def test_lost_target_hold_latches_fault(self):
        self.start()
        self.scenario.arrive()
        self.scenario.tick(dq=replace_joint(self.scenario.pose, INDEX, 0.11))
        self.assertEqual(self.jog.fault, "target_hold_lost")
        diagnostic = self.jog.diagnostic(JOINT)
        self.assertTrue(diagnostic["measured_arrival"])
        self.assertFalse(diagnostic["holding"])

    def test_stop_and_release_confirmation_are_distinct_and_reacquire_resamples(self):
        self.start()
        self.scenario.tick()
        owner = self.jog.owner
        frame_count = len(self.recorder.frames)
        self.jog.stop()
        self.assertEqual(self.jog.state, "STOPPING")
        self.assertFalse(self.jog.released)
        self.scenario.tick()
        self.assertEqual(self.jog.state, "STOPPING")
        self.assertEqual(self.scenario.jog(), "not_ready")
        self.assertFalse(self.recorder.acknowledge_release("old-owner"))
        self.assertTrue(self.recorder.acknowledge_release(owner))
        self.scenario.tick()
        self.assertTrue(self.jog.released)
        self.assertEqual(self.jog.state, "IDLE")
        self.assertEqual(len(self.recorder.frames), frame_count)
        self.scenario.now += 0.1
        self.scenario.pose = (0.25,) * DOF
        self.assertIsNone(self.scenario.prepare())
        self.assertEqual(self.jog.command, self.scenario.pose)
        self.assertFalse(self.jog.released)

    def test_lost_authority_and_interlock_failures_stop_while_holding(self):
        for code in ("authority_lost", "motion_not_authorized", "device_health_unverified", "mode_not_allowed"):
            with self.subTest(code=code):
                scenario = Scenario()
                scenario.prepare()
                scenario.jog()
                scenario.arrive()
                ctl = scenario.controller
                frames = len(ctl.recorder.frames)
                overrides = {"motion_not_authorized": {"motion_authorized": False},
                             "device_health_unverified": {"device_healthy": False},
                             "mode_not_allowed": {"mode_allowed": False}}
                if code == "authority_lost":
                    ctl.recorder.owner = "another-controller"
                scenario.now += 0.1
                sample = scenario.sample(follow=True)
                ctl.tick(sample, scenario.interlocks(sample, **overrides.get(code, {})))
                self.assertEqual(ctl.fault, code)
                self.assertEqual(len(ctl.recorder.frames), frames)
                if code == "authority_lost":
                    self.assertFalse(ctl.recorder.acknowledge_release(ctl.owner))

    def test_write_failure_and_missing_release_ack_are_independent_faults(self):
        self.start()
        self.recorder.fail_write = True
        self.scenario.tick()
        self.assertEqual(self.jog.fault, "write_failed")
        self.assertEqual(self.recorder.frames, [])
        self.scenario.tick(seconds=0.3)
        self.assertEqual(self.jog.release_error, "release_unconfirmed")
        self.assertFalse(self.jog.released)
        self.assertTrue(self.recorder.acknowledge_release(self.jog.owner))
        self.scenario.tick()
        self.assertTrue(self.jog.released)
        self.assertEqual(self.jog.state, "FAULT")

    def test_release_request_failure_stays_faulted_and_sends_no_more_targets(self):
        self.start()
        self.recorder.fail_release = True
        self.jog.stop()
        self.scenario.tick()
        self.assertEqual(self.jog.state, "FAULT")
        self.assertEqual(self.jog.release_error, "release_request_failed")
        self.assertFalse(self.jog.released)
        self.assertEqual(self.recorder.frames, [])

    def test_first_observation_of_release_after_deadline_stays_faulted(self):
        self.start()
        self.jog.stop()
        self.scenario.now += POLICY.release_timeout_s + 0.01
        self.assertTrue(self.recorder.acknowledge_release(self.jog.owner))
        self.scenario.tick(seconds=0)
        self.assertTrue(self.jog.released)
        self.assertEqual(self.jog.release_error, "release_unconfirmed")
        self.assertEqual(self.jog.state, "FAULT")
        self.assertEqual(self.scenario.prepare(), "not_idle")
        self.assertEqual(self.recorder.frames, [])

    def test_cycle_overrun_stops_without_catchup_frame(self):
        self.start()
        self.scenario.tick(seconds=0.2)
        self.assertEqual(self.jog.fault, "cycle_timing_invalid")
        self.assertEqual(self.recorder.frames, [])

    def test_invalid_feedback_while_moving_hides_previous_diagnostics(self):
        self.start()
        self.scenario.tick()
        self.scenario.tick(dq=(float("nan"),) * DOF)
        diagnostic = self.jog.diagnostic(JOINT)
        self.assertEqual(diagnostic["fault"], "feedback_invalid")
        self.assertIsNone(diagnostic["q_rad"])
        self.assertIsNone(diagnostic["feedback_sequence"])
        self.assertEqual(len(self.recorder.frames), 1)

    def test_offline_controller_cannot_be_selected_as_driver_mode(self):
        with self.assertRaisesRegex(ValueError, "only mode=dry_run or mode=real_read_only"):
            configured_jog_mode({"variant": "pro", "plugins": {
                "arm_jog": {"enabled": True, "mode": "offline_motion"},
            }})


def demo_report():
    scenario = Scenario()
    controller = scenario.controller
    steps = []

    def snapshot():
        steps.append(controller.diagnostic(JOINT))

    scenario.prepare()
    snapshot()
    scenario.jog()
    scenario.tick()
    snapshot()
    scenario.tick()
    snapshot()
    scenario.arrive()
    snapshot()
    controller.stop()
    snapshot()
    controller.recorder.acknowledge_release(controller.owner)
    scenario.tick()
    snapshot()

    fault_scenario = Scenario()
    fault_scenario.prepare()
    fault_scenario.jog()
    fault_scenario.tick(dq=replace_joint(fault_scenario.pose, 16, 0.25))
    steps.append(fault_scenario.controller.diagnostic(JOINT))
    return {"schema": "adam-jog-offline/1", "steps": steps}


if __name__ == "__main__":
    if sys.argv[1:] == ["--diagnostics"]:
        print(json.dumps(demo_report(), ensure_ascii=False, indent=2, allow_nan=False))
    else:
        unittest.main()
