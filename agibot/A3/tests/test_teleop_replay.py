"""回放走正式总线，实测、发布、停稳确认和时钟全部由离线测试提供。"""

from dataclasses import replace
from pathlib import Path
import sys
import tempfile
import unittest
from unittest.mock import Mock


sys.path.insert(0, str(Path(__file__).resolve().parents[3]))
from agibot.A3.teleop_executor import OfflineBus
from agibot.A3.teleop_kinematics import JOINT_NAMES
from agibot.A3.teleop_output import ControlObservation, RobotReferenceBus
from agibot.A3.teleop_replay import COMPLETION_TIMEOUT, Replay


def pose(left=0., right=0.):
    return (left,) + (0.,) * 12 + (right,)


class ReplayFixture(unittest.TestCase):
    """Drive Replay with a simulated clock, in-memory output and a temporary arm lock."""

    def setUp(self):
        directory = tempfile.TemporaryDirectory()
        self.addCleanup(directory.cleanup)
        self.now = 1_000_000_000
        self.state = ControlObservation("test", self.now, True, False, True, True, "mock")
        self.writes = []
        self.stop_ack = Mock(return_value={"confirmed": True})
        self.bus = RobotReferenceBus(
            publish=self.publish,
            observe=lambda: replace(self.state, observed_ns=self.now), stop_strategy=self.stop_ack,
            clock_id="test", clock=lambda: self.now, lock_path=Path(directory.name) / "arm.lock")
        self.addCleanup(self.cleanup)

    def cleanup(self):
        self.bus.stop_strategy = lambda: {"confirmed": True}
        self.bus.release(self.bus.owner)

    def publish(self, *command):
        self.last_position = command[1]
        self.writes.append(command)

    def tick(self, ms=10, measured=None, age=0):
        self.now += ms * 1_000_000
        if measured is None:
            measured = self.last_position if self.writes else pose()
        self.replay.tick(measured, self.now - age)
        return self.replay.status()["reason"]

    def finish_replay(self, ms, max_ticks):
        for _ in range(max_ticks):
            if not self.replay.active:
                break
            self.tick(ms)
        self.assertEqual(self.replay.reason, "replay_completed")


class ReplayTest(ReplayFixture):
    def start(self, frames=((0, 0.), (10, .004))):
        self.replay = Replay("demo", [(t * 1_000_000, pose(q)) for t, q in frames],
                             self.bus, clock=lambda: self.now)

    def test_first_pose_ramp_holds_and_completion_requires_new_feedback_and_confirmed_release(self):
        self.start(((0, 0.), (20, 0.), (30, .004)))
        self.assertIsNone(self.bus.owner)
        self.assertEqual(self.tick(measured=pose(.002)), "moving_to_start")
        self.assertEqual(self.writes[0], (JOINT_NAMES, pose(.001), pose(), pose()))
        self.tick(ms=5)
        self.assertEqual(len(self.writes), 1)
        self.assertEqual(self.tick(ms=5), "replaying")
        self.assertEqual(self.replay.status()["frame"], 1)
        self.tick()
        self.tick()
        self.assertEqual(self.tick(), "settling")
        self.assertEqual([q[0] for _, q, _, _ in self.writes], [.001, 0., 0., 0., .004])
        self.assertEqual(self.tick(age=10_000_000), "settling")
        self.stop_ack.assert_not_called()
        self.assertEqual(self.tick(), "replay_completed")
        self.assertEqual(self.replay.status(), {"filename": "demo", "active": False,
                         "reason": "replay_completed", "frame": 3, "frames": 3})
        self.assertIsNone(self.bus.owner)
        self.replay.stop()
        self.tick()
        self.stop_ack.assert_called_once()
        self.assertEqual(len(self.writes), 6)

    def test_interpolates_by_original_timestamps_and_caps_real_step_without_skipping_frames(self):
        self.start(((0, 0.), (20, .01), (35, .0025), (45, -.0025)))
        self.tick()
        self.tick(ms=12)
        self.assertAlmostEqual(self.writes[-1][1][0], .006)
        self.assertEqual(self.replay.status()["frame"], 1)
        self.tick(ms=25)  # 已过第三帧时刻，先到达第二帧。
        self.assertEqual(self.writes[-1][1][0], .01)
        self.tick()
        self.assertAlmostEqual(self.writes[-1][1][0], .005)
        self.assertEqual(self.replay.status()["frame"], 2)
        self.tick()
        self.assertEqual(self.writes[-1][1][0], .0025)
        self.assertEqual(self.tick(), "settling")
        self.assertEqual(self.writes[-1][1][0], -.0025)

    def test_long_path_keeps_t3d0_hard_limits_without_fixed_excursion_cap(self):
        self.start([(i * 10, i * .005) for i in range(101)])
        for _ in range(101):
            self.tick()
        self.assertEqual(self.replay.status()["frame"], 101)
        self.assertEqual(self.writes[-1][1][0], .5)
        self.assertEqual(self.tick(), "replay_completed")

    def test_both_arms_approach_from_feedback_before_the_recording_clock_starts(self):
        self.start(((0, 0.), (20, .01)))
        measured = pose(.12)[:7] + pose(-.18)[:7]
        for ms in [10, 15, 25] + [10] * 180:
            reason = self.tick(ms=ms, measured=measured)
            command = self.writes[-1][1]
            step = .1 * min(ms, 20) / 1000
            for previous, current in zip(measured, command):
                self.assertAlmostEqual(abs(current - previous), min(abs(previous), step))
                self.assertLessEqual(abs(current), abs(previous))
            if reason == "replaying":
                break
            self.assertEqual(reason, "moving_to_start")
            self.assertEqual(self.replay.status()["frame"], 0)
            measured = command
        self.assertEqual(self.writes[-1][1], pose())
        self.assertEqual(self.replay.status()["frame"], 1)
        self.assertEqual(self.tick(), "replaying")
        self.assertEqual(self.writes[-1][1], pose(.005))
        self.assertEqual(self.tick(), "settling")
        self.assertEqual(self.writes[-1][1], pose(.01))
        self.assertEqual(self.tick(), "replay_completed")

    def test_full_range_approach_and_all_3001_frames_fit_with_slow_ticks_and_settling(self):
        frames = [(i * 10, 2.875 - .005 * (i % 2)) for i in range(3001)]
        for ms in (15, 30):
            with self.subTest(ms=ms):
                self.writes.clear()
                began = self.now
                self.start(frames)
                self.tick(ms, measured=pose(-2.875))
                for _ in range(4000):
                    if self.writes[-1][1] == pose(2.875):
                        break
                    lag = pose(2.825) if self.writes[-1][1][0] > 2.85 else None
                    self.tick(ms, measured=lag)
                self.assertEqual(self.writes[-1][1], pose(2.875))
                for _ in range(450 // ms):
                    self.assertEqual(self.tick(ms, measured=pose(2.825)), "moving_to_start")
                self.assertEqual(self.tick(ms), "replaying")
                deadline = self.replay._expires
                self.assertLess(deadline - began, COMPLETION_TIMEOUT * 1_000_000_000)
                for _ in range(3000):
                    self.tick(ms)
                self.assertEqual([q[0] for _, q, _, _ in self.writes[-3001:]], [q for _, q in frames])
                for _ in range(450 // ms):
                    self.assertEqual(self.tick(ms, measured=pose(2.825)), "settling")
                self.assertEqual(self.tick(ms), "replay_completed")
                self.assertEqual(self.replay._expires, deadline)
                self.assertGreater(self.now - began, 90_000_000_000)
                self.assertIsNone(self.bus.owner)

    def test_ten_minutes_at_100hz_can_play_to_completion_after_a_slow_approach(self):
        began = self.now
        self.start([(i * 10, .2) for i in range(60_001)])
        self.tick(ms=15, measured=pose(-.2))
        self.finish_replay(ms=15, max_ticks=61_000)
        self.assertEqual(self.replay.status()["frame"], 60_001)
        self.assertGreater(self.now - began, 900_000_000_000)
        self.assertLess(self.replay._expires - began, COMPLETION_TIMEOUT * 1_000_000_000)
        self.assertIsNone(self.bus.owner)

    def test_short_recording_keeps_original_total_timeout(self):
        self.start()
        self.assertEqual(self.tick(), "replaying")
        self.assertEqual(self.tick(ms=89_990), "replay_timeout")
        self.stop_ack.assert_called_once()

    def test_delayed_start_feedback_holds_origin_until_a_new_sample_arrives(self):
        self.start()
        for _ in range(60):
            self.assertEqual(self.tick(measured=pose(.06)), "moving_to_start")
        self.assertEqual(self.writes[-1][1], pose())
        self.assertEqual(self.tick(age=10_000_000), "moving_to_start")
        self.assertEqual(self.tick(), "replaying")
        self.assertEqual(self.writes[-1][1], pose())
        self.assertEqual(self.tick(), "settling")
        self.assertEqual(self.tick(), "replay_completed")

    def test_start_pose_timeout_never_advances_the_recording(self):
        self.start()
        for _ in range(60 + 49):
            self.assertEqual(self.tick(measured=pose(.06)), "moving_to_start")
        self.assertEqual(self.tick(measured=pose(.06)), "replay_start_pose_timeout")
        self.assertEqual(self.replay.status()["frame"], 0)
        self.assertEqual(self.writes[-1][1], pose())
        self.assertIsNone(self.bus.owner)
        self.stop_ack.assert_called_once()

    def test_bad_positions_and_times_cannot_claim(self):
        with self.assertRaisesRegex(ValueError, "live_reference_bus_required"):
            Replay("demo", [(0, pose()), (1, pose())], OfflineBus())
        with self.assertRaisesRegex(ValueError, "trajectory_time"):
            self.start(((0, 0.), (0, 0.)))
        # 肩 roll 比接口四舍五入的 -0.08727 更早达到 URDF 硬限位。
        outside = (0., -.087268) + (0.,) * 12
        with self.assertRaisesRegex(ValueError, "arm_joint_limit"):
            Replay("bad", [(0, pose()), (10_000_000, outside)], self.bus)
        for measured, age, reason in ((pose(float("nan")), 0, "invalid_arm_joints"),
                                      (outside, 0, "arm_joint_limit"),
                                      (pose(), -1, "arm_feedback_stale"),
                                      (pose(), 150_000_000, "arm_feedback_stale")):
            self.start()
            self.assertEqual(self.tick(measured=measured, age=age), reason)
            self.assertFalse(self.replay.active)
        self.assertIsNone(self.bus.owner)
        self.assertFalse(self.writes)

    def test_lease_contention_and_unverified_controls_fail_closed(self):
        owner = self.bus.claim()
        self.start()
        self.assertEqual(self.tick(), "arm_output_busy")
        self.assertEqual(owner, self.bus.owner)
        self.bus.release(owner)
        self.state = replace(self.state, motion_player_stopped=False)
        self.start()
        self.assertEqual(self.tick(), "real_control_conditions_unverified")
        self.assertFalse(self.writes)
        self.stop_ack.assert_not_called()

    def test_stop_before_claim_and_while_approaching_the_start_are_terminal(self):
        self.start()
        self.replay.stop()
        self.assertEqual(self.tick(), "stopped")
        self.assertFalse(self.writes)
        self.start()
        self.assertEqual(self.tick(measured=pose(.65)), "moving_to_start")
        self.assertAlmostEqual(self.writes[-1][1][0], .649)
        self.replay.stop()
        self.replay.stop()
        self.assertEqual(self.tick(), "stopped")
        self.assertIsNone(self.bus.owner)
        self.assertEqual(len(self.writes), 1)
        self.stop_ack.assert_called_once()

    def test_estop_and_feedback_faults_stop_before_next_output(self):
        for initial in (0., .4):
            for fault in ("real_control_conditions_unverified", "arm_feedback_deviation",
                          "arm_feedback_stale", "command_deadline_missed"):
                with self.subTest(initial=initial, fault=fault):
                    self.state = replace(self.state, estop=False)
                    self.start()
                    self.tick(measured=pose(initial))
                    before = len(self.writes)
                    self.state = replace(self.state, estop=fault == "real_control_conditions_unverified")
                    reason = self.tick(ms=31 if fault == "command_deadline_missed" else 10,
                                       measured=pose(initial + .151 if fault == "arm_feedback_deviation" else initial),
                                       age=150_000_000 if fault == "arm_feedback_stale" else 0)
                    self.assertEqual(reason, fault)
                    self.assertEqual(len(self.writes), before)
                    self.assertIsNone(self.bus.owner)
        self.assertEqual(self.stop_ack.call_count, 8)

    def test_gap_and_total_deadlines(self):
        self.start()
        self.assertEqual(self.tick(ms=90_000), "replay_timeout")
        self.assertFalse(self.writes)
        self.start(((0, 0.), (100, 0.)))
        self.tick()
        self.assertEqual(self.tick(ms=30), "replaying")
        self.now += 1
        self.assertEqual(self.tick(ms=30), "command_deadline_missed")
        self.assertEqual(len(self.writes), 2)
        self.stop_ack.assert_called_once()

    def test_record_deadline_still_applies_after_a_slow_control_observation(self):
        self.start()
        self.tick()

        def delayed():
            self.now += 21_000_000
            return replace(self.state, observed_ns=self.now)

        self.bus.observe = delayed
        self.assertEqual(self.tick(), "invalid_real_joint_frame")
        self.assertEqual(len(self.writes), 1)
        self.stop_ack.assert_called_once()

    def test_final_position_timeout_never_claims_completion(self):
        self.start()
        self.tick()
        self.tick()
        for _ in range(49):
            self.assertEqual(self.tick(measured=pose(.05)), "settling")
        self.assertEqual(self.tick(measured=pose(.05)), "replay_end_pose_timeout")
        self.stop_ack.assert_called_once()

    def test_estop_after_last_frame_is_not_a_successful_replay(self):
        self.start()
        self.tick()
        self.assertEqual(self.tick(), "settling")
        self.state = replace(self.state, estop=True)
        self.assertEqual(self.tick(), "real_control_conditions_unverified")
        self.assertFalse(self.replay.active)
        self.assertEqual(len(self.writes), 2)
        self.stop_ack.assert_called_once()

    def test_unconfirmed_stop_retains_owner_and_never_resumes(self):
        self.start()
        self.tick()
        self.tick()
        self.stop_ack.return_value = {"confirmed": False}
        self.assertEqual(self.tick(), "arm_stop_unconfirmed")
        self.assertIsNotNone(self.bus.owner)
        self.assertFalse(self.replay.active)
        self.stop_ack.return_value = {"confirmed": True}
        self.replay.stop()
        self.assertIsNone(self.bus.owner)
        self.tick()
        self.assertEqual(len(self.writes), 2)
        self.assertEqual(self.stop_ack.call_count, 2)

    def test_publication_failure_triggers_stop_ack(self):
        self.start()
        self.bus.publish = Mock(side_effect=OSError("failed_publish"))
        self.assertEqual(self.tick(), "failed_publish")
        self.assertIsNone(self.bus.owner)
        self.assertEqual(self.bus.fault, "arm_write_result_unknown")
        self.stop_ack.assert_called_once()


if __name__ == "__main__":
    unittest.main()
