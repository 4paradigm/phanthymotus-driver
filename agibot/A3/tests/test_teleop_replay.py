"""回放走正式总线，实测、发布、停稳确认和时钟全部由离线测试提供。"""

from dataclasses import replace
from pathlib import Path
import sys
import tempfile
import unittest
from unittest.mock import Mock


sys.path.insert(0, str(Path(__file__).resolve().parents[3]))
from agibot.A3.teleop_kinematics import JOINT_NAMES
from agibot.A3.teleop_output import ControlObservation, RobotReferenceBus
from agibot.A3.teleop_replay import Replay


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


class ReplayTest(ReplayFixture):
    def start(self, frames=((0, 0.), (10, .004))):
        self.replay = Replay("demo", [(t * 1_000_000, pose(q)) for t, q in frames],
                             self.bus, clock=lambda: self.now)

    def assert_stops(self, reason, **tick):
        self.assertEqual(self.tick(**tick), reason)
        self.assertFalse(self.replay.active)
        self.assertIsNone(self.bus.owner)
        self.stop_ack.assert_called_once()

    def test_accelerated_reference_peak_matches_fast_trajectory_fixture(self):
        # PICO_PREVIEW.md 的快轨迹。每 10 ms 走 0.010 rad，2 倍对应 2 rad/s。
        frames = [(i * 10_000_000, pose(i * .010, -i * .010)) for i in range(101)]
        self.replay = Replay("fast", frames, self.bus, clock=lambda: self.now, speed_scale=2.)
        samples = []
        for _ in range(220):
            reason = self.tick(ms=5)
            if len(self.writes) > len(samples):
                samples.append((self.now, self.last_position))
            if not self.replay.active:
                break
        self.assertEqual(reason, "replay_completed")
        self.assertEqual(samples[-1][1], frames[-1][1])
        peak = max(abs(q - p) * 1e9 / (end - start)
                   for (start, first), (end, second) in zip(samples, samples[1:])
                   for p, q in zip(first, second))
        self.assertAlmostEqual(peak, 2.)
        self.assertIsNone(self.bus.owner)

    def test_dense_recording_limits_references_by_applied_speed(self):
        # 导入轨迹每 4 ms 一帧。原始斜率达到或超过 2 rad/s 时，2 倍请求
        # 退回原速，此时实际写出的参考仍受 0.5 rad/s 约束。
        for step, requested, applied, peak in ((.005, 1., 1., .5), (.005, 2., 1.6, 2.),
                                               (.008, 2., 1., .5), (.009, 2., 1., .5)):
            with self.subTest(step=step, requested=requested):
                frames = [(i * 4_000_000, pose(right=-i * step)) for i in range(11)]
                self.writes.clear()
                self.replay = Replay("dense", frames, self.bus, clock=lambda: self.now, speed_scale=requested)
                self.assertEqual(self.replay.speed_info()["speed_scale"], applied)
                for _ in range(25):
                    reason = self.tick(ms=10)
                    if not self.replay.active:
                        break
                self.assertEqual(reason, "replay_completed")
                wrist = [position[-1] for _, position, _, _ in self.writes]
                self.assertEqual(wrist[-1], frames[-1][1][-1])
                self.assertAlmostEqual(max(abs(b - a) for a, b in zip(wrist, wrist[1:])) / .010, peak)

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
        self.assert_stops("command_deadline_missed", ms=30)
        self.assertEqual(len(self.writes), 2)

    def reach_last_frame(self):
        self.start()
        self.tick()
        self.assertEqual(self.tick(), "settling")

    def test_late_writer_fault_during_confirmed_cut_prevents_false_completion(self):
        self.reach_last_frame()
        self.stop_ack.return_value = {"confirmed": True, "write_error": "arm_command_expired"}
        self.assert_stops("arm_command_expired")
        with self.assertRaisesRegex(ValueError, "arm_output_recovery_required"):
            self.bus.claim()

    def test_unconfirmed_stop_takes_priority_over_writer_fault(self):
        self.reach_last_frame()
        self.stop_ack.return_value = {"confirmed": False, "write_error": "arm_command_expired"}
        self.assertEqual(self.tick(), "arm_stop_unconfirmed")
        self.assertIsNotNone(self.bus.owner)

    def test_expiry_diagnostics_identify_the_queued_frame_and_binding_deadline(self):
        self.reach_last_frame()
        end = self.now
        self.assertEqual(self.tick(age=149_000_000), "settling")
        self.assertEqual(self.replay.command_timing(end, end + 20_000_001)["source_index"], 1)
        self.assertEqual(self.replay.command_timing(self.now, self.now + 1_000_000)["deadline_source"], "feedback")
        for _ in range(48):
            self.assertEqual(self.tick(measured=pose(.05)), "settling")
        self.assertEqual(self.replay.command_timing(self.now, end + 500_000_000)["deadline_source"], "end_settle")
        self.assertEqual(self.replay.command_timing(end, end + 20_000_001), {})
        self.assertEqual(self.tick(measured=pose(.05)), "replay_end_pose_timeout")

    def test_unconfirmed_stop_retains_owner_and_never_resumes(self):
        self.reach_last_frame()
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


if __name__ == "__main__":
    unittest.main()
