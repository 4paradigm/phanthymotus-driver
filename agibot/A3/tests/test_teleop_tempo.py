"""离线核对回放前设定的固定倍率、录制时钟和实际发令位置。"""

from pathlib import Path
import sys
import tempfile
import unittest

sys.path.insert(0, str(Path(__file__).resolve().parents[3]))
from agibot.A3.teleop_output import ControlObservation, RobotReferenceBus
from agibot.A3.teleop_replay import (COMPLETION_TIMEOUT, Replay, recording_speed_bounds,
                                     validate_speed_scale)


def pose(left=0., right=0.):
    return (left,) + (0.,) * 12 + (right,)


def line(count=100, step=.001):
    return [(i * 10_000_000, pose(i * step)) for i in range(count + 1)]


class ReplayTempoTest(unittest.TestCase):
    def setUp(self):
        directory = tempfile.TemporaryDirectory()
        self.addCleanup(directory.cleanup)
        self.now = 1_000_000_000
        self.writes = []
        self.bus = RobotReferenceBus(
            publish=lambda _, q, *_rest: self.writes.append(q),
            observe=lambda: ControlObservation("test", self.now, True, False, True, True, "clock"),
            stop_strategy=lambda: {"confirmed": True}, clock_id="test", clock=lambda: self.now,
            lock_path=Path(directory.name) / "arm.lock")
        self.addCleanup(lambda: self.bus.release(self.bus.owner))

    def start(self, frames, speed=1.):
        self.writes.clear()
        self.replay = Replay("demo", frames, self.bus, clock=lambda: self.now, speed_scale=speed)

    def tick(self, ms=10, measured=None):
        self.now += ms * 1_000_000
        if measured is None:
            measured = self.writes[-1] if self.writes else pose()
        self.replay.tick(measured, self.now)
        return self.replay.reason

    def test_invalid_initial_speed_never_claims_the_arms(self):
        for bad in (False, True, None, "1", 0, .499, 2.001, float("nan"), float("inf")):
            for call in (validate_speed_scale, lambda v: Replay("bad", line(), self.bus, speed_scale=v)):
                with self.assertRaisesRegex(ValueError, "^invalid_speed_scale$"):
                    call(bad)
        self.assertIsNone(self.bus.owner)

    def test_new_playback_defaults_to_original_speed_after_a_fast_clip(self):
        self.start(line(2), 2.)
        self.tick()
        self.assertEqual(self.tick(), "settling")
        self.assertEqual(self.tick(), "replay_completed")
        self.replay = Replay("next", line(), self.bus, clock=lambda: self.now)
        self.assertEqual(self.replay.speed_info(), {
            "active": True, "requested_speed_scale": 1., "speed_scale": 1., "current_speed_scale": 1.,
            "min_speed_scale": .5, "max_speed_scale": 2.})

    def test_peak_joint_on_either_arm_caps_request_at_two_rad_per_second(self):
        # 旧文件右腕 5 ms 走 0.008 rad，最快片段为 1.6 rad/s。
        frames = [(0, pose()), (10_000_000, pose(.001, .001)), (15_000_000, pose(.001, .009))]
        self.assertEqual(recording_speed_bounds(frames), (.5, 1.25))
        self.start(frames, 2.)
        self.assertEqual(self.replay.status()["current_speed_scale"], 1.25)
        self.assertEqual(self.replay.speed_info()["requested_speed_scale"], 2.)
        self.assertEqual(self.replay.speed_info()["speed_scale"], 1.25)
        self.tick()
        self.tick()
        self.assertEqual(self.tick(), "settling")
        self.assertEqual(self.writes[-1], frames[-1][1])
        self.assertEqual(self.tick(), "replay_completed")

    def test_slow_normal_and_capped_to_normal_replay_keep_original_step(self):
        # 旧文件单步未越界，但最快片段已超过 2 rad/s。
        frames = [(0, pose()), (4_000_000, pose(.009))]
        for requested in (.5, 1., 2.):
            with self.subTest(requested=requested):
                self.start(frames, requested)
                self.assertEqual(self.replay.speed_info()["max_speed_scale"], 1.)
                self.assertEqual(self.replay.speed_info()["speed_scale"], min(1., requested))
                self.tick()
                self.tick()
                self.assertEqual(self.writes[-1], pose(.005))
                self.assertEqual(self.tick(), "settling")
                self.assertEqual(self.tick(), "replay_completed")

    def test_double_speed_reaches_two_rad_per_second_without_changing_the_send_period(self):
        frames = [(i * 10_000_000, pose(.005 * i, -.01 * i)) for i in range(11)]
        self.start(frames, 2.)
        self.assertEqual(self.replay.speed_info()["speed_scale"], 2.)
        self.tick()
        for _ in range(5):
            self.tick()
        self.assertEqual(self.writes, [q for _, q in frames[::2]])
        self.assertEqual(self.tick(), "replay_completed")

    def test_hundred_hz_retiming_reaches_exact_end_at_fixed_output_cadence(self):
        for speed, ticks in ((.5, 200), (1., 100), (1.25, 80), (2., 50)):
            with self.subTest(speed=speed):
                self.start(line(step=.005), speed)
                self.assertEqual(self.tick(), "replaying")
                for i in range(1, ticks + 1):
                    self.tick(5)
                    self.assertEqual(len(self.writes), i)
                    self.tick(5)
                    self.assertAlmostEqual(self.writes[-1][0], i * speed * .005)
                self.assertEqual(self.replay.reason, "settling")
                self.assertEqual(self.replay.status()["frame"], 101)
                self.assertTrue(self.replay.status()["active"])
                self.assertEqual(self.replay.speed_info()["speed_scale"], speed)
                self.assertEqual(self.tick(), "replay_completed")
                self.assertIsNone(self.bus.owner)
                self.assertFalse(self.replay.speed_info()["active"])

    def test_reversals_and_right_angle_turns_are_not_skipped_at_double_speed(self):
        points = [pose(), pose(.002), pose(0.), pose(0., -.002), pose(.002, -.002)]
        self.start([(i * 10_000_000, p) for i, p in enumerate(points)], 2.)
        for _ in points:
            self.tick()
        self.assertEqual(self.writes, points)
        self.assertEqual(self.tick(), "replay_completed")

    def test_small_motion_on_another_axis_does_not_hide_a_corner(self):
        points = [pose(), (.002, 0., .0001) + (0.,) * 11, (.002, .002, .0002) + (0.,) * 11]
        self.start([(i * 10_000_000, p) for i, p in enumerate(points)], 2.)
        for _ in points:
            self.tick()
        self.assertEqual(self.writes, points)
        self.assertEqual(self.tick(), "replay_completed")

    def test_approach_is_unscaled_and_late_ticks_obey_actual_step_limit(self):
        self.start(line(step=.01), 2.)
        self.assertEqual(self.tick(measured=pose(-.003)), "moving_to_start")
        self.tick()
        self.assertEqual(self.tick(), "replaying")
        self.assertEqual(self.writes, [pose(-.002), pose(-.001), pose()])
        self.tick(12)
        self.assertAlmostEqual(self.writes[-1][0], .024)
        self.tick(30)
        self.assertAlmostEqual(self.writes[-1][0], .064)
        self.assertEqual(self.tick(31), "command_deadline_missed")
        self.assertIsNone(self.bus.owner)

    def test_failed_write_does_not_count_skipped_frames(self):
        self.start(line(), 2.)
        self.tick()
        self.bus.observe = lambda: None
        self.assertEqual(self.tick(), "real_control_conditions_unverified")
        self.assertEqual(self.replay.status()["frame"], 1)
        self.assertEqual(self.writes, [pose()])

    def test_fractional_remainder_survives_repeated_turns_between_ticks(self):
        frames = [(i * 23_000_000, pose(.002 * (i % 2))) for i in range(3001)]
        self.start(frames, 1.1)
        self.tick(20)
        began = self.now
        for _ in range(4500):
            if self.tick(20) != "replaying":
                break
        self.assertEqual(self.replay.reason, "settling")
        self.assertLessEqual(abs(self.now - began - frames[-1][0] / 1.1), 20_000_000)
        self.assertEqual(self.writes.count(pose(.002)), 1500)
        self.assertEqual(self.tick(), "replay_completed")

    def test_turns_interleaved_with_holds_keep_enough_time_when_retimed(self):
        frames = [(0, pose())]
        for _ in range(220):
            for i in range(12):
                frames.append((frames[-1][0] + 10_000_000, pose(0. if i % 2 else .001)))
            frames.append((frames[-1][0] + 300_000_000, pose()))
        self.start(frames, 2.)
        self.tick(30)
        expiry = self.replay._expires
        for _ in range(7000):
            if not self.replay.active:
                break
            self.tick(30)
        self.assertEqual(self.replay.reason, "replay_completed")
        self.assertEqual(self.replay._expires, expiry)
        self.assertEqual(self.writes.count(pose(.001)), 220 * 6)

    def test_ten_minute_sparse_recording_can_play_at_half_speed(self):
        self.start([(i * 300_000_000, pose()) for i in range(2001)], .5)
        self.tick()
        started = self.now
        expiry = self.replay._expires
        self.assertEqual(expiry - started, 1_260_500_000_000)
        for _ in range(40_010):
            if not self.replay.active:
                break
            self.tick(30)
        self.assertEqual(self.replay.reason, "replay_completed")
        self.assertGreater(self.now - started, 1_199_000_000_000)
        self.assertEqual(self.replay._expires, expiry)
        self.assertLess(expiry - started, COMPLETION_TIMEOUT * 1_000_000_000)


if __name__ == "__main__":
    unittest.main()
