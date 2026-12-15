"""离线核对实际发令位置、录制时钟与倍率变化。"""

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

    def test_invalid_request_neither_claims_nor_changes_current_tempo(self):
        self.start(line())
        for bad in (False, True, None, "1", 0, .499, 2.001, float("nan"), float("inf")):
            for call in (validate_speed_scale, self.replay.set_speed,
                         lambda v: Replay("bad", line(), self.bus, speed_scale=v)):
                with self.assertRaisesRegex(ValueError, "^invalid_speed_scale$"):
                    call(bad)
        self.assertIsNone(self.bus.owner)
        self.assertEqual(self.replay.speed_info(), {
            "active": True, "requested_speed_scale": 1., "speed_scale": 1., "current_speed_scale": 1.,
            "min_speed_scale": .5, "max_speed_scale": 2.})

    def test_peak_joint_on_either_arm_caps_request_and_preserves_original_output_limit(self):
        frames = [(0, pose()), (10_000_000, pose(.001, .001)), (25_000_000, pose(.001, .007))]
        self.assertEqual(recording_speed_bounds(frames), (.5, 1.25))
        self.start(frames, 2.)
        self.assertEqual(self.replay.status()["current_speed_scale"], 1.25)
        self.assertEqual(self.replay.set_speed(2.)["requested_speed_scale"], 2.)
        self.assertEqual(self.replay.speed_info()["speed_scale"], 1.25)
        self.tick()
        self.tick()
        self.assertEqual(self.tick(), "settling")
        self.assertEqual(self.writes[-1], frames[-1][1])
        self.assertEqual(self.tick(), "replay_completed")
        # 时间戳偏密的旧录制仍由原逐拍限速保护，不再加速。
        self.start(line(1, step=.009), 2.)
        self.assertEqual(self.replay.speed_info()["max_speed_scale"], 1.)
        self.tick()
        self.tick()
        self.assertEqual(self.writes[-1], pose(.005))

    def test_hundred_hz_retiming_reaches_exact_end_at_fixed_output_cadence(self):
        for speed, ticks in ((.5, 200), (1., 100), (1.25, 80), (2., 50)):
            with self.subTest(speed=speed):
                self.start(line(step=.0025), speed)
                self.assertEqual(self.tick(), "replaying")
                for i in range(1, ticks + 1):
                    self.tick(5)
                    self.assertEqual(len(self.writes), i)
                    self.tick(5)
                    self.assertAlmostEqual(self.writes[-1][0], i * speed * .0025)
                self.assertEqual(self.replay.reason, "settling")
                self.assertEqual(self.replay.status()["frame"], 101)
                self.assertTrue(self.replay.status()["active"])
                self.assertFalse(self.replay.speed_info()["active"])
                with self.assertRaisesRegex(ValueError, "no_adjustable_replay"):
                    self.replay.set_speed(1.)
                self.assertEqual(self.tick(), "replay_completed")
                self.assertIsNone(self.bus.owner)
                with self.assertRaisesRegex(ValueError, "no_adjustable_replay"):
                    self.replay.set_speed(1.)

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
        self.start(line(step=.0025))
        self.assertEqual(self.tick(measured=pose(-.003)), "moving_to_start")
        self.assertTrue(self.replay.set_speed(2.)["active"])
        self.tick()
        self.assertEqual(self.tick(), "replaying")
        self.assertEqual(self.writes, [pose(-.002), pose(-.001), pose()])
        self.tick(12)
        self.assertAlmostEqual(self.writes[-1][0], .006)
        self.tick(30)
        self.assertAlmostEqual(self.writes[-1][0], .016)
        self.assertEqual(self.tick(31), "command_deadline_missed")
        self.assertIsNone(self.bus.owner)

    def test_mid_ramp_retarget_integrates_old_and_new_rate_without_jump(self):
        self.start(line(300))
        self.tick()
        expiry = self.replay._expires
        self.assertEqual(self.replay.set_speed(.5)["current_speed_scale"], 1.)
        for _ in range(10):
            self.tick()
        self.assertAlmostEqual(self.writes[-1][0], .009)
        self.assertAlmostEqual(self.replay.speed_info()["current_speed_scale"], .8)
        self.tick(5)
        self.assertAlmostEqual(self.replay.set_speed(2.)["current_speed_scale"], .79)
        self.tick(5)
        self.assertAlmostEqual(self.writes[-1][0], .009795)
        for _ in range(60):
            self.tick()
        self.assertAlmostEqual(self.replay.speed_info()["current_speed_scale"], 2.)
        self.assertAlmostEqual(self.writes[-1][0], .093795)
        self.assertEqual(self.replay._expires, expiry)
        self.replay.stop()
        self.assertFalse(self.replay.speed_info()["active"])

    def test_switch_from_delayed_default_playback_does_not_chase_old_targets(self):
        self.start(line())
        for _ in range(11):
            self.tick(20)
        self.assertAlmostEqual(self.writes[-1][0], .01)
        self.replay.set_speed(2.)
        self.tick()
        self.assertAlmostEqual(self.writes[-1][0], .01101)

    def test_settling_holds_the_last_speed_when_a_ramp_outlasts_the_recording(self):
        self.start(line(1))
        self.tick()
        self.replay.set_speed(2.)
        self.assertEqual(self.tick(), "settling")
        speed = self.replay.speed_info()
        self.assertAlmostEqual(speed["current_speed_scale"], 1.02)
        self.assertEqual(self.tick(measured=pose(.05)), "settling")
        self.assertEqual(self.replay.speed_info(), speed)
        self.assertEqual(self.tick(), "replay_completed")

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
        for initial in (1., 2.):
            self.start(frames, initial)
            self.tick(30)
            self.replay.set_speed(2.)
            expiry = self.replay._expires
            for _ in range(7000):
                if not self.replay.active:
                    break
                self.tick(30)
            self.assertEqual(self.replay.reason, "replay_completed")
            self.assertEqual(self.replay._expires, expiry)
            self.assertEqual(self.writes.count(pose(.001)), 220 * 6)

    def test_ten_minute_sparse_recording_can_slow_to_half_speed_after_start(self):
        self.start([(i * 300_000_000, pose()) for i in range(2001)])
        self.tick()
        started = self.now
        self.assertEqual(self.replay._expires - started, 600_530_000_000)
        self.replay.set_speed(.5)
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
