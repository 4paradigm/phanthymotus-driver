"""离线核对回放前设定的固定倍率、录制时钟和实际发令位置。"""

from pathlib import Path
import sys
import unittest
from unittest.mock import patch

sys.path.insert(0, str(Path(__file__).resolve().parents[3]))
from agibot.A3 import teleop_bridge
from agibot.A3.teleop_replay import Replay, recording_speed_bounds
from agibot.A3.tests.test_teleop_replay import ReplayFixture, pose


def line(count=100, step=.001):
    return [(i * 10_000_000, pose(i * step)) for i in range(count + 1)]


class ReplayTempoTest(ReplayFixture):
    def publish(self, names, positions, velocities, efforts):
        self.last_position = positions
        self.writes.append(positions)

    def start(self, frames, speed=1.):
        self.writes.clear()
        self.replay = Replay("demo", frames, self.bus, clock=lambda: self.now, speed_scale=speed)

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

    def test_two_rad_s_only_for_accelerated_replay(self):
        # A 1 rad/s clip at 2x advances at most 0.02 rad in a 10 ms tick.
        frames = [(i * 5_000_000, pose(.005 * i)) for i in range(21)]
        for speed, first_step in ((.5, .005), (1., .005), (2., .02)):
            with self.subTest(speed=speed):
                self.start(frames, speed)
                self.tick()
                self.tick()
                self.assertAlmostEqual(self.writes[-1][0], first_step)
                self.replay.stop()
        # A peak already at the cap cannot accelerate. Retain the normal limiter.
        fast = [(i * 5_000_000, pose(.01 * i)) for i in range(9)]
        self.start(fast, 2.)
        self.assertEqual(self.replay.speed_info()["speed_scale"], 1.)
        self.tick()
        self.tick()
        self.assertAlmostEqual(self.writes[-1][0], .005)

    def test_bridge_receives_approach_then_effective_replay_limit(self):
        limits = []
        def send(*args, deadline_ns, rate_limit_rad_s):
            limits.append(rate_limit_rad_s)
            self.publish(*args)
        self.bus.forward_deadline = True
        self.bus.publish = send
        for speed, step, expected in ((.5, .005, .5), (1., .005, .5), (2., .005, 2.), (2., .02, .5)):
            with self.subTest(requested=speed, step=step):
                limits.clear()
                self.start(line(count=4, step=step), speed)
                self.tick(measured=pose(-.002))
                self.tick()
                self.tick()
                self.assertEqual(limits, [.1, .1, expected])
                self.replay.stop()

    def test_saturated_ramp_recovers_from_late_wakeups_without_missing_deadline(self):
        # Simulate IPC compression and 100 us of extra wait at each busy tick.
        rate = teleop_bridge._ReferenceRate()
        now = self.now
        lags, waits = [], []
        def sleep(seconds):
            nonlocal now
            now += round(seconds * 1e9) + 100_000
        def send(names, positions, velocities, efforts, *, deadline_ns, rate_limit_rad_s):
            nonlocal now
            now = max(now, self.now + (3_000_000 if not lags else 100_000))
            rate.check(positions, deadline_ns, rate_limit_rad_s)
            lags.append(now - self.now)
            waits.append(rate.wait_ns)
            # Feedback can reach the scheduler a few ticks later.
            if len(lags) > 2:
                self.bus.rate_wait_ns = waits[-3]
            self.publish(names, positions, velocities, efforts)
        self.bus.forward_deadline = True
        self.bus.publish = send
        self.start(line(count=400, step=.005))
        with patch.object(teleop_bridge.time, "monotonic_ns", side_effect=lambda: now), \
                patch.object(teleop_bridge.time, "sleep", side_effect=sleep):
            for _ in range(450):
                if self.tick() == "replay_completed":
                    break
        self.assertEqual(self.replay.reason, "replay_completed")
        self.assertEqual(self.writes[-1], pose(2.))
        self.assertLessEqual(rate.peak, .5)
        self.assertLess(max(lags), 10_000_000)

    def test_sustained_tracking_with_feedback_sampled_during_each_wait(self):
        from agibot.A3.teleop_executor import reference_step_seconds
        rate = teleop_bridge._ReferenceRate()
        now, tick = self.now + 3_000_000, 10_000_000
        def sleep(seconds):
            nonlocal now
            # The ROS snapshot thread runs while the writer is asleep.
            self.bus.rate_wait_ns = rate.wait_ns
            now += round(seconds * 1e9) + 480_000
        q = 0.
        with patch.object(teleop_bridge.time, "monotonic_ns", side_effect=lambda: now), \
                patch.object(teleop_bridge.time, "sleep", side_effect=sleep):
            rate.check([q], self.now + 256_000_000)
            for i in range(1000):
                self.now += tick
                now = max(now, self.now + 100_000)
                q += (.5 if i % 200 < 100 else -.5) * reference_step_seconds(tick, self.bus)
                rate.check([q], self.now + 256_000_000)
                self.assertLess(now - self.now, tick)
        self.assertLessEqual(rate.peak, .5)

    def test_double_speed_resamples_straight_lines_but_preserves_reversals_and_corners(self):
        # The straight path reaches 2 rad/s. A small third-axis motion must not hide a corner.
        straight = [pose(.005 * i, -.01 * i) for i in range(11)]
        turns = [pose(), pose(.002), pose(), pose(0., -.002), pose(.002, -.002)]
        corner = [pose(), (.002, 0., .0001) + (0.,) * 11, (.002, .002, .0002) + (0.,) * 11]
        for points, expected in ((straight, straight[::2]), (turns, turns), (corner, corner)):
            with self.subTest(points=points):
                self.start([(i * 10_000_000, q) for i, q in enumerate(points)], 2.)
                self.assertEqual(self.replay.speed_info()["speed_scale"], 2.)
                for _ in expected:
                    self.tick()
                self.assertEqual(self.writes, expected)
                self.assertEqual(self.tick(), "replay_completed")

    def test_approach_is_unscaled_and_late_ticks_obey_actual_step_limit(self):
        self.start(line(step=.01), 2.)
        self.assertEqual(self.tick(measured=pose(-.003)), "moving_to_start")
        self.tick()
        self.assertEqual(self.tick(), "replaying")
        self.assertEqual(self.writes, [pose(-.002), pose(-.001), pose()])
        self.tick(12)
        self.assertAlmostEqual(self.writes[-1][0], .024)
        self.tick(30)  # Limit catch-up to 20 ms of motion even at the gap deadline.
        self.assertAlmostEqual(self.writes[-1][0], .024 + 2. * .020)
        self.assertEqual(self.tick(31), "command_deadline_missed")
        self.assertIsNone(self.bus.owner)


if __name__ == "__main__":
    unittest.main()
