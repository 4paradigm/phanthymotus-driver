"""离线核对回放前设定的固定倍率、录制时钟和实际发令位置。"""

from pathlib import Path
import sys
import unittest

sys.path.insert(0, str(Path(__file__).resolve().parents[3]))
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
