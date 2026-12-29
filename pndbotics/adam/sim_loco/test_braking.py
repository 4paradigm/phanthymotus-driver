"""Additional braking regressions. Prepare the Pro assets before running this file."""
import unittest

import numpy as np

from lab import physics
from verify import advance, stop_metrics, within_stop_limits


class StopMetricTests(unittest.TestCase):
    def test_five_centimetres_includes_the_boundary_and_rejects_an_intermediate_peak(self):
        poses = np.zeros((3001, 4))
        poses[127, :2] = [0.03, 0.04]
        peak, yaw, *_ = stop_metrics(poses, 0.001)
        self.assertAlmostEqual(peak, 0.05)
        self.assertTrue(within_stop_limits(peak, yaw))
        poses[127, 1] += 0.000001
        # The final pose is back at the origin and the peak rounds to 0.0500.
        peak, yaw, *_ = stop_metrics(poses, 0.001)
        self.assertFalse(within_stop_limits(peak, yaw))


class PhysicalStopTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.sim = physics()

    def reset_standing(self):
        self.sim.reset()
        advance(self.sim, (0, 0, 0), 2000)

    def move_and_stop(self, command, ticks):
        sim = self.sim
        start = sim.pose()
        advance(sim, command, ticks)
        endpoint = sim.pose()
        if any(command[:2]):
            direction = sim.planar_rotation(start[3]).T @ (endpoint[:2] - start[:2])
            self.assertGreater(np.dot(direction, command[:2]), 0.01)
        else:
            self.assertGreater((endpoint[3]-start[3]) * command[2], 0.05)
        poses = [endpoint]

        def observe():
            self.assertTrue(sim.upright())
            poses.append(sim.pose())

        advance(sim, (0, 0, 0), 3000, observe)
        peak, heading, speed, yaw_speed = stop_metrics(np.asarray(poses), sim.model.opt.timestep)
        self.assertTrue(within_stop_limits(peak, heading), (peak, heading))
        self.assertLessEqual(speed, 0.05)
        self.assertLessEqual(yaw_speed, 0.10)

    def test_restart_after_braking_without_resetting_the_robot(self):
        self.reset_standing()
        for command, ticks in [((0.2, 0, 0), 1000), ((0, 0.4, 0), 2000), ((0, 0, 0.5), 2000)]:
            with self.subTest(command=command):
                self.move_and_stop(command, ticks)

    def test_stop_one_policy_frame_early_and_late(self):
        for cmd, nominal in [((0.2, 0, 0), 1000), ((-0.4, 0, 0), 2000)]:
            for delta in (-20, 20):
                with self.subTest(command=cmd, ticks=nominal+delta):
                    self.reset_standing()
                    self.move_and_stop(cmd, nominal+delta)


if __name__ == '__main__':
    unittest.main()
