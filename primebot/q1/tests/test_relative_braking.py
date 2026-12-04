"""Run the production control loop against a plant with direction-dependent coast."""
import math
import sys
import unittest
from pathlib import Path
from threading import Lock
from types import SimpleNamespace
from unittest.mock import patch

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from motion import McActionStatus, SOURCE, WALK
from relative_motion import RelativeMotion, translation_velocity


class CoastPlant:
    def __init__(self):
        self.feedback = RelativeMotion()
        self.time = 1.
        self.x = self.velocity = self.runout = 0.
        self.lock = Lock()
        self.cancel = SimpleNamespace(is_set=lambda: False, wait=self.step)
        self.native = SimpleNamespace(is_fallen=False, lift_state=SimpleNamespace(is_lifted=False),
                                      action_info=SimpleNamespace(action_desc=WALK, status=SimpleNamespace(value=McActionStatus.RUNNING)),
                                      input_source=SimpleNamespace(name=SOURCE))
        self.step(0.)

    def publish(self, command):
        if self.velocity and command[0] == 0:
            self.runout = .09 if self.velocity > 0 else -.05
        self.velocity = command[0]

    def step(self, dt):
        self.time += dt
        drift = math.copysign(min(abs(self.runout), .2 * dt), self.runout)
        self.x += dt * self.velocity + drift
        self.runout -= drift
        self.feedback.pose = (self.time, round(self.time * 1e9), self.x, 0., 0.)
        self.native.is_moving = bool(self.velocity or self.runout)
        self.sample = self.time, self.native

    def move(self, target):
        clock = SimpleNamespace(monotonic=lambda: self.time, time_ns=lambda: round(self.time * 1e9))
        with patch("relative_motion.time", clock):
            return self.feedback.run(self, "move_distance", {"x_m": target, "y_m": 0.})


class BrakingTest(unittest.TestCase):
    def test_measured_runout_advances_next_brake_in_the_same_direction(self):
        plant = CoastPlant()
        forward, reverse = plant.move(.4), plant.move(-.4)
        self.assertAlmostEqual(forward["coast_along_m"], .09)
        self.assertAlmostEqual(reverse["coast_along_m"], .05)
        self.assertLess(reverse["brake_lead_m"], .035)
        for target, first in ((.4, forward), (-.4, reverse)):
            result = plant.move(target)
            self.assertGreater(result["brake_lead_m"], first["brake_lead_m"])
            self.assertLess(result["position_error_m"], first["position_error_m"])
            self.assertLessEqual(result["position_error_m"], .035)
            self.assertNotIn("message", result)
            self.assertGreater(int(result["settled_odom_ns"]), int(result["brake_odom_ns"]))

    def test_brakes_between_delayed_fresh_odometry_frames(self):
        class DelayedOdometry(CoastPlant):
            def __init__(self):
                self.last_observation = 0.
                super().__init__()

            def publish(self, command):
                self.velocity = command[0]

            def step(self, dt):
                previous = self.feedback.pose
                super().step(dt)
                if self.x > .35 and self.time - self.last_observation < .46:
                    self.feedback.pose = previous
                else:
                    self.last_observation = self.time

        result = DelayedOdometry().move(.40)
        self.assertLessEqual(result["position_error_m"], .035)
        self.assertNotIn("message", result)

    def test_diagonal_holds_an_axis_ahead_of_the_line(self):
        length = math.hypot(.30, .06)
        ux, uy = .30 / length, -.06 / length

        def lateral(y):
            x = .05
            along = x * ux + y * uy
            return translation_velocity(x, y, 0., along, length, ux, uy, 0.)[1]

        self.assertEqual(lateral(-.045), 0.)
        self.assertGreater(lateral(-.09), 0.)

    def test_straight_lateral_correction_has_distinct_entry_and_release_thresholds(self):
        def lateral(error, previous):
            return translation_velocity(0., -error, 0., 0., .4, 1., 0., previous)[1]
        self.assertEqual(lateral(.02, 0.), 0.)
        self.assertEqual(lateral(.035, 0.), .2)
        self.assertEqual(lateral(.02, .2), .2)
        self.assertEqual(lateral(.012, .2), 0.)
        self.assertEqual(lateral(-.02, .2), 0.)
