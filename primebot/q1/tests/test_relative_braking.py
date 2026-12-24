"""Run the production control loop against a plant with direction-dependent coast."""
import math
import os
import sys
import unittest
from pathlib import Path
from threading import Lock
from types import SimpleNamespace
from unittest.mock import Mock, patch

import yaml

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from loco import LocoCard, RELATIVE_TOOL
from motion import McActionStatus, McFormState, SOURCE, WALK
from relative_motion import RelativeMotion, translation_velocity


class CoastPlant:
    def __init__(self, forward_runout=.09):
        self.feedback = RelativeMotion()
        self.forward_runout = forward_runout
        self.time = 1.
        self.x = self.velocity = self.runout = 0.
        self.lock = Lock()
        self.cancel = SimpleNamespace(is_set=lambda: False, wait=self.step)
        self.native = SimpleNamespace(is_fallen=False, lift_state=SimpleNamespace(is_lifted=False),
                                      form_state=SimpleNamespace(current_form=McFormState.BIPEDAL),
                                      action_info=SimpleNamespace(action_desc=WALK, status=SimpleNamespace(value=McActionStatus.RUNNING)),
                                      input_source=SimpleNamespace(name=SOURCE))
        self.step(0.)

    def publish(self, command):
        if self.velocity and command[0] == 0:
            self.runout = self.forward_runout if self.velocity > 0 else -.05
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
        with patch("relative_motion.time", clock), patch("motion.time", clock):
            return self.feedback.run(self, "move_distance", {"x_m": target, "y_m": 0.})


class BrakingTest(unittest.TestCase):
    def test_non_bipedal_form_stops_relative_motion(self):
        plant = CoastPlant()
        plant.native.form_state.current_form = -1
        with self.assertRaisesRegex(RuntimeError, "行走模式或姿态已改变"):
            plant.move(.4)

    def test_forward_targets_with_deployed_coast(self):
        service_path = Path(__file__).resolve().parents[1] / "deploy" / "service.yml"
        env = yaml.safe_load(service_path.read_text())["primebot-q1"]["environment"]
        calibration = {key: env[key] for key in ("Q1_FORWARD_COAST_M", "Q1_FORWARD_COAST_LEFT_M")}
        link = Mock()
        link.request.return_value = {}
        card = LocoCard(link)
        with patch.dict(os.environ, calibration):
            for target in (.05, .10, .299):
                with self.subTest(target=target), self.assertRaisesRegex(ValueError, "0.30 m"):
                    card.dispatch("move_distance", {"_tool_name": RELATIVE_TOOL, "x_m": target})
            link.request.assert_not_called()
            for target in (.30, .40, 1.0):
                with self.subTest(target=target):
                    card.dispatch("move_distance", {"_tool_name": RELATIVE_TOOL, "x_m": target})
                    link.request.assert_called_once()
                    link.request.reset_mock()
                    result = CoastPlant(forward_runout=float(calibration["Q1_FORWARD_COAST_M"])).move(target)
                    self.assertLessEqual(result["position_error_m"], .035)
                    self.assertNotIn("message", result)

    def test_short_targets_in_other_directions_are_admitted(self):
        link = Mock()
        link.request.return_value = {}
        card = LocoCard(link)
        for x, y in ((-.10, 0), (0, .10), (0, -.10), (.10, .10)):
            with self.subTest(x=x, y=y):
                card.dispatch("move_distance", {"_tool_name": RELATIVE_TOOL, "x_m": x, "y_m": y})
        self.assertEqual(link.request.call_count, 4)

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
