"""Exercise the trajectory runner with measured-state fixtures and a fake clock."""
from dataclasses import dataclass
import math
from types import SimpleNamespace
import unittest
from unittest.mock import Mock, patch

from agilex.piper.joint_trajectory import follow, parse_trajectory


@dataclass
class State:
    joints_deg: tuple
    feedback_time: float


def payload():
    return {'joint_names': [f'joint{i}' for i in range(1, 7)], 'points': [
        {'time_from_start_s': 0., 'positions_rad': [0.] * 6},
        {'time_from_start_s': .2, 'positions_rad': [math.radians(.8), 0., 0., 0., 0., 0.]},
        {'time_from_start_s': .4, 'positions_rad': [math.radians(.8), math.radians(.8), 0., 0., 0., 0.]},
    ]}


class JointTrajectoryTests(unittest.TestCase):
    def setUp(self):
        self.now = 0.
        self.actual = (0.,) * 6
        self.frames = []
        self.driver = Mock()
        self.driver.joint_bounds_deg.return_value = [(-90, 90)] * 6

        def command(raw, speed, *, expected_enabled):
            self.frames.append(raw)
            self.actual = tuple(value / 1000 for value in raw)

        self.driver._command.side_effect = command
        state = patch('agilex.piper.joint_trajectory.checked_state',
                      side_effect=lambda *a, **kw: State(self.actual, self.now))
        idle = patch('agilex.piper.joint_trajectory.require_controller_idle')
        status = patch('agilex.piper.joint_trajectory._status',
                       side_effect=lambda driver: SimpleNamespace(
                           time_stamp=self.now, arm_status=SimpleNamespace(motion_status=0)))
        for mock in (state, idle, status):
            mock.start()
            self.addCleanup(mock.stop)

    def run_path(self, check=lambda: None):
        def sleep(seconds):
            self.now += seconds

        return follow(self.driver, parse_trajectory(payload()), check,
                      clock=lambda: self.now, wall=lambda: self.now, sleep=sleep)

    def test_tracks_ordered_knots_and_waits_for_measured_arrival(self):
        result = self.run_path()
        corner = self.frames.index((800, 0, 0, 0, 0, 0))
        self.assertTrue(all(point[1] == 0 for point in self.frames[:corner]))
        self.assertEqual(self.frames[-1], (800, 800, 0, 0, 0, 0))
        self.assertEqual(result['state'], 'completed')
        self.assertGreaterEqual(self.now, .9)
        self.driver._hold_on_error.assert_not_called()

    def test_start_mismatch_refuses_without_sending(self):
        self.actual = (1., 0., 0., 0., 0., 0.)
        with self.assertRaisesRegex(RuntimeError, 'trajectory start'):
            self.run_path()
        self.assertEqual(self.frames, [])
        self.driver._hold_on_error.assert_not_called()

    def test_cancel_after_first_command_holds_without_sending_remaining_points(self):
        def check():
            if self.frames:
                raise RuntimeError('Trajectory cancelled.')

        with self.assertRaisesRegex(RuntimeError, 'cancelled'):
            self.run_path(check)
        self.assertEqual(len(self.frames), 1)
        self.driver._hold_on_error.assert_called_once_with(5)

    def test_rejects_wrong_order_and_excess_speed(self):
        wrong_order = payload()
        wrong_order['joint_names'].reverse()
        with self.assertRaisesRegex(ValueError, 'joint1 through joint6'):
            parse_trajectory(wrong_order)
        too_fast = payload()
        too_fast['points'][1]['positions_rad'][0] = math.radians(3)
        with self.assertRaisesRegex(ValueError, '5 degree/s'):
            parse_trajectory(too_fast)
