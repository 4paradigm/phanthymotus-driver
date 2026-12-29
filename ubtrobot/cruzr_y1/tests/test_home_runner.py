"""What the home runner decides before it writes any position target."""
import importlib.util
import unittest
from pathlib import Path

from arm_home import HOME_DEGREES


class HomeSelectionTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        path = Path(__file__).resolve().parents[1] / 'resource' / 'home_runner.py'
        spec = importlib.util.spec_from_file_location('home_runner_under_test', path)
        cls.runner = importlib.util.module_from_spec(spec)
        spec.loader.exec_module(cls.runner)

    def states(self):
        return {'left': list(HOME_DEGREES['left']), 'right': list(HOME_DEGREES['right'])}

    def test_an_arm_already_at_home_is_skipped_even_when_its_mode_is_inactive(self):
        states = self.states()
        states['left'] = [0.0] * 7
        moving, skipped = self.runner.select_moves(
            states, {'left': [2] * 7, 'right': [-1] * 7})
        self.assertEqual(['left'], moving)
        self.assertEqual({'right': 'already_home'}, skipped)

    def test_an_arm_away_from_home_must_be_in_position_mode(self):
        states = self.states()
        states['right'] = [0.0] * 7
        with self.assertRaisesRegex(RuntimeError, 'arm_not_in_position_mode:right'):
            self.runner.select_moves(states, {'left': [2] * 7, 'right': [-1] * 7})

    def test_both_arms_at_home_need_no_motion(self):
        moving, skipped = self.runner.select_moves(
            self.states(), {'left': [2] * 7, 'right': [-1] * 7})
        self.assertEqual([], moving)
        self.assertEqual({'left': 'already_home', 'right': 'already_home'}, skipped)

    def test_an_angle_within_the_home_tolerance_counts_as_home(self):
        states = self.states()
        states['left'][1] += 0.4
        moving, skipped = self.runner.select_moves(
            states, {'left': [2] * 7, 'right': [2] * 7})
        self.assertEqual([], moving)
        self.assertEqual({'left': 'already_home', 'right': 'already_home'}, skipped)

    def test_home_targets_are_the_avatar_downward_pose(self):
        self.assertEqual((-75.6304, -7.4485, 0.0, 0.0, 0.0, 0.0, 0.0), HOME_DEGREES['left'])
        self.assertEqual((75.6304, -7.4485, 0.0, 0.0, 0.0, 0.0, 0.0), HOME_DEGREES['right'])


if __name__ == '__main__':
    unittest.main()
