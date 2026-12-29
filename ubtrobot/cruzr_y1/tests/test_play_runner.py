"""What a playback runner accepts from an uploaded trajectory before it writes targets."""
import importlib.util
import json
import tempfile
import unittest
from pathlib import Path

URDF = (Path(__file__).resolve().parents[1] / 'resource' / 'cruzr_y1.urdf').read_text(encoding='utf-8')
HANGING = [-75.6, -7.5, 0.0, 0.0, 0.0, 0.0, 0.0]


def record(points, times, **more):
    return {'name': 'play', 'arms': ['left'], 'angle_unit': 'deg',
            'joint_names': {'left': ['L_shoulder_pitch_joint', 'L_shoulder_roll_joint', 'L_shoulder_yaw_joint',
                                     'L_elbow_roll_joint', 'L_elbow_yaw_joint', 'L_wrist_roll_joint',
                                     'L_wrist_pitch_joint']},
            'points': [{'left': list(point)} for point in points], 'times_ms': list(times),
            'duration_s': times[-1] / 1000, **more}


class TrajectoryTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        path = Path(__file__).resolve().parents[1] / 'resource' / 'play_runner.py'
        spec = importlib.util.spec_from_file_location('play_runner_under_test', path)
        cls.runner = importlib.util.module_from_spec(spec)
        spec.loader.exec_module(cls.runner)

    def load(self, data):
        with tempfile.NamedTemporaryFile('w', suffix='.json', delete=False) as file:
            json.dump(data, file)
            path = file.name
        try:
            return self.runner.read_trajectory(path, URDF, 1.0)
        finally:
            Path(path).unlink()

    def test_a_quiet_trajectory_is_accepted(self):
        arms, points, times, duration, model = self.load(record([HANGING, HANGING], [0, 50]))
        self.assertEqual(('left',), arms)
        self.assertEqual(2, len(points))
        self.assertEqual(50, times[-1])
        self.assertAlmostEqual(.05, duration)
        self.assertIsNotNone(model)

    def test_a_joint_beyond_its_limit_is_refused(self):
        with self.assertRaisesRegex(RuntimeError, 'joint_limit:L_shoulder_pitch_joint'):
            self.load(record([[HANGING[0] + 300, *HANGING[1:]], HANGING], [0, 50]))

    def test_a_time_gap_beyond_the_recording_budget_is_refused(self):
        with self.assertRaisesRegex(RuntimeError, 'invalid_trajectory_time'):
            self.load(record([HANGING, HANGING], [0, 151]))


if __name__ == '__main__':
    unittest.main()
