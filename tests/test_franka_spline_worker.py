"""The remote spline worker must receive the guarded-place speed."""
import io
import sys
import unittest
from contextlib import redirect_stdout
from pathlib import Path
from types import ModuleType, SimpleNamespace
from unittest.mock import Mock

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path[:0] = [str(ROOT), str(ROOT / 'franka/fr3')]
from franka.fr3.pick_place import spline_worker


class SplineWorkerSpeedTests(unittest.TestCase):
    @staticmethod
    def execution(**options):
        return SimpleNamespace(
            q=[0.] * 7, options=options, profile={}, scene=None,
            hand_points=np.zeros((1, 3)), visible_surface=None,
            active={'action_id': 'test'}, arm=Mock())

    def test_initialize_forwards_guarded_place_speed(self):
        execution = self.execution(speed_deg_s=5., place_speed_deg_s=2.)
        spline_worker.initialize(
            execution, {'O_T_EE': np.eye(4).flatten(order='F').tolist()})
        payload = execution.arm.call.call_args.args[1]
        self.assertEqual(payload['speed'], 5.)
        self.assertEqual(payload['place_speed'], 2.)

    def test_initialize_defaults_place_speed_to_arm_speed(self):
        execution = self.execution(speed_deg_s=5.)
        spline_worker.initialize(
            execution, {'O_T_EE': np.eye(4).flatten(order='F').tolist()})
        payload = execution.arm.call.call_args.args[1]
        self.assertEqual(payload['place_speed'], 5.)

    def test_initialize_script_keeps_both_speeds(self):
        package = ModuleType('_fr3_spline')
        package.__path__ = []
        remote = ModuleType('_fr3_spline.remote_execution')
        remote.RemoteExecution = type('RemoteExecution', (), {})
        kinematics = ModuleType('_fr3_spline.kinematics')
        kinematics.Kinematics = type('Kinematics', (), {
            '__init__': lambda self, *args, **kwargs: None})
        saved = {name: sys.modules.get(name) for name in
                 ('_fr3_spline', '_fr3_spline.remote_execution', '_fr3_spline.kinematics')}
        try:
            sys.modules.update({
                '_fr3_spline': package,
                '_fr3_spline.remote_execution': remote,
                '_fr3_spline.kinematics': kinematics,
            })
            worker_state = {'resources': {}}
            request = dict(q=[0.] * 7, actual=np.eye(4).flatten(order='F').tolist(),
                           profile={}, scene=None, hand_points=[[0., 0., 0.]],
                           visible_surface=None, speed=5., place_speed=2.,
                           action_id='test')
            with redirect_stdout(io.StringIO()):
                exec(spline_worker._INITIALIZE,
                     {'request': request, 'worker_state': worker_state})
            self.assertEqual(worker_state['execution'].options,
                             {'speed_deg_s': 5., 'place_speed_deg_s': 2.})
        finally:
            for name, module in saved.items():
                if module is None:
                    sys.modules.pop(name, None)
                else:
                    sys.modules[name] = module


if __name__ == '__main__':
    unittest.main()
