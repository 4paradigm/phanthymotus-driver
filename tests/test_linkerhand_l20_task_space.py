"""Model-space checks only: these do not certify physical contact or collision."""
import sys
from pathlib import Path

import numpy as np
import pytest
import yaml

DRIVER = Path(__file__).resolve().parents[1] / 'linkerhand/l20'
sys.path.insert(0, str(DRIVER))
from retarget import Calibration
from task_space import HandKinematics, select_pair


@pytest.mark.parametrize('side', ['left', 'right'])
@pytest.mark.parametrize('finger', ['index', 'middle', 'ring', 'pinky'])
def test_pair_gap_reduction_and_unrelated_motors_unchanged(side, finger):
    config = yaml.safe_load((DRIVER/'config.yaml').read_text())
    reference = config['plugins']['servo'][side+'_open_pose']
    model = HandKinematics(side, Calibration(side))
    result = model.solve_pair(reference, finger)
    assert result['after_gap_mm'] < result['before_gap_mm']
    assert result['after_gap_mm'] < 10
    assert result['converged']
    index = ('index', 'middle', 'ring', 'pinky').index(finger)
    changed = {0, 5, 10, 15, 6+index, 1+index, 16+index}
    assert all(result['commands'][i] == reference[i] for i in range(20) if i not in changed)
    for name, _, _, _, _, lo, hi in model.edges:
        motor = model.calibration.joints[name]['motor_index']
        if motor in changed:
            angle = model.calibration.angle(name, result['commands'][motor])
            assert lo <= angle <= hi
    assert not result['collision_checked']
    assert not result['physical_contact_calibrated']


def test_forward_zero_command_angles_respect_fixed_origins():
    c = Calibration('left')
    model = HandKinematics('left', c)
    result = model.forward([255]*20)
    assert all(np.isfinite(x).all() for x in result.values())
    assert len(result) == 5


def test_pair_selection_dwell_hysteresis_and_ambiguity():
    points = [[0., 0., 1.] for _ in range(21)]
    points[5] = [-40, 0, 1]
    points[17] = [40, 0, 1]
    points[4] = [0, 50, 1]
    for i, x in zip((8,12,16,20), (60, 2, 90, 120)):
        points[i] = [x, 50, 1]
    state = {}
    assert select_pair(points, state, 0) is None
    assert select_pair(points, state, .1) is None
    assert select_pair(points, state, .2) == 'middle'
    points[12][0] = 20
    assert select_pair(points, state, .3) == 'middle'
    points[12][0] = 60
    assert select_pair(points, state, .4) is None
    points[8][0] = points[12][0] = 2
    assert select_pair(points, state, .8) is None
    points[4][2] = 0
    assert select_pair(points, state, 1) is None
