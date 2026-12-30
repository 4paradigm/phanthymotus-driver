"""Offline tests using the T800's distributed collision geometry."""
import sys
from pathlib import Path

import numpy as np
import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from arm_clearance import ArmClearance

BODY = dict.fromkeys(range(25), 0.)
READY = [0., .35, 0., -.7, 0., 0., -.35, 0., -.7, 0.]


@pytest.fixture(scope="module")
def model():
    return ArmClearance()


def test_zero_hanging_and_ready_arms_are_clear(model):
    natural = [0., 0., 0., -.3, 0.] * 2
    gaps = model.clearances([[0.] * 10, natural, READY], BODY)
    assert np.all(gaps > .01)
    # In this pose the closest pair is the right shoulder and the torso box.
    assert gaps[-1] == pytest.approx(.16303 + .065 - .141 - .06)


def test_crossing_arms_only_collide_together(model):
    left = [-.6, .15, -1., -1.45, 0.]
    right = [-.6, -.15, 1., -1.45, 0.]
    poses = [left + READY[5:], READY[:5] + right, left + right]
    expected = np.array([model.clearance(q, BODY) for q in poses])
    assert min(expected[:2]) > .01 and expected[2] < 0
    # Cross a batch boundary. Measured arm joints must be replaced by each row.
    measurements = {**BODY, **dict(enumerate(left + right, 13))}
    np.testing.assert_allclose(model.clearances(poses * 90, measurements), np.tile(expected, 90))


def test_torso_and_measured_head_and_hip(model):
    assert model.clearance([-.8, -.38, 0., -.3, 0.] + READY[5:], BODY) < 0
    raised = [-1.48, -.01, -.55, -1.72, -.04] + READY[5:]
    assert model.clearance(raised, BODY) > .01
    assert model.clearance(raised, {**BODY, 23: .5}) < 0
    assert model.clearance([0.] * 10, {**BODY, 1: .3}) < 0


@pytest.mark.parametrize("pose,body", [
    (READY[:-1], BODY),
    (READY[:9] + [float("nan")], BODY),
    (READY, {i: 0. for i in range(24)}),
    (READY, {**BODY, 12: float("inf")}),
    (READY, {**BODY, 2: False}),
])
def test_incomplete_or_invalid_pose_is_rejected(model, pose, body):
    with pytest.raises(ValueError):
        model.clearance(pose, body)
