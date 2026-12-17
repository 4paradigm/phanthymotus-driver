"""Known depth/parallax plus bad correspondences and competing rotations."""
import cv2
import numpy as np
import pytest

from noetix.bumi.camera_translation import fit_depth_translation


@pytest.mark.parametrize('case', ['clean', 'noise', 'plane', 'linear', 'wrong_gyro', 'bad_depth', 'outliers'])
@pytest.mark.parametrize('scale', [1., 1000.])
def test_depth_agreement(case, scale):
    rng = np.random.default_rng(812)
    old = rng.uniform([20., 18.], [300., 222.], (140, 2))
    z = rng.uniform(.8, 4.5, len(old))
    if case == 'plane':
        z[:] = 2
    if case == 'linear':
        old[:, 1] = old[:, 0]/2
    k = np.array([[285., 0, 159.5], [0, 284., 119.5], [0, 0, 1.]])
    rot = cv2.Rodrigues(np.array([0., .023, 0.]))[0]
    shift = np.array([.05, -.035, .025])
    xyz = np.c_[old, np.ones(len(old))] @ np.linalg.inv(k).T * z[:, None]
    moved = (xyz @ rot.T+shift) @ k.T
    new = moved[:, :2]/moved[:, 2:]
    if case == 'noise':
        new += rng.normal(0, .12, new.shape)
        new[:25] += [30., -20.]
        z[25:40] = 0.
    elif case == 'bad_depth':
        z[:130] = np.nan
    elif case == 'outliers':
        new[:90] += rng.uniform(-30, 30, (90, 2))
    elif case == 'wrong_gyro':
        rot = rot.T
    affine, _ = cv2.estimateAffinePartial2D(old, new)
    ref = np.linalg.norm(old @ affine[:, :2].T + affine[:, 2]-new, axis=1)
    fit = fit_depth_translation(old, new, z*scale, k, rot, reference_errors=ref)
    if case in ('clean', 'noise'):
        np.testing.assert_allclose(fit['translation']/scale, shift, atol=.0015)
        assert fit['error_px'] < .25 and fit['inliers'][40:].sum() >= 95
        if case == 'noise':
            assert not fit['inliers'][:40].any()
        assert fit_depth_translation(old, new, z, k, rot, reference_errors=ref*0) is None
    else:
        assert fit is None
