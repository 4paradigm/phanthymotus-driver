"""Synthetic camera geometry for the depth/gyro translation fit."""
import importlib.util
from pathlib import Path

import numpy as np
import pytest


MODULE = Path(__file__).resolve().parents[1]/"noetix"/"bumi"/"camera_translation.py"
SPEC = importlib.util.spec_from_file_location("camera_translation", MODULE)
MODULE_OBJECT = importlib.util.module_from_spec(SPEC)
SPEC.loader.exec_module(MODULE_OBJECT)
fit_depth_translation = MODULE_OBJECT.fit_depth_translation


def geometry(*, rotation=None, translation=(.05, -.035, .025), plane=False):
    rng = np.random.default_rng(812)
    old = rng.uniform([20., 18.], [300., 222.], (140, 2))
    depth = np.full(len(old), 2.) if plane else rng.uniform(.8, 4.5, len(old))
    k = np.array([[285., 0, 159.5], [0, 284., 119.5], [0, 0, 1.]])
    if rotation is None:
        angle = .023
        rotation = np.array([[np.cos(angle), 0, np.sin(angle)],
                             [0, 1., 0], [-np.sin(angle), 0, np.cos(angle)]])
    rays = np.c_[old, np.ones(len(old))] @ np.linalg.inv(k).T
    points = (rays*depth[:, None]) @ rotation.T+translation
    projected = points @ k.T
    new = projected[:, :2]/projected[:, 2, None]
    return old, new, depth, k, rotation


def visual_errors(old, new):
    """Least-squares similarity is the existing visual model's hypothesis."""
    matrix = np.zeros((len(old), 2, 4))
    matrix[:, 0, 0], matrix[:, 0, 1], matrix[:, 0, 2] = old[:, 0], -old[:, 1], 1.
    matrix[:, 1, 0], matrix[:, 1, 1], matrix[:, 1, 3] = old[:, 1], old[:, 0], 1.
    model = np.linalg.lstsq(matrix.reshape(-1, 4), new.reshape(-1), rcond=None)[0]
    return np.linalg.norm(matrix @ model-new, axis=1)


def fit(data, **kwargs):
    old, new, depth, k, rotation = data
    return fit_depth_translation(old, new, depth, k, rotation,
                                 reference_errors=visual_errors(old, new), **kwargs)


def test_mixed_rotation_and_translation_recovers_nonplanar_motion():
    data = geometry()
    result = fit(data)
    assert result is not None
    np.testing.assert_allclose(result["translation"], [.05, -.035, .025], atol=1e-10)
    np.testing.assert_allclose(result["predicted"], data[1], atol=1e-10)
    assert result["inliers"].all()
    assert result["error_px"] < 1e-10
    assert result["reference_error_px"] > 1.


@pytest.mark.parametrize("depth_scale", [.001, 1000.])
def test_depth_unit_changes_preserve_pixels_and_scale_translation(depth_scale):
    old, new, depth, k, rotation = geometry()
    result = fit((old, new, depth*depth_scale, k, rotation))
    assert result is not None
    np.testing.assert_allclose(result["translation"], np.array([.05, -.035, .025])*depth_scale,
                               rtol=1e-9, atol=1e-12)
    np.testing.assert_allclose(result["predicted"], new, atol=1e-10)


def test_noise_outliers_and_depth_holes_do_not_bias_translation():
    old, new, depth, k, rotation = geometry()
    rng = np.random.default_rng(11)
    new = new+rng.normal(0, .12, new.shape)
    new[:25] += rng.uniform(-30, 30, (25, 2))
    depth[25:32] = 0
    depth[32:35] = np.nan
    depth[35:38] = -1
    depth[38:40] = np.inf
    result = fit((old, new, depth, k, rotation))
    assert result is not None
    np.testing.assert_allclose(result["translation"], [.05, -.035, .025], atol=.0015)
    assert result["inliers"][40:].sum() >= 95
    assert not result["inliers"][:40].any()
    assert np.isnan(result["predicted"][25:40]).all()
    assert result["error_px"] < .25


def test_depth_correspondence_outliers_are_rejected():
    old, new, depth, k, rotation = geometry()
    depth[:28] *= 5
    result = fit((old, new, depth, k, rotation))
    assert result is not None
    assert result["inliers"][28:].all()
    assert not result["inliers"][:28].any()
    np.testing.assert_allclose(result["translation"], [.05, -.035, .025], atol=1e-10)


def test_wrong_gyro_rotation_cannot_explain_nonplanar_translation():
    old, new, depth, k, rotation = geometry()
    assert fit((old, new, depth, k, rotation.T)) is None
    wrong_axis = np.array([[1., 0, 0], [0, rotation[0, 0], -rotation[0, 2]],
                           [0, rotation[0, 2], rotation[0, 0]]])
    assert fit((old, new, depth, k, wrong_axis)) is None


def test_fake_gyro_does_not_fit_a_stationary_scene():
    old, _, depth, k, rotation = geometry()
    assert fit((old, old.copy(), depth, k, rotation)) is None


def test_single_depth_layer_is_not_independent_gyro_evidence():
    assert fit(geometry(plane=True)) is None
    old, new, depth, k, rotation = geometry(plane=True)
    depth *= np.random.default_rng(4).uniform(.99, 1.01, len(depth))
    assert fit((old, new, depth, k, rotation)) is None


def test_fit_requires_measurable_improvement_over_existing_visual_model():
    old, new, depth, k, rotation = geometry()
    assert fit_depth_translation(old, new, depth, k, rotation,
                                 reference_errors=np.full(len(old), .05)) is None
    assert fit_depth_translation(old, new, depth, k, rotation,
                                 reference_errors=np.zeros(len(old))) is None


def test_geometry_can_be_tested_without_authorizing_a_competing_motion_model():
    data = geometry()
    result = fit_depth_translation(*data)
    assert result is not None
    assert result["reference_error_px"] is None


def test_mostly_bad_correspondences_cannot_create_motion():
    old, new, depth, k, rotation = geometry()
    new[:100] = np.random.default_rng(3).uniform([0., 0.], [320., 240.], (100, 2))
    assert fit((old, new, depth, k, rotation)) is None


def test_tracks_collapsed_to_one_pixel_yield_no_valid_proposal():
    old, new, depth, k, rotation = geometry()
    new[:] = [160., 120.]
    with np.errstate(divide='raise', invalid='raise'):
        assert fit((old, new, depth, k, rotation)) is None


def test_batch_decomposition_failure_preserves_consensus(monkeypatch):
    data = geometry()
    data[1][:25] += [30., -20.]
    expected = fit(data)
    assert expected is not None and not expected['inliers'][:25].any()

    def failed_svd(*args, **kwargs):
        raise np.linalg.LinAlgError('SVD did not converge')

    monkeypatch.setattr(np.linalg, 'svd', failed_svd)
    result = fit(data)
    assert result is not None
    np.testing.assert_array_equal(result['inliers'], expected['inliers'])
    np.testing.assert_allclose(result['translation'], expected['translation'], atol=1e-10)


def test_large_motion_and_points_behind_camera_are_rejected():
    assert fit(geometry(translation=(2., -1., 0.))) is None
    assert fit(geometry(translation=(0., 0., -6.))) is None


@pytest.mark.parametrize("kind", ["few_points", "no_depth", "thin_support", "diagonal_support"])
def test_insufficient_or_degenerate_support_is_rejected(kind):
    old, new, depth, k, rotation = geometry()
    if kind == "few_points":
        old, new, depth = old[:8], new[:8], depth[:8]
    elif kind == "no_depth":
        depth[:] = 0
    else:
        # Regenerate correspondences for rays confined to an uninformative strip.
        if kind == "thin_support":
            old[:, 1] = 120.
        else:
            old[:, 1] = old[:, 0]/2.
        points = ((np.c_[old, np.ones(len(old))] @ np.linalg.inv(k).T)
                  * depth[:, None]) @ rotation.T+[.05, -.035, .025]
        projected = points @ k.T
        new = projected[:, :2]/projected[:, 2, None]
    assert fit((old, new, depth, k, rotation)) is None


@pytest.mark.parametrize("kind", ["shape", "singular_k", "negative_focal", "nan_rotation",
                                  "reflection", "scaled_rotation", "bad_reference",
                                  "nan_threshold", "negative_threshold"])
def test_invalid_parameters_return_failure(kind):
    old, new, depth, k, rotation = geometry()
    reference = visual_errors(old, new)
    kwargs = {}
    if kind == "shape":
        depth = depth[:, None]
    elif kind == "singular_k":
        k[1] = k[0]
    elif kind == "negative_focal":
        k[0, 0] = -1
    elif kind == "nan_rotation":
        rotation[0, 0] = np.nan
    elif kind == "reflection":
        rotation = np.diag([1., 1., -1.])
    elif kind == "scaled_rotation":
        rotation *= 1.01
    elif kind == "bad_reference":
        reference = reference[:, None]
    else:
        kwargs["max_error_px"] = np.nan if kind == "nan_threshold" else -1.
    assert fit_depth_translation(old, new, depth, k, rotation,
                                 reference_errors=reference, **kwargs) is None
