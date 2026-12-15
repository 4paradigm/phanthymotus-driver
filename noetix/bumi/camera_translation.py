"""Small depth-assisted translation fit with rotation fixed by the camera gyro.

This estimates feature geometry only. It neither renders images nor estimates
rotation, and a successful fit is not independent validation of gyro timing.
"""
from __future__ import annotations

import numpy as np


def fit_depth_translation(old, new, depth, k, rotation, *, reference_errors=None,
                          max_error_px=1.25):
    """Return a robust fixed-rotation fit, or ``None`` without enough evidence.

    Pixels must already be undistorted, ``depth`` belongs to ``old``, and
    ``rotation`` maps old camera rays into the new camera coordinates. Depth
    units are arbitrary; returned ``translation`` uses those same units.
    ``reference_errors`` contains each input point's error under the existing
    2D visual model. When supplied, require a meaningful improvement over that
    model. Callers authorizing gyro use must supply this reference; omitting it
    only tests the fixed-rotation geometry, not competing motion explanations.

    The result has ``translation`` (3,), ``predicted`` (N, 2), ``inliers``
    (N,), and median ``error_px``/``reference_error_px`` on the same inliers.
    Invalid depth points have NaN predictions and cannot be inliers.
    """
    try:
        old, new, depth, k, rotation = (
            np.asarray(value, dtype=np.float64) for value in
            (old, new, depth, k, rotation))
        if reference_errors is not None:
            reference_errors = np.asarray(reference_errors, dtype=np.float64)
        max_error_px = float(max_error_px)
    except (TypeError, ValueError, OverflowError):
        return None
    if (old.ndim != 2 or old.shape[1:] != (2,) or new.shape != old.shape
            or depth.shape != (len(old),)
            or (reference_errors is not None and reference_errors.shape != (len(old),))
            or k.shape != (3, 3) or rotation.shape != (3, 3)
            or not np.isfinite(k).all() or not np.isfinite(rotation).all()
            or not np.isfinite(max_error_px) or max_error_px <= 0
            or k[0, 0] <= 0 or k[1, 1] <= 0
            or not np.allclose(k[2], [0, 0, 1], atol=1e-9)
            or not np.allclose(rotation.T @ rotation, np.eye(3), atol=1e-5)
            or not np.isclose(np.linalg.det(rotation), 1., atol=1e-5)):
        return None
    valid = (np.isfinite(old).all(axis=1) & np.isfinite(new).all(axis=1)
             & np.isfinite(depth) & (depth > 0))
    if reference_errors is not None:
        valid &= np.isfinite(reference_errors) & (reference_errors >= 0)
    indices = np.flatnonzero(valid)
    if len(indices) < 12:
        return None
    previous, observed = old[valid], new[valid]
    scale = np.median(depth[valid])
    if not np.isfinite(scale) or scale <= 0:
        return None
    try:
        inverse = np.linalg.inv(k)
    except np.linalg.LinAlgError:
        return None
    rays = np.c_[previous, np.ones(len(previous))] @ inverse.T
    # Cheap evidence gates precede least squares and RANSAC. A nearly constant
    # depth plane cannot distinguish gyro rotation from a compensating image
    # shift; reject it before evaluating alternate gyro hypotheses.
    depth_low, depth_high = np.percentile(depth[valid], [10, 90])
    support = rays[:, :2]
    if (depth_high-depth_low < 0.12*scale
            or np.any(np.ptp(support, axis=0) < 0.15)
            or np.linalg.eigvalsh(np.cov(support.T))[0] < 0.0008):
        return None
    observed_rays = np.c_[observed, np.ones(len(observed))] @ inverse.T
    rotated = (rays * (depth[valid]/scale)[:, None]) @ rotation.T
    u, v = observed_rays[:, :2].T
    # Two linear perspective constraints per correspondence, with a common
    # translation and a known rotation. Normalizing depth keeps Z16 and metres
    # equally well conditioned without changing the pixel residual threshold.
    design = np.zeros((len(indices), 2, 3), dtype=np.float64)
    design[:, 0, 0] = design[:, 1, 1] = 1.
    design[:, 0, 2], design[:, 1, 2] = -u, -v
    target = observed_rays[:, :2]*rotated[:, 2, None]-rotated[:, :2]

    def solve(selected):
        matrix = design[selected].reshape(-1, 3)
        values = target[selected].reshape(-1)
        try:
            translation, _, rank, singular = np.linalg.lstsq(matrix, values, rcond=None)
        except np.linalg.LinAlgError:
            return None
        if (rank != 3 or singular[-1] <= 1e-4*singular[0]
                or not np.isfinite(translation).all()
                or np.linalg.norm(translation) > 0.35):
            return None
        return translation

    def errors(translation):
        # Accept one translation or a batch of minimal-sample proposals.
        moved = rotated+translation[..., None, :]
        positive = moved[..., 2] > 1e-5
        projected = moved @ k.T
        predicted = np.full_like(projected[..., :2], np.nan)
        np.divide(projected[..., :2], projected[..., 2:], out=predicted,
                  where=positive[..., None])
        residual = np.linalg.norm(predicted-observed, axis=-1)
        residual[~positive] = np.inf
        return residual, predicted

    # Keep the number of hypotheses bounded and deterministic.
    # Three points overdetermine the three unknowns and tolerate missing depth
    # and dynamic-object correspondences without a new numerical dependency.
    best = None
    best_score = (-1, -np.inf)
    translation = solve(np.arange(len(indices)))
    if translation is not None:
        residual, _ = errors(translation)
        best = residual < max_error_px
        best_score = (int(best.sum()), -float(np.minimum(residual, max_error_px).sum()))
    # Normal clean tracking should need one whole-set fit, not 48 minimal
    # hypotheses. Keep consensus refinement and all evidence gates below.
    if best is None or not (best.all() and np.median(residual) < 0.25):
        rng = np.random.default_rng(217)
        samples = np.array([rng.choice(len(indices), 3, replace=False) for _ in range(48)])
        # NumPy lstsq only takes a single design matrix. Solve all 6x3 systems
        # via stacked thin SVD, retaining the same conditioning and size gates.
        try:
            left, singular, right_t = np.linalg.svd(
                design[samples].reshape(-1, 6, 3), full_matrices=False)
            good = singular[:, -1] > 1e-4*singular[:, 0]
            values = target[samples[good]].reshape(-1, 6, 1)
            weights = (left[good].transpose(0, 2, 1) @ values)/singular[good, :, None]
            proposals = (right_t[good].transpose(0, 2, 1) @ weights)[..., 0]
            proposals = proposals[np.linalg.norm(proposals, axis=1) <= 0.35]
        except np.linalg.LinAlgError:
            # A failed decomposition must not discard the other triplets.
            proposals = np.array([t for t in map(solve, samples) if t is not None])
        if len(proposals):
            residual, _ = errors(proposals)
            inliers = residual < max_error_px
            counts = inliers.sum(axis=1)
            costs = np.minimum(residual, max_error_px).sum(axis=1)
            # Stable sort preserves the first sample on ties, as in scalar RANSAC.
            winner = np.lexsort((costs, -counts))[0]
            score = (int(counts[winner]), -float(costs[winner]))
            if score > best_score:
                best = inliers[winner]
    if best is None:
        return None
    minimum = max(12, int(np.ceil(0.6*len(indices))))
    fitted = None
    for _ in range(3):
        if best.sum() < minimum:
            return None
        fitted = best.copy()
        translation = solve(best)
        if translation is None:
            return None
        residual, predicted = errors(translation)
        updated = residual < max_error_px
        if np.array_equal(updated, best):
            break
        best = updated
    # Refine on the final consensus instead of returning a minimal-sample fit.
    if best.sum() < minimum:
        return None
    if not np.array_equal(fitted, best):
        translation = solve(best)
        if translation is None:
            return None
        residual, predicted = errors(translation)
    best &= residual < max_error_px
    if best.sum() < minimum:
        return None
    # Different depths and two-dimensional image support are what distinguish
    # translation/parallax from a wrong gyro axis approximated by image shift.
    if not best.all():
        support = rays[best, :2]
        depth_low, depth_high = np.percentile(depth[valid][best], [10, 90])
        if (depth_high-depth_low < 0.12*np.median(depth[valid][best])
                or np.any(np.ptp(support, axis=0) < 0.15)
                or np.linalg.eigvalsh(np.cov(support.T))[0] < 0.0008):
            return None
    error = float(np.median(residual[best]))
    reference_error = None
    if reference_errors is not None:
        reference_error = float(np.median(reference_errors[valid][best]))
        if error > 0.8*reference_error or reference_error-error < 0.1:
            return None
    inliers = np.zeros(len(old), dtype=bool)
    inliers[indices[best]] = True
    all_predictions = np.full_like(old, np.nan)
    all_predictions[indices] = predicted
    return {
        "translation": translation*scale,
        "predicted": all_predictions,
        "inliers": inliers,
        "error_px": error,
        "reference_error_px": reference_error,
    }
