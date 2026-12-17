"""Fit translation with fixed gyro rotation against nonplanar RGB-D tracks."""
import numpy as np


def _supported(rays, depth):
    # A single plane or a narrow strip cannot disambiguate yaw and translation.
    xy = rays[:, :2]
    return (np.ptp(np.percentile(depth, [10, 90])) >= .12*np.median(depth)
            and np.all(np.ptp(xy, axis=0) >= .15)
            and np.linalg.eigvalsh(np.cov(xy.T))[0] >= .0008)


def fit_depth_translation(old, new, depth, k, rotation, *, reference_errors=None, max_error_px=1.25):
    """Use undistorted pixels. Only the model with reference errors can authorize the gyro."""
    try:
        old, new, depth, k, rotation = (np.asarray(a, float) for a in (old, new, depth, k, rotation))
        ref = None if reference_errors is None else np.asarray(reference_errors, float)
        limit = float(max_error_px)
    except (TypeError, ValueError, OverflowError):
        return None
    if (old.ndim != 2 or old.shape[1] != 2 or new.shape != old.shape or depth.shape != (len(old),)
            or (ref is not None and ref.shape != depth.shape) or not 0 < limit < np.inf
            or k.shape != (3, 3) or not np.isfinite(k).all() or min(k[0, 0], k[1, 1]) <= 0
            or not np.allclose(k[2], [0, 0, 1], atol=1e-9) or rotation.shape != (3, 3)
            or not np.isfinite(rotation).all() or not np.allclose(rotation.T @ rotation, np.eye(3), atol=1e-5)
            or not np.isclose(np.linalg.det(rotation), 1., atol=1e-5)):
        return None
    valid = np.isfinite(old).all(1) & np.isfinite(new).all(1) & np.isfinite(depth) & (depth > 0)
    if ref is not None:
        valid &= np.isfinite(ref) & (ref >= 0)
    z, observed = depth[valid], new[valid]
    n = len(z)
    if n < 12:
        return None
    try:
        inverse = np.linalg.inv(k)
    except np.linalg.LinAlgError:
        return None
    rays = np.c_[old[valid], np.ones(n)] @ inverse.T
    if not _supported(rays, z):
        return None
    # Depth normalization makes the fit independent of the hardware depth unit.
    scale = np.median(z)
    rotated = (rays * (z/scale)[:, None]) @ rotation.T
    uv = (np.c_[observed, np.ones(n)] @ inverse.T)[:, :2]
    design = np.broadcast_to(np.eye(2, 3), (n, 2, 3)).copy()
    design[:, :, 2] = -uv
    target = uv*rotated[:, 2, None]-rotated[:, :2]

    def solve(selected):
        try:
            t, _, _, s = np.linalg.lstsq(design[selected].reshape(-1, 3), target[selected].ravel(), rcond=None)
            if s[-1] > 1e-4*s[0] and np.linalg.norm(t) <= .35:
                return t
        except np.linalg.LinAlgError:
            return None

    def errors(t):
        moved = rotated+t[..., None, :]
        projected = moved @ k.T
        xy = np.full_like(projected[..., :2], np.nan)
        np.divide(projected[..., :2], projected[..., 2:], out=xy, where=moved[..., 2:] > 1e-5)
        return np.where(moved[..., 2] > 1e-5, np.linalg.norm(xy-observed, axis=-1), np.inf), xy

    # Skip RANSAC on clean frames. Otherwise batch the same 48 deterministic triplets.
    initial = solve(slice(None))
    residual = errors(initial)[0] if initial is not None else np.full(n, np.inf)
    best = residual < limit
    if not best.all() or np.median(residual) >= .25:
        rng = np.random.default_rng(217)
        samples = np.array([rng.choice(n, 3, replace=False) for _ in range(48)])
        try:
            u, s, vt = np.linalg.svd(design[samples].reshape(-1, 6, 3), full_matrices=False)
            good = s[:, -1] > 1e-4*s[:, 0]
            rhs = target[samples[good]].reshape(-1, 6, 1)
            weights = (u[good].transpose(0, 2, 1) @ rhs)/s[good, :, None]
            proposals = (vt[good].transpose(0, 2, 1) @ weights)[..., 0]
            proposals = proposals[np.linalg.norm(proposals, axis=1) <= .35]
        except np.linalg.LinAlgError:
            proposals = np.array([t for t in map(solve, samples) if t is not None])
        if len(proposals):
            candidates = np.vstack((residual, errors(proposals)[0]))
            inliers = candidates < limit
            costs = np.minimum(candidates, limit).sum(axis=1)
            best = inliers[np.lexsort((costs, -inliers.sum(axis=1)))[0]]

    # Three consensus updates and a final fit, without expanding the last set.
    minimum = max(12, int(np.ceil(.6*n)))
    for iteration in range(4):
        if best.sum() < minimum:
            return None
        translation = solve(best)
        if translation is None:
            return None
        residual, predicted = errors(translation)
        updated = residual < limit
        if iteration == 3 or np.array_equal(best, updated):
            best &= updated
            break
        best = updated
    if best.sum() < minimum or (not best.all() and not _supported(rays[best], z[best])):
        return None
    error = float(np.median(residual[best]))
    reference = None if ref is None else float(np.median(ref[valid][best]))
    if reference is not None and (error > .8*reference or reference-error < .1):
        return None
    inliers, pixels = np.zeros(len(old), bool), np.full_like(old, np.nan)
    inliers[valid], pixels[valid] = best, predicted
    return dict(translation=translation*scale, predicted=pixels, inliers=inliers,
                error_px=error, reference_error_px=reference)
