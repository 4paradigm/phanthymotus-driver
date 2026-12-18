"""Fit translation with fixed gyro rotation against nonplanar RGB-D tracks."""
import numpy as np


def _supported(rays, depth):
    # A single plane or a narrow strip cannot disambiguate yaw and translation.
    xy = rays[:, :2]
    return (np.ptp(np.percentile(depth, [10, 90])) >= .12*np.median(depth)
            and np.all(np.ptp(xy, axis=0) >= .15)
            and np.linalg.eigvalsh(np.cov(xy.T))[0] >= .0008)


def _solve(uv, target):
    """Least squares for t_xy - uv * t_z = target, also batched over triplets."""
    # Centering eliminates t_xy. The two nontrivial eigenvalues of A.T A / N
    # have product var and sum trace; keep the original 1e-4 singular-value cut.
    center = uv.mean(axis=-2)
    delta = uv-center[..., None, :]
    var = (delta*delta).sum(axis=-1).mean(axis=-1)
    trace = 1 + var + (center*center).sum(axis=-1)
    largest = .5*(trace+np.sqrt(np.maximum(0., trace*trace-4*var)))
    valid = var > 1e-8*largest**2
    tz = -(delta*target).sum(axis=(-2, -1))/np.where(valid, var*uv.shape[-2], 1.)
    xy = target.mean(axis=-2)+center*tz[..., None]
    t = np.concatenate((xy, tz[..., None]), axis=-1)
    return t, valid & (np.linalg.norm(t, axis=-1) <= .35)


def fit_depth_translation(old, new, depth, k, rotation, *, reference_errors):
    """Require the measured rotation to beat affine, no rotation and reverse rotation."""
    valid = (np.isfinite(depth) & (depth > 0) & np.isfinite(reference_errors)
             & np.isfinite(old).all(1) & np.isfinite(new).all(1))
    z, observed = depth[valid], new[valid]
    n, limit = len(z), 1.25
    if n < 12:
        return None
    # All three hypotheses share the same calibrated pixels and relative depths.
    inverse = np.linalg.inv(k)
    rays = np.c_[old[valid], np.ones(n)] @ inverse.T
    if not _supported(rays, z):
        return None
    scale = np.median(z)
    xyz = rays*(z/scale)[:, None]
    uv = (np.c_[observed, np.ones(n)] @ inverse.T)[:, :2]
    minimum = max(12, int(np.ceil(.6*n)))
    samples = None

    def fit(rot):
        nonlocal samples
        rotated = xyz @ rot.T
        target = uv*rotated[:, 2, None]-rotated[:, :2]

        def errors(t):
            moved = rotated+t[..., None, :]
            projected = moved @ k.T
            visible = moved[..., 2] > 1e-5
            xy = projected[..., :2]/np.where(visible, projected[..., 2], 1.)[..., None]
            return np.where(visible, np.linalg.norm(xy-observed, axis=-1), np.inf)

        initial, ok = _solve(uv, target)
        residual = errors(initial) if ok else np.full(n, np.inf)
        best = residual < limit
        if not best.all() or np.median(residual) >= .25:
            if samples is None:
                rng = np.random.default_rng(217)
                samples = np.array([rng.choice(n, 3, replace=False) for _ in range(48)])
            proposals, good = _solve(uv[samples], target[samples])
            candidates = np.vstack((residual, errors(proposals[good])))
            inliers = candidates < limit
            costs = np.minimum(candidates, limit).sum(axis=1)
            best = inliers[np.lexsort((costs, -inliers.sum(axis=1)))[0]]

        for iteration in range(4):
            if best.sum() < minimum:
                return None
            translation, ok = _solve(uv[best], target[best])
            if not ok:
                return None
            residual = errors(translation)
            updated = residual < limit
            if iteration == 3 or np.array_equal(best, updated):
                best &= updated
                break
            best = updated
        if best.sum() < minimum or (not best.all() and not _supported(rays[best], z[best])):
            return None
        return float(np.median(residual[best])), best, translation*scale

    result = fit(rotation)
    if result is None:
        return None
    error, best, translation = result
    reference = np.median(reference_errors[valid][best])
    if error > .8*reference or reference-error < .1:
        return None
    for other in (np.eye(3), rotation.T):
        alternative = fit(other)
        if alternative is not None and (error >= .65*alternative[0] or alternative[0]-error <= .1):
            return None
    inliers = np.zeros(len(old), bool)
    inliers[valid] = best
    return dict(translation=translation, inliers=inliers, error_px=error)
