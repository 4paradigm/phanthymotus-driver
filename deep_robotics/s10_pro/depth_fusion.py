"""LiDAR-calibrated monocular completion on the front-camera depth grid."""
import math
import zlib

import numpy as np

from deep_robotics.s10_pro import cpu_kernels


_NEAR_COMPLETION_MM = 500
_NEAR_RELATIVE_ERROR = .10
# Fixed-grid terms shared by every frame of the S10 depth stream.
_HOLDOUT = (13 * np.arange(640) + 7 * np.arange(480)[:, None]) % 5 == 0
_LOG_METRES = np.log(np.maximum(np.arange(65536, dtype=np.float64) / 1000, .001))


def _depth_grid(raw):
    if len(raw) != 640 * 480 * 2:
        raise ValueError('depth packet is not 640x480 uint16')
    return np.frombuffer(raw, dtype='<u2').reshape(480, 640)


def _window_sum(values):
    # Fixed 17x17 neighbourhood, zero padding: opposite image edges never mix.
    if cpu_kernels.AVAILABLE:
        return cpu_kernels.window_sum(values)
    padded = np.pad(values, ((8, 8), (8, 8)))
    integral = np.pad(padded.cumsum(0).cumsum(1), ((1, 0), (1, 0)))
    return (integral[17:, 17:] - integral[:-17, 17:]
            - integral[17:, :-17] + integral[:-17, :-17])


def fuse_depth(raw_packet, local_packet, mono_packet, *, min_depth_m=.1, max_depth_m=50.0):
    return fuse_depth_mm(zlib.decompress(raw_packet), zlib.decompress(local_packet),
                         zlib.decompress(mono_packet), min_depth_m=min_depth_m, max_depth_m=max_depth_m)


def fuse_depth_mm(raw_mm, local_mm, monocular_mm, *, min_depth_m=.1, max_depth_m=50.0):
    """Fuse uncompressed uint16 grids and encode the final transport packet.

    Fit a robust log-affine correction against ORIGINAL returns, then correct
    local log residuals near those returns. A deterministic fifth of reference
    pixels is held out of BOTH stages and checked before any measured/local
    values are restored. This validates completion near supported regions;
    it cannot validate model predictions in wholly unobserved image regions.
    """
    if (not math.isfinite(min_depth_m) or not math.isfinite(max_depth_m)
            or not 0 <= min_depth_m < max_depth_m <= 65.535):
        raise ValueError('invalid fusion depth range')
    raw, local, mono_mm = map(_depth_grid, (raw_mm, local_mm, monocular_mm))
    observed = raw != 0
    if not np.array_equal(raw[observed], local[observed]):
        raise ValueError('local depth does not preserve original observations')
    measured = raw.astype(np.float64) / 1000
    # Keep the configured valid range; distance alone cannot identify a false
    # near return. Only original observations, never interpolated pixels, fit.
    reference = (measured >= max(.001, min_depth_m)) & (measured <= max_depth_m) & (mono_mm != 0)
    train = reference & ~_HOLDOUT
    holdout = reference & _HOLDOUT
    indices = np.flatnonzero(train)
    train_count = indices.size
    holdout_count = np.count_nonzero(holdout)
    rows, columns = divmod(indices, train.shape[1])
    cells = np.unique((rows // 80) * 8 + columns // 80)
    if train_count < 64 or holdout_count < 16 or len(cells) < 6:
        raise ValueError('insufficient distributed LiDAR reference points for depth calibration')

    log_mono = _LOG_METRES[mono_mm]
    if len(indices) > 4096:
        indices = indices[np.linspace(0, len(indices) - 1, 4096, dtype=int)]
    predicted = log_mono.ravel()[indices]
    target = np.log(measured.ravel()[indices])
    if np.ptp(predicted) < .05:
        a, b = 1.0, float(np.median(target - predicted))
    else:
        weights = np.ones(len(predicted))
        for _ in range(5):
            # Centred two-parameter WLS avoids a LAPACK solve/thread pool per iteration.
            total = weights.sum()
            mean_x, mean_y = (weights * predicted).sum() / total, (weights * target).sum() / total
            centred = predicted - mean_x
            a = (weights * centred * (target - mean_y)).sum() / (weights * centred**2).sum()
            b = mean_y - a * mean_x
            residual = a * predicted + b - target
            scatter = max(.03, 1.4826 * float(np.median(np.abs(residual - np.median(residual)))))
            weights = np.minimum(1, 1.5 * scatter / np.maximum(np.abs(residual), 1e-6))
    if not (math.isfinite(a) and math.isfinite(b) and a > 0):
        raise ValueError('depth calibration has inconsistent metric correspondences')

    log_depth = a * log_mono + b
    residual = np.zeros(raw.shape, dtype=np.float64)
    residual[train] = np.log(measured[train]) - log_depth[train]
    count = _window_sum(train.astype(np.float64))
    correction = _window_sum(residual) / np.maximum(1, count)
    with np.errstate(over='ignore', invalid='ignore'):
        depth = np.exp(log_depth + np.where(count >= 3, correction, 0))
    error = np.abs(depth[holdout] - measured[holdout]) / measured[holdout]
    median, p90 = np.percentile(error, [50, 90])
    if not (np.isfinite(error).all() and median <= .25 and p90 <= .5):
        raise ValueError('depth calibration failed held-out LiDAR consistency check')

    valid = ((mono_mm != 0) & np.isfinite(depth)
             & (depth >= max(.001, min_depth_m)) & (depth <= max_depth_m))
    output = np.rint(np.where(valid, depth * 1000, 0)).astype('<u2')
    from_local = local != 0
    output[from_local] = local[from_local]
    near_fill = ~observed & (output > 0) & (output <= _NEAR_COMPLETION_MM)
    if near_fill.any():
        # Even a bounded interpolation can turn two stray returns into a near patch.
        # Require nearby original returns of compatible depth. The RMS error
        # keeps a mix of closer and farther surfaces from supporting their midpoint.
        support = observed & (raw <= _NEAR_COMPLETION_MM * (1 + _NEAR_RELATIVE_ERROR))
        close = np.where(support, measured, 0)
        samples = _window_sum(support.astype(np.float64))[near_fill]
        total = _window_sum(close)[near_fill]
        squares = _window_sum(close**2)[near_fill]
        candidate = np.where(from_local[near_fill], output[near_fill] / 1000, depth[near_fill])
        mean_error_sq = candidate**2 + (squares - 2 * candidate * total) / np.maximum(1, samples)
        supported = (samples >= 3) & (mean_error_sq <= (_NEAR_RELATIVE_ERROR * candidate)**2)
        output[near_fill] = np.where(supported, output[near_fill], 0)
    published = output != 0
    return zlib.compress(output.tobytes(), level=1), {
        'calibration_a': float(a), 'calibration_b': float(b),
        'calibration_reference_pixels': train_count + holdout_count,
        'calibration_holdout_pixels': holdout_count,
        'calibration_median_relative_error': float(median),
        'calibration_p90_relative_error': float(p90),
        'filled_pixels': int(np.count_nonzero(from_local & ~observed & published)),
        'monocular_pixels': int(np.count_nonzero(~from_local & published)),
        'output_coverage': round(float(np.count_nonzero(published) / output.size), 4),
    }
