"""D405 depth registration and unlabelled measurements in the local MoveP TCP."""
import json
import logging
import os
from pathlib import Path

import numpy as np


WRISTS = ('left_wrist', 'right_wrist')
DEPTH_SHAPE = (480, 640)
DEFAULTS = dict(layer_half_mm=1.8, std_max_mm=1.8, slope_max=.08, grid_mm=3.5, min_pts=10)


def _array(value, shape, name):
    a = np.asarray(value)
    # NumPy otherwise silently promotes a JSON boolean mixed with numbers to 0 or 1.
    if (a.shape != shape or a.dtype.kind not in 'iuf' or not np.isfinite(a).all()
            or any(isinstance(v, (bool, np.bool_)) for v in np.asarray(value, dtype=object).flat)):
        raise ValueError(f'{name}: expected finite numbers with shape {shape}')
    return a.astype(float, copy=False)


def _rotation(r, name):
    if not np.allclose(r.T @ r, np.eye(3), atol=1e-4) or np.linalg.det(r) < 0:
        raise ValueError(f'{name}: expected a proper rotation')


def _intrinsics(cam, prefix=''):
    w, h, k = (cam[prefix + key] for key in ('width', 'height', 'K'))
    if not all(type(v) is int and 1 <= v <= 8192 for v in (w, h)):
        raise ValueError('invalid image dimensions')
    k = _array(k, (3, 3) if np.ndim(k) == 2 else (9,), prefix + 'K').reshape(3, 3)
    if not (.1*w <= k[0, 0] <= 10*w and .1*h <= k[1, 1] <= 10*h
            and 0 <= k[0, 2] < w and 0 <= k[1, 2] < h
            and k[0, 1] == k[1, 0] == 0 and np.array_equal(k[2], [0, 0, 1])):
        raise ValueError(f'invalid {prefix}K focal lengths, principal point or pinhole form')
    return k


def validate_arm(cfg):
    """Validate at load time; transforms and translations are in metres."""
    cfg = {'tip_offset_mm': 65., 'depth_scale_m': .001, **DEFAULTS, **cfg}
    for key, low, high in (('tip_offset_mm', 0, 120), ('depth_scale_m', .0001, .01),
                           ('layer_half_mm', .1, 10), ('std_max_mm', .1, 10),
                           ('slope_max', 0, 1), ('grid_mm', .5, 20), ('min_pts', 3, 307200)):
        if type(cfg[key]) not in (float, int) or not low <= cfg[key] <= high:
            raise ValueError(f'{key} must be in [{low}, {high}]')
    if type(cfg['min_pts']) is not int:
        raise ValueError('min_pts must be an integer')
    tcp = _array(cfg['T_tcp_from_color'], (4, 4), 'T_tcp_from_color')
    extr = cfg['depth_to_color']
    _rotation(tcp[:3, :3], 'T_tcp_from_color')
    _rotation(_array(extr['rotation'], (3, 3), 'rotation'), 'depth_to_color')
    if (not np.allclose(tcp[3], [0, 0, 0, 1]) or np.linalg.norm(tcp[:3, 3]) > 1
            or np.linalg.norm(_array(extr['translation'], (3,), 'translation')) > .2):
        raise ValueError('invalid homogeneous row or translation (expected metres)')
    rgb, dep = cfg['rgb_intrinsics'], cfg['depth_intrinsics']
    _intrinsics(rgb)
    depth_k = _intrinsics(dep)
    if rgb['distortion_model'] != 'plumb_bob' or (abs(_array(rgb['D'], (5,), 'D')) > 5).any():
        raise ValueError('expected five plumb_bob RGB coefficients')
    if ((dep['height'], dep['width']) != DEPTH_SHAPE
            or (np.size(dep.get('D', [])) and np.any(_array(dep['D'], (5,), 'depth D')))):
        raise ValueError('expected rectified 640x480 depth')
    if any(k in dep for k in ('native_K', 'native_width', 'native_height')):
        native = _intrinsics(dep, 'native_')
        scale = np.diag([dep['width']/dep['native_width'], dep['height']/dep['native_height'], 1.])
        if not np.allclose(depth_k, scale @ native, atol=1e-4):
            raise ValueError('scaled depth K does not match native_K and image dimensions')
        if dep.get('resize_interpolation', 'INTER_NEAREST') not in ('INTER_NEAREST', 'none'):
            raise ValueError('expected nearest-neighbour depth')
    return cfg


def load_config():
    path = Path(os.getenv('TRON2_WRIST_RULER_CONFIG', '/config/tron2/wrist_ruler.json'))
    try:
        config = json.loads(path.read_text(encoding='utf-8'))
        if not isinstance(config, dict) or not config or config.keys() - set(WRISTS):
            raise ValueError('expected left_wrist and/or right_wrist')
        return {role: validate_arm(cfg) for role, cfg in config.items()}
    except FileNotFoundError:
        return {}
    except (OSError, ValueError, KeyError, TypeError, OverflowError, RecursionError) as exc:
        logging.getLogger(__name__).warning('Wrist ruler disabled: invalid %s: %s', path, exc)
        return {}


def median_depth_mm(frames):
    """Temporal median only. Keep half-mm medians; never interpolate spatial holes."""
    if not 1 <= len(frames) <= 3 or any(f.shape != DEPTH_SHAPE or f.dtype != np.uint16 for f in frames):
        raise ValueError('expected 1-3 640x480 uint16 depth frames')
    if len(frames) == 1:
        return frames[0]
    stack = np.stack(frames).astype(np.float32)
    stack[(stack == 0) | (stack == 65535)] = np.inf
    stack.sort(axis=0)
    lo, mid = stack[:2]
    result = np.where(np.isfinite(mid), (lo + mid) / 2, lo)
    if len(stack) == 3:
        result = np.where(np.isfinite(stack[2]), mid, result)
    result[~np.isfinite(result)] = 0
    return result


def samples(role, depth_mm, arm_cfg):
    """Return subpixel full RGB coordinates and corresponding TCP-local XYZ in mm."""
    depth = np.asarray(depth_mm)
    if role not in WRISTS or depth.shape != DEPTH_SHAPE:
        raise ValueError('expected a 640x480 wrist frame')
    dep, rgb = arm_cfg['depth_intrinsics'], arm_cfg['rgb_intrinsics']
    v, u = np.nonzero((depth > 0) & (depth < 65535))
    z = depth[v, u].astype(float) * (1000 * arm_cfg.get('depth_scale_m', .001))
    if 'native_K' in dep:
        # tron4_readonly_bridge uses INTER_NEAREST, not a half-pixel shift.
        u = u * dep['native_width'] // depth.shape[1]
        v = v * dep['native_height'] // depth.shape[0]
    fx, _, cx, _, fy, cy, *_ = np.ravel(dep.get('native_K', dep['K']))
    rays = np.array([(u - cx) * z / fx, (v - cy) * z / fy, z])
    dc = arm_cfg['depth_to_color']
    color = np.asarray(dc['rotation']) @ rays + 1000 * np.asarray(dc['translation'])[:, None]
    color = color[:, color[2] > 0]
    x, y = color[:2] / color[2]
    k1, k2, p1, p2, k3 = rgb['D']
    r2 = x*x + y*y
    radial = 1 + r2 * (k1 + r2 * (k2 + r2 * k3))
    fx, _, cx, _, fy, cy, *_ = np.ravel(rgb['K'])
    u = fx * (x * radial + 2*p1*x*y + p2*(r2 + 2*x*x)) + cx
    v = fy * (y * radial + p1*(r2 + 2*y*y) + 2*p2*x*y) + cy
    inside = (u >= 0) & (v >= 0) & (u < rgb['width']) & (v < rgb['height'])
    tcp = np.asarray(arm_cfg['T_tcp_from_color'])
    local = color[:, inside].T @ tcp[:3, :3].T + 1000 * tcp[:3, 3]
    return np.column_stack((u[inside], v[inside])), local


def _points(uv, local_mm, world_up_in_tcp):
    uv, xyz = np.asarray(uv, dtype=float), np.asarray(local_mm, dtype=float)
    if xyz.ndim != 2 or xyz.shape[1] != 3 or uv.shape != (len(xyz), 2):
        raise ValueError('expected paired Nx2 pixels and Nx3 TCP points')
    up = _array([0, 0, 1] if world_up_in_tcp is None else world_up_in_tcp, (3,), 'up')
    if np.linalg.norm(up) < 1e-8:
        raise ValueError('invalid up direction')
    valid = np.isfinite(uv).all(axis=1) & (abs(xyz) < 65535).all(axis=1)
    return uv[valid], xyz[valid], up / np.linalg.norm(up)


def _measurement(xyz, tip, std):
    x, y, z = np.median(xyz, axis=0).tolist()
    gap = -z - tip
    return dict(xy_mm=[round(x, 3), round(y, 3)], gap_mm=round(gap, 3),
                xy_m=[round(x / 1000, 6), round(y / 1000, 6)], gap_m=round(gap / 1000, 6),
                pts=len(xyz), std_mm=round(float(std), 3))


def measure_roi(uv, local_mm, bbox_px, *, tip_offset_mm, world_up_in_tcp=None, rgb_size=(848, 480)):
    """Measure a half-open crop, counting depth samples, not interpolated RGB pixels."""
    uv, xyz, up = _points(uv, local_mm, world_up_in_tcp)
    left, top, right, bottom = _array(bbox_px, (4,), 'bbox_px')
    u, v = uv.T
    xyz = xyz[(u >= left) & (u < right) & (v >= top) & (v < bottom)]
    if not len(xyz):
        return dict(pts=0, valid_ratio=0., std_mm=None, reliable=False, reason='insufficient_depth')
    expected = (right - left) * (bottom - top) * np.prod(DEPTH_SHAPE) / np.prod(rgb_size)
    ratio = min(1., len(xyz) / expected)
    std = (xyz @ up).std()
    result = _measurement(xyz, tip_offset_mm, std)
    result.update(valid_ratio=round(float(ratio), 4), reliable=False)
    if len(xyz) < 15 or ratio < .30:
        result['reason'] = 'insufficient_depth'
    elif std > 3.:
        result['reason'] = 'high_depth_noise'
    else:
        result['reliable'] = True
    return result


def _components(xy, grid, minimum):
    """Four-connected occupied cells. Group once, even for a very fragmented layer."""
    x, y = np.floor(xy.T / grid).astype(np.int64)
    stride = int(np.ptp(x)) + 3
    cells, inverse = np.unique(x + y * stride, return_inverse=True)
    remaining = set(cells.tolist())
    labels = {}
    while remaining:
        seed = remaining.pop()
        stack = [seed]
        while stack:
            k = stack.pop()
            labels[k] = seed
            for n in (k - 1, k + 1, k - stride, k + stride):
                if n in remaining:
                    remaining.remove(n)
                    stack.append(n)
    ids = np.array([labels[k] for k in cells])[inverse]
    order = np.argsort(ids)
    for rows in np.split(order, np.flatnonzero(np.diff(ids[order])) + 1):
        if len(rows) >= minimum:
            yield rows


def _overlap(a, b):
    """Fraction of the smaller observation covered by the larger one."""
    common = np.minimum(a[2:], b[2:]) - np.maximum(a[:2], b[:2])
    return (common > 0).all() and common.prod() >= .6 * min((a[2:]-a[:2]).prod(), (b[2:]-b[:2]).prod())


def patches(uv, local_mm, *, tip_offset_mm, world_up_in_tcp=None, layer_half_mm=1.8,
            std_max_mm=1.8, slope_max=.08, grid_mm=3.5, min_pts=10):
    """Cluster in a horizontal basis; report positions and tip clearance in TCP, not world."""
    uv, xyz, up = _points(uv, local_mm, world_up_in_tcp)
    x, y, z = xyz.T
    jaws = (abs(x) < 22) & (abs(y) < 65) & (z >= -(tip_offset_mm + 2.))
    remaining = np.flatnonzero((z < 0) & ~jaws)
    axis = np.cross(up, np.eye(3)[np.argmin(abs(up))])
    axis /= np.linalg.norm(axis)
    plane = xyz @ np.column_stack((axis, np.cross(up, axis)))
    height = xyz @ up
    candidates = []
    # Fit around modes, not bin edges. Bound work on walls and non-planar scenes.
    for _ in range(24):
        if len(remaining) < min_pts:
            break
        h = height[remaining]
        step = layer_half_mm / 4
        bins = np.rint((h - h.min()) / step).astype(int)
        peak = np.argmax(np.convolve(np.bincount(bins), [1, 2, 3, 2, 1])) - 2
        layer = abs(h - (h.min() + peak * step)) <= layer_half_mm
        selected, remaining = remaining[layer], remaining[~layer]
        if len(selected) < min_pts:
            break
        for group in _components(plane[selected], grid_mm, min_pts):
            rows = selected[group]
            offsets = plane[rows] - plane[rows].mean(axis=0)
            scatter = offsets.T @ offsets
            if np.linalg.eigvalsh(scatter)[0] < len(rows) * 1.5**2:
                continue  # Thin cross-section through a wall.
            levels = height[rows]
            slope = np.linalg.solve(scatter, offsets.T @ (levels - levels.mean()))
            if np.linalg.norm(slope) > slope_max or levels.std() > std_max_mm:
                continue
            pixels = uv[rows]
            box = np.r_[pixels.min(axis=0), pixels.max(axis=0)]
            candidates.append((rows, box, levels.mean()))

    out, seen = [], []
    for rows, box, level in sorted(candidates, key=lambda item: -len(item[0])):
        if any(abs(level - h) <= 2 * layer_half_mm and _overlap(box, b) for b, h in seen):
            continue
        seen.append((box, level))
        points = xyz[rows]
        out.append(dict(_measurement(points, tip_offset_mm, height[rows].std()),
                        uv_px=np.rint(box).astype(int).tolist(),
                        span_mm=np.ptp(points[:, :2], axis=0).round(1).tolist()))
        if len(out) == 10:
            break
    return out
