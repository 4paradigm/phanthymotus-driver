"""Left-wrist rectified RGB-D and preflight of straight Cartesian TCP segments."""
import json
import math
import os
from pathlib import Path
import zlib

import numpy as np

from vendor import MOVE_P_BOUNDS, validate_movej, validate_movep


_CONFIG = 'TRON2_VISION_PICK_AND_DROP_CONFIG'
_OPTICS = ('rgb_intrinsics', 'depth_intrinsics', 'depth_to_color')


def _number(value, low, high, name):
    if type(value) not in (int, float) or not low <= value <= high:
        raise ValueError(f'Invalid or out-of-range {name}')
    return value


def _array(value, shape):
    a = np.asarray(value, dtype=object)
    if a.shape != shape or any(type(x) not in (float, int) or not -1e5 <= x <= 1e5 for x in a.flat):
        raise ValueError('Invalid calibration array')
    return a.astype(float)


def _rotation(r):
    if not np.allclose(r.T @ r, np.eye(3), atol=1e-5) or np.linalg.det(r) < .99998:
        raise ValueError('Invalid calibration rotation')


def _size(camera):
    return camera['width'], camera['height']


def _intrinsics(camera):
    width, height = _size(camera)
    k = _array(camera['K'], (9,))
    if (any(type(n) is not int or not 1 <= n <= 4096 for n in (width, height))
            or not (width / 5 <= k[0] <= width * 5 and height / 5 <= k[4] <= height * 5
                    and 0 <= k[2] < width and 0 <= k[5] < height)
            or list(k[[1, 3, 6, 7, 8]]) != [0, 0, 0, 0, 1]):
        raise ValueError('Invalid rectified intrinsics')
    # Both wrist topics are image_rect_raw. RUA1 carries K/D but not rectification R/P.
    if camera['distortion_model'] != 'plumb_bob' or _array(camera['D'], (5,)).any():
        raise ValueError('Unsupported distortion for rectified wrist streams')
    return k


def _calibration(cfg, meta):
    transform = _array(cfg['T_tcp_from_color'], (4, 4))
    if list(transform[3]) != [0, 0, 0, 1] or np.linalg.norm(transform[:3, 3]) > .4:
        raise ValueError('Invalid hand-eye transform')
    _rotation(transform[:3, :3])
    rgb, depth, extr = (cfg[key] for key in _OPTICS)
    for camera in (rgb, depth):
        if set(camera) != {'width', 'height', 'K', 'D', 'distortion_model'}:
            raise ValueError('Invalid profile intrinsics fields')
        _intrinsics(camera)
    _rotation(_array(extr['rotation'], (3, 3)))
    if (np.linalg.norm(_array(extr['translation'], (3,))) > .15 or _size(depth) != (640, 480)
            or cfg['depth_scale_m'] != .001):
        raise ValueError('Invalid wrist depth calibration')
    cfg['calibration_source'] = 'local'
    if meta is None:
        return
    if (type(meta['cam_id']) is not int or meta['cam_id'] != 1 or meta['rs_name'] != 'left'
            or meta['serial_number'] != cfg['camera_serial']
            or meta['rgb_frame_id'] != 'tron2_left_wrist_camera'
            or meta['depth_frame_id'] != 'left_depth_optical_frame'
            or meta['depth_unit'] != 'mm' or meta['depth_scale_m'] != .001
            or meta['depth_aligned_to_rgb'] is not False
            or list(_array(meta['invalid_depth_values'], (2,))) != [0, 65535]):
        raise ValueError('Left wrist identity, frame or depth encoding mismatch')
    live_rgb, live_depth, live_extr = (meta[key] for key in _OPTICS)
    if live_rgb is None and live_depth is None and live_extr is None:
        return
    for live, saved, frame in ((live_rgb, rgb, 'left_color_optical_frame'),
                               (live_depth, depth, 'left_depth_optical_frame')):
        k = _intrinsics(live)
        if (live['frame_id'] != frame or _size(live) != _size(saved)
                or not np.allclose(k, saved['K'], atol=1e-6, rtol=0)):
            raise ValueError('Wrist intrinsics differ from validated profile')
        saved['K'] = k.tolist()
    # The bridge groups the RealSense column-major array into triples without transposing it.
    flat = _array(live_extr['rotation_flat'], (9,)).reshape(3, 3)
    translation = _array(live_extr['translation'], (3,))
    _rotation(flat.T)
    if (not np.array_equal(flat, _array(live_extr['rotation'], (3, 3)))
            or not np.allclose(flat.T, extr['rotation'], atol=1e-8, rtol=0)
            or not np.allclose(translation, extr['translation'], atol=1e-8, rtol=0)):
        raise ValueError('Wrist extrinsics differ from validated profile')
    w, h = live_depth['native_width'], live_depth['native_height']
    native = _intrinsics(dict(live_depth, width=w, height=h, K=live_depth['native_K']))
    resized = (w, h) != _size(depth)
    expected = native * np.repeat([640 / w, 480 / h, 1], 3)
    if (live_depth['resize_interpolation'] != ('INTER_NEAREST' if resized else 'none')
            or not np.allclose(expected, depth['K'], atol=1e-6, rtol=0)):
        raise ValueError('Depth resize differs from validated profile')
    if resized:
        depth.update(native_width=w, native_height=h, native_K=native.tolist())
    cfg.update(calibration_source='bridge',
               depth_to_color=dict(rotation=flat.T.tolist(), translation=translation.tolist()))


def _unique(pairs):
    obj = dict(pairs)
    if len(obj) != len(pairs):
        raise ValueError('Duplicate configuration field')
    return obj


def load_config(reader, camera_meta=None) -> dict:
    """Only a complete, operator-approved profile may bind the observed MoveP TCP."""
    try:
        with Path(os.getenv(_CONFIG, '/config/tron2/vision_pick_and_drop.json')).open('rb') as f:
            raw = f.read(32769)
        if len(raw) > 32768:
            raise ValueError('Oversized profile')
        cfg = json.loads(raw, object_pairs_hook=_unique)
    except (OSError, ValueError, RecursionError):
        raise ValueError('Missing or invalid vision pick-and-drop profile') from None
    try:
        status = reader.sample('robot_status')
    except Exception:
        raise ValueError('Robot status is unavailable') from None
    try:
        if set(cfg) != {*_OPTICS, 'arm', 'accid', 'firmware', 'camera_serial', 'T_tcp_from_color',
                       'accepted_for_robot_motion', 'depth_scale_m', 'observation_q', 'table_z_m',
                       'table_z_min_m', 'grasp_offset_m', 'approach_m', 'lift_m', 'open_mm',
                       'close_mm', 'speed', 'force'} or set(cfg['depth_to_color']) != {'rotation', 'translation'}:
            raise ValueError('Unexpected or missing profile fields')
        if (cfg['arm'] != 'left' or cfg['accepted_for_robot_motion'] is not True
                or any(not isinstance(cfg[k], str) or not cfg[k].strip()
                       for k in ('accid', 'firmware', 'camera_serial'))
                or not cfg['accid'].startswith('DACH_') or cfg['accid'] != reader.serial
                or reader.configuration['mode'] != 'upper_limb' or status['available'] is not True
                or cfg['firmware'] != status['data']['sw_version']):
            raise ValueError('Unapproved profile or robot identity/firmware mismatch')
        validate_movej(cfg['observation_q'], 8)
        lo, hi = MOVE_P_BOUNDS['left'][2]
        table = _number(cfg['table_z_m'], lo, hi, 'table_z_m')
        _number(cfg['table_z_min_m'], table + .005, hi, 'table_z_min_m')
        _number(cfg['grasp_offset_m'], -.08, .20, 'grasp_offset_m')
        for name in ('approach_m', 'lift_m'):
            if _number(cfg[name], .03, .3, name) + cfg['grasp_offset_m'] < .01:
                raise ValueError('Approach and lift must clear the measured surface')
        for name in ('speed', 'force'):
            _number(cfg[name], 1, 100, name)
        if _number(cfg['open_mm'], 0, 85, 'open_mm') <= _number(cfg['close_mm'], 0, 85, 'close_mm') + 3:
            raise ValueError('Insufficient gripper opening range')
        _calibration(cfg, camera_meta)
        return cfg
    except (KeyError, TypeError, AttributeError, IndexError, OverflowError, RecursionError):
        raise ValueError('Incomplete vision profile, robot status or wrist calibration') from None


def align_depth(depth: bytes, rgb_size, cfg) -> np.ndarray:
    """Forward project uint16-le depth; keep nearest color-camera Z. Zero means unseen."""
    rgb, dep, extr = (cfg[k] for k in _OPTICS)
    w, h = _size(dep)
    width, height = _size(rgb)
    size = 2 * w * h
    if (rgb_size != (width, height) or (w, h) != (640, 480) or cfg['depth_scale_m'] != .001
            or not isinstance(depth, bytes) or len(depth) > size + 4096):
        raise ValueError('Frame does not match wrist calibration')
    stream = zlib.decompressobj()
    try:
        raw = stream.decompress(depth, size + 1)
    except zlib.error:
        raise ValueError('Invalid compressed depth') from None
    if len(raw) != size or not stream.eof or stream.unused_data or stream.unconsumed_tail:
        raise ValueError('Depth payload length mismatch')
    image = np.frombuffer(raw, dtype='<u2').reshape(h, w)
    y, x = np.nonzero((image > 0) & (image < 65535))
    z = image[y, x] * cfg['depth_scale_m']
    k = _intrinsics(dep)
    if 'native_K' in dep:
        # INTER_NEAREST selects floor(dst * native / resized), not a subpixel centre.
        x = x * dep['native_width'] // w
        y = y * dep['native_height'] // h
        k = dep['native_K']
    xyz = np.array([(x - k[2]) * z / k[0], (y - k[5]) * z / k[4], z])
    x, y, z = np.asarray(extr['rotation']) @ xyz + np.asarray(extr['translation'])[:, None]
    k = _intrinsics(rgb)
    valid = z > 0
    with np.errstate(over='ignore'):
        u = np.rint(x[valid] / z[valid] * k[0] + k[2])
        v = np.rint(y[valid] / z[valid] * k[4] + k[5])
    inside = (u >= 0) & (u < width) & (v >= 0) & (v < height)
    if not inside.any():
        raise ValueError('No depth projects into this observation')
    aligned = np.full((height, width), np.inf)
    np.minimum.at(aligned, (v[inside].astype(int), u[inside].astype(int)), z[valid][inside])
    aligned[~np.isfinite(aligned)] = 0
    return aligned


def validate_args(action, args):
    if action not in ('grab_to', 'grab_by') or not isinstance(args, dict):
        raise ValueError('Invalid transfer action')
    angle = _number(args.get('rotation_deg', 0), -180, 180, 'rotation_deg')
    for axis in ('x', 'y'):
        _number(args.get('start_point_' + axis), -1, 1, 'start point')
        if action == 'grab_to':
            _number(args.get('target_point_' + axis), -1, 1, 'target point')
        else:
            _number(args.get('delta_' + axis), -1500, 1500, 'displacement (mm)')
    if action == 'grab_by' and not (args['delta_x'] or args['delta_y'] or angle):
        raise ValueError('Specify a nonzero displacement or rotation')


def _surface(depth, u, v, k):
    h, w = depth.shape
    if not (0 <= u < w and 0 <= v < h and .05 <= depth[v, u] <= 1.):
        raise ValueError('No reliable depth at the selected pixel')
    patch = depth[max(0, v - 2):v + 3, max(0, u - 2):u + 3]
    hits = patch[patch > 0]
    if (len(hits) < patch.size * .6 or not np.isfinite(patch).all()
            or (patch < 0).any() or np.ptp(hits) > .015):
        raise ValueError('Sparse depth or occlusion edge at selected pixel')
    return np.array([(u - k[2]) / k[0], (v - k[5]) / k[4], 1]) * np.median(hits)


def _rotation_matrix(quat):
    x, y, z, w = quat
    skew = np.array([[0, -z, y], [z, 0, -x], [-y, x, 0]])
    return np.eye(3) + 2 * (w * skew + skew @ skew)


def _clockwise(quat, angle):
    x, y, z, w = quat
    a = -math.radians(angle) / 2
    c, s = math.cos(a), math.sin(a)
    return [float(v) for v in (c*x - s*y, c*y + s*x, c*z + s*w, c*w - s*z)]


def _targets(action, args, obs, cfg, tcp, quat):
    rgb = cfg['rgb_intrinsics']
    width, height = _size(rgb)
    k = _intrinsics(rgb)
    depth = obs['aligned_depth']
    if obs['rgb_size'] != (width, height) or depth.shape != (height, width):
        raise ValueError('Observation size mismatch')
    handeye = np.asarray(cfg['T_tcp_from_color'])
    base_tcp = _rotation_matrix(quat)
    camera = base_tcp @ handeye[:3, :3]
    origin = tcp + base_tcp @ handeye[:3, 3]
    if camera[2, 2] > -.8:
        raise ValueError('Observation camera must face the table')

    def point(name):
        u, v = (min(round((args[name + '_point_' + axis] + 1) * n / 2), n - 1)
                for axis, n in zip('xy', (width, height)))
        return origin + camera @ _surface(depth, u, v, k)

    pick = point('start')
    table = cfg['table_z_m']
    if not .01 <= pick[2] - table <= .20:
        raise ValueError('Pick surface is not above the calibrated table')
    if action == 'grab_to':
        place = point('target')
    else:
        # Orthonormal image axes on the base XY plane, with +Y toward image down.
        x, y = camera[:2, 0] / np.linalg.norm(camera[:2, 0])
        delta = np.array([[x, y], [y, -x]]) @ [args['delta_x'], args['delta_y']] / 1000
        place = np.r_[pick[:2] + delta, table]
        if delta.any():
            # A relative move also needs a visible, unoccupied landing point.
            ray = camera.T @ (place - origin)
            if ray[2] <= 0:
                raise ValueError('Destination behind camera')
            u, v = round(ray[0] * k[0] / ray[2] + k[2]), round(ray[1] * k[4] / ray[2] + k[5])
            place[2] = (origin + camera @ _surface(depth, u, v, k))[2]
    if abs(place[2] - table) > .01:
        raise ValueError('Destination is not on the calibrated tabletop')
    pick[2] += cfg['grasp_offset_m']
    place[2] = pick[2]
    return pick, place


def plan_transfer(action, args, observation, cfg) -> list:
    """Preflight the entire TCP path, not link collisions or vendor IK."""
    validate_args(action, args)
    validate_movej(observation['q'], 8)
    left, right = observation['tcp'], observation['right_tcp']
    validate_movep('left', left)
    validate_movep('right', right)
    floor = cfg['table_z_min_m']
    if min(left[2], right[2]) < floor:
        raise ValueError('Observation violates table clearance')
    tcp = np.asarray(left[:3], dtype=float)
    quat = np.asarray(left[3:]) / math.hypot(*left[3:])
    pick, place = _targets(action, args, observation, cfg, tcp, quat)
    approach = pick + [0, 0, cfg['approach_m']]
    lift = pick + [0, 0, cfg['lift_m']]
    carry = place + [0, 0, cfg['lift_m']]
    angle = args.get('rotation_deg', 0)
    steps = []
    previous = tcp

    def move(stage, xyz, degrees=0):
        nonlocal previous
        pose = xyz.tolist() + _clockwise(quat, degrees)
        validate_movep('left', pose)
        if xyz[2] < floor:
            raise ValueError('Target violates table clearance')
        # The workspace and table half-space are convex. The peer exclusion ball is not.
        line = xyz - previous
        to_peer = right[:3] - previous
        fraction = np.clip((to_peer @ line) / (line @ line), 0, 1) if line.any() else 0
        if np.linalg.norm(to_peer - line * fraction) < .18:
            raise ValueError('Path passes too close to the right TCP')
        steps.append((stage, pose))
        previous = xyz

    if tcp[2] < approach[2]:
        move('raise', np.r_[tcp[:2], approach[2]])
    elif tcp[2] > approach[2]:
        move('above_pick', np.r_[pick[:2], tcp[2]])
    move('approach', approach)
    move('descend', pick)
    steps.append(('close', 'close'))
    move('lift', lift)
    # Split large rotations so the sign of a 180 degree request is unambiguous.
    if abs(angle) > 90:
        move('rotate_half', lift, angle / 2)
    if angle:
        move('rotate', lift, angle)
    if not np.array_equal(lift, carry):
        move('above_place', carry, angle)
    move('place', place, angle)
    steps.append(('open', 'open'))
    move('retreat', carry, angle)
    if abs(angle) > 90:
        move('unrotate_half', carry, angle / 2)
    if angle:
        move('unrotate', carry)
    if carry[2] < tcp[2]:
        move('return_raise', np.r_[carry[:2], tcp[2]])
    elif carry[2] > tcp[2]:
        move('above_observation', np.r_[tcp[:2], carry[2]])
    move('return', tcp)
    return steps
