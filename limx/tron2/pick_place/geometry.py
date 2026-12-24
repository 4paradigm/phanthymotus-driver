"""Active-wrist RGB-D and preflight of straight Cartesian TCP segments."""
import json
import math
import os
from pathlib import Path
import zlib

import numpy as np

from vendor import MOVE_P_BOUNDS, validate_movej, validate_movep


_CONFIG = 'TRON2_VISION_PICK_AND_DROP_CONFIG'
_OPTICS = ('rgb_intrinsics', 'depth_intrinsics', 'depth_to_color')

OPERATIONAL_LIMITS = {
    'speed': (1, 100), 'force': (1, 100), 'grasp_offset_m': (-.08, .20),
    'approach_m': (.03, .30), 'lift_m': (.03, .30), 'open_mm': (0, 85), 'close_mm': (0, 85),
    'press_offset_m': (-.08, .20), 'press_close_mm': (0, 82),
}
_OPERATIONAL = {*OPERATIONAL_LIMITS, 'observation_q', 'table_z_m', 'table_z_min_m'}
_OPTIONAL_PRESS = {'press_offset_m', 'press_close_mm'}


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
        raise ValueError('Invalid wrist intrinsics')
    if camera['distortion_model'] != 'plumb_bob':
        raise ValueError('Unsupported wrist distortion model')
    d = _array(camera['D'], (5,))
    # The topic name is not evidence of rectification. Reject unusable optics before motion.
    if d.any():
        _ray(np.array([0, 0, width-1, width-1]), np.array([0, height-1, 0, height-1]), k, d)
    return k


def _distort(x, y, d):
    if not any(d):
        return x, y
    k1, k2, p1, p2, k3 = d
    with np.errstate(over='ignore', invalid='ignore'):
        r2 = x*x + y*y
        radial = 1 + r2 * (k1 + r2 * (k2 + r2 * k3))
        u = x*radial + 2*p1*x*y + p2*(r2 + 2*x*x)
        v = y*radial + p1*(r2 + 2*y*y) + 2*p2*x*y
    if not (np.isfinite(u).all() and np.isfinite(v).all()):
        raise ValueError('Non-finite wrist projection')
    return u, v


def _ray(u, v, k, d):
    x = a = (u - k[2]) / k[0]
    y = b = (v - k[5]) / k[4]
    if not any(d):
        return x, y
    for _ in range(15):
        fx, fy = _distort(x, y, d)
        dx, dy = a - fx, b - fy
        if (np.abs(dx) < 1e-10).all() and (np.abs(dy) < 1e-10).all():
            return x, y
        x, y = x + dx, y + dy
    raise ValueError('Wrist distortion inversion did not converge')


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
    arm = cfg['arm']
    cam_id = 1 if arm == 'left' else 2
    if (type(meta['cam_id']) is not int or meta['cam_id'] != cam_id or meta['rs_name'] != arm
            or meta['serial_number'] != cfg['camera_serial']
            or meta['rgb_frame_id'] != f'tron2_{arm}_wrist_camera'
            or meta['depth_frame_id'] != f'{arm}_depth_optical_frame'
            or meta['depth_unit'] != 'mm' or meta['depth_scale_m'] != .001
            or meta['depth_aligned_to_rgb'] is not False
            or list(_array(meta['invalid_depth_values'], (2,))) != [0, 65535]):
        raise ValueError(f'{arm.capitalize()} wrist identity, frame or depth encoding mismatch')
    live_rgb, live_depth, live_extr = (meta[key] for key in _OPTICS)
    if live_rgb is None and live_depth is None and live_extr is None:
        return
    for live, saved, frame in ((live_rgb, rgb, f'{arm}_color_optical_frame'),
                               (live_depth, depth, f'{arm}_depth_optical_frame')):
        k = _intrinsics(live)
        if (live['frame_id'] != frame or _size(live) != _size(saved)
                or not np.allclose(k, saved['K'], atol=1e-6, rtol=0)
                or not np.allclose(live['D'], saved['D'], atol=1e-6, rtol=0)):
            raise ValueError('Wrist intrinsics differ from validated profile')
        saved.update(K=k.tolist(), D=list(live['D']))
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


def _read_profile() -> dict:
    try:
        with Path(os.getenv(_CONFIG, '/config/tron2/vision_pick_and_drop.json')).open('rb') as f:
            raw = f.read(32769)
        if len(raw) > 32768:
            raise ValueError('Oversized profile')
        cfg = json.loads(raw, object_pairs_hook=_unique)
        if not isinstance(cfg, dict):
            raise ValueError('Expected profile object')
        return cfg
    except (OSError, ValueError, RecursionError):
        raise ValueError('Missing or invalid vision pick-and-drop profile') from None


def configured_arm() -> str:
    """Topic discovery only. Motion always requires full load_config validation."""
    try:
        arm = _read_profile().get('arm')
    except ValueError:
        return 'left'
    return 'right' if arm == 'right' else 'left'


def parse_observation_q(value):
    if isinstance(value, str):
        try:
            value = [float(part) for part in value.split(',', 14)]
        except ValueError:
            raise ValueError('Expected 14 comma-separated joint angles in radians') from None
    validate_movej(value, 8)
    return [float(angle) for angle in value]


def validate_operational(cfg, *, partial=False):
    """Normalize the pose and check all known limits, including offline config replay."""
    arms = ('left', 'right')
    if not partial:
        if cfg.get('arm') not in arms or _OPERATIONAL - cfg.keys() - _OPTIONAL_PRESS:
            raise ValueError('Invalid arm or missing operational profile fields')
        arms = (cfg['arm'],)
        cfg.setdefault('press_offset_m', cfg['grasp_offset_m'])
        cfg.setdefault('press_close_mm', 0.0)
    if 'observation_q' in cfg:
        cfg['observation_q'] = parse_observation_q(cfg['observation_q'])
    for name, (lo, hi) in OPERATIONAL_LIMITS.items():
        if name in cfg:
            _number(cfg[name], lo, hi, name)
    limits = [MOVE_P_BOUNDS[arm][2] for arm in arms]
    for name in ('table_z_m', 'table_z_min_m'):
        if name in cfg:
            z = cfg[name]
            if type(z) not in (int, float) or not any(lo <= z <= hi for lo, hi in limits):
                raise ValueError(f'Invalid or out-of-range {name}')
    if ('table_z_m' in cfg and 'table_z_min_m' in cfg and cfg['table_z_min_m'] < cfg['table_z_m'] + .005):
        raise ValueError('TCP floor must be at least 5 mm above the table')
    for name in ('approach_m', 'lift_m'):
        if name in cfg and 'grasp_offset_m' in cfg and cfg[name] + cfg['grasp_offset_m'] < .01:
            raise ValueError('Approach and lift must clear the measured surface')
    if 'open_mm' in cfg:
        if 'close_mm' in cfg and cfg['open_mm'] <= cfg['close_mm'] + 3:
            raise ValueError('Insufficient gripper opening range')
        if 'press_close_mm' in cfg and cfg['press_close_mm'] > cfg['open_mm'] - 3:
            raise ValueError('Invalid or out-of-range press_close_mm')


def validate_config_overrides(allowed_keys, current_overrides, updates):
    if (updates.keys() | current_overrides.keys()) - (set(allowed_keys) & _OPERATIONAL):
        raise ValueError('Unknown or protected configuration field')
    candidate = {k: v for k, v in {**current_overrides, **updates}.items()
                 if v is not None and not (isinstance(v, str) and not v.strip())}
    validate_operational(candidate, partial=True)
    try:
        profile = _read_profile()
    except ValueError:
        return candidate  # Replay without a mounted profile never authorizes motion.
    validate_operational({**profile, **candidate})
    return candidate


def load_config(reader, camera_meta=None, overrides=None) -> dict:
    """Only a complete, operator-approved profile may bind the observed MoveP TCP."""
    if overrides is not None and (not isinstance(overrides, dict) or overrides.keys() - _OPERATIONAL):
        raise ValueError('Unknown or protected configuration field')
    cfg = _read_profile()
    try:
        status = reader.sample('robot_status')
    except Exception:
        raise ValueError('Robot status is unavailable') from None
    try:
        expected = {*_OPTICS, *_OPERATIONAL, 'arm', 'accid', 'firmware', 'camera_serial',
                    'T_tcp_from_color', 'accepted_for_robot_motion', 'depth_scale_m'}
        if (set(cfg) | _OPTIONAL_PRESS != expected
                or set(cfg['depth_to_color']) != {'rotation', 'translation'}):
            raise ValueError('Unexpected or missing profile fields')
        arm = cfg['arm']
        if (arm not in ('left', 'right') or cfg['accepted_for_robot_motion'] is not True
                or any(not isinstance(cfg[k], str) or not cfg[k].strip()
                       for k in ('accid', 'firmware', 'camera_serial'))
                or not cfg['accid'].startswith('DACH_') or cfg['accid'] != reader.serial
                or reader.configuration['mode'] != 'upper_limb' or status['available'] is not True
                or cfg['firmware'] != status['data']['sw_version']):
            raise ValueError('Unapproved profile or robot identity/firmware mismatch')
        if overrides:
            cfg.update(overrides)
        validate_operational(cfg)
        _calibration(cfg, camera_meta(arm) if callable(camera_meta) else camera_meta)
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
    columns = x
    native_width = dep.get('native_width', w)
    if 'native_K' in dep:
        # INTER_NEAREST selects floor(dst * native / resized), not a subpixel centre.
        x = columns * native_width // w
        y = y * dep['native_height'] // h
        k = dep['native_K']
    a, b = _ray(x, y, k, dep['D'])
    xyz = np.array([a*z, b*z, z])
    xc, yc, zc = np.asarray(extr['rotation']) @ xyz + np.asarray(extr['translation'])[:, None]
    color = _intrinsics(rgb)
    valid = zc > 0
    zc = zc[valid]
    u, v = _distort(xc[valid] / zc, yc[valid] / zc, rgb['D'])
    u = u * color[0] + color[2]
    v = np.rint(v * color[4] + color[5])
    inside = (u >= -.5) & (u < width - .5) & (v >= 0) & (v < height)
    if not inside.any():
        raise ValueError('No depth projects into this observation')
    aligned = np.full((height, width), np.inf)
    u, v, zc = u[inside], v[inside].astype(int), zc[inside]
    centre = np.rint(u).astype(int)
    np.minimum.at(aligned, (v, centre), zc)
    if width > w:
        # A sampled column owns at most half the spacing to its neighbour on each side.
        # Cover the skipped native column (including the last), never bridge a missing sample.
        col, sample = columns[valid][inside], x[valid][inside]
        for side in (-1, 1):
            spacing = np.abs((col + side) * native_width // w - sample)
            radius = np.minimum(1., .5 * spacing * color[0] / k[0])
            other = centre + side
            use = (other >= 0) & (other < width) & (np.abs(other - u) <= radius + 1e-5)
            np.minimum.at(aligned, (v[use], other[use]), zc[use])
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


def validate_press_args(args):
    if not isinstance(args, dict):
        raise ValueError('Invalid press arguments')
    for axis in ('point_x', 'point_y'):
        _number(args.get(axis), -1, 1, axis)
    oid = args.get('observation_id', '')
    if not isinstance(oid, str) or len(oid) > 128:
        raise ValueError('Invalid observation_id')
    depth = _number(args.get('press_depth_mm', 4), 1, 10, 'press_depth_mm')
    hold = _number(args.get('hold_s', .5), .1, 3, 'hold_s')
    approach = _number(args.get('approach_m', .05), .03, .12, 'approach_m')
    return depth, hold, approach


def _surface(depth, u, v, k, d):
    h, w = depth.shape
    if not (0 <= u < w and 0 <= v < h):
        raise ValueError('Selected pixel outside depth image')
    patch = depth[max(0, v - 2):v + 3, max(0, u - 2):u + 3]
    hits = patch[(patch >= .05) & (patch <= 1.)]
    if hits.size < max(4, patch.size * .4):
        raise ValueError('Sparse depth at selected pixel')
    low, high = np.percentile(hits, (10, 90))
    if high - low > .030 + 1e-12:
        raise ValueError('Depth occlusion edge at selected pixel')
    return np.array([*_ray(u, v, k, d), 1]) * np.median(hits)


def _rotation_matrix(quat):
    x, y, z, w = quat
    skew = np.array([[0, -z, y], [z, 0, -x], [-y, x, 0]])
    return np.eye(3) + 2 * (w * skew + skew @ skew)


def _clockwise(quat, angle):
    x, y, z, w = quat
    a = -math.radians(angle) / 2
    c, s = math.cos(a), math.sin(a)
    return [float(v) for v in (c*x - s*y, c*y + s*x, c*z + s*w, c*w - s*z)]


def _camera_pose(cfg, tcp, quat):
    handeye = np.asarray(cfg['T_tcp_from_color'])
    base_tcp = _rotation_matrix(quat)
    camera = base_tcp @ handeye[:3, :3]
    origin = tcp + base_tcp @ handeye[:3, 3]
    if camera[2, 2] > -.8:
        raise ValueError('Observation camera must face the table')
    return camera, origin


def _image_point(args, prefix, obs, rgb, camera, origin):
    width, height = _size(rgb)
    k = _intrinsics(rgb)
    depth = obs['aligned_depth']
    if obs['rgb_size'] != (width, height) or depth.shape != (height, width):
        raise ValueError('Observation size mismatch')
    u, v = (min(round((args[prefix + 'point_' + axis] + 1) * n / 2), n - 1)
            for axis, n in zip('xy', (width, height)))
    return origin + camera @ _surface(depth, u, v, k, rgb['D'])


def _targets(action, args, obs, cfg, tcp, quat):
    camera, origin = _camera_pose(cfg, tcp, quat)
    rgb = cfg['rgb_intrinsics']
    pick = _image_point(args, 'start_', obs, rgb, camera, origin)
    table = cfg['table_z_m']
    if not .01 <= pick[2] - table <= .20:
        raise ValueError('Pick surface is not above the calibrated table')
    if action == 'grab_to':
        place = _image_point(args, 'target_', obs, rgb, camera, origin)
    else:
        # Polar decomposition: nearest 2D orthonormal basis to both projected image axes.
        u, _, vt = np.linalg.svd(camera[:2, :2])
        basis = u @ vt
        delta = basis @ [args['delta_x'], args['delta_y']] / 1000
        place = np.r_[pick[:2] + delta, table]
        if delta.any():
            # A relative move also needs a visible, unoccupied landing point.
            ray = camera.T @ (place - origin)
            if ray[2] <= 0:
                raise ValueError('Destination behind camera')
            width, height = _size(rgb)
            k = _intrinsics(rgb)
            a, b = _distort(ray[0] / ray[2], ray[1] / ray[2], rgb['D'])
            u, v = round(a * k[0] + k[2]), round(b * k[4] + k[5])
            if not (0 <= u < width and 0 <= v < height):
                raise ValueError('Destination is outside the camera view')
            place[2] = (origin + camera @ _surface(obs['aligned_depth'], u, v, k, rgb['D']))[2]
    if abs(place[2] - table) > .01:
        raise ValueError('Destination is not on the calibrated tabletop')
    pick[2] += cfg['grasp_offset_m']
    place[2] = pick[2]
    return pick, place


def _path(observation, cfg):
    """Accumulate checked straight segments, starting at the observed TCP."""
    validate_movej(observation['q'], 8)
    arm = cfg['arm']
    peer_arm = 'right' if arm == 'left' else 'left'
    active = observation['tcp']
    peer = observation.get('peer_tcp', observation.get('right_tcp'))
    validate_movep(arm, active)
    validate_movep(peer_arm, peer)
    floor = cfg['table_z_min_m']
    if min(active[2], peer[2]) < floor:
        raise ValueError('Observation violates table clearance')
    tcp = np.asarray(active[:3], dtype=float)
    quat = np.asarray(active[3:]) / math.hypot(*active[3:])
    steps = []
    previous = tcp

    def move(stage, xyz, degrees=0):
        nonlocal previous
        pose = xyz.tolist() + _clockwise(quat, degrees)
        validate_movep(arm, pose)
        if xyz[2] < floor:
            raise ValueError('Target violates table clearance')
        # The workspace and table half-space are convex. The peer exclusion ball is not.
        line = xyz - previous
        to_peer = peer[:3] - previous
        fraction = np.clip((to_peer @ line) / (line @ line), 0, 1) if line.any() else 0
        if np.linalg.norm(to_peer - line * fraction) < .18:
            raise ValueError(f'Path passes too close to the {peer_arm} TCP')
        steps.append((stage, pose))
        previous = xyz

    return tcp, quat, steps, move


def plan_press(args, observation, cfg) -> list:
    depth_mm, hold, clearance = validate_press_args(args)
    tcp, quat, steps, move = _path(observation, cfg)
    camera, origin = _camera_pose(cfg, tcp, quat)
    button = _image_point(args, '', observation, cfg['rgb_intrinsics'], camera, origin)
    # Allow local slope and depth noise around the nominal table; _path still enforces the TCP floor.
    height = button[2] - cfg['table_z_m']
    if not -.010 - 1e-12 <= height <= .25 + 1e-12:
        raise ValueError('Press target height outside the calibrated range')
    if height - depth_mm / 1000 < -.010 - 1e-12:
        raise ValueError('Press depth reaches calibrated table surface')
    contact = button + [0, 0, cfg.get('press_offset_m', cfg['grasp_offset_m'])]
    approach = contact + [0, 0, clearance]
    pre_contact = contact + [0, 0, .008]
    if not approach[2] > pre_contact[2]:
        raise ValueError('Approach must clear the pre-contact height')
    if tcp[2] < approach[2]:
        move('raise', np.r_[tcp[:2], approach[2]])
    elif tcp[2] > approach[2]:
        move('above_button', np.r_[button[:2], tcp[2]])
    move('approach', approach)
    move('pre_contact', pre_contact)
    move('press', contact - [0, 0, depth_mm / 1000])
    steps.append(('hold', hold))
    move('retract', approach)
    if approach[2] < tcp[2]:
        move('return_raise', np.r_[button[:2], tcp[2]])
    elif approach[2] > tcp[2]:
        move('above_observation', np.r_[tcp[:2], approach[2]])
    move('return', tcp)
    return steps


def plan_transfer(action, args, observation, cfg) -> list:
    """Preflight the entire TCP path, not link collisions or vendor IK."""
    validate_args(action, args)
    tcp, quat, steps, move = _path(observation, cfg)
    pick, place = _targets(action, args, observation, cfg, tcp, quat)
    approach = pick + [0, 0, cfg['approach_m']]
    lift = pick + [0, 0, cfg['lift_m']]
    carry = place + [0, 0, cfg['lift_m']]
    angle = args.get('rotation_deg', 0)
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
