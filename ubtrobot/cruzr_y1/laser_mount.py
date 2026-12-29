"""Y1 front LaserScan geometry. Only the factory base_link <- laser TF is used."""
from __future__ import annotations

import math

from telemetry import header_stamp_ns


def _finite(*values):
    return all(type(v) in (int, float) and math.isfinite(v) for v in values)


def scan_deadline(received, max_age_s=math.inf):
    """Respect the reader's shorter limit and cap clouds at Navi's 600 ms window."""
    if not _finite(received):
        raise ValueError('lidar_scan_stale')
    return received + min(.6, max_age_s)


def _planar_mount(tf, source):
    if tf['header']['frame_id'] != 'base_link' or tf['child_frame_id'] != 'laser':
        raise ValueError('lidar_tf_frame_mismatch')
    t, q = tf['transform']['translation'], tf['transform']['rotation']
    x, y, z = t['x'], t['y'], t['z']
    qx, qy, qz, qw = q['x'], q['y'], q['z'], q['w']
    if not _finite(x, y, z, qx, qy, qz, qw):
        raise ValueError('lidar_tf_nonfinite')
    # The Y1 scanner is horizontal. Never project a tilted or inverted scan
    # into this plane, or treat a missing quaternion as zero yaw.
    if abs(qx) > 1e-6 or abs(qy) > 1e-6 or abs(math.hypot(qz, qw) - 1.) > 1e-3:
        raise ValueError('lidar_tf_invalid_planar_rotation')
    return {'parent': 'base_link', 'child': 'laser', 'source': source,
            'x': x, 'y': y, 'z': z, 'yaw': math.atan2(2*qw*qz, qw*qw - qz*qz)}


class LaserMount:
    """Used under the reader's snapshot lock. TF traffic never refreshes a scan."""

    def __init__(self):
        self.static = self.dynamic = None
        self.dynamic_stamp = None
        self.received = None
        self.static_error = ''
        self.error = 'lidar_tf_unavailable'

    def update(self, tf, source, now):
        if tf.get('child_frame_id') != 'laser':
            return
        try:
            mount = _planar_mount(tf, source)
            if source == '/tf_static':
                self.static, self.static_error = mount, ''
                return
            stamp = header_stamp_ns(tf['header'])
            if stamp is None:
                raise ValueError('lidar_tf_stamp_missing')
            if self.dynamic_stamp is not None and stamp <= self.dynamic_stamp:
                return
            self.dynamic_stamp = stamp
            self.dynamic, self.received = mount, now
        except (KeyError, TypeError, AttributeError, ValueError) as exc:
            error = str(exc) if isinstance(exc, ValueError) else 'lidar_tf_invalid'
            if source == '/tf_static':
                self.static, self.static_error = None, error
            else:
                self.dynamic, self.error = None, error

    def for_scan(self, header, now, max_age_s):
        frame = header.get('frame_id')
        if frame == 'base_link':
            return {'mount_to_base': {'parent': frame, 'child': frame, 'source': 'identity',
                                      'x': 0., 'y': 0., 'z': 0., 'yaw': 0.}}
        if frame != 'laser':
            return {'mount_error': 'lidar_scan_frame_unknown'}
        if self.static_error:
            return {'mount_error': self.static_error}
        fresh = self.dynamic is not None and now - self.received <= max_age_s
        if self.static is not None:
            # A repeated broadcast must not give a latched mount an expiry.
            # Disagreeing publishers cannot establish an unambiguous frame.
            if fresh and (any(abs(self.static[k] - self.dynamic[k]) > 1e-6 for k in ('x', 'y', 'z'))
                          or abs(math.remainder(self.static['yaw'] - self.dynamic['yaw'], math.tau)) > 1e-6):
                return {'mount_error': 'lidar_tf_conflict'}
            return {'mount_to_base': self.static}
        if self.dynamic is None:
            return {'mount_error': self.error}
        stamp = header_stamp_ns(header)
        if not fresh or (stamp is not None and abs(stamp - self.dynamic_stamp) > max_age_s * 1e9):
            return {'mount_error': 'lidar_tf_stale'}
        return {'mount_to_base': self.dynamic, 'tf_deadline': self.received + max_age_s}


def checked_mount(scan, *, now=None):
    """Check the worker response at the point-cloud boundary."""
    # Worker and card share the Jetson monotonic clock. Include RPC delay.
    if now is not None:
        if 'scan_deadline' in scan and (not _finite(scan['scan_deadline']) or now > scan['scan_deadline']):
            raise ValueError('lidar_scan_stale')
        if now > scan.get('tf_deadline', math.inf):
            raise ValueError('lidar_tf_stale')
    mount = scan.get('mount_to_base')
    if not isinstance(mount, dict):
        raise ValueError(scan.get('mount_error') or 'lidar_tf_unavailable')
    frame = scan.get('frame_id')
    if (mount.get('parent') != 'base_link' or mount.get('child') != frame
            or (scan.get('header') or {}).get('frame_id', frame) != frame):
        raise ValueError('lidar_tf_frame_mismatch')
    values = [mount.get(k) for k in ('x', 'y', 'z', 'yaw')]
    if not _finite(*values):
        raise ValueError('lidar_tf_nonfinite')
    if frame == 'laser' and mount.get('source') in ('/tf_static', '/tf'):
        return mount
    if frame == 'base_link' and mount.get('source') == 'identity' and not any(values):
        return mount
    raise ValueError('lidar_tf_frame_mismatch')
