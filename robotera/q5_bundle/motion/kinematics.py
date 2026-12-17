"""Calibrated Q5 dual-arm solver; numerical subprocess only.

Preserves the G1 solver contract: the coordinator sees one profile, a validated
14-joint envelope and the same residual/visualization samples. Hardware output
belongs to the arm executor.
"""

import hashlib
import json
import time
from pathlib import Path

import numpy as np

from .ik import ARM_JOINT_NAMES, DOF, EE_LINKS, PinocchioIk

PROFILE_ID = 'robotera_q5_dual_arm_relative_v1'
SCHEMA = 'motus.q5-calibration.v1'


def finite(value, shape):
    raw = np.asarray(value)
    if raw.dtype.kind not in 'iuf':
        raise ValueError('invalid_numeric_type')
    result = np.asarray(value, dtype=float)
    if result.shape != shape or not np.isfinite(result).all():
        raise ValueError('invalid_finite_shape')
    return result


def transform(pose):
    from scipy.spatial.transform import Rotation
    result = np.eye(4)
    result[:3, 3] = finite(pose['position'], (3,))
    quaternion = finite(pose['orientation'], (4,))
    if abs(float(quaternion @ quaternion) - 1) > .002:
        raise ValueError('quaternion_not_unit')
    result[:3, :3] = Rotation.from_quat(quaternion).as_matrix()
    return result


class IK:
    def __init__(self, path, *, pr152_objective=True):
        raw = Path(path).read_bytes()
        self.profile = json.loads(raw)
        self.hands_enabled = False
        self.profile_sha256 = hashlib.sha256(raw).hexdigest()
        p = self.profile
        if p.get('schema') != SCHEMA or p.get('profile_id') != PROFILE_ID:
            raise ValueError('q5_calibration_schema')
        if p.get('arm_joint_names') != list(ARM_JOINT_NAMES):
            raise ValueError('q5_joint_order')
        model_path = Path(p['urdf_path'])
        if not model_path.is_absolute():
            model_path = Path(path).parent / model_path
        if hashlib.sha256(model_path.read_bytes()).hexdigest() != p['urdf_sha256']:
            raise ValueError('calibration_model_changed')
        self.ik = PinocchioIk(
            model_path,
            palm_frames=p.get('palm_frames'),
            locked_joints=p['locked_joints'],
            pr152_objective=pr152_objective,
        )
        self.pin, self.model = self.ik._pin, self.ik._model
        self.data = self.model.createData()
        self.indices = np.arange(DOF)
        self.frames = [self.model.getFrameId(EE_LINKS['left']),
                       self.model.getFrameId(EE_LINKS['right'])]
        self.torso = self.model.getFrameId(p['torso_frame'])
        if self.torso >= self.model.nframes:
            raise ValueError('torso_frame_missing')
        self.velocity = p['joint_velocity_rad_s']
        if type(self.velocity) not in (int, float) or not 0 < self.velocity <= 5.:
            raise ValueError('joint_velocity_limit')
        self.last_ms = None
        self.residual = None
        self.last_solve_at = None
        self.visualization_sample = None
        self.last_valid_visualization = None
        self.last_envelope = None

    def _safe_configuration(self, q):
        q = finite(q, (DOF,))
        if np.any(q < self.model.lowerPositionLimit) or np.any(q > self.model.upperPositionLimit):
            raise ValueError('motion_envelope_joint_limit')

    def palms(self, q):
        return self.ik.current_targets(finite(q, (DOF,)))

    def self_test(self, q):
        q = finite(q, (DOF,))
        self._safe_configuration(q)
        result = self.ik.warm_up(q, np.zeros(DOF))
        self.ik.reset(q)
        return {'state': 'ready', 'hardware_output': False, **result,
                'profile_id': PROFILE_ID, 'calibration_sha256': self.profile_sha256}

    def motion_envelope(self, measured, previous, target, budget=lambda: None):
        measured, previous, target = (finite(v, (DOF,)) for v in (measured, previous, target))
        # Authorize the actual endpoint, not a speed-clipped partial target.
        near = target
        lo = np.minimum(np.minimum(measured, previous), near)
        hi = np.maximum(np.maximum(measured, previous), near)
        if np.any(lo < self.model.lowerPositionLimit) or np.any(hi > self.model.upperPositionLimit):
            raise ValueError('motion_envelope_joint_limit')
        lo = np.maximum(self.model.lowerPositionLimit, lo - .002)
        hi = np.minimum(self.model.upperPositionLimit, hi + .002)
        budget()
        return {'lower': lo.tolist(), 'upper': hi.tolist()}

    def solve(self, targets, measured, commanded=None, *, deadline_monotonic=None):
        begin = time.monotonic()
        end = begin + .3 if deadline_monotonic is None else deadline_monotonic

        def budget():
            if time.monotonic() >= end:
                raise ValueError('ik_timeout')

        budget()
        q0 = finite(measured, (DOF,))
        try:
            q, _ = self.ik.solve(*targets, q0, np.zeros(DOF))
            budget()
            actual = self.palms(q)
            self.residual = [
                {'position_m': float(np.linalg.norm(a[:3, 3] - b[:3, 3])),
                 'orientation_rad': float(np.linalg.norm(self.pin.log3(b[:3, :3].T @ a[:3, :3])))}
                for a, b in zip(actual, targets)]
            previous = q0 if commanded is None else finite(commanded, (DOF,))
            self.last_envelope = self.motion_envelope(q0, previous, q, budget)
            self.last_ms = (time.monotonic() - begin) * 1000
            sample = {'monotonic_ns': time.monotonic_ns(),
                      'targets': [np.asarray(t).tolist() for t in targets], 'ik_q': q.tolist()}
            self.visualization_sample = self.last_valid_visualization = sample
            return q.tolist()
        except Exception as exc:
            # The numerical filter was updated before envelope validation.
            # Rejected targets must never influence the next valid solution.
            self.ik.reset(q0)
            self.visualization_sample = {
                'monotonic_ns': time.monotonic_ns(),
                'targets': [np.asarray(t).tolist() for t in targets],
                'ik_q': None, 'error': str(exc)}
            raise


__all__ = ['IK', 'PROFILE_ID', 'SCHEMA', 'finite', 'transform']
