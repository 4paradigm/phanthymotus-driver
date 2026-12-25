"""Pure-math 3D rotation and quaternion helpers.

Convention:
- All public quaternions use **xyzw** order `(qx, qy, qz, qw)`.
- Euler angles `(roll, pitch, yaw)` follow standard extrinsic XYZ / intrinsic ZYX
  composition: `R = Rz(yaw) @ Ry(pitch) @ Rx(roll)`.
"""

from __future__ import annotations

import math
from typing import Dict, List, Sequence, Tuple

UNIT_TOLERANCE = 1e-3

Quat = Tuple[float, float, float, float]
Vec3 = Tuple[float, float, float]


def norm(quaternion: Sequence[float]) -> float:
    return math.sqrt(sum(float(v) * float(v) for v in quaternion))


def is_unit(quaternion: Sequence[float], tolerance: float = UNIT_TOLERANCE) -> bool:
    return len(quaternion) == 4 and abs(norm(quaternion) - 1.0) <= tolerance


def normalize(quaternion: Sequence[float]) -> Quat:
    length = norm(quaternion)
    if length == 0.0:
        raise ValueError("Cannot normalize a zero quaternion")
    x, y, z, w = (float(v) / length for v in quaternion)
    return (x, y, z, w)


def canonical(quaternion: Sequence[float]) -> Quat:
    """Normalize xyzw quaternion to a canonical hemisphere sign."""
    q = normalize(quaternion)
    sign = next((v for v in reversed(q) if v != 0.0), 1.0)
    factor = math.copysign(1.0, sign)
    return (q[0] * factor, q[1] * factor, q[2] * factor, q[3] * factor)


def multiply(q1: Sequence[float], q2: Sequence[float]) -> Quat:
    """Hamilton product `q1 * q2` for xyzw quaternions."""
    x1, y1, z1, w1 = (float(v) for v in q1)
    x2, y2, z2, w2 = (float(v) for v in q2)
    return (
        w1 * x2 + x1 * w2 + y1 * z2 - z1 * y2,
        w1 * y2 - x1 * z2 + y1 * w2 + z1 * x2,
        w1 * z2 + x1 * y2 - y1 * x2 + z1 * w2,
        w1 * w2 - x1 * x2 - y1 * y2 - z1 * z2,
    )


def rotvec_to_quat(rotvec: Sequence[float]) -> Quat:
    """Convert a 3D axis-angle rotation vector (radians) to a unit xyzw quaternion."""
    rx, ry, rz = (float(v) for v in rotvec)
    angle = math.hypot(rx, ry, rz)
    if angle < 1e-12:
        return (0.0, 0.0, 0.0, 1.0)
    scale = math.sin(angle / 2.0) / angle
    return normalize((rx * scale, ry * scale, rz * scale, math.cos(angle / 2.0)))


def rotate_left(quaternion: Sequence[float], rotvec: Sequence[float]) -> Quat:
    """Left-multiply `Exp(rotvec) * q` (rotation about reference/base axes)."""
    return canonical(multiply(rotvec_to_quat(rotvec), normalize(quaternion)))


def rotate_right(quaternion: Sequence[float], rotvec: Sequence[float]) -> Quat:
    """Right-multiply `q * Exp(rotvec)` (rotation about local/tool axes)."""
    return canonical(multiply(normalize(quaternion), rotvec_to_quat(rotvec)))


def quat_to_matrix(quaternion: Sequence[float]) -> Tuple[Vec3, Vec3, Vec3]:
    """Convert unit xyzw quaternion to 3x3 rotation matrix rows."""
    x, y, z, w = normalize(quaternion)
    return (
        (1.0 - 2.0 * (y * y + z * z), 2.0 * (x * y - w * z), 2.0 * (x * z + w * y)),
        (2.0 * (x * y + w * z), 1.0 - 2.0 * (x * x + z * z), 2.0 * (y * z - w * x)),
        (2.0 * (x * z - w * y), 2.0 * (y * z + w * x), 1.0 - 2.0 * (x * x + y * y)),
    )


def rotate_vector(quaternion: Sequence[float], vec: Sequence[float]) -> Vec3:
    """Rotate 3D vector `vec` by `quaternion` (maps tool-frame vector into base frame)."""
    mat = quat_to_matrix(quaternion)
    vx, vy, vz = (float(v) for v in vec)
    return (
        mat[0][0] * vx + mat[0][1] * vy + mat[0][2] * vz,
        mat[1][0] * vx + mat[1][1] * vy + mat[1][2] * vz,
        mat[2][0] * vx + mat[2][1] * vy + mat[2][2] * vz,
    )


def axes_in_reference(quaternion: Sequence[float]) -> Dict[str, List[float]]:
    """Columns of the TCP-to-reference rotation matrix expressed in reference xyz."""
    mat = quat_to_matrix(quaternion)
    return {
        "x": [round(mat[0][0], 6), round(mat[1][0], 6), round(mat[2][0], 6)],
        "y": [round(mat[0][1], 6), round(mat[1][1], 6), round(mat[2][1], 6)],
        "z": [round(mat[0][2], 6), round(mat[1][2], 6), round(mat[2][2], 6)],
    }


def euler_xyz_to_quat(roll: float, pitch: float, yaw: float) -> Quat:
    """Convert extrinsic XYZ / intrinsic ZYX Euler angles (radians) to canonical xyzw."""
    qx = (math.sin(roll / 2.0), 0.0, 0.0, math.cos(roll / 2.0))
    qy = (0.0, math.sin(pitch / 2.0), 0.0, math.cos(pitch / 2.0))
    qz = (0.0, 0.0, math.sin(yaw / 2.0), math.cos(yaw / 2.0))
    return canonical(multiply(multiply(qz, qy), qx))


def quat_to_euler_xyz(quaternion: Sequence[float]) -> Vec3:
    """Extract extrinsic XYZ / intrinsic ZYX Euler angles `(roll, pitch, yaw)` in radians."""
    mat = quat_to_matrix(quaternion)
    sin_p = max(-1.0, min(1.0, -mat[2][0]))
    pitch = math.asin(sin_p)
    if abs(mat[2][0]) < 1.0 - 1e-6:
        roll = math.atan2(mat[2][1], mat[2][2])
        yaw = math.atan2(mat[1][0], mat[0][0])
    else:
        roll = 0.0
        yaw = math.atan2(-mat[0][1], mat[1][1])
    return (roll, pitch, yaw)


def angle_between(a: Sequence[float], b: Sequence[float]) -> float:
    """Shortest geodesic rotation angle in radians between two unit quaternions."""
    qa = normalize(a)
    qb = normalize(b)
    dot = abs(sum(p * q for p, q in zip(qa, qb)))
    return 2.0 * math.acos(max(-1.0, min(1.0, dot)))


def slerp_limit(previous: Sequence[float], want: Sequence[float], max_angle: float) -> Tuple[Quat, bool]:
    """Step from `previous` toward `want` by at most `max_angle` radians."""
    a = normalize(previous)
    b = normalize(want)
    dot = sum(p * q for p, q in zip(a, b))
    if dot < 0.0:
        b = (-b[0], -b[1], -b[2], -b[3])
        dot = -dot
    dot = max(-1.0, min(1.0, dot))

    angle = 2.0 * math.acos(dot)
    if max_angle <= 0.0 or angle <= max_angle:
        return canonical(b), False

    half = math.acos(dot)
    sin_half = math.sin(half)
    if sin_half < 1e-9:
        return canonical(b), False

    t = max_angle / angle
    scale_a = math.sin((1.0 - t) * half) / sin_half
    scale_b = math.sin(t * half) / sin_half
    blended = tuple(scale_a * p + scale_b * q for p, q in zip(a, b))
    return canonical(blended), True


def matrix_to_quat(mat: Sequence[Sequence[float]]) -> Quat:
    """Convert a 3x3 proper rotation matrix (rows) to a canonical unit xyzw quaternion."""
    m00, m01, m02 = float(mat[0][0]), float(mat[0][1]), float(mat[0][2])
    m10, m11, m12 = float(mat[1][0]), float(mat[1][1]), float(mat[1][2])
    m20, m21, m22 = float(mat[2][0]), float(mat[2][1]), float(mat[2][2])
    trace = m00 + m11 + m22
    if trace > 0.0:
        s = 2.0 * math.sqrt(max(1e-12, trace + 1.0))
        w = 0.25 * s
        x = (m21 - m12) / s
        y = (m02 - m20) / s
        z = (m10 - m01) / s
    elif m00 > m11 and m00 > m22:
        s = 2.0 * math.sqrt(max(1e-12, 1.0 + m00 - m11 - m22))
        w = (m21 - m12) / s
        x = 0.25 * s
        y = (m01 + m10) / s
        z = (m02 + m20) / s
    elif m11 > m22:
        s = 2.0 * math.sqrt(max(1e-12, 1.0 + m11 - m00 - m22))
        w = (m02 - m20) / s
        x = (m01 + m10) / s
        y = 0.25 * s
        z = (m12 + m21) / s
    else:
        s = 2.0 * math.sqrt(max(1e-12, 1.0 + m22 - m00 - m11))
        w = (m10 - m01) / s
        x = (m02 + m20) / s
        y = (m12 + m21) / s
        z = 0.25 * s
    return canonical((x, y, z, w))
