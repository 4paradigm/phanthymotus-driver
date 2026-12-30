# Migrated from A3_WS/src/a3_grasp_prep/geometry.py; independent of the preparation workspace.
"""Rectified pinhole geometry only; not a grasp planner or hardware controller."""
import math


def _finite(values, count, name):
    try:
        values = tuple(values)
        if any(isinstance(value, bool) for value in values):
            raise ValueError("boolean is not a geometric number")
        result = tuple(float(value) for value in values)
    except (TypeError, ValueError) as exc:
        raise ValueError(f"{name} must contain numeric values") from exc
    if len(result) != count or not all(math.isfinite(v) for v in result):
        raise ValueError(f"{name} must contain {count} finite values")
    return result


def backproject_rectified(pixel, depth_raw, K, *, depth_scale_m):
    """Convert a registered rectified pixel + axial depth to camera XYZ metres.

    Does not undistort pixels, register RGB/depth, infer depth units, or fill holes.
    """
    u, v = _finite(pixel, 2, "pixel")
    k = _finite(K, 9, "K")
    raw, scale = _finite((depth_raw, depth_scale_m), 2, "depth and scale")
    if raw <= 0 or scale <= 0:
        raise ValueError("depth and depth_scale_m must be positive")
    fx, skew, cx, zero, fy, cy, b0, b1, b2 = k
    if fx <= 0 or fy <= 0 or any(abs(x) > 1e-9 for x in (zero, b0, b1)) or abs(b2 - 1) > 1e-9:
        raise ValueError("K must be a valid rectified pinhole matrix")
    z = raw * scale
    yn = (v - cy) / fy
    xn = (u - cx - skew * yn) / fx
    result = (xn * z, yn * z, z)
    if not all(math.isfinite(x) for x in result):
        raise ValueError("backprojection overflow")
    return result


def transform_point(T_target_source, point_source):
    """Apply a proper rigid 4x4 transform; input/output translations are metres."""
    try:
        rows = tuple(_finite(row, 4, "transform row") for row in T_target_source)
    except TypeError as exc:
        raise ValueError("transform must have four rows") from exc
    if len(rows) != 4:
        raise ValueError("transform must have four rows")
    if any(abs(a-b) > 1e-6 for a, b in zip(rows[3], (0, 0, 0, 1))):
        raise ValueError("invalid homogeneous bottom row")
    R = tuple(row[:3] for row in rows[:3])
    for i in range(3):
        for j in range(3):
            dot = sum(R[i][n] * R[j][n] for n in range(3))
            if abs(dot - (1 if i == j else 0)) > 1e-6:
                raise ValueError("rotation must be orthonormal")
    det = (R[0][0]*(R[1][1]*R[2][2]-R[1][2]*R[2][1])
           -R[0][1]*(R[1][0]*R[2][2]-R[1][2]*R[2][0])
           +R[0][2]*(R[1][0]*R[2][1]-R[1][1]*R[2][0]))
    if abs(det - 1) > 1e-6:
        raise ValueError("rotation must preserve handedness")
    point = _finite(point_source, 3, "point")
    result = tuple(sum(rows[i][j]*point[j] for j in range(3))+rows[i][3] for i in range(3))
    if not all(math.isfinite(v) for v in result):
        raise ValueError("transform overflow")
    return result
