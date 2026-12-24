"""Request arguments and photograph coordinates (same contract as RealMan RM75).

``positions``, ``rotation_degrees`` and ``displacement`` are copied from
``realman/rm75_6f_v/pick_place/geometry.py`` (Franka FR3 keeps a third variant).
They have already drifted: ``pixel`` is a separate function here and depth is
decoded strictly by ``decode_depth``. Moving the robot-independent parts, with
the snapshot loop in ``inputs.py``, into ``common/`` is left to a separate change
that switches RM75 and FR3 at the same time.
"""

from __future__ import annotations

import math
import zlib

import numpy as np


def positions(args, names=("start_point_x", "start_point_y", "target_point_x", "target_point_y")):
    result = []
    for name in names:
        value = args.get(name)
        if (isinstance(value, bool) or not isinstance(value, (int, float))
                or not math.isfinite(value) or not -1 <= value <= 1):
            raise ValueError(f"{name} must be a finite normalized image coordinate in [-1, 1]")
        result.append(float(value))
    return [result[index:index + 2] for index in range(0, len(result), 2)]


def rotation_degrees(args):
    value = args.get("rotation_deg", 0)
    if (isinstance(value, bool) or not isinstance(value, (int, float))
            or not math.isfinite(value) or not -180 <= value <= 180):
        raise ValueError("rotation_deg must be a finite angle in [-180, 180] degrees")
    return float(value)


def displacement(args, rotation_deg=0):
    result = []
    for name in ("delta_x", "delta_y"):
        value = args.get(name)
        if isinstance(value, bool) or not isinstance(value, (int, float)) or not math.isfinite(value):
            raise ValueError(f"{name} must be a finite displacement in millimetres")
        result.append(float(value))
    if not any(result) and not rotation_deg:
        raise ValueError("At least one of delta_x, delta_y and rotation_deg must be nonzero")
    return result


def pixel(point, width, height):
    """Normalized [-1, 1] photo coordinate to an integer pixel (edges included)."""
    x, y = point
    return [min(round((x + 1) * width / 2), width - 1), min(round((y + 1) * height / 2), height - 1)]


def decode_depth(payload, width, height):
    size = width * height * 2
    decoder = zlib.decompressobj()
    raw = decoder.decompress(payload, size + 1)
    if len(raw) != size or not decoder.eof or decoder.unused_data or decoder.unconsumed_tail:
        raise ValueError("Depth bytes do not match the photograph dimensions")
    return np.frombuffer(raw, dtype="<u2").reshape(height, width).copy()


def intrinsics_matrix(values):
    k = np.asarray(values, dtype=float).reshape(3, 3)
    if (not np.isfinite(k).all() or k[0, 0] <= 0 or k[1, 1] <= 0
            or not np.allclose(k[2], [0, 0, 1]) or k[0, 1] != 0 or k[1, 0] != 0):
        raise ValueError("Photograph intrinsics are not a valid pinhole matrix")
    return k


def transform(values):
    matrix = np.asarray(values, dtype=float)
    if (matrix.shape != (4, 4) or not np.isfinite(matrix).all()
            or not np.allclose(matrix[3], [0, 0, 0, 1])
            or not np.allclose(matrix[:3, :3].T @ matrix[:3, :3], np.eye(3), atol=1e-4)):
        raise ValueError("Invalid camera transform")
    return matrix


def deproject(k, columns, rows, depth_m):
    """Optical-frame points for rectified pixels (+X right, +Y down, +Z forward)."""
    columns = np.asarray(columns, dtype=float)
    rows = np.asarray(rows, dtype=float)
    depth_m = np.asarray(depth_m, dtype=float)
    return np.column_stack(((columns - k[0, 2]) * depth_m / k[0, 0],
                            (rows - k[1, 2]) * depth_m / k[1, 1], depth_m))


def ray(k, column, row):
    direction = np.array([(column - k[0, 2]) / k[0, 0], (row - k[1, 2]) / k[1, 1], 1.0])
    return direction / np.linalg.norm(direction)


def project(k, camera, point):
    """Pixel of a base-frame point, or None when it is behind the camera."""
    local = camera[:3, :3].T @ (np.asarray(point, dtype=float) - camera[:3, 3])
    if local[2] <= 1e-6:
        return None
    return [k[0, 0] * local[0] / local[2] + k[0, 2], k[1, 1] * local[1] / local[2] + k[1, 2]]
