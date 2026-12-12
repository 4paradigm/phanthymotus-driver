"""ROS-free geometry for visual grasping on the Kuavo 5-W.

Keeps the maths that turns a detected box into arm target poses testable
off-robot. Image decoding / numpy live in the plugin; this module is plain
Python.

Conventions:
- points are ``[x, y, z]`` metres.
- matrices are 4x4 row-major ``list[list[float]]``.
- quaternions are ``[x, y, z, w]`` (ROS order).
- the *grasp orientation* (how the TCP faces) is a calibrated constant: a
  visual pipeline gives the box position/size, but the down-facing TCP
  quaternion depends on the end-effector frame and must be calibrated once.
"""

from __future__ import annotations

import json
import math


def _is_num(value):
    return isinstance(value, (int, float)) and not isinstance(value, bool) and math.isfinite(value)


def _coerce_sequence(value):
    """Accept a JSON array, a comma/space separated string, or string items."""
    if isinstance(value, str):
        text = value.strip()
        if text.startswith('['):
            try:
                value = json.loads(text)
            except ValueError:
                return value
        else:
            try:
                return [float(part) for part in text.replace(',', ' ').split()]
            except ValueError:
                return value
    if isinstance(value, (list, tuple)) and all(isinstance(v, str) for v in value):
        try:
            return [float(v) for v in value]
        except ValueError:
            return value
    return value


def vec3(value, field="vector"):
    value = _coerce_sequence(value)
    if not isinstance(value, (list, tuple)) or len(value) != 3 or not all(_is_num(v) for v in value):
        raise ValueError(f"{field}_must_be_3_finite_numbers")
    return [float(v) for v in value]


def quat_xyzw(value, field="quaternion"):
    value = _coerce_sequence(value)
    if not isinstance(value, (list, tuple)) or len(value) != 4 or not all(_is_num(v) for v in value):
        raise ValueError(f"{field}_must_be_4_finite_numbers")
    q = [float(v) for v in value]
    norm = math.sqrt(sum(c * c for c in q))
    if norm < 1e-9:
        raise ValueError(f"{field}_must_be_nonzero")
    return [c / norm for c in q]


def mat4(value, field="matrix"):
    if (not isinstance(value, (list, tuple)) or len(value) != 4
            or any(not isinstance(row, (list, tuple)) or len(row) != 4 or not all(_is_num(v) for v in row)
                   for row in value)):
        raise ValueError(f"{field}_must_be_4x4_finite_numbers")
    m = [[float(v) for v in row] for row in value]
    if any(abs(a - b) > 1e-6 for a, b in zip(m[3], (0.0, 0.0, 0.0, 1.0))):
        raise ValueError(f"{field}_last_row_must_be_0001")
    return m


def mat4_apply(m, p):
    x, y, z = p
    return [
        m[0][0] * x + m[0][1] * y + m[0][2] * z + m[0][3],
        m[1][0] * x + m[1][1] * y + m[1][2] * z + m[1][3],
        m[2][0] * x + m[2][1] * y + m[2][2] * z + m[2][3],
    ]


def mat4_mul(a, b):
    return [[sum(a[i][k] * b[k][j] for k in range(4)) for j in range(4)] for i in range(4)]


def quat_from_rpy(roll, pitch, yaw):
    cr, sr = math.cos(roll / 2), math.sin(roll / 2)
    cp, sp = math.cos(pitch / 2), math.sin(pitch / 2)
    cy, sy = math.cos(yaw / 2), math.sin(yaw / 2)
    return [
        sr * cp * cy - cr * sp * sy,
        cr * sp * cy + sr * cp * sy,
        cr * cp * sy - sr * sp * cy,
        cr * cp * cy + sr * sp * sy,
    ]


def backproject(px, py, depth_m, K):
    """Pixel + metric depth (metres) -> camera-frame point, using intrinsics K."""
    fx, fy, cx, cy = K[0], K[4], K[2], K[5]
    if fx <= 0 or fy <= 0 or depth_m <= 0:
        raise ValueError("invalid_projection_inputs")
    return [(px - cx) * depth_m / fx, (py - cy) * depth_m / fy, depth_m]


def quat_mul(a, b):
    """Hamilton product of two xyzw quaternions (a then b, a*b)."""
    ax, ay, az, aw = a
    bx, by, bz, bw = b
    return [
        aw * bx + ax * bw + ay * bz - az * by,
        aw * by - ax * bz + ay * bw + az * bx,
        aw * bz + ax * by - ay * bx + az * bw,
        aw * bw - ax * bx - ay * by - az * bz,
    ]


def dist3(a, b):
    """Euclidean distance between two 3-vectors."""
    pa = vec3(a, "a")
    pb = vec3(b, "b")
    return math.sqrt(sum((x - y) ** 2 for x, y in zip(pa, pb)))


def quat_angle(a, b):
    """Absolute rotation angle (radians) between two xyzw quaternions."""
    qa = quat_xyzw(a, "a")
    qb = quat_xyzw(b, "b")
    dot = abs(sum(x * y for x, y in zip(qa, qb)))
    return 2.0 * math.acos(min(1.0, max(-1.0, dot)))


def plan_bimanual_grasp(box_center_base, box_size, left_orientation, right_orientation, *,
                        clamp_axis="y", clearance_m=0.02, pre_clearance_m=0.10,
                        grasp_z_offset_m=0.0, lift_offset_z=0.10,
                        clamp_dir=None, clamp_extent=None):
    """Two-arm clamp plan: the two end planes bracket the box, claws press.

    When ``clamp_dir`` (2D unit-ish, base XY) and ``clamp_extent`` (the box's
    dimension across that direction) are given, the two arms approach along
    that *rotated* axis and the calibrated orientations are yaw-rotated to
    match: this handles a box whose faces are not aligned with base axes.
    Otherwise it falls back to the axis-aligned ``clamp_axis`` behaviour.
    """
    c = vec3(box_center_base, "box_center_base")
    lo = quat_xyzw(left_orientation, "left_orientation")
    ro = quat_xyzw(right_orientation, "right_orientation")
    z0 = c[2] + float(grasp_z_offset_m)

    if clamp_dir is not None or clamp_extent is not None:
        if clamp_dir is None or clamp_extent is None:
            raise ValueError("clamp_dir_and_extent_must_be_given_together")
        if (not isinstance(clamp_dir, (list, tuple)) or len(clamp_dir) != 2
                or not all(_is_num(v) for v in clamp_dir)):
            raise ValueError("clamp_dir_must_be_2_numbers")
        dx, dy = float(clamp_dir[0]), float(clamp_dir[1])
        norm = math.hypot(dx, dy)
        if norm < 1e-9:
            raise ValueError("clamp_dir_must_be_nonzero")
        dx, dy = dx / norm, dy / norm
        half = float(clamp_extent) / 2.0
        if half <= 0:
            raise ValueError("clamp_extent_must_be_positive")
        # Rotate +base_y onto clamp_dir so the calibrated orientations follow yaw.
        phi = math.atan2(-dx, dy)
        rot = quat_from_rpy(0.0, 0.0, phi)
        lo = quat_mul(rot, lo)
        ro = quat_mul(rot, ro)

        def pose(offset, dz):
            return [c[0] + dx * offset, c[1] + dy * offset, z0 + dz]

        def pair(gap, dz):
            return {"left": {"position": pose(half + gap, dz), "quaternion": lo},
                    "right": {"position": pose(-(half + gap), dz), "quaternion": ro}}
        return {"pre_grasp": pair(clearance_m + pre_clearance_m, 0.0),
                "grasp": pair(clearance_m, 0.0),
                "lift": pair(clearance_m, lift_offset_z)}

    axis = {"x": 0, "y": 1, "z": 2}.get(clamp_axis)
    if axis is None:
        raise ValueError("clamp_axis_must_be_x_y_or_z")
    if box_size is None:
        raise ValueError("box_size_required_for_bimanual_grasp")
    size = vec3(box_size, "box_size")
    half = size[axis] / 2.0

    def pose_a(offset, dz):
        p = [c[0], c[1], z0 + dz]
        p[axis] += offset
        return p

    def pair_a(gap, dz):
        return {"left": {"position": pose_a(half + gap, dz), "quaternion": lo},
                "right": {"position": pose_a(-(half + gap), dz), "quaternion": ro}}

    return {"pre_grasp": pair_a(clearance_m + pre_clearance_m, 0.0),
            "grasp": pair_a(clearance_m, 0.0),
            "lift": pair_a(clearance_m, lift_offset_z)}


def box_in_base(box_center_camera, camera_to_base, box_size=None):
    """Transform a camera-frame box centre (and size, unchanged) into base_link."""
    camera_to_base = mat4(camera_to_base, "camera_to_base")
    center = mat4_apply(camera_to_base, vec3(box_center_camera, "box_center_camera"))
    out = {"center_base": center}
    if box_size is not None:
        out["size"] = vec3(box_size, "box_size")
    return out


def detect_box_depth(depth, width, height, K, *, roi=None, near_min_m=0.05,
                     near_max_m=2.0, table_z_m=None, above_table_m=(0.01, 0.6),
                     min_pixels=400, return_points=False, max_points=4000):
    """Very small depth-only box detector (MVP, numpy required).

    ``depth`` is a uint16 millimetre array (or a flat buffer). Returns
    ``{'center_camera': [x,y,z], 'size': [w,h,d], 'pixels': n}`` in the camera
    frame, or ``None`` when nothing plausible is found.

    Assumes a roughly axis-aligned upright box resting on a table: selects
    pixels inside ``roi=(x0,y0,x1,y1)`` whose depth is ``near_min..near_max``
    and, when ``table_z_m`` is given, whose camera-Z height is within
    ``above_table_m`` above the table plane (plane normal = camera -Z for a
    downward-looking head camera). The bbox is the pixel extent of the
    selected region; depth is the median of the region. This is a starting
    point, not a trained detector -- validate against the real scene.
    """
    import numpy as np  # runtime dependency; imported lazily for offline tests

    if isinstance(depth, (bytes, bytearray, memoryview)):
        values = np.frombuffer(depth, dtype=np.uint16)
    else:
        values = np.asarray(depth, dtype=np.uint16)
    if values.size != width * height:
        raise ValueError("depth_size_mismatch")
    values = values.reshape(height, width)
    x0, y0, x1, y1 = roi if roi else (0, 0, width, height)
    x0, y0 = max(0, int(x0)), max(0, int(y0))
    x1, y1 = min(width, int(x1)), min(height, int(y1))
    if x1 <= x0 or y1 <= y0:
        return None

    window = values[y0:y1, x0:x1].astype(np.float64) / 1000.0  # mm -> m
    fx, fy, cx, cy = K[0], K[4], K[2], K[5]
    ys, xs = np.mgrid[y0:y1, x0:x1]
    z = window
    x = (xs - cx) * z / fx
    y = (ys - cy) * z / fy

    mask = (z >= near_min_m) & (z <= near_max_m) & np.isfinite(z)
    if table_z_m is not None:
        # Downward head camera: taller objects are closer (smaller z).
        rel = table_z_m - z
        mask &= (rel >= above_table_m[0]) & (rel <= above_table_m[1])
    if int(mask.sum()) < min_pixels:
        return None

    mz = z[mask]
    mx = x[mask]
    my = y[mask]
    center = [float(np.median(mx)), float(np.median(my)), float(np.median(mz))]
    zc = center[2]
    # Pixel extent -> metric size at that depth.
    sel_y, sel_x = np.nonzero(mask)
    px0, px1 = int(sel_x.min()) + x0, int(sel_x.max()) + x0
    py0, py1 = int(sel_y.min()) + y0, int(sel_y.max()) + y0
    width_m = (px1 - px0 + 1) * zc / fx
    height_m = (py1 - py0 + 1) * zc / fy
    result = {"center_camera": center,
              "size": [float(width_m), float(height_m), float(mz.max() - mz.min())],
              "pixels": int(mask.sum()),
              "bbox_px": [px0, py0, px1, py1]}
    if return_points:
        points = np.column_stack((mx, my, mz))
        if len(points) > max_points:
            picks = np.linspace(0, len(points) - 1, max_points).astype(np.intp)
            points = points[picks]
        result["points_camera"] = points.tolist()
    return result


def depth_stats(depth, width, height, roi=None, grid=(6, 8)):
    """Read-only depth statistics to help pick ``table_z_m`` and ``roi``.

    ``depth`` is uint16 millimetres (bytes from zlib or an array). Returns the
    full-frame median/min/max/valid, an optional ROI box stats, and a coarse
    grid of per-block medians (metres) so an ROI can be chosen from a headless
    session. No motion.
    """
    import numpy as np

    if isinstance(depth, (bytes, bytearray, memoryview)):
        values = np.frombuffer(depth, dtype=np.uint16)
    else:
        values = np.asarray(depth, dtype=np.uint16)
    if values.size != width * height:
        raise ValueError("depth_size_mismatch")
    d = values.reshape(height, width).astype(float) / 1000.0

    def _stats(block):
        v = block[block > 0]
        if v.size == 0:
            return {"valid": 0}
        return {"valid": int(v.size), "median_m": round(float(np.median(v)), 3),
                "min_m": round(float(v.min()), 3), "max_m": round(float(v.max()), 3)}

    out = {"full": _stats(d)}
    if roi is not None:
        x0, y0, x1, y1 = (int(v) for v in roi)
        x0, x1 = max(0, min(width, x0)), max(0, min(width, x1))
        y0, y1 = max(0, min(height, y0)), max(0, min(height, y1))
        if x1 > x0 and y1 > y0:
            out["roi"] = {"box": [x0, y0, x1, y1], **_stats(d[y0:y1, x0:x1])}
        else:
            out["roi"] = {"box": [x0, y0, x1, y1], "valid": 0}
    rows, cols = grid
    blocks = []
    for r in range(rows):
        by0, by1 = r * height // rows, (r + 1) * height // rows
        row = []
        for c in range(cols):
            bx0, bx1 = c * width // cols, (c + 1) * width // cols
            cell = d[by0:by1, bx0:bx1]
            v = cell[cell > 0]
            row.append(round(float(np.median(v)), 2) if v.size else None)
        blocks.append({"y": [by0, by1], "median_m": row})
    out["grid"] = {"rows": rows, "cols": cols, "x_cell": width // cols,
                   "y_cell": height // rows, "blocks": blocks}
    return out


def obb_base(points_camera, camera_to_base, *, clamp_short=True):
    """Oriented bounding box of camera points in base_link (yaw-aware).

    Projects base-frame XY points onto their principal axis and the
    perpendicular, giving the rectangle centre, its two horizontal side
    lengths and the direction to clamp across (the shorter side by default).
    Handles a box whose faces are not aligned with base axes.

    Returns ``{'center_base', 'size': [ext_u, ext_v, ext_z], 'clamp_dir':
    [dx, dy], 'clamp_extent': e}``. ``clamp_dir`` is normalised and oriented
    toward +y so the left/right arm assignment stays consistent.
    """
    import numpy as np
    m = mat4(camera_to_base, "camera_to_base")
    arr = np.asarray(points_camera, dtype=float)
    if arr.ndim != 2 or arr.shape[1] != 3 or len(arr) < 3:
        raise ValueError("need_at_least_3_points")
    rot = np.array([[m[0][0], m[0][1], m[0][2]],
                    [m[1][0], m[1][1], m[1][2]],
                    [m[2][0], m[2][1], m[2][2]]])
    trans = np.array([m[0][3], m[1][3], m[2][3]])
    base = arr @ rot.T + trans
    xy = base[:, :2]
    centroid = xy.mean(axis=0)
    centered = xy - centroid
    cov = np.cov(centered.T)
    eigvals, eigvecs = np.linalg.eigh(cov)
    u = eigvecs[:, int(np.argmax(eigvals))]
    norm = float(np.linalg.norm(u))
    if norm < 1e-9:
        raise ValueError("degenerate_points")
    u = u / norm
    v = np.array([-u[1], u[0]])
    pu = centered @ u
    pv = centered @ v
    ext_u = float(pu.max() - pu.min())
    ext_v = float(pv.max() - pv.min())
    cu = float((pu.max() + pu.min()) / 2.0)
    cv = float((pv.max() + pv.min()) / 2.0)
    cxy = centroid + u * cu + v * cv
    z = base[:, 2]
    cz = float((z.max() + z.min()) / 2.0)
    ext_z = float(z.max() - z.min())
    if (ext_u <= ext_v) == bool(clamp_short):
        direction, extent = u, ext_u
    else:
        direction, extent = v, ext_v
    if direction[1] < 0:
        direction = -direction
    return {"center_base": [float(cxy[0]), float(cxy[1]), cz],
            "size": [ext_u, ext_v, ext_z],
            "clamp_dir": [float(direction[0]), float(direction[1])],
            "clamp_extent": extent}
