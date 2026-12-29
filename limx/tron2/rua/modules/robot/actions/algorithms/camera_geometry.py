"""Pure-Python 3D<->2D head camera calibration and projective geometry for RUA perception tools.

Supports two mathematically exact modes (zero numpy dependency):
1. `full_3d` (recommended): >= 6 non-coplanar (base_xyz_mm <-> head pixel u,v) points spanning
   at least two Z heights (ΔZ >= 25 mm) -> solves the exact 3x4 camera projection matrix P via
   Hartley-normalized Direct Linear Transform (DLT) + Jacobi symmetric eigensolver. Enables BOTH:
   - Exact 3D -> 2D projection (`project_3d_to_pixel`, powers `rehearse_move` at any height)
   - Exact 2D -> 3D ray-plane intersection (`pixel_to_3d_on_plane`, powers `pixel_to_3d` / `move_arm_above_pixel`)
2. `planar_homography`: >= 4 points on a single tabletop plane -> solves exact 3x3 homography H
   for tabletop `pixel_to_3d_on_plane` and planar `project_3d_to_pixel`.

Calibration data is stored as `head_calibration.json` inside the robot module data directory.
"""

from __future__ import annotations

from datetime import datetime
import json
import math
from pathlib import Path
from typing import Any, Dict, List, Optional, Sequence, Tuple

from .....core import atomic_write_json


def _solve_linear(A: List[List[float]], b: List[float]) -> List[float]:
    n = len(b)
    M = [row[:] + [b[i]] for i, row in enumerate(A)]
    for col in range(n):
        piv = max(range(col, n), key=lambda r: abs(M[r][col]))
        M[col], M[piv] = M[piv], M[col]
        d = M[col][col]
        if abs(d) < 1e-12:
            raise ValueError("线性方程奇异（标定点共线或退化），请调整标定点分布")
        for j in range(col, n + 1):
            M[col][j] /= d
        for r in range(n):
            if r != col:
                f = M[r][col]
                for j in range(col, n + 1):
                    M[r][j] -= f * M[col][j]
    return [M[i][n] for i in range(n)]


def _smallest_eigenvector_symmetric(S: List[List[float]], max_sweeps: int = 80) -> List[float]:
    """Jacobi symmetric eigensolver returning the unit eigenvector for the smallest eigenvalue."""
    n = len(S)
    A = [row[:] for row in S]
    V = [[1.0 if i == j else 0.0 for j in range(n)] for i in range(n)]

    for _ in range(max_sweeps):
        max_off = 0.0
        p, q = 0, 1
        for i in range(n):
            for j in range(i + 1, n):
                v = abs(A[i][j])
                if v > max_off:
                    max_off = v
                    p, q = i, j
        if max_off < 1e-13:
            break

        app, aqq, apq = A[p][p], A[q][q], A[p][q]
        tau = (aqq - app) / (2.0 * apq)
        t = (1.0 / (tau + math.sqrt(1.0 + tau * tau))) if tau >= 0.0 else (-1.0 / (-tau + math.sqrt(1.0 + tau * tau)))
        c = 1.0 / math.sqrt(1.0 + t * t)
        s = t * c

        for i in range(n):
            if i != p and i != q:
                aip, aiq = A[i][p], A[i][q]
                A[i][p] = A[p][i] = c * aip - s * aiq
                A[i][q] = A[q][i] = s * aip + c * aiq
        A[p][p] = c * c * app - 2.0 * s * c * apq + s * s * aqq
        A[q][q] = s * s * app + 2.0 * s * c * apq + c * c * aqq
        A[p][q] = A[q][p] = 0.0

        for i in range(n):
            vip, viq = V[i][p], V[i][q]
            V[i][p] = c * vip - s * viq
            V[i][q] = s * vip + c * viq

    min_idx = min(range(n), key=lambda i: A[i][i])
    vec = [V[i][min_idx] for i in range(n)]
    norm = math.sqrt(sum(v * v for v in vec)) or 1.0
    return [v / norm for v in vec]


def _matmul(A: List[List[float]], B: List[List[float]]) -> List[List[float]]:
    r, k, c = len(A), len(B), len(B[0])
    return [[sum(A[i][m] * B[m][j] for m in range(k)) for j in range(c)] for i in range(r)]


def _ata(rows: List[List[float]]) -> List[List[float]]:
    cols = len(rows[0])
    out = [[0.0] * cols for _ in range(cols)]
    for row in rows:
        for i in range(cols):
            ri = row[i]
            if ri == 0.0:
                continue
            for j in range(i, cols):
                out[i][j] += ri * row[j]
    for i in range(cols):
        for j in range(i):
            out[i][j] = out[j][i]
    return out


def _normalize_points_nd(pts: List[List[float]]) -> Tuple[List[List[float]], List[List[float]]]:
    """Hartley isotropic normalization for 2D or 3D points returning `(norm_pts, T_mat)`."""
    dim = len(pts[0])
    n = len(pts)
    mean = [sum(p[d] for p in pts) / n for d in range(dim)]
    dists = [math.sqrt(sum((p[d] - mean[d]) ** 2 for d in range(dim))) for p in pts]
    avg_dist = sum(dists) / n
    if avg_dist < 1e-9:
        raise ValueError("标定点过于集中，无法求解投影变换")
    scale = math.sqrt(float(dim)) / avg_dist

    T = [[0.0] * (dim + 1) for _ in range(dim + 1)]
    for d in range(dim):
        T[d][d] = scale
        T[d][dim] = -scale * mean[d]
    T[dim][dim] = 1.0

    norm_pts = [[scale * (p[d] - mean[d]) for d in range(dim)] for p in pts]
    return norm_pts, T


def _invert_2d_norm(T: List[List[float]]) -> List[List[float]]:
    s = T[0][0]
    tx, ty = T[0][2], T[1][2]
    return [
        [1.0 / s, 0.0, -tx / s],
        [0.0, 1.0 / s, -ty / s],
        [0.0, 0.0, 1.0],
    ]


def _invert_3x3(M: List[List[float]]) -> List[List[float]]:
    cols = []
    for k in range(3):
        e = [1.0 if i == k else 0.0 for i in range(3)]
        cols.append(_solve_linear(M, e))
    return [[cols[j][i] for j in range(3)] for i in range(3)]


def _validate_dlt(rows: List[List[float]]) -> None:
    # A projective solution has one free scale. More free variables mean ambiguity.
    matrix = [row[:] for row in rows]
    rank = 0
    for col in range(len(rows[0])):
        pivot = max(range(rank, len(matrix)), key=lambda i: abs(matrix[i][col]))
        if abs(matrix[pivot][col]) < 1e-9:
            continue
        matrix[rank], matrix[pivot] = matrix[pivot], matrix[rank]
        for i in range(rank + 1, len(matrix)):
            factor = matrix[i][col] / matrix[rank][col]
            for j in range(col, len(rows[0])):
                matrix[i][j] -= factor * matrix[rank][j]
        rank += 1
        if rank >= len(rows[0]) - 1:
            return
    raise ValueError("标定点分布退化")


def solve_head_calibration(
    points: Sequence[Dict[str, Any]],
    *,
    image_width: int = 640,
    image_height: int = 480,
    default_table_z_mm: float = -390.0,
) -> Dict[str, Any]:
    """Fit head-camera 3D<->2D calibration from TCP-to-pixel correspondences."""
    if len(points) < 4:
        raise ValueError("至少需要 4 个标定点（推荐 >= 6 个且覆盖桌面与高空 2 个以上高度以启用完整 3D 预演）")

    w = int(image_width)
    h = int(image_height)
    if w <= 0 or h <= 0:
        raise ValueError("图像宽高必须大于 0")

    cleaned_pts: List[Dict[str, Any]] = []
    pts_3d: List[List[float]] = []
    pts_2d: List[List[float]] = []
    zs: List[float] = []

    for idx, pt in enumerate(points):
        xyz = pt.get("base_xyz_mm")
        if not isinstance(xyz, (list, tuple)) or len(xyz) != 3:
            raise ValueError(f"第 {idx + 1} 个标定点缺少有效 base_xyz_mm")
        x, y, z = float(xyz[0]), float(xyz[1]), float(xyz[2])
        if not all(math.isfinite(v) for v in (x, y, z)):
            raise ValueError("无效 TCP 坐标")
        if "u" in pt and "v" in pt:
            u = float(pt["u"])
            v = float(pt["v"])
            px, py = u * w, v * h
        elif "px" in pt and "py" in pt:
            px, py = float(pt["px"]), float(pt["py"])
            u, v = px / w, py / h
        else:
            raise ValueError(f"第 {idx + 1} 个标定点缺少 u/v 或 px/py 像素坐标")
        if not (0.0 <= u <= 1.0 and 0.0 <= v <= 1.0):
            raise ValueError(f"第 {idx + 1} 个标定点像素归一化坐标超出 [0, 1]")
        pts_3d.append([x, y, z])
        pts_2d.append([px, py])
        zs.append(z)
        cleaned_pts.append(
            {
                "base_xyz_mm": [round(x, 2), round(y, 2), round(z, 2)],
                "u": round(u, 5),
                "v": round(v, 5),
                "px": round(px, 2),
                "py": round(py, 2),
                "arm": str(pt.get("arm") or ""),
                "note": str(pt.get("note") or ""),
            }
        )

    z_span = max(zs) - min(zs)
    use_full_3d = len(cleaned_pts) >= 6 and z_span >= 25.0

    if use_full_3d:
        n3, T3 = _normalize_points_nd(pts_3d)
        n2, T2 = _normalize_points_nd(pts_2d)
        rows: List[List[float]] = []
        for (X, Y, Z), (px, py) in zip(n3, n2):
            rows.append([X, Y, Z, 1.0, 0.0, 0.0, 0.0, 0.0, -px * X, -px * Y, -px * Z, -px])
            rows.append([0.0, 0.0, 0.0, 0.0, X, Y, Z, 1.0, -py * X, -py * Y, -py * Z, -py])
        _validate_dlt(rows)
        vec = _smallest_eigenvector_symmetric(_ata(rows))
        P_norm = [vec[0:4], vec[4:8], vec[8:12]]
        P = _matmul(_matmul(_invert_2d_norm(T2), P_norm), T3)
        cx = sum(p[0] for p in pts_3d) / len(pts_3d)
        cy = sum(p[1] for p in pts_3d) / len(pts_3d)
        cz = sum(p[2] for p in pts_3d) / len(pts_3d)
        wc = P[2][0] * cx + P[2][1] * cy + P[2][2] * cz + P[2][3]
        scale_sign = -1.0 if wc < 0.0 else 1.0
        frob = math.sqrt(sum(v * v for r in P for v in r)) or 1.0
        P = [[(v * scale_sign) / frob for v in r] for r in P]

        errs: List[float] = []
        for (X, Y, Z), (px, py) in zip(pts_3d, pts_2d):
            ww = P[2][0] * X + P[2][1] * Y + P[2][2] * Z + P[2][3]
            if abs(ww) < 1e-12:
                raise ValueError("投影矩阵退化（w ≈ 0），请检查标定点是否有效")
            pred_x = (P[0][0] * X + P[0][1] * Y + P[0][2] * Z + P[0][3]) / ww
            pred_y = (P[1][0] * X + P[1][1] * Y + P[1][2] * Z + P[1][3]) / ww
            errs.append(math.hypot(pred_x - px, pred_y - py))
        rmse = math.sqrt(sum(e * e for e in errs) / len(errs))
        max_err = max(errs)

        return {
            "calibrated": True,
            "model_type": "full_3d",
            "image_size": [w, h],
            "default_table_z_mm": round(float(default_table_z_mm), 1),
            "plane_z_mm": round(sum(zs) / len(zs), 1),
            "z_span_mm": round(z_span, 1),
            "projection_matrix": P,
            "homography": None,
            "rmse_px": round(rmse, 3),
            "max_error_px": round(max_err, 3),
            "point_count": len(cleaned_pts),
            "points": cleaned_pts,
            "updated_at": datetime.now().astimezone().isoformat(timespec="seconds"),
        }

    if z_span >= 25:
        raise ValueError("多高度标定至少需要 6 点")
    # Planar homography fallback (>=4 coplanar tabletop points)
    pts_xy = [[p[0], p[1]] for p in pts_3d]
    n_xy, T_xy = _normalize_points_nd(pts_xy)
    n2, T2 = _normalize_points_nd(pts_2d)
    rows_h: List[List[float]] = []
    for (X, Y), (px, py) in zip(n_xy, n2):
        rows_h.append([X, Y, 1.0, 0.0, 0.0, 0.0, -px * X, -px * Y, -px])
        rows_h.append([0.0, 0.0, 0.0, X, Y, 1.0, -py * X, -py * Y, -py])
    _validate_dlt(rows_h)
    h_vec = _smallest_eigenvector_symmetric(_ata(rows_h))
    H_norm = [h_vec[0:3], h_vec[3:6], h_vec[6:9]]
    H = _matmul(_matmul(_invert_2d_norm(T2), H_norm), T_xy)
    if abs(H[2][2]) > 1e-12:
        H = [[v / H[2][2] for v in r] for r in H]

    errs_h: List[float] = []
    for (X, Y), (px, py) in zip(pts_xy, pts_2d):
        ww = H[2][0] * X + H[2][1] * Y + H[2][2]
        pred_x = (H[0][0] * X + H[0][1] * Y + H[0][2]) / ww
        pred_y = (H[1][0] * X + H[1][1] * Y + H[1][2]) / ww
        errs_h.append(math.hypot(pred_x - px, pred_y - py))
    rmse_h = math.sqrt(sum(e * e for e in errs_h) / len(errs_h))
    plane_z = round(sum(zs) / len(zs), 1)

    return {
        "calibrated": True,
        "model_type": "planar_homography",
        "image_size": [w, h],
        "default_table_z_mm": plane_z,
        "plane_z_mm": plane_z,
        "z_span_mm": round(z_span, 1),
        "projection_matrix": None,
        "homography": H,
        "rmse_px": round(rmse_h, 3),
        "max_error_px": round(max(errs_h), 3),
        "point_count": len(cleaned_pts),
        "points": cleaned_pts,
        "updated_at": datetime.now().astimezone().isoformat(timespec="seconds"),
    }


def project_3d_to_pixel(
    calib: Dict[str, Any],
    xyz_mm: Sequence[float],
    *,
    image_width: Optional[int] = None,
    image_height: Optional[int] = None,
) -> Dict[str, Any]:
    """Project a 3D `base_Link` point (mm) into normalized `(u, v)` and pixel `(px, py)` on the head camera."""
    if not calib or not calib.get("calibrated"):
        raise ValueError("头部相机尚未标定")
    cal_w, cal_h = int(calib["image_size"][0]), int(calib["image_size"][1])
    out_w = int(image_width or cal_w)
    out_h = int(image_height or cal_h)
    X, Y, Z = float(xyz_mm[0]), float(xyz_mm[1]), float(xyz_mm[2])

    if calib.get("model_type") == "full_3d" and calib.get("projection_matrix"):
        P = calib["projection_matrix"]
        ww = P[2][0] * X + P[2][1] * Y + P[2][2] * Z + P[2][3]
        if abs(ww) < 1e-12:
            raise ValueError("该 3D 点位于相机投影平面上，无法投影")
        cpx = (P[0][0] * X + P[0][1] * Y + P[0][2] * Z + P[0][3]) / ww
        cpy = (P[1][0] * X + P[1][1] * Y + P[1][2] * Z + P[1][3]) / ww
        u, v = cpx / cal_w, cpy / cal_h
    elif calib.get("homography"):
        H = calib["homography"]
        ww = H[2][0] * X + H[2][1] * Y + H[2][2]
        if abs(ww) < 1e-12:
            raise ValueError("单应性投影分母为零")
        cpx = (H[0][0] * X + H[0][1] * Y + H[0][2]) / ww
        cpy = (H[1][0] * X + H[1][1] * Y + H[1][2]) / ww
        u, v = cpx / cal_w, cpy / cal_h
    else:
        raise ValueError("标定数据无效，请重新标定")

    return {
        "u": round(u, 4),
        "v": round(v, 4),
        "px": round(u * out_w, 1),
        "py": round(v * out_h, 1),
        "in_frame": (0.0 <= u <= 1.0 and 0.0 <= v <= 1.0),
    }


def pixel_to_3d_on_plane(
    calib: Dict[str, Any],
    u: float,
    v: float,
    *,
    z_plane_mm: Optional[float] = None,
) -> Tuple[float, float, float]:
    """Intersect the head-camera ray at normalized `(u, v)` with horizontal plane `z = z_plane_mm`."""
    if not calib or not calib.get("calibrated"):
        raise ValueError("头部相机尚未标定")
    cal_w, cal_h = int(calib["image_size"][0]), int(calib["image_size"][1])
    px, py = float(u) * cal_w, float(v) * cal_h
    z_val = float(calib.get("default_table_z_mm", -390.0)) if z_plane_mm is None else float(z_plane_mm)

    if calib.get("model_type") == "full_3d" and calib.get("projection_matrix"):
        P = calib["projection_matrix"]
        A = [
            [P[0][0], P[0][1], -px],
            [P[1][0], P[1][1], -py],
            [P[2][0], P[2][1], -1.0],
        ]
        b = [
            -(z_val * P[0][2] + P[0][3]),
            -(z_val * P[1][2] + P[1][3]),
            -(z_val * P[2][2] + P[2][3]),
        ]
        X, Y, _s = _solve_linear(A, b)
        return round(X, 2), round(Y, 2), round(z_val, 2)

    if calib.get("homography"):
        H_inv = _invert_3x3(calib["homography"])
        ww = H_inv[2][0] * px + H_inv[2][1] * py + H_inv[2][2]
        if abs(ww) < 1e-12:
            raise ValueError("单应性反投影奇异")
        X = (H_inv[0][0] * px + H_inv[0][1] * py + H_inv[0][2]) / ww
        Y = (H_inv[1][0] * px + H_inv[1][1] * py + H_inv[1][2]) / ww
        return round(X, 2), round(Y, 2), round(z_val, 2)

    raise ValueError("标定数据无效，请重新标定")


class HeadCalibrationStore:
    """Atomic JSON store for fixed head-camera hand-eye calibration."""

    def __init__(self, data_dir: str | Path = ".") -> None:
        self.data_dir = Path(data_dir)
        self.file_path = self.data_dir / "head_calibration.json"

    def load(self) -> Optional[Dict[str, Any]]:
        if not self.file_path.is_file():
            return None
        try:
            data = json.loads(self.file_path.read_text(encoding="utf-8"))
            if isinstance(data, dict) and data.get("calibrated"):
                return data
        except Exception:
            return None
        return None

    def save(self, calib: Dict[str, Any]) -> Dict[str, Any]:
        # Validate no NaN/Infinity values before persisting.
        json.dumps(calib, allow_nan=False)
        atomic_write_json(self.file_path, calib)
        return calib

    def clear(self) -> bool:
        if self.file_path.is_file():
            self.file_path.unlink()
            return True
        return False

    def is_calibrated(self) -> bool:
        return self.load() is not None
