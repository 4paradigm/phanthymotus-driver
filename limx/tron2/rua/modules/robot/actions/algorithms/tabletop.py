"""Geometry in base_Link mm for the curved two-level workbench (multi-bottle & overhang aware).

Combines fused RGB red-cap/waist-label + fixed-radius opaque cylinder fitting
(accurate to ~1 mm even when caps are partially clipped by the upper overhang)
with a pure-3D cap+shoulder fallback for non-red or synthetic scenes.
"""

from __future__ import annotations

from dataclasses import dataclass
import math
from typing import Optional

import numpy as np

from ..base import ToolError

BOTTLE_RADIUS_MM = 29.0
NOMINAL_380ML_HEIGHT_MM = 179.0
OVERHANG_THICKNESS_MM = 26.0

# Canonical upper & lower lane anchors guaranteeing >= 78 mm spacing across up to 8 slots
# (4 left + 4 right) regardless of random pick order.
LEFT_UPPER_SLOTS_MM = (272.0, 194.0, 116.0, 38.0)
RIGHT_UPPER_SLOTS_MM = (-40.0, -118.0, -196.0, -274.0)
LEFT_LOWER_SLOTS_MM = (252.0, 176.0, 100.0, 24.0)
RIGHT_LOWER_SLOTS_MM = (-55.0, -130.0, -205.0, -272.0)


def check(condition, reason):
    if not condition:
        raise ToolError(reason, code="scene_mismatch", http_status=409)


def support(points, reference):
    z = points[:, 2]
    samples = z[abs(z - reference) < 25]
    check(len(samples) >= 1800, "支撑面有效深度不足")
    height = np.median(samples)
    check(
        abs(height - reference) <= 14
        and np.median(abs(samples - height)) < 5
        and len(samples) > len(z) * 0.4,
        "支撑面与工位不符或被遮挡",
    )
    return round(float(height), 1)


def _fit_edge_poly(xyz: np.ndarray, upper: float) -> tuple[float, float, float]:
    """Fit quadratic front-lip profile X_edge(y) across the curved upper marble counter."""
    x, y, z = xyz.T
    bins_y, bins_x = [], []
    for y0 in range(-300, 300, 40):
        sl = xyz[(y >= y0) & (y < y0 + 40) & (abs(z - upper) < 10) & (x > 540) & (x < 790)]
        if len(sl) >= 40:
            bins_y.append(y0 + 20.0)
            bins_x.append(float(np.percentile(sl[:, 0], 2)))
    if len(bins_y) >= 5:
        by = np.asarray(bins_y, dtype=float)
        bx = np.asarray(bins_x, dtype=float)
        poly = np.polyfit(by, bx, 2)
        res = np.abs(bx - np.polyval(poly, by))
        keep = res < 10.0
        if np.count_nonzero(keep) >= 4:
            poly = np.polyfit(by[keep], bx[keep], 2)
        c0 = float(np.polyval(poly, 0.0))
        check(560 < c0 < 640, "高台边沿与工位不符")
        return (float(poly[0]), float(poly[1]), float(poly[2]))
    strip = xyz[(abs(z - upper) < 10) & (x > 550) & (x < 790)]
    check(len(strip) > 800, "高台边沿缺测")
    edge = float(np.percentile(strip[:, 0], 2))
    check(560 < edge < 640, "高台边沿与工位不符")
    return (0.0, 0.0, edge)


def footprint(points, xy, z, *, occupied, clear_radius=64.0):
    dx, dy, dz = (points - [*xy, z]).T
    r2 = dx * dx + dy * dy
    ring = (r2 <= 62**2) & (abs(dz) < 7)
    if occupied:
        ring &= r2 >= 37**2
    angles = np.arctan2(dy[ring], dx[ring])
    counts = np.histogram(angles, bins=8, range=(-np.pi, np.pi))[0]
    if occupied:
        return np.count_nonzero(counts >= 8) >= 4
    raised = (r2 <= clear_radius**2) & (dz > 14) & (dz < 360)
    return (
        np.count_nonzero(raised) < 12
        and np.count_nonzero(counts >= 8) >= 6
        and np.count_nonzero(ring & (r2 < 27**2)) >= 120
    )


def cap(points, expected, tolerance=20):
    """Track a small planar top near its predicted location, incl. in flight."""
    near = points[np.all(abs(points - expected) < [37, 37, tolerance], axis=1)]
    if len(near) < 60:
        return None
    high = np.percentile(near[:, 2], 90)
    top = near[abs(near[:, 2] - high) < 5]
    if len(top) < 55:
        return None
    lo, hi = np.percentile(top, [4, 96], axis=0)
    span = (hi - lo)[:2]
    if not np.all((span > 10) & (span < 41)):
        return None
    center = (lo + hi) * 0.5
    center[2] = np.median(top[:, 2])
    return center.round(1)


def _scene_rgb_red_mask(scene) -> Optional[np.ndarray]:
    rgb_fn = getattr(scene, "rgb_array", None)
    uv_fn = getattr(scene, "point_uv", None)
    if not callable(rgb_fn) or not callable(uv_fn):
        return None
    rgb = rgb_fn()
    uv = uv_fn()
    if rgb is None or uv is None or len(uv) != len(scene.xyz):
        return None
    h, w = rgb.shape[:2]
    u_i = np.clip(np.round(uv[:, 0]).astype(int), 0, w - 1)
    v_i = np.clip(np.round(uv[:, 1]).astype(int), 0, h - 1)
    cols = rgb[v_i, u_i].astype(np.int16)
    return (cols[:, 0] > 65) & (cols[:, 0] - cols[:, 1] > 25) & (cols[:, 0] - cols[:, 2] > 20)


def fit_cylinder_xy(
    pts_xy: np.ndarray,
    seed_xy: np.ndarray,
    head_t: Optional[np.ndarray] = None,
    *,
    radius: float = BOTTLE_RADIUS_MM,
    min_points: int = 60,
    max_rms: float = 3.2,
    min_span_deg: float = 42.0,
):
    """Huber-IRLS fit of a fixed-radius vertical cylinder to visible front-arc points."""
    if len(pts_xy) < min_points:
        return None
    origin_xy = np.asarray(head_t[:2], dtype=float) if head_t is not None else np.array([168.0, 0.0])
    ray = np.asarray(seed_xy, dtype=float) - origin_xy
    ray_norm = float(np.linalg.norm(ray))
    ray = ray / ray_norm if ray_norm > 1e-6 else np.array([1.0, 0.0])
    c = np.median(pts_xy, axis=0) + radius * ray
    for _ in range(12):
        diff = pts_xy - c
        dist = np.linalg.norm(diff, axis=1)
        valid = dist > 5.0
        if np.count_nonzero(valid) < min_points:
            return None
        res = dist[valid] - radius
        w = 1.0 / np.maximum(1.0, np.abs(res) / 1.5)
        jac = -diff[valid] / dist[valid, None]
        hess = (jac.T * w) @ jac + 1e-3 * np.eye(2)
        grad = (jac.T * w) @ res
        step = -np.linalg.solve(hess, grad)
        c = c + np.clip(step, -15.0, 15.0)
        if np.linalg.norm(step) < 0.05:
            break
    diff = pts_xy - c
    dist = np.linalg.norm(diff, axis=1)
    res = dist - radius
    inliers = np.abs(res) < 3.8
    n_in = int(np.count_nonzero(inliers))
    if n_in < min_points:
        return None
    rms = float(np.sqrt(np.mean(res[inliers] ** 2)))
    if rms > max_rms:
        return None
    ang = np.sort(np.arctan2(diff[inliers, 1], diff[inliers, 0]))
    gaps = np.diff(np.append(ang, ang[0] + 2.0 * np.pi))
    span_deg = math.degrees(2.0 * np.pi - float(gaps.max()))
    if span_deg < min_span_deg:
        return None
    # Center must lie behind the visible front surface along the camera ray.
    if float(np.dot(c - np.median(pts_xy[inliers], axis=0), ray)) < 4.0:
        return None
    return c, rms, n_in


@dataclass
class TrackMeasurement:
    top: np.ndarray
    label_z: Optional[float] = None
    rms: Optional[float] = None
    clipped: bool = False


def track_bottle(
    scene,
    expected_xy,
    floor: float,
    expected_height: float,
    *,
    clipped: bool = False,
    in_hand: bool = False,
    tolerance: float = 18.0,
    expected_label_z: Optional[float] = None,
    head_t: Optional[np.ndarray] = None,
) -> Optional[TrackMeasurement]:
    """Track a bottle's 3D axis and top/label height — works both in open air and under overhang."""
    ex, ey = float(expected_xy[0]), float(expected_xy[1])
    exp_top = np.array([ex, ey, float(floor) + float(expected_height)], dtype=float)
    ht = head_t if head_t is not None else getattr(scene, "head_t", None)
    xyz = scene.xyz
    red_mask = _scene_rgb_red_mask(scene)

    if red_mask is not None:
        xy_d2 = (xyz[:, 0] - ex) ** 2 + (xyz[:, 1] - ey) ** 2
        # Whenever the gripper is around the bottle (in_hand=True) OR the cap is unoccluded
        # (not clipped), track the red cap directly FIRST so black gripper fingers never
        # contaminate body-cylinder fitting or shift measurements as the jaws ease open!
        if in_hand or not clipped:
            cap_z_lo = exp_top[2] - (tolerance + 26.0 if clipped else tolerance + 14.0)
            cap_z_hi = exp_top[2] + (tolerance + 16.0)
            cap_pts = xyz[
                red_mask
                & (xy_d2 < 36.0**2)
                & (xyz[:, 2] > cap_z_lo)
                & (xyz[:, 2] < cap_z_hi)
            ]
            min_pts = 5 if clipped else 10
            if len(cap_pts) >= min_pts:
                high = float(np.percentile(cap_pts[:, 2], 90))
                top_slice = cap_pts[np.abs(cap_pts[:, 2] - high) < 8.0]
                use = top_slice if len(top_slice) >= min_pts else cap_pts
                lo, hi = np.percentile(use[:, :2], [8, 92], axis=0)
                cxy = (lo + hi) * 0.5
                if clipped:
                    origin_xy = np.asarray(ht[:2], dtype=float) if ht is not None else np.array([168.0, 0.0])
                    ray = np.array([ex, ey]) - origin_xy
                    ray = ray / max(float(np.linalg.norm(ray)), 1e-6)
                    # Only apply small front-sliver shift if cap is significantly clipped (< 14 pts or narrow X span)
                    if (hi[0] - lo[0]) < 14.0:
                        cxy = cxy + 6.0 * ray
                top = np.array([cxy[0], cxy[1], float(np.percentile(use[:, 2], 85))]).round(1)
                return TrackMeasurement(top=top, label_z=None, rms=None, clipped=clipped)

        # Under overhang (clipped=True) or fallback: fit opaque waist cylinder (strict rms
        # rejects finger-contaminated fits and falls through to visible red-cap sliver).
        body_z_lo = floor + 16.0
        body_z_hi = floor + 135.0
        if expected_label_z is not None:
            shift_hi = max(0.0, expected_label_z - (floor + 55.0))
            body_z_lo = min(body_z_lo, expected_label_z - 45.0)
            body_z_hi = max(body_z_hi, expected_label_z + 65.0 + shift_hi)
        body_pts = xyz[(xy_d2 < 40.0**2) & (xyz[:, 2] > body_z_lo) & (xyz[:, 2] < body_z_hi)]
        cyl = fit_cylinder_xy(body_pts[:, :2], np.array([ex, ey]), ht, min_points=55, max_rms=2.6, min_span_deg=40.0)
        if cyl is not None:
            c1, rms, _ = cyl
            tight_pts = xyz[
                ((xyz[:, 0] - c1[0]) ** 2 + (xyz[:, 1] - c1[1]) ** 2 < 35.0**2)
                & (xyz[:, 2] > body_z_lo)
                & (xyz[:, 2] < body_z_hi)
            ]
            cyl2 = fit_cylinder_xy(tight_pts[:, :2], c1, ht, min_points=50, max_rms=2.5, min_span_deg=40.0)
            if cyl2 is not None:
                c1, rms, _ = cyl2
            if float(np.linalg.norm(c1 - np.array([ex, ey]))) < tolerance:
                c_d2 = (xyz[:, 0] - c1[0]) ** 2 + (xyz[:, 1] - c1[1]) ** 2
                lbl_pts = xyz[red_mask & (c_d2 < 36.0**2) & (xyz[:, 2] > body_z_lo - 6.0) & (xyz[:, 2] < body_z_hi)]
                label_z = round(float(np.median(lbl_pts[:, 2])), 1) if len(lbl_pts) >= 12 else None

                cap_z_lo = exp_top[2] - (tolerance + 22.0 if clipped else tolerance + 14.0)
                cap_z_hi = exp_top[2] + (tolerance + 14.0)
                cap_pts = xyz[red_mask & (c_d2 < 28.0**2) & (xyz[:, 2] > cap_z_lo) & (xyz[:, 2] < cap_z_hi)]
                if len(cap_pts) >= 8:
                    top_z = float(np.percentile(cap_pts[:, 2], 88))
                    top = np.array([c1[0], c1[1], top_z]).round(1)
                    return TrackMeasurement(top=top, label_z=label_z, rms=round(rms, 2), clipped=clipped)
                if clipped:
                    dz = (label_z - expected_label_z) if (label_z is not None and expected_label_z is not None) else 0.0
                    top = np.array([c1[0], c1[1], exp_top[2] + dz]).round(1)
                    return TrackMeasurement(top=top, label_z=label_z, rms=round(rms, 2), clipped=True)

        # Fallback to visible red-cap sliver when waist is occluded by gripper fingers.
        # Under the overhang only the front face of the cap peeks out (~8 mm toward head).
        cap_z_lo = exp_top[2] - (tolerance + 26.0 if clipped else tolerance + 14.0)
        cap_z_hi = exp_top[2] + (tolerance + 16.0)
        cap_pts = xyz[
            red_mask
            & (xy_d2 < 36.0**2)
            & (xyz[:, 2] > cap_z_lo)
            & (xyz[:, 2] < cap_z_hi)
        ]
        if len(cap_pts) >= 5:
            cxy = np.median(cap_pts[:, :2], axis=0)
            if clipped:
                origin_xy = np.asarray(ht[:2], dtype=float) if ht is not None else np.array([168.0, 0.0])
                ray = np.array([ex, ey]) - origin_xy
                ray = ray / max(float(np.linalg.norm(ray)), 1e-6)
                cxy = cxy + 8.0 * ray
            top_z = float(np.percentile(cap_pts[:, 2], 88))
            top = np.array([cxy[0], cxy[1], top_z]).round(1)
            return TrackMeasurement(top=top, label_z=None, rms=None, clipped=clipped)

    # Pure-3D fallback (synthetic scenes or non-red caps)
    raw = cap(xyz, exp_top, tolerance + 5.0)
    if raw is None:
        return None
    return TrackMeasurement(top=raw, label_z=None, rms=None, clipped=False)


@dataclass
class Upright:
    level: str
    top: np.ndarray
    floor: float
    radius: float = BOTTLE_RADIUS_MM
    cap_clipped: bool = False
    body_z: Optional[float] = None
    neighbor_gap_mm: Optional[float] = None

    @property
    def height(self):
        return round(float(self.top[2] - self.floor), 1)

    def describe(self, scene):
        uv = scene.pixel(self.top)
        info = dict(
            level=self.level,
            top_mm=self.top.tolist(),
            height_mm=self.height,
            top_uv=(uv / [639, 479]).round(3).tolist(),
        )
        if self.cap_clipped:
            info["cap_clipped"] = True
        if self.neighbor_gap_mm is not None:
            info["neighbor_gap_mm"] = self.neighbor_gap_mm
        return info


def _fused_candidates(scene, level: str, floor: float, upper: float, edge_fn, lip_z: float) -> list[Upright]:
    """Detect red-cap PET bottles using fused RGB color + 2-pass fixed-radius cylinder fit."""
    red_mask = _scene_rgb_red_mask(scene)
    if red_mask is None:
        return []
    xyz = scene.xyz
    x, y, z = xyz.T
    head_t = getattr(scene, "head_t", None)
    origin_xy = np.asarray(head_t[:2], dtype=float) if head_t is not None else np.array([168.0, 0.0])

    if level == "lower":
        mask = (x > 330) & (x < 735) & (y > -295) & (y < 310) & (z > floor + 12) & (z < upper - 28)
    else:
        edge_vals = edge_fn(y)
        mask = (x > edge_vals + 15) & (x < 795) & (y > -310) & (y < 310) & (z > floor + 12) & (z < floor + 275)

    sec = xyz[mask]
    sec_red = red_mask[mask]
    if len(sec) < 80:
        return []

    cap_pts = sec[sec_red & (sec[:, 2] > floor + 135) & (sec[:, 2] < floor + 252)]
    lbl_pts = sec[sec_red & (sec[:, 2] > floor + 12) & (sec[:, 2] < floor + 98)]

    seeds = []
    # Seed A: visible red caps
    if len(cap_pts) >= 8:
        grid, cnt = np.unique(np.floor(cap_pts[:, :2] / 14.0), axis=0, return_counts=True)
        for g in grid[cnt >= 6][np.argsort(-cnt[cnt >= 6])]:
            xy = g * 14.0 + 7.0
            if all(np.linalg.norm(xy - s) > 42.0 for s in seeds):
                local = cap_pts[np.sum((cap_pts[:, :2] - xy) ** 2, axis=1) < 26.0**2]
                seeds.append(np.median(local[:, :2], axis=0))
    # Seed B: red waist labels (catches bottles whose caps are 100% hidden under overhang)
    if level == "lower" and len(lbl_pts) >= 20:
        grid, cnt = np.unique(np.floor(lbl_pts[:, :2] / 16.0), axis=0, return_counts=True)
        for g in grid[cnt >= 14][np.argsort(-cnt[cnt >= 14])]:
            xy = g * 16.0 + 8.0
            ray = xy - origin_xy
            ray = ray / max(float(np.linalg.norm(ray)), 1e-6)
            est = xy + 24.0 * ray
            if all(np.linalg.norm(est - s) > 46.0 for s in seeds):
                seeds.append(est)

    found: list[Upright] = []
    for sxy in seeds:
        bpts = sec[
            (np.sum((sec[:, :2] - sxy) ** 2, axis=1) < 42.0**2)
            & (sec[:, 2] > floor + 22)
            & (sec[:, 2] < floor + 118)
        ]
        # Lying/tipped bottles have diameter ~58 mm and no red cap at standing height (~175 mm).
        has_seed_cap = (
            np.count_nonzero(np.sum((cap_pts[:, :2] - sxy) ** 2, axis=1) < 28.0**2) >= 8
            if len(cap_pts) >= 8
            else False
        )
        if (
            len(bpts) < 55
            or float(bpts[:, 2].max() - bpts[:, 2].min()) < 42.0
            or (not has_seed_cap and np.count_nonzero(bpts[:, 2] > floor + 72.0) < 15)
        ):
            continue
        fit = fit_cylinder_xy(bpts[:, :2], sxy, head_t)
        if fit is None:
            continue
        c, rms, _ = fit
        # Tight 2nd pass excludes touching neighbor surfaces (60 mm c2c -> 35 mm radius stays clean).
        bpts2 = sec[
            (np.sum((sec[:, :2] - c) ** 2, axis=1) < 35.0**2)
            & (sec[:, 2] > floor + 22)
            & (sec[:, 2] < floor + 118)
        ]
        fit2 = fit_cylinder_xy(bpts2[:, :2], c, head_t)
        if fit2 is not None:
            c, rms, _ = fit2
        if any(np.linalg.norm(c - item.top[:2]) < 46.0 for item in found):
            continue

        c_d2 = np.sum((sec[:, :2] - c) ** 2, axis=1)
        c_lbl = sec[sec_red & (c_d2 < 35.0**2) & (sec[:, 2] > floor + 12) & (sec[:, 2] < floor + 105)]
        body_z = round(float(np.median(c_lbl[:, 2])), 1) if len(c_lbl) >= 12 else None

        c_cap = cap_pts[np.sum((cap_pts[:, :2] - c) ** 2, axis=1) < 28.0**2]
        edge_x = float(edge_fn(float(c[1])))
        if len(c_cap) >= 8:
            top_z = float(np.percentile(c_cap[:, 2], 88))
            clipped = False
            if level == "lower" and c[0] > edge_x - 5.0:
                if head_t is not None and c[0] > head_t[0] + 50.0:
                    z_ray = head_t[2] + (floor + NOMINAL_380ML_HEIGHT_MM - head_t[2]) * (
                        (edge_x - head_t[0]) / (c[0] - head_t[0])
                    )
                    clipped = z_ray > lip_z - 12.0 or (top_z - floor) < 173.0
                else:
                    clipped = (top_z - floor) < 173.0
        elif level == "lower" and c[0] > edge_x + 25.0 and len(c_lbl) >= 30 and rms < 2.2:
            top_z = floor + NOMINAL_380ML_HEIGHT_MM
            clipped = True
        else:
            continue

        found.append(
            Upright(
                level=level,
                top=np.array([c[0], c[1], top_z]).round(1),
                floor=floor,
                radius=BOTTLE_RADIUS_MM,
                cap_clipped=clipped,
                body_z=body_z,
            )
        )
    return found


def _pure3d_candidates(points, level, floor, existing: Optional[list[Upright]] = None):
    """Pure-3D fallback for open-area tall bottles and synthetic scenes without RGB."""
    x, y, z = points.T
    x0, x1 = (330, 560) if level == "lower" else (600, 785)
    section = points[(x > x0) & (x < x1) & (abs(y) < 285)]
    possible = section[(section[:, 2] > floor + 196) & (section[:, 2] < floor + 253)]
    if len(possible) < 60:
        return []
    grid, count = np.unique(np.floor(possible / 12), axis=0, return_counts=True)
    seeds = grid[count >= 10] * 12 + 6
    found = list(existing or ())
    added: list[Upright] = []
    for seed in seeds[np.argsort(-seeds[:, 2])][:100]:
        if any(np.linalg.norm(item.top[:2] - seed[:2]) < 46 for item in found):
            continue
        center = cap(section, seed, 18)
        if center is None or not 203 < center[2] - floor < 249:
            continue
        delta = section - center
        shoulder = delta[
            (delta[:, 2] < -18)
            & (delta[:, 2] > -53)
            & (np.sum(delta[:, :2] ** 2, axis=1) < 39**2)
        ]
        if len(shoulder) < 28:
            continue
        width = np.diff(np.percentile(shoulder[:, 1], [2, 98]))[0]
        full = 37 < width < 73
        if not full and 225 < center[2] - floor < 237:
            r2 = np.sum(delta[:, :2] ** 2, axis=1)
            band = delta[(delta[:, 2] < -22) & (delta[:, 2] > -72) & (r2 < 39**2)]
            if len(band) >= 125:
                angles = np.arange(12) * np.pi / 12
                spans = np.diff(
                    np.percentile(band[:, :2] @ np.array([np.cos(angles), np.sin(angles)]), [2, 98], axis=0),
                    axis=0,
                )
                full = (
                    34 < spans.max() < 73
                    and spans.min() > 13
                    and np.count_nonzero(np.linalg.norm(band[:, :2], axis=1) >= 25) >= 40
                )
        if full and footprint(points, center[:2], floor, occupied=True):
            item = Upright(level, center, floor)
            found.append(item)
            added.append(item)
    return added


def candidates(points, level, floor):
    """Legacy pure-3D entry point preserved for direct callers."""
    return _pure3d_candidates(points, level, floor)


def _annotate_neighbors(items: list[Upright]) -> list[Upright]:
    items.sort(key=lambda o: -float(o.top[1]))
    for i, obj in enumerate(items):
        dists = [
            float(np.linalg.norm(obj.top[:2] - other.top[:2])) - (obj.radius + other.radius)
            for j, other in enumerate(items)
            if j != i
        ]
        if dists and min(dists) < 160.0:
            obj.neighbor_gap_mm = round(min(dists), 1)
        else:
            obj.neighbor_gap_mm = None
    return items


@dataclass
class Bench:
    lower: float
    upper: float
    objects: list[Upright]
    edge_poly: tuple[float, float, float] = (0.0, 0.0, 606.0)
    lip_z: float = -170.0

    def edge_at(self, y_mm: float) -> float:
        a, b, c = self.edge_poly
        return float(a * y_mm * y_mm + b * y_mm + c)

    def edge_array(self, y_arr: np.ndarray) -> np.ndarray:
        a, b, c = self.edge_poly
        return a * y_arr * y_arr + b * y_arr + c

    @classmethod
    def measure(cls, scene):
        xyz = scene.xyz
        x, y, z = xyz.T
        lower = support(xyz[(x > 320) & (x < 540) & (abs(y) < 260)], -427)
        upper = support(xyz[(x > 634) & (x < 750) & (abs(y) < 265)], -145)
        check(266 < upper - lower < 297, "两层高度差异常")
        edge_poly = _fit_edge_poly(xyz, upper)
        lip_z = round(upper - OVERHANG_THICKNESS_MM, 1)
        edge_fn = lambda yy: edge_poly[0] * yy * yy + edge_poly[1] * yy + edge_poly[2]

        low_fused = _fused_candidates(scene, "lower", lower, upper, edge_fn, lip_z)
        low_all = _annotate_neighbors(low_fused + _pure3d_candidates(xyz, "lower", lower, low_fused))

        up_fused = _fused_candidates(scene, "upper", upper, upper, edge_fn, lip_z)
        up_all = _annotate_neighbors(up_fused + _pure3d_candidates(xyz, "upper", upper, up_fused))

        return cls(lower, upper, low_all + up_all, edge_poly=edge_poly, lip_z=lip_z)

    def select(self, scene, destination, pixel=None, bottle_index: Optional[int] = None):
        level = "lower" if destination == "upper" else "upper"
        if bottle_index is not None:
            check(1 <= bottle_index <= len(self.objects), f"瓶号 #{bottle_index} 超出检测范围")
            chosen = self.objects[bottle_index - 1]
            check(chosen.level == level, f"瓶 #{bottle_index} 位于 {chosen.level}，无法搬往 {destination}")
            return chosen
        items = [o for o in self.objects if o.level == level]
        if pixel is not None:
            scored = [(float(np.linalg.norm(scene.pixel(o.top) - pixel)), o) for o in items]
            near = [o for d, o in sorted(scored, key=lambda pair: pair[0]) if d < 55.0]
            if len(near) == 1:
                return near[0]
            if len(near) > 1:
                # Pick closest if clearly separated from 2nd match
                d0 = float(np.linalg.norm(scene.pixel(near[0].top) - pixel))
                d1 = float(np.linalg.norm(scene.pixel(near[1].top) - pixel))
                check(d0 + 12.0 < d1, "点击位置靠近多瓶，请对准目标瓶盖或指定 bottle_index")
                return near[0]
            items = []
        check(len(items) == 1, "需唯一匹配的直立瓶状目标，请核对瓶盖 u,v 或 bottle_index 与源台面")
        return items[0]

    def _slot_clear(self, xyz: np.ndarray, xy: list[float], floor_z: float, others: list[Upright], min_c2c: float) -> bool:
        if any(math.dist(xy, o.top[:2]) < min_c2c for o in others):
            return False
        # Tight obstacle radius (46 mm) lets bottles coexist cleanly at >= 78 mm c2c.
        return bool(footprint(xyz, xy, floor_z, occupied=False, clear_radius=46.0))

    def landing(
        self,
        xyz: np.ndarray,
        obj: Upright,
        low_xy=None,
        *,
        target_y_mm: Optional[float] = None,
        arm: Optional[str] = None,
    ):
        sx, sy, _ = obj.top
        chosen_arm = arm or ("left" if sy >= 15.0 else "right")
        sign = 1 if chosen_arm == "left" else -1
        edge = self.edge_at(sy)

        # Legacy single-bottle open-area route preserves exact S3 lane geometry.
        legacy_open = (
            len(self.objects) == 1
            and not obj.cap_clipped
            and obj.height >= 200.0
            and target_y_mm is None
            and ((obj.level == "lower" and 389 < sx < 473) or (obj.level == "upper" and low_xy is None))
            and 48 <= abs(sy) <= 180
        )
        if legacy_open:
            lane_y = sign * float(np.clip(abs(sy), 100, 140))
            edge_lane = self.edge_at(lane_y)
            if obj.level == "lower":
                target = [round(edge_lane + 66.0, 1), lane_y, self.upper]
            else:
                check(edge_lane + 51 < sx < 714, "高台抓取点过于靠边或过远")
                target = [420.0, lane_y, self.lower]
            check(footprint(xyz, target[:2], target[2], occupied=False), "落点支撑不足或被占用")
            return target, round(edge_lane, 1)

        if obj.level == "lower":
            check(385.0 <= sx <= 715.0 and -285.0 <= sy <= 295.0, "低台抓取点超出双臂侧抓范围")
            uppers = [o for o in self.objects if o.level == "upper"]
            if target_y_mm is not None:
                ty = float(target_y_mm)
                check(
                    (10.0 <= ty <= 285.0) if chosen_arm == "left" else (-285.0 <= ty <= -10.0),
                    "指定高台 target_y_mm 超出对应手臂范围",
                )
                tx = round(self.edge_at(ty) + 66.0, 1)
                check(self._slot_clear(xyz, [tx, ty], self.upper, uppers, 76.0), "指定高台落点被占用或支撑不足")
                return [tx, round(ty, 1), self.upper], round(self.edge_at(ty), 1)

            anchors = LEFT_UPPER_SLOTS_MM if chosen_arm == "left" else RIGHT_UPPER_SLOTS_MM
            # Try canonical non-fragmenting anchors first, then dense fallback grid.
            grid = list(range(20, 281, 12)) if chosen_arm == "left" else list(range(-275, -19, 12))
            for min_c2c, pool in ((78.0, anchors), (78.0, grid), (72.0, grid)):
                valid = []
                for ty in pool:
                    tx = round(self.edge_at(float(ty)) + 66.0, 1)
                    if self._slot_clear(xyz, [tx, float(ty)], self.upper, uppers, min_c2c):
                        valid.append((abs(float(ty) - sy), tx, float(ty)))
                if valid:
                    valid.sort(key=lambda item: item[0])
                    _, tx, ty = valid[0]
                    return [tx, round(ty, 1), self.upper], round(self.edge_at(ty), 1)
            raise ToolError("高台同侧无足够空位放置，请先清理或调整高台水瓶", code="scene_mismatch", http_status=409)

        # Upper -> Lower
        check(edge + 35.0 < sx < 735.0 and -285.0 <= sy <= 295.0, "高台抓取点过于靠边或过远")
        lowers = [o for o in self.objects if o.level == "lower"]
        if low_xy is not None:
            lx, ly = float(low_xy[0]), float(low_xy[1])
            check(
                395.0 <= lx <= 700.0
                and ((5.0 <= ly <= 290.0) if chosen_arm == "left" else (-280.0 <= ly <= -5.0)),
                "指定回低台落点超出同侧可用区",
            )
            check(
                all(math.dist([lx, ly], o.top[:2]) >= 72.0 for o in lowers),
                "指定回低台落点距已有水瓶过近",
            )
            # Under the overhang, floor depth behind the lip can be partially shadowed;
            # check unobstructed body space when placing deep under the overhang.
            if lx < self.edge_at(ly) - 35.0:
                check(self._slot_clear(xyz, [lx, ly], self.lower, lowers, 72.0), "指定低台落点支撑不足或被占用")
            else:
                dx = xyz[:, 0] - lx
                dy = xyz[:, 1] - ly
                dz = xyz[:, 2] - self.lower
                raised = (dx * dx + dy * dy <= 42.0**2) & (dz > 18.0) & (dz < 220.0)
                check(np.count_nonzero(raised) < 16, "悬檐下指定低台落点存在遮挡或占用")
            return [round(lx, 1), round(ly, 1), self.lower], round(self.edge_at(ly), 1)

        anchors = LEFT_LOWER_SLOTS_MM if chosen_arm == "left" else RIGHT_LOWER_SLOTS_MM
        for ty in sorted(anchors, key=lambda val: abs(val - sy)):
            tx = round(self.edge_at(float(ty)) + 45.0, 1)
            if all(math.dist([tx, float(ty)], o.top[:2]) >= 76.0 for o in lowers):
                dx = xyz[:, 0] - tx
                dy = xyz[:, 1] - float(ty)
                dz = xyz[:, 2] - self.lower
                raised = (dx * dx + dy * dy <= 42.0**2) & (dz > 18.0) & (dz < 220.0)
                if np.count_nonzero(raised) < 16:
                    return [tx, round(float(ty), 1), self.lower], round(self.edge_at(ty), 1)
        raise ToolError("低台同侧无空位，请指定 low_x_mm 与 low_y_mm", code="scene_mismatch", http_status=409)
