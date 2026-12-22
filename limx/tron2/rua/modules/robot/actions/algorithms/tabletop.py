"""Geometry in base_Link mm for the two-level workbench.

No semantics are inferred from a raw depth value. An upright candidate needs
a compact horizontal top, a wider return below it and a visible support ring.
"""

from __future__ import annotations

from dataclasses import dataclass

import numpy as np

from ..base import ToolError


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


def footprint(points, xy, z, *, occupied):
    dx, dy, dz = (points - [*xy, z]).T
    r2 = dx * dx + dy * dy
    ring = (r2 <= 62**2) & (abs(dz) < 7)
    if occupied:
        ring &= r2 >= 37**2
    angles = np.arctan2(dy[ring], dx[ring])
    counts = np.histogram(angles, bins=8, range=(-np.pi, np.pi))[0]
    if occupied:
        # A tall cylinder hides the far part of the ring.
        return np.count_nonzero(counts >= 8) >= 4
    raised = (r2 <= 64**2) & (dz > 12) & (dz < 360)
    return (
        np.count_nonzero(raised) < 8
        and np.min(counts) >= 12
        and np.count_nonzero(ring & (r2 < 27**2)) >= 150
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


@dataclass
class Upright:
    level: str
    top: np.ndarray
    floor: float

    @property
    def height(self):
        return round(float(self.top[2] - self.floor), 1)

    def describe(self, scene):
        uv = scene.pixel(self.top)
        return dict(
            level=self.level,
            top_mm=self.top.tolist(),
            height_mm=self.height,
            top_uv=(uv / [639, 479]).round(3).tolist(),
        )


def candidates(points, level, floor):
    x, y, z = points.T
    x0, x1 = (330, 535) if level == "lower" else (610, 785)
    section = points[(x > x0) & (x < x1) & (abs(y) < 245)]
    possible = section[(section[:, 2] > floor + 196) & (section[:, 2] < floor + 253)]
    if len(possible) < 60:
        return []
    # Seed from dense local maxima in a height slice, independent of colour.
    grid, count = np.unique(np.floor(possible / 12), axis=0, return_counts=True)
    seeds = grid[count >= 10] * 12 + 6
    found = []
    for seed in seeds[np.argsort(-seeds[:, 2])][:100]:
        if any(np.linalg.norm(item.top[:2] - seed[:2]) < 40 for item in found):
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
        # A translucent far shoulder may leave only the near arc. Check
        # actual radial extent below the cap, including its lower shoulder.
        # Only allow this alternative at the known water bottle height.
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
            found.append(Upright(level, center, floor))
    return found


@dataclass
class Bench:
    lower: float
    upper: float
    objects: list[Upright]

    @classmethod
    def measure(cls, scene):
        xyz = scene.xyz
        x, y, z = xyz.T
        lower = support(xyz[(x > 320) & (x < 540) & (abs(y) < 260)], -427)
        upper = support(xyz[(x > 634) & (x < 750) & (abs(y) < 265)], -145)
        check(266 < upper - lower < 297, "两层高度差异常")
        return cls(lower, upper, candidates(xyz, "lower", lower) + candidates(xyz, "upper", upper))

    def select(self, scene, destination, pixel=None):
        level = "lower" if destination == "upper" else "upper"
        items = [o for o in self.objects if o.level == level]
        if pixel is not None:
            items = [o for o in items if np.linalg.norm(scene.pixel(o.top) - pixel) < 48]
        check(len(items) == 1, "需唯一匹配的直立瓶状目标，请核对瓶盖与源台面")
        return items[0]

    def landing(self, xyz, obj, low_xy=None):
        # Keep the bottle on its own side. Locate the ledge in this lane.
        sx, sy, _ = obj.top
        side = 1 if sy >= 0 else -1
        check(48 <= abs(sy) <= 180, "目标在已验证侧抓范围之外")
        lane_y = side * float(np.clip(abs(sy), 100, 140))
        if low_xy is not None:
            lx, ly = low_xy
            check(
                obj.level == "upper"
                and 398 <= lx <= 452
                and 70 <= side * ly <= 157
                and abs(sy - ly) <= 75,
                "指定落点超出同侧低台可用区",
            )
        x, y, z = xyz.T
        strip = xyz[(abs(y - lane_y) < 60) & (abs(z - self.upper) < 9) & (x > 550) & (x < 790)]
        check(len(strip) > 800, "高台边沿缺测")
        edge = float(np.percentile(strip[:, 0], 2))
        check(580 < edge < 632, "高台边沿与工位不符")
        if obj.level == "lower":
            check(389 < sx < 473, "低台抓取点超出侧抓范围")
            target = [round(edge + 66, 1), lane_y, self.upper]
        else:
            check(edge + 51 < sx < 714, "高台抓取点过于靠边或过远")
            target = [420.0, lane_y, self.lower] if low_xy is None else [float(lx), float(ly), self.lower]
        check(footprint(xyz, target[:2], target[2], occupied=False), "落点支撑不足或被占用")
        return target, round(edge, 1)
