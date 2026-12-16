"""Last-30cm coarse docking alignment from the rear-facing point cloud.

The robot reverses into the pile (charger at the tail).  We look at points in a
rear sector of the base frame and fit the two sides of the dock corridor to
estimate lateral offset and heading error, so the controller can correct while
reversing.  Final V-block/radar alignment is still done by the chassis.
"""

from __future__ import annotations

import math


def rear_sector(points, *, min_distance=0.05, max_distance=1.2,
                half_angle_deg=60.0, min_z=-0.3, max_z=0.6):
    """Select base-frame points behind the robot (negative X, charger side)."""
    half = math.radians(half_angle_deg)
    selected = []
    for x, y, z in points:
        d = math.hypot(x, y)
        if not (min_distance <= d <= max_distance):
            continue
        if not (min_z <= z <= max_z):
            continue
        # Rear sector: angle measured from the -X axis.
        if math.atan2(abs(y), -x) > half:
            continue
        selected.append((x, y, z))
    return selected


def fit_line(points):
    """Total-least-squares line through XY points -> (nx, ny, centroid)."""
    n = len(points)
    if n < 2:
        return None
    cx = sum(p[0] for p in points) / n
    cy = sum(p[1] for p in points) / n
    sxx = sum((p[0] - cx) ** 2 for p in points)
    syy = sum((p[1] - cy) ** 2 for p in points)
    sxy = sum((p[0] - cx) * (p[1] - cy) for p in points)
    trace = sxx + syy
    if trace <= 1e-9:
        return None
    # Eigenvector for the smallest eigenvalue: rotated (nx, ny).
    theta = 0.5 * math.atan2(2 * sxy, sxx - syy)
    tx, ty = math.cos(theta), math.sin(theta)
    nx, ny = -ty, tx
    # RMS perpendicular residual.
    resid = math.sqrt(sum(((p[0] - cx) * nx + (p[1] - cy) * ny) ** 2
                          for p in points) / n)
    return {"nx": nx, "ny": ny, "cx": cx, "cy": cy, "residual": resid, "count": n}


def _side_split(points):
    """Split rear-sector points into left/right by sign of Y."""
    left = [p for p in points if p[1] >= 0]
    right = [p for p in points if p[1] < 0]
    return left, right


def estimate_alignment(points, *, min_side_points=6, max_residual=0.12,
                       max_lateral=0.6, **sector_kwargs):
    """Estimate lateral offset and heading error to the dock corridor.

    Returns None when there is not enough clean structure.  ``lateral`` is the
    robot centre offset from the corridor centre line (+ = robot is to the
    right); ``heading_error`` is the corridor direction relative to robot -X
    (positive means the corridor runs toward +Y).
    """
    pts = rear_sector(points, **sector_kwargs)
    left, right = _side_split(pts)
    if len(left) < min_side_points or len(right) < min_side_points:
        return None
    lf, rf = fit_line(left), fit_line(right)
    if lf is None or rf is None:
        return None
    if lf["residual"] > max_residual or rf["residual"] > max_residual:
        return None
    # Corridor direction: average the two fitted line directions.
    lx, ly = -lf["ny"], lf["nx"]
    rx, ry = -rf["ny"], rf["nx"]
    if lx * rx + ly * ry < 0:
        rx, ry = -rx, -ry
    dx, dy = lx + rx, ly + ry
    norm = math.hypot(dx, dy)
    if norm < 1e-6:
        return None
    dx, dy = dx / norm, dy / norm

    # Centre line is midway between the two side intercepts at X of centroids.
    mx = (lf["cx"] + rf["cx"]) / 2
    my = (lf["cy"] + rf["cy"]) / 2
    lateral = my - mx * (dy / dx) if abs(dx) > 1e-6 else my
    if not math.isfinite(lateral) or abs(lateral) > max_lateral:
        return None

    heading_error = math.atan2(dy, -dx) if dx < 0 else math.atan2(dy, dx)
    return {
        "lateral": round(lateral, 4),
        "heading_error": round(heading_error, 4),
        "left": lf,
        "right": rf,
        "points": len(pts),
    }


def reverse_correction(alignment, *, lateral_gain=1.5, heading_gain=2.0,
                       max_angular=0.5):
    """Map alignment to a safe angular velocity while reversing.

    Returns angular.z (rad/s, + = CCW).  linear velocity stays negative
    (reverse) and is chosen by the caller.
    """
    if alignment is None:
        return 0.0
    command = (-lateral_gain * alignment["lateral"]
               + heading_gain * alignment["heading_error"])
    return max(-max_angular, min(max_angular, command))
