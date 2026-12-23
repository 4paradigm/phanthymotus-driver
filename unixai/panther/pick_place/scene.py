"""Table plane and object footprint from one saved registered depth image.

The table fit follows the FR3 card's RANSAC (``franka/fr3/pick_place/scene.py``);
the object is the connected raised region around the selected point, and its
narrowest horizontal width sets the gripper closing direction. VOP supplies only
the object's centre, so size and orientation come from depth.
"""

from __future__ import annotations

from collections import deque
import math

import numpy as np

from .geometry import deproject, project, ray

MIN_DEPTH_MM = 150
MAX_DEPTH_MM = 2500
SAMPLE_STEP = 2
# Neighbouring depth points closer than this belong to the same object.
LINK_M = 0.012


class SceneError(ValueError):
    """The photograph does not support a safe grasp or placement."""


def point_cloud(depth, k, camera):
    """Base-frame points of every second valid pixel, with their pixel grid indices."""
    rows, columns = np.mgrid[0:depth.shape[0]:SAMPLE_STEP, 0:depth.shape[1]:SAMPLE_STEP]
    values = depth[rows, columns]
    valid = (values >= MIN_DEPTH_MM) & (values <= MAX_DEPTH_MM)
    rows, columns, values = rows[valid], columns[valid], values[valid].astype(float) / 1000
    points = deproject(k, columns, rows, values) @ camera[:3, :3].T + camera[:3, 3]
    return points, np.column_stack((columns // SAMPLE_STEP, rows // SAMPLE_STEP))


def surface_point(depth, k, camera, pixel_xy, radius=3):
    x, y = pixel_xy
    window = depth[max(0, y - radius):y + radius + 1, max(0, x - radius):x + radius + 1]
    values = window[(window >= MIN_DEPTH_MM) & (window <= MAX_DEPTH_MM)]
    if values.size < 5:
        raise SceneError(f"Pixel {list(pixel_xy)} has no valid depth; choose a point on a visible surface")
    local = deproject(k, [x], [y], [float(np.median(values)) / 1000])[0]
    return camera[:3, :3] @ local + camera[:3, 3]


def fit_table(points, target, *, max_tilt_deg=10.0, seed=42):
    """Horizontal plane under ``target`` from the surrounding ring of points."""
    horizontal = np.linalg.norm((points - target)[:, :2], axis=1)
    ring = points[(horizontal > 0.075) & (horizontal < 0.4) & (points[:, 2] < target[2] + 0.02)]
    if len(ring) < 100:
        raise SceneError("Insufficient table depth around the selected object")
    rng = np.random.default_rng(seed)
    if len(ring) > 4000:
        ring = ring[rng.choice(len(ring), 4000, replace=False)]
    cosine = math.cos(math.radians(max_tilt_deg))
    best = np.zeros(len(ring), dtype=bool)
    for _ in range(300):
        a, b, c = ring[rng.choice(len(ring), 3, replace=False)]
        normal = np.cross(b - a, c - a)
        length = np.linalg.norm(normal)
        if length < 1e-9:
            continue
        normal /= length
        if abs(normal[2]) < cosine:
            continue
        if normal[2] < 0:
            normal = -normal
        if not 0.008 < (target - a) @ normal < 0.5:
            continue
        inliers = np.abs((ring - a) @ normal) < 0.004
        if inliers.sum() > best.sum():
            best = inliers
    if best.sum() < max(100, 0.3 * len(ring)):
        raise SceneError("No level table surface was found under the selected object")
    table_points = ring[best]
    centre = table_points.mean(axis=0)
    _, _, axes = np.linalg.svd(table_points - centre, full_matrices=False)
    normal = axes[-1] if axes[-1][2] > 0 else -axes[-1]
    if normal[2] < cosine:
        raise SceneError("The supporting surface is not level enough for a vertical grasp")
    return centre, normal


def plane_basis(normal):
    first = np.cross(normal, [0.0, 1.0, 0.0])
    if np.linalg.norm(first) < 0.1:
        first = np.cross(normal, [1.0, 0.0, 0.0])
    first /= np.linalg.norm(first)
    return np.column_stack((first, np.cross(normal, first)))


def estimate_object(depth, k, camera, pixel_xy, *, max_radius_m=0.075, max_tilt_deg=10.0):
    """Footprint, height and narrowest closing direction of the selected object."""
    points, grid = point_cloud(depth, k, camera)
    target = surface_point(depth, k, camera, pixel_xy)
    table, normal = fit_table(points, target, max_tilt_deg=max_tilt_deg)
    heights = (points - table) @ normal
    target_height = float((target - table) @ normal)
    if target_height < 0.01:
        raise SceneError(f"Selected point is only {target_height * 1000:.1f} mm above the table; "
                         "objects must stand at least 10 mm above it")
    basis = plane_basis(normal)
    offsets = (points - target) @ basis
    near = np.linalg.norm(offsets, axis=1) < max_radius_m
    raised = heights > max(0.006, 0.2 * target_height)
    candidates = np.flatnonzero(near & raised)
    if candidates.size < 20:
        raise SceneError("Insufficient depth on the selected object")
    lookup = {tuple(grid[index]): index for index in candidates}
    seed = int(candidates[np.argmin(np.linalg.norm(points[candidates] - target, axis=1))])
    reached, queue = {seed}, deque([seed])
    while queue:
        current = queue.popleft()
        x, y = grid[current]
        for dx, dy in ((-1, 0), (1, 0), (0, -1), (0, 1), (-1, -1), (-1, 1), (1, -1), (1, 1)):
            neighbour = lookup.get((x + dx, y + dy))
            if (neighbour is not None and neighbour not in reached
                    and np.linalg.norm(points[current] - points[neighbour]) < LINK_M):
                reached.add(neighbour)
                queue.append(neighbour)
    selected = np.array(sorted(reached))
    if selected.size < 20:
        raise SceneError("Insufficient connected depth on the selected object")
    # A clear bottle returns depth in patches (cap, label, base) at slightly
    # different distances. Patches above or below one another belong to the
    # object too: keep joining those within the link distance seen from above.
    # Left out, the bottle's own cap or base would count as an obstacle.
    joined, separate = selected, np.setdiff1d(candidates, selected)
    while joined.size and separate.size:
        gaps = np.linalg.norm(offsets[separate][:, None] - offsets[joined][None], axis=2).min(axis=1)
        joined, separate = separate[gaps < LINK_M], separate[gaps >= LINK_M]
        selected = np.union1d(selected, joined)
    footprint = offsets[selected]
    if np.max(np.linalg.norm(footprint, axis=1)) > 0.95 * max_radius_m:
        raise SceneError("The selected object is too large or touches a neighbouring object")
    best = None
    for angle in np.radians(np.arange(0, 180, 3)):
        direction = np.array([math.cos(angle), math.sin(angle)])
        along = footprint @ direction
        across = footprint @ np.array([-direction[1], direction[0]])
        width = float(np.ptp(along))
        if best is None or width < best[0]:
            best = (width, direction, (along.min() + along.max()) / 2,
                    (across.min() + across.max()) / 2, float(np.ptp(across)))
    width, direction, along_centre, across_centre, length = best
    centre_2d = direction * along_centre + np.array([-direction[1], direction[0]]) * across_centre
    target_on_table = target - normal * target_height
    centre = target_on_table + basis @ centre_2d
    closing = basis @ direction
    height = float(np.quantile(heights[selected], 0.98))
    return {
        "centre": centre, "closing_axis": closing / np.linalg.norm(closing),
        "width_m": width, "length_m": length, "height_m": height,
        "table_point": table, "table_normal": normal, "point_count": int(selected.size),
        "object_mask": selected, "points": points, "heights": heights,
    }


def finger_obstacles(scene, centre, closing_axis, opening_m, tip_height_m, finger_m, *,
                     clearance_m=0.004, min_points=10):
    """Visible points, other than the object, that the fingers would strike.

    Around ``centre`` on the table each finger occupies a vertical slab: along
    the closing axis from the narrowest to the widest half-opening used there
    (``opening_m``) plus the finger thickness, across it the finger width, all
    grown by ``clearance_m``. Anything in it standing higher than the fingertips
    is in the way. Depth hidden behind a tall object cannot be checked. Returns
    (visible points in the two slabs, height above the table in metres of the
    obstacle, or ``None`` when clear).
    """
    thickness, width = finger_m
    normal = scene["table_normal"]
    axis = np.asarray(closing_axis, dtype=float)
    axis = axis - normal * (axis @ normal)
    axis /= np.linalg.norm(axis)
    narrowest, widest = opening_m
    offsets = scene["points"] - centre
    along = np.abs(offsets @ axis)
    across = np.abs(offsets @ np.cross(normal, axis))
    path = ((along > narrowest / 2 - clearance_m) & (along < widest / 2 + thickness + clearance_m)
            & (across < width / 2 + clearance_m))
    path[scene["object_mask"]] = False
    tall = path & (scene["heights"] > tip_height_m - clearance_m)
    if tall.sum() < min_points:
        return int(path.sum()), None
    return int(path.sum()), float(np.quantile(scene["heights"][tall], 0.9))


def swept_obstacles(scene, tip, forward, along_m, half_width_m, floor_m, *, clearance_m=0.004, min_points=10):
    """Visible points, other than the object, inside the box a level hand sweeps.

    Measured from the fingertip point ``tip`` on the table plane: along the
    horizontal ``forward`` from ``along_m[0]`` to ``along_m[1]`` (the stand-off
    plus finger and palm length behind the tip), within ``half_width_m`` of the
    centre line across it, grown by ``clearance_m``. Anything there standing
    higher than ``floor_m`` above the table (the fingers' lower edge) is in the
    way. Returns (visible points in the box, obstacle height in metres or
    ``None`` when clear).
    """
    normal = scene["table_normal"]
    forward = np.asarray(forward, dtype=float)
    forward = forward - normal * (forward @ normal)
    forward /= np.linalg.norm(forward)
    offsets = scene["points"] - np.asarray(tip, dtype=float)
    along = offsets @ forward
    across = np.abs(offsets @ np.cross(normal, forward))
    inside = ((along > along_m[0] - clearance_m) & (along < along_m[1] + clearance_m)
              & (across < half_width_m + clearance_m))
    inside[scene["object_mask"]] = False
    tall = inside & (scene["heights"] > floor_m - clearance_m)
    if tall.sum() < min_points:
        return int(inside.sum()), None
    return int(inside.sum()), float(np.quantile(scene["heights"][tall], 0.9))


def table_point(k, camera, pixel_xy, table, normal):
    """Where the ray through a pixel meets the table plane."""
    direction = camera[:3, :3] @ ray(k, *pixel_xy)
    denominator = float(direction @ normal)
    if denominator >= -1e-6:
        raise SceneError("The target pixel does not look down onto the table")
    distance = float((table - camera[:3, 3]) @ normal) / denominator
    return camera[:3, 3] + distance * direction


def image_directions(camera, normal):
    """Unit table directions matching the photo's right (+X) and down (+Y)."""
    right = camera[:3, 0] - normal * (camera[:3, 0] @ normal)
    if np.linalg.norm(right) < 0.3:
        raise SceneError("Camera roll leaves no usable image direction on the table")
    right /= np.linalg.norm(right)
    down = camera[:3, 1] - normal * (camera[:3, 1] @ normal)
    down -= right * (down @ right)
    if np.linalg.norm(down) < 0.1:
        raise SceneError("Camera looks too flat across the table for image directions")
    return right, down / np.linalg.norm(down)


def check_place_area(scene, k, camera, image_size, centre, radius_m, *, clearance_m=0.015):
    """Reject a placement whose footprint is outside the photo or not clear table."""
    width, height = image_size
    projected = project(k, camera, centre)
    if projected is None or not (0 <= projected[0] < width and 0 <= projected[1] < height):
        raise SceneError("The placement point is outside the photograph; it cannot be checked")
    points, heights = scene["points"], scene["heights"]
    mask = np.ones(len(points), dtype=bool)
    mask[scene["object_mask"]] = False  # The object being moved may overlap its own target.
    offsets = (points - centre) @ plane_basis(scene["table_normal"])
    inside = mask & (np.linalg.norm(offsets, axis=1) < radius_m)
    if inside.sum() < 30:
        raise SceneError("Too little visible depth at the placement point to confirm it is clear")
    blocked = heights[inside] > clearance_m
    if blocked.mean() > 0.03:
        raise SceneError("The placement area is occupied; choose an empty spot on the table")
