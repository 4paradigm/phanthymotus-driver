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
# A clear bottle can return only its label and cap. Seen from above the cap starts
# about 16 mm behind the front of the label, so a patch wholly above or below the
# selected one belongs to the same object up to this distance.
STACKED_LINK_M = 0.020
MIN_PATCH_POINTS = 20
# The camera loses the grazing edge of a round object: a bottle the fingers touched
# before 54 mm measured 48 to 54 mm wide (2026-12-23).
EDGE_LOSS_M = 0.004
# A point this far below the table (its fit takes points within 4 mm) was read
# through a clear object.
SEEN_THROUGH_M = 0.005
# How far from the line of sight the visible part of a clear object may be.
SIGHT_LINE_M = 0.030


class SceneError(ValueError):
    """The photograph does not support a safe grasp or placement."""


class NoSurface(SceneError):
    """The selected point shows no usable surface, as on the clear part of a bottle."""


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
        raise NoSurface(f"Pixel {list(pixel_xy)} has no valid depth; choose a point on a visible surface")
    local = deproject(k, [x], [y], [float(np.median(values)) / 1000])[0]
    return camera[:3, :3] @ local + camera[:3, 3]


def fit_table(points, target, *, max_tilt_deg=10.0, seed=42):
    """Horizontal plane under ``target`` from the surrounding ring of points."""
    horizontal = np.linalg.norm((points - target)[:, :2], axis=1)
    ring = points[(horizontal > 0.075) & (horizontal < 0.4) & (points[:, 2] < target[2] + 0.02)]
    if len(ring) < 100:
        raise NoSurface("Insufficient table depth around the selected object")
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
        raise NoSurface("No level table surface was found under the selected object")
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


def patches(points, grid, candidates):
    """``candidates`` split into groups of neighbouring pixels closer than ``LINK_M``."""
    lookup = {tuple(grid[index]): index for index in candidates}
    found = []
    while lookup:
        _, first = lookup.popitem()
        patch, queue = [first], deque([first])
        while queue:
            current = queue.popleft()
            x, y = grid[current]
            for dx, dy in ((-1, 0), (1, 0), (0, -1), (0, 1), (-1, -1), (-1, 1), (1, -1), (1, 1)):
                neighbour = lookup.get((x + dx, y + dy))
                if neighbour is not None and np.linalg.norm(points[current] - points[neighbour]) < LINK_M:
                    del lookup[(x + dx, y + dy)]
                    patch.append(neighbour)
                    queue.append(neighbour)
        found.append(np.array(sorted(patch)))
    return found


def seen_through(depth, k, camera, pixel_xy, points, grid, max_tilt_deg):
    """Pixel on the visible part of a clear object whose selected point has no depth of its own.

    The camera reads nothing, or the floor, through the clear part of a bottle.
    Returns a pixel of the largest patch above the table that comes within
    ``SIGHT_LINE_M`` of the line of sight: smaller ones can be the far side bent
    through the bottle. ``None`` when there is none, and when the selected point
    reads as the table itself, which may be exactly what was selected.
    """
    around = np.linalg.norm(grid * SAMPLE_STEP - np.asarray(pixel_xy), axis=1) < 40
    if around.sum() < 100:
        return None
    # The table fills most of the surroundings; look for it below a point just above them.
    above = np.median(points[around], axis=0) + (0, 0, 0.05)
    try:
        table, normal = fit_table(points, above, max_tilt_deg=max_tilt_deg)
    except SceneError:
        return None
    heights = (points - table) @ normal
    try:
        height = float((surface_point(depth, k, camera, pixel_xy) - table) @ normal)
    except SceneError:
        height = None
    if height is not None and -SEEN_THROUGH_M < height < 0.01:
        return None
    direction = camera[:3, :3] @ deproject(k, [pixel_xy[0]], [pixel_xy[1]], [1.0])[0]
    direction /= np.linalg.norm(direction)
    rays = points - camera[:3, 3]
    distance = np.linalg.norm(rays - np.outer(rays @ direction, direction), axis=1)
    raised = np.flatnonzero(around & (heights > 0.01))
    within = [patch for patch in patches(points, grid, raised)
              if patch.size >= MIN_PATCH_POINTS and distance[patch].min() < SIGHT_LINE_M]
    if not within:
        return None
    # Its middle, away from the edges where depth mixes with the background.
    pixels = grid[max(within, key=len)]
    middle = pixels[np.argmin(np.linalg.norm(pixels - pixels.mean(axis=0), axis=1))]
    return tuple(int(value) * SAMPLE_STEP for value in middle)


def fit_round(points, heights, height, view):
    """Centre and radius of an upright round object from its near side, or ``None``.

    ``points`` are the object's points seen from above, ``view`` the horizontal
    unit vector away from the camera. Only the near side of a round object is
    seen, so the middle of the visible points lies too near; depth read through a
    clear part lies too far. A band near the foot, where a bottle has its label,
    gives the middle between both edges and the front, and the centre one radius
    behind it. (Fitting the radius as well put it 5 to 13 mm too far, because the
    camera flattens the arc.) ``None`` when the outline looks like a box.
    """
    band = (heights > min(0.015, 0.3 * height)) & (heights < min(0.065, 0.7 * height))
    if band.sum() < MIN_PATCH_POINTS:
        return None
    side = np.array([-view[1], view[0]])
    along, across = points[band] @ view, points[band] @ side
    near = along < np.percentile(along, 3) + 0.030
    along, across = along[near], across[near]
    left, right = np.percentile(across, [1, 99])
    half, middle = (right - left) / 2, (left + right) / 2
    if not 0.010 < half < 0.045:
        return None
    strips = [np.abs((across - middle) / half - place) < 0.1 for place in OUTLINE_PLACES]
    if any(strip.sum() < 3 for strip in strips):
        return None
    outline = np.array([np.median(along[strip]) for strip in strips]) / half
    arc = 1 - np.sqrt(1 - OUTLINE_PLACES ** 2)
    if misfit(outline - arc) > ROUND_MISFIT_RATIO * misfit(outline - BOX_OUTLINES).min():
        return None
    front = float(np.mean(outline - arc)) * half
    return (front + half) * view + middle * side, half


def misfit(difference):
    """How much two outlines differ in shape, whatever their distance (rms)."""
    return np.std(difference, axis=-1)


def box_outlines(places):
    """Near outlines of a box turned 0 to 87 degrees with its corner anywhere, in half widths."""
    slopes = np.tan(np.radians(np.arange(0, 90, 3)))[:, None, None]
    corners = np.linspace(-1, 1, 21)[None, :, None]
    faces = np.where(places < corners, (corners - places) * slopes,
                     (places - corners) / np.maximum(slopes, 1e-3))
    return np.minimum(faces, 1.5)


# Where across a round or square object its near outline is compared, in half widths.
OUTLINE_PLACES = np.linspace(-0.8, 0.8, 9)
BOX_OUTLINES = box_outlines(OUTLINE_PLACES)
# An arc may fit this many times worse than the best box and still count as round:
# 0.5 to 1.8 on 11 recordings of a bottle (its label is not smooth), 3.1 and more on
# 720 rendered boxes (2026-12-23).
ROUND_MISFIT_RATIO = 2.4
# A glint on a clear bottle on 2026-12-23: 15 mm across, 115 mm above the table and
# 8 to 16 mm in front of the bottle.
GLINT_SIZE_M, GLINT_FLOAT_M, GLINT_GAP_M = 0.035, 0.050, 0.030
# A line of sight that ends this far below the table passed where there is no table:
# beyond an edge, or in a hole. Table points themselves stay within a centimetre.
NO_TABLE_M = 0.030


def behind_round(offsets, heights, eye, eye_height, centre, radius, top):
    """Points on, or seen through, an upright cylinder standing on the table."""
    rays = offsets - eye
    share = np.clip(((centre - eye) * rays).sum(axis=1) / np.maximum((rays ** 2).sum(axis=1), 1e-12), 0.0, 1.0)
    passing = np.linalg.norm(eye + share[:, None] * rays - centre, axis=1)
    return (passing < radius + 0.003) & (eye_height + share * (heights - eye_height) < top + 0.005)


def reflections(points, grid, offsets, heights, taken, eye, centre, radius, widest):
    """Points of glints that seem to float just in front of a shiny round object.

    A glint is a small patch on its own, clear of the table, close to the object
    and on lines of sight that end on it. A finger or a tool there is part of
    something larger, and what stands on the table reaches down to it. ``widest``
    is the largest radius seen: a paper cup is wider at the rim than at the foot,
    where ``radius`` is measured.
    """
    others = np.setdiff1d(np.flatnonzero(heights > 0.01), taken)
    found = [np.empty(0, dtype=int)]
    for patch in patches(points, grid, others):
        rays = offsets[patch] - eye
        reach = ((centre - eye) * rays).sum(axis=1) / np.maximum((rays ** 2).sum(axis=1), 1e-12)
        missing = np.linalg.norm(eye + reach[:, None] * rays - centre, axis=1)
        away = np.linalg.norm(offsets[patch] - centre, axis=1) - radius
        if (np.ptp(points[patch], axis=0).max() < GLINT_SIZE_M and heights[patch].min() > GLINT_FLOAT_M
                and away.max() < GLINT_GAP_M and (missing < widest).all() and (reach > 1).all()):
            found.append(patch)
    return np.concatenate(found)


def estimate_object(depth, k, camera, pixel_xy, *, max_radius_m=0.075, max_tilt_deg=10.0):
    """Footprint, height and narrowest closing direction of the selected object."""
    points, grid = point_cloud(depth, k, camera)
    options = {"max_radius_m": max_radius_m, "max_tilt_deg": max_tilt_deg}
    try:
        return _estimate_at(depth, k, camera, pixel_xy, points, grid, **options)
    except NoSurface:
        visible = seen_through(depth, k, camera, pixel_xy, points, grid, max_tilt_deg)
        if visible is None:
            raise
    return _estimate_at(depth, k, camera, visible, points, grid, **options)


def _estimate_at(depth, k, camera, pixel_xy, points, grid, *, max_radius_m, max_tilt_deg):
    target = surface_point(depth, k, camera, pixel_xy)
    table, normal = fit_table(points, target, max_tilt_deg=max_tilt_deg)
    heights = (points - table) @ normal
    target_height = float((target - table) @ normal)
    if target_height < 0.01:
        raise NoSurface(f"Selected point is only {target_height * 1000:.1f} mm above the table; objects must "
                        "stand at least 10 mm above it (on a clear object, choose its label or cap)")
    basis = plane_basis(normal)
    offsets = (points - target) @ basis
    near = np.linalg.norm(offsets, axis=1) < max_radius_m
    raised = heights > max(0.006, 0.2 * target_height)
    candidates = np.flatnonzero(near & raised)
    if candidates.size < MIN_PATCH_POINTS:
        raise NoSurface("Insufficient depth on the selected object")
    seed = int(candidates[np.argmin(np.linalg.norm(points[candidates] - target, axis=1))])
    groups = patches(points, grid, candidates)
    selected = next(patch for patch in groups if seed in patch)
    if selected.size < MIN_PATCH_POINTS:
        raise NoSurface("Insufficient connected depth on the selected object")
    # A clear bottle returns depth in patches (cap, label, base) at slightly
    # different distances. Patches above or below one another belong to the
    # object too: keep joining those within the link distance seen from above.
    # Left out, the bottle's own cap or base would count as an obstacle.
    separate = [patch for patch in groups if seed not in patch]
    joining = True
    while joining and separate:
        joining, apart = False, []
        for patch in separate:
            low, high = heights[selected].min(), heights[selected].max()
            stacked = heights[patch].min() > high or heights[patch].max() < low
            gap = np.linalg.norm(offsets[patch][:, None] - offsets[selected][None], axis=2).min(axis=1)
            belongs = patch if stacked and gap.min() < STACKED_LINK_M else patch[gap < LINK_M]
            if belongs.size:
                selected, joining = np.union1d(selected, belongs), True
            rest = np.setdiff1d(patch, belongs)
            if rest.size:
                apart.append(rest)
        separate = apart
    height = float(np.quantile(heights[selected], 0.98))
    eye = (camera[:3, 3] - target) @ basis
    view = -eye / np.linalg.norm(eye)
    round_shape = fit_round(offsets[selected], heights[selected], height, view)
    target_on_table = target - normal * target_height
    if round_shape is not None:
        centre_2d, radius = round_shape
        radius += EDGE_LOSS_M
        inside = selected[np.linalg.norm(offsets[selected] - centre_2d, axis=1) < radius + LINK_M]
        height = float(np.quantile(heights[inside], 0.98))
        # What shows through the object is no obstacle; anything beside it still is.
        through = behind_round(offsets, heights, eye, float((camera[:3, 3] - table) @ normal),
                               centre_2d, radius, height)
        own = np.union1d(inside, np.flatnonzero(through & (heights > 0.006)))
        seen = np.linalg.norm(offsets[inside] - centre_2d, axis=1)
        widest = max(radius, float(np.quantile(seen, 0.98)) + EDGE_LOSS_M)
        angles = np.radians(np.arange(0, 360, 5))
        outline = centre_2d + radius * np.column_stack((np.cos(angles), np.sin(angles)))
        return {
            "centre": target_on_table + basis @ centre_2d, "closing_axis": basis[:, 0],
            "width_m": 2 * radius, "length_m": 2 * radius, "height_m": height, "round": True,
            "table_point": table, "table_normal": normal, "point_count": int(inside.size),
            "object_mask": np.union1d(own, reflections(points, grid, offsets, heights, own, eye, centre_2d, radius, widest)),
            "outline": target_on_table + outline @ basis.T, "points": points, "heights": heights,
        }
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
    centre = target_on_table + basis @ centre_2d
    closing = basis @ direction
    return {
        "centre": centre, "closing_axis": closing / np.linalg.norm(closing),
        "width_m": width, "length_m": length, "height_m": height, "round": False,
        "table_point": table, "table_normal": normal, "point_count": int(selected.size),
        "object_mask": selected, "outline": target_on_table + footprint @ basis.T,
        "points": points, "heights": heights,
    }


def table_scene(depth, k, camera, pixel_xy):
    """The table around ``pixel_xy`` and everything on it, with no object selected.

    The pixel may show the table itself or the top of something standing on it.
    """
    target = surface_point(depth, k, camera, pixel_xy)
    points, _ = point_cloud(depth, k, camera)
    # fit_table looks for a plane below its target; raise it so the table it lies on qualifies.
    table, normal = fit_table(points, target + np.array([0.0, 0.0, 0.05]))
    return {"centre": target, "outline": None, "round": False, "table_point": table, "table_normal": normal,
            "object_mask": np.zeros(0, dtype=np.int64), "points": points, "heights": (points - table) @ normal}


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


def swept_obstacles(scene, tip, forward, along_m, half_width_m, floor_m, *, rise=0.0, clearance_m=0.004,
                    min_points=10):
    """Visible points, other than the object, inside the box a side grasp's hand sweeps.

    Measured from the fingertip point ``tip`` on the table plane: along the
    horizontal ``forward`` from ``along_m[0]`` to ``along_m[1]`` (the stand-off
    plus finger and palm length behind the tip), within ``half_width_m`` of the
    centre line across it, grown by ``clearance_m``. Anything there standing
    higher than ``floor_m`` above the table (the fingers' lower edge, climbing
    ``rise`` per metre behind the tip when the hand points down) is in the way. Returns (visible points in the box, obstacle height in metres or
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
    tall = inside & (scene["heights"] > floor_m + rise * np.maximum(0.0, -along) - clearance_m)
    if tall.sum() < min_points:
        return int(inside.sum()), None
    return int(inside.sum()), float(np.quantile(scene["heights"][tall], 0.9))


def in_cylinders(points, cylinders, margin_m=0.0):
    """Which points lie inside any of the flat-ended cylinders ``(start, end, radius)``, grown by ``margin_m``."""
    inside = np.zeros(len(points), dtype=bool)
    for start, end, radius in cylinders:
        axis = end - start
        length = float(np.linalg.norm(axis))
        offsets = points - start
        along = offsets @ (axis / length)
        near = (along > -margin_m) & (along < length + margin_m)
        near[near] = (np.sum(offsets[near] ** 2, axis=1) - along[near] ** 2) < (radius + margin_m) ** 2
        inside |= near
    return inside


# Depth at the edge of a clear bottle in the hand lay 34 to 50 mm behind it, on lines
# of sight up to 8 mm outside its outline (2026-12-24).
GHOST_OUTLINE_M, GHOST_DEPTH_M = 0.010, 0.080


def ghosts_behind(points, eye, cylinder):
    """Which points lie close behind an object in the hand, as seen from ``eye`` through or just past it.

    The camera reads a clear object partly from behind. What stands farther back is kept.
    """
    start, end, radius = cylinder
    close = np.flatnonzero(in_cylinders(points, [cylinder], GHOST_DEPTH_M))
    rays = points[close] - eye
    square = np.maximum(np.sum(rays ** 2, axis=1), 1e-12)
    nearest = np.full(len(close), np.inf)
    for share in np.linspace(0, 1, 25):
        middle = start + (end - start) * share - eye
        reach = np.clip(rays @ middle / square, 0.0, 1.0)
        nearest = np.minimum(nearest, np.linalg.norm(reach[:, None] * rays - middle, axis=1))
    behind = np.zeros(len(points), dtype=bool)
    behind[close[nearest < radius + GHOST_OUTLINE_M]] = True
    return behind


def surroundings(scene, own_arm, *, cell_m=0.008, reach_m=1.2, own_margin_m=0.03, min_points=3):
    """The table and everything on it, thinned to one point per small cube, for ``in_cylinders``.

    Leaves out the selected object with its whole footprint (its foot is not
    always part of the selection), the arm as it stood in the photograph
    (``own_arm`` cylinders) and stray depth points alone in their cube.
    """
    basis = plane_basis(scene["table_normal"])
    offsets = scene["points"] - scene["centre"]
    keep = (scene["heights"] > -cell_m) & (np.sum(offsets ** 2, axis=1) < reach_m ** 2)
    if scene["outline"] is not None:
        footprint = np.floor((scene["outline"] - scene["centre"]) @ basis / cell_m).astype(np.int64)
        cells = np.floor(offsets @ basis / cell_m).astype(np.int64)
        side = int(np.abs(footprint).max()) + 2
        taken = np.zeros((2 * side + 1, 2 * side + 1), dtype=bool)
        for i in (-1, 0, 1):
            for j in (-1, 0, 1):
                taken[footprint[:, 0] + i + side, footprint[:, 1] + j + side] = True
        near = np.all(np.abs(cells) <= side, axis=1)
        keep[near] &= ~taken[cells[near, 0] + side, cells[near, 1] + side]
    keep[scene["object_mask"]] = False
    points, heights = scene["points"][keep], scene["heights"][keep]
    _, first, count = np.unique(np.floor(points / cell_m).astype(np.int64), axis=0, return_index=True,
                                return_counts=True)
    first = first[count >= min_points]
    points, heights = points[first], heights[first]
    away = ~in_cylinders(points, own_arm, own_margin_m)
    return points[away], heights[away]


def table_point(k, camera, pixel_xy, table, normal):
    """Where the ray through a pixel meets the table plane."""
    direction = camera[:3, :3] @ ray(k, *pixel_xy)
    denominator = float(direction @ normal)
    if denominator >= -1e-6:
        raise SceneError("The target pixel does not look down onto the table")
    distance = float((table - camera[:3, 3]) @ normal) / denominator
    return camera[:3, 3] + distance * direction


def raised_surface(scene, depth, k, camera, pixel_xy, *, table_m=0.015):
    """Height above the table of what the pixel shows, or 0 for the table or the object being moved."""
    try:
        seen = surface_point(depth, k, camera, pixel_xy)
    except NoSurface:
        return 0.0
    if scene["outline"] is not None:
        basis = plane_basis(scene["table_normal"])
        own_radius = float(np.max(np.linalg.norm((scene["outline"] - scene["centre"]) @ basis, axis=1)))
        if np.linalg.norm((seen - scene["centre"]) @ basis) < own_radius + 0.010:
            return 0.0
    height = float((seen - scene["table_point"]) @ scene["table_normal"])
    return height if height > table_m else 0.0


def check_raised_area(scene, depth, k, camera, centre, radius_m, *, flat_m=0.010, margin_m=0.015):
    """Reject a placement on top of something unless its whole footprint is seen to rest on a level top.

    ``centre`` is on that top and ``radius_m`` the footprint's own radius: every
    5 mm of it must show depth within ``flat_m`` of the top's height, and nothing
    may stand on the top within ``margin_m`` around it.
    """
    normal, table, basis = scene["table_normal"], scene["table_point"], plane_basis(scene["table_normal"])
    top = float((centre - table) @ normal)
    steps = np.arange(-radius_m, radius_m + 1e-9, 0.005)
    offsets = np.array([(a, b) for a in steps for b in steps if math.hypot(a, b) <= radius_m])
    local = (centre + offsets @ basis.T - camera[:3, 3]) @ camera[:3, :3]
    uv = local @ k.T
    columns, rows = np.round(uv[:, :2] / uv[:, 2:]).astype(int).T
    if np.any((local[:, 2] <= 0) | (columns < 0) | (rows < 0) | (columns >= depth.shape[1]) | (rows >= depth.shape[0])):
        raise SceneError("The placement point is outside the photograph; it cannot be checked")
    values = depth[rows, columns].astype(float) / 1000
    seen = deproject(k, columns, rows, values) @ camera[:3, :3].T + camera[:3, 3]
    level = (values >= MIN_DEPTH_MM / 1000) & (np.abs((seen - table) @ normal - top) < flat_m)
    if level.mean() < 0.95:
        raise SceneError("The placement area is occupied by something without a level top large enough for the "
                         f"object (only {level.mean() * 100:.0f} % of its base would be supported)")
    near = np.linalg.norm((scene["points"] - centre) @ basis, axis=1) < radius_m + margin_m
    near[scene["object_mask"]] = False
    if near.sum() and (scene["heights"][near] > top + margin_m).mean() > 0.03:
        raise SceneError("The placement area is occupied; something stands on that surface")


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


def missing_table(scene, depth, k, camera, centre, radius_m):
    """Shares of the footprint around ``centre`` where the photo shows no table, and shows nothing.

    Taken per pixel whose line of sight meets the table plane inside the footprint.
    Pixels on a round object being moved are left out: a clear bottle shows the
    floor or nothing where the table behind it is.
    """
    rows, columns = (axis.ravel() for axis in np.mgrid[0:depth.shape[0]:SAMPLE_STEP, 0:depth.shape[1]:SAMPLE_STEP])
    normal, eye = scene["table_normal"], camera[:3, 3]
    directions = deproject(k, columns, rows, np.ones(len(rows))) @ camera[:3, :3].T
    slope = directions @ normal
    eye_height = float((eye - scene["table_point"]) @ normal)
    down = slope < -1e-6
    reach = np.full(len(rows), np.inf)
    reach[down] = -eye_height / slope[down]
    basis = plane_basis(normal)
    footprint = down.copy()
    meets = (eye + reach[down, None] * directions[down] - centre) @ basis
    footprint[down] = np.linalg.norm(meets, axis=1) < radius_m
    if scene["round"]:
        plane = eye + np.where(down, reach, 0.0)[:, None] * directions - scene["centre"]
        footprint &= ~behind_round(plane @ basis, np.zeros(len(rows)), (eye - scene["centre"]) @ basis, eye_height,
                                   np.zeros(2), scene["width_m"] / 2, scene["height_m"])
    if not footprint.any():
        return 0.0, 0.0
    values = depth[rows[footprint], columns[footprint]].astype(float) / 1000
    read = values >= MIN_DEPTH_MM / 1000
    below = read & (eye_height + values * slope[footprint] < -NO_TABLE_M)
    return float(below.mean()), float(1 - read.mean())


def check_place_area(scene, depth, k, camera, centre, radius_m, *, clearance_m=0.015):
    """Reject a placement whose footprint is outside the photo, off the table or not clear."""
    height, width = depth.shape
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
    no_table, unread = missing_table(scene, depth, k, camera, centre, radius_m)
    if no_table > 0.03:
        raise SceneError("The placement is too close to the edge of the table; choose a spot further in")
    if unread > 0.25:
        raise SceneError("Too little visible depth at the placement point to confirm it is clear")
