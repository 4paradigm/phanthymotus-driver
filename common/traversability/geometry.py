"""Pure terrain geometry for the fixed depth stream."""

from dataclasses import dataclass
import math
import zlib

import numpy as np

from .schemas import (
    CONFIG_DEFAULTS, DEPTH_BYTES, DEPTH_HEIGHT, DEPTH_WIDTH,
    CameraIntrinsics, DetectionResult, Frame, Reason, TraversabilityConfig,
)


OPTICAL_TO_CAMERA_LINK = ((0.0, 0.0, 1.0), (-1.0, 0.0, 0.0), (0.0, -1.0, 0.0))
INLIER_M = 0.04
NEIGHBOR_RESIDUAL_M = 0.03


class GeometryError(ValueError):
    def __init__(self, reason: Reason):
        super().__init__(reason)
        self.reason = reason


def decode_depth(payload: bytes) -> np.ndarray:
    """Return axial metres, preserving zero as a separate no-return observation."""
    decoder = zlib.decompressobj()
    try:
        raw = decoder.decompress(payload, DEPTH_BYTES + 1)
    except (zlib.error, TypeError) as exc:
        raise GeometryError("bad_depth_format") from exc
    if len(raw) != DEPTH_BYTES or not decoder.eof or decoder.unused_data:
        raise GeometryError("bad_depth_format")
    depth = np.frombuffer(raw, dtype="<u2").reshape(DEPTH_HEIGHT, DEPTH_WIDTH)
    return depth.astype(np.float32) / 1000


@dataclass(frozen=True)
class Plane:
    normal: np.ndarray
    offset: float
    inlier_ratio: float
    rms_m: float


def _plane_from_covariance(center, covariance, up):
    eigenvalues, axes = np.linalg.eigh(covariance)
    if eigenvalues[1] < 1e-6:
        return None
    normal = axes[:, 0]
    if normal @ up < 0:
        normal = -normal
    return normal, -float(normal @ center)


def _least_squares(points, up):
    center = points.mean(axis=0, dtype=np.float64)
    centered = points - center
    return _plane_from_covariance(center, centered.T @ centered / len(points), up)


def _fit_ground(points, up, config):
    samples = np.random.default_rng(0).integers(0, len(points), (64, 3))
    anchors = points[samples]
    normals = np.cross(anchors[:, 1] - anchors[:, 0], anchors[:, 2] - anchors[:, 0])
    lengths = np.linalg.norm(normals, axis=1)
    usable = lengths > 1e-6
    normals = normals[usable] / lengths[usable, None]
    alignment = normals @ up
    angle_limit = math.cos(math.radians(config["gravity_angle_max_deg"]))
    allowed = abs(alignment) >= angle_limit
    normals = normals[allowed] * np.sign(alignment[allowed, None])
    offsets = -np.sum(normals * anchors[usable][allowed, 0], axis=1)

    # If one candidate covers the sample bounding box, all points are inliers.
    x, y, z = np.ascontiguousarray(points.T)
    center = np.array([axis.mean(dtype=np.float64) for axis in (x, y, z)])
    centered = np.ascontiguousarray((x - center[0], y - center[1], z - center[2]))
    covariance = centered @ centered.T / len(points)
    radii = np.max(abs(centered), axis=1)
    center_error = normals @ center + offsets
    full_support = abs(center_error) + abs(normals) @ radii <= INLIER_M - 1e-6

    if np.any(full_support):
        # Every full-support candidate has the same inliers and yields the
        # same refined plane, while all partial-support candidates rank lower.
        refined = _plane_from_covariance(center, covariance, up)
    else:
        best = (0, -math.inf)
        best_mask = None
        for (nx, ny, nz), offset in zip(normals.astype(np.float32), offsets.astype(np.float32)):
            distance = abs(nx * x + ny * y + nz * z + offset)
            mask = distance <= INLIER_M
            count = np.count_nonzero(mask)
            if count < max(best[0], config["min_ground_points"]):
                continue
            residuals = distance[mask]
            score = (count, -float(np.mean(residuals * residuals)))
            if score > best:
                best, best_mask = score, mask

        if best_mask is None:
            raise GeometryError("no_ground_reference")
        refined = _least_squares(points[best_mask], up)
    if refined is None:
        raise GeometryError("no_ground_reference")
    normal, offset = refined
    nx, ny, nz = normal
    residual = abs(nx * x + ny * y + nz * z + offset)
    inliers = residual[residual <= INLIER_M]
    ratio = len(inliers) / len(points)
    rms = float(np.sqrt(np.mean(inliers ** 2))) if inliers.size else math.inf
    if (len(inliers) < config["min_ground_points"] or ratio < config["min_inlier_ratio"]
            or rms > config["plane_rms_max_m"] or normal @ up < angle_limit):
        raise GeometryError("no_ground_reference")
    return Plane(normal, offset, ratio, rms)


def _rays(intrinsics):
    try:
        width, height = intrinsics["width"], intrinsics["height"]
        fx, fy, cx, cy = (float(intrinsics[name]) for name in ("fx", "fy", "cx", "cy"))
        valid = (width, height) == (DEPTH_WIDTH, DEPTH_HEIGHT)
        valid &= all(map(math.isfinite, (fx, fy, cx, cy))) and min(fx, fy) > 0
    except (KeyError, TypeError, ValueError, OverflowError):
        valid = False
    if not valid:
        raise GeometryError("no_intrinsics")
    x = (np.arange(DEPTH_WIDTH, dtype=np.float32) - cx) / fx
    y = (np.arange(DEPTH_HEIGHT, dtype=np.float32) - cy) / fy
    return x, y


def _terrain_metrics(plane):
    nx, ny, nz = plane.normal
    if abs(nz) < 1e-6:
        raise GeometryError("degenerate_plane")
    forward, left = float(-nx / nz), float(-ny / nz)
    gradient = math.hypot(forward, left)
    return (
        dict(height_m=float(-plane.offset / nz),
             pitch_deg=math.degrees(math.atan(forward)),
             roll_deg=math.degrees(math.atan(left)),
             inlier_ratio=plane.inlier_ratio, rms_m=plane.rms_m, valid=True),
        dict(max_deg=math.degrees(math.atan(gradient)),
             at_bearing_deg=math.degrees(math.atan2(left, forward)) if gradient else 0.0),
    )


def analyze_depth(
    payload: bytes,
    *,
    intrinsics: CameraIntrinsics | None,
    camera_to_output: tuple | None = None,
    up: tuple[float, float, float] | None,
    frame: Frame,
    stamp: float,
    config: TraversabilityConfig | None = None,
) -> DetectionResult:
    """Analyze one depth frame with a resolved optical transform and trusted up vector.

    The caller supplies acquisition time and resolves camera metadata and TF.
    Camera-relative fallback uses the standard optical-axis conversion.
    """
    config = CONFIG_DEFAULTS if config is None else config
    try:
        depth = decode_depth(payload)
        ray_x, ray_y = _rays(intrinsics)
        sample_depth = depth[320::2, ::2]
        valid = (sample_depth > 0) & (sample_depth <= config["max_range_m"])
        if np.count_nonzero(valid) < config["min_ground_points"]:
            if (not np.any(valid)
                    and np.count_nonzero(sample_depth) >= config["min_ground_points"]):
                raise GeometryError("too_far")
            raise GeometryError("no_ground_reference")

        up_vector = np.asarray(up, dtype=np.float64)
        if up_vector.shape != (3,) or not np.all(np.isfinite(up_vector)):
            raise GeometryError("no_ground_reference")
        length = np.linalg.norm(up_vector)
        if not np.isfinite(length) or length < 1e-6:
            raise GeometryError("no_ground_reference")
        up_vector /= length
        if camera_to_output is None:
            if frame != "camera_link":
                raise GeometryError("no_ground_reference")
            camera_to_output = (OPTICAL_TO_CAMERA_LINK, (0.0, 0.0, 0.0))
        rotation, origin = (np.asarray(part, dtype=np.float32) for part in camera_to_output)
        if (rotation.shape != (3, 3) or origin.shape != (3,)
                or not np.all(np.isfinite(origin))
                or not np.allclose(rotation.T @ rotation, np.eye(3), atol=1e-4)
                or np.linalg.det(rotation) <= 0):
            raise GeometryError("no_ground_reference")

        rows, cols = np.nonzero(valid)
        z = sample_depth[rows, cols]
        optical = np.column_stack((ray_x[cols * 2] * z, ray_y[320 + rows * 2] * z, z))
        points = optical @ rotation.T + origin
        plane = _fit_ground(points, up_vector, config)
        ground, slope = _terrain_metrics(plane)
        hazards = _hazards(depth, ray_x, ray_y, rotation, origin, plane, config)
    except GeometryError as exc:
        return {"ok": False, "reason": exc.reason}

    return dict(ok=True, stamp=stamp, frame=frame, ground=ground, slope=slope,
                hazards=hazards, traversable=[], reason=None)

def _boundary_groups(rows, cols):
    """Collect neighboring columns with a continuous front in image space."""
    pixels = list(zip(rows.tolist(), cols.tolist()))
    remaining = set(pixels)
    for seed in pixels:
        if seed not in remaining:
            continue
        remaining.remove(seed)
        group = [seed]
        for row, col in group:
            for dc in (-1, 1):
                for dr in (0, -1, 1, -2, 2):
                    neighbor = (row + dr, col + dc)
                    if neighbor in remaining:
                        remaining.remove(neighbor)
                        group.append(neighbor)
        if len(group) >= 3:
            yield np.asarray(sorted(group, key=lambda pixel: pixel[1])).T


def _last_blocker(mask):
    """Closest blocking row above or at each pixel (row zero is farthest)."""
    rows = np.arange(mask.shape[0], dtype=np.int16)[:, None]
    return np.maximum.accumulate(np.where(mask, rows, -1), axis=0)


def _second_plane(rows, cols, depth, ray_x, ray_y, rotation, origin, lower, plane, config):
    # Track support only in columns spanned by this boundary.
    sample = lower[:rows.max(), cols]
    indices = np.arange(sample.shape[0], dtype=np.int16)[:, None]
    ends = np.max(np.where(~sample & (indices < rows), indices, -1), axis=0)
    sample_rows = np.arange(0, rows.max(), 2)[:, None]
    inside = (sample_rows > ends) & (sample_rows < rows) & (cols % 2 == 0)
    row_ix, col_ix = np.nonzero(inside)
    if len(row_ix) < 100:
        return None
    y = sample_rows[row_ix, 0]
    x = cols[col_ix]
    z = depth[y, x]
    optical = np.column_stack((ray_x[x] * z, ray_y[y] * z, z))
    points = optical @ rotation.T + origin
    fit = _least_squares(points, plane.normal)
    if fit is None:
        return None
    normal, offset = fit
    residual = points @ normal + offset
    if (normal @ plane.normal < math.cos(math.radians(5))
            or np.sqrt(np.mean(residual ** 2)) > config["plane_rms_max_m"]
            or abs(normal[2]) < 1e-6):
        return None
    forward, left = np.median(points[:, :2], axis=0)
    near_z = -(plane.offset + plane.normal[0] * forward + plane.normal[1] * left) / plane.normal[2]
    far_z = -(offset + normal[0] * forward + normal[1] * left) / normal[2]
    height = float(near_z - far_z)
    if config["step_min_m"] <= height <= config["step_max_m"]:
        return height
    return None


def _pit_has_ground_on_sides(depth, ground, rows, cols, ends):
    mid = len(cols) // 2
    row = (int(rows[mid]) + int(ends[mid])) // 2
    col = cols[mid]
    if depth[row, col] != 0:
        return False
    left = np.flatnonzero(depth[row, :col] != 0)
    right = np.flatnonzero(depth[row, col + 1:] != 0)
    return bool(left.size and right.size and ground[row, left[-1]]
                and ground[row, col + 1 + right[0]])


def _hazards(depth, ray_x, ray_y, rotation, origin, plane, config):
    # Plane/ray intersection uses axial depth, not distance from the camera.
    optical_normal = (plane.normal @ rotation).astype(np.float32)
    numerator = np.float32(-(plane.normal @ origin + plane.offset))
    denominator = optical_normal[0] * ray_x + optical_normal[1] * ray_y[:, None] + optical_normal[2]
    predicted = np.empty_like(depth)
    with np.errstate(divide="ignore", invalid="ignore"):
        np.divide(numerator, denominator, out=predicted)
    roi = (predicted > 0) & (predicted <= config["max_range_m"])
    observed = (depth > 0) & (depth <= config["max_range_m"])
    residual = depth - predicted
    ground = roi & observed & (abs(residual) <= INLIER_M)
    lower = roi & observed & (residual > INLIER_M) & (denominator < 0)
    # Compare only bounded residuals to avoid inf - inf at the horizon.
    bounded = np.where(ground, residual, 0)
    front = (ground[1:-1] & ground[2:]
             & (abs(bounded[2:] - bounded[1:-1]) <= NEIGHBOR_RESIDUAL_M))
    farther = roi[:-2] & (predicted[:-2] >= predicted[1:-1])

    no_return = depth == 0
    missing_in_roi = roi & no_return
    missing_rows, missing_cols = np.nonzero(
        front[2:] & farther[2:] & missing_in_roi[2:-2]
        & missing_in_roi[1:-3] & missing_in_roi[:-4])
    break_rows, break_cols = np.nonzero(front & farther & lower[:-2])

    events = []

    def emit(kind, rows, cols, evidence=1.0, height=None, minimum_width=0.0):
        if cols[-1] - cols[0] < 2:
            return
        z = predicted[rows, cols]
        optical = np.column_stack((ray_x[cols] * z, ray_y[rows] * z, z))
        points = optical @ rotation.T + origin
        # Estimate the boundary span along its horizontal tangent.
        axis = points[-1, :2] - points[0, :2]
        norm = np.linalg.norm(axis)
        if norm <= 0:
            return
        width = float(np.ptp(points[:, :2] @ (axis / norm)))
        if width < minimum_width:
            return
        point = (points[0] + points[-1]) / 2
        confidence = min(plane.inlier_ratio * evidence, 0.7 if height is None else 1.0)
        events.append(dict(kind=kind, bearing_deg=math.degrees(math.atan2(point[1], point[0])),
                           range_m=float(np.linalg.norm(point)), width_m=width,
                           height_delta_m=height, confidence=confidence))

    for rows, cols in _boundary_groups(break_rows + 1, break_cols):
        step = _second_plane(rows, cols, depth, ray_x, ray_y, rotation, origin, lower, plane, config)
        if step is not None:
            emit("step", rows, cols, height=step)
            continue
        delta = residual[rows - 1, cols] - residual[rows, cols]
        meets_drop = delta >= config["drop_min_m"]
        for drop_rows, drop_cols in _boundary_groups(rows[meets_drop], cols[meets_drop]):
            below = -denominator[drop_rows - 1, drop_cols] * residual[drop_rows - 1, drop_cols]
            emit("drop", drop_rows, drop_cols, height=float(np.median(below) / plane.normal[2]))

    for rows, cols in _boundary_groups(missing_rows + 3, missing_cols):
        # The missing run stops at a return or at the ROI boundary. Only the
        # latter can still have zero raw depth at its stopping row.
        blockers = _last_blocker(~missing_in_roi[:rows.max(), cols])
        ends = blockers[rows - 1, np.arange(len(cols))]
        end_rows = np.maximum(ends, 0)
        closed = (ends > 0) & ground[end_rows, cols] & ground[np.maximum(ends - 1, 0), cols]
        # Oblique rays can exit the side of a gap. Require far ground in its middle.
        core = slice(len(cols) // 3, len(cols) - len(cols) // 3)
        closure = float(np.mean(closed[core]))
        if closure >= 0.8 and _pit_has_ground_on_sides(depth, ground, rows, cols, ends):
            emit("pit", rows, cols, evidence=closure, minimum_width=config["hole_min_width_m"])
        else:
            # The image boundary and a nonzero out-of-range return are unknown.
            end_depth = predicted[end_rows, cols]
            open_end = ((ends >= 0) & no_return[end_rows, cols]
                        & np.isfinite(end_depth) & (end_depth > config["max_range_m"]))
            terminal = float(np.mean(open_end[core]))
            if terminal >= 0.5 and closure < 0.5:
                emit("edge", rows, cols, evidence=terminal, minimum_width=config["edge_min_width_m"])

    return sorted(events, key=lambda event: (event["kind"], event["bearing_deg"], event["range_m"]))
