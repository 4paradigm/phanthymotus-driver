"""Fit one tabletop primitive from a selected, registered RGB-D observation."""

from dataclasses import dataclass

import cv2
import numpy as np


@dataclass
class Scene:
    shape: str
    center: np.ndarray  # geometric centre in base, mm
    size: np.ndarray  # longest horizontal span, perpendicular span, height
    yaw: float  # long edge about base Z, radians
    table_z: float
    obstacles: np.ndarray  # axis-aligned boxes [lo, hi] in base, mm


def project_depth(frame):
    depth = frame["depth_mm"]
    k, t = frame["K"], frame["base_from_camera"]
    if (
        depth.ndim != 2
        or depth.dtype != np.uint16
        or not depth.size
        or frame["rgb"].shape != (*depth.shape, 3)
        or frame["rgb"].dtype != np.uint8
    ):
        raise ValueError("Expected aligned RGB uint8 and depth uint16 mm")
    if depth.min() == 0:
        raise ValueError("Incomplete depth coverage in workcell")
    if (
        k.shape != (3, 3)
        or not np.isfinite(k).all()
        or min(k[0, 0], k[1, 1]) <= 0
        or not np.allclose(k[2], [0, 0, 1])
        or k[0, 1] != 0
        or k[1, 0] != 0
        or t.shape != (4, 4)
        or not np.isfinite(t).all()
        or not np.allclose(t[3], [0, 0, 0, 1])
        or not np.allclose(t[:3, :3].T @ t[:3, :3], np.eye(3), atol=1e-5)
        or not np.isclose(np.linalg.det(t[:3, :3]), 1)
    ):
        raise ValueError("Invalid intrinsics or camera-to-base transform")
    v, u = np.indices(depth.shape)
    rays = np.stack(((u - k[0, 2]) / k[0, 0], (v - k[1, 2]) / k[1, 1], np.ones_like(u)), axis=-1)
    return (rays * depth[..., None]) @ t[:3, :3].T + t[:3, 3]


def point_cloud(frame):
    mask = frame["mask"]
    if mask.shape != frame["depth_mm"].shape or not np.isin(mask, [0, 1]).all():
        raise ValueError("Expected binary target mask")
    mask = mask.astype(bool)
    if (
        mask.sum() < 40
        or mask[[0, -1]].any()
        or mask[:, [0, -1]].any()
        or cv2.connectedComponents(mask.astype(np.uint8))[0] != 2
    ):
        raise ValueError("Select a single complete target")
    return project_depth(frame), mask


def _primitive(points, floor, pixel):
    # Top band separates the rim of an open cup from its interior and sides.
    z = points[:, 2]
    top = np.percentile(z, 99.5)
    height = top - floor
    if not 12 < height < 220:
        raise ValueError("Target height outside the offline model")
    band = points[z >= top - 1.5, :2].astype("float32")
    if len(band) < 12:
        raise ValueError("Insufficient surface points")
    hull = cv2.convexHull(band)
    (x, y), (a, b), angle = cv2.minAreaRect(hull)
    rectangularity = cv2.contourArea(hull) / max(1, a * b)
    if rectangularity > 0.92 and len(band) > 0.5 * len(points):
        if b > a:
            a, b, angle = b, a, angle + 90
        if b < 8 or a > 200:
            raise ValueError("Unsupported box footprint")
        return (
            "box",
            np.array([x, y, floor + height / 2]),
            np.array([a + pixel, b + pixel, height]),
            np.deg2rad(angle % 180),
        )

    (x, y), radius = cv2.minEnclosingCircle(hull)
    if (
        0.70 < rectangularity < 0.87
        and height > 2 * radius
        and np.percentile(np.linalg.norm(band - [x, y], axis=1), 5) > 0.58 * radius
        and np.percentile(z, 15) < top - 4
    ):
        return (
            "cup",
            np.array([x, y, floor + height / 2]),
            np.array([2 * radius, 2 * radius, height]),
            0.0,
        )

    # Find a sphere from visible surface points, then verify table support.
    local = points - points.mean(axis=0)
    fit, _, rank, _ = np.linalg.lstsq(
        np.column_stack((2 * local, np.ones(len(local)))), (local**2).sum(axis=1), rcond=None
    )
    centre = fit[:3] + points.mean(axis=0)
    distances = np.linalg.norm(points - centre, axis=1)
    r = np.median(distances)
    if (
        rank == 4
        and 8 < r < 100
        and abs(centre[2] - floor - r) < 1.5
        and np.percentile(abs(distances - r), 95) < 1.0
    ):
        centre[2] = floor + r
        return "sphere", centre, np.full(3, 2 * r), 0.0
    raise ValueError("No well-supported sphere, upright cup rim or rectangular top")


def estimate(frame):
    """Require a horizontal, dominant table and an explicit selected mask."""
    cloud, mask = point_cloud(frame)
    background = cloud[~mask, 2]
    floor = float(np.median(background))
    if np.mean(abs(background - floor) < 2) < 0.6 or abs(floor) > 100:
        raise ValueError("Missing dominant horizontal support plane")
    boxes = np.asarray(frame.get("obstacles_mm", np.empty((0, 6))), float)
    if (
        boxes.ndim != 2
        or boxes.shape[1] != 6
        or not np.isfinite(boxes).all()
        or (boxes[:, :3] >= boxes[:, 3:]).any()
    ):
        raise ValueError("Expected obstacle min and max xyz, in mm")
    occupied = (~mask & (cloud[:, :, 2] > floor + 2)).astype(np.uint8)
    count, labels = cv2.connectedComponents(occupied)
    if count > 65:
        raise ValueError("Too many disconnected foreground components")
    obstacles = boxes.tolist()
    for index in range(1, count):
        pts = cloud[labels == index]
        lo, hi = pts.min(axis=0), pts.max(axis=0)
        # Occluded volume below a visible obstacle is not free space.
        obstacles.append([lo[0] - 2, lo[1] - 2, floor, hi[0] + 2, hi[1] + 2, hi[2] + 2])
    pixel = frame["depth_mm"][mask].min() / min(frame["K"][0, 0], frame["K"][1, 1])
    return Scene(*_primitive(cloud[mask], floor, pixel), floor, np.array(obstacles).reshape(-1, 6))
