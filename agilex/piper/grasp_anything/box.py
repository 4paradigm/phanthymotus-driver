"""One upright rectangular block on a horizontal table, measured in base mm."""
import cv2
import numpy as np

from .candidates import propose
from .collision import check_path, robot
from .handeye import base_link6
from .kinematics import HIGH, LOW, batch_fk, fk, solve_pose, tip, TCP
from .scene import Scene


def cloud(pair, arm, profile):
    pose = base_link6(arm["joints_deg"]) @ profile["link6_from_camera"]
    depth = pair["depth_mm"]
    y, x = np.nonzero(depth)
    rays = np.column_stack((x, y, np.ones_like(x))) @ np.linalg.inv(pair["K"]).T
    xyz = (rays * depth[y, x, None]) @ pose[:3, :3].T + pose[:3, 3]
    return xyz, y, x


def table(xyz):
    """Fit the dominant near-horizontal support, rejecting sparse or tilted views."""
    mask = ((xyz[:, 0] > 60) & (xyz[:, 0] < 760) & (np.abs(xyz[:, 1]) < 550))
    pts = xyz[mask]
    if len(pts) < 3000:
        raise ValueError("INSUFFICIENT_TABLE_DEPTH")
    counts, edges = np.histogram(pts[:, 2], np.arange(-100, 102, 2))
    support = np.abs(pts[:, 2] - (edges[counts.argmax()] + 1)) < 9
    for _ in range(3):
        plane = pts[support]
        if len(plane) < max(2000, .32 * len(pts)) or min(np.ptp(plane[:, :2], axis=0)) < 90:
            raise ValueError("NO_DOMINANT_TABLE")
        coeff, _, rank, _ = np.linalg.lstsq(np.c_[plane[:, :2], np.ones(len(plane))], plane[:, 2], rcond=None)
        if rank < 3 or np.linalg.norm(coeff[:2]) > .08:
            raise ValueError("TABLE_TILTED")
        support = np.abs(pts[:, 2] - pts[:, :2] @ coeff[:2] - coeff[2]) < 6
    return coeff


def footprint(top):
    hull = cv2.convexHull(top.astype(np.float32))
    (cx, cy), (a, b), angle = cv2.minAreaRect(hull)
    if min(a, b) < 10 or max(a, b) > 220 or cv2.contourArea(hull) < .88 * a * b:
        raise ValueError("NOT_RECTANGULAR")
    if b > a:
        a, b, angle = b, a, angle + 90
    yaw = np.radians(angle % 180)
    c, s = np.cos(yaw), np.sin(yaw)
    xy = (top - [cx, cy]) @ np.array([[c, -s], [s, c]])
    grid, *_ = np.histogram2d(*(xy / [a, b]).T, bins=8, range=[[-.51, .51]] * 2)
    if np.count_nonzero(grid) < 52:
        raise ValueError("INCOMPLETE_BOX_TOP")
    return np.array([cx, cy]), np.array([a, b]), yaw


def detect(pair, arm, profile):
    pts, y, x = cloud(pair, arm, profile)
    plane = table(pts)
    height = pts[:, 2] - pts[:, :2] @ plane[:2] - plane[2]
    foreground = (height > 12) & (height < 240) & (pts[:, 0] > 60) & (pts[:, 0] < 760)
    mask = np.zeros_like(pair["depth_mm"], np.uint8)
    mask[y[foreground], x[foreground]] = 1
    joined = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, np.ones((5, 5), np.uint8))
    n, labels, stats, _ = cv2.connectedComponentsWithStats(joined)
    groups = labels[y, x]
    boxes, obstacles = [], []
    for i in range(1, n):
        u, v, w, h, area = stats[i]
        if area < 60:
            continue
        ids = np.flatnonzero((groups == i) & foreground)
        if len(ids) < 45:
            continue
        points = pts[ids]
        lo, hi = np.min(points, axis=0), np.max(points, axis=0)
        obstacles.append((i, [lo[0]-3, lo[1]-3, min(lo[2]-1, plane[2]-10), hi[0]+3, hi[1]+3, hi[2]+3]))
        if (len(ids) < 220 or min(u, v) < 3 or u+w >= mask.shape[1]-3 or v+h >= mask.shape[0]-3):
            continue
        z = height[ids]
        level = np.percentile(z, 85)
        flat = abs(z-level) < 3.5
        if flat.sum() < max(180, .35 * len(ids)) or not 16 < level < 200:
            continue
        try:
            xy, size, yaw = footprint(points[flat, :2])
        except ValueError:
            continue
        floor = float(xy @ plane[:2] + plane[2])
        top = float(np.median(z[flat]))
        boxes.append((i, xy, size, yaw, floor, top))
    if len(boxes) != 1:
        raise ValueError("AMBIGUOUS_BOXES" if boxes else "NO_SUPPORTED_BOX")
    index, xy, size, yaw, floor, top = boxes[0]
    bounds = np.asarray([bounds for i, bounds in obstacles if i != index], float).reshape(-1, 6)
    return Scene("box", np.r_[xy, floor + top/2], np.r_[size, top], yaw, floor, bounds)


def rehearsal(scene, arm):
    """Compute a virtual grasp and a distinct elevated, reversible empty-jaw path."""
    home = np.radians(arm["joints_deg"])
    limits = np.radians(arm["joint_limits_deg"])
    low, high = np.maximum(LOW, limits[:, 0]), np.minimum(HIGH, limits[:, 1])
    width = float(arm["gripper"]["width_mm"])
    if (home.shape != (6,) or limits.shape != (6, 2) or not np.isfinite(limits).all()
            or not np.all((home >= low) & (home <= high)) or not 0 <= width <= 70):
        raise ValueError("INVALID_ARM_START")
    if scene.size[1] + 10 > width:
        raise ValueError("OPENING_TOO_SMALL")
    if len(scene.obstacles):
        raise ValueError("CLEAR_OTHER_OBJECTS")
    options = []
    for grasp in propose(scene):
        # Pad extends 11.2 mm past the model TCP. A mid-height contact on a
        # short block could otherwise put the fingertip through the table.
        grasp.point = scene.center.copy()
        grasp.point[2] = scene.table_z + max(16., scene.size[2] * .55)
        if grasp.point[2] >= scene.table_z + scene.size[2]:
            continue
        hover = grasp.point.copy()
        hover[2] = scene.table_z + scene.size[2] + 35.
        above = hover + [0., 0., 20.]
        pre = solve_pose(above, grasp.rotation, home)
        if pre is None:
            continue
        approach = [pre]
        for z in np.linspace(above[2], hover[2], 5)[1:]:
            q = solve_pose(np.r_[hover[:2], z], grasp.rotation, approach[-1])
            if q is None or np.max(abs(q - approach[-1])) > .12:
                break
            approach.append(q)
        if len(approach) != 5:
            continue
        contact = solve_pose(grasp.point, grasp.rotation, approach[-1])
        if contact is None or not np.all((contact >= low) & (contact <= high)):
            continue
        steps = max(1, int(np.ceil(np.max(np.abs(np.degrees(pre-home))) / 9)))
        path = np.vstack([np.linspace(home, pre, steps+1), approach[1:]])
        if (not np.all((path >= low) & (path <= high))
                or np.any(path[:, 4] * np.sign(home[4]) < np.radians(2))):
            continue
        # Check both widths at hover. Return is the same path after reopening.
        states = np.c_[path, np.full(len(path), width)]
        states = np.vstack([states, np.r_[path[-1], grasp.width]])
        ok, clearance = check_path(scene, grasp.rotation, states, "air")
        if not ok:
            continue
        samples = np.concatenate([np.linspace(a, b, 25) for a, b in zip(path[:-1], path[1:], strict=True)])
        points, rotations = batch_fk(samples)
        tcp = points[:, -1] + rotations[:, -1] @ TCP
        if tcp[:, 2].min() < hover[2] - 1:
            continue
        pads = [body.bottom() - scene.table_z
                for body in robot(points, rotations, np.full(len(samples), width))
                if body.name.startswith("pad_")]
        pad_height = np.minimum(*pads)
        target = grasp.describe()
        target["pregrasp_mm"] = above
        # Model contact IK is diagnostic only. Only the raised path is rehearsed.
        options.append(dict(grasp=target, contact_joints_deg=np.degrees(contact),
                            hover_mm=tip(*fk(path[-1])), outbound_deg=np.degrees(path),
                            start_pad_mm=float(pad_height[0]), min_pad_mm=float(pad_height.min()),
                            tcp_bounds_mm=[tcp.min(axis=0), tcp.max(axis=0)],
                            open_mm=width, close_mm=grasp.width, clearance=clearance,
                            travel_deg=float(np.abs(np.diff(np.degrees(path), axis=0)).sum())))
    if not options:
        raise ValueError("NO_FEASIBLE_BOX_IK_OR_CLEARANCE")
    return min(options, key=lambda x: x["travel_deg"])


def empty_preview(acquire, reference):
    """Replan over a newly observed empty table using a prior box as a virtual target."""
    if reference["state"] != "BOX_PREVIEW" or reference["samples"] != 3:
        raise ValueError("EXPECTED_BOX_REFERENCE")
    xy = np.asarray(reference["center_mm"][:2], float)
    size = np.asarray(reference["size_mm"], float)
    if (xy.shape != (2,) or size.shape != (3,)
            or not np.isfinite(np.r_[xy, size, reference["yaw_deg"], reference["table_z_mm"]]).all()
            or not 10 <= size[1] <= size[0] <= 60 or not 16 < size[2] <= 60):
        raise ValueError("INVALID_BOX_REFERENCE")
    stamp = int(reference["stamp_ns"])
    for i in range(3):
        pair, arm, profile = acquire()
        if (profile["serial"] != reference["serial"]
                or profile["calibration_id"] != reference["calibration_id"]
                or pair["stamp_ns"] <= stamp):
            raise ValueError("STALE_OR_WRONG_CAMERA")
        stamp = pair["stamp_ns"]
        pts, _, _ = cloud(pair, arm, profile)
        plane = table(pts)
        floor = float(xy @ plane[:2] + plane[2])
        delta = pts[:, :2] - xy
        region = pts[np.max(abs(delta), axis=1) < 65]
        grid, *_ = np.histogram2d(*(region[:, :2] - xy).T, range=[[-65, 65]] * 2, bins=13)
        if (grid.min() < 5 or abs(floor - reference["table_z_mm"]) > 3
                or np.max(abs(region[:, 2] - region[:, :2] @ plane[:2] - plane[2])) > 8):
            raise ValueError("EMPTY_TABLE_NOT_CONFIRMED")
        if i == 0:
            initial = arm["joints_deg"]
        elif np.max(abs(np.subtract(initial, arm["joints_deg"]))) > .15:
            raise ValueError("HOLD_WRIST_STILL")
    scene = Scene("box", np.r_[xy, floor + size[2]/2], size, np.radians(reference["yaw_deg"]),
                  floor, np.empty((0, 6)))
    result = rehearsal(scene, arm)
    if np.max(abs(np.asarray(result["tcp_bounds_mm"])[:, :2] - xy)) > 15:
        raise ValueError("OUTSIDE_CHECKED_REGION")
    return dict(result, state="EMPTY_PREVIEW", serial=profile["serial"],
                calibration_id=profile["calibration_id"], samples=3, stamp_ns=str(stamp),
                reference_stamp_ns=reference["stamp_ns"], center_mm=scene.center,
                size_mm=size, yaw_deg=reference["yaw_deg"], table_z_mm=floor)


def preview(acquire):
    observations = []
    for _ in range(3):
        pair, arm, profile = acquire()
        scene = detect(pair, arm, profile)
        if observations:
            first, start, _, key = observations[0]
            if (pair["stamp_ns"] <= observations[-1][2] or key != profile["calibration_id"]
                    or np.max(abs(np.subtract(start, arm["joints_deg"]))) > .15
                    or np.max(abs(first.center - scene.center)) > 3
                    or np.max(abs(first.size - scene.size)) > 3
                    or abs(np.sin(first.yaw - scene.yaw)) > .09):
                raise ValueError("UNSTABLE_BOX")
        if len(scene.obstacles):
            raise ValueError("CLEAR_OTHER_OBJECTS")
        observations.append((scene, arm["joints_deg"], pair["stamp_ns"], profile["calibration_id"]))
    result = dict(serial=profile["serial"], calibration_id=profile["calibration_id"],
                  shape="box", center_mm=scene.center, size_mm=scene.size,
                  yaw_deg=np.degrees(scene.yaw), table_z_mm=scene.table_z,
                  stamp_ns=str(pair["stamp_ns"]), tcp_model_mm=TCP, samples=len(observations))
    try:
        return dict(result, state="BOX_PREVIEW", **rehearsal(scene, arm))
    except ValueError as exc:
        return dict(result, state="NO_FEASIBLE_PATH", reason=str(exc))
