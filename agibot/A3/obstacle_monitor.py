"""Read-only A3 space checks. Coordinates in metres, X forward, Y left, Z up."""

from pathlib import Path
import threading
import time

import numpy as np

from common.vendor_runtime import action_schema, tool

SHAPE = (120, 120, 50)
SHIFT = np.array([60, 60, 0])
PHASES = (
    ("站立准备", "右脚迈步", "屈膝下降", "左肘近地", "躯干翻转", "头部下降及平躺", "平躺稳定"),
    ("平躺准备", "起身预备", "抬头与侧转", "屈腿支撑", "躯干抬升", "站立调整", "站稳"),
)
DIRECTIONS = ("front", "front_left", "left", "back_left", "back", "back_right", "right", "front_right")
CAMERAS = ("415", "457")
BOUNDS = ((0.12, 1.19, -0.87, 1.01), (0.67, 2.27, -1.19, 1.19))


def load_model(j):
    with np.load(Path(__file__).with_name("resource") / "obstacle_monitor.npz") as data:
        masks = np.unpackbits(data[f"mask{j}"][None], axis=0).astype(bool)
        if masks.shape != (8, *SHAPE) or not masks.any(axis=(1, 2, 3)).all():
            raise ValueError("invalid_sweep")
        return dict(
            sweep=masks[:7],
            body=masks[7],
            names=data["names"],
            bias=data["bias"],
            pose=data[f"pose{j}"],
            root=data[f"root{j}"],
            rotation=data[f"rotation{j}"],
        )


def project(depth, intrinsics, extrinsics, mount):
    """Historical and live inputs are sampled at pixels (8u,8v)."""
    i = intrinsics
    if (i["height"], i["width"]) != (720, 1280) or depth.shape != (90, 160):
        raise ValueError("depth_geometry")
    if not (i["fx"] > 0 and i["fy"] > 0 and 0 <= i["ppx"] < 1280 and 0 <= i["ppy"] < 720):
        raise ValueError("invalid_intrinsics")
    z = depth * 0.001
    v, u = np.indices(z.shape) * 8
    xyz = np.stack([(u - i["ppx"]) * z / i["fx"], (v - i["ppy"]) * z / i["fy"], z], axis=-1)
    xyz = xyz[(z > 0.12) & (z < 5)]
    offset = np.array(extrinsics["translation"]) * 0.001
    origin = offset @ mount[:3, :3].T + mount[:3, 3]
    rotation = np.array(extrinsics["rotation"]).reshape(3, 3)
    if (
        not np.allclose(rotation.T @ rotation, np.eye(3), atol=1e-4)
        or np.linalg.det(rotation) < 0
        or not np.linalg.norm(offset) < 0.2
    ):
        raise ValueError("invalid_extrinsics")
    return origin, xyz @ rotation @ mount[:3, :3].T + origin


def standing_frame(pair, floor, ankle):
    def local(p):
        q = p.copy()
        q[..., 2] -= p[..., :2] @ floor[:2] + floor[2]
        q[..., :2] -= ankle[:2]
        return q

    return tuple(local(p) for p in pair)


def paint(grid, points):
    indices = np.floor(points * 20).astype(int) + SHIFT
    valid = ((indices >= 0) & (indices < SHAPE)).all(axis=1)
    grid[tuple(indices[valid].T)] = True


def trace(grid, origin, points):
    # Stop short of the measured surface, preserving occlusions.
    steps = np.arange(0.15, 3.2, 0.033)
    for start in range(0, len(points), 1000):
        delta = points[start : start + 1000] - origin
        length = np.linalg.norm(delta, axis=1)
        row, col = np.where(steps[None, :] < length[:, None] - 0.075)
        paint(grid, origin + delta[row] * (steps[col] / length[row])[:, None])


def observe(sources, model, j, *, sensitivity=False):
    free = np.zeros(SHAPE, bool)
    hit = np.zeros_like(free)
    floor = np.zeros(SHAPE[:2], bool)
    uneven = np.zeros_like(floor)
    disputed = np.zeros_like(floor)
    for key in (*CAMERAS, "lidar"):
        origin, points = sources[key]
        if not len(points) or not np.isfinite(points).all() or not np.isfinite(origin).all():
            raise ValueError("invalid_cloud")
        trace(free, origin, points)
        p = points.copy()
        x, y, z = p.T
        trusted = np.ones(len(p), bool)
        if key in CAMERAS:
            k = CAMERAS.index(key)
            lo, hi, left, right = BOUNDS[k]
            trusted = (x >= lo) & (x <= hi) & (y >= left) & (y <= right) & (j == 0)
            a, b, c = model["bias"][k]
            near = trusted & (abs(z) < 0.125)
            corrected = z - (a * x + b * y + c)
            if sensitivity:  # Offline analysis only. Never shift live measurements.
                z[near] = corrected[near]
            else:
                # Withhold near-floor returns whose classification depends on
                # the historical fit. Also withhold out-of-domain low returns.
                agrees = (
                    (abs(z) <= 0.025) & (abs(corrected) <= 0.025)
                    | (z > 0.025) & (corrected > 0.025)
                    | (z < -0.025) & (corrected < -0.025)
                )
                trusted &= ~near | agrees
        # Near-floor depth outside the fitted region cannot certify a floor.
        xy = np.floor(p[:, :2] * 20).astype(int) + SHIFT[:2]
        inside = ((xy >= 0) & (xy < SHAPE[:2])).all(axis=1)
        # A disagreeing near-floor return vetoes free evidence even if
        # another sensor sees the floor behind a small object.
        disputed[tuple(xy[inside & ~trusted & (z < 0.125)].T)] = True
        floor[tuple(xy[inside & trusted & (abs(z) <= 0.025)].T)] = True
        uneven[tuple(xy[inside & trusted & (abs(z) > 0.025) & (z < 0.125)].T)] = True
        paint(hit, p[(z > 0.025) & (trusted | (z >= 0.125))])
    hit &= ~model["body"]
    uneven &= ~model["body"][:, :, :3].any(axis=2)
    floor &= ~(uneven | disputed)
    free[:, :, :3] &= ~disputed[:, :, None]
    free[:, :, 0] = floor
    free &= ~hit
    return free, hit, floor, uneven


def verdict(required, observed, hazards):
    count = int(required.sum())
    seen = int((required & observed).sum())
    strikes = int((required & hazards).sum())
    status = "unknown" if not count or seen != count else ("blocked" if strikes else "clear")
    return dict(
        status=status,
        coverage=seen / count if count else 0.0,
        required=count,
        missing=count - seen,
        hazard_cells=strikes,
    )


def evaluate(action, args, model, evidence):
    free, hit, floor, uneven = evidence
    hazards = hit.copy()
    hazards[:, :, 0] |= uneven
    observed = free | hazards
    if action in ("check_lie_down", "check_stand_up"):
        j = int(action == "check_stand_up")
        masks = model["sweep"] & ~model["body"]
        phases = []
        for name, mask in zip(PHASES[j], masks):
            contact = mask[:, :, 0]
            ground = verdict(contact, floor | hazards[:, :, 0], hazards[:, :, 0])
            phases.append(
                dict(
                    phase=name,
                    ground=ground if contact.any() else None,
                    **verdict(mask, observed, hazards),
                )
            )
        return dict(phases=phases, **verdict(masks.any(axis=0), observed, hazards))
    x, y = (np.indices(SHAPE[:2]) - 60 + 0.5) * 0.05
    if action == "check_ground":
        cx, cy, length, width = [
            float(args.get(k, default))
            for k, default in zip(("x", "y", "length", "width"), (0.6, 0, 0.5, 0.5))
        ]
        if not (
            0.05 <= length <= 6
            and 0.05 <= width <= 6
            and abs(cx) + length / 2 <= 3
            and abs(cy) + width / 2 <= 3
        ):
            raise ValueError("invalid_region")
        region = (abs(x - cx) < length / 2 + 0.025 - 1e-10) & (abs(y - cy) < width / 2 + 0.025 - 1e-10)
        low = uneven | hit[:, :, :5].any(axis=2)
        return verdict(region, floor | low, low)
    radius = np.hypot(x, y)
    sector = np.floor(np.arctan2(y, x) * 4 / np.pi + 0.5).astype(int) % 8
    region = (radius <= 2)[:, :, None] & ~model["body"]
    directions = {}
    for k, name in enumerate(DIRECTIONS):
        mask = region & (sector == k)[:, :, None]
        indices = np.argwhere(mask & hit)
        nearest = None
        distance = None
        if len(indices):
            ranges = radius[indices[:, 0], indices[:, 1]]
            nearest = ((indices[ranges.argmin()] - SHIFT + 0.5) * 0.05).tolist()
            distance = float(ranges.min())
        directions[name] = dict(
            nearest_m=distance, nearest_xyz_m=nearest, **verdict(mask, observed, hazards)
        )
    return dict(directions=directions, **verdict(region, observed, hazards))


class ObstacleMonitorPlugin:
    ACTIONS = {
        "scan": ([], "站立时周围两米八方向障碍物及覆盖率"),
        "check_ground": (
            ["x", "y", "length", "width"],
            "站立时矩形地面检查，中心相对双踝中点，前 X 左 Y，单位米",
        ),
        "check_lie_down": ([], "站立时按历史躺下扫掠空间分阶段预检"),
        "check_stand_up": ([], "平躺时按历史站起扫掠空间分阶段预检"),
    }

    def __init__(self, nodes):
        self.nodes = nodes
        self.lock = threading.Lock()
        self.closed = False

    def get_tool(self):
        fields = {
            k: {"type": "number", "default": v}
            for k, v in zip(("x", "y", "length", "width"), (0.6, 0, 0.5, 0.5))
        }
        return tool(
            "obstacle_monitor",
            "sensor",
            "只读空间预检。unknown 表示证据不足，hazard_cells 为疑似危险格数。任何结果均不授权运动。",
            action_schema(self.ACTIONS, fields),
        )

    def start(self):
        self.closed = False

    def stop(self):
        self.closed = True

    def dispatch(self, action, args):
        if action in ("start", "stop", "info"):
            if action != "info":
                self.start() if action == "start" else self.stop()
            return {"state": "idle" if self.closed else "ready"}
        if action not in self.ACTIONS:
            raise ValueError("unsupported action")
        unknown = dict(status="unknown", motion_allowed=False)
        if self.closed or not self.lock.acquire(False):
            return dict(unknown, reason="stopped_or_busy")
        try:
            from agibot.A3.obstacle_source import capture

            j = int(action == "check_stand_up")
            model = load_model(j)
            sources, stamp = capture(self.nodes.robot.context, model, j)
            result = evaluate(action, args or {}, model, observe(sources, model, j))
            if self.closed or not 0 <= time.time() - stamp <= 1:
                return dict(unknown, reason="stale_or_stopped")
            if result["status"] == "unknown":
                result["reason"] = "incomplete_coverage"
            return dict(result, motion_allowed=False, stamp=stamp)
        except Exception as exc:
            return dict(unknown, reason=f"{type(exc).__name__}: {exc}"[:180])
        finally:
            self.lock.release()
