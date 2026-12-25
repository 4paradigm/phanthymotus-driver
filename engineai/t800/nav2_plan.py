"""Read-only P0 → P1 planning on a Nav2 global costmap, independent of loco."""

import hashlib
import math
import threading
import time
from contextlib import ExitStack

import numpy as np


def snapshot(msg):
    info = msg.metadata
    origin = info.origin.position
    q = info.origin.orientation
    geometry = (info.size_x, info.size_y, info.resolution, origin.x, origin.y)
    if (msg.header.frame_id != "map" or not all(map(math.isfinite, geometry))
            or min(geometry[:3]) <= 0 or (q.x, q.y, q.z, abs(q.w)) != (0, 0, 0, 1)):
        raise ValueError("expected an axis-aligned global costmap in map")
    grid = np.asarray(msg.data, dtype=np.uint8).reshape(info.size_y, info.size_x)
    digest = hashlib.sha256(repr(geometry).encode())
    digest.update(grid.tobytes())
    return digest.hexdigest(), grid, info.resolution, (origin.x, origin.y)


def check_path(path, start, goal, radius, costmap):
    """Conservative swept-circle clearance to lethal, unknown and exterior cells."""
    version, grid, resolution, origin = costmap
    xy = np.asarray(path, dtype=float)
    if xy.ndim != 2 or xy.shape[1] != 2 or not len(xy) or not np.isfinite(xy).all():
        raise ValueError("empty or invalid path")
    if max(math.dist(xy[0], start[:2]), math.dist(xy[-1], goal[:2])) > resolution * 1.5:
        raise ValueError("path endpoints differ from requested P0/P1")
    # Check connectors too. Never accept a snapped goal across a wall.
    points = (np.vstack([start[:2], xy, goal[:2]]) - origin) / resolution
    height, width = grid.shape
    margin = min(points.min(), width - points[:, 0].max(), height - points[:, 1].max())
    if margin <= radius / resolution:
        raise ValueError("footprint crosses costmap boundary")
    # Distance to a cell centre minus its circumradius bounds clearance from below.
    # Restrict each segment to cells that could lower the current bound.
    half_diagonal = math.sqrt(.5)
    for a, b in zip(points, points[1:]):
        delta = b - a
        reach = margin + half_diagonal
        x0, y0 = np.maximum(np.minimum(a, b) - reach, 0).astype(int)
        x1, y1 = np.ceil(np.maximum(a, b) + reach).astype(int)
        rows, cols = np.nonzero(grid[y0:y1, x0:x1] >= 254)
        if len(rows):
            offsets = np.column_stack((cols + x0, rows + y0)) + .5 - a
            t = np.clip((offsets @ delta) / max(delta @ delta, 1e-20), 0, 1)
            distance = np.linalg.norm(offsets - t[:, None] * delta, axis=1).min()
            margin = min(margin, distance - half_diagonal)
            if margin * resolution <= radius:
                raise ValueError("footprint intersects obstacle or unknown space")
    return dict(state="planned", frame="map", costmap_version=version,
                start=start, goal=goal, path_xy_m=xy.tolist(), path_poses=len(xy),
                min_clearance_m=float(margin * resolution - radius),
                navigation_goal_sent=False)


def _wait(future, deadline):
    done = threading.Event()
    future.add_done_callback(lambda _: done.set())
    if not done.wait(max(0, deadline - time.monotonic())):
        raise TimeoutError("Nav2 planning timeout")
    return future.result()


def plan_path(node, args, timeout=10.0):
    """Use the driver's running ROS executor. Only ComputePathToPose is allowed."""
    result = {"state": "failed", "navigation_goal_sent": False}
    try:
        keys = ("start_x", "start_y", "start_yaw", "x", "y", "yaw", "footprint_radius_m")
        if any(type(args.get(k)) not in (int, float) or not math.isfinite(args[k]) for k in keys):
            raise ValueError("P0, P1 and footprint_radius_m must be finite numbers")
        values = [float(args[k]) for k in keys]
        start, goal, radius = values[:3], values[3:6], values[6]
        if radius <= 0:
            raise ValueError("footprint_radius_m must be positive")
        extra = args.get("gait_margin_m", 0.)
        if type(extra) not in (int, float) or extra < 0 or not math.isfinite(radius + extra):
            raise ValueError("gait_margin_m must be finite and nonnegative")
        result.update(start=start, goal=goal, frame="map", footprint_radius_m=radius,
                      gait_margin_m=extra, swept_radius_m=radius + extra)
        from nav2_msgs.action import ComputePathToPose
        from nav2_msgs.srv import GetCostmap
        from rclpy.action import ActionClient

        deadline = time.monotonic() + timeout
        with ExitStack() as stack:
            maps = node.create_client(GetCostmap, "/global_costmap/get_costmap")
            stack.callback(node.destroy_client, maps)
            client = ActionClient(node, ComputePathToPose, "/compute_path_to_pose")
            stack.callback(client.destroy)
            if not maps.wait_for_service(timeout_sec=timeout):
                raise TimeoutError("global costmap unavailable")
            if not client.wait_for_server(timeout_sec=max(0, deadline - time.monotonic())):
                raise TimeoutError("Nav2 planner unavailable")

            def read_grid():
                return snapshot(_wait(maps.call_async(GetCostmap.Request()), deadline).map)

            before = read_grid()
            result["costmap_version"] = before[0]
            if args.get("costmap_version") and args["costmap_version"] != before[0]:
                raise ValueError("costmap version mismatch")
            request = ComputePathToPose.Goal()
            request.use_start = True
            for pose, (x, y, yaw) in ((request.start, start), (request.goal, goal)):
                pose.header.frame_id = "map"
                pose.pose.position.x, pose.pose.position.y = x, y
                pose.pose.orientation.z = math.sin(yaw / 2)
                pose.pose.orientation.w = math.cos(yaw / 2)
            handle = _wait(client.send_goal_async(request), deadline)
            if not handle.accepted:
                raise RuntimeError("planner rejected request")
            result["plan_uuid"] = bytes(handle.goal_id.uuid).hex()
            try:
                reply = _wait(handle.get_result_async(), deadline)
            except TimeoutError:
                handle.cancel_goal_async()
                raise
            result["plan_status"] = reply.status
            if reply.status != 4:
                raise RuntimeError(f"planner did not succeed (status={reply.status})")
            path = reply.result.path
            if path.header.frame_id != "map" or any(p.header.frame_id not in ("", "map") for p in path.poses):
                raise ValueError("unexpected path frame")
            after = read_grid()
            if before[0] != after[0]:
                raise ValueError("costmap changed during planning")
            xy = [(p.pose.position.x, p.pose.position.y) for p in path.poses]
            result.update(check_path(xy, start, goal, result["swept_radius_m"], after))
    except (ValueError, OverflowError, RuntimeError, TimeoutError, ImportError) as exc:
        result["error"] = str(exc)
    return result
