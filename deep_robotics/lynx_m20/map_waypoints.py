"""Named points for an explicitly configured native map."""

import json
import math
from pathlib import Path
import tempfile
import threading
import time

from common.vendor_runtime import action_schema, tool


def pose_on_map(sample, frame):
    try:
        if sample["header"]["frame_id"] != frame:
            raise ValueError("wrong map frame")
        pose = sample["pose"]["pose"]
        x, y, z = (pose["position"][axis] for axis in "xyz")
        qx, qy, qz, qw = (pose["orientation"][axis] for axis in "xyzw")
        if not all(type(v) in (int, float) and math.isfinite(v) for v in (x, y, z, qx, qy, qz, qw)):
            raise ValueError("invalid pose")
        if abs(qx*qx + qy*qy + qz*qz + qw*qw - 1) > 0.01:
            raise ValueError("invalid quaternion")
    except (TypeError, KeyError) as exc:
        raise ValueError("incomplete pose") from exc
    yaw = math.atan2(2 * (qw*qz + qx*qy), 1 - 2 * (qy*qy + qz*qz))
    return {"x": x, "y": y, "z": z, "yaw": yaw, "frame": frame}


class MapWaypoints:
    def __init__(self, nodes, config):
        self.nodes = nodes
        self.map_id = config.get("map_id")
        self.frame = config.get("frame", "map")
        path = config.get("storage_path")
        self.path = Path(path) if isinstance(path, str) and path else None
        self.lock = threading.Lock()

    def get_tool(self):
        return tool("map_waypoint", "sensor", "在已核实的原生地图上记录和读取命名点位",
                    action_schema({"save": (["name"], "记录最近定位点"), "get": (["name"], "读取点位"),
                                   "list": ([], "列出点位"), "delete": (["name"], "删除点位")},
                                  {"name": {"type": "string", "maxLength": 80}}))

    def start(self): pass
    def stop(self): pass

    def dispatch(self, action, args):
        if not isinstance(self.map_id, str) or not self.map_id.strip() or self.path is None:
            return {"state": "unavailable", "error": "map_or_storage_unconfigured"}
        if action == "info":
            return {"state": "configured", "map_id": self.map_id, "frame": self.frame}
        if action not in ("save", "get", "list", "delete"):
            return {"state": "error", "error": "unsupported_action"}
        name = args.get("name")
        if action != "list" and (not isinstance(name, str) or not 1 <= len(name.strip()) <= 80):
            return {"state": "error", "error": "invalid_name"}
        if isinstance(name, str):
            name = name.strip()
        if action == "save":
            with self.nodes.lock:
                raw = self.nodes.values.get("odometry")
                received = self.nodes.values.get("odometry_received_at")
            if received is None or time.monotonic() - received > 1:
                return {"state": "unavailable", "error": "odometry_stale_or_missing"}
            try:
                pose = pose_on_map(raw, self.frame)
            except ValueError:
                return {"state": "unavailable", "error": "invalid_map_pose"}
        with self.lock:
            try:
                all_maps = self._load()
                points = all_maps.setdefault(self.map_id, {})
                if not isinstance(points, dict):
                    raise ValueError("invalid map entries")
                if action == "list":
                    return {"state": "received", "map_id": self.map_id, "points": points}
                if action in ("get", "delete") and name not in points:
                    return {"state": "not_found", "map_id": self.map_id}
                if action == "get":
                    return {"state": "received", "map_id": self.map_id, "point": points[name]}
                if action == "delete":
                    points.pop(name)
                else:
                    points[name] = pose
                self._persist(all_maps)
                return {"state": "saved" if action == "save" else "deleted", "map_id": self.map_id}
            except (OSError, ValueError):
                return {"state": "error", "error": "storage_unavailable"}

    def _load(self):
        try:
            with self.path.open("rt", encoding="utf-8") as stream:
                raw = stream.read(1024 * 1024 + 1)
        except FileNotFoundError:
            return {}
        if len(raw) > 1024 * 1024:
            raise ValueError("waypoint file too large")
        data = json.loads(raw)
        if not isinstance(data, dict):
            raise ValueError("invalid waypoint file")
        return data

    def _persist(self, data):
        encoded = json.dumps(data, ensure_ascii=False, allow_nan=False)
        if len(encoded) > 1024 * 1024:
            raise ValueError("waypoint file too large")
        path = None
        try:
            with tempfile.NamedTemporaryFile(mode="wt", encoding="utf-8",
                                             dir=self.path.parent, delete=False) as stream:
                path = Path(stream.name)
                stream.write(encoded)
            path.replace(self.path)
        finally:
            if path is not None:
                path.unlink(missing_ok=True)
