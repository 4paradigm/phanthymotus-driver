"""Live S10 accumulated point-cloud map for the canvas mapping renderer."""

from __future__ import annotations

import io
import json
import struct
import threading
import time

from common.vendor_runtime import action_schema, tool
from deep_robotics.s10_pro.pointcloud import convert_pointcloud


def encode_mapping(message, map_name=None, max_points=80000):
    cloud, cloud_meta = convert_pointcloud(message, max_points=max_points)
    point_step, count = struct.unpack_from("<II", cloud)
    if point_step != 12 or count > max_points:
        raise ValueError("invalid encoded point-cloud layout")
    points = cloud[8:8 + count * point_step]
    metadata = {"version": 3, "source": "ACCUMULATED_POINTS_MAP",
                "frame_id": cloud_meta.get("frame_id", ""), "point_count": count,
                "pose_available": False, "map_name": map_name, "cloud": cloud_meta}
    raw_meta = json.dumps(metadata, ensure_ascii=False, separators=(",", ":")).encode("utf-8")
    payload = (struct.pack("<fffBI", 0.0, 0.0, 0.0, 7, count) + points
               + struct.pack("<I", len(raw_meta)) + raw_meta)
    return payload, metadata


def display_frame(payload, metadata, mode, pose):
    import math
    count = metadata["point_count"]
    points = bytearray(payload[17:17 + count * 12])
    if mode == "2D":
        for index in range(8, len(points), 12):
            struct.pack_into("<f", points, index, 0)
    valid = pose is not None and all(math.isfinite(v) for v in pose)
    x, y, yaw = pose if valid else (0., 0., 0.)
    robot = dict(x=x, y=y, yaw=yaw, pose_available=valid,
                 marker="triangle", color="#22c55e")
    data = dict(metadata, active_map=metadata.get("map_name"), robot=robot,
                pose_available=valid, view_mode=mode)
    raw = json.dumps(data).encode()
    return (struct.pack("<fffBI", x, y, yaw, 7, count) + points
            + struct.pack("<I", len(raw)) + raw)


def saved_preview(data, name, limit):
    import numpy as np
    from PIL import Image

    with Image.open(io.BytesIO(data), formats=["PPM"]) as grid:
        if grid.mode != "L" or grid.width * grid.height > 16777216:
            raise ValueError("INVALID_GRID")
        rows, cols = np.nonzero(np.asarray(grid) < 64)
        if not len(rows):
            raise ValueError("EMPTY_GRID")
        step = (len(rows) + limit - 1) // limit
        xyz = np.zeros((len(rows[::step]), 3), dtype="<f4")
        xyz[:, 0] = cols[::step] - grid.width / 2
        xyz[:, 1] = grid.height / 2 - rows[::step]
        xyz *= 10 / max(grid.size)
    count = len(xyz)
    meta = json.dumps(dict(version=3, source="SAVED_GRID", frame_id="preview",
                           pose_available=False, map_name=name, point_count=count,
                           units="normalized")).encode()
    return (struct.pack("<fffBI", 0, 0, 0, 7, count) + xyz.tobytes()
            + struct.pack("<I", len(meta)) + meta), count


class S10SpatialMap:
    PREFIX = "spatial_map"
    MAX_POINTS = 80000

    def __init__(self, spatial, namespace, nodes):
        self.spatial = spatial
        spatial._map_monitor = self
        self._mode = "3D"
        self.nodes = nodes
        topic = "/" + "/".join(filter(None, (namespace.strip("/"), self.PREFIX)))
        self.outputs = [{"topic": topic, "format": "sensor/mapping"}]
        self._lock = threading.Lock()
        self._running = False
        self._selected_map = None
        self._publisher = None
        self._generation = 0
        self._reset_display()

    def _reset_display(self):
        self._generation += 1
        if getattr(self, "_preview", None):
            self._preview.set()
        self._preview = None
        self._next_frame = 0.0
        self._published_at = None
        self._last_frame = None
        self._last_points = 0
        self._last_error = None

    def get_tool(self):
        schema = action_schema({
            "list_maps": ([], "List saved S10 maps."),
            "show_robot": (["view_mode"], "Track the robot on the live map."),
            "select_map": (["map_name", "view_mode"], "Show a saved 2D grid or the active 3D cloud."),
        }, {"map_name": {"type": "string"},
            "view_mode": {"type": "string", "enum": ["2D", "3D"],
                          "description": "2D saved grid / 3D active point cloud"}})
        return tool(self.PREFIX, "actuator", "S10 2D / 3D map", schema,
                    topic_out=self.outputs)

    def start(self):
        if self.nodes is None:
            return
        from std_msgs.msg import UInt8MultiArray
        if self._publisher is None:
            self._publisher = self.nodes.bridge.create_publisher(
                self.PREFIX, self.outputs[0]["topic"], UInt8MultiArray)
        with self._lock:
            if self._running:
                return
            self._running = True
        self.nodes.add_lidar_map_listener(self._on_pointcloud)

    def stop(self):
        with self._lock:
            was_running = self._running
            self._running = False
            self._selected_map = None
            self._reset_display()
        if was_running and self.nodes is not None:
            self.nodes.remove_lidar_map_listener(self._on_pointcloud)

    def live(self, name, mode):
        self.start()
        with self._lock:
            self._reset_display()
            self._mode = mode
            self._selected_map = name

    def dispatch(self, action, args):
        if action == "show_robot":
            mode = args.get("view_mode") or self._mode
            if mode not in ("2D", "3D"):
                return {"ok": False, "code": "INVALID_ARGUMENT"}
            if getattr(self.spatial, "_mapping_before", None) is not None:
                name = self._selected_map
            else:
                name = self.spatial.dispatch("list_maps", {}).get("active_map")
                if not name:
                    return {"ok": False, "code": "MAP_UNAVAILABLE"}
            self.live(name, mode)
            return self._info()
        if action in (self.PREFIX, "start", "refresh"):
            self.start()
            return self._info()
        if action == "stop":
            self.stop()
            return self._info()
        if action == "info":
            return self._info()
        if action == "list_maps":
            return self.spatial.dispatch("list_maps", {})
        if action == "select_map":
            name = args.get("map_name")
            result = self.spatial.dispatch("list_maps", {})
            maps = result.get("maps", []) if isinstance(result, dict) else []
            if not isinstance(name, str) or not any(
                    isinstance(item, dict) and item.get("name") == name for item in maps):
                return {"ok": False, "code": "NOT_FOUND", "error": "unknown map_name"}
            preview = None
            active = result.get("active_map") == name
            mode = args.get("view_mode") or ("3D" if active else "2D")
            if mode not in ("2D", "3D"):
                return {"ok": False, "code": "INVALID_ARGUMENT", "error": "Choose 2D or 3D"}
            if mode == "3D" and not active:
                return {"ok": False, "code": "CLOUD_UNAVAILABLE",
                        "error": "Live 3D requires the active map. Choose 2D for a saved grid."}
            if active and self.nodes is not None:
                self.live(name, mode)
                return {"ok": True, "selected_map": name, **self._info()}
            if mode == "2D":
                try:
                    actual, data = self.spatial.saved_grid(name)
                    if actual != name:
                        raise ValueError("MAP_MISMATCH")
                    preview, count = saved_preview(data, name, self.MAX_POINTS)
                except (ValueError, OSError, SyntaxError) as exc:
                    return {"ok": False, "code": "GRID_UNAVAILABLE", "error": str(exc)}
            if self.nodes is None:
                return {"ok": False, "code": "ROS_UNAVAILABLE"}
            self.start()
            with self._lock:
                if self._selected_map != name or self._preview or preview:
                    self._reset_display()
                    self._selected_map = name
                if preview:
                    self._preview = threading.Event()
                    self._last_points = count
                    self._last_frame = "preview"
                    threading.Thread(target=self._repeat_preview,
                                     args=(self._preview, preview), daemon=True).start()
            return {"ok": True, "selected_map": name, **self._info()}
        return {"ok": False, "code": "INVALID_ACTION", "error": f"unknown action: {action}"}

    def _info(self):
        with self._lock:
            age = None if self._published_at is None else time.monotonic() - self._published_at
            return {"view_mode": "2D" if self._preview else self._mode, "frame_age_s": age, "waiting_for_cloud": self._running and age is None,
                    "state": "running" if self._running else "stopped",
                    "map_name": self._selected_map, "point_count": self._last_points,
                    "frame_id": self._last_frame, "error": self._last_error,
                    "topic_out": self.outputs}

    def _repeat_preview(self, cancel, payload):
        from std_msgs.msg import UInt8MultiArray
        msg = UInt8MultiArray()
        msg.data = list(payload)
        while not cancel.is_set():
            with self._lock:
                if cancel is not self._preview or not self._running:
                    return
                try:
                    self._publisher.publish(msg)
                    self._published_at = time.monotonic()
                    self._last_error = None
                except Exception as exc:
                    self._last_error = str(exc)
            cancel.wait(1)

    def _on_pointcloud(self, message):
        with self._lock:
            now = time.monotonic()
            if not self._running or self._preview or now < self._next_frame:
                return
            self._next_frame = now + 0.35
            generation = self._generation
            mode = self._mode
            map_name = self._selected_map
        try:
            payload, metadata = encode_mapping(message, map_name, self.MAX_POINTS)
            if len(payload) >= 21:
                pose = None
                try:
                    raw = self.spatial.dispatch("get_pose", {})
                    candidate = raw.get("pose", raw)
                    if raw.get("ok", True) and isinstance(candidate, dict):
                        pose = tuple(float(candidate[k]) for k in ("x", "y", "yaw"))
                except Exception:
                    pose = None
                payload = display_frame(payload, metadata, mode, pose)
            from std_msgs.msg import UInt8MultiArray
            output = UInt8MultiArray()
            output.data = list(payload)
            with self._lock:
                if generation != self._generation:
                    return
                self._publisher.publish(output)
                self._published_at = time.monotonic()
                self._last_points = metadata["point_count"]
                self._last_frame = metadata["frame_id"]
                self._last_error = None
        except Exception as exc:
            with self._lock:
                if generation == self._generation:
                    self._last_error = str(exc)
