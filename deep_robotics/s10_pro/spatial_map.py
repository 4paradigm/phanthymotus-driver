"""Live S10 accumulated point-cloud map for the canvas mapping renderer."""

from __future__ import annotations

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


class S10SpatialMap:
    PREFIX = "spatial_map"
    MAX_POINTS = 80000

    def __init__(self, spatial, namespace, nodes):
        self.spatial = spatial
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
        self._next_frame = 0.0
        self._published_at = None
        self._last_frame = None
        self._last_points = 0
        self._last_error = None

    def get_tool(self):
        schema = action_schema({
            "list_maps": ([], "List saved S10 maps."),
            "select_map": (["map_name"], "Select the active S10 map for display."),
            "set_3d_recording": (["enabled"], "S10 does not expose separate 3D recording."),
            "clear_3d_cloud": (["map_name"], "S10 does not expose a safe cloud-clear endpoint."),
            "clear_trajectory": ([], "S10 spatial_map does not own a trajectory buffer."),
        }, {"map_name": {"type": "string"}, "enabled": {"type": "boolean"}})
        return tool(self.PREFIX, "actuator", "S10 live 3D accumulated map", schema,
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
            self._reset_display()
        if was_running and self.nodes is not None:
            self.nodes.remove_lidar_map_listener(self._on_pointcloud)

    def dispatch(self, action, args):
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
            if result.get("active_map") != name:
                return {"ok": False, "code": "MAP_NOT_ACTIVE",
                        "error": "Only the active S10 accumulated cloud is available; activate it with controlled_spatial first."}
            with self._lock:
                if self._selected_map != name:
                    self._reset_display()
                    self._selected_map = name
            self.start()
            return {"ok": True, "selected_map": name, **self._info()}
        unsupported = {
            "set_3d_recording": "S10 exposes a live accumulated cloud but no separate 3D recording control. Use start_mapping/stop_mapping.",
            "clear_3d_cloud": "S10 has no safe clear-cloud endpoint; robot map data was not changed.",
            "clear_trajectory": "S10 spatial_map has no trajectory buffer; robot data was not changed.",
        }
        if action in unsupported:
            return {"ok": False, "code": "UNSUPPORTED", "error": unsupported[action]}
        return {"ok": False, "code": "INVALID_ACTION", "error": f"unknown action: {action}"}

    def _info(self):
        with self._lock:
            age = None if self._published_at is None else time.monotonic() - self._published_at
            return {"frame_age_s": age, "waiting_for_cloud": self._running and age is None,
                    "state": "running" if self._running else "stopped",
                    "map_name": self._selected_map, "point_count": self._last_points,
                    "frame_id": self._last_frame, "error": self._last_error,
                    "topic_out": self.outputs}

    def _on_pointcloud(self, message):
        with self._lock:
            now = time.monotonic()
            if not self._running or now < self._next_frame:
                return
            self._next_frame = now + 0.35
            generation = self._generation
            map_name = self._selected_map
        try:
            payload, metadata = encode_mapping(message, map_name, self.MAX_POINTS)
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
