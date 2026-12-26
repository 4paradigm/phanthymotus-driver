"""Standalone sensor contract shared with G1, backed by S10 map data only."""

from __future__ import annotations

from array import array
import math
import os
from pathlib import Path
import threading
import time

from common.vendor_runtime import tool
from deep_robotics.s10_pro.spatial_map import (
    MAX_POINTS, CloudCache, display_frame, encode_mapping, grid_frame, live_grid,
    merge_cloud, pcd_frame,
)


def valid_name(name):
    return (isinstance(name, str) and 0 < len(name) <= 128 and name.strip() == name
            and name.isprintable() and name not in (".", "..") and "/" not in name
            and "\\" not in name)


def tags_for(spatial, name):
    if spatial._tag_load_error:
        return []
    tags = []
    for key, value in sorted(spatial._tags["maps"].get(name, {}).items()):
        try:
            tag = spatial._tag_entry(key, value, None)
            yaw = tag.get("yaw", 0.)
            if all(type(v) in (int, float) and math.isfinite(v) for v in (tag["x"], tag["y"], yaw)):
                tags.append(dict(name=key, x=tag["x"], y=tag["y"], yaw=yaw,
                                 description=str(tag.get("description") or "")))
        except (KeyError, TypeError, ValueError, OverflowError):
            continue
    return tags


class ControlledSpatialMapPlugin:
    PREFIX = "controlled_spatial_map"

    def __init__(self, spatial, namespace, nodes):
        self.spatial = spatial
        spatial._map_monitor = self
        self.nodes = nodes
        prefix = "/" + "/".join(filter(None, [namespace.strip("/"), "controlled_spatial"]))
        self.outputs = [{"topic": prefix + "/map", "format": "sensor/mapping"}]
        self.mapping_output = {"topic": prefix + "/live", "format": "image/jpeg"}
        self.cache = CloudCache(os.environ.get("S10_MAP_CLOUD_DIR") or
                                Path(spatial.tags_file).parent / "controlled_spatial_clouds")
        self._lock = threading.RLock()
        self._publisher = self._monitor_pub = None
        self._running = self._recording = False
        self._slam_subs = {}
        self._slam_timer = None
        self._maps = []
        self._active = None
        self._generation = 0
        self._session = None
        self._last_sync = 0.
        self._mapping = False
        self._live_mode = "3D"
        self._reset(None)

    def get_tool(self):
        return tool(self.PREFIX, "sensor",
                    "S10 Pro 地图、点位、实时位置与 SLAM 点云预览。仅保存本地显示缓存。",
                    {"type": "object", "properties": {
                        "action": {"type": "string", "enum": [
                            "start", "stop", "info", "refresh", "select_map", "list_maps",
                            "save_cloud", "record_cloud", "stop_record_cloud"]},
                        "map_name": {"type": "string", "description": "选择地图或录制点云的名称"},
                        "overwrite": {"type": "boolean", "description": "允许覆盖同名点云缓存"},
                    }}, topic_out=self.outputs)

    def _reset(self, name, *, pinned=False):
        self._generation += 1
        self._selected = name
        self._pinned = pinned
        self._recording = False
        self._record_interrupted = False
        self._cloud = self._pending = None
        self._last_frame = self._last_error = None
        self._last_pose = None
        self._primary_at = self._next_frame = self._preview_at = 0.
        self._frame_poses = {}

    def start(self):
        if self.nodes is None:
            return
        from std_msgs.msg import UInt8MultiArray
        with self._lock:
            if self._running:
                return
            if self._publisher is None:
                self._publisher = self.nodes.bridge.create_publisher(
                    self.PREFIX, self.outputs[0]["topic"], UInt8MultiArray)
            self.nodes.add_lidar_map_listener(self._on_pointcloud)
            self._running = True
            self._mapping = self.spatial._mapping_before is not None
            self._last_sync = 0.
            self._session = threading.Event()
            if self.nodes.robot is not None:
                self._slam_timer = self.nodes.robot.create_timer(2., self._discover_mapping)
            for work in (self._sync_loop, self._render_loop):
                threading.Thread(target=work, args=(self._session,), daemon=True).start()

    def stop(self):
        with self._lock:
            if not self._running:
                return
            if self._recording and self._cloud:
                self._save()
            self._session.set()
            self._running = False
            self.nodes.remove_lidar_map_listener(self._on_pointcloud)
            self._reset(None)
            self._mapping = False
            if self._slam_timer is not None:
                self.nodes.robot.destroy_timer(self._slam_timer)
                self._slam_timer = None
            for sub in self._slam_subs.values():
                self.nodes.robot.destroy_subscription(sub)
            self._slam_subs.clear()

    def live(self, name, mode="3D"):
        """Called by the control card after a verified transition. No control RPC here."""
        self.start()
        with self._lock:
            if self._recording and self._cloud:
                self._save()
            self._mapping = self.spatial._mapping_before is not None
            self._active = None if self._mapping else name
            self._live_mode = mode
            self._reset(name)
            self._last_sync = 0.

    def live_frame(self):
        """Share immutable live samples only. Never forward a recording or a pinned preview."""
        with self._lock:
            if not self._running or self._recording or self._pinned or not self._cloud:
                return None
            if self._mapping != (self.spatial._mapping_before is not None):
                return None
            if not self._mapping and (not self._active or self._active != self._selected
                                      or time.monotonic() - self._last_sync >= 6
                                      or self._cloud[1]["source"] in ("cached_cloud", "PCD", "PGM")):
                return None
            return self._cloud, self._pose(), self._live_mode if self._mapping else "3D"

    def _discover_mapping(self):
        if not self._running:
            return
        from nav_msgs.msg import Odometry
        from sensor_msgs.msg import PointCloud2
        from rclpy.qos import qos_profile_sensor_data
        for topic, types in self.nodes.robot.get_topic_names_and_types():
            if topic in self._slam_subs:
                continue
            key = topic.lower().split("/")[-1]
            if topic == "/REGIS_ALIGNED_POINTS" and "sensor_msgs/msg/PointCloud2" in types:
                kind = PointCloud2
                def cb(msg, source=topic):
                    self._on_pointcloud(msg, source)
            elif not self._mapping:
                continue
            elif key in ("odometry", "lio_odom", "lio_odometry", "mapping_odom", "laser_odom_to_init", "slam_odom") and "nav_msgs/msg/Odometry" in types:
                kind, cb = Odometry, self._cache_odom
            elif key in ("slam_accumulated_points_map", "slam_aligned_points", "cloud_registered", "laser_cloud_map", "cloud_map", "map_cloud", "lasercloudmap") and "sensor_msgs/msg/PointCloud2" in types:
                kind = PointCloud2
                def cb(msg, source=topic):
                    if getattr(self.spatial, "_mapping_before", None) is not None:
                        self._on_pointcloud(msg, source)
            else:
                continue
            with self._lock:
                if not self._running:
                    return
                self._slam_subs[topic] = self.nodes.robot.create_subscription(
                    kind, topic, cb, qos_profile_sensor_data)

    def _cache_odom(self, msg):
        if getattr(self.spatial, "_mapping_before", None) is None:
            return
        p = msg.pose.pose
        q = p.orientation
        norm = q.x*q.x + q.y*q.y + q.z*q.z + q.w*q.w
        if not 0.98 <= norm <= 1.02:
            return
        yaw = math.atan2(2*(q.w*q.z + q.x*q.y), 1-2*(q.y*q.y + q.z*q.z))
        pose = (p.position.x, p.position.y, yaw)
        if all(math.isfinite(v) for v in pose):
            frame = msg.header.frame_id.lstrip("/")
            with self._lock:
                if self._mapping:
                    self._frame_poses[frame] = (time.monotonic(), frame, pose)

    def _mapping_pose(self, frame):
        sample = self._frame_poses.get((frame or "").lstrip("/"))
        if sample and frame and sample[1] == frame.lstrip("/") and time.monotonic() - sample[0] <= 1:
            return sample[2]
        return None

    def _catalog(self):
        data = self.spatial._map_inventory()
        active = self.spatial._active_map(data)
        remote = self.spatial._valid_maps(data) if data else set()
        caches = set(self.cache.names())
        maps = [{"name": n, "tags": tags_for(self.spatial, n),
                 "native": n in remote, "cached": n in caches}
                for n in sorted(remote | caches, key=lambda n: (n != active, n)) if valid_name(n)]
        return maps, active, data is not None

    def _load(self, name, native):
        try:
            cached = self.cache.load(name)
            if cached:
                return cached
        except (OSError, KeyError, TypeError, ValueError):
            if not native:
                raise ValueError("INVALID_CACHE")
        if not native:
            raise ValueError("CLOUD_UNAVAILABLE")

        def fetch(filename):
            found, data = self.spatial.saved_grid(name, filename)
            if found != name:
                raise ValueError("MAP_MISMATCH")
            return data

        try:
            return pcd_frame(fetch("full_cloud.pcd"), name, MAX_POINTS)
        except (OSError, ValueError, KeyError, TypeError, IndexError, OverflowError):
            return grid_frame(fetch("occ_grid.pgm"), fetch("occ_grid.yaml"), name)

    def _sync(self, force=False):
        with self._lock:
            generation = self._generation
        maps, active, online = self._catalog()
        with self._lock:
            if generation != self._generation:
                return
            if active != self._active:
                self._last_pose = None
            self._maps, self._active = maps, active
            self._last_sync = time.monotonic()
            if not online:
                self._last_error = "MAP_LIST_UNAVAILABLE"
            elif self._last_error == "MAP_LIST_UNAVAILABLE":
                self._last_error = None
            if self._mapping and self.spatial._mapping_before is None:
                # A stopped session may have saved without activation or failed verification.
                self._mapping = False
                self._reset(active)
            if self._mapping:
                self._active = None
                return
            if self._recording:
                if not self._record_interrupted and (not online or self._record_origin != active):
                    self._generation += 1
                    self._record_interrupted = True
                    self._last_error = "RECORD_SOURCE_CHANGED"
                    self._pending = None
                return
            if not self._pinned:
                desired = active or (maps[0]["name"] if maps else None)
                if self._selected != desired:
                    self._reset(desired)
            name = self._selected
            entry = next((m for m in maps if m["name"] == name), None)
            if not entry:
                if online and self._pinned:
                    self._reset(active)
                return
            if not force and (self._cloud or time.monotonic() < self._preview_at):
                return
            self._preview_at = time.monotonic() + 30
            generation = self._generation
        try:
            cloud = self._load(name, entry["native"])
        except Exception:
            with self._lock:
                if generation == self._generation and not self._cloud:
                    self._last_error = "CLOUD_UNAVAILABLE"
            return
        with self._lock:
            if generation == self._generation and (force or self._pinned or not self._cloud):
                self._cloud = cloud
                self._last_error = None

    def _sync_loop(self, done):
        while not done.is_set():
            try:
                if time.monotonic() - self._last_sync >= 5:
                    self._sync()
                with self._lock:
                    if done.is_set():
                        return
                    generation = self._generation
                    name = self._selected
                    check = (name and self._active == name and not self._mapping
                             and not self._recording and time.monotonic() - self._last_sync < 6)
                if check:
                    raw, _ = self.spatial._localization()
                    with self._lock:
                        if generation == self._generation and name == self._active:
                            pose = self.spatial._public_pose(raw) if raw else None
                            self._last_pose = (time.monotonic(), tuple(pose[k] for k in ("x", "y", "yaw"))) if pose else None
            except Exception as exc:
                with self._lock:
                    if done.is_set():
                        return
                    self._last_error = type(exc).__name__
                    self._last_pose = None
            done.wait(.5)

    def _pose(self):
        now = time.monotonic()
        if self._mapping and self._cloud:
            return self._mapping_pose(self._cloud[1]["frame_id"])
        if (self._last_pose and self._selected and self._selected == self._active and not self._recording
                and now - self._last_pose[0] < 1.5 and now - self._last_sync < 6):
            return self._last_pose[1]
        return None

    def _on_pointcloud(self, message, source=None):
        # DDS callbacks only retain the newest sample. No conversion, SSH or disk access here.
        with self._lock:
            now = time.monotonic()
            if not self._running or now < self._next_frame or (self._pinned and not self._recording):
                return
            registered = source == "/REGIS_ALIGNED_POINTS"
            if registered and (self._mapping or not self._active or now - self._last_sync >= 6):
                return
            if source and ((not self._mapping and not registered) or now - self._primary_at < 2):
                return
            # A registered scan from a lost localization can be in the wrong
            # place even when its ROS frame is named "map". Keep the saved map.
            if registered and not self._recording and self._pose() is None:
                return
            if self._recording and (self._record_interrupted or self._record_origin != self._active):
                return
            if not self._mapping and not self._recording and (not self._active or self._selected != self._active):
                return
            header = message.get("header", {}) if isinstance(message, dict) else message.header
            frame = (header.get("frame_id", "") if isinstance(header, dict) else header.frame_id).strip("/")
            if not frame or frame in ("base_link", "base_footprint", "body") or (registered and frame != "map"):
                return
            self._next_frame = now + .3
            self._pending = (message, source)

    def _consume(self):
        with self._lock:
            if not self._pending:
                return
            message, source = self._pending
            self._pending = None
            generation, name, previous = self._generation, self._selected, self._cloud
            accumulate = self._recording or bool(source)
        payload, meta = encode_mapping(message, name, MAX_POINTS)
        if not meta["point_count"]:
            return
        if source:
            meta["source"] = source
        meta["frame_id"] = meta["frame_id"].strip("/")
        cloud = merge_cloud(previous, (payload, meta)) if accumulate else (payload, meta)
        with self._lock:
            if generation != self._generation or not self._running:
                return
            if source == "/REGIS_ALIGNED_POINTS" and not self._recording and self._pose() is None:
                return
            self._cloud = cloud
            self._last_error = None
            if not source:
                self._primary_at = time.monotonic()

    def _render(self):
        from std_msgs.msg import UInt8MultiArray
        with self._lock:
            if not self._running or self._cloud is None:
                return
            generation, mapping = self._generation, self._mapping
            payload, info = self._cloud
            name, maps, pose = self._selected, self._maps, self._pose()
            tags = next((m["tags"] for m in maps if m["name"] == name), []) if not mapping else []
            status = ("recording" if self._recording else "mapping" if mapping else
                      "localized" if pose else "idle")
            metadata = dict(info, maps=maps, tags=tags, map_status=status, point_source=info["source"],
                            local_pcd_available=info["source"] in ("PCD", "cached_cloud"),
                            native_pcd_path=None, robot_active_map=self._active)
        msg = UInt8MultiArray()
        msg.data = array("B", display_frame(payload, metadata, pose))
        jpeg = live_grid(payload, info["point_count"], pose) if mapping else None
        with self._lock:
            if generation != self._generation or not self._running:
                return
            self._publisher.publish(msg)
            self._last_frame = time.monotonic()
            if jpeg:
                self._publish_monitor(jpeg)

    def _publish_monitor(self, jpeg):
        from sensor_msgs.msg import CompressedImage
        if self._monitor_pub is None:
            self._monitor_pub = self.nodes.bridge.create_publisher(
                "controlled_spatial", self.mapping_output["topic"], CompressedImage)
        frame = CompressedImage()
        frame.format, frame.data = "jpeg", jpeg
        self._monitor_pub.publish(frame)

    def _render_loop(self, done):
        while not done.wait(.25):
            try:
                self._consume()
                self._render()
            except Exception as exc:
                with self._lock:
                    if done.is_set():
                        return
                    self._last_error = type(exc).__name__

    def _info(self, state=None):
        with self._lock:
            age = None if self._last_frame is None else time.monotonic() - self._last_frame
            meta = self._cloud[1] if self._cloud else {}
            return {"state": state or ("running" if self._running else "idle"),
                    "topic_out": self.outputs, "active_map": self._selected,
                    "robot_active_map": self._active, "map_count": len(self._maps),
                    "recording": self._recording, "cloud_dir": str(self.cache.root),
                    "point_count": meta.get("point_count", 0), "point_source": meta.get("source"),
                    "pose_available": self._pose() is not None, "frame_id": meta.get("frame_id"),
                    "frame_age_s": age, "waiting_for_cloud": self._running and not self._cloud,
                    "startup_error": None if self.nodes else "ROS_UNAVAILABLE", "error": self._last_error}

    def _save(self):
        with self._lock:
            if not self._cloud or not valid_name(self._selected):
                return {"saved": False, "error": "NO_CLOUD"}
            try:
                self.cache.save(self._selected, self._cloud, not self._recording or self._overwrite)
            except (ValueError, OSError) as exc:
                return {"saved": False, "error": type(exc).__name__}
            self._overwrite = True
            return {"saved": True, "cloud_path": str(self.cache.path(self._selected))}

    def dispatch(self, action, args):
        if action == "info":
            return self._info()
        if action == "stop":
            self.stop()
            return self._info("idle")
        if action == "list_maps":
            maps, active, online = self._catalog()
            return {**self._info(), "maps": maps, "map_count": len(maps),
                    "active_map": self._selected or active, "robot_active_map": active,
                    "inventory_available": online}
        if action == "save_cloud":
            result = self._save()
            return {**self._info("saved" if result["saved"] else "ready"), **result}
        if action == "stop_record_cloud":
            with self._lock:
                result = self._save() if self._recording else {"saved": False}
                was_recording = self._recording
                if was_recording:
                    self._generation += 1
                    self._recording = False
                    self._pending = None
                    self._last_sync = 0.
                return {"status": "stopped", "map_name": self._selected,
                        "was_recording": was_recording, **result}
        if action not in (self.PREFIX, "start", "refresh", "select_map", "record_cloud"):
            return {"error": "INVALID_ACTION"}
        if self.nodes is None:
            return {"error": "ROS_UNAVAILABLE", "state": "degraded"}
        if action in (self.PREFIX, "start", "refresh"):
            self.start()
            if action == "refresh":
                self._sync(force=True)
            return self._info("ready")
        name = args.get("map_name")
        if not valid_name(name):
            return {"error": "INVALID_MAP_NAME"}
        overwrite = args.get("overwrite", True)
        if isinstance(overwrite, str) and overwrite.lower() in ("true", "false"):
            overwrite = overwrite.lower() == "true"
        if action == "record_cloud" and not isinstance(overwrite, bool):
            return {"error": "INVALID_OVERWRITE"}
        self.start()
        with self._lock:
            if self._recording or self._mapping or self.spatial._mapping_before is not None:
                return {"error": "RECORDING_OR_MAPPING_ACTIVE"}
            generation = self._generation
        maps, active, online = self._catalog()
        entry = next((m for m in maps if m["name"] == name), None)
        if action == "select_map":
            if not entry:
                return {"error": "MAP_NOT_FOUND" if online else "MAP_UNAVAILABLE"}
            try:
                cloud = self._load(name, entry["native"])
            except Exception:
                if name != active:
                    return {"error": "CLOUD_UNAVAILABLE"}
                cloud = None
        else:
            if not online:
                return {"error": "MAP_UNAVAILABLE"}
            if entry and entry["native"] and name != active:
                return {"error": "MAP_NOT_ACTIVE"}
            if not overwrite and self.cache.path(name).exists():
                return {"error": "CACHE_EXISTS"}
        with self._lock:
            if generation != self._generation or not self._running or self.spatial._mapping_before is not None:
                return {"error": "SELECTION_CHANGED"}
            self._maps, self._active = maps, active
            self._reset(name, pinned=True)
            self._last_sync = time.monotonic()
            if action == "select_map":
                self._cloud = cloud
                self._pinned = cloud is not None
                return {**self._info("selected"), "selected_map": name}
            self._recording, self._record_origin, self._overwrite = True, active, overwrite
            return {"status": "recording", "map_name": name, "cloud_path": str(self.cache.path(name))}
