"""Live S10 accumulated point-cloud map for the canvas mapping renderer."""

from __future__ import annotations

import json
import math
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
    return (struct.pack("<fffBI", x, y, -yaw, 7, count) + points
            + struct.pack("<I", len(raw)) + raw)


def live_grid(payload, count, pose):
    """Render measured floor and obstacle samples, leaving unseen cells gray."""
    import io
    import math
    import numpy as np
    from PIL import Image, ImageDraw

    xyz = np.frombuffer(payload, dtype="<f4", offset=17, count=count * 3).reshape(-1, 3)
    xyz = xyz[np.isfinite(xyz).all(axis=1)]
    size = 800
    grid = np.full((size, size), 128, dtype=np.uint8)
    valid = pose is not None and all(math.isfinite(v) for v in pose)
    center = np.array(pose[:2] if valid else (0, 0))
    marker = np.array([size / 2, size / 2])
    if len(xyz):
        floor = np.percentile(xyz[:, 2], 5)
        low, high = np.percentile(xyz[:, :2], (1, 99), axis=0)
        if valid:
            low = np.minimum(low, center)
            high = np.maximum(high, center)
        mid = (low + high) / 2
        scale = size * 0.84 / max(5., float(max(high - low)))
        factor = np.array([scale, -scale])
        marker = (center - mid) * factor + size / 2
        pixels = np.rint((xyz[:, :2] - mid) * factor + size / 2)
        mask = ((pixels >= 0) & (pixels < size)).all(axis=1)
        x, y = pixels[mask].astype(int).T
        heights = xyz[mask, 2] - floor
        for keep, value in ((heights < 0.15, 255), ((heights >= 0.15) & (heights < 1.8), 0)):
            grid[y[keep], x[keep]] = value
    image = Image.fromarray(grid).convert("RGB")
    if valid:
        angle = pose[2]
        vertices = [(marker[0] + r * math.cos(angle + a), marker[1] - r * math.sin(angle + a))
                    for r, a in ((13, 0), (9, 2.45), (9, -2.45))]
        ImageDraw.Draw(image).polygon(vertices, fill="#22c55e", outline="#095632")
    out = io.BytesIO()
    image.save(out, "JPEG", quality=93)
    return out.getvalue()


def pcd_frame(data, name, limit):
    import io
    import numpy as np
    stream = io.BytesIO(data)
    header = {}
    for _ in range(64):
        row = stream.readline(1024).decode("ascii").split()
        if row:
            header[row[0]] = row[1:]
            if row[0] == "DATA":
                break
    if (header.get("DATA") != ["binary"] or header.get("FIELDS", [])[:3] != ["x", "y", "z"]
            or header.get("TYPE", [])[:3] != ["F"] * 3 or header.get("SIZE", [])[:3] != ["4"] * 3):
        raise ValueError("Unsupported PCD layout")
    stride = sum(map(int, header["SIZE"]))
    count = int(header["POINTS"][0])
    if stride < 12 or count < 1 or stream.tell() + stride * count != len(data):
        raise ValueError("Invalid PCD size")
    xyz = np.ndarray((count, 3), dtype="<f4", buffer=data, offset=stream.tell(), strides=(stride, 4))
    xyz = xyz[::max(1, math.ceil(count / limit))]
    xyz = xyz[np.isfinite(xyz).all(axis=1)]
    if not len(xyz):
        raise ValueError("Empty PCD")
    return bytes(17) + xyz.tobytes(), dict(version=3, source="PCD", frame_id="map",
                                         point_count=len(xyz), map_name=name)


def overlay(data, config, pose):
    import io
    from PIL import Image, ImageDraw
    with Image.open(io.BytesIO(data)) as image:
        im = image.convert("RGB")
    x, y, theta = config["origin"]
    v = complex(pose[0]-x, pose[1]-y) * complex(math.cos(theta), -math.sin(theta)) / config["resolution"]
    if not (0 <= v.real < im.width and 0 <= v.imag < im.height):
        raise ValueError("Pose outside grid")
    yaw = pose[2] - theta
    draw = ImageDraw.Draw(im)
    draw.polygon([(v.real+r*math.cos(yaw+a), im.height-1-v.imag-r*math.sin(yaw+a))
                  for r, a in ((13, 0), (9, 2.45), (9, -2.45))], fill="#22c55e", outline="#064832")
    im.thumbnail((1280, 1280))
    out = io.BytesIO()
    im.save(out, "JPEG", quality=95)
    return out.getvalue()


def saved_preview(data):
    from deep_robotics.s10_pro.map_view import grid_jpeg
    return grid_jpeg(data)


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
        self._image_output = {"topic": topic + "/grid", "format": "image/jpeg"}
        self.outputs.append(self._image_output)
        self.mapping_output = {"topic": topic.rsplit("/", 1)[0] + "/controlled_spatial/live",
                               "format": "image/jpeg"}
        self._monitor_pub = None
        self._image_publisher = None
        self._publisher = None
        self._slam_pose = None
        self._frame_poses = {}
        self._slam_subs = {}
        self._slam_timer = None
        self._generation = 0
        self._reset_display()

    def _reset_display(self):
        self._generation += 1
        if getattr(self, "_preview", None):
            self._preview.set()
        self._preview = None
        self._track = False
        self._next_frame = 0.0
        self._slam_pose = None
        self._frame_poses = {}
        self._pose_valid = False
        self._primary_at = None
        self._source = None
        self._published_at = None
        self._last_frame = None
        self._last_points = 0
        self._last_error = None

    def get_tool(self):
        schema = action_schema({
            "list_maps": ([], "List saved S10 maps."),
            "show_robot": ([], "Show robot on the selected map when localized."),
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

    def _discover_mapping(self):
        if not self._running or getattr(self.spatial, "_mapping_before", None) is None:
            return
        from nav_msgs.msg import Odometry
        from sensor_msgs.msg import PointCloud2
        from rclpy.qos import qos_profile_sensor_data
        for topic, types in self.nodes.robot.get_topic_names_and_types():
            if topic in self._slam_subs:
                continue
            key = topic.lower().split("/")[-1]
            if key in ("odometry", "lio_odom", "lio_odometry", "mapping_odom", "laser_odom_to_init", "slam_odom") and "nav_msgs/msg/Odometry" in types:
                kind, cb = Odometry, self._cache_odom
            elif key in ("slam_accumulated_points_map", "slam_aligned_points", "cloud_registered", "laser_cloud_map", "cloud_map", "map_cloud", "lasercloudmap") and "sensor_msgs/msg/PointCloud2" in types:
                kind = PointCloud2
                def cb(msg, source=topic):
                    if getattr(self.spatial, "_mapping_before", None) is not None:
                        self._on_pointcloud(msg, source)
            else:
                continue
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
            self._slam_pose = (time.monotonic(), msg.header.frame_id.lstrip("/"), pose)
            self._frame_poses[self._slam_pose[1]] = self._slam_pose

    def _mapping_pose(self, frame):
        sample = self._frame_poses.get((frame or "").lstrip("/"))
        if sample and frame and sample[1] == frame.lstrip("/") and time.monotonic() - sample[0] <= 1:
            return sample[2]
        return None

    def live(self, name, mode):
        self.start()
        with self._lock:
            self._reset_display()
            self._mode = mode
            self._selected_map = name
        if getattr(self.spatial, "_mapping_before", None) is not None and self._slam_timer is None:
            self._slam_timer = self.nodes.robot.create_timer(2.0, self._discover_mapping)

    def dispatch(self, action, args):
        if action == "show_robot":
            with self._lock:
                selected = self._selected_map
                mode = self._mode
                generation = self._generation
            mapping = getattr(self.spatial, "_mapping_before", None) is not None
            if not mapping:
                active = self.spatial.dispatch("list_maps", {}).get("active_map")
                if not active or (selected and selected != active):
                    return {**self._info(), "ok": False, "code": "MAP_NOT_ACTIVE",
                            "active_map": active, "pose_available": False,
                            "error": "Load the selected map with controlled_spatial.load_map to locate the robot."}
                if not selected:
                    self.live(active, mode)
                else:
                    with self._lock:
                        if self._preview and generation == self._generation:
                            self._track = True
                    pose = self.spatial.dispatch("get_pose", {})
                    if not pose.get("ok"):
                        return {**self._info(), "ok": False, "pose_available": False,
                                "code": pose.get("code", "POSE_UNAVAILABLE"),
                                "error": pose.get("error", "Waiting for localization")}
                    with self._lock:
                        if self._generation != generation:
                            return {"ok": False, "code": "SELECTION_CHANGED"}
                        self._track = True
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
            if mode == "3D":
                try:
                    _, data = self.spatial.saved_grid(name, "full_cloud.pcd")
                    preview = pcd_frame(data, name, self.MAX_POINTS)
                except (ValueError, OSError, KeyError, IndexError, TypeError) as exc:
                    if not active:
                        return {"ok": False, "code": "CLOUD_UNAVAILABLE", "error": str(exc)}
                    self.live(name, mode)
                    return {"ok": True, "selected_map": name, "source_warning": str(exc), **self._info()}
            else:
                try:
                    actual, data = self.spatial.saved_grid(name)
                    if actual != name:
                        raise ValueError("MAP_MISMATCH")
                    preview = (saved_preview(data), data)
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
                    from sensor_msgs.msg import CompressedImage
                    if self._image_publisher is None:
                        self._image_publisher = self.nodes.bridge.create_publisher(
                            self.PREFIX, self._image_output["topic"], CompressedImage)
                    self._mode = mode
                    self._preview = threading.Event()
                    self._last_points = 0
                    self._last_frame = "preview"
                    threading.Thread(target=self._repeat_preview,
                                     args=(self._preview, preview, mode, name), daemon=True).start()
            return {"ok": True, "selected_map": name, **self._info()}
        return {"ok": False, "code": "INVALID_ACTION", "error": f"unknown action: {action}"}

    def _info(self):
        with self._lock:
            age = None if self._published_at is None else time.monotonic() - self._published_at
            return {"source": self._source, "pose_available": self._pose_valid and age is not None and age < 2,
                    "mapping_topics": list(self._slam_subs),
                    "view_mode": self._mode, "frame_age_s": age, "waiting_for_cloud": self._running and age is None,
                    "state": "running" if self._running else "stopped",
                    "map_name": self._selected_map, "point_count": self._last_points,
                    "frame_id": self._last_frame, "error": self._last_error,
                    "topic_out": [self.outputs[1 if self._mode == "2D" else 0]]}

    def _repeat_preview(self, cancel, payload, mode, name):
        import yaml
        from sensor_msgs.msg import CompressedImage
        from std_msgs.msg import UInt8MultiArray
        config = None
        # show_robot verifies the active map before enabling tracking.
        # Refresh it outside the frame loop so SSH cannot stall the 3D stream.
        def verify_active():
            while not cancel.wait(2):
                if not self._track:
                    continue
                try:
                    active = self.spatial._active_map(self.spatial._map_inventory())
                except Exception:
                    active = None
                if active != name:
                    with self._lock:
                        if self._preview is cancel:
                            self._track = False
                            self._pose_valid = False
                    continue

        if mode == "3D":
            threading.Thread(target=verify_active, daemon=True).start()
        while not cancel.is_set():
            started = time.monotonic()
            pose = None
            error = None
            jpeg = payload[0]
            if self._track:
                try:
                    if mode == "2D" and config is None:
                        config = yaml.safe_load(self.spatial.saved_grid(name, "occ_grid.yaml")[1])
                    if mode == "2D" and self.spatial._active_map(self.spatial._map_inventory()) != name:
                        raise ValueError("MAP_NOT_ACTIVE")
                    raw = self.spatial.dispatch("get_pose", {})
                    if not raw.get("ok"):
                        raise ValueError(raw.get("code", "POSE_UNAVAILABLE"))
                    pose = tuple(float(raw["pose"][k]) for k in ("x", "y", "yaw"))
                    if mode == "2D":
                        jpeg = overlay(payload[1], config, pose)
                except Exception as exc:
                    pose, error = None, str(exc)
            if mode == "2D":
                msg = CompressedImage()
                msg.format, msg.data = "jpeg", jpeg
                pub = self._image_publisher
            else:
                msg = UInt8MultiArray()
                msg.data = list(display_frame(payload[0], payload[1], mode, pose))
                pub = self._publisher
            with self._lock:
                if cancel is not self._preview or not self._running:
                    return
                try:
                    pub.publish(msg)
                    self._published_at = time.monotonic()
                    self._source = "PGM" if mode == "2D" else "PCD"
                    self._last_points = 0 if mode == "2D" else payload[1]["point_count"]
                    self._pose_valid = pose is not None
                    self._last_error = error
                except Exception as exc:
                    self._last_error = str(exc)
            period = 0.25 if mode == "3D" and self._track else 1.0
            cancel.wait(max(0.02, period - (time.monotonic() - started)))

    def _publish_monitor(self, jpeg):
        from sensor_msgs.msg import CompressedImage
        if self._monitor_pub is None:
            self._monitor_pub = self.nodes.bridge.create_publisher(
                "controlled_spatial", self.mapping_output["topic"], CompressedImage)
        frame = CompressedImage()
        frame.format, frame.data = "jpeg", jpeg
        self._monitor_pub.publish(frame)

    def _on_pointcloud(self, message, source=None):
        with self._lock:
            now = time.monotonic()
            if not self._running or self._preview or now < self._next_frame:
                return
            if source and self._primary_at and now - self._primary_at < 2:
                return
            frame = getattr(getattr(message, "header", None), "frame_id", "")
            if source and frame.strip("/") == "base_link":
                return
            self._next_frame = now + 0.35
            generation = self._generation
            mode = self._mode
            map_name = self._selected_map
        try:
            payload, metadata = encode_mapping(message, map_name, self.MAX_POINTS)
            if source and metadata.get("frame_id", "").strip("/") == "base_link":
                return
            pose = None
            if len(payload) >= 21:
                pose = None
                if source:
                    metadata["source"] = source
                if getattr(self.spatial, "_mapping_before", None) is not None:
                    pose = self._mapping_pose(metadata["frame_id"])
                else:
                    try:
                        raw = self.spatial.dispatch("get_pose", {})
                        candidate = raw.get("pose", raw)
                        if raw.get("ok", True) and isinstance(candidate, dict):
                            pose = tuple(float(candidate[k]) for k in ("x", "y", "yaw"))
                    except Exception:
                        pose = None
                if mode == "2D":
                    jpeg = live_grid(payload, metadata["point_count"], pose)
                else:
                    payload = display_frame(payload, metadata, mode, pose)
            from std_msgs.msg import UInt8MultiArray
            output = UInt8MultiArray()
            output.data = list(payload)
            with self._lock:
                if generation != self._generation:
                    return
                if mode == "2D":
                    from sensor_msgs.msg import CompressedImage
                    if self._image_publisher is None:
                        self._image_publisher = self.nodes.bridge.create_publisher(
                            self.PREFIX, self._image_output["topic"], CompressedImage)
                    frame = CompressedImage()
                    frame.format, frame.data = "jpeg", jpeg
                    self._image_publisher.publish(frame)
                else:
                    self._publisher.publish(output)
                if getattr(self.spatial, "_mapping_before", None) is not None:
                    self._publish_monitor(jpeg if mode == "2D" else
                                          live_grid(payload, metadata["point_count"], pose))
                self._published_at = time.monotonic()
                self._pose_valid = pose is not None
                self._source = source or "/ACCUMULATED_POINTS_MAP"
                if not source:
                    self._primary_at = self._published_at
                self._last_points = metadata["point_count"]
                self._last_frame = metadata["frame_id"]
                self._last_error = None
        except Exception as exc:
            with self._lock:
                if generation == self._generation:
                    self._last_error = str(exc)
