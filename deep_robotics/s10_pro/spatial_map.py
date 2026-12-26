"""S10 2D/3D viewer and map conversion shared with the G1-compatible sensor."""

from __future__ import annotations

import hashlib
import io
import json
import math
import os
from pathlib import Path
import struct
import tempfile
import threading
import time

from common.vendor_runtime import action_schema, tool

from deep_robotics.s10_pro.pointcloud import convert_pointcloud

MAX_POINTS = 80000
DISPLAY_LIMIT = 16000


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


def display_frame(payload, metadata, pose):
    """Only display points in this packet. Never include overlays in a saved cloud."""
    import numpy as np
    xyz = np.frombuffer(payload, dtype="<f4", offset=17, count=metadata["point_count"] * 3).reshape(-1, 3)
    markers = []
    for t in metadata.get("tags", [])[:64]:
        x, y, yaw = t["x"], t["y"], t["yaw"]
        for i in range(32):
            a = i * math.pi / 16
            markers.append((x + .18*math.cos(a), y + .18*math.sin(a), .1))
            markers.append((x, y, .05*i))
            markers.append((x + .025*i*math.cos(yaw), y + .025*i*math.sin(yaw), .5))
    # Keep the stock renderer's initial bounding sphere valid when changing maps.
    guards = [(x, y, -.02) for x in (-300., 0., 300.) for y in (-300., 0., 300.) if x or y]
    limit = DISPLAY_LIMIT - len(markers) - len(guards)
    if len(xyz) > limit:
        xyz = xyz[np.linspace(0, len(xyz)-1, limit, dtype=int)]
    valid = pose is not None and all(math.isfinite(v) for v in pose)
    x, y, yaw = pose if valid else (0., 0., 0.)
    robot = dict(x=x, y=y, yaw=yaw, pose_available=valid)
    data = dict(metadata, active_map=metadata.get("map_name"), robot=robot, pose_available=valid,
                map_points=metadata["point_count"], tag_overlay_points=len(markers),
                view_guard_points=len(guards))
    raw = json.dumps(data, ensure_ascii=False, allow_nan=False, separators=(",", ":")).encode()
    count = len(xyz) + len(markers) + len(guards)
    return (struct.pack("<fffBI", x, y, -yaw, 7, count) + xyz.tobytes()
            + np.asarray(markers + guards, dtype="<f4").tobytes()
            + struct.pack("<I", len(raw)) + raw)


def live_grid(payload, count, pose):
    """Render measured floor and obstacle samples, leaving unseen cells gray."""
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
    counts = list(map(int, header.get("COUNT", ["1"] * len(header["SIZE"]))))
    sizes = list(map(int, header["SIZE"]))
    if counts[:3] != [1, 1, 1] or len(counts) != len(sizes) or min(sizes + counts) <= 0:
        raise ValueError("Invalid PCD fields")
    stride = sum(n * size for n, size in zip(counts, sizes))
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


def grid_frame(data, config, name, limit=MAX_POINTS):
    """Project occupied cell centres using the saved S10 origin and rotation."""
    import numpy as np
    import yaml
    from PIL import Image

    spec = yaml.safe_load(config)
    x, y, theta = map(float, spec["origin"])
    res = float(spec["resolution"])
    if res <= 0 or not all(map(math.isfinite, (x, y, theta, res))):
        raise ValueError("Invalid grid origin or resolution")
    with Image.open(io.BytesIO(data), formats=["PPM"]) as im:
        if im.mode != "L" or im.width * im.height > 16 * 1024 * 1024:
            raise ValueError("Invalid occupancy grid")
        pixels = np.asarray(im)
        threshold = float(spec.get("occupied_thresh", .65))
        occupied = pixels > 255 * threshold if spec.get("negate") else pixels < 255 * (1 - threshold)
        rows, cols = np.nonzero(occupied)
    if not len(rows):
        raise ValueError("No occupied cells")
    step = max(1, math.ceil(len(rows) / limit))
    dx = (cols[::step] + .5) * res
    dy = (pixels.shape[0] - rows[::step] - .5) * res
    xyz = np.column_stack((x + dx*math.cos(theta) - dy*math.sin(theta),
                           y + dx*math.sin(theta) + dy*math.cos(theta), np.zeros_like(dx))).astype("<f4")
    if not np.isfinite(xyz).all():
        raise ValueError("Invalid grid coordinates")
    return bytes(17) + xyz.tobytes(), dict(version=3, source="PGM", frame_id="map",
                                         point_count=len(xyz), map_name=name)


def merge_cloud(previous, current):
    """Combine partial registered frames without growing the buffer indefinitely."""
    import numpy as np
    if previous is None:
        return current
    payload, meta = current
    if previous[1]["frame_id"] != meta["frame_id"] or previous[1]["map_name"] != meta["map_name"]:
        raise ValueError("CLOUD_FRAME_MISMATCH")
    parts = [np.frombuffer(buf, dtype="<f4", offset=17, count=3*m["point_count"]).reshape(-1, 3)
             for buf, m in (previous, current)]
    pts = np.concatenate(parts)
    _, idx = np.unique(np.floor(pts / .06), axis=0, return_index=True)
    if len(idx) > MAX_POINTS:
        idx = idx[np.linspace(0, len(idx)-1, MAX_POINTS, dtype=int)]
    return bytes(17) + pts[idx].astype("<f4", copy=False).tobytes(), dict(meta, point_count=len(idx))


class CloudCache:
    """One atomic file per recording. The body contains only little-endian XYZ."""

    def __init__(self, root):
        self.root = Path(root)

    def path(self, name):
        return self.root / (hashlib.sha256(name.encode()).hexdigest() + ".xyz")

    def names(self):
        for path in self.root.glob("*.xyz"):
            try:
                if path.is_symlink() or not path.is_file():
                    continue
                with path.open("rb") as handle:
                    name = json.loads(handle.readline(1024))["name"]
                    if isinstance(name, str) and path == self.path(name):
                        yield name
            except (OSError, KeyError, TypeError, ValueError):
                continue

    def save(self, name, cloud, overwrite):
        payload, meta = cloud
        count = meta["point_count"]
        if not 0 < count <= MAX_POINTS or meta["map_name"] != name:
            raise ValueError("NO_CLOUD")
        body = payload[17:17 + count*12]
        if len(body) != count*12:
            raise ValueError("INVALID_CLOUD")
        self.root.mkdir(parents=True, exist_ok=True)
        target = self.path(name)
        header = json.dumps({"name": name, "frame": meta["frame_id"][:128]}, ensure_ascii=False).encode()
        with tempfile.NamedTemporaryFile(dir=self.root, delete=False) as file:
            tmp = Path(file.name)
            try:
                file.write(header + b"\n" + body)
                file.close()
                if overwrite:
                    os.replace(tmp, target)
                else:
                    os.link(tmp, target)
            finally:
                file.close()
                tmp.unlink(missing_ok=True)

    def load(self, name):
        import numpy as np
        path = self.path(name)
        if path.is_symlink() or not path.is_file():
            return None
        with path.open("rb") as file:
            info = json.loads(file.readline(1024))
            body = file.read(MAX_POINTS*12 + 1)
        if (info["name"] != name or not isinstance(info["frame"], str) or not body
                or len(body) % 12 or not np.isfinite(np.frombuffer(body, dtype="<f4")).all()):
            raise ValueError("INVALID_CACHE")
        return bytes(17) + body, dict(version=3, source="cached_cloud", frame_id=info["frame"],
                                      point_count=len(body)//12, map_name=name)


def grid_jpeg(data, pose=None, config=None):
    """Render the native occupancy raster, preserving unknown cells and map orientation."""
    from PIL import Image, ImageDraw

    with Image.open(io.BytesIO(data), formats=["PPM"]) as image:
        if image.mode != "L" or image.width * image.height > 16 * 1024 * 1024:
            raise ValueError("INVALID_GRID")
        width, height = image.size
        image.thumbnail((1280, 1280), Image.Resampling.NEAREST)
        if pose is not None:
            x, y, theta = map(float, config["origin"])
            res = float(config["resolution"])
            if res <= 0 or not all(map(math.isfinite, (x, y, theta, res, *pose))):
                raise ValueError("INVALID_TRANSFORM")
            v = complex(pose[0] - x, pose[1] - y) * complex(math.cos(theta), -math.sin(theta)) / res
            if not (0 <= v.real < width and 0 <= v.imag < height):
                raise ValueError("POSE_OUTSIDE_GRID")
            image = image.convert("RGB")
            cx, cy = v.real * image.width / width, (height - v.imag) * image.height / height
            angle = pose[2] - theta
            vertices = [(cx + r*math.cos(angle+a), cy - r*math.sin(angle+a))
                        for r, a in ((13, 0), (9, 2.45), (9, -2.45))]
            ImageDraw.Draw(image).polygon(vertices, fill="#22c55e", outline="#064832")
        out = io.BytesIO()
        image.save(out, "JPEG", quality=93)
        return out.getvalue()


class S10SpatialMap:
    """Independent saved-map selection. Only the sensor owns SLAM and the live monitor."""

    PREFIX = "spatial_map"

    def __init__(self, spatial, namespace, nodes, sensor):
        self.spatial, self.nodes, self.sensor = spatial, nodes, sensor
        topic = "/" + "/".join(filter(None, (namespace.strip("/"), self.PREFIX)))
        self.outputs = [{"topic": topic, "format": "sensor/mapping"},
                        {"topic": topic + "/grid", "format": "image/jpeg"}]
        self._lock = threading.RLock()
        self._publishers = {}
        self._session = None
        self._generation = 0
        self._reset()

    def get_tool(self):
        schema = action_schema({
            "list_maps": ([], "List saved S10 maps."),
            "show_robot": ([], "Show the robot on the active map when localized."),
            "select_map": (["map_name", "view_mode"], "Preview a saved grid or point cloud."),
        }, {"map_name": {"type": "string"},
            "view_mode": {"type": "string", "enum": ["2D", "3D"],
                          "description": "2D occupancy grid or 3D point cloud"}})
        return tool(self.PREFIX, "actuator", "S10 2D / 3D map", schema, topic_out=self.outputs)

    def _reset(self, name=None, mode="3D", preview=None):
        self._generation += 1
        self._name, self._mode, self._preview = name, mode, preview
        self._tracking = self._pose_valid = False
        self._config = self._published = self._error = self._source = None
        self._count = 0
        self._frame = "preview" if preview else None

    def start(self):
        with self._lock:
            if self.nodes is not None and self._session is None:
                self._session = threading.Event()
                threading.Thread(target=self._loop, args=(self._session,), daemon=True).start()

    def stop(self):
        with self._lock:
            if self._session is not None:
                self._session.set()
                self._session = None
            self._reset()

    def _info(self):
        with self._lock:
            age = time.monotonic() - self._published if self._published is not None else None
            return {"state": "running" if self._session else "stopped", "map_name": self._name,
                    "view_mode": self._mode, "source": self._source, "point_count": self._count,
                    "frame_id": self._frame, "frame_age_s": age, "error": self._error,
                    "waiting_for_cloud": self._session is not None and age is None,
                    "pose_available": self._pose_valid and age is not None and age < 2,
                    "topic_out": [self.outputs[1 if self._mode == "2D" else 0]]}

    def _read(self, name, filename):
        actual, data = self.spatial.saved_grid(name, filename)
        if actual != name:
            raise ValueError("MAP_MISMATCH")
        return data

    def _select(self, name, mode, generation):
        if mode not in ("2D", "3D"):
            return {"ok": False, "code": "INVALID_ARGUMENT"}
        try:
            if mode == "2D":
                data = self._read(name, "occ_grid.pgm")
                preview = (data, grid_jpeg(data))
            else:
                preview = pcd_frame(self._read(name, "full_cloud.pcd"), name, MAX_POINTS)
        except (OSError, ValueError, KeyError, IndexError, TypeError, OverflowError, SyntaxError):
            return {"ok": False, "code": "GRID_UNAVAILABLE" if mode == "2D" else "CLOUD_UNAVAILABLE"}
        with self._lock:
            if generation != self._generation:
                return {"ok": False, "code": "SELECTION_CHANGED"}
            self._reset(name, mode, preview)
            self.start()
            return {"ok": True, "selected_map": name, **self._info()}

    def _pose(self, name):
        result = self.spatial.dispatch("get_pose", {})
        if not result.get("ok"):
            raise ValueError(result.get("code", "POSE_UNAVAILABLE"))
        if result.get("map") != name:
            raise ValueError("MAP_NOT_ACTIVE")
        pose = tuple(float(result["pose"][k]) for k in ("x", "y", "yaw"))
        if not all(map(math.isfinite, pose)):
            raise ValueError("POSE_UNAVAILABLE")
        return pose

    def dispatch(self, action, args):
        if action == "list_maps":
            return self.spatial.dispatch("list_maps", {})
        if action in (self.PREFIX, "start", "refresh"):
            self.start()
            return self._info()
        if action == "stop":
            self.stop()
            return self._info()
        if action == "info":
            return self._info()
        if action not in ("select_map", "show_robot"):
            return {"ok": False, "code": "INVALID_ACTION"}
        if self.nodes is None:
            return {"ok": False, "code": "ROS_UNAVAILABLE"}
        with self._lock:
            generation = self._generation
            selected = self._name if self._preview else None
            mode = self._mode
            if action == "show_robot" and self.spatial._mapping_before is not None:
                self._reset()
                self.start()
                return self._info()
        inventory = self.spatial.dispatch("list_maps", {})
        active = inventory.get("active_map")
        if action == "select_map":
            name = args.get("map_name")
            if not isinstance(name, str) or not name or not any(
                    isinstance(m, dict) and m.get("name") == name for m in inventory.get("maps", [])):
                return {"ok": False, "code": "NOT_FOUND"}
            return self._select(name, args.get("view_mode") or ("3D" if name == active else "2D"), generation)
        if not active or (selected and selected != active):
            return {**self._info(), "ok": False, "code": "MAP_NOT_ACTIVE",
                    "active_map": active, "pose_available": False}
        if not selected:
            result = self._select(active, mode, generation)
            if not result["ok"]:
                return result
            generation += 1
        try:
            self._pose(active)
            config = None
            if mode == "2D":
                import yaml
                config = yaml.safe_load(self._read(active, "occ_grid.yaml"))
        except (ValueError, OSError, TypeError, KeyError) as exc:
            return {**self._info(), "ok": False, "pose_available": False, "code": str(exc)}
        with self._lock:
            if generation != self._generation:
                return {"ok": False, "code": "SELECTION_CHANGED"}
            self._generation += 1
            self._tracking, self._config = True, config
            return {"ok": True, **self._info()}

    def _render(self):
        with self._lock:
            generation, preview, mode = self._generation, self._preview, self._mode
            name, tracking, config = self._name, self._tracking, self._config
        pose = error = None
        if preview is None:
            sample = self.sensor.live_frame()
            if not sample:
                return
            preview, pose, mode = sample
            name = preview[1]["map_name"]
        elif tracking:
            try:
                pose = self._pose(name)
            except (ValueError, KeyError, TypeError) as exc:
                error = str(exc)
        if mode == "2D":
            from sensor_msgs.msg import CompressedImage
            msg = CompressedImage()
            msg.format = "jpeg"
            if self._preview is None:
                msg.data = live_grid(preview[0], preview[1]["point_count"], pose)
            else:
                msg.data = preview[1]
                if pose is not None:
                    try:
                        msg.data = grid_jpeg(preview[0], pose, config)
                    except (ValueError, TypeError, KeyError) as exc:
                        pose, error = None, str(exc)
        else:
            from array import array
            from std_msgs.msg import UInt8MultiArray
            msg = UInt8MultiArray()
            msg.data = array("B", display_frame(preview[0], dict(preview[1], view_mode=mode), pose))
        with self._lock:
            if generation != self._generation or self._session is None:
                return
            if mode not in self._publishers:
                out = self.outputs[1 if mode == "2D" else 0]
                self._publishers[mode] = self.nodes.bridge.create_publisher(self.PREFIX, out["topic"], type(msg))
            self._publishers[mode].publish(msg)
            self._published, self._error = time.monotonic(), error
            self._name, self._mode, self._pose_valid = name, mode, pose is not None
            if self._preview is None:
                self._frame = preview[1]["frame_id"]
            if self._preview and mode == "2D":
                self._source, self._count = "PGM", 0
            else:
                self._source, self._count = preview[1]["source"], preview[1]["point_count"]

    def _loop(self, done):
        while not done.wait(.25 if self._preview is None else 1.):
            try:
                self._render()
            except Exception as exc:
                with self._lock:
                    if not done.is_set():
                        self._error, self._pose_valid = type(exc).__name__, False
