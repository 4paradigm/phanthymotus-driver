"""Bounded S10 map conversion, G1-compatible rendering and local preview storage."""

from __future__ import annotations

import hashlib
import io
import json
import math
import os
from pathlib import Path
import struct
import tempfile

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
