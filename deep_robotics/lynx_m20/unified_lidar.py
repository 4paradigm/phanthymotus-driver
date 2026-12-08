"""Unified raw LiDAR sensor; never substitutes a fused/map cloud for raw lanes."""
from __future__ import annotations
import math
import struct
import threading

from common.vendor_runtime import action_schema, tool
from optional_stream import StreamCard, header, imu_sample


def cloud_sample(msg):
    """Bounded XYZ preview in the existing Canvas sensor/pointcloud format."""
    fields = {f.name: f for f in msg.fields}
    offsets = []
    for axis in "xyz":
        f = fields.get(axis)
        if f is None or f.datatype != 7 or f.count != 1 or f.offset < 0 or f.offset + 4 > msg.point_step:
            raise ValueError("unsupported XYZ layout")
        offsets.append(f.offset)
    w, h, ps, rs = msg.width, msg.height, msg.point_step, msg.row_step
    if min(w, h, ps) <= 0 or w*h > 2000000 or rs < w*ps or len(msg.data) < (h-1)*rs+w*ps:
        raise ValueError("invalid cloud layout")
    raw = bytes(msg.data)
    endian = ">" if msg.is_bigendian else "<"
    out = bytearray()
    n = 0
    stride = max(1, math.ceil(w*h/50000))
    for i in range(0, w*h, stride):
        base = (i//w)*rs + (i%w)*ps
        x, y, z = (struct.unpack_from(endian+"f", raw, base+o)[0] for o in offsets)
        if all(math.isfinite(v) for v in (x, y, z)):
            # Canvas display coordinates, not an extrinsic calibration or fusion.
            out.extend(struct.pack("<fff", -x, y, -z))
            n += 1
    if not n:
        raise ValueError("no finite sampled points")
    return {**header(msg), "point_count": n, "source_point_count": w*h}, struct.pack("<II",12,n)+out


def convert_imu(msg):
    return imu_sample(msg), None


class LidarCard:
    """One public card; one subscription owner per distinct source/format."""
    def __init__(self, nodes, namespace, config, sources):
        self.config = config
        self.lock = threading.RLock()
        self.streams = {}
        self.sources = {}
        for key, lane, topic, cls, convert, fmt in sources:
            enabled = config.get("enabled") is True and config.get(key, key.startswith("imu")) is True
            self.sources[key] = {"source": lane, "robot_topic": topic, "enabled": enabled}
            self.streams[key] = StreamCard(
                nodes, namespace, "lidar/"+key, "Internal LiDAR lane", {"enabled": enabled},
                [(lane,topic,cls,convert)], fmt,
            )

    def get_tool(self):
        outputs = [s.get_tool()["topic_out"][0] for s in self.streams.values()]
        return tool("lidar", "sensor",
                    "Raw front/rear LiDAR XYZ previews and IMU 201/202; raw DDS compatibility and physical IMU assignment unverified. No fused cloud.",
                    action_schema({"start":([], "Start configured read-only lanes"),
                                   "stop":([], "Stop all LiDAR lanes"),
                                   "info":([], "Query channel availability and freshness")},{}),
                    topic_out=outputs)

    def start(self):
        # Bundle startup must not open optional subscriptions.
        pass

    def info(self):
        channels = {}
        for key, stream in self.streams.items():
            status = stream.dispatch("info", {})
            source = self.sources[key]
            sample = status["channels"][source["source"]]
            channels[key] = {**source, **sample,
                "running": status["state"] == "running", "error": status["error"],
                "topic_out": status["topic_out"]}
        enabled = [c for c in channels.values() if c["enabled"]]
        return {"state": "running" if any(c["running"] for c in channels.values()) else "idle",
                "ready": any(c["fresh"] for c in enabled),
                "all_enabled_fresh": bool(enabled) and all(c["fresh"] for c in enabled),
                "channels": channels, "topic_out": self.get_tool()["topic_out"]}

    def stop(self):
        with self.lock:
            for stream in self.streams.values():
                stream.stop()
            return self.info()

    def dispatch(self, action, args):
        with self.lock:
            if action in ("info", "lidar"):
                return self.info()
            if action == "stop":
                return self.stop()
            if action == "start":
                enabled = [s for s in self.streams.values() if s.config["enabled"]]
                if not enabled:
                    return {**self.info(), "state":"error", "error":"LiDAR disabled; verify source and enable configured lanes"}
                try:
                    for stream in enabled:
                        stream.dispatch("start", {})
                except Exception:
                    self.stop()
                    raise
                return self.info()
        return None


def build(nodes, namespace, config):
    from sensor_msgs.msg import Imu, PointCloud2
    topics = config.get("topics", {})
    settings = config.get("lidar", {})
    definitions = [
        ("front", "front", "lidar", "/LIDAR/POINTS", PointCloud2, cloud_sample, "sensor/pointcloud"),
        ("rear", "rear", "lidar_rear", "/LIDAR/POINTS2", PointCloud2, cloud_sample, "sensor/pointcloud"),
        ("imu201", "201", "lidar_imu201", "/LIDAR/IMU201", Imu, convert_imu, "data/json"),
        ("imu202", "202", "lidar_imu202", "/LIDAR/IMU202", Imu, convert_imu, "data/json"),
    ]
    sources = [(key,lane,topics.get(cfg,default),cls,convert,fmt)
               for key,lane,cfg,default,cls,convert,fmt in definitions]
    names = [s[2] for s in sources]
    if (any(not isinstance(t,str) or not t.startswith("/") or t == "/grid_map_3d" for t in names)
            or len(set(names)) != len(names)):
        raise ValueError("LiDAR requires distinct raw input topics, never the fused cloud")
    return LidarCard(nodes, namespace, settings, sources)
