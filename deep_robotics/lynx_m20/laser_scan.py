"""Horizontal scan from paired M20 Pro sweeps in their shared lidar_link frame."""

import json
import math
import struct
import threading
import time
from array import array

import numpy as np

from common.vendor_runtime import tool


# The split Airy sensors sweep at 10 Hz. Never reuse a ray from a previous pair.
MAX_SKEW_NS = 50_000_000
MAX_RECEIVE_GAP_S = 0.2
RANGE_MIN, RANGE_MAX = 0.5, 20.0
ANGLE_STEP = math.pi / 180
ANGLES = np.arange(-180, 180) * ANGLE_STEP


def planar_ranges(xyz):
    """Nearest return per degree, with the rear ray wrapping at ±pi."""
    x, y, z = xyz.T
    distance = np.hypot(x, y)
    keep = (np.abs(z) <= 0.10) & (distance >= RANGE_MIN) & (distance <= RANGE_MAX)
    bins = (np.rint(np.arctan2(y[keep], x[keep]) / ANGLE_STEP).astype(int) + 180) % 360
    ranges = np.full(360, np.inf)
    np.minimum.at(ranges, bins, distance[keep])
    return ranges


class M20LaserScanPlugin:
    def __init__(self, core, namespace, stale_after):
        from std_msgs.msg import String, UInt8MultiArray

        self._core = core
        self._stale_after = stale_after
        topic = f"/{namespace}/lynx_m20/laser_scan"
        self._outputs = [{"topic": topic + "/points", "format": "sensor/pointcloud"},
                         {"topic": topic, "format": "data/json"}]
        self._points = core.create_publisher(UInt8MultiArray, topic + "/points", 1)
        self._json = core.create_publisher(String, topic, 1)
        self._lock = threading.Lock()
        self._reset()

    def _reset(self):
        self._started = None
        self._pending = None
        self._last_at = None
        self._last = None
        self._error = None

    def get_tool(self):
        return tool("laser_scan", "sensor", "山猫 M20 Pro 双雷达水平截面，每度最近距离（米），盲区为 null",
                    topic_out=self._outputs)

    def start(self):
        # M20Nodes owns both subscriptions. Only Canvas start enables projection.
        pass

    def stop(self):
        with self._lock:
            self._reset()

    def dispatch(self, action, args):
        if action == "stop":
            self.stop()
            return {"state": "idle"}
        if action not in ("start", "info", "read", "query", "laser_scan"):
            return None
        with self._lock:
            now = time.monotonic()
            if action == "start":
                if self._started is None:
                    self._started = now
                return {"state": "running", "topic_out": self._outputs}
            if self._started is None:
                return {"state": "ready", "data_state": "idle", "topic_out": self._outputs}
            age = None if self._last_at is None else now - self._last_at
            errors = self._core.errors()
            if any(port["topic"] in errors for port in self._outputs):
                status = "publish_error"
            elif self._error:
                status = self._error
            elif age is None:
                status = "waiting"
            else:
                status = "stale" if age >= self._stale_after else "fresh"
            result = {"state": "running", "topic_out": self._outputs, "data_state": status, "age_s": age}
            if status == "fresh":
                result["valid_points"] = self._last["valid_points"]
                if action in ("read", "query", "laser_scan"):
                    result["data"] = self._last
            return result

    def observe(self, source, frame, stamp, received_at, xyz):
        with self._lock:
            if self._started is None or received_at < self._started:
                return
            if xyz is None or stamp <= 0 or frame != "lidar_link":
                self._pending = None
                self._error = "invalid"
                return
            rays = planar_ranges(xyz)
            previous = self._pending
            self._pending = (source, stamp, received_at, rays)
            if previous is None:
                return
            other, other_stamp, other_at, other_rays = previous
            if other == source or abs(received_at - other_at) > MAX_RECEIVE_GAP_S:
                return
            if abs(stamp - other_stamp) >= MAX_SKEW_NS:
                if stamp < other_stamp:
                    self._pending = previous
                return
            self._pending = None
            ranges = np.minimum(rays, other_rays)
            if not np.isfinite(ranges).any():
                self._error = "empty"
                return
            try:
                self._last = self._publish(ranges, max(stamp, other_stamp))
            except Exception:
                self._error = "publish_error"
                return
            self._last_at = received_at
            self._error = None

    def _publish(self, ranges, stamp):
        from std_msgs.msg import String, UInt8MultiArray

        valid = np.isfinite(ranges)
        angles, r = ANGLES[valid], ranges[valid]
        points = np.column_stack((r * np.cos(angles), r * np.sin(angles), np.zeros_like(r)))
        packet = struct.pack("<II", 12, len(r)) + points.astype("<f4").tobytes()
        data = {"frame_id": "lidar_link", "timestamp_ms": stamp // 1_000_000,
                "angle_min": -math.pi, "angle_increment": ANGLE_STEP,
                "range_min": RANGE_MIN, "range_max": RANGE_MAX, "valid_points": len(r),
                "ranges": [v if math.isfinite(v) else None for v in ranges.tolist()]}
        self._points.publish(UInt8MultiArray(data=array("B", packet)))
        self._json.publish(String(data=json.dumps(data, allow_nan=False, separators=(",", ":"))))
        return data
