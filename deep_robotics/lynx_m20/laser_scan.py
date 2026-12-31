"""Horizontal scan from paired M20 Pro sweeps in their shared lidar_link frame."""

import json
import math
import threading
import time
from collections import deque

import numpy as np

from common.vendor_runtime import tool


# The split Airy sensors sweep at 10 Hz. Never reuse a ray from a previous pair.
MAX_SKEW_NS = 50_000_000
MAX_RECEIVE_GAP_NS = 200_000_000
FRAME_ID = "lidar_link"
RANGE_MIN, RANGE_MAX = 0.5, 20.0
ANGLE_STEP = math.pi / 180
ANGLES = np.arange(-180, 180) * ANGLE_STEP
DIRECTIONS = np.column_stack((np.cos(ANGLES), np.sin(ANGLES), np.zeros_like(ANGLES)))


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
    def __init__(self, nodes, namespace, stale_after):
        from std_msgs.msg import String, UInt8MultiArray

        self.nodes = nodes
        self._stale_after = stale_after
        front, rear = (nodes.robot.resolve_topic_name(nodes.streams[key]["robot_topic"])
                       for key in ("lidar", "lidar_rear"))
        self._duplicate_topic = front if front == rear else None
        topic = f"/{namespace}/lynx_m20/laser_scan"
        self._outputs = [{"topic": topic + "/points", "format": "sensor/pointcloud"},
                         {"topic": topic, "format": "data/json"}]
        self._scan_interface = {
            "schema": "motus.scan/1", "points_topic": self._outputs[0]["topic"],
            "frame_id": FRAME_ID, "rate_hz": 10.0,
            # The split streams' transform to base_link has not been verified.
            "mount_to_base": {"x": 0.0, "y": 0.0, "yaw": 0.0, "source": "unverified"},
        }
        self._array_type, self._string_type = UInt8MultiArray, String
        self._points = nodes.core.create_publisher(UInt8MultiArray, topic + "/points", 1)
        self._json = nodes.core.create_publisher(String, topic, 1)
        self._lock = threading.Lock()
        self._reset()

    def _reset(self):
        self._started = None
        # 200 ms at 10 Hz spans at most three sweeps per sensor, including both endpoints.
        self._pending = deque(maxlen=6)
        self._last = self._last_at = None
        self._error = self._error_at = None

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
            result = {"topic_out": self._outputs, "scan_interface": self._scan_interface}
            if self._duplicate_topic is not None:
                return {**result, "state": "ready", "data_state": "config_error",
                        "error": f"lidar and lidar_rear must use distinct ROS topics, both resolve to {self._duplicate_topic}"}
            if action == "start":
                if self._started is None:
                    self._started = now
                return {**result, "state": "running"}
            if self._started is None:
                return {**result, "state": "ready", "data_state": "idle"}
            age = None if self._last_at is None else now - self._last_at
            errors = self.nodes.core.errors()
            # A lane's failure flag survives stop/start until the worker handles a new sample.
            error = self._error
            status = error or ("waiting" if age is None else "fresh")
            for port in self._outputs:
                failure = errors.get(port["topic"])
                if failure == "worker_exited" or (failure and self._last_at is not None):
                    error, status = failure, "publish_error"
                    break
            since = self._last_at if self._last_at is not None else self._error_at
            if since is not None and now - since >= self._stale_after:
                status = "stale"
            result.update(state="running", data_state=status, age_s=age)
            if error:
                result["error"] = error
            if status == "fresh":
                result["valid_points"] = self._last["valid_points"]
                if action in ("read", "query", "laser_scan"):
                    result["data"] = self._last
            return result

    def _pair(self, source, stamp, received_at, rays):
        # Compare integer nanoseconds so exactly 200 ms is inclusive.
        at_ns = round(received_at * 1_000_000_000)
        best, skew = None, MAX_SKEW_NS
        for i, (other, other_stamp, other_at, _) in enumerate(self._pending):
            if other == source or abs(at_ns - other_at) > MAX_RECEIVE_GAP_NS:
                continue
            delta = abs(stamp - other_stamp)
            if delta < skew:
                best, skew = i, delta
        if best is None:
            self._pending.append((source, stamp, at_ns, rays))
            return None
        _, other_stamp, _, other_rays = self._pending[best]
        del self._pending[best]
        return max(stamp, other_stamp), np.minimum(rays, other_rays)

    def observe(self, source, frame, stamp, received_at, xyz):
        with self._lock:
            if self._started is None or received_at < self._started:
                return
            if xyz is None or stamp <= 0 or frame != FRAME_ID:
                self._pending.clear()
                self._error, self._error_at = "invalid", received_at
                return
            pair = self._pair(source, stamp, received_at, planar_ranges(xyz))
            if pair is None:
                return
            stamp, ranges = pair
            valid = np.isfinite(ranges)
            if not valid.any():
                self._error, self._error_at = "empty", received_at
                return
            try:
                self._last = self._publish(ranges, valid, stamp)
            except Exception:
                self._error, self._error_at = "publish_error", received_at
                return
            self._last_at = received_at
            self._error = self._error_at = None

    def _publish(self, ranges, valid, stamp):
        count = self.nodes.publish_xyz(self._points, self._array_type, DIRECTIONS[valid] * ranges[valid, None])
        data = {"frame_id": FRAME_ID, "timestamp_ms": stamp // 1_000_000,
                "angle_min": -math.pi, "angle_increment": ANGLE_STEP,
                "range_min": RANGE_MIN, "range_max": RANGE_MAX, "valid_points": count,
                "ranges": [v if math.isfinite(v) else None for v in ranges.tolist()]}
        self._json.publish(self._string_type(data=json.dumps(data, allow_nan=False, separators=(",", ":"))))
        return data
