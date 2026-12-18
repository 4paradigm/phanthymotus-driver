"""M20 Pro occupancy grid and map-frame odometry for the Canvas mapping renderer."""

import math
import struct
import threading
import time
from array import array

import numpy as np

from common.vendor_runtime import tool


MAX_POINTS = 50_000  # Same display budget as Go2 grid_map.
STALE_AFTER_S = 3.0


def _yaw(q):
    norm = q.x*q.x + q.y*q.y + q.z*q.z + q.w*q.w
    if not math.isclose(norm, 1.0, abs_tol=1e-3):
        raise ValueError("Invalid orientation")
    return math.atan2(2 * (q.w*q.z + q.x*q.y), norm - 2 * (q.y*q.y + q.z*q.z))


def grid_points(msg):
    """Convert occupied cell centers once per map, including the grid origin rotation."""
    info = msg.info
    width, height, resolution = info.width, info.height, info.resolution
    origin = info.origin.position
    if (msg.header.frame_id != "map" or width <= 0 or height <= 0 or len(msg.data) != width * height
            or not math.isfinite(resolution) or resolution <= 0
            or not math.isfinite(origin.x) or not math.isfinite(origin.y)):
        raise ValueError("Invalid map geometry")
    yaw = _yaw(info.origin.orientation)
    cells = np.asarray(msg.data)
    if cells.min() < -1 or cells.max() > 100:
        raise ValueError("Invalid occupancy value")
    occupied = np.flatnonzero(cells >= 50)
    if len(occupied) > MAX_POINTS:
        occupied = occupied[np.linspace(0, len(occupied) - 1, MAX_POINTS, dtype=np.intp)]
    x = (occupied % width + 0.5) * resolution
    y = (occupied // width + 0.5) * resolution
    c, s = math.cos(yaw), math.sin(yaw)
    points = np.zeros((len(occupied), 3), dtype="<f4")
    points[:, 0] = origin.x + x*c - y*s
    points[:, 1] = origin.y + x*s + y*c
    if not np.isfinite(points).all():
        raise ValueError("Invalid map coordinates")
    return points.tobytes()


class M20GridMapPlugin:
    def __init__(self, nodes, namespace, source):
        from std_msgs.msg import UInt8MultiArray

        self._nodes = nodes
        self._source = source
        self._topic = f"/{namespace}/spatial/grid_map"
        self._output = [{"topic": self._topic, "format": "sensor/mapping"}]
        self._publisher = nodes.core.create_publisher(UInt8MultiArray, self._topic, 1)
        self._lock = threading.Lock()
        self._subscription = None
        self._running = False
        self._points = b""
        self._status = "waiting_map"
        self._stamp, self._reset_stamp = 0, None
        self._pose_at = self._sent_at = float("-inf")

    def get_tool(self):
        return tool("grid_map", "sensor", "山猫 M20 Pro 二维占据地图，显示障碍物和机器人位置、朝向（1 Hz）",
                    topic_out=self._output)

    def start(self):
        from nav_msgs.msg import OccupancyGrid
        from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy

        # The robot retains a static map, often with a zero source timestamp.
        qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                         durability=DurabilityPolicy.TRANSIENT_LOCAL)
        with self._lock:
            if self._subscription is None:
                self._subscription = self._nodes.robot.create_subscription(
                    OccupancyGrid, self._source, self._receive, qos)

    def stop(self):
        with self._lock:
            self._running = False
            if self._subscription is not None:
                self._nodes.robot.destroy_subscription(self._subscription)
                self._subscription = None
            self._points = b""

    def _receive(self, msg):
        try:
            points = grid_points(msg)
            status = "waiting_odometry" if points else "empty_map"
        except (ValueError, OverflowError):
            points, status = b"", "invalid_map"
        with self._lock:
            self._points, self._status = points, status

    def on_odometry(self, msg, received_at):
        """Reuse the driver's /ODOM subscription. Never display a fabricated origin."""
        from std_msgs.msg import UInt8MultiArray

        with self._lock:
            if not self._running or not self._points:
                return
            stamp = msg.header.stamp.sec * 1_000_000_000 + msg.header.stamp.nanosec
            pose = msg.pose.pose
            p = pose.position
            if (msg.header.frame_id != "map" or stamp <= 0 or not all(map(math.isfinite, (p.x, p.y, p.z)))
                    or p.z <= -99_999):  # The device reports z near -100000 when unlocalized.
                self._status = "invalid_odometry"
                return
            try:
                # Go2 sensor/mapping v2: full map | XYZ, with the display heading inverted.
                header = struct.pack("<fffBI", p.x, p.y, -_yaw(pose.orientation), 3, len(self._points) // 12)
            except (ValueError, OverflowError):
                self._status = "invalid_odometry"
                return
            if stamp <= self._stamp:
                if stamp == self._stamp or received_at - self._pose_at < STALE_AFTER_S:
                    return
                # A robot clock reset needs two advancing samples after the old pose expired.
                previous, self._reset_stamp = self._reset_stamp, stamp
                if previous is None or stamp <= previous:
                    return
            self._stamp, self._reset_stamp, self._pose_at = stamp, None, received_at
            if received_at - self._sent_at < 1.0:
                return
            self._sent_at = received_at
            try:
                self._publisher.publish(UInt8MultiArray(data=array("B", header + self._points)))
            except Exception:
                self._status = "publish_error"
                return
            self._status = "fresh"

    def dispatch(self, action, args):
        with self._lock:
            if action == "start":
                self._running = True
                return {"state": "running", "topic_out": self._output}
            if action == "stop":
                self._running = False
                return {"state": "idle"}
            if action in ("info", "grid_map"):
                status = self._status
                if self._topic in self._nodes.core.errors():
                    status = "publish_error"
                elif status == "fresh" and time.monotonic() - self._pose_at >= STALE_AFTER_S:
                    status = "stale_odometry"
                return {"state": "running" if self._running else "ready", "topic_out": self._output,
                        "data_status": status, "robot_topic": self._source, "output_points": len(self._points) // 12}
        return None
