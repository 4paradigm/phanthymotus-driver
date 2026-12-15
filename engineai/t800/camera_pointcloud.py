"""Bridge the T800 Odin2 vendor-generated XYZRGB point cloud."""

import struct
import threading
import time
from array import array

import numpy as np
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import PointCloud2, PointField
from std_msgs.msg import UInt8MultiArray

from control import sensor_tool


class CameraPointCloudPlugin:
    _NAME = "camera_pointcloud"
    _FORMAT = "sensor/pointcloud"
    _PREVIEW_POINTS = 40_000

    def __init__(self, config: dict, namespace: str, ros2):
        self._source_topic = config["topics"].get(
            "vision_depth_cloud", "/manifold/ODIN2/device0/depth_cloud"
        )
        self._color_cloud_topic = f"/{namespace}/vision/camera_pointcloud"
        self._native_color_cloud_topic = f"{self._color_cloud_topic}/points"
        self._timeout = float(config["ros"].get("source_timeout_sec", 1.0))
        self._sub_node = Node("t800_camera_pointcloud_sub", context=ros2.ctx_robot)
        self._pub_node = Node("t800_camera_pointcloud_pub", context=ros2.ctx_core)
        ros2.executor_robot.add_node(self._sub_node)
        ros2.executor_core.add_node(self._pub_node)
        self._lock = threading.Lock()
        self._running = False
        self._generation = 0
        self._frames = 0
        self._updated = None
        self._color_cloud_pub = None
        self._native_color_cloud_pub = None
        self._subscription = None

    def get_tool(self) -> dict:
        return sensor_tool(
            self._NAME,
            "T800-Odin2 彩色点云，保留原始坐标系。status 可查看原生 PointCloud2 输出及数据状态。",
            self._color_cloud_topic,
            self._FORMAT,
        )

    def start(self) -> None:
        with self._lock:
            if self._subscription is None:
                qos = QoSProfile(
                    reliability=ReliabilityPolicy.BEST_EFFORT,
                    history=HistoryPolicy.KEEP_LAST,
                    depth=1,
                    durability=DurabilityPolicy.VOLATILE,
                )
                if self._color_cloud_pub is None:
                    self._color_cloud_pub = self._pub_node.create_publisher(
                        UInt8MultiArray, self._color_cloud_topic, qos
                    )
                if self._native_color_cloud_pub is None:
                    self._native_color_cloud_pub = self._pub_node.create_publisher(
                        PointCloud2, self._native_color_cloud_topic, qos
                    )
                self._subscription = self._sub_node.create_subscription(
                    PointCloud2, self._source_topic, self._on_cloud, qos
                )
            if not self._running:
                self._generation += 1
                self._running = True

    def stop(self) -> None:
        with self._lock:
            self._running = False
            self._updated = None

    def dispatch(self, action: str, args: dict) -> dict:
        if action == "start":
            self.start()
        elif action == "stop":
            self.stop()
        elif action not in ("info", "status", self._NAME):
            return {"error": f"unknown camera_pointcloud action: {action}"}

        with self._lock:
            age = None if self._updated is None else time.monotonic() - self._updated
            if not self._running:
                state = "idle"
            elif age is None:
                state = "waiting"
            elif age > self._timeout:
                state = "stale"
            else:
                state = "running"
            return {
                "state": state,
                "age_sec": age,
                "frames": self._frames,
                "source_topic": self._source_topic,
                "topic_out": self.get_tool()["topic_out"],
                "native_topic": self._native_color_cloud_topic,
                "native_type": "sensor_msgs/msg/PointCloud2",
            }

    def _on_cloud(self, msg) -> None:
        with self._lock:
            if not self._running:
                return
            generation = self._generation

        width, height, step = msg.width, msg.height, msg.point_step
        if not width or not height or not step or msg.row_step < width * step:
            return
        if len(msg.data) < height * msg.row_step:
            return
        fields = {field.name: field for field in msg.fields}
        xyz = [fields.get(name) for name in ("x", "y", "z")]
        rgb = fields.get("rgb") or fields.get("rgba")
        if any(field is None or field.datatype != PointField.FLOAT32 for field in xyz):
            return
        if rgb is None or rgb.datatype not in (PointField.UINT32, PointField.FLOAT32):
            return
        offsets = [field.offset for field in (*xyz, rgb)]
        if any(offset < 0 or offset + 4 > step for offset in offsets):
            return

        endian = ">" if msg.is_bigendian else "<"
        xyz_names = ("x", "y", "z")
        dtype = np.dtype({
            "names": xyz_names,
            "formats": (endian + "f4",) * 3,
            "offsets": offsets[:3],
            "itemsize": step,
        })
        cloud = np.ndarray(
            (height, width), dtype=dtype, buffer=bytes(msg.data), strides=(msg.row_step, step)
        )
        rows, columns = np.nonzero(
            np.isfinite(cloud["x"]) & np.isfinite(cloud["y"]) & np.isfinite(cloud["z"])
        )
        if not rows.size:
            return
        if rows.size > self._PREVIEW_POINTS:
            # Spread the full preview budget over valid points, including both ends.
            limit = self._PREVIEW_POINTS
            indices = np.arange(limit, dtype=np.int64) * (rows.size - 1) // (limit - 1)
            rows, columns = rows[indices], columns[indices]
        sampled = cloud[rows, columns]
        # The installed canvas renderer expects packed little-endian XYZ.
        preview = np.empty((sampled.size, len(xyz_names)), dtype="<f4")
        for column, name in enumerate(xyz_names):
            preview[:, column] = sampled[name]
        # Match VisionPlugin: Core maps input Z to -Y. Leave native XYZRGB untouched.
        preview[:, 2] *= -1.0

        out = UInt8MultiArray()
        header = struct.pack("<II", preview.strides[0], sampled.size)
        out.data = array("B", header + preview.tobytes())
        with self._lock:
            # A stop/start during conversion invalidates both outputs.
            if self._running and generation == self._generation:
                self._native_color_cloud_pub.publish(msg)
                self._color_cloud_pub.publish(out)
                self._frames += 1
                self._updated = time.monotonic()
