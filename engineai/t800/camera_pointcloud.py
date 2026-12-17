"""Bridge the T800 Odin2 vendor-generated XYZRGB point cloud."""

import os
import struct
import threading
import time
from array import array
from collections import deque
from pathlib import Path

import numpy as np
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import Image
from sensor_msgs.msg import PointCloud2, PointField
from std_msgs.msg import UInt8MultiArray

from camera_pointcloud_fusion import FusionProcess, image_data, xyz_data
from camera_pointcloud_web import Viewer
from control import sensor_tool


class CameraPointCloudPlugin:
    _NAME = "camera_pointcloud"
    _FORMAT = "sensor/pointcloud"
    _PREVIEW_POINTS = 40_000

    def __init__(self, config: dict, namespace: str, ros2):
        self._source_topic = config["topics"].get(
            "vision_depth_cloud", "/manifold/ODIN2/device0/depth_cloud"
        )
        opts = config.get("plugins", {}).get(self._NAME, {})
        self._web_options = opts.get("web", {})
        self._viewer = self._web_error = None
        self._mode = os.getenv("T800_CAMERA_POINTCLOUD_MODE") or opts.get("mode", "passthrough")
        if self._mode not in ("fusion", "passthrough"):
            raise ValueError("Expected camera_pointcloud mode fusion or passthrough")
        if self._mode == "fusion":
            self._source_topic = config["topics"]["vision_cloud_raw"]
            self._image_topic = config["topics"].get(
                "vision_camera_raw", "/manifold/ODIN2/device0/camera0/raw")
            self._calibration = Path(opts.get("calibration", "/etc/odin2/calib.yaml"))
            self._interval = int(opts.get("sampling_interval", 3))
            self._tolerance_ns = int(float(opts.get("sync_tolerance_ms", 40)) * 1e6)
            self._images = deque(maxlen=10)
            self._child = None
            self._clouds = deque(maxlen=5)
            self._pending = self._image_subscription = None
            self._reset_metrics()
            self._fusion_error = self._delta_ms = None
        self._color_cloud_topic = f"/{namespace}/vision/camera_pointcloud"
        self._native_color_cloud_topic = f"{self._color_cloud_topic}/points"
        self._timeout = float(config["ros"].get("source_timeout_sec", 1.0))
        self._sub_node = Node("t800_camera_pointcloud_sub", context=ros2.ctx_robot)
        self._pub_node = Node("t800_camera_pointcloud_pub", context=ros2.ctx_core)
        if self._mode == "fusion":
            # Only fusion recreates subscriptions on each run. Never invalidate
            # handles in the robot-wide executor while it is waiting on them.
            self._robot_context = ros2.ctx_robot
            self._input_thread = None
            self._input_error = None
        else:
            ros2.executor_robot.add_node(self._sub_node)
        ros2.executor_core.add_node(self._pub_node)
        # Lifecycle changes and both publishes are atomic with respect to each
        # other. Input callbacks never acquire this gate or wait on DDS writes.
        self._publish_gate = threading.Lock()
        self._lock = threading.Lock()
        self._ready = threading.Condition(self._lock)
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
            "T800-Odin2 彩色点云，保留原始坐标系。start/status 返回真彩色网页地址 viewer_url、原生 PointCloud2 输出及数据状态。",
            self._color_cloud_topic,
            self._FORMAT,
        )

    def start(self) -> None:
        with self._publish_gate:
            with self._lock:
                failed = (self._mode == "fusion" and self._running and
                          (self._input_error is not None or self._input_thread is None
                           or not self._input_thread.is_alive()))
            if failed:
                # Drain the failed generation before attaching a new executor.
                # Joining while holding _lock would block the exiting callback.
                self._stop_under_gate()
            self._start_under_gate()

    def _start_under_gate(self):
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
                if self._mode == "fusion":
                    self._start_fusion()
                    self._start_web()
                    return
                self._subscription = self._sub_node.create_subscription(
                    PointCloud2, self._source_topic, self._on_cloud, qos
                )
            if not self._running:
                self._generation += 1
                self._running = True
                self._start_web()

    def _start_web(self):
        if self._web_options.get("enabled"):
            try:
                self._viewer = Viewer(self._web_options, self._native_color_cloud_topic)
                self._web_error = None
            except (OSError, ValueError, OverflowError, RuntimeError, TypeError) as exc:
                # A busy port must never disable either ROS output.
                self._web_error = str(exc)

    def _reset_metrics(self):
        self._started_at = time.monotonic()
        self._events = {key: deque(maxlen=512) for key in
                        ("cloud", "image", "paired", "fused", "output")}
        self._drops = dict(invalid_stamp=0, cloud_overflow=0, sync_miss=0,
                           pending_replaced=0, worker_error=0)
        self._timings = {"fusion_ms": None, "compute_ms": None, "ipc_ms": None,
                         "input_ms": None, "publish_ms": None}

    def _metrics(self):
        # Called under _lock. Use wall time so rates fall to zero on a stall.
        now = time.monotonic()
        window = min(5.0, now - self._started_at)
        rates = {key + "_hz": round(sum(t > now - window for t in events) / window, 2)
                 if window >= 0.5 else None for key, events in self._events.items()}
        return {**rates, **self._timings, "drops": self._drops.copy(),
                "waiting_clouds": len(self._clouds)}

    def _start_fusion(self):
        qos = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            history=HistoryPolicy.KEEP_LAST,
            depth=5,
            durability=DurabilityPolicy.VOLATILE,
        )
        generation = self._generation + 1
        cloud = self._sub_node.create_subscription(
            PointCloud2, self._source_topic,
            lambda msg: self._enqueue(msg, False, generation), qos)
        try:
            image = self._sub_node.create_subscription(
                Image, self._image_topic,
                lambda msg: self._enqueue(msg, True, generation), qos)
        except Exception:
            self._sub_node.destroy_subscription(cloud)
            raise
        from rclpy.executors import SingleThreadedExecutor

        executor = None
        try:
            executor = SingleThreadedExecutor(context=self._robot_context)
            executor.add_node(self._sub_node)
            child = FusionProcess(self._calibration, self._interval)
            stop = threading.Event()
            thread = threading.Thread(target=self._spin_inputs,
                                      args=(executor, stop, generation),
                                      name="t800-camera-input", daemon=True)
            thread.start()
        except Exception:
            if executor is not None:
                executor.shutdown()
            self._sub_node.destroy_subscription(cloud)
            self._sub_node.destroy_subscription(image)
            raise
        self._input_stop, self._input_thread = stop, thread
        self._subscription, self._image_subscription = cloud, image
        self._reset_metrics()
        self._generation = generation
        self._running = True
        self._input_error = self._fusion_error = self._delta_ms = None
        self._child = child
        threading.Thread(target=self._worker, args=(generation, child), daemon=True,
                         name="t800-camera-fusion").start()

    def _spin_inputs(self, executor, stop, generation):
        try:
            while not stop.is_set():
                executor.spin_once(timeout_sec=0.05)
        except Exception as exc:
            with self._lock:
                if self._running and generation == self._generation:
                    self._input_error = f"{type(exc).__name__}: {exc}"
                    print(f"[camera_pointcloud] input executor stopped: {self._input_error}",
                          flush=True)
        finally:
            executor.remove_node(self._sub_node)
            executor.shutdown()

    def _enqueue(self, msg, image, generation):
        stamp = msg.header.stamp
        ns = stamp.sec * 1_000_000_000 + stamp.nanosec
        with self._ready:
            if not self._running or generation != self._generation:
                return
            now = time.monotonic()
            self._events["image" if image else "cloud"].append(now)
            if ns <= 0:
                self._drops["invalid_stamp"] += 1
                self._fusion_error = "Missing input timestamp"
                return
            if image:
                self._images.append((ns, msg))
            else:
                if len(self._clouds) == self._clouds.maxlen:
                    self._drops["cloud_overflow"] += 1
                self._clouds.append((ns, msg))

            # Inputs from the same writer are ordered. Retain unmatched clouds
            # across callbacks until a bracketing image arrives or the FIFO fills.
            while self._clouds and self._images:
                ts, cloud = self._clouds[0]
                if self._images[-1][0] < ts:
                    break
                self._clouds.popleft()
                it, frame = min(self._images, key=lambda entry: abs(entry[0] - ts))
                if abs(it - ts) > self._tolerance_ns:
                    self._drops["sync_miss"] += 1
                    self._fusion_error = "Image/cloud timestamp gap exceeds tolerance"
                    continue
                self._events["paired"].append(now)
                # Bound latency when the worker is slower than the inputs.
                if self._pending is not None:
                    self._drops["pending_replaced"] += 1
                self._pending = (cloud, frame, (it - ts) / 1e6)
                self._ready.notify_all()

    def _worker(self, generation, child):
        try:
            self._process_pairs(generation, child)
        finally:
            child.close()

    def _process_pairs(self, generation, child):
        while True:
            with self._ready:
                self._ready.wait_for(lambda: not self._running or
                                     generation != self._generation or self._pending is not None)
                if not self._running or generation != self._generation:
                    return
                cloud, image, delta = self._pending
                self._pending = None
            try:
                started = time.monotonic()
                xyz, bgr = xyz_data(cloud), image_data(image)
                prepared = time.monotonic()
                points, compute_ms = child.run(xyz, bgr)
                finished = time.monotonic()
                with self._lock:
                    if self._running and generation == self._generation:
                        self._events["fused"].append(finished)
                        self._timings.update(
                            fusion_ms=round((finished - started) * 1000, 2),
                            input_ms=round((prepared - started) * 1000, 2),
                            compute_ms=round(compute_ms, 2),
                            ipc_ms=round(max(0, (finished - prepared) * 1000 - compute_ms), 2),
                        )
                msg = self._native_message(cloud.header, points)
                self._publish(msg, generation, delta)
            except Exception as exc:
                with self._lock:
                    if self._running and generation == self._generation:
                        self._drops["worker_error"] += 1
                        self._fusion_error = str(exc)

    @staticmethod
    def _native_message(header, points):
        # Preserve the existing PCL PointXYZRGB offsets, stride and source header.
        msg = PointCloud2()
        msg.header = header
        msg.height, msg.width = 1, len(points)
        msg.point_step, msg.row_step = 32, 32 * len(points)
        msg.is_bigendian = msg.is_dense = False
        msg.fields = []
        for name, offset in zip(("x", "y", "z", "rgb"), (0, 4, 8, 16)):
            field = PointField()
            field.name, field.offset = name, offset
            field.datatype, field.count = PointField.FLOAT32, 1
            msg.fields.append(field)
        packed = np.zeros((len(points), 8), dtype="<f4")
        packed[:, :3] = points[:, :3]
        packed[:, 3] = 1.0
        packed.view("<u4")[:, 4] = points.view("<u4")[:, 3] | 0xff000000
        msg.data = array("B", packed.tobytes())
        return msg

    def stop(self) -> None:
        # Serialize against start/publish, but release the callback lock before
        # waiting for a running ROS callback or the HTTP server to finish.
        with self._publish_gate:
            self._stop_under_gate()

    def _stop_under_gate(self):
        with self._lock:
            self._running = False
            self._updated = None
            viewer, self._viewer = self._viewer, None
            self._web_error = None
            if self._mode == "fusion":
                if self._input_thread is not None:
                    self._input_stop.set()
                if self._child is not None:
                    self._child.cancel()
                    self._child = None
                self._images.clear()
                self._clouds.clear()
                self._pending = None
                self._ready.notify_all()
        if self._mode == "fusion" and self._subscription is not None:
            if self._input_thread is not None:
                self._input_thread.join()
                self._input_thread = None
            self._sub_node.destroy_subscription(self._subscription)
            self._sub_node.destroy_subscription(self._image_subscription)
            self._subscription = self._image_subscription = None
        if viewer is not None:
            viewer.close()

    def dispatch(self, action: str, args: dict) -> dict | None:
        if action == "start":
            self.start()
        elif action == "stop":
            self.stop()
        elif action not in ("info", "status", self._NAME):
            return None

        with self._lock:
            age = None if self._updated is None else time.monotonic() - self._updated
            if not self._running:
                data_state = "idle"
            elif age is None:
                data_state = "waiting"
            elif age > self._timeout:
                data_state = "stale"
            else:
                data_state = "running"
            return {
                **({"viewer_url": self._viewer.url if self._viewer else None,
                    "viewer_error": self._web_error}
                   if action in ("start", "status", self._NAME) and self._web_options.get("enabled") else {}),
                "state": "running" if self._running else "idle",
                "data_state": data_state,
                "age_sec": age,
                "frames": self._frames,
                "mode": self._mode,
                **({"image_topic": self._image_topic, "sync_delta_ms": self._delta_ms,
                    "fusion_error": self._input_error or self._fusion_error, "performance": self._metrics()} if self._mode == "fusion" else {}),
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

        self._publish(msg, generation)

    def _publish(self, msg, generation, delta=None):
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
            "names": (*xyz_names, "rgb"),
            "formats": (endian + "f4",) * 3 + (endian + "u4",),
            "offsets": offsets,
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
        valid_rows, valid_columns = rows, columns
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
        with self._publish_gate:
            # start/stop also hold this gate, so the generation cannot change
            # between the check and completion of the two writes.
            if not self._running or generation != self._generation:
                return
            started = time.monotonic()
            self._native_color_cloud_pub.publish(msg)
            self._color_cloud_pub.publish(out)
            finished = time.monotonic()
            with self._lock:
                if self._mode == "fusion":
                    self._events["output"].append(finished)
                    self._timings["publish_ms"] = round((finished - started) * 1000, 2)
                    self._fusion_error = None
                    self._delta_ms = delta
                self._frames += 1
                self._updated = finished
                if self._viewer is not None:
                    self._viewer.update(self._frames, cloud, valid_rows, valid_columns, msg.header)
