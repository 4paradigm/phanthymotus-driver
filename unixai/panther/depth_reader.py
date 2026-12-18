"""Independent read-only depth reader for Panther."""

from __future__ import annotations

import threading
import time

from spatial_inputs import (
    make_geometry,
    metric_depth,
    stamp_ns,
)


class DepthReader:

    def __init__(self, node, sensor_qos, config: dict):
        from sensor_msgs.msg import Image, CameraInfo

        self._node = node
        self._config = config
        self._lock = threading.Lock()

        self._frame = None
        self._received_at = 0.0
        self._infos = {}
        self._closed = False

        self._subscriptions = [
            node.create_subscription(
                Image,
                "/camera/depth/image_raw",
                self._on_depth,
                sensor_qos,
            ),
            node.create_subscription(
                CameraInfo,
                "/camera/color/camera_info",
                lambda msg: self._on_info("color", msg),
                sensor_qos,
            ),
            node.create_subscription(
                CameraInfo,
                "/camera/depth/camera_info",
                lambda msg: self._on_info("depth", msg),
                sensor_qos,
            ),
        ]

    def _on_depth(self, msg):
        with self._lock:
            if not self._closed:
                self._frame = msg
                self._received_at = time.monotonic()

    def _on_info(self, kind, msg):
        key = (
            msg.header.frame_id,
            msg.width,
            msg.height,
            tuple(msg.k),
            tuple(msg.d),
            msg.distortion_model,
        )

        with self._lock:
            if self._closed:
                return

            previous = self._infos.get(kind)

            if previous is None or previous[0] != key:
                self._infos[kind] = (key, msg)

                # Wait for a new frame after calibration changes.
                self._frame = None
                self._received_at = 0.0
    def get_snapshot(self, max_age_s: float = 0.5) -> dict:
        import cv2

        if not 0 < max_age_s <= 5.0:
            raise ValueError("Invalid max_age_s")

        with self._lock:
            if self._closed:
                raise RuntimeError("DepthReader is closed")

            if self._frame is None:
                raise RuntimeError("No depth frame received")

            if not {"color", "depth"} <= self._infos.keys():
                raise RuntimeError("CameraInfo unavailable")

            message = self._frame
            received_at = self._received_at

            color_info = self._infos["color"][1]
            depth_info = self._infos["depth"][1]

        if time.monotonic() - received_at > max_age_s:
            raise RuntimeError("Depth frame is stale")

        # Reuse the existing camera geometry implementation.
        geometry = make_geometry(
            color_info,
            depth_info,
            registered=self._config.get(
                "registered_depth", True
            ),
        )

        if message.header.frame_id != geometry["frame_id"]:
            raise ValueError("Depth frame differs from calibration")

        if (message.width, message.height) != (
            depth_info.width,
            depth_info.height,
        ):
            raise ValueError("Depth image size mismatch")

        if stamp_ns(message) <= 0:
            raise ValueError("Invalid capture timestamp")

        # Decode depth and convert to millimetres.
        depth = metric_depth(
            message,
            self._config.get("source_depth_unit_mm", 1.0),
        )

        # Rectify the depth image.
        depth = cv2.remap(
            depth,
            geometry["depth_x"],
            geometry["depth_y"],
            cv2.INTER_NEAREST,
        )

        with self._lock:
            if self._closed:
                raise RuntimeError("DepthReader is closed")

            if (
                self._infos["color"][1] is not color_info
                or self._infos["depth"][1] is not depth_info
            ):
                raise RuntimeError("Camera calibration changed")

            age_s = time.monotonic() - received_at

            if age_s > max_age_s:
                raise RuntimeError("Depth frame is stale")

        return {
            "depth_mm": depth,
            "K": geometry["K"].copy(),
            "frame_id": geometry["frame_id"],
            "stamp_ns": stamp_ns(message),
            "age_ms": age_s * 1000,
        }

    def close(self):
        with self._lock:
            self._closed = True
            self._frame = None

        for subscription in self._subscriptions:
            self._node.destroy_subscription(subscription)

        self._subscriptions.clear()