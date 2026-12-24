"""Built-in chest/torso RealSense camera (`camera_rgb`, `camera_depth`) plugin
for X-humanoid Omni.

Hardware / ROS 2 integration on Omni (`realsense_camera.service` on host domain 0):
  * Color topic : `/camera/camera/color/image_raw` (`sensor_msgs/Image`)
                  `/camera/camera/color/camera_info` (`sensor_msgs/CameraInfo`)
  * Depth topic : `/camera/camera/depth/image_rect_raw` (`sensor_msgs/Image`, 16UC1)
                  `/camera/camera/depth/camera_info` (`sensor_msgs/CameraInfo`)

Agent Core (domain 42) outputs follow README_dev.md & unitree/g1 conventions:
  * `camera_rgb`   -> `/{ns}/camera/rgb`   (`image/jpeg`, `sensor_msgs/CompressedImage`)
  * `camera_depth` -> `/{ns}/camera/depth` (`image/depth-zlib`, 640x480 16UC1 mm zlib)

Design guarantees:
  * Never blocks ROS 2 executors: subscriptions only latch the newest frame;
    dedicated latest-only workers handle JPEG/depth encoding & publishing.
  * Honest optics (`motus.camera/1` via `common.camera_info.build`): reports
    `source="unknown"` with `K=None` until real `CameraInfo` arrives, and rescales
    `K` whenever depth is normalized to the 640x480 `image/depth-zlib` contract.
  * Graceful degradation when RealSense is not physically attached or service is
    inactive (`available: false`, never crashes on startup).
"""
from __future__ import annotations

import array as _array
import math
import threading
import time
from typing import Any, Callable
import zlib

import numpy as np

from common import camera_info as _camera_info


DEPTH_TARGET_W = 640
DEPTH_TARGET_H = 480
DEPTH_ZLIB_FORMAT = "16UC1; compressedDepth zlib"

_COLOR_CAMERA_ID = "x-humanoid/omni/camera_rgb"
_DEPTH_CAMERA_ID = "x-humanoid/omni/camera_depth"


def _select_zlib_compressor() -> tuple[Callable[[bytes], bytes], str]:
    try:
        from deflate import zlib_compress  # type: ignore
        return (lambda raw: zlib_compress(raw, 1), "libdeflate")
    except ImportError:
        return (lambda raw: zlib.compress(raw, 1), "stdlib-zlib")


def _parse_intrinsics_from_k(
    width: int,
    height: int,
    k_vals: list[float] | tuple[float, ...],
    d_vals: list[float] | tuple[float, ...] | None = None,
) -> dict[str, Any] | None:
    if width <= 0 or height <= 0 or len(k_vals) != 9:
        return None
    fx, _, cx, _, fy, cy, _, _, _ = [float(v) for v in k_vals]
    if not (math.isfinite(fx) and math.isfinite(fy) and fx > 0.0 and fy > 0.0):
        return None
    if not (0.0 <= cx < width and 0.0 <= cy < height):
        return None
    return {
        "width": int(width),
        "height": int(height),
        "fx": fx,
        "fy": fy,
        "cx": cx,
        "cy": cy,
        "D": [float(v) for v in d_vals] if d_vals else None,
    }


def _scale_intrinsics(intr: dict[str, Any], target_w: int, target_h: int) -> dict[str, Any]:
    sx = float(target_w) / float(intr["width"])
    sy = float(target_h) / float(intr["height"])
    return {
        "width": int(target_w),
        "height": int(target_h),
        "fx": intr["fx"] * sx,
        "fy": intr["fy"] * sy,
        "cx": intr["cx"] * sx,
        "cy": intr["cy"] * sy,
        "D": intr.get("D"),
    }


def _build_camera_info_entry(
    *,
    topic: str,
    camera_id: str,
    fmt: str,
    intr: dict[str, Any] | None,
    width: int | None = None,
    height: int | None = None,
    pipeline: tuple[str, ...] = (),
    vendor: dict[str, Any] | None = None,
) -> dict[str, Any]:
    if intr is None:
        return _camera_info.build(
            topic=topic,
            id=camera_id,
            format=fmt,
            width=width,
            height=height,
            distortion_model="unknown",
            D=None,
            K=None,
            half_fov_rad=None,
            half_fov_v_rad=None,
            source="unknown",
            pipeline=pipeline,
            vendor=vendor,
        )
    w = int(intr["width"])
    h = int(intr["height"])
    fx = float(intr["fx"])
    fy = float(intr["fy"])
    cx = float(intr["cx"])
    cy = float(intr["cy"])
    K = [fx, 0.0, cx, 0.0, fy, cy, 0.0, 0.0, 1.0]
    half_fov = math.atan((w / 2.0) / fx)
    half_fov_v = math.atan((h / 2.0) / fy)
    return _camera_info.build(
        topic=topic,
        id=camera_id,
        format=fmt,
        width=w,
        height=h,
        distortion_model="pinhole",
        D=intr.get("D"),
        K=K,
        half_fov_rad=half_fov,
        half_fov_v_rad=half_fov_v,
        source="derived-from-K",
        pipeline=pipeline,
        vendor=vendor,
    )


def _decode_color_to_bgr(
    raw: bytes | memoryview,
    width: int,
    height: int,
    encoding: str,
    step: int = 0,
) -> np.ndarray | None:
    enc = (encoding or "").lower()
    if width <= 0 or height <= 0:
        return None
    buf = np.frombuffer(raw, dtype=np.uint8)

    if enc in ("bgr8", "rgb8"):
        row_bytes = step if step >= width * 3 else width * 3
        if buf.size < height * row_bytes:
            return None
        img = buf[: height * row_bytes].reshape(height, row_bytes)[:, : width * 3].reshape(height, width, 3)
        if enc == "rgb8":
            return img[:, :, ::-1].copy()
        return img.copy()

    if enc in ("bgra8", "rgba8"):
        row_bytes = step if step >= width * 4 else width * 4
        if buf.size < height * row_bytes:
            return None
        img = buf[: height * row_bytes].reshape(height, row_bytes)[:, : width * 4].reshape(height, width, 4)
        if enc == "rgba8":
            return img[:, :, [2, 1, 0]].copy()
        return img[:, :, :3].copy()

    if enc in ("mono8", "8uc1"):
        row_bytes = step if step >= width else width
        if buf.size < height * row_bytes:
            return None
        gray = buf[: height * row_bytes].reshape(height, row_bytes)[:, :width]
        return np.repeat(gray[:, :, None], 3, axis=2)

    return None


def encode_depth_to_zlib_640x480(
    raw: bytes | memoryview,
    width: int,
    height: int,
    encoding: str,
    *,
    step: int = 0,
    compressor: Callable[[bytes], bytes] | None = None,
) -> tuple[bytes, bool] | None:
    """Normalize a 16UC1 (mm) or 32FC1 (m) depth frame to 640x480 uint16-LE zlib.

    Returns `(compressed_bytes, was_resized)` or `None` if unsupported/invalid.
    """
    enc = (encoding or "").lower()
    if width <= 0 or height <= 0:
        return None

    if enc in ("16uc1", "mono16"):
        row_bytes = step if step >= width * 2 else width * 2
        u8 = np.frombuffer(raw, dtype=np.uint8)
        if u8.size < height * row_bytes:
            return None
        rows = u8[: height * row_bytes].reshape(height, row_bytes)[:, : width * 2]
        depth_u16 = np.ascontiguousarray(rows).view("<u2").reshape(height, width)
    elif enc == "32fc1":
        row_bytes = step if step >= width * 4 else width * 4
        u8 = np.frombuffer(raw, dtype=np.uint8)
        if u8.size < height * row_bytes:
            return None
        rows = u8[: height * row_bytes].reshape(height, row_bytes)[:, : width * 4]
        depth_m = np.ascontiguousarray(rows).view("<f4").reshape(height, width)
        depth_mm = np.nan_to_num(depth_m, nan=0.0, posinf=0.0, neginf=0.0) * 1000.0
        depth_u16 = np.clip(depth_mm, 0.0, 65535.0).astype("<u2")
    else:
        return None

    resized = False
    if width != DEPTH_TARGET_W or height != DEPTH_TARGET_H:
        resized = True
        try:
            import cv2
            depth_u16 = cv2.resize(
                depth_u16,
                (DEPTH_TARGET_W, DEPTH_TARGET_H),
                interpolation=cv2.INTER_NEAREST,
            ).astype("<u2", copy=False)
        except ImportError:
            ys = (np.arange(DEPTH_TARGET_H) * height // DEPTH_TARGET_H).astype(np.intp)
            xs = (np.arange(DEPTH_TARGET_W) * width // DEPTH_TARGET_W).astype(np.intp)
            depth_u16 = depth_u16[np.ix_(ys, xs)].astype("<u2", copy=False)
    else:
        depth_u16 = np.ascontiguousarray(depth_u16, dtype="<u2")

    comp = compressor or (lambda b: zlib.compress(b, 1))
    return comp(depth_u16.tobytes()), resized


# ── Built-in Camera Plugin (`camera_rgb` + `camera_depth`) ───────────────────

class CameraPlugin:
    """Bridges Omni's RealSense D455 ROS 2 topics (domain 0) to Agent Core (domain 42)."""

    PREFIX = "camera"

    def __init__(
        self,
        plugin_config: dict,
        namespace: str,
        ros2: Any = None,
        *,
        on_rgb_publish: Callable[[bytes], None] | None = None,
        on_depth_publish: Callable[[bytes], None] | None = None,
    ):
        cfg = dict(plugin_config or {})
        self._namespace = namespace
        self._ros2 = ros2

        self._rgb_in_topic = str(cfg.get("color_topic", "/camera/camera/color/image_raw"))
        self._rgb_info_topic = str(cfg.get("color_info_topic", "/camera/camera/color/camera_info"))
        self._depth_in_topic = str(cfg.get("depth_topic", "/camera/camera/depth/image_rect_raw"))
        self._depth_info_topic = str(cfg.get("depth_info_topic", "/camera/camera/depth/camera_info"))

        self._rgb_out_topic = f"/{namespace}/camera/rgb"
        self._depth_out_topic = f"/{namespace}/camera/depth"

        self._rgb_hz = max(1.0, min(30.0, float(cfg.get("rgb_hz", 15.0))))
        self._depth_hz = max(1.0, min(30.0, float(cfg.get("depth_hz", 15.0))))
        self._jpeg_quality = max(30, min(95, int(cfg.get("jpeg_quality", 80))))
        self._stale_timeout_s = max(0.5, float(cfg.get("stale_timeout_s", 3.0)))

        self._on_rgb_publish = on_rgb_publish
        self._on_depth_publish = on_depth_publish

        self._compress_depth, self._compression_backend = _select_zlib_compressor()

        # ROS handles
        self._sub_node = None
        self._pub_node = None
        self._rgb_pub = None
        self._depth_pub = None

        # Runtime state
        self._running = False
        self._active_streams: set[str] = set()
        self._lock = threading.RLock()

        # Latest-only ingress buffers & workers
        self._rgb_cond = threading.Condition()
        self._pending_rgb: dict[str, Any] | None = None
        self._rgb_worker: threading.Thread | None = None

        self._depth_cond = threading.Condition()
        self._pending_depth: dict[str, Any] | None = None
        self._depth_worker: threading.Thread | None = None

        # Telemetry & intrinsics
        self._rgb_frames = 0
        self._depth_frames = 0
        self._rgb_last_mono: float | None = None
        self._depth_last_mono: float | None = None
        self._rgb_size: tuple[int, int] | None = None
        self._depth_source_size: tuple[int, int] | None = None
        self._color_intr: dict[str, Any] | None = None
        self._depth_intr: dict[str, Any] | None = None
        self._rgb_error = ""
        self._depth_error = ""

    @property
    def rgb_topic(self) -> str:
        return self._rgb_out_topic

    @property
    def depth_topic(self) -> str:
        return self._depth_out_topic

    def get_tools(self) -> list[dict]:
        return [
            {
                "name": "camera_rgb",
                "type": "sensor",
                "multiInstance": False,
                "description": (
                    f"Omni 本体 RealSense 彩色相机（订阅主机 {self._rgb_in_topic}，"
                    f"输出 JPEG 至 {self._rgb_out_topic}；未连接 RealSense 时优雅待机）"
                ),
                "inputSchema": {"type": "object", "properties": {}},
                "topic_out": [{"topic": self._rgb_out_topic, "format": "image/jpeg"}],
            },
            {
                "name": "camera_depth",
                "type": "sensor",
                "multiInstance": False,
                "description": (
                    f"Omni 本体 RealSense 深度相机（订阅主机 {self._depth_in_topic}，"
                    f"归一化为 640x480 16UC1 zlib 毫米深度流输出至 {self._depth_out_topic}，可直接连接 navi）"
                ),
                "inputSchema": {"type": "object", "properties": {}},
                "topic_out": [{"topic": self._depth_out_topic, "format": "image/depth-zlib"}],
            },
        ]

    def is_running(self) -> bool:
        return self._running

    def _is_rgb_available(self) -> bool:
        with self._lock:
            return (
                self._rgb_last_mono is not None
                and (time.monotonic() - self._rgb_last_mono) <= self._stale_timeout_s
            )

    def _is_depth_available(self) -> bool:
        with self._lock:
            return (
                self._depth_last_mono is not None
                and (time.monotonic() - self._depth_last_mono) <= self._stale_timeout_s
            )

    def start(self, *, streams: tuple[str, ...] = ("camera_rgb", "camera_depth")) -> None:
        with self._lock:
            self._active_streams.update(streams)
            if self._running:
                return
            self._running = True

            if self._ros2 is not None and self._sub_node is None:
                from rclpy.callback_groups import ReentrantCallbackGroup
                from rclpy.node import Node
                from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
                from sensor_msgs.msg import CameraInfo, CompressedImage, Image

                qos = QoSProfile(
                    reliability=ReliabilityPolicy.BEST_EFFORT,
                    history=HistoryPolicy.KEEP_LAST,
                    depth=1,
                    durability=DurabilityPolicy.VOLATILE,
                )
                self._sub_node = Node("omni_camera_sub", context=self._ros2.ctx_robot)
                self._pub_node = Node("omni_camera_pub", context=self._ros2.ctx_core)
                cb_group = ReentrantCallbackGroup()

                self._rgb_pub = self._pub_node.create_publisher(CompressedImage, self._rgb_out_topic, qos)
                self._depth_pub = self._pub_node.create_publisher(CompressedImage, self._depth_out_topic, qos)

                self._sub_node.create_subscription(Image, self._rgb_in_topic, self._on_rgb_msg, qos, callback_group=cb_group)
                self._sub_node.create_subscription(CameraInfo, self._rgb_info_topic, self._on_rgb_info_msg, qos, callback_group=cb_group)
                self._sub_node.create_subscription(Image, self._depth_in_topic, self._on_depth_msg, qos, callback_group=cb_group)
                self._sub_node.create_subscription(CameraInfo, self._depth_info_topic, self._on_depth_info_msg, qos, callback_group=cb_group)

                self._ros2.executor_robot.add_node(self._sub_node)
                self._ros2.executor_core.add_node(self._pub_node)

            self._rgb_worker = threading.Thread(target=self._rgb_loop, daemon=True, name="omni_cam_rgb")
            self._depth_worker = threading.Thread(target=self._depth_loop, daemon=True, name="omni_cam_depth")
            self._rgb_worker.start()
            self._depth_worker.start()

    def stop(self) -> None:
        with self._lock:
            self._running = False
            self._active_streams.clear()
        with self._rgb_cond:
            self._pending_rgb = None
            self._rgb_cond.notify_all()
        with self._depth_cond:
            self._pending_depth = None
            self._depth_cond.notify_all()

        for worker in (self._rgb_worker, self._depth_worker):
            if worker is not None and worker.is_alive():
                worker.join(timeout=1.5)
        self._rgb_worker = None
        self._depth_worker = None

        if self._ros2 is not None:
            if self._sub_node is not None:
                try:
                    self._ros2.executor_robot.remove_node(self._sub_node)
                except Exception:
                    pass
                try:
                    self._sub_node.destroy_node()
                except Exception:
                    pass
                self._sub_node = None
            if self._pub_node is not None:
                try:
                    self._ros2.executor_core.remove_node(self._pub_node)
                except Exception:
                    pass
                try:
                    self._pub_node.destroy_node()
                except Exception:
                    pass
                self._pub_node = None
            self._rgb_pub = None
            self._depth_pub = None

    # ── ROS 2 Callbacks & Testable Ingestion API ─────────────────────────────

    def _on_rgb_msg(self, msg: Any) -> None:
        self.ingest_color_frame(
            bytes(msg.data),
            int(msg.width),
            int(msg.height),
            str(msg.encoding),
            step=int(getattr(msg, "step", 0)),
        )

    def _on_depth_msg(self, msg: Any) -> None:
        self.ingest_depth_frame(
            bytes(msg.data),
            int(msg.width),
            int(msg.height),
            str(msg.encoding),
            step=int(getattr(msg, "step", 0)),
        )

    def _on_rgb_info_msg(self, msg: Any) -> None:
        self.ingest_camera_info(
            "color",
            int(msg.width),
            int(msg.height),
            list(msg.k),
            list(msg.d) if getattr(msg, "d", None) is not None else None,
        )

    def _on_depth_info_msg(self, msg: Any) -> None:
        self.ingest_camera_info(
            "depth",
            int(msg.width),
            int(msg.height),
            list(msg.k),
            list(msg.d) if getattr(msg, "d", None) is not None else None,
        )

    def ingest_camera_info(
        self,
        stream: str,
        width: int,
        height: int,
        k_vals: list[float] | tuple[float, ...],
        d_vals: list[float] | tuple[float, ...] | None = None,
    ) -> bool:
        intr = _parse_intrinsics_from_k(width, height, k_vals, d_vals)
        if intr is None:
            return False
        with self._lock:
            if stream == "color":
                self._color_intr = intr
            elif stream == "depth":
                self._depth_intr = intr
            else:
                return False
        return True

    def ingest_color_frame(
        self,
        raw: bytes,
        width: int,
        height: int,
        encoding: str = "rgb8",
        *,
        step: int = 0,
        now_mono: float | None = None,
    ) -> None:
        with self._lock:
            if self._running and "camera_rgb" not in self._active_streams:
                return
        item = {
            "raw": raw,
            "width": width,
            "height": height,
            "encoding": encoding,
            "step": step,
            "received_mono": now_mono if now_mono is not None else time.monotonic(),
        }
        with self._rgb_cond:
            self._pending_rgb = item
            self._rgb_cond.notify()

    def ingest_depth_frame(
        self,
        raw: bytes,
        width: int,
        height: int,
        encoding: str = "16UC1",
        *,
        step: int = 0,
        now_mono: float | None = None,
    ) -> None:
        with self._lock:
            if self._running and "camera_depth" not in self._active_streams:
                return
        item = {
            "raw": raw,
            "width": width,
            "height": height,
            "encoding": encoding,
            "step": step,
            "received_mono": now_mono if now_mono is not None else time.monotonic(),
        }
        with self._depth_cond:
            self._pending_depth = item
            self._depth_cond.notify()

    def ingest_jpeg_bytes(self, jpeg_bytes: bytes, *, width: int | None = None, height: int | None = None) -> None:
        """Directly publish an already-encoded JPEG frame (useful for tests/hooks)."""
        now_mono = time.monotonic()
        with self._lock:
            self._rgb_frames += 1
            self._rgb_last_mono = now_mono
            if width and height:
                self._rgb_size = (int(width), int(height))
        self._publish_rgb_bytes(jpeg_bytes)

    # ── Worker Loops ─────────────────────────────────────────────────────────

    @staticmethod
    def _publish_compressed(pub: Any, hook: Callable[[bytes], None] | None, fmt: str, payload: bytes) -> None:
        if pub is not None:
            from sensor_msgs.msg import CompressedImage
            msg = CompressedImage()
            msg.format = fmt
            msg.data = _array.array("B", payload)
            pub.publish(msg)
        if hook is not None:
            hook(payload)

    def _publish_rgb_bytes(self, jpeg_bytes: bytes) -> None:
        self._publish_compressed(self._rgb_pub, self._on_rgb_publish, "jpeg", jpeg_bytes)

    def _publish_depth_bytes(self, zlib_bytes: bytes) -> None:
        self._publish_compressed(self._depth_pub, self._on_depth_publish, DEPTH_ZLIB_FORMAT, zlib_bytes)

    def _process_rgb_item(self, item: dict[str, Any]) -> bool:
        try:
            import cv2
        except ImportError:
            with self._lock:
                self._rgb_error = (
                    "opencv-python-headless (cv2) not installed; rebuild image with "
                    "--build-arg INSTALL_CAMERA_DEPS=1 when enabling plugins.camera"
                )
            return False
        bgr = _decode_color_to_bgr(
            item["raw"], item["width"], item["height"], item["encoding"], step=item.get("step", 0)
        )
        if bgr is None:
            with self._lock:
                self._rgb_error = f"Unsupported color frame encoding={item['encoding']!r}"
            return False
        ok, buf = cv2.imencode(".jpg", bgr, [int(cv2.IMWRITE_JPEG_QUALITY), self._jpeg_quality])
        if not ok:
            with self._lock:
                self._rgb_error = "cv2.imencode(.jpg) failed"
            return False
        jpeg_bytes = np.asarray(buf, dtype=np.uint8).tobytes()
        now_mono = time.monotonic()
        with self._lock:
            self._rgb_frames += 1
            self._rgb_last_mono = now_mono
            self._rgb_size = (int(item["width"]), int(item["height"]))
            self._rgb_error = ""
        self._publish_rgb_bytes(jpeg_bytes)
        return True

    def _process_depth_item(self, item: dict[str, Any]) -> bool:
        encoded = encode_depth_to_zlib_640x480(
            item["raw"],
            item["width"],
            item["height"],
            item["encoding"],
            step=item.get("step", 0),
            compressor=self._compress_depth,
        )
        if encoded is None:
            with self._lock:
                self._depth_error = f"Unsupported depth frame encoding={item['encoding']!r}"
            return False
        zlib_bytes, _resized = encoded
        now_mono = time.monotonic()
        with self._lock:
            self._depth_frames += 1
            self._depth_last_mono = now_mono
            self._depth_source_size = (int(item["width"]), int(item["height"]))
            self._depth_error = ""
        self._publish_depth_bytes(zlib_bytes)
        return True

    def _stream_loop(
        self,
        stream_name: str,
        cond: threading.Condition,
        pending_attr: str,
        error_attr: str,
        process_fn: Callable[[dict[str, Any]], bool],
        hz: float,
    ) -> None:
        min_period = 1.0 / hz
        next_due = 0.0
        while True:
            with cond:
                while self._running and getattr(self, pending_attr) is None:
                    cond.wait(timeout=0.5)
                if not self._running:
                    return
                item = getattr(self, pending_attr)
                setattr(self, pending_attr, None)
            if item is None:
                continue
            with self._lock:
                if stream_name not in self._active_streams:
                    continue
            now = time.monotonic()
            if now - item["received_mono"] > 0.5:
                continue
            if now < next_due:
                time.sleep(min(next_due - now, 0.2))
            try:
                process_fn(item)
            except Exception as exc:
                with self._lock:
                    setattr(self, error_attr, str(exc))
            next_due = time.monotonic() + min_period

    def _rgb_loop(self) -> None:
        self._stream_loop(
            "camera_rgb", self._rgb_cond, "_pending_rgb", "_rgb_error", self._process_rgb_item, self._rgb_hz,
        )

    def _depth_loop(self) -> None:
        self._stream_loop(
            "camera_depth", self._depth_cond, "_pending_depth", "_depth_error", self._process_depth_item, self._depth_hz,
        )

    # ── Camera Info & MCP Dispatch ───────────────────────────────────────────

    def camera_info_for(self, tool_name: str) -> list[dict[str, Any]]:
        with self._lock:
            color_intr = dict(self._color_intr) if self._color_intr else None
            depth_intr = dict(self._depth_intr) if self._depth_intr else None
            rgb_size = self._rgb_size
            depth_src = self._depth_source_size

        if tool_name == "camera_depth":
            scaled_intr = None
            pipeline: tuple[str, ...] = ("omni_realsense_bridge",)
            if depth_intr is not None:
                if depth_intr["width"] != DEPTH_TARGET_W or depth_intr["height"] != DEPTH_TARGET_H:
                    scaled_intr = _scale_intrinsics(depth_intr, DEPTH_TARGET_W, DEPTH_TARGET_H)
                    pipeline = ("omni_realsense_bridge", "resize_nearest_640x480")
                else:
                    scaled_intr = depth_intr
            return [
                _build_camera_info_entry(
                    topic=self._depth_out_topic,
                    camera_id=_DEPTH_CAMERA_ID,
                    fmt="image/depth-zlib",
                    intr=scaled_intr,
                    width=DEPTH_TARGET_W,
                    height=DEPTH_TARGET_H,
                    pipeline=pipeline,
                    vendor={
                        "source_topic": self._depth_in_topic,
                        "source_size": list(depth_src) if depth_src else None,
                    },
                )
            ]

        w, h = rgb_size if rgb_size else (None, None)
        return [
            _build_camera_info_entry(
                topic=self._rgb_out_topic,
                camera_id=_COLOR_CAMERA_ID,
                fmt="image/jpeg",
                intr=color_intr,
                width=w,
                height=h,
                pipeline=("omni_realsense_bridge",),
                vendor={"source_topic": self._rgb_in_topic},
            )
        ]

    def dispatch(self, action: str, args: dict) -> dict | None:
        tool_name = str(args.get("_tool_name") or "camera_rgb")

        if action == "start":
            if tool_name == "camera_rgb":
                try:
                    import cv2  # noqa: F401
                except ImportError:
                    err = (
                        "opencv-python-headless (cv2) not installed; rebuild image with "
                        "--build-arg INSTALL_CAMERA_DEPS=1 when enabling plugins.camera"
                    )
                    with self._lock:
                        self._rgb_error = err
                    return {
                        "state": "error",
                        "available": False,
                        "error": err,
                        "camera_info": self.camera_info_for(tool_name),
                    }
            self.start(streams=(tool_name,))
            return {
                "state": "running",
                "available": self._is_depth_available() if tool_name == "camera_depth" else self._is_rgb_available(),
                "camera_info": self.camera_info_for(tool_name),
            }

        if action == "stop":
            should_stop_all = False
            with self._lock:
                self._active_streams.discard(tool_name)
                should_stop_all = not self._active_streams
            if tool_name == "camera_rgb":
                with self._rgb_cond:
                    self._pending_rgb = None
            elif tool_name == "camera_depth":
                with self._depth_cond:
                    self._pending_depth = None
            if should_stop_all:
                self.stop()
            return {"state": "idle"}

        if action == "info":
            now = time.monotonic()
            with self._lock:
                stream_active = self._running and (tool_name in self._active_streams)
                if tool_name == "camera_depth":
                    age = round(now - self._depth_last_mono, 3) if self._depth_last_mono is not None else None
                    avail = stream_active and age is not None and age <= self._stale_timeout_s
                    return {
                        "state": "running" if stream_active else "idle",
                        "available": avail,
                        "topic_out": [{"topic": self._depth_out_topic, "format": "image/depth-zlib"}],
                        "source_topic": self._depth_in_topic,
                        "frames": self._depth_frames,
                        "latest_frame_age_s": age,
                        "compression_backend": self._compression_backend,
                        "camera_info": self.camera_info_for("camera_depth"),
                        "error": self._depth_error or None,
                    }

                age = round(now - self._rgb_last_mono, 3) if self._rgb_last_mono is not None else None
                avail = stream_active and age is not None and age <= self._stale_timeout_s
                return {
                    "state": "running" if stream_active else "idle",
                    "available": avail,
                    "topic_out": [{"topic": self._rgb_out_topic, "format": "image/jpeg"}],
                    "source_topic": self._rgb_in_topic,
                    "frames": self._rgb_frames,
                    "latest_frame_age_s": age,
                    "camera_info": self.camera_info_for("camera_rgb"),
                    "error": self._rgb_error or None,
                }

        return None
