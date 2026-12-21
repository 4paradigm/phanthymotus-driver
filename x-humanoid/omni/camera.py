"""Built-in chest/torso RealSense camera (`camera_rgb`, `camera_depth`) and
media persistence (`vision_capture`) plugins for X-humanoid Omni.

Hardware / ROS 2 integration on Omni (`realsense_camera.service` on host domain 0):
  * Color topic : `/camera/camera/color/image_raw` (`sensor_msgs/Image`)
                  `/camera/camera/color/camera_info` (`sensor_msgs/CameraInfo`)
  * Depth topic : `/camera/camera/depth/image_rect_raw` (`sensor_msgs/Image`, 16UC1)
                  `/camera/camera/depth/camera_info` (`sensor_msgs/CameraInfo`)

Agent Core (domain 42) outputs follow README_dev.md & unitree/g1 conventions:
  * `camera_rgb`     -> `/{ns}/camera/rgb`   (`image/jpeg`, `sensor_msgs/CompressedImage`)
  * `camera_depth`   -> `/{ns}/camera/depth` (`image/depth-zlib`, 640x480 16UC1 mm zlib)
  * `vision_capture` -> saves JPG photos & H.264 MP4 videos to persistent storage
                        (`/opt/phanthy-motus/data/vision_capture`), reporting
                        `record_video` completion asynchronously via ACP.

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
from datetime import datetime
import json
import math
import os
from pathlib import Path
import select
import shutil
import ssl
import subprocess
import tempfile
import threading
import time
import urllib.request
from typing import Any, Callable
from uuid import uuid4
import zlib

import numpy as np

from common import camera_info as _camera_info


DEPTH_TARGET_W = 640
DEPTH_TARGET_H = 480
DEPTH_ZLIB_FORMAT = "16UC1; compressedDepth zlib"

_COLOR_CAMERA_ID = "x-humanoid/omni/camera_rgb"
_DEPTH_CAMERA_ID = "x-humanoid/omni/camera_depth"

_VISION_FIRST_FRAME_TIMEOUT_S = 5.0
_VISION_MAX_FRAME_AGE_S = 3.0


def _acp_notify(action_id: str, status: str, result: dict, tool: str = "vision_capture") -> None:
    """POST action completion to Agent Core (ACP callback)."""
    agent_core_url = os.environ.get("AGENT_CORE_URL", "https://localhost:15678")
    ctx = ssl.create_default_context()
    ctx.check_hostname = False
    ctx.verify_mode = ssl.CERT_NONE
    payload = json.dumps({
        "action_id": action_id,
        "status": status,
        "result": result,
        "tool": tool,
        "ts": time.time(),
    }, ensure_ascii=False).encode("utf-8")
    try:
        req = urllib.request.Request(
            f"{agent_core_url}/api/acp/complete",
            data=payload,
            headers={"Content-Type": "application/json"},
            method="POST",
        )
        with urllib.request.urlopen(req, timeout=5, context=ctx):
            pass
    except Exception as exc:
        print(f"[omni/camera] ACP callback failed for {action_id}: {exc}", flush=True)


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
        self._lock = threading.RLock()

        # Latest-only ingress buffers & workers
        self._rgb_cond = threading.Condition()
        self._pending_rgb: dict[str, Any] | None = None
        self._rgb_worker: threading.Thread | None = None

        self._depth_cond = threading.Condition()
        self._pending_depth: dict[str, Any] | None = None
        self._depth_worker: threading.Thread | None = None

        # Cached encoded RGB frame for VisionCapturePlugin
        self._frame_cond = threading.Condition()
        self._latest_jpeg: dict[str, Any] | None = None
        self._jpeg_seq = 0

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

    def start(self) -> None:
        with self._lock:
            if self._running:
                return
            self._running = True

        if self._ros2 is not None and self._sub_node is None:
            from rclpy.node import Node
            from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
            from sensor_msgs.msg import CameraInfo, CompressedImage, Image

            sub_qos = QoSProfile(
                reliability=ReliabilityPolicy.BEST_EFFORT,
                history=HistoryPolicy.KEEP_LAST,
                depth=1,
                durability=DurabilityPolicy.VOLATILE,
            )
            pub_qos = QoSProfile(
                reliability=ReliabilityPolicy.BEST_EFFORT,
                history=HistoryPolicy.KEEP_LAST,
                depth=1,
                durability=DurabilityPolicy.VOLATILE,
            )
            self._sub_node = Node("omni_camera_sub", context=self._ros2.ctx_robot)
            self._pub_node = Node("omni_camera_pub", context=self._ros2.ctx_core)

            self._rgb_pub = self._pub_node.create_publisher(CompressedImage, self._rgb_out_topic, pub_qos)
            self._depth_pub = self._pub_node.create_publisher(CompressedImage, self._depth_out_topic, pub_qos)

            self._sub_node.create_subscription(Image, self._rgb_in_topic, self._on_rgb_msg, sub_qos)
            self._sub_node.create_subscription(CameraInfo, self._rgb_info_topic, self._on_rgb_info_msg, sub_qos)
            self._sub_node.create_subscription(Image, self._depth_in_topic, self._on_depth_msg, sub_qos)
            self._sub_node.create_subscription(CameraInfo, self._depth_info_topic, self._on_depth_info_msg, sub_qos)

            self._ros2.executor_robot.add_node(self._sub_node)
            self._ros2.executor_core.add_node(self._pub_node)

        self._rgb_worker = threading.Thread(target=self._rgb_loop, daemon=True, name="omni_cam_rgb")
        self._depth_worker = threading.Thread(target=self._depth_loop, daemon=True, name="omni_cam_depth")
        self._rgb_worker.start()
        self._depth_worker.start()

    def stop(self) -> None:
        with self._lock:
            self._running = False
        with self._rgb_cond:
            self._pending_rgb = None
            self._rgb_cond.notify_all()
        with self._depth_cond:
            self._pending_depth = None
            self._depth_cond.notify_all()
        with self._frame_cond:
            self._frame_cond.notify_all()

        for worker in (self._rgb_worker, self._depth_worker):
            if worker is not None and worker.is_alive():
                worker.join(timeout=1.5)
        self._rgb_worker = None
        self._depth_worker = None

        if self._ros2 is not None:
            if self._sub_node is not None:
                try:
                    self._ros2.executor_robot.remove_node(self._sub_node)
                    self._sub_node.destroy_node()
                except Exception:
                    pass
                self._sub_node = None
            if self._pub_node is not None:
                try:
                    self._ros2.executor_core.remove_node(self._pub_node)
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

    def ingest_jpeg_bytes(self, jpeg_bytes: bytes, *, width: int | None = None, height: int | None = None) -> int:
        """Directly publish/cache an already-encoded JPEG frame (useful for tests/hooks)."""
        now_mono = time.monotonic()
        with self._lock:
            self._rgb_frames += 1
            self._rgb_last_mono = now_mono
            if width and height:
                self._rgb_size = (int(width), int(height))
        self._publish_rgb_bytes(jpeg_bytes, now_mono)
        with self._frame_cond:
            return self._jpeg_seq

    # ── Worker Loops ─────────────────────────────────────────────────────────

    def _publish_rgb_bytes(self, jpeg_bytes: bytes, received_mono: float) -> None:
        with self._frame_cond:
            self._jpeg_seq += 1
            self._latest_jpeg = {
                "data": jpeg_bytes,
                "received_monotonic": received_mono,
                "sequence": self._jpeg_seq,
            }
            self._frame_cond.notify_all()

        if self._rgb_pub is not None:
            from sensor_msgs.msg import CompressedImage
            msg = CompressedImage()
            msg.format = "jpeg"
            msg.data = _array.array("B", jpeg_bytes)
            self._rgb_pub.publish(msg)
        if self._on_rgb_publish is not None:
            self._on_rgb_publish(jpeg_bytes)

    def _publish_depth_bytes(self, zlib_bytes: bytes) -> None:
        if self._depth_pub is not None:
            from sensor_msgs.msg import CompressedImage
            msg = CompressedImage()
            msg.format = DEPTH_ZLIB_FORMAT
            msg.data = _array.array("B", zlib_bytes)
            self._depth_pub.publish(msg)
        if self._on_depth_publish is not None:
            self._on_depth_publish(zlib_bytes)

    def _process_rgb_item(self, item: dict[str, Any]) -> bool:
        import cv2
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
        self._publish_rgb_bytes(jpeg_bytes, now_mono)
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

    def _rgb_loop(self) -> None:
        min_period = 1.0 / self._rgb_hz
        next_due = 0.0
        while True:
            with self._rgb_cond:
                while self._running and self._pending_rgb is None:
                    self._rgb_cond.wait(timeout=0.5)
                if not self._running:
                    return
                item = self._pending_rgb
                self._pending_rgb = None
            if item is None:
                continue
            now = time.monotonic()
            if now - item["received_mono"] > 0.5:
                continue
            if now < next_due:
                time.sleep(min(next_due - now, 0.2))
            try:
                self._process_rgb_item(item)
            except Exception as exc:
                with self._lock:
                    self._rgb_error = str(exc)
            next_due = time.monotonic() + min_period

    def _depth_loop(self) -> None:
        min_period = 1.0 / self._depth_hz
        next_due = 0.0
        while True:
            with self._depth_cond:
                while self._running and self._pending_depth is None:
                    self._depth_cond.wait(timeout=0.5)
                if not self._running:
                    return
                item = self._pending_depth
                self._pending_depth = None
            if item is None:
                continue
            now = time.monotonic()
            if now - item["received_mono"] > 0.5:
                continue
            if now < next_due:
                time.sleep(min(next_due - now, 0.2))
            try:
                self._process_depth_item(item)
            except Exception as exc:
                with self._lock:
                    self._depth_error = str(exc)
            next_due = time.monotonic() + min_period

    # ── Shared RGB Frame Cache for VisionCapturePlugin ───────────────────────

    def wait_for_color_frame(
        self, after_sequence: int | None = None, timeout_s: float = _VISION_FIRST_FRAME_TIMEOUT_S
    ) -> tuple[dict[str, Any] | None, int]:
        deadline = time.monotonic() + max(0.0, float(timeout_s))
        with self._frame_cond:
            while True:
                if self._latest_jpeg is not None and (
                    after_sequence is None or self._jpeg_seq > after_sequence
                ):
                    return dict(self._latest_jpeg), self._jpeg_seq
                rem = deadline - time.monotonic()
                if rem <= 0.0:
                    return (dict(self._latest_jpeg) if self._latest_jpeg is not None else None), self._jpeg_seq
                self._frame_cond.wait(timeout=min(rem, 0.25))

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
            self.start()
            return {
                "state": "running",
                "available": self._is_depth_available() if tool_name == "camera_depth" else self._is_rgb_available(),
                "camera_info": self.camera_info_for(tool_name),
            }

        if action == "stop":
            return {"state": "idle"}

        if action == "info":
            now = time.monotonic()
            with self._lock:
                if tool_name == "camera_depth":
                    age = round(now - self._depth_last_mono, 3) if self._depth_last_mono is not None else None
                    avail = age is not None and age <= self._stale_timeout_s
                    return {
                        "state": "running" if self._running else "idle",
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
                avail = age is not None and age <= self._stale_timeout_s
                return {
                    "state": "running" if self._running else "idle",
                    "available": avail,
                    "topic_out": [{"topic": self._rgb_out_topic, "format": "image/jpeg"}],
                    "source_topic": self._rgb_in_topic,
                    "frames": self._rgb_frames,
                    "latest_frame_age_s": age,
                    "camera_info": self.camera_info_for("camera_rgb"),
                    "error": self._rgb_error or None,
                }

        return None


# ── Vision Capture Plugin (`vision_capture`) ─────────────────────────────────

class VisionCapturePlugin:
    """Capture JPG photos or H.264 MP4 videos from Omni's `camera_rgb` stream."""

    PREFIX = "vision_capture"

    def __init__(
        self,
        plugin_config: dict,
        namespace: str,
        camera_plugin: CameraPlugin | None = None,
        *,
        acp_notify: Callable[..., None] | None = None,
    ):
        cfg = dict(plugin_config or {})
        self._namespace = namespace
        self._camera = camera_plugin
        self._acp_notify = acp_notify or _acp_notify
        self._output_dir = Path(
            str(cfg.get("output_dir", "/opt/phanthy-motus/data/vision_capture"))
        ).expanduser()
        self._fps = max(1, min(15, int(cfg.get("fps", 15))))
        self._max_duration_s = max(1, min(30, int(cfg.get("max_duration_s", 30))))
        self._recording_lock = threading.Lock()
        self._active_recording: dict[str, Any] | None = None
        self._last_recording: dict[str, Any] | None = None

    def get_tool(self) -> dict:
        return {
            "name": self.PREFIX,
            "type": "actuator",
            "multiInstance": False,
            "description": (
                "拍摄 Omni 本体彩色相机 JPG 照片或录制 1–30 秒 H.264 MP4 视频并保存到持久化目录"
                "（依赖内置 camera_rgb 流就绪）。"
            ),
            "inputSchema": {
                "type": "object",
                "properties": {
                    "action": {
                        "type": "string",
                        "enum": ["start", "capture_photo", "record_video", "info", "stop"],
                        "description": "操作类型",
                    },
                    "duration_s": {
                        "type": "integer",
                        "minimum": 1,
                        "maximum": self._max_duration_s,
                        "default": min(5, self._max_duration_s),
                        "description": f"录像时长（秒），默认 5s，最大 {self._max_duration_s}s",
                    },
                },
                "required": ["action"],
                "additionalProperties": False,
                "x-resource": ["camera"],
                "x-action-params": {
                    "start": {"params": [], "description": "检查本体 RGB 相机是否就绪。"},
                    "capture_photo": {"params": [], "description": "保存当前 RGB 照片为 JPG。"},
                    "record_video": {"params": ["duration_s"], "description": "录制 RGB 视频（MP4，默认 5 秒）。"},
                    "info": {"params": [], "description": "查看保存目录与相机状态。"},
                    "stop": {"params": [], "description": "取消录像并删除未完成文件。"},
                },
                "x-completion": {
                    "actions": ["record_video"],
                    "timeout": self._max_duration_s + 45,
                },
            },
        }

    def start(self) -> None:
        pass

    def stop(self) -> None:
        self._cancel_recording()

    def _camera_ready(self) -> bool:
        return self._camera is not None and self._camera.is_running()

    @staticmethod
    def _precondition_error() -> dict[str, Any]:
        return {
            "ok": False,
            "code": "PRECONDITION_FAILED",
            "message": "vision_capture requires the built-in camera plugin (plugins.camera.enabled=true)",
        }

    def _frame(
        self,
        after_sequence: int | None = None,
        timeout_s: float = _VISION_FIRST_FRAME_TIMEOUT_S,
    ) -> tuple[dict[str, Any], int]:
        if not self._camera_ready():
            raise RuntimeError("Omni camera_rgb worker is unavailable")
        assert self._camera is not None
        frame, sequence = self._camera.wait_for_color_frame(after_sequence, timeout_s)
        if not isinstance(frame, dict) or not frame.get("data"):
            raise RuntimeError("No RGB frame has arrived yet (RealSense may be disconnected or inactive)")
        age = time.monotonic() - frame["received_monotonic"]
        if age > _VISION_MAX_FRAME_AGE_S:
            frame, sequence = self._camera.wait_for_color_frame(sequence, timeout_s)
            if (
                not isinstance(frame, dict)
                or not frame.get("data")
                or time.monotonic() - frame["received_monotonic"] > _VISION_MAX_FRAME_AGE_S
            ):
                raise RuntimeError("No fresh RGB frame has arrived yet")
        return frame, sequence

    @staticmethod
    def _remove_partial(path: Path) -> str | None:
        try:
            path.unlink(missing_ok=True)
        except OSError as exc:
            return str(exc)
        return None

    @staticmethod
    def _write_video_frame(process: subprocess.Popen, data: bytes, cancel_event: threading.Event) -> bool:
        pending = memoryview(data)
        deadline = time.monotonic() + 5.0
        assert process.stdin is not None
        while pending:
            if cancel_event.is_set():
                return False
            if process.poll() is not None:
                raise RuntimeError("ffmpeg exited while encoding")
            if time.monotonic() >= deadline:
                raise RuntimeError("ffmpeg input timed out")
            if not select.select([], [process.stdin], [], 0.1)[1]:
                continue
            try:
                written = os.write(process.stdin.fileno(), pending)
                pending = pending[written:]
            except BlockingIOError:
                pass
        return True

    @staticmethod
    def _terminate_encoder(process: subprocess.Popen | None) -> None:
        if process is None:
            return
        try:
            if process.stdin and not process.stdin.closed:
                process.stdin.close()
        except Exception:
            pass
        try:
            if process.poll() is None:
                process.terminate()
                process.wait(timeout=2)
        except Exception:
            try:
                if process.poll() is None:
                    process.kill()
                    process.wait(timeout=2)
            except Exception:
                pass

    def _capture_photo(self) -> dict[str, Any]:
        if self._camera is None:
            return self._precondition_error()
        path: Path | None = None
        try:
            frame, _ = self._frame()
            directory = self._output_dir / "photos"
            directory.mkdir(parents=True, exist_ok=True)
            stamp = datetime.now().strftime("%Y%m%d_%H%M%S_%f")
            path = directory / f"IMG_{stamp}.jpg"
            with path.open("xb") as output:
                output.write(frame["data"])
            return {
                "ok": True,
                "media_type": "photo",
                "file_path": str(path),
                "captured_at": datetime.now().astimezone().isoformat(timespec="seconds"),
                "frame_age_s": round(time.monotonic() - frame["received_monotonic"], 3),
            }
        except Exception as exc:
            if path is not None:
                self._remove_partial(path)
            return {"ok": False, "code": "CAPTURE_FAILED", "message": str(exc)}

    def _record_video(self, active: dict[str, Any]) -> dict[str, Any]:
        process: subprocess.Popen | None = None
        path: Path | None = None
        completed = False
        cancel: threading.Event = active["cancel_event"]
        try:
            _, sequence = self._frame()
            if cancel.is_set():
                raise RuntimeError("Video recording was cancelled")
            directory = self._output_dir / "videos"
            directory.mkdir(parents=True, exist_ok=True)
            stamp = datetime.now().strftime("%Y%m%d_%H%M%S_%f")
            path = directory / f"video_{stamp}.mp4"
            with path.open("xb"):
                pass
            with self._recording_lock:
                active["path"] = str(path)
            with tempfile.TemporaryFile() as errors:
                process = subprocess.Popen(
                    [
                        "ffmpeg", "-nostdin", "-y", "-loglevel", "error",
                        "-f", "mjpeg", "-r", str(self._fps), "-i", "-", "-an",
                        "-c:v", "libx264", "-preset", "ultrafast",
                        "-pix_fmt", "yuv420p", "-movflags", "+faststart", str(path),
                    ],
                    stdin=subprocess.PIPE,
                    stdout=subprocess.DEVNULL,
                    stderr=errors,
                    bufsize=0,
                )
                assert process.stdin is not None
                os.set_blocking(process.stdin.fileno(), False)
                with self._recording_lock:
                    active["process"] = process
                frames = 0
                deadline = time.monotonic() + active["duration_s"]
                while time.monotonic() < deadline and not cancel.is_set():
                    tick = time.monotonic()
                    frame, sequence = self._frame(sequence, max(0.25, 2.0 / self._fps))
                    if not self._write_video_frame(process, frame["data"], cancel):
                        break
                    frames += 1
                    cancel.wait(
                        min(
                            max(0.0, 1.0 / self._fps - (time.monotonic() - tick)),
                            max(0.0, deadline - time.monotonic()),
                        )
                    )
                if cancel.is_set():
                    raise RuntimeError("Video recording was cancelled")
                process.stdin.close()
                if process.wait(timeout=10) != 0 or not frames or not path.stat().st_size:
                    errors.seek(0)
                    message = errors.read(4096).decode("utf-8", "replace")
                    raise RuntimeError(message.strip() or "ffmpeg failed to create MP4")
            completed = True
            return {
                "ok": True,
                "media_type": "video",
                "file_path": str(path),
                "recorded_duration_s": active["duration_s"],
                "frames": frames,
                "captured_at": datetime.now().astimezone().isoformat(timespec="seconds"),
            }
        except Exception as exc:
            return {
                "ok": False,
                "code": "RECORD_CANCELLED" if cancel.is_set() else "RECORD_FAILED",
                "message": str(exc),
            }
        finally:
            self._terminate_encoder(process)
            with self._recording_lock:
                active["process"] = None
            if not completed and path is not None:
                self._remove_partial(path)

    def _record_video_async(self, active: dict[str, Any]) -> None:
        try:
            result = self._record_video(active)
        except Exception as exc:
            result = {"ok": False, "code": "RECORD_FAILED", "message": str(exc)}
        with self._recording_lock:
            if active["cancel_event"].is_set():
                if result.get("ok") and result.get("file_path"):
                    self._remove_partial(Path(result["file_path"]))
                result = {
                    "ok": False,
                    "code": "RECORD_CANCELLED",
                    "message": "Video recording was cancelled",
                }
            status = (
                "completed" if result.get("ok")
                else "cancelled" if result.get("code") == "RECORD_CANCELLED"
                else "error"
            )
            self._last_recording = {
                "action_id": active["action_id"],
                "status": status,
                "result": result,
            }
            active["state"] = status
            active["finished"] = True
        try:
            self._acp_notify(active["action_id"], status, result, tool=self.PREFIX)
        finally:
            with self._recording_lock:
                if self._active_recording is active:
                    self._active_recording = None

    def _start_video_recording(self, args: dict) -> dict[str, Any]:
        requested = args.get("duration_s", min(5, self._max_duration_s))
        if type(requested) is not int or not (1 <= requested <= self._max_duration_s):
            return {
                "ok": False,
                "code": "INVALID_DURATION",
                "message": f"duration_s must be an integer between 1 and {self._max_duration_s}",
            }
        if self._camera is None:
            return self._precondition_error()
        if not self._camera_ready():
            return {
                "ok": False,
                "code": "RECORD_FAILED",
                "message": "Omni camera_rgb worker is unavailable",
            }
        if shutil.which("ffmpeg") is None:
            return {
                "ok": False,
                "code": "RECORD_FAILED",
                "message": "ffmpeg is required for record_video",
            }
        with self._recording_lock:
            if self._active_recording:
                return {
                    "ok": False,
                    "code": "RECORD_IN_PROGRESS",
                    "message": "A video recording is already in progress",
                    "action_id": self._active_recording["action_id"],
                }
            action_id = f"omni_vision_capture_{uuid4().hex}"
            active: dict[str, Any] = {
                "action_id": action_id,
                "state": "recording",
                "duration_s": requested,
                "started_at": datetime.now().astimezone().isoformat(timespec="seconds"),
                "cancel_event": threading.Event(),
                "process": None,
                "path": None,
                "finished": False,
            }
            t = threading.Thread(
                target=self._record_video_async,
                args=(active,),
                daemon=True,
                name="omni_vision_record",
            )
            active["thread"] = t
            self._active_recording = active
        t.start()
        return {
            "ok": True,
            "state": "recording",
            "status": "executing",
            "action_id": action_id,
            "duration_s": requested,
        }

    def _cancel_recording(self) -> dict[str, Any]:
        with self._recording_lock:
            active = self._active_recording
            if active is None:
                return {"state": "idle", "cancelled": False}
            active["cancel_event"].set()
            proc = active.get("process")
            thread = active.get("thread")
        self._terminate_encoder(proc)
        if thread is not None and thread is not threading.current_thread():
            thread.join(timeout=3.0)
        return {"state": "idle", "cancelled": True, "action_id": active["action_id"]}

    def _info(self) -> dict[str, Any]:
        frame = None
        if self._camera_ready():
            try:
                frame, _ = self._frame(timeout_s=0.0)
            except RuntimeError:
                pass
        age = (time.monotonic() - frame["received_monotonic"]) if frame else None
        with self._recording_lock:
            active = (
                {
                    k: self._active_recording.get(k)
                    for k in ("action_id", "state", "duration_s", "started_at", "path")
                }
                if self._active_recording
                else None
            )
            last = self._last_recording
        ready = self._camera_ready() and age is not None
        res: dict[str, Any] = {
            "ok": ready,
            "state": "ready" if ready else "waiting_for_camera",
            "source": "omni_camera_rgb",
            "topic": self._camera.rgb_topic if self._camera else None,
            "output_dir": str(self._output_dir),
            "photos_dir": str(self._output_dir / "photos"),
            "videos_dir": str(self._output_dir / "videos"),
            "fps": self._fps,
            "max_duration_s": self._max_duration_s,
            "latest_frame_age_s": round(age, 3) if age is not None else None,
            "encoder_available": shutil.which("ffmpeg") is not None,
            "active_recording": active,
            "last_recording": last,
        }
        if self._camera is None:
            res.update(self._precondition_error())
            res["state"] = "error"
        return res

    def dispatch(self, action: str, args: dict) -> dict | None:
        if action == "info":
            return self._info()
        if action == "start":
            if self._camera is None:
                return {"state": "error", **self._precondition_error()}
            return {"state": "ready" if self._camera_ready() else "waiting_for_camera"}
        if action == "stop":
            return self._cancel_recording()
        if action == "capture_photo":
            return self._capture_photo()
        if action == "record_video":
            return self._start_video_recording(args)
        return None
