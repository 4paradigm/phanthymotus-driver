"""T800 vision_capture — persistent JPEG photos from the Odin2 stereo cameras.

Card contract follows ``unitree/go2/vision_capture.py`` (Q5 vision_capture
action shape), narrowed to photos only. Video recording is intentionally not
offered: the T800 image does not ship ffmpeg, and adding it is a separate,
reviewable change.

Two deliberate differences from the Go2 module:

1. **Subscribe on the core domain (42), to the frames VisionPlugin already
   republishes** (``/{ns}/vision/camera_left|right``). This card never touches
   the robot domain (69) and never opens a second subscription on the Odin2
   topics, so it adds no load to the vendor stream and inherits VisionPlugin's
   topic calibration (``config.yaml: topics.vision_camera_*``). The cost is that
   the ``camera`` card must be running; ``info`` says so when it is not.

2. **Freshness is judged by local receive time, not by ``header.stamp``.** The
   Odin2 driver stamps frames with the clock of the board that captured them,
   which is not guaranteed to agree with this container's clock. Go2's rule —
   drop any frame stamped more than 3 s from now — would silently reject every
   frame on a skewed clock and report "no fresh frame" with a healthy camera.
   Receive time is the only clock this process can trust; a frame that stops
   arriving still ages out after ``_MAX_FRAME_AGE_S``.
"""

from __future__ import annotations

from datetime import datetime
import logging
from pathlib import Path
import threading
import time
from uuid import uuid4

from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CompressedImage


_FIRST_FRAME_TIMEOUT_S = 5.0
_MAX_FRAME_AGE_S = 3.0
_SIDES = ("left", "right")
CARD = "vision_capture"
log = logging.getLogger(__name__)


def _is_jpeg(data: bytes) -> bool:
    # SOI at the start, EOI at the end: a truncated or partial frame is refused
    # rather than written as an undecodable .jpg.
    return data.startswith(b"\xff\xd8") and data.endswith(b"\xff\xd9")


class VisionCapturePlugin:
    PREFIX = CARD

    def __init__(self, config: dict, namespace: str, ros2):
        plugin_config = (config.get("plugins", {}) or {}).get(CARD, {}) or {}
        self._camera = plugin_config.get("camera", "left")
        if self._camera not in _SIDES:
            raise ValueError("vision_capture.camera must be left or right")
        self._output_dir = Path(plugin_config.get(
            "output_dir", "/opt/phanthy-motus/data/vision_capture")).expanduser()
        self._topics = {
            "left": f"/{namespace}/vision/camera_left",
            "right": f"/{namespace}/vision/camera_right",
        }
        self._condition = threading.Condition()
        self._streams: dict[str, dict] = {}
        self._config_lock = threading.Lock()
        self._node = Node("t800_vision_capture", context=ros2.ctx_core)
        ros2.executor_core.add_node(self._node)

    # ── tool definition ──────────────────────────────────────────────────────

    def get_tool(self) -> dict:
        camera_property = {
            "type": "string", "enum": list(_SIDES),
            "description": "Odin2 双目中的哪一路：left 左目，right 右目；省略时使用卡片配置。",
        }
        return {
            "name": CARD, "type": "actuator", "multiInstance": False,
            "description": "拍下 T800 Odin2 左目或右目的当前画面，保存为 JPEG 并返回文件路径，可直接用于飞书发送或存档。",
            "inputSchema": {
                "type": "object",
                "properties": {
                    "action": {"type": "string",
                               "enum": ["start", "capture_photo", "list_cameras", "info", "stop"]},
                    "camera": camera_property,
                },
                "required": ["action"],
                "additionalProperties": False,
                "x-action-params": {
                    "start": {"params": [], "description": "启用卡片；相机是否有画面看 info。"},
                    "capture_photo": {"params": ["camera"],
                                      "description": "等待所选相机的下一帧新画面并保存为 JPG，返回 file_path。"},
                    "list_cameras": {"params": [], "description": "列出左右两路相机及其画面新鲜度。"},
                    "info": {"params": [], "description": "查看默认相机、保存目录和画面新鲜度。"},
                    "stop": {"params": [], "description": "停用卡片（拍照是同步动作，没有需要取消的后台任务）。"},
                },
                # Writes one file and returns synchronously. It moves nothing,
                # so it shares no physical channel with any motion card; the
                # dedicated label keeps a photo from queueing behind a gesture
                # (an undeclared actuator waits on every pending action).
                "x-resource": "camera",
            },
            "configSchema": {"type": "object", "properties": {
                "camera": {**camera_property, "default": "left"},
            }},
        }

    def get_tools(self) -> list[dict]:
        return [self.get_tool()]

    # ── frame cache ──────────────────────────────────────────────────────────

    def _ensure_subscription(self, side: str) -> str:
        topic = self._topics[side]
        with self._condition:
            if topic not in self._streams:
                self._streams[topic] = {"latest": None, "sequence": 0}
                try:
                    self._streams[topic]["subscription"] = self._node.create_subscription(
                        CompressedImage, topic,
                        lambda msg, t=topic: self._on_frame(t, msg),
                        qos_profile_sensor_data,
                    )
                except Exception:
                    del self._streams[topic]
                    raise
        return topic

    def _on_frame(self, topic: str, msg) -> None:
        fmt = str(getattr(msg, "format", "")).lower()
        if "jpeg" not in fmt and "jpg" not in fmt:
            return
        data = bytes(msg.data)
        if not _is_jpeg(data):
            return
        with self._condition:
            stream = self._streams.get(topic)
            if stream is None:
                return
            stream["sequence"] += 1
            stream["latest"] = (data, time.monotonic(), stream["sequence"])
            self._condition.notify_all()

    def _frame(self, topic: str, after_sequence: int | None = None,
               timeout_s: float = _FIRST_FRAME_TIMEOUT_S):
        deadline = time.monotonic() + timeout_s
        with self._condition:
            while True:
                frame = self._streams[topic]["latest"]
                if (frame is not None
                        and time.monotonic() - frame[1] <= _MAX_FRAME_AGE_S
                        and (after_sequence is None or frame[2] > after_sequence)):
                    return frame
                remaining = deadline - time.monotonic()
                if remaining <= 0:
                    raise RuntimeError(
                        f"No fresh JPEG frame on {topic} within {timeout_s:.0f}s; "
                        "start the T800 camera card and check the Odin2 stream "
                        "(driver_health → odin2_camera_left/right)")
                self._condition.wait(min(0.1, remaining))

    def _freshness(self, side: str) -> dict:
        topic = self._ensure_subscription(side)
        with self._condition:
            frame = self._streams[topic]["latest"]
        age = time.monotonic() - frame[1] if frame else None
        ready = age is not None and age <= _MAX_FRAME_AGE_S
        return {"camera": side, "topic": topic, "ready": ready,
                "latest_frame_age_s": round(age, 3) if age is not None else None}

    # ── actions ──────────────────────────────────────────────────────────────

    def start(self) -> dict:
        # Bundle startup precedes executor spinning: never wait for DDS here.
        # Subscriptions are created now so frames are cached by the first call.
        for side in _SIDES:
            self._ensure_subscription(side)
        return {"state": "ready"}

    def stop(self) -> dict:
        # Photos are synchronous; there is no background job to cancel.
        return {"state": "idle"}

    def _new_path(self) -> Path:
        target = self._output_dir / "photos"
        target.mkdir(parents=True, exist_ok=True)
        stamp = datetime.now().strftime("%Y%m%d_%H%M%S_%f")
        return target / f"IMG_{stamp}_{uuid4().hex[:8]}.jpg"

    def _capture_photo(self, args: dict) -> dict:
        path = None
        side = args.get("camera") or self._camera
        try:
            if side not in _SIDES:
                raise ValueError("camera must be left or right")
            topic = self._ensure_subscription(side)
            # Only a frame that arrives after this request is accepted, so a
            # photo can never be an image cached before the call (or one cached
            # from the other side before a camera switch).
            with self._condition:
                sequence = self._streams[topic]["sequence"]
            data, received, _ = self._frame(topic, sequence)
            path = self._new_path()
            path.write_bytes(data)
            return {"ok": True, "media_type": "photo", "camera": side,
                    "file_path": str(path), "bytes": len(data),
                    "captured_at": datetime.now().isoformat(timespec="seconds"),
                    "frame_age_s": round(time.monotonic() - received, 3)}
        except Exception as exc:
            if path is not None:
                try:
                    path.unlink(missing_ok=True)
                except OSError as cleanup_exc:
                    log.error("[vision_capture] could not remove partial %s: %s", path, cleanup_exc)
            return {"ok": False, "code": "CAPTURE_FAILED", "message": str(exc)}

    def _info(self) -> dict:
        cameras = [self._freshness(side) for side in _SIDES]
        default = next(c for c in cameras if c["camera"] == self._camera)
        return {"ok": default["ready"],
                "state": "ready" if default["ready"] else "waiting_for_camera",
                "camera": self._camera, "cameras": cameras,
                "output_dir": str(self._output_dir),
                "photos_dir": str(self._output_dir / "photos"),
                "max_frame_age_s": _MAX_FRAME_AGE_S}

    def dispatch(self, action: str, args: dict) -> dict | None:
        args = {k: v for k, v in (args or {}).items() if not k.startswith("_")}
        if action == "start":
            return self.start()
        if action == "stop":
            return self.stop()
        if action == "info":
            return self._info()
        if action == "capture_photo":
            return self._capture_photo(args)
        if action == "list_cameras":
            return {"ok": True, "cameras": [self._freshness(side) for side in _SIDES]}
        if action == "config":
            camera = args.get("camera", self._camera)
            if camera not in _SIDES:
                return {"ok": False, "code": "INVALID_CAMERA",
                        "message": "camera must be left or right"}
            with self._config_lock:
                self._camera = camera
            return {"ok": True, "camera": camera}
        return {"error": f"unknown action: {action}"}
