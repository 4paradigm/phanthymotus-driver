"""Continuous preview for the visible-light camera."""

import threading
import time
from array import array

from common.vendor_runtime import action_schema, tool
from deep_robotics.lynx_m20.hikvision_client import Client, positive_id, tls_settings
from deep_robotics.lynx_m20.hikvision_video import (
    CAMERA_INPUTS,
    MAX_FRAME,
    PREVIEW_SCHEMA,
    Video,
    video_settings,
)

SOF = {0xC0, 0xC1, 0xC2, 0xC3, 0xC5, 0xC6, 0xC7, 0xC9, 0xCA, 0xCB, 0xCD, 0xCE, 0xCF}


def jpeg_dimensions(raw: bytes) -> tuple[int, int]:
    if (
        not 4 <= len(raw) <= MAX_FRAME
        or not raw.startswith(b"\xff\xd8")
        or not raw.endswith(b"\xff\xd9")
    ):
        raise ValueError("invalid JPEG framing")
    i = 2
    while i + 4 <= len(raw):
        if raw[i] != 255:
            break
        while i < len(raw) and raw[i] == 255:
            i += 1
        if i >= len(raw):
            break
        marker = raw[i]
        i += 1
        if marker in (0xD9, 0xDA):
            break
        if marker == 1 or 0xD0 <= marker <= 0xD7:
            continue
        if i + 2 > len(raw):
            break
        size = int.from_bytes(raw[i : i + 2], "big")
        if size < 2 or i + size > len(raw) - 2:
            break
        if marker in SOF and size >= 8:
            h = int.from_bytes(raw[i + 3 : i + 5], "big")
            w = int.from_bytes(raw[i + 5 : i + 7], "big")
            if 0 < w <= 8192 and 0 < h <= 8192 and w * h <= 32_000_000:
                return w, h
            break
        i += size
    raise ValueError("JPEG dimensions unavailable or invalid")


class Camera:
    PREFIX = "inspection_camera"
    MAX_RETRIES = 3
    STOP_TIMEOUT_S = 2.5

    def __init__(self, nodes, namespace, name, cfg, client=None):
        self.nodes, self.name = nodes, name
        self.cfg = {**cfg, "camera_name": name}
        self.client = client or Client(cfg)
        self.topic = f"/{namespace}/lynx_m20/{name}"
        self.topic_out = [{"topic": self.topic, "format": "image/jpeg"}]
        self.lock = threading.RLock()
        self.lifecycle_lock = threading.RLock()
        self.cancel = threading.Event()
        self.opening = None
        self.worker = self.pub = None
        self.count = 0
        self.last = self.dimensions = self.error = None
        self.retries = 0
        self.video = None
        self.source = None
        self.started_at = None
        self.first_frame_s = None
        self.output_bytes = self.decoded = self.dropped = 0
        self.metrics_start = None
        self.max_queue_age = 0.0

    def get_tool(self) -> dict:
        definition = tool(
            self.name,
            "sensor",
            "Continuous video from one physical camera",
            action_schema(
                {
                    "start": ([], "Start continuous video preview"),
                    "stop": ([], "Stop preview"),
                    "info": ([], "Query frame status"),
                    "config": (list(PREVIEW_SCHEMA), "Configure preview"),
                },
                PREVIEW_SCHEMA,
            ),
            topic_out=self.topic_out,
        )
        definition["configSchema"] = {"type": "object", "properties": PREVIEW_SCHEMA}
        return definition

    def prepare_core(self) -> None:
        from sensor_msgs.msg import CompressedImage

        if self.pub is None:
            self.pub = self.nodes.core.create_publisher(CompressedImage, self.topic, 2)

    def start(self) -> None:
        pass

    @staticmethod
    def _message(frame):
        from sensor_msgs.msg import CompressedImage

        msg = CompressedImage()
        msg.format = "jpeg"
        # ROS Humble accepts uint8 arrays directly. Assigning bytes takes the
        # generic sequence setter and validates every pixel byte in Python.
        msg.data = array("B", frame)
        msg.header.stamp.sec, msg.header.stamp.nanosec = divmod(time.time_ns(), 1_000_000_000)
        return msg

    def _read(self) -> bytes:
        channel = positive_id(self.cfg.get("snapshot_channel_id"))
        if CAMERA_INPUTS.get(self.name) != channel // 100:
            raise ValueError("snapshot channel does not belong to this physical camera")
        return self.client.request(
            f"/ISAPI/Streaming/channels/{channel}/picture", max_bytes=MAX_FRAME
        )

    def info(self) -> dict:
        with self.lock:
            running = (
                self.worker is not None and self.worker.is_alive() and not self.cancel.is_set()
            )
            age = time.monotonic() - self.last if self.last is not None else None
            duration = self.last - self.metrics_start if self.last and self.metrics_start else 0
            if running:
                state = "running"
            elif self.error or self.video is not None or (self.worker and self.worker.is_alive()):
                state = "error"
            elif not self.cancel.is_set():
                # A worker that exited without stop left a decoder it could not close.
                state = "ready" if self.worker is None else "error"
            else:
                state = "idle"
            return {
                "state": state,
                "ready": running and age is not None and age <= 3,
                "frames": self.count,
                "last_frame_age_s": age,
                "error": self.error,
                "retries": self.retries,
                "preview_dimensions": self.dimensions,
                "source": self.source,
                "degraded": self.source == "jpeg_fallback",
                "rtsp_channel_id": self._channel_for_info("rtsp_channel_id"),
                "first_frame_s": self.first_frame_s,
                "output_bytes": self.output_bytes,
                "output_fps": (self.count - 1) / duration if duration > 0 else None,
                "decoded_frames": self.decoded + (self.video.frames if self.video else 0),
                "dropped_frames": self.dropped + (self.video.overwritten if self.video else 0),
                "max_queue_age_s": self.max_queue_age,
                "camera_info": [self._camera_info()],
                "topic_out": self.topic_out,
            }

    def _channel_for_info(self, key):
        value = self.cfg.get(key)
        return value if type(value) is int else None

    def _camera_info(self):
        from common.camera_info import build

        width, height = self.dimensions or (None, None)
        return build(
            topic=self.topic,
            id=f"deeprobotics/lynx-m20/{self.name}",
            format="image/jpeg",
            width=width,
            height=height,
            source="unknown",
            pipeline=[self.name],
            vendor={"note": "HIKMICRO visible-light preview"},
        )

    def _publish(self, frame: bytes, captured: float, source: str) -> None:
        dimensions = jpeg_dimensions(frame)
        if self.cancel.is_set():
            return
        queue_age = time.monotonic() - captured
        self.pub.publish(self._message(frame))
        now = time.monotonic()
        with self.lock:
            self.count += 1
            self.last = now
            self.dimensions = list(dimensions)
            self.source = source
            self.error = (
                "RTSP unavailable; low-rate JPEG fallback" if source == "jpeg_fallback" else None
            )
            self.output_bytes += len(frame)
            self.max_queue_age = max(self.max_queue_age, queue_age)
            if self.metrics_start is None:
                self.metrics_start = now
                self.first_frame_s = now - self.started_at

    def _loop(self, credentials=None) -> None:
        failures = 0
        while not self.cancel.is_set():
            video = None
            try:
                with self.lock:
                    if self.cancel.is_set():
                        break
                    cfg = dict(self.cfg)
                # Credential file I/O and child-process creation must not hold
                # the state lock. stop() can therefore cancel a slow open.
                if credentials is None:
                    credentials = self.client.credentials()
                if self.cancel.is_set():
                    break
                try:
                    video = Video(cfg, credentials)
                finally:
                    credentials = None
                with self.lock:
                    # Retain ownership even if stop raced with a slow open.
                    # The finally block closes it or preserves it for a retry.
                    self.video = video
                while not self.cancel.is_set():
                    sample = video.next_frame()
                    if sample is not None:
                        self._publish(*sample, "rtsp")
                        failures = 0
            except (OSError, ValueError, KeyError, TypeError, ImportError, RuntimeError):
                if not self.cancel.is_set():
                    failures += 1
                    with self.lock:
                        self.retries += 1
                        self.last = None
                        self.error = "RTSP source unavailable or invalid; reconnecting"
            finally:
                if video:
                    try:
                        video.close()
                    except (OSError, RuntimeError):
                        with self.lock:
                            self.error = "RTSP decoder did not stop"
                        return
                    with self.lock:
                        self.decoded += video.frames
                        self.dropped += video.overwritten
                        if self.video is video:
                            self.video = None
            if self.cancel.is_set():
                break
            if failures >= self.MAX_RETRIES and self.cfg.get("jpeg_fallback") is True:
                # A fallback is explicit and visibly degraded; retry RTSP after
                # five low-rate samples instead of staying degraded forever.
                for _ in range(5):
                    if self.cancel.is_set():
                        break
                    try:
                        frame = self._read()
                        self._publish(frame, time.monotonic(), "jpeg_fallback")
                    except (OSError, ValueError, KeyError, TypeError, RuntimeError):
                        with self.lock:
                            self.last = None
                            self.error = "RTSP and JPEG fallback unavailable"
                    if self.cancel.wait(1):
                        break
            if self.cancel.wait(min(2 ** min(failures - 1, 3), 8)):
                break

    def _validate_start(self, cfg: dict) -> None:
        if cfg.get("enabled") is not True:
            raise ValueError("disabled")
        if self.pub is None:
            raise ValueError("preview publisher not registered")
        if cfg.get("allow_insecure_rtsp") is not True:
            raise ValueError("RTSP not authorized")
        reason = "invalid preview settings"
        try:
            video_settings(cfg)
            if cfg.get("jpeg_fallback") is True:
                reason = "invalid fallback channel"
                channel = positive_id(cfg.get("snapshot_channel_id"))
                if CAMERA_INPUTS.get(self.name) != channel // 100:
                    raise ValueError(reason)
                if cfg.get("scheme", "https") == "https":
                    reason = "invalid fallback TLS settings"
                    tls_settings(cfg)
        except (ValueError, KeyError, TypeError) as exc:
            raise ValueError(reason) from exc

    def _launch(self, cfg: dict, credentials) -> dict:
        # Only replace an active stream after the candidate passed preflight.
        stopped = self.stop()
        if stopped["state"] == "error":
            raise ValueError(stopped.get("error") or "preview did not stop")
        with self.lock:
            previous = self.cfg
            self.cfg = cfg
            self.cancel.clear()
            self.count = self.retries = 0
            self.started_at = time.monotonic()
            self.first_frame_s = self.metrics_start = None
            self.max_queue_age = 0.0
            self.output_bytes = self.decoded = self.dropped = 0
            try:
                self.worker = threading.Thread(
                    target=self._loop, args=(credentials,), daemon=True, name=self.name + "-video"
                )
                self.worker.start()
            except (OSError, RuntimeError) as exc:
                self.worker = None
                self.cfg = previous
                self.cancel.set()
                self.error = "preview worker could not start"
                raise ValueError(self.error) from exc
            return self.info()

    def stop(self) -> dict:
        with self.lifecycle_lock:
            self.opening = None
            self.cancel.set()
            # The live worker closes its own decoder in finally. Do not stack
            # process/reader waits on top of the Core stop deadline.
            with self.lock:
                worker, video = self.worker, self.video
            if worker and worker.is_alive():
                worker.join(self.STOP_TIMEOUT_S)
                if worker.is_alive():
                    return self._stop_error("preview worker did not stop")
                with self.lock:
                    if self.video is not None:
                        return self._stop_error("RTSP decoder did not stop")
            elif video is not None:
                # A prior close failed. Retry only after the worker exited.
                try:
                    video.close()
                except (OSError, RuntimeError):
                    return self._stop_error("RTSP decoder did not stop")
            with self.lock:
                self.worker = self.video = None
                self.last = None
                self.error = None
                self.source = self.dimensions = None
            return self.info()

    def _stop_error(self, message: str) -> dict:
        with self.lock:
            self.error = message
        return self.info()

    def _apply(self, args: dict | None) -> dict:
        # None denotes start. Config without an active stream needs no transport.
        with self.lifecycle_lock:
            if self.opening is not None:
                raise ValueError("preview start in progress")
            running = self.info()["state"] == "running"
            candidate = dict(self.cfg)
            if args is not None:
                candidate.update({key: args[key] for key in PREVIEW_SCHEMA if key in args})
                try:
                    video_settings(candidate, require_transport=False)
                except (ValueError, KeyError, TypeError) as exc:
                    raise ValueError("invalid preview configuration") from exc
                configured = {
                    "state": "configured",
                    "config": {
                        key: candidate.get(key, rule["default"])
                        for key, rule in PREVIEW_SCHEMA.items()
                    },
                }
                if candidate == self.cfg:
                    return configured
                if not running:
                    if self.video is not None or (self.worker and self.worker.is_alive()):
                        raise ValueError("retry stop before configuring preview")
                    with self.lock:
                        self.cfg = candidate
                    return configured
            elif running:
                return self.info()
            self._validate_start(candidate)
            ticket = self.opening = object()

        # No lock across disk I/O. Stop invalidates this specific attempt even
        # if another start has already cleared the worker cancellation event.
        try:
            credentials = self.client.credentials()
        except (OSError, ValueError, KeyError, TypeError, ImportError, RuntimeError) as exc:
            with self.lifecycle_lock:
                if self.opening is ticket:
                    self.opening = None
            raise ValueError("camera credentials unavailable") from exc
        with self.lifecycle_lock:
            if self.opening is not ticket:
                raise ValueError("preview start cancelled")
            self.opening = None
            result = self._launch(candidate, credentials)
            return result if args is None else configured

    def dispatch(self, action: str, args: dict) -> dict:
        if action in ("info", self.name, self.PREFIX):
            return self.info()
        if action == "stop":
            return self.stop()
        if action == "config":
            return self._apply(args)
        if action == "start":
            try:
                return self._apply(None)
            except ValueError as exc:
                return {"state": "error", "error": str(exc)}
        raise ValueError(f"Unsupported {self.name} action: {action}")
