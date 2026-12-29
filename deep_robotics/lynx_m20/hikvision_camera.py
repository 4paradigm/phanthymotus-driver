"""Continuous preview for the visible-light camera."""

import logging
import threading
import time
from array import array

from common import camera_info
from common.vendor_runtime import action_schema, tool
from deep_robotics.lynx_m20.hikvision_client import Client
from deep_robotics.lynx_m20.hikvision_video import (
    MAX_FRAME,
    PREVIEW_SCHEMA,
    DecoderCleanupError,
    DecoderUnavailable,
    Video,
    VideoError,
    video_settings,
)

LOG = logging.getLogger(__name__)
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
    STOP_TIMEOUT_S = 2.5

    def __init__(self, nodes, namespace, name, cfg, client=None):
        self.nodes, self.name = nodes, name
        self.cfg = {**cfg, "camera_name": name}
        self.client = client or Client(cfg)
        self.topic = f"/{namespace}/lynx_m20/{name}"
        self.topic_out = [{"topic": self.topic, "format": "image/jpeg"}]
        self._port = camera_info.build(
            topic=self.topic,
            id=f"deeprobotics/lynx-m20/{self.name}",
            format="image/jpeg",
            source="unknown",
            pipeline=[self.name],
            vendor={"note": "HIKMICRO visible-light preview"},
        )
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
        self.metrics_base = 0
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
            # Keep one pending frame in the bridge. Depth 2 applies to ROS publisher QoS.
            self.pub = self.nodes.core.create_publisher(
                CompressedImage, self.topic, 2, latest_only=True
            )

    def start(self) -> None:
        # Bundle startup must not open the camera. Only an explicit start may do so.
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

    def info(self) -> dict:
        with self.lock:
            alive = self.worker is not None and self.worker.is_alive()
            cancelled = self.cancel.is_set()
            running = alive and not cancelled
            age = time.monotonic() - self.last if self.last is not None else None
            duration = self.last - self.metrics_start if age is not None else 0
            channel = self.cfg.get("rtsp_channel_id")
            width, height = self.dimensions or (None, None)
            if running:
                state = "running"
            elif self.error or self.video is not None or (
                self.worker is not None and (alive or not cancelled)
            ):
                state = "error"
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
                "rtsp_channel_id": channel if type(channel) is int else None,
                "first_frame_s": self.first_frame_s,
                "output_bytes": self.output_bytes,
                "output_fps": (self.count - self.metrics_base) / duration if duration > 0 else None,
                "decoded_frames": self.decoded + (self.video.frames if self.video else 0),
                "dropped_frames": self.dropped + (self.video.overwritten if self.video else 0),
                "max_queue_age_s": self.max_queue_age,
                "camera_info": [{**self._port, "width": width, "height": height}],
                "topic_out": self.topic_out,
            }

    def _publish(self, frame: bytes, captured: float) -> None:
        dimensions = jpeg_dimensions(frame)
        if self.cancel.is_set():
            return
        queue_age = time.monotonic() - captured
        try:
            self.pub.publish(self._message(frame))
        except Exception:
            # The next frame can still be delivered over this same RTSP connection.
            with self.lock:
                self.last = None
                self.error = "preview publish failed"
                self.dropped += 1
            return
        now = time.monotonic()
        with self.lock:
            self.count += 1
            if self.last is None:
                self.metrics_start = now
                self.metrics_base = self.count
            self.last = now
            self.dimensions = list(dimensions)
            self.source = "rtsp"
            self.error = None
            self.output_bytes += len(frame)
            self.max_queue_age = max(self.max_queue_age, queue_age)
            if self.first_frame_s is None:
                self.first_frame_s = now - self.started_at

    def _credentials(self):
        try:
            return self.client.credentials()
        except Exception:
            raise VideoError("camera credentials unavailable") from None

    def _close_video(self, video) -> bool:
        try:
            video.close()
        except Exception:
            # Keep ownership for a later stop without overwriting the first failure.
            return False
        with self.lock:
            if self.video is video:
                self.decoded += video.frames
                self.dropped += video.overwritten
                self.video = None
        return True

    def _loop(self, credentials=None, decoder=None) -> None:
        failures = 0
        while not self.cancel.is_set():
            video = None
            reason = None
            close_failed = False
            try:
                with self.lock:
                    if self.cancel.is_set():
                        break
                    cfg = dict(self.cfg)
                # Credential file I/O and child-process creation must not hold
                # the state lock. stop() can therefore cancel a slow open.
                if credentials is None:
                    credentials = self._credentials()
                if self.cancel.is_set():
                    break
                try:
                    video = Video(cfg, credentials, decoder)
                finally:
                    credentials = None
                with self.lock:
                    # Retain ownership even if stop raced with a slow open.
                    # The finally block closes it or preserves it for a retry.
                    self.video = video
                while not self.cancel.is_set():
                    sample = video.next_frame()
                    if sample is not None:
                        self._publish(*sample)
                        failures = 0
            except (DecoderCleanupError, DecoderUnavailable) as exc:
                # A missing runtime or an unreaped child requires intervention.
                reason = str(exc)
                with self.lock:
                    if isinstance(exc, DecoderCleanupError):
                        self.video = exc.video
                    self.last = None
                    self.error = reason
                LOG.warning("inspection_camera: %s", reason)
                break
            except Exception as exc:
                # Only VideoError contains a fixed, operator-safe diagnostic.
                reason = str(exc) if isinstance(exc, VideoError) else None
                if not self.cancel.is_set():
                    failures += 1
                    diagnostic = reason or "RTSP source unavailable or invalid"
                    with self.lock:
                        self.retries += 1
                        self.last = None
                        self.error = f"{diagnostic}; reconnecting"
                    if failures == 1 or failures % 100 == 0:
                        LOG.warning("inspection_camera: %s (retry %d)", diagnostic, failures)
            finally:
                if video is not None and not self._close_video(video):
                    close_failed = True
                    with self.lock:
                        self.error = "RTSP decoder did not stop"
                        if reason:
                            self.error = f"{reason}; {self.error}"
            if close_failed or self.cancel.is_set():
                break
            if self.cancel.wait(min(2 ** min(failures - 1, 3), 8)):
                break

    def _start_error(self, reason: str) -> ValueError:
        # Called under lifecycle_lock for the current attempt only. A rejected
        # live config must not replace a running or unreaped worker's diagnosis.
        with self.lock:
            if self.worker is None and self.video is None:
                self.error = reason
        return ValueError(reason)

    def _validate_start(self, cfg: dict) -> None:
        if cfg.get("enabled") is not True:
            raise self._start_error("disabled")
        if self.pub is None:
            raise self._start_error("preview publisher not registered")
        if cfg.get("allow_insecure_rtsp") is not True:
            raise self._start_error("RTSP not authorized")
        try:
            video_settings(cfg)
        except (ValueError, KeyError, TypeError) as exc:
            raise self._start_error("invalid preview settings") from exc

    def _launch(self, cfg: dict, credentials, decoder) -> dict:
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
                    target=self._loop, args=(credentials, decoder), daemon=True, name=self.name + "-video"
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
            elif video is not None:
                # A prior close failed. Retry only after the worker exited.
                self._close_video(video)
            with self.lock:
                if self.video is not None:
                    return self._stop_error(self.error or "RTSP decoder did not stop")
                self.worker = None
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
            decoder = Video.prepare_decoder()
            with self.lifecycle_lock:
                if self.opening is not ticket:
                    raise ValueError("preview start cancelled")
            credentials = self._credentials()
        except VideoError as exc:
            with self.lifecycle_lock:
                if self.opening is not ticket:
                    raise ValueError("preview start cancelled") from None
                self.opening = None
                raise self._start_error(str(exc)) from None
        with self.lifecycle_lock:
            if self.opening is not ticket:
                raise ValueError("preview start cancelled")
            self.opening = None
            result = self._launch(candidate, credentials, decoder)
            return result if args is None else configured

    def dispatch(self, action: str, args: dict) -> dict:
        if action in ("info", self.name):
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
