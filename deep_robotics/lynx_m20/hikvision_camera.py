"""On-demand visible-light preview for the M20 Pro."""

import logging
import threading
import time
from array import array

from common import camera_info
from common.vendor_runtime import action_schema, tool
from deep_robotics.lynx_m20.hikvision_config import credentials_from_config
from deep_robotics.lynx_m20.hikvision_video import (
    PREVIEW_SCHEMA, DecoderUnavailable, Video, VideoError, prepare_decoder, video_settings,
)

LOG = logging.getLogger(__name__)


def _credentials(cfg):
    try:
        return credentials_from_config(cfg)
    except Exception:
        raise VideoError("camera credentials unavailable") from None


class Camera:
    name = "inspection_camera"
    STOP_TIMEOUT_S = 2.5
    READY_WINDOW_S = 3 / PREVIEW_SCHEMA["target_fps"]["minimum"]

    def __init__(self, nodes, namespace, cfg):
        self.nodes, self.cfg = nodes, cfg.copy()
        self.topic = f"/{namespace}/lynx_m20/{self.name}"
        self.topic_out = [{"topic": self.topic, "format": "image/jpeg"}]
        self._port = camera_info.build(
            topic=self.topic, id=f"deeprobotics/lynx-m20/{self.name}", format="image/jpeg",
            source="unknown", pipeline=[self.name], vendor={"note": "HIKMICRO visible-light preview"},
        )
        self.lifecycle = threading.RLock()
        self.lock = threading.RLock()
        self.cancel = threading.Event()
        self.pub = self.opening = self.worker = self.video = None
        self.last = self.dimensions = self.error = None
        self._reset_metrics()

    def _reset_metrics(self):
        self.count = self.retries = self.decoded = self.dropped = self.output_bytes = 0
        self.started_at = time.monotonic()
        self.first_frame_s = self.metrics_start = None
        self.metrics_base = 0
        self.max_queue_age = 0.0

    def get_tool(self) -> dict:
        schema = action_schema({
            "start": ([], "Start continuous video preview"),
            "stop": ([], "Stop preview"),
            "info": ([], "Query frame status"),
            "config": (list(PREVIEW_SCHEMA), "Configure preview"),
        }, PREVIEW_SCHEMA)
        definition = tool(
            self.name, "sensor", "Continuous video from one physical camera", schema, topic_out=self.topic_out
        )
        definition["configSchema"] = {"type": "object", "properties": PREVIEW_SCHEMA}
        return definition

    def prepare_core(self):
        from sensor_msgs.msg import CompressedImage

        if self.pub is None:
            self.image_type = CompressedImage
            self.pub = self.nodes.core.create_publisher(CompressedImage, self.topic, 2, latest_only=True)

    def start(self):
        """Bundle startup registers the card. Only the explicit start action opens RTSP."""

    def info(self) -> dict:
        with self.lock:
            alive = self.worker is not None and self.worker.is_alive()
            running = alive and not self.cancel.is_set()
            if running:
                state = "running"
            elif alive and not self.error:
                state = "stopping"
            elif self.error or self.video or (self.worker and not self.cancel.is_set()):
                state = "error"
            else:
                state = "idle"
            bridge_error = self.nodes.core.errors().get(self.topic) if running else None
            age = time.monotonic() - self.last if self.last is not None else None
            duration = self.last - self.metrics_start if age is not None else 0
            width, height = self.dimensions or (None, None)
            channel = self.cfg.get("rtsp_channel_id")
            return {
                "state": state, "error": self.error or bridge_error,
                "ready": running and not bridge_error and age is not None and age <= self.READY_WINDOW_S,
                "frames": self.count, "last_frame_age_s": age, "retries": self.retries,
                "preview_dimensions": self.dimensions, "source": "rtsp" if self.dimensions else None,
                "rtsp_channel_id": channel if type(channel) is int else None,
                "first_frame_s": self.first_frame_s, "output_bytes": self.output_bytes,
                "output_fps": (self.count - self.metrics_base) / duration if duration > 0 else None,
                "decoded_frames": self.decoded + (self.video.frames if self.video else 0),
                "dropped_frames": self.dropped + (self.video.overwritten if self.video else 0),
                "max_queue_age_s": self.max_queue_age,
                "camera_info": [{**self._port, "width": width, "height": height}],
                "topic_out": self.topic_out,
            }

    def _publish(self, frame, dimensions, captured):
        queue_age = time.monotonic() - captured
        try:
            msg = self.image_type()
            msg.format = "jpeg"
            msg.data = array("B", frame)  # Avoid per-byte validation in ROS Humble.
            msg.header.stamp.sec, msg.header.stamp.nanosec = divmod(time.time_ns(), 1_000_000_000)
            accepted = self.pub.publish(msg)
        except Exception:
            accepted = False
        with self.lock:
            if accepted is False:
                self.last, self.error = None, "preview publish failed"
                self.dropped += 1
                return
            now = time.monotonic()
            self.count += 1
            if self.last is None:
                self.metrics_start, self.metrics_base = now, self.count
            if self.first_frame_s is None:
                self.first_frame_s = now - self.started_at
            self.last, self.dimensions, self.error = now, list(dimensions), None
            self.output_bytes += len(frame)
            self.max_queue_age = max(self.max_queue_age, queue_age)

    def _close_video(self):
        # Only the worker closes a live stream. stop() may retry after it exits.
        try:
            self.video.close()
        except Exception:
            return False
        with self.lock:
            self.decoded += self.video.frames
            self.dropped += self.video.overwritten
            self.video = None
        return True

    def _loop(self, manifest, credentials, decoder):
        manifest["decoder_dir"] = decoder.name if decoder else None
        failures = 0
        while not self.cancel.is_set():
            reason = None
            try:
                credentials = credentials or _credentials(self.cfg)
                if self.cancel.is_set():
                    break
                self.video = Video()
                for sample in self.video.samples(manifest, credentials, self.cancel):
                    if self.cancel.is_set():
                        break
                    self._publish(*sample)
                    failures = 0
            except Exception as exc:
                if self.cancel.is_set():
                    break
                # libav and file errors may include credentials. Only expose fixed messages.
                reason = str(exc) if isinstance(exc, VideoError) else "RTSP source unavailable or invalid"
                with self.lock:
                    self.last, self.error = None, reason
                    if isinstance(exc, DecoderUnavailable):
                        LOG.warning("inspection_camera: %s", reason)
                        break
                    self.retries += 1
                    self.error += "; reconnecting"
                failures += 1
                if failures == 1 or failures % 100 == 0:
                    LOG.warning("inspection_camera: %s (retry %d)", reason, failures)
            finally:
                credentials = None
                if self.video and not self._close_video():
                    with self.lock:
                        self.error = (f"{reason}; " if reason else "") + "RTSP decoder did not stop"
            if self.video or self.cancel.is_set() or self.cancel.wait(2 ** min(failures - 1, 3)):
                break

    def stop(self) -> dict:
        with self.lifecycle:
            self.opening = None
            self.cancel.set()
            if self.worker and self.worker.is_alive():
                self.worker.join(self.STOP_TIMEOUT_S)
            elif self.video:
                self._close_video()
            with self.lock:
                if self.worker and self.worker.is_alive():
                    self.error = "preview worker did not stop"
                elif self.video:
                    self.error = self.error or "RTSP decoder did not stop"
                else:
                    self.worker = self.last = self.error = self.dimensions = None
                return self.info()

    def _launch(self, cfg, manifest, credentials, decoder):
        stopped = self.stop()
        if stopped["state"] == "error":
            raise ValueError(stopped["error"])
        with self.lock:
            self.cancel.clear()
            self._reset_metrics()
            try:
                self.worker = threading.Thread(
                    target=self._loop, args=(manifest, credentials, decoder), daemon=True, name=self.name + "-video"
                )
                self.worker.start()
            except (OSError, RuntimeError) as exc:
                self.worker = None
                self.error = "preview worker could not start"
                raise ValueError(self.error) from exc
            self.cfg = cfg
            return self.info()

    def _start_error(self, reason):
        with self.lock:
            if self.worker is None and self.video is None:
                self.error = reason
        return ValueError(reason)

    def _apply(self, args: dict | None) -> dict:
        # A running stream survives a failed config preflight.
        with self.lifecycle:
            if self.opening is not None:
                raise ValueError("preview start in progress")
            status = self.info()
            running = status["state"] == "running"
            if args is None and running:
                return status
            updates = args or {}
            cfg = self.cfg | {key: updates[key] for key in PREVIEW_SCHEMA if key in updates}
            try:
                manifest = video_settings(cfg)
            except (ValueError, KeyError, TypeError):
                if args is not None:
                    raise ValueError("invalid preview configuration") from None
                raise self._start_error("invalid preview settings") from None
            if args is not None:
                configured = {"state": "configured", "config": manifest["settings"]}
                if cfg == self.cfg:
                    return configured
                if not running:
                    if self.video or (self.worker and self.worker.is_alive()):
                        raise ValueError("retry stop before configuring preview")
                    self.cfg = cfg
                    return configured
            if cfg.get("enabled") is not True:
                raise self._start_error("disabled")
            if self.pub is None:
                raise self._start_error("preview publisher not registered")
            if cfg.get("allow_insecure_rtsp") is not True:
                raise self._start_error("RTSP not authorized")
            ticket = self.opening = object()

        # Disk I/O runs unlocked. Check ownership again before replacing the live stream.
        error = None
        try:
            decoder = prepare_decoder()
            if self.opening is ticket:
                credentials = _credentials(cfg)
        except Exception as exc:
            error = str(exc) if isinstance(exc, VideoError) else DecoderUnavailable.MESSAGE
        with self.lifecycle:
            if self.opening is not ticket:
                raise ValueError("preview start cancelled")
            self.opening = None
            if error is not None:
                raise self._start_error(error)
            result = self._launch(cfg, manifest, credentials, decoder)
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
