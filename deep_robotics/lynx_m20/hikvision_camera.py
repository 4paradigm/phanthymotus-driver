"""Independent physical camera lanes, continuous preview and native ISAPI snapshots."""
import threading
import time
from array import array

from common.vendor_runtime import action_schema, tool
from hikvision_client import Client, positive_id
from hikvision_video import Video, video_settings

MAX_FRAME = 8 * 1024 * 1024
SOF = {0xc0, 0xc1, 0xc2, 0xc3, 0xc5, 0xc6, 0xc7, 0xc9, 0xca, 0xcb, 0xcd, 0xce, 0xcf}


def jpeg_dimensions(raw):
    if not 4 <= len(raw) <= MAX_FRAME or not raw.startswith(b"\xff\xd8") or not raw.endswith(b"\xff\xd9"):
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
        if marker in (0xd9, 0xda):
            break
        if marker == 1 or 0xd0 <= marker <= 0xd7:
            continue
        if i + 2 > len(raw):
            break
        size = int.from_bytes(raw[i:i+2], "big")
        if size < 2 or i + size > len(raw) - 2:
            break
        if marker in SOF and size >= 8:
            h = int.from_bytes(raw[i+3:i+5], "big")
            w = int.from_bytes(raw[i+5:i+7], "big")
            if 0 < w <= 8192 and 0 < h <= 8192 and w * h <= 32_000_000:
                return w, h
            break
        i += size
    raise ValueError("JPEG dimensions unavailable or invalid")


class Camera:
    MAX_RETRIES = 3
    PREVIEW_SCHEMA = {
        "target_fps": {"type": "integer", "minimum": 1, "maximum": 30, "default": 25},
        "preview_width": {"type": "integer", "minimum": 2, "maximum": 2688, "default": 704},
        "preview_height": {"type": "integer", "minimum": 2, "maximum": 1520, "default": 576},
        "jpeg_fallback": {"type": "boolean", "default": False},
    }

    def __init__(self, nodes, namespace, name, cfg, client=None):
        self.nodes, self.name = nodes, name
        self.cfg = {**cfg, "camera_name": name}
        self.client = client or Client(cfg)
        self.topic = f"/{namespace}/lynx_m20/{name}"
        self.snapshot_topic = self.topic + "/snapshot"
        self.lock = threading.RLock()
        self.lifecycle_lock = threading.RLock()
        self.cancel = threading.Event()
        self.worker = self.pub = self.snapshot_pub = None
        self.count = 0
        self.last = self.dimensions = self.error = None
        self.retries = 0
        self.video = None
        self.source = None
        self.started_at = None
        self.first_frame_s = None
        self.output_bytes = self.decoded = self.dropped = 0
        self.publish_seconds = self.max_publish_seconds = self.max_queue_age = 0.0
        self.metrics_start = self.metrics_last = None

    def get_tool(self):
        definition = tool(self.name, "sensor", "Independent RTSP preview and native JPEG snapshot",
                    action_schema({"start": ([], "Start continuous video preview"),
                                   "stop": ([], "Stop preview"),
                                   "info": ([], "Query frame status"),
                                   "snapshot": ([], "Publish one native JPEG"),
                                   "config": (list(self.PREVIEW_SCHEMA), "Configure preview")}, self.PREVIEW_SCHEMA),
                    topic_out=[{"topic": self.topic, "format": "image/jpeg"},
                               {"topic": self.snapshot_topic, "format": "image/jpeg"}])
        definition["configSchema"] = {"type": "object", "properties": self.PREVIEW_SCHEMA}
        return definition

    def prepare_core(self):
        from sensor_msgs.msg import CompressedImage
        if self.pub is None:
            self.pub = self.nodes.core.create_publisher(CompressedImage, self.topic, 2)
        if self.snapshot_pub is None:
            self.snapshot_pub = self.nodes.core.create_publisher(CompressedImage, self.snapshot_topic, 2)

    def start(self):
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

    def _read(self):
        channel = positive_id(self.cfg.get("snapshot_channel_id"))
        expected = {"inspection_camera": 1, "thermal_camera": 2}.get(self.name)
        if expected and channel // 100 != expected:
            raise ValueError("snapshot channel does not belong to this physical camera")
        frame = self.client.request(f"/ISAPI/Streaming/channels/{channel}/picture", max_bytes=MAX_FRAME)
        return frame, jpeg_dimensions(frame)

    def _publish_snapshot(self, frame):
        if self.snapshot_pub is None:
            self.prepare_core()
        self.snapshot_pub.publish(self._message(frame))

    def info(self):
        with self.lock:
            running = self.worker is not None and self.worker.is_alive() and not self.cancel.is_set()
            age = time.monotonic() - self.last if self.last is not None else None
            duration = (self.metrics_last - self.metrics_start
                        if self.metrics_start is not None and self.metrics_last is not None else 0)
            return {"state": "running" if running else "ready" if self.worker is None and not self.cancel.is_set() else "idle",
                    "ready": running and age is not None and age <= 3,
                    "frames": self.count, "last_frame_age_s": age, "error": self.error,
                    "retries": self.retries, "preview_dimensions": self.dimensions,
                    "source": self.source, "degraded": self.source == "jpeg_fallback",
                    "rtsp_channel_id": self._channel_for_info("rtsp_channel_id"),
                    "snapshot_channel_id": self._channel_for_info("snapshot_channel_id"),
                    "first_frame_s": self.first_frame_s, "output_bytes": self.output_bytes,
                    "output_fps": (self.count - 1) / duration if duration > 0 else None,
                    "decoded_frames": self.decoded + (self.video.frames if self.video else 0),
                    "dropped_frames": self.dropped + (self.video.overwritten if self.video else 0),
                    "buffer_capacity": 1, "max_queue_age_s": self.max_queue_age,
                    "mean_publish_s": self.publish_seconds / self.count if self.count else None,
                    "max_publish_s": self.max_publish_seconds,
                    "topic_out": self.get_tool()["topic_out"]}

    def _channel_for_info(self, key):
        value = self.cfg.get(key)
        return value if type(value) is int else None

    def snapshot(self):
        if self.cfg.get("enabled") is not True:
            return {"state": "error", "error": "disabled"}
        try:
            frame, (w, h) = self._read()
            self._publish_snapshot(frame)
            return {"state": "ready", "dimensions": [w, h], "received_at_ms": int(time.time()*1000),
                    "bytes": len(frame), "source": "native JPEG snapshot",
                    "topic_out": [{"topic": self.snapshot_topic, "format": "image/jpeg"}]}
        except (OSError, ValueError, KeyError, TypeError, ImportError, RuntimeError):
            return {"state": "error", "error": "snapshot unavailable or invalid"}

    def _publish(self, frame, captured, source):
        dimensions = jpeg_dimensions(frame)
        if self.cancel.is_set():
            return
        before = time.monotonic()
        self.pub.publish(self._message(frame))
        now = time.monotonic()
        with self.lock:
            self.count += 1
            self.last = now
            self.dimensions = list(dimensions)
            self.source = source
            self.error = "RTSP unavailable; low-rate JPEG fallback" if source == "jpeg_fallback" else None
            self.output_bytes += len(frame)
            self.publish_seconds += now - before
            self.max_publish_seconds = max(self.max_publish_seconds, now - before)
            self.max_queue_age = max(self.max_queue_age, before - captured)
            if self.metrics_start is None:
                self.metrics_start = now
                self.first_frame_s = now - self.started_at
            self.metrics_last = now

    def _loop(self):
        failures = 0
        while not self.cancel.is_set():
            video = None
            try:
                with self.lock:
                    if self.cancel.is_set():
                        break
                    video = Video(self.cfg, self.client.credentials())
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
                        frame, _ = self._read()
                        self._publish(frame, time.monotonic(), "jpeg_fallback")
                    except (OSError, ValueError, KeyError, TypeError, RuntimeError):
                        with self.lock:
                            self.last = None
                            self.error = "RTSP and JPEG fallback unavailable"
                    if self.cancel.wait(1):
                        break
            if self.cancel.wait(min(2 ** min(failures - 1, 3), 8)):
                break

    def _open(self):
        if self.info()["state"] == "running":
            return self.info()
        if self.cfg.get("enabled") is not True:
            return {"state": "error", "error": "disabled"}
        stopped = self.stop()
        if stopped["state"] == "error":
            return stopped
        try:
            positive_id(self.cfg.get("snapshot_channel_id"))
            video_settings(self.cfg)
            self.client.credentials()
            if self.pub is None:
                self.prepare_core()
        except (OSError, ValueError, KeyError, TypeError, ImportError, RuntimeError):
            return {"state": "error", "error": "preview source unavailable"}
        with self.lock:
            self.cancel.clear()
            self.count = self.retries = 0
            self.last = self.dimensions = self.error = None
            self.source = None
            self.started_at = time.monotonic()
            self.first_frame_s = self.metrics_start = self.metrics_last = None
            self.output_bytes = self.decoded = self.dropped = 0
            self.publish_seconds = self.max_publish_seconds = self.max_queue_age = 0.0
            self.worker = threading.Thread(target=self._loop, daemon=True, name=self.name + "-video")
            self.worker.start()
        return self.info()

    def stop(self):
        with self.lifecycle_lock:
            self.cancel.set()
            with self.lock:
                video = self.video
            if video:
                try:
                    video.close()
                except (OSError, RuntimeError):
                    return {"state": "error", "error": "RTSP decoder did not stop"}
            worker = self.worker
            if worker:
                worker.join(4)
                if worker.is_alive():
                    return {"state": "error", "error": "preview worker did not stop"}
            with self.lock:
                self.worker = None
                self.last = None
            return self.info()

    def _configure(self, args):
        changes = {key: args[key] for key in self.PREVIEW_SCHEMA if key in args}
        candidate = {**self.cfg, **changes}
        try:
            video_settings(candidate)
        except (ValueError, KeyError, TypeError):
            return {"state": "error", "error": "invalid preview configuration"}
        if candidate != self.cfg:
            running = self.info()["state"] == "running"
            if running:
                result = self.stop()
                if result["state"] == "error":
                    return result
            self.cfg = candidate
            if running:
                result = self._open()
                if result["state"] == "error":
                    return result
        return {"state": "configured",
                "config": {key: self.cfg.get(key, schema["default"]) for key, schema in self.PREVIEW_SCHEMA.items()}}

    def dispatch(self, action, args):
        if action == "info":
            return self.info()
        with self.lifecycle_lock:
            if action == "start":
                if any(key in args for key in self.PREVIEW_SCHEMA):
                    result = self._configure(args)
                    if result["state"] == "error":
                        return result
                return self._open()
            if action == "config":
                return self._configure(args)
            if action == "stop":
                return self.stop()
            if action == "snapshot":
                return self.snapshot()
        return None
