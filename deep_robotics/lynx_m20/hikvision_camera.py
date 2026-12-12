"""HIKMICRO native JPEG preview and snapshot without credential-bearing subprocesses."""
import threading
import time

from common.vendor_runtime import action_schema, tool
from hikvision_client import Client, positive_id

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

    def __init__(self, nodes, namespace, name, cfg, client=None):
        self.nodes, self.name, self.cfg = nodes, name, cfg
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

    def get_tool(self):
        return tool(self.name, "sensor", "Optional native JPEG preview and snapshot",
                    action_schema({"start": ([], "Start native JPEG preview"),
                                   "stop": ([], "Stop preview"),
                                   "info": ([], "Query frame status"),
                                   "snapshot": ([], "Publish one native JPEG")}, {}),
                    topic_out=[{"topic": self.topic, "format": "image/jpeg"},
                               {"topic": self.snapshot_topic, "format": "image/jpeg"}])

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
        msg.data = frame
        msg.header.stamp.sec, msg.header.stamp.nanosec = divmod(time.time_ns(), 1_000_000_000)
        return msg

    def _read(self):
        channel = positive_id(self.cfg.get("snapshot_channel_id"))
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
            return {"state": "running" if running else "idle", "ready": running and age is not None and age <= 3,
                    "frames": self.count, "last_frame_age_s": age, "error": self.error,
                    "retries": self.retries, "preview_dimensions": self.dimensions,
                    "topic_out": self.get_tool()["topic_out"]}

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

    def _loop(self):
        failures = 0
        while not self.cancel.is_set():
            try:
                frame, dimensions = self._read()
                if self.cancel.is_set():
                    break
                self.pub.publish(self._message(frame))
                with self.lock:
                    self.count += 1
                    self.last = time.monotonic()
                    self.dimensions = list(dimensions)
                    self.error = None
                failures = 0
                if self.cancel.wait(0.2):
                    break
            except (OSError, ValueError, KeyError, TypeError, ImportError, RuntimeError):
                failures += 1
                with self.lock:
                    self.retries = failures
                    self.last = None
                    self.error = "native JPEG source unavailable or invalid"
                if failures >= self.MAX_RETRIES or self.cancel.wait(min(2 ** (failures - 1), 4)):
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
            if self.pub is None:
                self.prepare_core()
        except (ValueError, KeyError, TypeError, ImportError, RuntimeError):
            return {"state": "error", "error": "preview source unavailable"}
        with self.lock:
            self.cancel.clear()
            self.count = self.retries = 0
            self.last = self.dimensions = self.error = None
            self.worker = threading.Thread(target=self._loop, daemon=True, name=self.name + "-jpeg")
            self.worker.start()
        return self.info()

    def stop(self):
        with self.lifecycle_lock:
            self.cancel.set()
            worker = self.worker
            if worker:
                worker.join(4)
                if worker.is_alive():
                    return {"state": "error", "error": "preview worker did not stop"}
            with self.lock:
                self.worker = None
                self.last = None
            return self.info()

    def dispatch(self, action, args):
        if action == "info":
            return self.info()
        with self.lifecycle_lock:
            if action == "start":
                return self._open()
            if action == "stop":
                return self.stop()
            if action == "snapshot":
                return self.snapshot()
        return None
