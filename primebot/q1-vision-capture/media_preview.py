"""Publish captured media to the Motus monitor as JPEG frames."""

import subprocess
from pathlib import Path
from threading import Lock, Thread


def jpeg_frames(stream):
    """Read FFmpeg's multipart MJPEG frames using each part's Content-Length."""
    while line := stream.readline(8192):
        if not line.startswith(b"--"):
            continue
        size = None
        while line := stream.readline(8192):
            if not line.strip():
                break
            name, _, value = line.partition(b":")
            if name.lower() == b"content-length":
                size = int(value)
        if not line or size is None or not 0 < size <= 2 * 1024 * 1024:
            return
        frame = stream.read(size)
        if len(frame) != size:
            return
        yield frame


class MediaPreview:
    def __init__(self, namespace, ros):
        from rclpy.node import Node
        from rclpy.qos import DurabilityPolicy, QoSProfile
        from sensor_msgs.msg import CompressedImage

        self.topics = [
            {"topic": f"/{namespace}/vision_capture/photo", "format": "image/jpeg"},
            {"topic": f"/{namespace}/vision_capture/video", "format": "video/mjpeg"},
        ]
        self.node = Node("q1_vision_capture_preview", context=ros.ctx_robot)
        self.message_type = CompressedImage
        self.photo = self.node.create_publisher(
            CompressedImage, self.topics[0]["topic"],
            QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL),
        )
        self.video = self.node.create_publisher(CompressedImage, self.topics[1]["topic"], 2)
        self.lock = Lock()
        self.enabled = False
        self.latest_photo = None
        self.latest_video: Path | None = None
        self.process = None
        self.node.create_timer(2.0, self._refresh_photo)
        ros.executor_robot.add_node(self.node)

    def start(self):
        with self.lock:
            self.enabled = True

    def stop(self):
        with self.lock:
            self.enabled = False
            if self.process is not None:
                self.process.kill()
                self.process = None

    def _publish(self, publisher, data):
        message = self.message_type()
        message.header.stamp = self.node.get_clock().now().to_msg()
        message.format = "jpeg"
        message.data = data
        publisher.publish(message)

    def publish_photo(self, path):
        data = path.read_bytes()
        with self.lock:
            self.latest_photo = data
            if self.enabled:
                self._publish(self.photo, data)

    def _refresh_photo(self):
        with self.lock:
            if self.enabled and self.latest_photo is not None and self.photo.get_subscription_count():
                self._publish(self.photo, self.latest_photo)

    def play(self, path=None):
        with self.lock:
            if path is not None:
                self.latest_video = path
            if not self.enabled:
                return {"error": "vision_capture is stopped"}
            if self.latest_video is None or not self.latest_video.is_file():
                return {"error": "当前没有可回放的录像"}
            if self.process is not None:
                self.process.kill()
            self.process = None
            try:
                process = subprocess.Popen(
                    ["ffmpeg", "-nostdin", "-hide_banner", "-loglevel", "error",
                     "-re", "-i", str(self.latest_video), "-map", "0:v:0", "-an",
                     "-vf", "fps=10,scale=640:-2", "-c:v", "mjpeg",
                     "-threads", "1", "-flush_packets", "1", "-f", "mpjpeg", "pipe:1"],
                    stdout=subprocess.PIPE, stderr=subprocess.DEVNULL,
                )
                self.process = process
                try:
                    Thread(target=self._replay, args=(process,), daemon=True).start()
                except RuntimeError:
                    self.process = None
                    process.kill()
                    process.wait()
                    process.stdout.close()
                    raise
            except (OSError, RuntimeError) as exc:
                return {"error": f"启动录像预览失败：{exc}"}
            return {"state": "playing", "filename": self.latest_video.name}

    def _replay(self, process):
        try:
            with process.stdout as stream:
                for frame in jpeg_frames(stream):
                    with self.lock:
                        if self.process is not process:
                            break
                        self._publish(self.video, frame)
        except (OSError, ValueError, RuntimeError) as exc:
            self.node.get_logger().warning(f"录像预览中断：{exc}")
        finally:
            if process.poll() is None:
                process.kill()
            process.wait()
            with self.lock:
                if self.process is process:
                    self.process = None
