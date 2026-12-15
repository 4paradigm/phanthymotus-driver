"""Opt-in JPEG output for the front camera."""

from __future__ import annotations

import subprocess
import threading
import time

from common.vendor_runtime import tool


_JPEG_LIMIT = 8 * 1024 * 1024


def _jpeg_frames(stream):
    pending = bytearray()
    while chunk := stream.read1(64 * 1024):
        pending.extend(chunk)
        while (end := pending.find(b"\xff\xd9")) >= 0:
            size = end + 2
            if size > _JPEG_LIMIT or not pending.startswith(b"\xff\xd8"):
                raise ValueError("invalid JPEG frame")
            yield bytes(pending[:size])
            del pending[:size]
        if len(pending) > _JPEG_LIMIT:
            raise ValueError("oversized JPEG frame")


class FrontCamera:
    def __init__(self, node, namespace, url):
        from sensor_msgs.msg import CompressedImage

        self.node = node
        self.url = url
        self._image = CompressedImage
        self.topic = f"/{namespace}/lynx_m20/camera_front"
        self.publisher = node.create_publisher(CompressedImage, self.topic, 2)
        self._lock = threading.Lock()
        self._stop_event = threading.Event()
        self._thread = None
        self._process = None
        self._last_frame = None
        self._failure = None

    def get_tool(self):
        return tool("camera_front", "sensor", "山猫 M20 前相机 JPEG 预览",
                    topic_out=[{"topic": self.topic, "format": "image/jpeg"}])

    def start(self):
        # The bundle lifecycle does not start pulling a camera stream.
        pass

    def stop(self):
        with self._lock:
            self._stop_event.set()
            process = self._process
            worker = self._thread
        if process is not None and process.poll() is None:
            process.terminate()
        if worker is not None:
            worker.join(timeout=1)
            if worker.is_alive() and process is not None and process.poll() is None:
                process.kill()
                worker.join(timeout=1)

    def dispatch(self, action, args):
        if action == "start":
            with self._lock:
                if self._thread is None or not self._thread.is_alive():
                    self._stop_event.clear()
                    self._last_frame = None
                    self._failure = None
                    self._thread = threading.Thread(target=self._capture, daemon=True,
                                                    name="m20-front-camera")
                    self._thread.start()
        elif action == "stop":
            self.stop()
        with self._lock:
            active = self._thread is not None and self._thread.is_alive()
            age = None if self._last_frame is None else time.monotonic() - self._last_frame
            if self._stop_event.is_set():
                state = "stopping" if active else "idle"
            elif self._failure is not None:
                state = "unavailable"
            elif not active:
                state = "idle"
            elif age is None:
                state = "waiting"
            else:
                state = "streaming" if age < 3 else "stale"
            return {"state": state, "frame_age_s": age, "error": self._failure,
                    "topic_out": self.get_tool()["topic_out"]}

    def _capture(self):
        command = [
            "ffmpeg", "-nostdin", "-loglevel", "error", "-rtsp_transport", "tcp",
            "-rw_timeout", "5000000", "-i", self.url, "-map", "0:v:0", "-an",
            "-c:v", "mjpeg", "-f", "image2pipe", "pipe:1",
        ]
        process = None
        try:
            process = subprocess.Popen(command, stdin=subprocess.DEVNULL,
                                       stdout=subprocess.PIPE, stderr=subprocess.DEVNULL)
            with self._lock:
                self._process = process
            if not self._stop_event.is_set():
                for frame in _jpeg_frames(process.stdout):
                    if self._stop_event.is_set():
                        break
                    message = self._image()
                    message.header.stamp = self.node.get_clock().now().to_msg()
                    message.format = "jpeg"
                    message.data = frame
                    self.publisher.publish(message)
                    with self._lock:
                        self._last_frame = time.monotonic()
        except FileNotFoundError:
            with self._lock:
                self._failure = "decoder_unavailable"
        except (OSError, ValueError, RuntimeError):
            with self._lock:
                self._failure = "stream_unavailable"
        finally:
            if process is not None:
                if process.poll() is None:
                    process.terminate()
                    try:
                        process.wait(timeout=1)
                    except subprocess.TimeoutExpired:
                        process.kill()
                        process.wait()
                process.stdout.close()
            with self._lock:
                self._process = None
                if not self._stop_event.is_set() and self._failure is None:
                    self._failure = "stream_ended"
