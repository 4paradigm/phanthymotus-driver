"""Publish the Q1's head camera as a live JPEG sensor on the Motus DDS bus."""

import os
import re
import select
import socket
import subprocess
import time
from array import array
from threading import Event, Lock, Thread

from common.camera_info import build as camera_info
from common.vendor_runtime import action_schema, tool
from primebot.q1.camera_isp import (
    ISP_HEIGHT,
    ISP_WIDTH,
    check_isp_device,
    isp_command,
    isp_settings,
    isp_tcp_address,
    stop_capture,
)


FRAME_ID = "primebot_q1_head_camera_optical"
JPEG = "image/jpeg"
FRAME_LIMIT = 4 * 1024 * 1024
FIRST_FRAME_TIMEOUT = 10
FRAME_TIMEOUT = 4
STOP_TIMEOUT = 4
DEVICE_REQUIRED = "Set Q1_CAMERA_ISP_DEVICE for local capture or Q1_CAMERA_ISP_TCP for the onboard relay."
RELAY_WAITING = "Waiting for the Q1 camera relay on the direct wired link."
RELAY_PORT = 15848
LEGACY_RELAY_PORT = 15749


def routed_isp_relay(config):
    from primebot.q1.sdk_network import wired_endpoint

    robot_ip = os.environ.get("Q1_ROBOT_IP") or "10.1.1.100"
    address = isp_tcp_address(f"{robot_ip}:{config.get('relay_port', RELAY_PORT)}")
    try:
        wired = wired_endpoint(robot_ip)
    except (OSError, RuntimeError):
        return None, None
    return (address, (wired[1], 0)) if wired else (None, None)


def jpeg_size(frame):
    # Read the SOF dimensions from the bytes we publish.
    if not frame.startswith(b"\xff\xd8") or not frame.endswith(b"\xff\xd9"):
        raise ValueError("不完整的 JPEG 帧")
    offset = 2
    while offset + 4 < len(frame):
        if frame[offset] != 0xFF:
            break
        marker = frame[offset + 1]
        size = int.from_bytes(frame[offset + 2:offset + 4], "big")
        if size < 2 or offset + 2 + size > len(frame) - 2:
            break
        if marker in (0xC0, 0xC1, 0xC2) and size >= 8:
            height = int.from_bytes(frame[offset + 5:offset + 7], "big")
            width = int.from_bytes(frame[offset + 7:offset + 9], "big")
            if 1 <= width <= 4096 and 1 <= height <= 4096:
                return width, height
            break
        if marker == 0xDA:
            break
        offset += 2 + size
    raise ValueError("JPEG 帧缺少有效的分辨率")


class JpegPipe:
    """Read complete JPEGs with a bounded wait and cooperative stop."""

    def __init__(self, fd, stopping, stderr_fd=None):
        self.fd = fd
        self.stderr_fd = stderr_fd
        self.stopping = stopping
        self.buffer = bytearray()
        self.stderr = bytearray()

    def _drain_stderr(self):
        # Limit work per wakeup so a noisy process cannot starve stop or frame deadlines.
        for _ in range(4):
            if self.stderr_fd is None or not select.select([self.stderr_fd], [], [], 0)[0]:
                break
            chunk = os.read(self.stderr_fd, 4096)
            if not chunk:
                self.stderr_fd = None
                break
            self.stderr.extend(chunk)
            del self.stderr[:-512]

    def _fill(self, deadline):
        watched = [self.fd] if self.stderr_fd is None else [self.fd, self.stderr_fd]
        while not self.stopping.is_set():
            remaining = deadline - time.monotonic()
            if remaining <= 0:
                self._drain_stderr()
                raise TimeoutError("等待相机画面超时")
            ready, _, _ = select.select(watched, [], [], min(remaining, 0.2))
            if self.stderr_fd in ready:
                self._drain_stderr()
                if self.stderr_fd is None:
                    watched = [self.fd]
            if self.fd in ready:
                data = os.read(self.fd, 65536)
                if not data:
                    self._drain_stderr()
                    detail = self.stderr.decode("utf-8", errors="replace").strip()
                    raise EOFError(detail or "相机视频流已断开")
                self.buffer.extend(data)
                return
        raise InterruptedError

    def next_frame(self, timeout):
        deadline = time.monotonic() + timeout
        while True:
            start = self.buffer.find(b"\xff\xd8")
            if start < 0:
                self.buffer[:] = self.buffer[-1:]
            else:
                if start:
                    del self.buffer[:start]
                end = self.buffer.find(b"\xff\xd9", 2)
                size = end + 2 if end >= 0 else len(self.buffer)
                if size > FRAME_LIMIT:
                    raise ValueError("相机帧超过大小限制")
                if end >= 0:
                    frame = bytes(self.buffer[:size])
                    del self.buffer[:size]
                    return frame
            self._fill(deadline)


class CameraRgbCard:
    PREFIX = "camera_rgb"

    def __init__(self, namespace, ros, config):
        from rclpy.node import Node
        from rclpy.qos import QoSProfile, ReliabilityPolicy
        from sensor_msgs.msg import CompressedImage

        self.config = config
        self.isp_device = os.environ.get("Q1_CAMERA_ISP_DEVICE")
        endpoint = os.environ.get("Q1_CAMERA_ISP_TCP", "auto")
        self.auto_relay = endpoint == "auto" and not self.isp_device
        self.isp_tcp = self.isp_source_address = None
        if self.auto_relay:
            self.isp_tcp, self.isp_source_address = routed_isp_relay(config)
        elif endpoint and endpoint != "auto":
            if self.isp_device:
                raise ValueError("Choose one Q1 camera source")
            self.isp_tcp = isp_tcp_address(endpoint)
        self.has_source = bool(self.isp_device or self.isp_tcp)
        self.source_error = None if self.has_source else (RELAY_WAITING if self.auto_relay else DEVICE_REQUIRED)
        self.fps, self.isp_jpeg_quality, self.max_width = isp_settings(
            config, connected=self.has_source, captures=bool(self.isp_device)
        )
        self.autostart = config.get("autostart", True)
        if self.isp_device and not re.fullmatch(r"/dev/(?:q1-camera|video[0-9]+)", self.isp_device):
            raise ValueError("Q1_CAMERA_ISP_DEVICE 必须指定 /dev/q1-camera 或 /dev/videoN")
        if type(self.autostart) is not bool:
            raise ValueError("camera_rgb.autostart 必须为 true 或 false")
        self.topic = f"/{namespace}/{self.PREFIX}"
        self.outputs = [{"topic": self.topic, "format": JPEG}]
        self.node = Node("primebot_q1_camera_rgb", context=ros.ctx_core)
        self.message_type = CompressedImage
        qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)
        self.publisher = self.node.create_publisher(CompressedImage, self.topic, qos)
        self.executor = ros.executor_core
        self.executor.add_node(self.node)

        self.lifecycle_lock = Lock()
        self.data_lock = Lock()
        self.stopping = Event()
        self.thread = None
        self.closed = False
        self.frame_count = 0
        self.last_frame = None
        self.dimensions = (None, None)
        self.error = None

    def _declared_dimensions(self):
        """Return the dimensions fixed by the ISP pipeline before first frame."""
        width = min(self.max_width, ISP_WIDTH)
        height = ISP_HEIGHT * width // (2 * ISP_WIDTH) * 2
        return width, height

    def get_tool(self):
        return tool(
            self.PREFIX, "sensor",
            "PrimeBot Q1 head RGB camera. Streams JPEG frames for canvas preview and vision cards.",
            action_schema({"info": ([], "Show the stream status"), "start": ([], "Start the camera stream"),
                           "stop": ([], "Stop the camera stream")}, {}),
            topic_out=self.outputs,
        )

    def start(self):
        # Automatic relay discovery can race the vendor link coming up. Keep a
        # worker alive in that mode so it retries discovery instead of leaving
        # a registered but permanently idle camera topic.
        if self.autostart and (self.has_source or self.auto_relay):
            self._resume()

    def stop(self):
        with self.lifecycle_lock:
            if not self.closed:
                self._pause()
                self.closed = True
                self.executor.remove_node(self.node)
                self.node.destroy_node()

    def _resume(self):
        with self.lifecycle_lock:
            if self.closed:
                raise RuntimeError("相机已关闭")
            if not self.has_source and not self.auto_relay:
                raise ValueError(DEVICE_REQUIRED)
            if self.thread is not None and self.thread.is_alive():
                if self.stopping.is_set():
                    raise RuntimeError("相机线程仍在停止")
                return
            self._clear_frame()
            self.stopping.clear()
            self.thread = Thread(target=self._stream, name="q1-camera-rgb", daemon=True)
            self.thread.start()

    def _refresh_auto_relay(self):
        if not self.auto_relay or self.isp_tcp:
            return bool(self.isp_tcp)
        self.isp_tcp, self.isp_source_address = routed_isp_relay(self.config)
        self.has_source = bool(self.isp_tcp)
        self.source_error = None if self.has_source else RELAY_WAITING
        return self.has_source

    def _pause(self):
        if self.thread is not None:
            self.stopping.set()
            self.thread.join(timeout=STOP_TIMEOUT)
            if self.thread.is_alive():
                raise RuntimeError("相机线程仍在停止")
            self.thread = None
        self._clear_frame()

    def _clear_frame(self, error=None):
        with self.data_lock:
            self.last_frame = None
            self.dimensions = (None, None)
            self.error = error

    def _publish_frame(self, frame):
        received = time.monotonic()
        msg = self.message_type()
        msg.header.stamp = self.node.get_clock().now().to_msg()
        msg.header.frame_id = FRAME_ID
        dimensions = jpeg_size(frame)
        msg.format = "jpeg"
        # Use the typed array required by ROS 2's uint8 message field.
        msg.data = array("B", frame)
        if self.stopping.is_set():
            return
        self.publisher.publish(msg)
        with self.data_lock:
            self.frame_count += 1
            self.last_frame = received
            self.dimensions = dimensions
            self.error = None

    def _read_frames(self, fd, stderr_fd=None):
        pipe = JpegPipe(fd, self.stopping, stderr_fd)
        timeout = FIRST_FRAME_TIMEOUT
        while not self.stopping.is_set():
            self._publish_frame(pipe.next_frame(timeout))
            timeout = FRAME_TIMEOUT

    def _read_stream(self):
        if getattr(self, "auto_relay", False) and not self.isp_tcp:
            if not self._refresh_auto_relay():
                raise RuntimeError(self.source_error)
        if self.isp_tcp:
            try:
                source = socket.create_connection(self.isp_tcp, timeout=2, source_address=self.isp_source_address)
            except ConnectionRefusedError:
                if not getattr(self, "auto_relay", False) or self.isp_tcp[1] != RELAY_PORT:
                    raise
                # Existing onboard relays use 15749. Keep automatic Orin
                # deployments working when only the driver image is replaced.
                legacy_address = (self.isp_tcp[0], LEGACY_RELAY_PORT)
                source = socket.create_connection(legacy_address, timeout=2, source_address=self.isp_source_address)
                self.isp_tcp = legacy_address
            with source as stream:
                self._read_frames(stream.fileno())
            return
        check_isp_device(self.isp_device)
        command = isp_command(self.isp_device, self.fps, self.isp_jpeg_quality, self.max_width)
        source = subprocess.Popen(command, stdout=subprocess.PIPE, stderr=subprocess.PIPE, bufsize=0)
        try:
            self._read_frames(source.stdout.fileno(), source.stderr.fileno())
        finally:
            stop_capture(source)

    def _stream(self):
        while not self.stopping.is_set():
            try:
                self._read_stream()
            # OSError includes the built-in TimeoutError and InterruptedError.
            except (OSError, EOFError, ValueError, RuntimeError, subprocess.TimeoutExpired) as exc:
                if not self.stopping.is_set():
                    if getattr(self, "auto_relay", False):
                        # Re-resolve the wired interface after a link or relay
                        # restart. The next loop will either reconnect to the
                        # current endpoint or discover a newly available one.
                        self.isp_tcp = self.isp_source_address = None
                        self.has_source = False
                        self.source_error = str(exc) or type(exc).__name__
                    self._clear_frame(str(exc) or type(exc).__name__)
                    self.stopping.wait(1)

    def info(self):
        with self.lifecycle_lock, self.data_lock:
            age = None if self.last_frame is None else time.monotonic() - self.last_frame
            available = self.thread is not None and age is not None and age < FRAME_TIMEOUT
            state = "idle"
            if self.thread is not None:
                state = "running" if available else "reconnecting" if self.error or age is not None else "starting"
            width, height = self.dimensions if available else (None, None)
            declared_width, declared_height = self.dimensions
            if not declared_width or not declared_height:
                declared_width, declared_height = self._declared_dimensions()
            if self.isp_device:
                source_mode = "device"
                source_endpoint = self.isp_device
            elif self.isp_tcp:
                source_mode = "relay"
                source_endpoint = f"{self.isp_tcp[0]}:{self.isp_tcp[1]}"
            else:
                source_mode = "relay" if self.auto_relay else "none"
                source_endpoint = None
            error = self.error if self.has_source else self.source_error
            return {
                "state": state, "available": available, "autostart": self.autostart,
                "has_source": self.has_source, "source_mode": source_mode,
                "source_endpoint": source_endpoint, "thread": self.thread is not None,
                "frame_count": self.frame_count, "width": width, "height": height,
                "capture": "isp", "publish_fps": self.fps,
                "frame_age_ms": round(age * 1000) if age is not None else None,
                "frame_id": FRAME_ID, "stamp_source": "received",
                "error": error,
                "topic_out": self.outputs,
                "camera_info": [camera_info(topic=self.topic, id="primebot/q1/camera_rgb-isp", format=JPEG,
                                            width=declared_width, height=declared_height, source="unknown",
                                            pipeline=["v4l2", "videorate", "scale", "jpeg"])],
            }

    def dispatch(self, action, _args):
        if action == "start":
            self._resume()
            return {**self.info(), "state": "running"}
        elif action == "stop":
            with self.lifecycle_lock:
                self._pause()
        elif action not in ("info", self.PREFIX):
            return None
        return self.info()
