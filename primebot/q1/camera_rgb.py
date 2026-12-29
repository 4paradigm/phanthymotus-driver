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
from primebot.q1.camera_calibration import DEFAULT_FILE, FRAME_ID, Rectifier, load_calibration, optics
from primebot.q1.camera_isp import (
    CLOCK_PROBE, MAX_HANDSHAKE_NS, check_isp_device, isp_command, isp_settings, isp_size, isp_tcp_address, stop_capture,
)


JPEG = "image/jpeg"
FRAME_LIMIT = 4 * 1024 * 1024
FIRST_FRAME_TIMEOUT = 10
FRAME_TIMEOUT = 4
STOP_TIMEOUT = 4
STAMP_TAG = re.compile(rb"\xff\xef\x00\x23Q1TS1:([0-9a-f]{16}):([0-9a-f]{8}):([SE])")
HEADER_CLOCK = "host_realtime"
CLOCK_SAMPLE = re.compile(rb"Q1CLK1:([0-9a-f]{16})\n")
CLOCK_REFRESH_NS = 10_000_000_000  # 100 ppm changes the offset by 1 ms per interval.
CLOCK_EXPIRY_NS = 3 * CLOCK_REFRESH_NS
DEVICE_REQUIRED = "Set Q1_CAMERA_ISP_DEVICE for local capture or Q1_CAMERA_ISP_TCP for the onboard relay."


def routed_isp_relay(config):
    from primebot.q1.sdk_network import wired_endpoint

    robot_ip = os.environ.get("Q1_ROBOT_IP") or "10.1.1.100"
    address = isp_tcp_address(f"{robot_ip}:{config.get('relay_port', 15848)}")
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


def capture_metadata(frame, previous_ns):
    """Unwrap the Q1 APP15 marker. A legacy JPEG has no capture time."""
    tag = STAMP_TAG.match(frame, 2)
    if not tag:
        return frame, 0, None, None
    jpeg = frame[:2] + frame[tag.end():]
    ns = int(tag[1], 16)
    if not previous_ns < ns < (1 << 31) * 1_000_000_000 or ns % 1000:
        return jpeg, 0, None, None
    event = "start_of_exposure" if tag[3] == b"S" else "end_of_frame"
    return jpeg, ns, int(tag[2], 16), event


class JpegPipe:
    """Read complete JPEGs with a bounded wait and cooperative stop."""

    def __init__(self, fd, stopping, stderr_fd=None):
        self.fd = fd
        self.stderr_fd = stderr_fd
        self.stopping = stopping
        self.buffer = bytearray()
        self.stderr = bytearray()
        self.clock_hello = None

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

    def relay_clock(self, connected_ns, hello=None):
        """Bound the relay's boot clock by the connect/send/receive interval."""
        deadline = time.monotonic() + FIRST_FRAME_TIMEOUT
        if hello is not None:
            deadline = (connected_ns + MAX_HANDSHAKE_NS) / 1e9
            while len(self.buffer) < len(hello):
                self._fill(deadline)
            if not self.buffer.startswith(hello):
                return None, 0, None
            del self.buffer[:len(hello)]
        while len(self.buffer) < 24 and self.buffer.find(b"\n") == -1:
            if self.buffer and not self.buffer.startswith(b"Q"):
                break
            self._fill(deadline)
        sample = CLOCK_SAMPLE.match(self.buffer)
        if not sample:
            return None, 0, None  # Old relay. Leave its first JPEG intact for preview.
        board_ns = int(sample[1], 16)
        if board_ns and hello is None:
            # A slow first exchange identifies the session but cannot set its offset.
            self.clock_hello = sample[0]
        del self.buffer[:sample.end()]
        span = time.monotonic_ns() - connected_ns
        if not board_ns or span > MAX_HANDSHAKE_NS:
            return None, 0, span
        # Anchor to the start of the exchange, never to JPEG receipt.
        return connected_ns - board_ns, board_ns, span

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

        self.isp_device = os.environ.get("Q1_CAMERA_ISP_DEVICE")
        endpoint = os.environ.get("Q1_CAMERA_ISP_TCP", "auto")
        self.isp_tcp = self.isp_source_address = None
        if endpoint == "auto" and not self.isp_device:
            self.isp_tcp, self.isp_source_address = routed_isp_relay(config)
        elif endpoint and endpoint != "auto":
            if self.isp_device:
                raise ValueError("Choose one Q1 camera source")
            self.isp_tcp = isp_tcp_address(endpoint)
        self.has_source = bool(self.isp_device or self.isp_tcp)
        self.fps, self.isp_jpeg_quality, self.max_width = isp_settings(
            config, connected=self.has_source, captures=bool(self.isp_device)
        )
        self.autostart = config.get("autostart", True)
        self.calibration_path = config.get("calibration_file", DEFAULT_FILE)
        self.output_size = isp_size(self.max_width)
        self.rectify = config.get("rectify", False)
        if type(self.rectify) is not bool:
            raise ValueError("camera_rgb.rectify 必须为 true 或 false")
        self.calibration = None
        self._load_optics()
        if self.isp_device and not re.fullmatch(r"/dev/(?:q1-camera|video[0-9]+)", self.isp_device):
            raise ValueError("Q1_CAMERA_ISP_DEVICE 必须指定 /dev/q1-camera 或 /dev/videoN")
        if type(self.autostart) is not bool:
            raise ValueError("camera_rgb.autostart 必须为 true 或 false")
        self.topic = f"/{namespace}/{self.PREFIX}"
        self.clock_domain = namespace.strip("/")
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
        self.clock_offset_ns = None if self.isp_tcp else 0
        self.header_ns = None
        self.handshake_ns = None
        self.last_header_ns = 0
        self.last_capture_ns = 0
        self.capture_ns = self.capture_sequence = self.capture_event = None
        self.last_frame = None
        self.dimensions = (None, None)
        self.error = None

    def _load_optics(self):
        # Consumers may cache this declaration before the capture worker runs.
        doc, status = load_calibration(self.calibration_path)
        if doc and self.output_size != (doc["image_width"], doc["image_height"]):
            doc, status = None, "resolution_mismatch"
        self.size_mismatch = False
        if self.calibration == (doc, status):
            return
        self.rectifier = None
        self.rectification_error = None
        if doc and self.rectify and any(doc["distortion_coefficients"]["data"]):
            try:
                self.rectifier = Rectifier(doc)
            except ValueError as exc:
                doc, status = None, "rectification_failed"
                self.rectification_error = str(exc)
        self.calibration = doc, status

    def get_tool(self):
        return tool(
            self.PREFIX, "sensor",
            "PrimeBot Q1 head RGB camera. Streams JPEG frames for canvas preview and vision cards.",
            action_schema({"info": ([], "Show the stream status"), "start": ([], "Start the camera stream"),
                           "stop": ([], "Stop the camera stream")}, {}),
            topic_out=self.outputs,
        )

    def start(self):
        if self.autostart and self.has_source:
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
            if not self.has_source:
                raise ValueError(DEVICE_REQUIRED)
            if self.thread is not None and self.thread.is_alive():
                if self.stopping.is_set():
                    raise RuntimeError("相机线程仍在停止")
                return
            self._clear_frame()
            self.last_capture_ns = 0
            self.last_header_ns = 0
            self._load_optics()
            if self.rectification_error:
                raise ValueError(self.rectification_error)
            self.stopping.clear()
            self.thread = Thread(target=self._stream, name="q1-camera-rgb", daemon=True)
            self.thread.start()

    def _pause(self):
        if self.thread is not None:
            self.stopping.set()
            self.thread.join(timeout=STOP_TIMEOUT)
            if self.thread.is_alive():
                raise RuntimeError("相机线程仍在停止")
            self.thread = None
        self._clear_frame()

    def _clear_frame(self, error=None, *, size_mismatch=False):
        with self.data_lock:
            self.size_mismatch = size_mismatch
            self.header_ns = None
            self.capture_ns = self.capture_sequence = self.capture_event = None
            self.last_frame = None
            self.dimensions = (None, None)
            self.error = error

    def _host_stamp(self, stamp):
        if not stamp or self.clock_offset_ns is None:
            return 0
        capture = stamp + self.clock_offset_ns
        age = time.monotonic_ns() - capture
        if capture <= 0 or age < 0:
            return 0
        # Convert the actual V4L2 event to host Unix time, retaining its age.
        ns = time.time_ns() - age
        return ns if self.last_header_ns < ns < (1 << 31) * 1_000_000_000 else 0

    def _publish_frame(self, frame):
        received = time.monotonic()
        frame, stamp, sequence, event = capture_metadata(frame, self.last_capture_ns)
        msg = self.message_type()
        header_ns = self._host_stamp(stamp)
        msg.header.stamp.sec, msg.header.stamp.nanosec = divmod(header_ns, 1_000_000_000)
        msg.header.frame_id = FRAME_ID
        try:
            dimensions = jpeg_size(frame)
            if self.calibration[0] and dimensions != self.output_size:
                # A consumer may already be using K. Never send incompatible pixels.
                self._clear_frame(
                    f"Q1 RGB resolution mismatch: expected {self.output_size[0]}x{self.output_size[1]}, "
                    f"received {dimensions[0]}x{dimensions[1]}. Check camera_rgb.max_width on the driver and relay.",
                    size_mismatch=True,
                )
                return
            if self.rectifier:
                frame = self.rectifier.apply(frame)
        except ValueError as exc:
            # The JPEG boundary is intact. Keep the stream and its clock sample.
            self._clear_frame(str(exc))
            return
        msg.format = "jpeg"
        # Use the typed array required by ROS 2's uint8 message field.
        msg.data = array("B", frame)
        if self.stopping.is_set():
            return
        self.publisher.publish(msg)
        with self.data_lock:
            self.size_mismatch = False
            if stamp:
                self.last_capture_ns = stamp
            if header_ns:
                self.last_header_ns = header_ns
            self.header_ns = header_ns or None
            self.capture_ns, self.capture_sequence, self.capture_event = stamp or None, sequence, event
            self.frame_count += 1
            self.last_frame = received
            self.dimensions = dimensions
            self.error = None

    def _refresh_clock(self, now, hello):
        # Use a separate socket so the ISP keeps writing complete JPEGs.
        try:
            with socket.create_connection(self.isp_tcp, timeout=MAX_HANDSHAKE_NS / 1e9,
                                          source_address=self.isp_source_address) as probe:
                probe.sendall(CLOCK_PROBE)
                pipe = JpegPipe(probe.fileno(), self.stopping)
                offset, board_ns, span = pipe.relay_clock(now, hello)
        except (OSError, EOFError):
            return False
        with self.data_lock:
            if offset is None or board_ns <= self.last_capture_ns:
                return False
            self.clock_offset_ns, self.handshake_ns = offset, span
        return True

    def _read_frames(self, fd, stderr_fd=None, *, connected_ns=None):
        pipe = JpegPipe(fd, self.stopping, stderr_fd)
        sampled = attempted = connected_ns
        if connected_ns is not None:
            sample = None, 0, None
            try:
                sample = pipe.relay_clock(connected_ns)
            finally:
                # Reset the old session even if the new handshake failed.
                with self.data_lock:
                    self.clock_offset_ns, self.last_capture_ns, self.handshake_ns = sample
        timeout = FIRST_FRAME_TIMEOUT
        while not self.stopping.is_set():
            frame = pipe.next_frame(timeout)
            if pipe.clock_hello:
                now = time.monotonic_ns()
                if now - attempted >= CLOCK_REFRESH_NS:
                    attempted = now
                    if self._refresh_clock(now, pipe.clock_hello):
                        sampled = now
                if now - sampled >= CLOCK_EXPIRY_NS:
                    with self.data_lock:
                        self.clock_offset_ns = None
            self._publish_frame(frame)
            timeout = FRAME_TIMEOUT

    def _read_stream(self):
        if self.isp_tcp:
            connected_ns = time.monotonic_ns()
            with socket.create_connection(self.isp_tcp, timeout=2, source_address=self.isp_source_address) as source:
                self._read_frames(source.fileno(), connected_ns=connected_ns)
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
            size = (width, height) if available else self.output_size
            calibration = (None, "resolution_mismatch") if self.size_mismatch else self.calibration
            fields, calibration_status = optics(calibration, size, self.rectifier)
            rectified = self.rectifier is not None and calibration_status == "valid"
            pipeline = ["v4l2", "primebot/q1/rate_limit", "videoscale", "videoconvert", "jpegenc"]
            if rectified:
                pipeline.extend(["jpegdec", "primebot/q1/undistort", "jpegenc"])
            stamp = self.capture_ns if available else None
            header_ns = self.header_ns if available else None
            # Navigation caches the clock of nonzero ROS headers at startup.
            # The raw V4L2 event below stays relative to the capture board's boot.
            fields["vendor"].update(
                clock_id=HEADER_CLOCK,
                timestamp_semantics="source_capture_mapped",
                clock_reference={"domain_id": self.clock_domain, "clock_id": HEADER_CLOCK,
                                 "timestamp_basis": HEADER_CLOCK},
            )
            return {
                "state": state, "available": available, "autostart": self.autostart,
                "frame_count": self.frame_count, "width": width, "height": height,
                "capture": "isp", "publish_fps": self.fps,
                "frame_age_ms": round(age * 1000) if age is not None else None,
                "frame_id": FRAME_ID,
                "capture_stamp_ns": stamp,
                "capture_event": self.capture_event if stamp else None,
                "header_stamp_ms": header_ns // 1_000_000 if header_ns else None,
                "handshake_ms": self.handshake_ns / 1e6 if available and self.handshake_ns is not None else None,
                "capture_sequence": self.capture_sequence if stamp else None,
                "timestamp_error": "rgb_depth_frame_unverified" if available and not header_ns else None,
                "calibration_status": calibration_status, "rectified": rectified,
                "intrinsics_error": None if calibration_status == "valid" else f"camera_intrinsics_{calibration_status}",
                "error": (self.rectification_error or self.error) if self.has_source else DEVICE_REQUIRED,
                "topic_out": self.outputs,
                "camera_info": [camera_info(topic=self.topic, id="primebot/q1/camera_rgb-isp", format=JPEG,
                                            width=size[0], height=size[1], **fields,
                                            pipeline=pipeline)],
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
