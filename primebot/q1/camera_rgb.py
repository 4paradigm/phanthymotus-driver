"""Publish the Q1's head camera as a live JPEG sensor on the Motus DDS bus."""

import os
import re
import select
import stat
import subprocess
import time
from array import array
from pathlib import Path
from threading import Condition, Event, Lock, Thread

from common.camera_info import build as camera_info
from common.vendor_runtime import action_schema, tool


CAMERA_ID = "head_monocular_centra"
FRAME_ID = "primebot_q1_head_camera_optical"
JPEG = "image/jpeg"
FRAME_LIMIT = 4 * 1024 * 1024
FIRST_FRAME_TIMEOUT = 10
FRAME_TIMEOUT = 4
STOP_TIMEOUT = 4
MAX_PENDING_AGE = 0.25
BOUNDARY = b"--ffmpeg"
ISP_WIDTH = 960
ISP_HEIGHT = 696
ISP_CAPS = f"video/x-raw,format=NV12,width={ISP_WIDTH},height={ISP_HEIGHT}"


def jpeg_size(frame):
    # FFmpeg encodes these frames. Read the SOF dimensions from the bytes we publish.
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


class MjpegPipe:
    """Read the bounded MIME frames written by the JPEG muxer."""

    def __init__(self, fd, stopping):
        self.fd = fd
        self.stopping = stopping
        self.buffer = bytearray()

    def _fill(self, deadline):
        while not self.stopping.is_set():
            remaining = deadline - time.monotonic()
            if remaining <= 0:
                raise TimeoutError("等待相机画面超时")
            if select.select([self.fd], [], [], min(remaining, 0.2))[0]:
                data = os.read(self.fd, 65536)
                if not data:
                    raise EOFError("相机视频流已断开")
                self.buffer.extend(data)
                return
        raise InterruptedError

    def _line(self, deadline):
        while True:
            end = self.buffer.find(b"\r\n")
            if 0 <= end <= 128:
                line = bytes(self.buffer[:end])
                del self.buffer[:end + 2]
                return line
            if len(self.buffer) > 129:
                raise ValueError("相机帧头超过长度限制")
            self._fill(deadline)

    def next_frame(self, timeout):
        deadline = time.monotonic() + timeout
        boundary = self._line(deadline)
        if not boundary:
            boundary = self._line(deadline)
        if boundary != BOUNDARY or self._line(deadline).lower() != b"content-type: image/jpeg":
            raise ValueError("相机输出缺少 JPEG 帧头")
        key, _, value = self._line(deadline).partition(b":")
        length = value.strip()
        if key.lower() != b"content-length" or not length.isdigit() or len(length) > 7:
            raise ValueError("相机帧长度无效")
        size = int(length)
        if not 4 <= size <= FRAME_LIMIT or self._line(deadline):
            raise ValueError("相机帧超过大小限制或帧头无效")
        while len(self.buffer) < size:
            self._fill(deadline)
        frame = bytes(self.buffer[:size])
        del self.buffer[:size]
        return frame


class IspJpegPipeline:
    """Appsink input and a separate encoder, joined by the card's one-frame slot."""

    def __init__(self, source, fps, quality, output_size):
        import gi

        gi.require_version("Gst", "1.0")
        from gi.repository import Gst

        Gst.init(None)
        self.gst = Gst
        self.capture = Gst.parse_launch(
            f"v4l2src device={source} io-mode=mmap ! {ISP_CAPS},framerate=30/1 "
            f"! videorate drop-only=true max-rate={fps} ! video/x-raw,framerate={fps}/1 "
            "! appsink name=raw sync=false max-buffers=1 drop=true enable-last-sample=false"
        )
        width, height = output_size
        self.encoder = Gst.parse_launch(
            "appsrc name=input is-live=true format=time "
            f"! videoscale ! video/x-raw,width={width},height={height} ! jpegenc quality={quality} "
            "! appsink name=jpeg sync=false max-buffers=1 drop=true enable-last-sample=false"
        )
        self.raw = self.capture.get_by_name("raw")
        self.encoder_input = self.encoder.get_by_name("input")
        self.jpeg = self.encoder.get_by_name("jpeg")

    def start(self, pipeline):
        if pipeline.set_state(self.gst.State.PLAYING) == self.gst.StateChangeReturn.FAILURE:
            self.check_bus(pipeline)
            raise RuntimeError("无法启动 GStreamer 相机管线")

    def stop(self, pipeline):
        pipeline.set_state(self.gst.State.NULL)

    def check_bus(self, pipeline):
        gst = self.gst
        message = pipeline.get_bus().pop_filtered(gst.MessageType.ERROR | gst.MessageType.EOS)
        if message is not None:
            if message.type == gst.MessageType.ERROR:
                error, _ = message.parse_error()
                raise RuntimeError(error.message)
            raise EOFError("相机管线已结束")

    def capture_sample(self):
        self.check_bus(self.capture)
        return self.raw.emit("try-pull-sample", self.gst.SECOND // 10)

    def encode(self, sample):
        gst = self.gst
        if self.encoder_input.emit("push-sample", sample) != gst.FlowReturn.OK:
            self.check_bus(self.encoder)
            raise RuntimeError("JPEG 编码器拒绝输入帧")
        jpeg_sample = self.jpeg.emit("try-pull-sample", gst.SECOND // 4)
        if jpeg_sample is None:
            self.check_bus(self.encoder)
            raise TimeoutError("等待 JPEG 编码超时")
        jpeg_buffer = jpeg_sample.get_buffer()
        return jpeg_buffer.extract_dup(0, jpeg_buffer.get_size())


class CameraRgbCard:
    PREFIX = "camera_rgb"

    def __init__(self, namespace, ros, config):
        from rclpy.node import Node
        from rclpy.qos import QoSProfile, ReliabilityPolicy
        from sensor_msgs.msg import CompressedImage

        host = os.environ.get("Q1_CAMERA_HOST") or config["host"]
        if not isinstance(host, str) or not re.fullmatch(r"[A-Za-z0-9][A-Za-z0-9.-]{0,252}", host):
            raise ValueError("Q1_CAMERA_HOST 应为 IPv4 地址或主机名")
        self.isp_device = os.environ.get("Q1_CAMERA_ISP_DEVICE")
        self.fps = config["isp_fps"] if self.isp_device else config["fps"]
        self.isp_jpeg_quality = config["isp_jpeg_quality"]
        self.isp_pipeline = config["isp_pipeline"]
        self.max_width = config["max_width"]
        self.autostart = config["autostart"]
        if self.isp_device:
            if isp_fps := os.environ.get("Q1_CAMERA_ISP_FPS"):
                self.fps = int(isp_fps)
            if quality := os.environ.get("Q1_CAMERA_ISP_JPEG_QUALITY"):
                self.isp_jpeg_quality = int(quality)
        fps_limit = 30 if self.isp_device else 10
        if type(self.fps) is not int or not 1 <= self.fps <= fps_limit:
            raise ValueError(f"当前相机模式的 fps 必须是 1–{fps_limit} 的整数")
        if self.isp_device and not re.fullmatch(r"/dev/(?:q1-camera|video[0-9]+)", self.isp_device):
            raise ValueError("Q1_CAMERA_ISP_DEVICE 必须指定 /dev/q1-camera 或 /dev/videoN")
        if self.isp_device and (type(self.isp_jpeg_quality) is not int or not 1 <= self.isp_jpeg_quality <= 100):
            raise ValueError("camera_rgb.isp_jpeg_quality 必须是 1–100 的整数")
        if self.isp_device and self.isp_pipeline not in ("gst_jpeg", "latest_raw"):
            raise ValueError("camera_rgb.isp_pipeline 必须为 gst_jpeg 或 latest_raw")
        if type(self.max_width) is not int or not 320 <= self.max_width <= 1920 or self.max_width % 2:
            raise ValueError("camera_rgb.max_width 必须是 320–1920 的偶数")
        if type(self.autostart) is not bool:
            raise ValueError("camera_rgb.autostart 必须为 true 或 false")
        width = min(self.max_width, ISP_WIDTH)
        self.isp_output_size = (width, ISP_HEIGHT * width // (2 * ISP_WIDTH) * 2)
        self.command = self._isp_command() if self.isp_device else [
            "ffmpeg", "-nostdin", "-hide_banner", "-loglevel", "error",
            "-threads", "1", "-fflags", "nobuffer+discardcorrupt", "-flags", "low_delay",
            "-probesize", "131072", "-analyzeduration", "400000", "-fpsprobesize", "0",
            "-max_delay", "0", "-rtsp_transport", "tcp",
            "-i", f"rtsp://{host}:2554/live_{CAMERA_ID}",
            "-map", "0:v:0", "-an",
            "-vf", f"scale=w='min({self.max_width},iw)':h=-2:flags=fast_bilinear",
            "-vsync", "0", "-c:v", "mjpeg", "-q:v", "7", "-threads", "2",
            "-flush_packets", "1", "-f", "mpjpeg", "pipe:1",
        ]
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
        self.frame_ready = Condition(self.data_lock)
        self.stopping = Event()
        self.thread = None
        self.publish_thread = None
        self.raw_pipeline = None
        self.closed = False
        self.pending_frame = None
        self.frame_generation = 0
        self.frame_count = 0
        self.dropped_frames = 0
        self.last_queue_ms = None
        self.last_frame = None
        self.dimensions = (None, None)
        self.error = None

    def _isp_command(self):
        width, height = self.isp_output_size
        return [
            "gst-launch-1.0", "-q", "v4l2src", f"device={self.isp_device}", "io-mode=mmap",
            "!", f"{ISP_CAPS},framerate=30/1",
            "!", "queue", "leaky=downstream", "max-size-buffers=1", "max-size-bytes=0", "max-size-time=0",
            "!", "videorate", "drop-only=true", f"max-rate={self.fps}",
            "!", f"video/x-raw,framerate={self.fps}/1",
            "!", "videoscale", "!", f"video/x-raw,width={width},height={height}",
            "!", "jpegenc", f"quality={self.isp_jpeg_quality}", "!", "multipartmux", "boundary=ffmpeg",
            "!", "fdsink", "fd=1", "sync=false",
        ]

    def get_tool(self):
        return tool(
            self.PREFIX, "sensor",
            "PrimeBot Q1 head RGB camera. Streams JPEG frames for canvas preview and vision cards.",
            action_schema({"info": ([], "Show the stream status"), "start": ([], "Start the camera stream"),
                           "stop": ([], "Stop the camera stream")}, {}),
            topic_out=self.outputs,
        )

    def start(self):
        if self.autostart:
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
            if self.thread is not None and self.stopping.is_set():
                if self.thread.is_alive() or self.publish_thread.is_alive():
                    raise RuntimeError("相机线程仍在停止")
                self._pause()
            if self.thread is None:
                if self.isp_device and self.isp_pipeline == "latest_raw":
                    self._check_isp_device()
                    self.raw_pipeline = IspJpegPipeline(
                        self.isp_device, self.fps, self.isp_jpeg_quality, self.isp_output_size)
                self.stopping.clear()
                self.thread = Thread(target=self._stream, name="q1-camera-rgb", daemon=True)
                self.publish_thread = Thread(target=self._publish_frames, name="q1-camera-publisher", daemon=True)
                self.publish_thread.start()
                self.thread.start()

    def _pause(self):
        if self.thread is not None:
            self.stopping.set()
            with self.frame_ready:
                self.frame_ready.notify()
            deadline = time.monotonic() + STOP_TIMEOUT
            for worker in (self.thread, self.publish_thread):
                worker.join(timeout=max(0.0, deadline - time.monotonic()))
            if self.thread.is_alive() or self.publish_thread.is_alive():
                raise RuntimeError("相机线程仍在停止")
            self.thread = None
            self.publish_thread = None
            self.raw_pipeline = None
        self._clear_frame()

    def _clear_frame(self, error=None):
        with self.data_lock:
            self.frame_generation += 1
            self.pending_frame = None
            self.last_frame = None
            self.last_queue_ms = None
            self.dimensions = (None, None)
            self.error = error

    def _accept_frame(self, frame, dimensions):
        received = time.monotonic()
        stamp = self.node.get_clock().now().to_msg()
        # Leave just one frame for the worker. In latest_raw mode, frames overwritten
        # here never use time on the JPEG encoder.
        with self.frame_ready:
            if self.pending_frame is not None:
                self.dropped_frames += 1
            self.pending_frame = (frame, dimensions, received, stamp)
            self.frame_ready.notify()

    def _publish_frames(self):
        if self.raw_pipeline is None:
            self._publish_loop()
            return
        pipeline = self.raw_pipeline
        while not self.stopping.is_set():
            try:
                pipeline.start(pipeline.encoder)
                self._publish_loop(pipeline.encode)
            except (OSError, EOFError, RuntimeError) as exc:
                self._clear_frame(str(exc) or type(exc).__name__)
                self.stopping.wait(0.25)
            finally:
                pipeline.stop(pipeline.encoder)

    def _publish_loop(self, encode=None):
        # The ISP pipeline limits real input frames before JPEG encoding.
        interval = 0 if self.isp_device else 1 / self.fps
        next_publish = 0.0
        while not self.stopping.is_set():
            with self.frame_ready:
                self.frame_ready.wait_for(lambda: self.pending_frame is not None or self.stopping.is_set())
                wait = next_publish - time.monotonic()
                if wait > 0 and not self.stopping.is_set():
                    self.frame_ready.wait_for(self.stopping.is_set, timeout=wait)
            try:
                started = time.monotonic()
                if self._publish_latest(encode):
                    next_publish = started + interval
            except (OSError, EOFError, RuntimeError) as exc:
                if encode is not None:
                    raise
                self._clear_frame(str(exc) or type(exc).__name__)
                self.stopping.wait(0.25)

    def _publish_latest(self, encode):
        with self.data_lock:
            if self.stopping.is_set():
                return False
            pending = self.pending_frame
            self.pending_frame = None
            generation = self.frame_generation
        if pending is None:
            return False
        frame, dimensions, received, stamp = pending
        age = time.monotonic() - received
        if age > MAX_PENDING_AGE:
            with self.data_lock:
                self.dropped_frames += 1
            return False
        if encode is not None:
            frame = encode(frame)
            if time.monotonic() - received > MAX_PENDING_AGE:
                with self.data_lock:
                    self.dropped_frames += 1
                return False
        msg = self.message_type()
        msg.header.stamp = stamp
        msg.header.frame_id = FRAME_ID
        msg.format = "jpeg"
        # ROS 2's uint8 array setter accepts a typed array directly.
        msg.data = array("B", frame)
        with self.data_lock:
            if self.stopping.is_set() or generation != self.frame_generation:
                return False
        # Capture and error recovery must be able to proceed during a DDS write.
        self.publisher.publish(msg)
        with self.data_lock:
            self.frame_count += 1
            if self.stopping.is_set() or generation != self.frame_generation:
                return False
            self.last_frame = time.monotonic()
            self.last_queue_ms = round(age * 1000)
            self.dimensions = dimensions
            self.error = None
        return True

    def _check_isp_device(self):
        device = Path(self.isp_device).stat()
        if not stat.S_ISCHR(device.st_mode):
            raise ValueError("板载采集需要 V4L2 字符设备")
        # Use the kernel device identity even when Compose remaps its path.
        device_id = f"{os.major(device.st_rdev)}:{os.minor(device.st_rdev)}"
        sysfs_name = Path("/sys/dev/char") / device_id / "name"
        if sysfs_name.read_text(encoding="ascii").strip() != "rkisp_selfpath":
            raise ValueError("板载采集只允许打开 rkisp_selfpath")

    def _read_raw(self):
        pipeline = self.raw_pipeline
        try:
            pipeline.start(pipeline.capture)
            deadline = time.monotonic() + FIRST_FRAME_TIMEOUT
            while not self.stopping.is_set():
                sample = pipeline.capture_sample()
                if sample is not None:
                    self._accept_frame(sample, self.isp_output_size)
                    deadline = time.monotonic() + FRAME_TIMEOUT
                elif time.monotonic() >= deadline:
                    raise TimeoutError("等待相机原始画面超时")
        finally:
            pipeline.stop(pipeline.capture)

    def _read_stream(self):
        if self.isp_device:
            self._check_isp_device()
        if self.raw_pipeline is not None:
            self._read_raw()
            return
        with subprocess.Popen(self.command, stdout=subprocess.PIPE, bufsize=0) as source:
            try:
                pipe = MjpegPipe(source.stdout.fileno(), self.stopping)
                timeout = FIRST_FRAME_TIMEOUT
                while not self.stopping.is_set():
                    frame = pipe.next_frame(timeout)
                    if not self.stopping.is_set():
                        self._accept_frame(frame, jpeg_size(frame))
                    timeout = FRAME_TIMEOUT
            finally:
                if source.poll() is None:
                    source.terminate()
                    try:
                        source.wait(timeout=1)
                    except subprocess.TimeoutExpired:
                        source.kill()

    def _stream(self):
        while not self.stopping.is_set():
            try:
                self._read_stream()
            except (OSError, EOFError, ValueError, RuntimeError) as exc:
                # OSError also catches the TimeoutError raised by both capture paths.
                if not self.stopping.is_set():
                    self._clear_frame(str(exc) or type(exc).__name__)
                    self.stopping.wait(2)

    def info(self):
        with self.lifecycle_lock, self.data_lock:
            age = None if self.last_frame is None else time.monotonic() - self.last_frame
            available = self.thread is not None and age is not None and age < FRAME_TIMEOUT
            state = "idle"
            if self.thread is not None:
                state = "running" if available else "reconnecting" if self.error or age is not None else "starting"
            width, height = self.dimensions if available else (None, None)
            capture = "isp" if self.isp_device else "rtsp"
            optics_id = self.PREFIX + "-isp" if self.isp_device else self.PREFIX
            pipeline = ("v4l2" if self.isp_device else "rtsp", "scale", "jpeg")
            return {
                "state": state, "available": available, "autostart": self.autostart,
                "frame_count": self.frame_count, "width": width, "height": height,
                "capture": capture,
                "isp_pipeline": self.isp_pipeline if self.isp_device else None,
                "publish_fps": self.fps, "dropped_frames": self.dropped_frames, "queue_ms": self.last_queue_ms,
                "frame_age_ms": round(age * 1000) if age is not None else None,
                "frame_id": FRAME_ID, "stamp_source": "received", "error": self.error,
                "topic_out": self.outputs,
                "camera_info": [camera_info(topic=self.topic, id=f"primebot/q1/{optics_id}", format=JPEG,
                                            width=width, height=height, source="unknown",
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
