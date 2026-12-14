"""On-demand RTSP camera bridge for the Lynx M20."""

from __future__ import annotations

from array import array
import selectors
import subprocess
import threading
import time

from common.vendor_runtime import tool


def _ffmpeg_command(url: str) -> list[str]:
    # Wait for a keyframe on every connection before emitting JPEGs.
    video_filter = r"select=if(key\,st(0\,1)\,ld(0)),scale='min(480,iw)':-2:flags=fast_bilinear"
    return [
        "ffmpeg", "-nostdin", "-hide_banner", "-loglevel", "error", "-xerror",
        "-rtsp_transport", "tcp", "-stimeout", "5000000", "-threads", "2",
        "-fflags", "+discardcorrupt", "-flags", "low_delay", "-err_detect", "explode",
        "-filter_threads", "1", "-i", url,
        "-map", "0:v:0", "-an", "-vf", video_filter, "-vsync", "vfr", "-fpsmax", "30",
        "-threads", "1", "-q:v", "5", "-f", "image2pipe", "-vcodec", "mjpeg", "pipe:1",
    ]


class M20CameraPlugin:
    """Convert one vendor H.265 RTSP stream to a bounded JPEG ROS stream."""

    STALE_SECONDS = 5.0
    STARTUP_SECONDS = 10.0
    MISSING_REFERENCE = b"Could not find ref with POC"

    def __init__(self, core_node, namespace: str, name: str, url: str, *, native):
        from sensor_msgs.msg import CompressedImage

        self.core = core_node
        self.native = native
        self.name = name
        self.url = url
        topic = f"/{namespace}/lynx_m20/{name}"
        self.topic_out = [{"topic": topic, "format": "image/jpeg"}]
        self.publisher = core_node.create_publisher(CompressedImage, topic, 2)
        self._lifecycle = threading.Lock()
        self._lock = threading.Lock()
        self._frames = threading.Condition(self._lock)
        self._sequence = 0
        self._latest_jpeg = None
        self._stream_generation = 0
        self._stop = threading.Event()
        self._stop.set()
        self._process = None
        self._thread = None
        self._startup_deadline = 0.0
        self._last_frame_at = None
        self._last_error = None

    def get_tool(self) -> dict:
        return tool(self.name, "sensor", f"山猫 M20 {self.name} JPEG 图像流",
                    topic_out=self.topic_out)

    def start(self):
        pass  # Camera streams are opened only when their canvas card is started.

    def stop(self):
        with self._lifecycle:
            with self._lock:
                self._stop.set()
                self._latest_jpeg = None
                self._stream_generation += 1
                self._frames.notify_all()
            # The reader checks this event every 250 ms and reaps its own process.
            if self._thread is not None:
                self._thread.join(timeout=3)

    def dispatch(self, action, args):
        if action == "start" and not self._start_stream():
            return {"state": "error", "error": "相机上一轮拉流仍在停止", "topic_out": self.topic_out}
        if action == "stop":
            self.stop()
        result = self._status(action)
        if result["state"] in ("error", "unavailable"):
            side = "Front" if self.name == "camera_front" else "Back"
            if self._power_is_off(side):
                position = "前" if side == "Front" else "后"
                result["error"] = f"机器人上报{position}相机电源关闭。{result['error']}"
        if action == self.name:
            result.update(url=self.url, format="video/h265")
        return result

    def _power_is_off(self, side):
        value = self.native.report(5)
        for field in ("PatrolDevice", "Items", "DevEnable", "Video", side):
            if not isinstance(value, dict):
                return False
            value = value.get(field)
        return type(value) is int and value == 0

    def _start_stream(self):
        with self._lifecycle:
            with self._lock:
                now = time.monotonic()
                if self._thread is not None and self._thread.is_alive():
                    if self._stop.is_set():
                        return False
                    if now >= self._startup_deadline:
                        self._startup_deadline = now + self.STARTUP_SECONDS
                    return True
                self._startup_deadline = now + self.STARTUP_SECONDS
                self._stop.clear()
                self._last_frame_at = None
                self._last_error = None
            self._thread = threading.Thread(target=self._run,
                                            name=f"m20-camera-{self.name}", daemon=True)
            self._thread.start()
            return True

    def _run(self):
        while not self._stop.is_set():
            process = None
            stderr_tail = bytearray()
            failure = None
            try:
                process = subprocess.Popen(_ffmpeg_command(self.url), stdout=subprocess.PIPE,
                                           stderr=subprocess.PIPE, bufsize=0)
                with self._lock:
                    self._process = process
                    self._last_frame_at = None
                self._read_frames(self._read_pipe(process, stderr_tail))
            except (OSError, ValueError) as exc:
                failure = str(exc)
            finally:
                if process is not None:
                    self._close_process(process)
                    if failure is None:
                        log = stderr_tail.decode(errors="replace").strip().splitlines()
                        if log:
                            failure = log[-1].replace(self.url, "RTSP")[:180]
                        elif process.returncode not in (None, 0, -15):
                            failure = f"ffmpeg exited with {process.returncode}"
                with self._lock:
                    self._process = None
                    self._latest_jpeg = None
                    self._stream_generation += 1
                    self._frames.notify_all()
                    if failure and not self._stop.is_set():
                        self._last_error = failure
            self._stop.wait(1.0)

    @staticmethod
    def _close_process(process):
        if process.poll() is None:
            process.terminate()
        try:
            process.wait(timeout=1)
        except subprocess.TimeoutExpired:
            process.kill()
            process.wait(timeout=1)
        process.stdout.close()
        process.stderr.close()

    def _read_pipe(self, process, stderr_tail):
        startup_deadline = time.monotonic() + self.STARTUP_SECONDS
        with selectors.DefaultSelector() as selector:
            for stream in (process.stdout, process.stderr):
                selector.register(stream, selectors.EVENT_READ)
            while selector.get_map() and not self._stop.is_set():
                with self._lock:
                    last_frame_at = self._last_frame_at
                deadline = startup_deadline if last_frame_at is None else last_frame_at + self.STALE_SECONDS
                remaining = deadline - time.monotonic()
                if remaining <= 0:
                    raise TimeoutError("RTSP stream stopped delivering frames")
                events = selector.select(min(remaining, 0.25))
                # Check errors before same-cycle stdout: missing HEVC references can be
                # concealed as gray pixels in a valid JPEG.
                for key, _ in sorted(events, key=lambda item: item[0].fileobj is not process.stderr):
                    stream = key.fileobj
                    chunk = stream.read(65536)
                    if not chunk:
                        selector.unregister(stream)
                    elif stream is process.stderr:
                        stderr_tail.extend(chunk)
                        del stderr_tail[:-4096]
                        if self.MISSING_REFERENCE in stderr_tail:
                            raise ValueError("H.265 缺少参考帧，正在重新连接相机")
                    else:
                        yield chunk

    def _read_frames(self, chunks):
        buffer = bytearray()
        for chunk in chunks:
            if not chunk or self._stop.is_set():
                return
            buffer.extend(chunk)
            latest_frame = None
            while True:
                start = buffer.find(b"\xff\xd8")
                if start < 0:
                    del buffer[:-1]
                    break
                del buffer[:start]
                end = buffer.find(b"\xff\xd9", 2)
                next_start = buffer.find(b"\xff\xd8", 2)
                if next_start >= 0 and (end < 0 or next_start < end):
                    del buffer[:next_start]
                    continue
                if end < 0:
                    if len(buffer) > 8 * 1024 * 1024:
                        buffer.clear()
                    break
                latest_frame = bytes(buffer[:end + 2])
                del buffer[:end + 2]
            if latest_frame is not None:
                self._publish(latest_frame)

    def _publish(self, frame):
        from sensor_msgs.msg import CompressedImage

        message = CompressedImage()
        message.header.stamp = self.core.get_clock().now().to_msg()
        message.format = "jpeg"
        message.data = array("B", frame)
        with self._lock:
            if not self._stop.is_set():
                self.publisher.publish(message)
                self._last_frame_at = time.monotonic()
                self._sequence += 1
                self._latest_jpeg = (bytes(frame), self._last_frame_at, self._sequence)
                self._last_error = None
                self._frames.notify_all()

    def capture_frame(self, requested_at, timeout_s):
        """Wait only for a JPEG produced after admission; never start the stream."""
        deadline = requested_at + timeout_s
        with self._frames:
            sequence = self._sequence
            generation = self._stream_generation
            while True:
                now = time.monotonic()
                frame = self._latest_jpeg
                if frame and frame[2] > sequence and frame[1] > requested_at:
                    return frame
                starting = (
                    not self._stop.is_set()
                    and self._last_error is None
                    and self._thread is not None
                    and self._thread.is_alive()
                    and now < self._startup_deadline
                )
                if (self._stop.is_set() or self._last_error
                        or self._stream_generation != generation
                        or (self._process is None and not starting)
                        or (self._process is not None and self._process.poll() is not None)):
                    raise RuntimeError("Front camera unavailable; start camera_front and check RTSP")
                if now >= deadline:
                    raise TimeoutError("No fresh JPEG frame before capture timeout")
                self._frames.wait(min(0.05, deadline - now))

    def stream_status(self):
        return self._status("info")

    def _status(self, action):
        with self._lock:
            result = {"state": "idle", "topic_out": self.topic_out}
            if self._stop.is_set():
                if action == "info":
                    result.update(state="ready", stream_state="idle")
                return result
            now = time.monotonic()
            result["state"] = "waiting"
            if self._last_error:
                result.update(state="unavailable", error=self._last_error)
            if self._last_frame_at is not None:
                age = now - self._last_frame_at
                result["last_frame_age_s"] = round(age, 3)
                alive = self._process and self._process.poll() is None
                if age <= self.STALE_SECONDS and alive:
                    result["state"] = "running"
                elif self._last_error is None:
                    result.update(state="unavailable", error="RTSP stream stopped delivering frames")
            if action in ("start", "info"):
                result["stream_state"] = result["state"]
            if action in ("start", "info") and result["state"] != "running":
                if now < self._startup_deadline:
                    result.update(state="loading", message="等待相机首帧")
                else:
                    result["state"] = "error"
                    result.setdefault("error", "相机未收到有效帧")
            return result
