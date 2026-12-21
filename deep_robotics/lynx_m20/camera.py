"""On-demand RTSP camera bridge for the Lynx M20."""

import selectors
import subprocess
import threading
import time
from array import array

from common.vendor_runtime import tool

WIDTH, HEIGHT = 480, 360


def _ffmpeg_command(url: str) -> list[str]:
    # Wait for a keyframe on every connection before emitting JPEGs.
    video_filter = (
        r"select=if(key\,st(0\,1)\,ld(0)),"
        # One frame per 30 Hz tick. Allow for rounding at exact frame boundaries.
        r"select=isnan(prev_selected_t)+gt(floor(t*30+1e-6)\,floor(prev_selected_t*30+1e-6)),"
        f"scale='min({WIDTH},iw)':'min({HEIGHT},ih)':force_original_aspect_ratio=decrease:"
        f"force_divisible_by=2:flags=fast_bilinear,pad={WIDTH}:{HEIGHT}:(ow-iw)/2:(oh-ih)/2"
    )
    return [
        "ffmpeg", "-nostdin", "-hide_banner", "-loglevel", "error", "-xerror",
        "-rtsp_transport", "tcp", "-stimeout", "5000000", "-threads", "2",
        "-fflags", "+discardcorrupt", "-flags", "low_delay", "-err_detect", "explode",
        "-filter_threads", "1", "-i", url,
        "-map", "0:v:0", "-an", "-vf", video_filter, "-vsync", "vfr",
        "-threads", "1", "-q:v", "5", "-f", "image2pipe", "-vcodec", "mjpeg", "pipe:1",
    ]


class M20CameraPlugin:
    STALE_SECONDS = 5.0
    STARTUP_SECONDS = 10.0
    MISSING_REFERENCE = b"Could not find ref with POC"
    STREAM_LOST = "RTSP stream stopped delivering frames"

    def __init__(self, nodes, namespace: str, name: str, url: str):
        from sensor_msgs.msg import CompressedImage

        self.name, self.url = name, url
        self.core = nodes.core
        self.clock = nodes.robot.get_clock()
        self._image_type = CompressedImage
        self.topic = f"/{namespace}/lynx_m20/{name}"
        self.topic_out = [{"topic": self.topic, "format": "image/jpeg"}]
        self.publisher = self.core.create_publisher(CompressedImage, self.topic, 2)
        self._lifecycle, self._lock = threading.Lock(), threading.Lock()
        self._frames = threading.Condition(self._lock)
        self._sequence = 0
        self._latest_jpeg = None
        self._stream_generation = 0
        self._stop = threading.Event()
        self._stop.set()
        self._thread = self._process = None
        self._startup_deadline = 0.0
        self._last_frame_at = self._last_error = self._publish_failure = None

    def get_tool(self) -> dict:
        return tool(self.name, "sensor", f"山猫 M20 {self.name} JPEG 图像流", topic_out=self.topic_out)

    def start(self):
        """Bundle startup is idle. Only the canvas starts a stream."""

    def _start_stream(self):
        with self._lifecycle, self._lock:
            if self._thread and self._thread.is_alive():
                return
            self._startup_deadline = time.monotonic() + self.STARTUP_SECONDS
            self._last_frame_at = self._last_error = self._publish_failure = None
            self._stop.clear()
            self._thread = threading.Thread(target=self._run, name=f"m20-camera-{self.name}", daemon=True)
            self._thread.start()

    def stop(self):
        with self._lifecycle:
            with self._frames:
                self._stop.set()
                self._invalidate_frames()
            if self._thread:
                self._thread.join(timeout=3)

    def dispatch(self, action, args):
        if action == "start":
            self._start_stream()
        elif action == "stop":
            self.stop()
        with self._lock:
            result = self._status(action)
        result["topic_out"] = self.topic_out
        if action not in ("info", "start", "stop"):
            result.update(source_url=self.url, source_format="video/h265")
        return result

    def _invalidate_frames(self):
        # Caller holds the condition lock.
        self._latest_jpeg = None
        self._stream_generation += 1
        self._frames.notify_all()

    def _run(self):
        command = _ffmpeg_command(self.url)
        while not self._stop.is_set():
            failure = None
            try:
                process = subprocess.Popen(command, stdout=subprocess.PIPE, stderr=subprocess.PIPE, bufsize=0)
                try:
                    with self._lock:
                        self._process, self._last_frame_at = process, None
                    self._read_frames(self._read_pipe(process))
                finally:
                    self._close_process(process)
                code = process.returncode
                failure = None if code in (None, 0, -15) else f"ffmpeg exited with {code}"
            except (OSError, ValueError) as exc:
                failure = str(exc)
            finally:
                with self._frames:
                    self._process = None
                    self._invalidate_frames()
                    if failure and not self._stop.is_set():
                        self._last_error = failure
            self._stop.wait(1.0)

    @staticmethod
    def _close_process(process):
        try:
            if process.poll() is None:
                process.terminate()
                process.wait(timeout=1)
        except subprocess.TimeoutExpired:
            process.kill()
            process.wait()
        finally:
            process.stdout.close()
            process.stderr.close()

    def _read_pipe(self, process):
        stderr_tail = b""
        startup_deadline = time.monotonic() + self.STARTUP_SECONDS
        with selectors.DefaultSelector() as selector:
            for stream in (process.stdout, process.stderr):
                selector.register(stream, selectors.EVENT_READ)
            while selector.get_map() and not self._stop.is_set():
                with self._lock:
                    last = self._last_frame_at
                deadline = startup_deadline if last is None else last + self.STALE_SECONDS
                remaining = deadline - time.monotonic()
                if remaining <= 0:
                    raise TimeoutError(self.STREAM_LOST)
                events = selector.select(min(remaining, 0.25))
                # Check stderr first: a valid JPEG can conceal a lost HEVC reference.
                for key, _ in sorted(events, key=lambda item: item[0].fileobj is not process.stderr):
                    stream = key.fileobj
                    chunk = stream.read(65536)
                    if not chunk:
                        selector.unregister(stream)
                    elif stream is process.stdout:
                        yield chunk
                    else:
                        stderr_tail = (stderr_tail + chunk)[-4096:]
                        if self.MISSING_REFERENCE in stderr_tail:
                            if last is not None:
                                raise ValueError("H.265 缺少参考帧，正在重新连接相机")
                            stderr_tail = b""  # Mid-GOP join: wait for the first keyframe.
        log = stderr_tail.decode(errors="replace").strip().splitlines()
        if log:
            raise ValueError(log[-1].replace(self.url, "RTSP")[:180])

    def _read_frames(self, chunks):
        buffer = bytearray()
        for chunk in chunks:
            if not chunk or self._stop.is_set():
                return
            buffer.extend(chunk)
            # Prefer the newest complete JPEG when the pipe has backed up.
            end = buffer.rfind(b"\xff\xd9")
            if end >= 0:
                start = buffer.rfind(b"\xff\xd8", 0, end)
                if start >= 0:
                    finish = buffer.find(b"\xff\xd9", start) + 2
                    self._publish(buffer[start:finish])
                del buffer[:end + 2]
            # Without a start marker, keep one byte for a marker split across reads.
            del buffer[:buffer.rfind(b"\xff\xd8")]
            if len(buffer) > 8 * 1024 * 1024:
                buffer.clear()

    def _publish(self, frame):
        message = self._image_type()
        message.header.stamp = self.clock.now().to_msg()
        message.format = "jpeg"
        message.data = array("B", frame)
        with self._lock:
            if self._stop.is_set():
                return
            self._last_frame_at, self._last_error = time.monotonic(), None
            self._sequence += 1
            self._latest_jpeg = (bytes(frame), self._last_frame_at, self._sequence)
            self._frames.notify_all()
        failure = None
        try:
            self.publisher.publish(message)
        except Exception as exc:
            failure = str(exc) or type(exc).__name__
        with self._lock:
            self._publish_failure = failure

    def capture_frame(self, requested_at, timeout_s):
        """Wait only for a JPEG produced after admission; never start the stream."""
        deadline = requested_at + timeout_s
        with self._frames:
            sequence = self._sequence
            generation = self._stream_generation
            while True:
                now = time.monotonic()
                frame = self._latest_jpeg
                if generation != self._stream_generation:
                    raise RuntimeError("Front camera stream changed during capture")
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
                        or (self._process is None and not starting)
                        or (self._process is not None and self._process.poll() is not None)):
                    raise RuntimeError("Front camera unavailable; start camera_front and check RTSP")
                if now >= deadline:
                    raise TimeoutError("No fresh JPEG frame before capture timeout")
                self._frames.wait(min(0.05, deadline - now))

    def stream_status(self):
        with self._lock:
            return self._status("info")

    def _status(self, action):
        if self._stop.is_set():
            if self._thread and self._thread.is_alive():
                if action == "start":
                    return dict(state="error", stream_state="stopping", error="相机仍在停止")
                return dict(state="idle", stream_state="stopping")
            return dict(state="ready", stream_state="idle") if action == "info" else dict(state="idle")
        failure = self.core.errors().get(self.topic) or self._publish_failure
        if failure:
            return dict(state="error", stream_state="publish_error", error=failure)

        now, error = time.monotonic(), self._last_error
        result = {"state": "waiting"}
        if self._last_frame_at is not None:
            age = now - self._last_frame_at
            result["last_frame_age_s"] = round(age, 3)
            if age <= self.STALE_SECONDS and self._process and self._process.poll() is None:
                result["state"] = "running"
            else:
                error = error or self.STREAM_LOST
        if error:
            result.update(state="unavailable", error=error)
        if action in ("start", "info"):
            result["stream_state"] = result["state"]
        if result.get("stream_state") not in ("waiting", "unavailable"):
            return result
        if now < self._startup_deadline:
            return dict(result, state="loading", message="等待相机首帧")
        return dict(result, state="error", error=error or "相机未收到有效帧")
