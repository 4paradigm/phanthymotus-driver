"""On-demand RTSP camera bridge for the Lynx M20."""

from __future__ import annotations

from array import array
import selectors
import subprocess
import threading
import time

from common.vendor_runtime import tool
from deep_robotics.lynx_m20 import camera_specs


def _ffmpeg_command(url: str) -> list[str]:
    # Wait for a keyframe on every connection before emitting JPEGs.
    width, height = camera_specs.WIDTH, camera_specs.HEIGHT
    video_filter = (
        r"select=if(key\,st(0\,1)\,ld(0)),"
        f"scale='min({width},iw)':'min({height},ih)':force_original_aspect_ratio=decrease:"
        f"force_divisible_by=2:flags=fast_bilinear,pad={width}:{height}:(ow-iw)/2:(oh-ih)/2"
    )
    return [
        "ffmpeg", "-nostdin", "-hide_banner", "-loglevel", "error", "-xerror",
        "-rtsp_transport", "tcp", "-stimeout", "5000000", "-threads", "2",
        "-fflags", "+discardcorrupt", "-flags", "low_delay", "-err_detect", "explode",
        "-filter_threads", "1", "-i", url,
        # VFR emits at most one frame per 1/30 s tick without filling gaps.
        "-map", "0:v:0", "-an", "-vf", video_filter, "-vsync", "vfr", "-enc_time_base", "1:30",
        "-threads", "1", "-q:v", "5", "-f", "image2pipe", "-vcodec", "mjpeg", "pipe:1",
    ]


class M20CameraPlugin:
    """Convert one vendor H.265 RTSP stream to a bounded JPEG ROS stream."""

    STALE_SECONDS = 5.0
    STARTUP_SECONDS = 10.0
    MISSING_REFERENCE = b"Could not find ref with POC"

    def __init__(self, nodes, namespace: str, name: str, url: str):
        from sensor_msgs.msg import CompressedImage

        self.clock = nodes.robot.get_clock()
        self.core = nodes.core
        self.native = nodes.native
        self.name = name
        self.url = url
        topic = f"/{namespace}/lynx_m20/{name}"
        self.topic_out = [{"topic": topic, "format": "image/jpeg"}]
        self.camera_info = camera_specs.declare(name, topic, self.topic_out[0]["format"])
        self.publisher = nodes.core.create_publisher(CompressedImage, topic, 2)
        self._lifecycle = threading.Lock()
        self._lock = threading.Lock()
        self._stop = threading.Event()
        self._stop.set()
        self._process = None
        self._thread = None
        self._startup_deadline = 0.0
        self._last_frame_at = None
        self._last_error = None
        self._publish_failure = None

    def get_tool(self) -> dict:
        return tool(self.name, "sensor", f"山猫 M20 {self.name} JPEG 图像流",
                    topic_out=self.topic_out)

    def start(self):
        pass  # Camera streams are opened only when their canvas card is started.

    def stop(self):
        with self._lifecycle:
            self._stop.set()
            # The reader checks this event every 250 ms and reaps its own process.
            if self._thread is not None:
                self._thread.join(timeout=3)

    def dispatch(self, action, args):
        if action == "start":
            self._start_stream()
        elif action == "stop":
            self.stop()
        result = self._status(action)
        if result["state"] in ("error", "unavailable") and result.get("stream_state") not in ("publish_error", "stopping"):
            side = "Front" if self.name == "camera_front" else "Back"
            if self._power_is_off(side):
                position = "前" if side == "Front" else "后"
                result["error"] = f"机器人上报{position}相机电源关闭。{result['error']}"
        if action == "info":
            result["camera_info"] = self.camera_info
        elif action == self.name:
            result.update(source_url=self.url, source_format="video/h265")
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
                if self._thread is not None and self._thread.is_alive():
                    return
                self._startup_deadline = time.monotonic() + self.STARTUP_SECONDS
                self._stop.clear()
                self._last_frame_at = None
                self._last_error = None
                self._publish_failure = None
            self._thread = threading.Thread(target=self._run,
                                            name=f"m20-camera-{self.name}", daemon=True)
            self._thread.start()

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
                            if last_frame_at is not None:
                                raise ValueError("H.265 缺少参考帧，正在重新连接相机")
                            # Mid-GOP joins can warn until the filter sees its first keyframe.
                            stderr_tail.clear()
                    else:
                        yield chunk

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
                    self._publish(bytes(buffer[start:finish]))
                del buffer[:end + 2]
            # Without a start marker, keep one byte for a marker split across reads.
            del buffer[:buffer.rfind(b"\xff\xd8")]
            if len(buffer) > 8 * 1024 * 1024:
                buffer.clear()

    def _publish(self, frame):
        from sensor_msgs.msg import CompressedImage

        message = CompressedImage()
        message.header.stamp = self.clock.now().to_msg()
        message.format = "jpeg"
        message.data = array("B", frame)
        if self._stop.is_set():
            return
        with self._lock:
            self._last_frame_at = time.monotonic()
            self._last_error = None
        failure = None
        try:
            self.publisher.publish(message)
        except Exception as exc:
            failure = str(exc) or type(exc).__name__
        with self._lock:
            self._publish_failure = failure

    def _status(self, action):
        with self._lock:
            result = {"state": "idle", "topic_out": self.topic_out}
            if self._stop.is_set():
                if self._thread is not None and self._thread.is_alive():
                    result.update(state="error", stream_state="stopping", error="相机仍在停止")
                elif action == "info":
                    result.update(state="ready", stream_state="idle")
                return result
            error = self.core.errors().get(self.topic_out[0]["topic"]) or self._publish_failure
            if error:
                result.update(state="error", stream_state="publish_error", error=error)
                return result
            now = time.monotonic()
            error = self._last_error
            stream = "waiting"
            if self._last_frame_at is not None:
                age = now - self._last_frame_at
                result["last_frame_age_s"] = round(age, 3)
                if age <= self.STALE_SECONDS and self._process and self._process.poll() is None:
                    stream = "running"
                else:
                    error = error or "RTSP stream stopped delivering frames"
            if error:
                stream = "unavailable"
                result["error"] = error
            result["state"] = stream
            if action not in ("start", "info"):
                return result
            result["stream_state"] = stream
            if stream == "running":
                return result
            if now < self._startup_deadline:
                result.update(state="loading", message="等待相机首帧")
            else:
                result.update(state="error", error=error or "相机未收到有效帧")
            return result
