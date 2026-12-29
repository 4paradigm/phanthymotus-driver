"""On-demand RTSP camera bridge for the Lynx M20."""

import select
import threading
import time
from array import array
from contextlib import ExitStack
from subprocess import PIPE, Popen

from common.camera_info import build as camera_info
from common.ffmpeg import ffmpeg_executable
from common.snapshot_archive import terminate_process
from common.vendor_runtime import tool

WIDTH, HEIGHT = 480, 360


def _ffmpeg_command(url: str) -> list[str]:
    executable = ffmpeg_executable()
    if not executable:
        raise FileNotFoundError("FFmpeg not found")
    # Wait for a keyframe, then keep at most one frame per 30 Hz tick.
    video_filter = (
        r"select=if(key\,st(0\,1)\,ld(0)),"
        r"select=isnan(prev_selected_t)+gt(floor(t*30+1e-6)\,floor(prev_selected_t*30+1e-6)),"
        f"scale='min({WIDTH},iw)':'min({HEIGHT},ih)':force_original_aspect_ratio=decrease:"
        f"force_divisible_by=2:flags=fast_bilinear,pad={WIDTH}:{HEIGHT}:(ow-iw)/2:(oh-ih)/2"
    )
    return [
        executable, "-nostdin", "-hide_banner", "-loglevel", "error", "-xerror",
        "-rtsp_transport", "tcp", "-timeout", "5000000", "-threads", "2",
        "-fflags", "+discardcorrupt", "-flags", "low_delay", "-err_detect", "explode",
        "-filter_threads", "1", "-i", url, "-map", "0:v:0", "-an", "-vf", video_filter, "-fps_mode", "vfr",
        "-threads", "1", "-q:v", "5", "-f", "image2pipe", "-vcodec", "mjpeg", "pipe:1",
    ]


class M20CameraPlugin:
    PREFIX = "camera"
    LIFECYCLE_STATES = {"info": "ready", "start": "running", "stop": "idle"}
    STARTUP_SECONDS, STALE_SECONDS = 10.0, 5.0
    STREAM_LOST = "RTSP stream stopped delivering frames"

    def __init__(self, nodes, namespace: str, name: str, url: str):
        from sensor_msgs.msg import CompressedImage

        self.name, self.url = name, url
        self.core, self.native = nodes.core, nodes.native
        self.clock, self._image_type = nodes.robot.get_clock(), CompressedImage
        self.topic = f"/{namespace}/lynx_m20/{name}"
        self.topic_out = [{"topic": self.topic, "format": "image/jpeg"}]
        camera_id = f"deep_robotics/lynx_m20/{name}"
        self.camera_info = [camera_info(**self.topic_out[0], id=camera_id, width=WIDTH, height=HEIGHT,
                                        half_fov_rad=None, source="unknown", pipeline=[camera_id])]
        self.publisher = self.core.create_publisher(CompressedImage, self.topic, 2)
        self._lock, self._stop = threading.Lock(), threading.Event()
        self._stop.set()
        self._thread = self._process = None

    def get_tool(self):
        return tool(self.name, "sensor", f"山猫 M20 {self.name} JPEG 图像流", topic_out=self.topic_out)

    def start(self): pass  # Only a canvas start request opens the camera.

    def stop(self):
        with self._lock:
            self._stop.set()
            worker = self._thread
        if worker:
            worker.join(timeout=3)

    def dispatch(self, action, args):
        if action == "stop":
            self.stop()
        with self._lock:
            if action == "start" and not (self._thread and self._thread.is_alive()):
                self._startup_deadline = time.monotonic() + self.STARTUP_SECONDS
                self._last_frame_at = self._last_error = self._publish_failure = None
                self._stop.clear()
                self._thread = threading.Thread(target=self._run, name=f"m20-{self.name}", daemon=True)
                self._thread.start()
            stream, details = self._status()
        if stream == "stopping" and action == "start":
            details["error"] = "相机仍在停止"
        state = "error" if "error" in details else self.LIFECYCLE_STATES.get(action, stream)
        result = dict(details, state=state, stream_state=stream, topic_out=self.topic_out)
        if action == "info":
            power = self.native.report(5)
            side = "Front" if self.name == "camera_front" else "Back"
            for key in ("PatrolDevice", "Items", "DevEnable", "Video", side):
                power = power.get(key) if isinstance(power, dict) else None
            power_on = bool(power) if type(power) is int and power in (0, 1) else None
            result.update(camera_info=self.camera_info, power_on=power_on)
        elif action not in ("start", "stop"):
            result.update(source_url=self.url, source_format="video/h265")
        return result

    def _run(self):
        self._retries = 0
        previous_error = None
        while not self._stop.is_set():
            try:
                with ExitStack() as stack:
                    proc = stack.enter_context(Popen(_ffmpeg_command(self.url), stdout=PIPE, stderr=PIPE, bufsize=0))
                    stack.callback(terminate_process, proc)
                    with self._lock:
                        self._process, self._last_frame_at = proc, None
                    self._publish_frames(self._read_pipe(proc))
                error = f"ffmpeg exited with {proc.returncode}" if proc.returncode else self.STREAM_LOST
            except Exception as exc:
                error = (str(exc) or type(exc).__name__).replace(self.url, "RTSP")[:180]
            with self._lock:
                self._process, self._last_error = None, error
            self._retries = self._retries + 1 if error == previous_error else 1
            previous_error = error
            if not self._stop.is_set() and (self._retries == 1 or self._retries % 60 == 0):
                print(f"[{self.name}] reconnecting ({self._retries}): {error!r}", flush=True)
            if self._stop.wait(1):
                return

    def _read_pipe(self, proc):
        # Check stderr first: a lost HEVC reference can still produce a valid JPEG.
        pipes, log = [proc.stderr, proc.stdout], b""
        startup = time.monotonic() + self.STARTUP_SECONDS
        while not self._stop.is_set():
            last = self._last_frame_at
            if time.monotonic() >= (startup if last is None else last + self.STALE_SECONDS):
                raise TimeoutError(self.STREAM_LOST)
            ready, _, _ = select.select(pipes, [], [], 0.25)
            if proc.stderr in ready:
                data = proc.stderr.read(65536)
                if not data:
                    pipes.remove(proc.stderr)
                log = (log + data)[-4096:]
                if b"Could not find ref with POC" in log:
                    if last is not None:
                        raise ValueError("H.265 缺少参考帧，正在重新连接相机")
                    log = b""
            if proc.stdout in ready:
                if not (data := proc.stdout.read(65536)):
                    break
                yield data
        if log.strip():
            raise ValueError(log.decode(errors="replace").strip().splitlines()[-1])

    def _publish_frames(self, chunks):
        buffer = bytearray()
        stable_since = None
        for chunk in chunks:
            if self._stop.is_set():
                return
            buffer.extend(chunk)
            # Publish only the newest complete JPEG and keep the next frame's partial tail.
            end = buffer.rfind(b"\xff\xd9")
            if end < 0:
                if len(buffer) > 8 * 1024 * 1024:
                    buffer.clear()
                continue
            start = buffer.rfind(b"\xff\xd8", 0, end)
            frame = buffer[start:end + 2] if start >= 0 else None
            del buffer[:end + 2]
            if not frame:
                continue
            image = self._image_type(format="jpeg", data=array("B", frame))
            image.header.stamp = self.clock.now().to_msg()
            failure = None
            try:
                self.publisher.publish(image)
            except Exception as exc:
                failure = str(exc) or type(exc).__name__
            now = time.monotonic()
            # A single frame between disconnects does not end a retry streak.
            if failure:
                stable_since = None
            elif stable_since is None:
                stable_since = now
            announce = self._last_frame_at is None and not self._retries
            if self._retries and stable_since is not None and now - stable_since >= self.STALE_SECONDS:
                self._retries, announce = 0, True
            if announce or bool(failure) != bool(self._publish_failure):
                status = f"publish failed: {failure[:180]!r}" if failure else "streaming"
                print(f"[{self.name}] {status}", flush=True)
            with self._lock:
                self._last_frame_at, self._last_error, self._publish_failure = now, None, failure

    def _status(self):
        if self._stop.is_set():
            return ("stopping" if self._thread and self._thread.is_alive() else "idle"), {}
        if failure := self.core.errors().get(self.topic) or self._publish_failure:
            return "publish_error", {"error": failure}
        now = time.monotonic()
        if self._last_frame_at is not None:
            age = now - self._last_frame_at
            if age <= self.STALE_SECONDS and self._process and self._process.poll() is None:
                return "running", {"last_frame_age_s": round(age, 3)}
            return "unavailable", {"last_frame_age_s": round(age, 3), "error": self._last_error or self.STREAM_LOST}
        if now < self._startup_deadline:
            return "waiting", {"message": "等待相机首帧"}
        return "unavailable", {"error": self._last_error or "相机未收到有效帧"}
