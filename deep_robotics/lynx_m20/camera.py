"""On-demand RTSP camera bridge for the Lynx M20."""

import select
import threading
import time
from array import array
from contextlib import ExitStack
from subprocess import PIPE, Popen

from common.camera_info import build as camera_info
from common.mjpeg import jpeg_frames
from common.snapshot_archive import terminate_process
from common.vendor_runtime import tool
from deep_robotics.lynx_m20.rtsp_jpeg import rtsp_jpeg_command

WIDTH, HEIGHT = 480, 360


class M20CameraPlugin:
    LIFECYCLE_STATES = {"info": "ready", "start": "running", "stop": "idle"}
    STARTUP_SECONDS, STALE_SECONDS = 10.0, 5.0
    STREAM_LOST = "RTSP stream stopped delivering frames"

    def __init__(self, nodes, namespace: str, name: str, url: str):
        from sensor_msgs.msg import CompressedImage

        self.PREFIX, self.url = name, url
        self.core = nodes.core
        self.clock, self._image_type = nodes.robot.get_clock(), CompressedImage
        self.topic = f"/{namespace}/lynx_m20/{name}"
        self.topic_out = [{"topic": self.topic, "format": "image/jpeg"}]
        camera_id = f"deep_robotics/lynx_m20/{name}"
        self.camera_info = [camera_info(
            **self.topic_out[0], id=camera_id, width=WIDTH, height=HEIGHT,
            half_fov_rad=None, source="unknown",
            pipeline=[camera_id, f"{camera_id}/ffmpeg-scale-pad-{WIDTH}x{HEIGHT}"],
        )]
        self.publisher = self.core.create_publisher(CompressedImage, self.topic, 2)
        self._lock, self._stop = threading.Lock(), threading.Event()
        self._stop.set()
        self._thread = self._process = None

    def get_tool(self):
        return tool(self.PREFIX, "sensor", f"山猫 M20 {self.PREFIX} JPEG 图像流", topic_out=self.topic_out)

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
                self._stream_logged = False
                self._stop.clear()
                self._thread = threading.Thread(target=self._run, name=f"m20-{self.PREFIX}", daemon=True)
                self._thread.start()
            stream, details = self._status()
        if stream == "stopping" and action == "start":
            details["error"] = "相机仍在停止"
        state = "error" if "error" in details else self.LIFECYCLE_STATES.get(action, "ready")
        result = dict(details, state=state, stream_state=stream, topic_out=self.topic_out)
        if action == "info":
            result["camera_info"] = self.camera_info
        elif action not in ("start", "stop"):
            result.update(url=self.url, format="video/h265", source_url=self.url, source_format="video/h265")
        return result

    def _run(self):
        last_retry_log = 0.0
        while not self._stop.is_set():
            try:
                with ExitStack() as stack:
                    command = rtsp_jpeg_command(self.url, width=WIDTH, height=HEIGHT, fps=30)
                    proc = stack.enter_context(Popen(command, stdout=PIPE, stderr=PIPE, bufsize=0))
                    stack.callback(terminate_process, proc)
                    with self._lock:
                        self._process, self._last_frame_at = proc, None
                    self._publish_frames(self._read_pipe(proc))
                error = f"ffmpeg exited with {proc.returncode}" if proc.returncode else self.STREAM_LOST
            except Exception as exc:
                error = (str(exc) or type(exc).__name__).replace(self.url, "RTSP")[:180]
            with self._lock:
                self._process, self._last_error = None, error
            now = time.monotonic()
            if not self._stop.is_set() and (not last_retry_log or now - last_retry_log >= 60):
                print(f"[{self.PREFIX}] reconnecting: {error!r}", flush=True)
                last_retry_log = now
            if self._stop.wait(1):
                return

    def _read_pipe(self, proc):
        # Joining mid-GOP can produce decoder errors before the first keyframe.
        pipes, error = [proc.stderr, proc.stdout], None
        startup = time.monotonic() + self.STARTUP_SECONDS
        while not self._stop.is_set():
            last = self._last_frame_at
            if time.monotonic() >= (startup if last is None else last + self.STALE_SECONDS):
                raise TimeoutError(error or self.STREAM_LOST)
            if not pipes:
                break
            ready, _, _ = select.select(pipes, [], [], 0.25)
            if proc.stderr in ready:
                data = proc.stderr.read(65536)
                if not data:
                    pipes.remove(proc.stderr)
                elif data.strip():
                    # FFmpeg may recover at the next keyframe. Only a stalled pipe restarts.
                    error = data.decode(errors="replace").strip().splitlines()[0].rsplit("] ", 1)[-1]
            if proc.stdout in ready:
                if not (data := proc.stdout.read(65536)):
                    break
                error = None
                yield data
        if error and self._last_frame_at is None and not self._stop.is_set():
            raise ValueError(error)

    def _publish_frames(self, chunks):
        for frame in jpeg_frames(chunks, latest_only=True):
            if self._stop.is_set():
                return
            image = self._image_type(format="jpeg", data=array("B", frame))
            image.header.stamp = self.clock.now().to_msg()
            failure = None
            try:
                self.publisher.publish(image)
            except Exception as exc:
                failure = str(exc) or type(exc).__name__
            now = time.monotonic()
            if not self._stream_logged:
                print(f"[{self.PREFIX}] streaming", flush=True)
                self._stream_logged = True
            if failure and not self._publish_failure:
                print(f"[{self.PREFIX}] publish failed: {failure[:180]!r}", flush=True)
            with self._lock:
                self._last_frame_at, self._last_error, self._publish_failure = now, None, failure

    def _status(self):
        if self._stop.is_set():
            return ("stopping" if self._thread and self._thread.is_alive() else "idle"), {}
        failure = self.core.errors().get(self.topic)
        # A previous session's DDS error stays latched until the next publish.
        if failure == "publish_failed" and self._last_frame_at is None:
            failure = None
        if failure or self._publish_failure:
            return "publish_error", {"error": failure or self._publish_failure}
        now = time.monotonic()
        if self._last_frame_at is not None:
            age = now - self._last_frame_at
            if age <= self.STALE_SECONDS and self._process and self._process.poll() is None:
                return "running", {"last_frame_age_s": round(age, 3)}
            return "unavailable", {"last_frame_age_s": round(age, 3), "error": self._last_error or self.STREAM_LOST}
        if now < self._startup_deadline:
            return "waiting", {"message": "等待相机首帧"}
        return "unavailable", {"error": self._last_error or "相机未收到有效帧"}
