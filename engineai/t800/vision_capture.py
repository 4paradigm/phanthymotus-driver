"""T800 vision_capture — JPEG photos and silent MP4 videos from the Odin2 stereo cameras.

Card contract follows ``unitree/go2/vision_capture.py`` (Q5 vision_capture
action shape): ``capture_photo`` is synchronous, ``record_video`` returns its
destination ``file_path`` immediately and reports the terminal outcome through
ACP. Video is encoded by the ffmpeg CLI (libx264, yuv420p) and checked with
ffprobe before ``completed`` is reported, exactly as on Go2.

Three deliberate differences from the Go2 module:

1. **Subscribe on the core domain (42), to the frames VisionPlugin already
   republishes** (``/{ns}/vision/camera_left|right``). This card never touches
   the robot domain (69) and never opens a second subscription on the Odin2
   topics, so it adds no load to the vendor stream and inherits VisionPlugin's
   topic calibration (``config.yaml: topics.vision_camera_*``). The cost is that
   the ``camera`` card must be running; ``info`` says so when it is not.

2. **Freshness is judged by local receive time, not by ``header.stamp``.** The
   Odin2 driver stamps frames with the clock of the board that captured them,
   which is not guaranteed to agree with this container's clock. Go2's rule —
   drop any frame stamped more than 3 s from now — would silently reject every
   frame on a skewed clock and report "no fresh frame" with a healthy camera.
   Receive time is the only clock this process can trust; a frame that stops
   arriving still ages out after ``_MAX_FRAME_AGE_S``.

3. **ACP completion goes through ``device._t800_acp_notify``**, the T800
   transport that verifies the Agent Core certificate and hostname. Go2's
   helper disables verification for localhost, which the T800 bundle no
   longer permits (see README: "不再使用 CERT_NONE").
"""

from __future__ import annotations

from datetime import datetime
import json
import logging
import os
from pathlib import Path
import select
import shutil
import subprocess
import tempfile
import threading
import time
from uuid import uuid4

from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CompressedImage


_FIRST_FRAME_TIMEOUT_S = 5.0
_MAX_FRAME_AGE_S = 3.0
_SIDES = ("left", "right")
CARD = "vision_capture"
log = logging.getLogger(__name__)


def _timestamp() -> str:
    return datetime.now().astimezone().isoformat(timespec="milliseconds")


def _default_acp_notify(action_id: str, status: str, result: dict, tool: str) -> bool:
    # Imported lazily: device.py pulls in the whole T800 bundle and rclpy, which
    # the unit tests replace with an injected notifier instead.
    from device import _t800_acp_notify
    return _t800_acp_notify(action_id, status, result, tool)


def _is_jpeg(data: bytes) -> bool:
    # SOI at the start, EOI at the end: a truncated or partial frame is refused
    # rather than written as an undecodable .jpg.
    return data.startswith(b"\xff\xd8") and data.endswith(b"\xff\xd9")


class VisionCapturePlugin:
    PREFIX = CARD

    def __init__(self, config: dict, namespace: str, ros2, acp_notify=None):
        plugin_config = (config.get("plugins", {}) or {}).get(CARD, {}) or {}
        self._camera = plugin_config.get("camera", "left")
        if self._camera not in _SIDES:
            raise ValueError("vision_capture.camera must be left or right")
        self._output_dir = Path(plugin_config.get(
            "output_dir", "/opt/phanthy-motus/data/vision_capture")).expanduser()
        self._fps = max(1, min(15, int(plugin_config.get("fps", 10))))
        self._max_duration_s = max(1, min(30, int(plugin_config.get("max_duration_s", 30))))
        self._topics = {
            "left": f"/{namespace}/vision/camera_left",
            "right": f"/{namespace}/vision/camera_right",
        }
        self._condition = threading.Condition()
        self._streams: dict[str, dict] = {}
        self._config_lock = threading.Lock()
        self._recording_lock = threading.Lock()
        self._active_recording: dict | None = None
        self._last_recording: dict | None = None
        self._acp_notify = acp_notify or _default_acp_notify
        self._node = Node("t800_vision_capture", context=ros2.ctx_core)
        ros2.executor_core.add_node(self._node)

    # ── tool definition ──────────────────────────────────────────────────────

    def get_tool(self) -> dict:
        camera_property = {
            "type": "string", "enum": list(_SIDES),
            "description": "Odin2 双目中的哪一路：left 左目，right 右目；省略时使用卡片配置。",
        }
        return {
            "name": CARD, "type": "actuator", "multiInstance": False,
            "description": "拍下 T800 Odin2 左目或右目的当前画面（JPEG），或录制一段 1–30 秒无声 MP4，返回文件路径，可直接用于飞书发送或存档。",
            "inputSchema": {
                "type": "object",
                "properties": {
                    "action": {"type": "string",
                               "enum": ["start", "capture_photo", "record_video",
                                        "list_cameras", "info", "stop"]},
                    "camera": camera_property,
                    "duration_s": {"type": "integer", "minimum": 1,
                                   "maximum": self._max_duration_s,
                                   "default": min(5, self._max_duration_s),
                                   "description": f"默认5s,最大{self._max_duration_s}s"},
                },
                "required": ["action"],
                "additionalProperties": False,
                "x-action-params": {
                    "start": {"params": [], "description": "启用卡片；相机是否有画面看 info。"},
                    "capture_photo": {"params": ["camera"],
                                      "description": "等待所选相机的下一帧新画面并保存为 JPG，返回 file_path。"},
                    "record_video": {"params": ["duration_s", "camera"],
                                     "description": "录制所选相机的无声 H.264 MP4，默认 5 秒；立即返回 file_path，录完经 ACP 通知完成。"},
                    "list_cameras": {"params": [], "description": "列出左右两路相机及其画面新鲜度。"},
                    "info": {"params": [], "description": "查看默认相机、保存目录、画面新鲜度、编码器与录像状态。"},
                    "stop": {"params": [], "description": "取消正在进行的录像并删除未完成的文件。"},
                },
                # record_video is asynchronous: Core holds the camera channel
                # until the driver posts the terminal ACP outcome.
                "x-completion": {"actions": ["record_video"],
                                 "timeout": self._max_duration_s + 15},
                # Moves nothing, so it shares no physical channel with any
                # motion card; the dedicated label keeps a photo from queueing
                # behind a gesture (an undeclared actuator waits on every
                # pending action), while two recordings still serialise.
                "x-resource": "camera",
            },
            "configSchema": {"type": "object", "properties": {
                "camera": {**camera_property, "default": "left"},
            }},
        }

    def get_tools(self) -> list[dict]:
        return [self.get_tool()]

    # ── frame cache ──────────────────────────────────────────────────────────

    def _ensure_subscription(self, side: str) -> str:
        topic = self._topics[side]
        with self._condition:
            if topic not in self._streams:
                self._streams[topic] = {"latest": None, "sequence": 0}
                try:
                    self._streams[topic]["subscription"] = self._node.create_subscription(
                        CompressedImage, topic,
                        lambda msg, t=topic: self._on_frame(t, msg),
                        qos_profile_sensor_data,
                    )
                except Exception:
                    del self._streams[topic]
                    raise
        return topic

    def _on_frame(self, topic: str, msg) -> None:
        fmt = str(getattr(msg, "format", "")).lower()
        if "jpeg" not in fmt and "jpg" not in fmt:
            return
        data = bytes(msg.data)
        if not _is_jpeg(data):
            return
        with self._condition:
            stream = self._streams.get(topic)
            if stream is None:
                return
            stream["sequence"] += 1
            stream["latest"] = (data, time.monotonic(), stream["sequence"])
            self._condition.notify_all()

    def _frame(self, topic: str, after_sequence: int | None = None,
               timeout_s: float = _FIRST_FRAME_TIMEOUT_S, cancel: threading.Event | None = None):
        deadline = time.monotonic() + timeout_s
        with self._condition:
            while True:
                if cancel is not None and cancel.is_set():
                    raise RuntimeError("Video recording was cancelled")
                frame = self._streams[topic]["latest"]
                if (frame is not None
                        and time.monotonic() - frame[1] <= _MAX_FRAME_AGE_S
                        and (after_sequence is None or frame[2] > after_sequence)):
                    return frame
                remaining = deadline - time.monotonic()
                if remaining <= 0:
                    raise RuntimeError(
                        f"No fresh JPEG frame on {topic} within {timeout_s:.0f}s; "
                        "start the T800 camera card and check the Odin2 stream "
                        "(driver_health → odin2_camera_left/right)")
                self._condition.wait(min(0.1, remaining))

    def _freshness(self, side: str) -> dict:
        topic = self._ensure_subscription(side)
        with self._condition:
            frame = self._streams[topic]["latest"]
        age = time.monotonic() - frame[1] if frame else None
        ready = age is not None and age <= _MAX_FRAME_AGE_S
        return {"camera": side, "topic": topic, "ready": ready,
                "latest_frame_age_s": round(age, 3) if age is not None else None}

    # ── actions ──────────────────────────────────────────────────────────────

    def start(self) -> dict:
        # Bundle startup precedes executor spinning: never wait for DDS here.
        # Subscriptions are created now so frames are cached by the first call.
        for side in _SIDES:
            self._ensure_subscription(side)
        return {"state": "ready"}

    def _new_path(self, directory: str = "photos", prefix: str = "IMG",
                  suffix: str = ".jpg") -> Path:
        target = self._output_dir / directory
        target.mkdir(parents=True, exist_ok=True)
        stamp = datetime.now().strftime("%Y%m%d_%H%M%S_%f")
        return target / f"{prefix}_{stamp}_{uuid4().hex[:8]}{suffix}"

    @staticmethod
    def _remove_partial(path: Path) -> str | None:
        try:
            path.unlink(missing_ok=True)
        except OSError as exc:
            log.error("[vision_capture] could not remove incomplete %s: %s", path, exc)
            return str(exc)
        return None

    def _capture_photo(self, args: dict) -> dict:
        path = None
        side = args.get("camera") or self._camera
        try:
            if side not in _SIDES:
                raise ValueError("camera must be left or right")
            topic = self._ensure_subscription(side)
            # Only a frame that arrives after this request is accepted, so a
            # photo can never be an image cached before the call (or one cached
            # from the other side before a camera switch).
            with self._condition:
                sequence = self._streams[topic]["sequence"]
            data, received, _ = self._frame(topic, sequence)
            path = self._new_path()
            path.write_bytes(data)
            return {"ok": True, "media_type": "photo", "camera": side,
                    "file_path": str(path), "bytes": len(data),
                    "captured_at": datetime.now().isoformat(timespec="seconds"),
                    "frame_age_s": round(time.monotonic() - received, 3)}
        except Exception as exc:
            if path is not None:
                self._remove_partial(path)
            return {"ok": False, "code": "CAPTURE_FAILED", "message": str(exc)}

    # ── video ────────────────────────────────────────────────────────────────

    @staticmethod
    def _encoder_available() -> bool:
        return all(shutil.which(name) is not None for name in ("ffmpeg", "ffprobe"))

    @staticmethod
    def _write_frame(process, data: bytes, cancel: threading.Event) -> None:
        # Never block indefinitely on a wedged encoder, and never hold a
        # buffered stdin lock that would keep stop() from cancelling.
        pending = memoryview(data)
        deadline = time.monotonic() + 3
        while pending:
            if cancel.is_set():
                raise RuntimeError("Video recording was cancelled")
            if process.poll() is not None:
                raise RuntimeError("ffmpeg exited while recording")
            if time.monotonic() >= deadline:
                raise RuntimeError("ffmpeg input timed out")
            if select.select([], [process.stdin], [], 0.1)[1]:
                try:
                    pending = pending[os.write(process.stdin.fileno(), pending):]
                except BlockingIOError:
                    pass

    def _record_video(self, active: dict) -> dict:
        cancel = active["cancel"]
        topic = active["topic"]
        process = None
        path = active["path"]
        completed = False
        try:
            # Start from a frame that arrives after the request, never a cached one.
            with self._condition:
                sequence = self._streams[topic]["sequence"]
            frame = self._frame(topic, sequence, cancel=cancel)
            with tempfile.TemporaryFile() as errors:
                process = subprocess.Popen([
                    "ffmpeg", "-nostdin", "-y", "-loglevel", "error",
                    "-use_wallclock_as_timestamps", "1", "-f", "mjpeg",
                    "-probesize", "32", "-analyzeduration", "0",
                    "-framerate", str(self._fps), "-i", "pipe:0", "-an",
                    "-c:v", "libx264", "-preset", "ultrafast", "-threads", "2",
                    # Normalise the timeline, keep real-time playback at a
                    # constant output rate, and extend the last frame to the
                    # requested end so a 5 s request yields exactly 5 s.
                    "-vf", ("scale=out_range=tv,pad=ceil(iw/2)*2:ceil(ih/2)*2,"
                            f"setpts=PTS-STARTPTS,fps={self._fps},tpad=stop_mode=clone:stop=-1"),
                    "-frames:v", str(self._fps * active["duration_s"]),
                    "-pix_fmt", "yuv420p", "-color_range", "tv", "-vsync", "vfr",
                    "-movflags", "+faststart", str(path),
                ], stdin=subprocess.PIPE, stdout=subprocess.DEVNULL, stderr=errors, bufsize=0)
                os.set_blocking(process.stdin.fileno(), False)
                with self._recording_lock:
                    active["process"] = process
                deadline = time.monotonic() + active["duration_s"]
                frames = 0
                while True:
                    tick = time.monotonic()
                    self._write_frame(process, frame[0], cancel)
                    frames += 1
                    cancel.wait(min(max(0.0, 1 / self._fps - (time.monotonic() - tick)),
                                    max(0.0, deadline - time.monotonic())))
                    remaining = deadline - time.monotonic()
                    if remaining <= 0:
                        break
                    try:
                        frame = self._frame(topic, frame[2], min(remaining, _MAX_FRAME_AGE_S), cancel)
                    except RuntimeError:
                        # A healthy source may simply have no new frame exactly
                        # at the deadline; a stalled one must still fail.
                        if (not cancel.is_set() and time.monotonic() >= deadline
                                and time.monotonic() - frame[1] < _MAX_FRAME_AGE_S):
                            break
                        raise
                if frames < min(2, self._fps * active["duration_s"]):
                    raise RuntimeError("Not enough fresh frames to record video")
                # The mjpeg demuxer emits a frame only after it sees the start of
                # the next one; repeat the last frame so the final one is decoded.
                # `-frames:v` caps the output, so the duration is unchanged.
                self._write_frame(process, frame[0], cancel)
                process.stdin.close()
                encode_deadline = time.monotonic() + 10
                while process.poll() is None:
                    if cancel.wait(0.1):
                        raise RuntimeError("Video recording was cancelled")
                    if time.monotonic() >= encode_deadline:
                        raise RuntimeError("ffmpeg finalization timed out")
                if process.returncode != 0 or not path.exists() or path.stat().st_size == 0:
                    errors.seek(0)
                    raise RuntimeError(errors.read(4096).decode("utf-8", "replace")
                                       or "ffmpeg failed to create MP4")
            media = self._probe_video(path, active["duration_s"], self._fps)
            if cancel.is_set():
                raise RuntimeError("Video recording was cancelled")
            completed = True
            return {"ok": True, "media_type": "video", "camera": active["camera"],
                    "file_path": str(path), "recorded_duration_s": media["duration_s"],
                    "frames": frames, "bytes": path.stat().st_size,
                    "captured_at": _timestamp()}
        except Exception as exc:
            return {"ok": False,
                    "code": "RECORD_CANCELLED" if cancel.is_set() else "RECORD_FAILED",
                    "message": str(exc)}
        finally:
            if process is not None:
                if process.poll() is None:
                    process.kill()
                    process.wait(timeout=2)
                if not process.stdin.closed:
                    process.stdin.close()
            with self._recording_lock:
                active["process"] = None
            if not completed:
                self._remove_partial(path)

    @staticmethod
    def _probe_video(path: Path, requested: int, fps: int) -> dict:
        """Report completion only once the muxed file has the requested duration."""
        metadata = json.loads(subprocess.check_output([
            "ffprobe", "-v", "error", "-select_streams", "v:0",
            "-show_entries", "format=duration:stream=duration,nb_frames", "-of", "json", str(path),
        ], stderr=subprocess.PIPE, timeout=5))
        if not metadata.get("streams"):
            raise RuntimeError("Completed file has no video stream")
        stream = metadata["streams"][0]
        duration = float(metadata["format"]["duration"])
        stream_duration = float(stream["duration"])
        frames = int(stream["nb_frames"])
        if (abs(duration - requested) > 0.001 or abs(stream_duration - requested) > 0.001
                or frames != requested * fps):
            raise RuntimeError(f"Invalid completed video: duration={duration}s, "
                               f"stream={stream_duration}s, frames={frames}")
        return {"duration_s": duration, "frames": frames}

    def _record_video_async(self, active: dict) -> None:
        try:
            result = self._record_video(active)
        except Exception as exc:
            result = {"ok": False, "code": "RECORD_FAILED", "message": str(exc)}
        with self._recording_lock:
            # stop() may race a successful encode; cancellation wins until the
            # terminal result is committed under this same lock.
            if active["cancel"].is_set():
                if result.get("ok"):
                    self._remove_partial(Path(result["file_path"]))
                result = {"ok": False, "code": "RECORD_CANCELLED",
                          "message": "Video recording was cancelled"}
            status = "completed" if result.get("ok") else (
                "cancelled" if result.get("code") == "RECORD_CANCELLED" else "error")
            self._last_recording = {"action_id": active["action_id"], "status": status,
                                    "result": result}
            active["state"] = status
            active["finished"] = True
        try:
            # Releases Core's pending barrier on the camera channel.
            self._acp_notify(active["action_id"], status, result, CARD)
        except Exception as exc:
            log.warning("[vision_capture] ACP completion failed: %s", exc)
        finally:
            with self._recording_lock:
                self._active_recording = None

    def _start_video_recording(self, args: dict) -> dict:
        requested = args.get("duration_s", min(5, self._max_duration_s))
        if type(requested) is not int or not 1 <= requested <= self._max_duration_s:
            return {"ok": False, "code": "INVALID_DURATION",
                    "message": f"duration_s must be an integer between 1 and {self._max_duration_s}"}
        if not self._encoder_available():
            return {"ok": False, "code": "RECORD_FAILED",
                    "message": "ffmpeg and ffprobe are required for record_video"}
        side = args.get("camera") or self._camera
        if side not in _SIDES:
            return {"ok": False, "code": "RECORD_FAILED", "message": "camera must be left or right"}
        with self._recording_lock:
            if self._active_recording is not None:
                return {"ok": False, "code": "RECORD_IN_PROGRESS",
                        "message": "A video recording is already in progress"}
            topic = self._ensure_subscription(side)
            action_id = f"vision_capture_record_video_{uuid4().hex}"
            queued_at = _timestamp()
            path = self._new_path("videos", "VID", ".mp4")
            active = {"action_id": action_id, "state": "recording", "duration_s": requested,
                      "camera": side, "topic": topic, "started_at": queued_at,
                      "cancel": threading.Event(), "process": None, "path": path,
                      "finished": False}
            thread = threading.Thread(target=self._record_video_async, args=(active,),
                                      daemon=True, name="t800_vision_capture_record_video")
            active["thread"] = thread
            self._active_recording = active
            try:
                thread.start()
            except Exception:
                self._active_recording = None
                raise
        return {"ok": True, "state": "recording", "action_id": action_id,
                "media_type": "video", "camera": side, "requested_duration_s": requested,
                "queued_at": queued_at, "file_path": str(path),
                "message": "Recording started; file_path is the completed MP4 destination."}

    # ── lifecycle and dispatch ───────────────────────────────────────────────

    def stop(self) -> dict:
        """Cancel an in-progress recording and wait for its cleanup; photos need nothing."""
        with self._recording_lock:
            active = self._active_recording
        if active is None:
            return {"state": "idle"}
        self.halt()
        active["thread"].join(timeout=6)
        with self._recording_lock:
            stopping = self._active_recording is active
        return {"state": "stopping" if stopping else "idle", "action_id": active["action_id"]}

    def halt(self) -> dict:
        """Cancel an in-progress recording without waiting for the worker.

        The bundle's ``stop_all`` calls ``halt`` on every plugin first, then
        ``stop``; signalling here lets every card's output stop promptly, and
        the join happens once, in ``stop``.
        """
        with self._recording_lock:
            active = self._active_recording
            if active is None:
                return {"state": "idle"}
            if not active.get("finished"):
                active["cancel"].set()
                active["state"] = "stopping"
            process = active["process"]
        with self._condition:
            self._condition.notify_all()
        if process is not None and process.poll() is None:
            try:
                process.terminate()
            except ProcessLookupError:
                pass
        return {"state": "stopping", "action_id": active["action_id"]}

    def _info(self) -> dict:
        cameras = [self._freshness(side) for side in _SIDES]
        default = next(c for c in cameras if c["camera"] == self._camera)
        with self._recording_lock:
            active = self._active_recording
            public = ({key: active[key] for key in
                       ("action_id", "state", "duration_s", "camera", "started_at")}
                      if active else None)
            last = self._last_recording
        return {"ok": default["ready"],
                "state": "ready" if default["ready"] else "waiting_for_camera",
                "camera": self._camera, "cameras": cameras,
                "output_dir": str(self._output_dir),
                "photos_dir": str(self._output_dir / "photos"),
                "videos_dir": str(self._output_dir / "videos"),
                "fps": self._fps, "max_duration_s": self._max_duration_s,
                "encoder_available": self._encoder_available(),
                "active_recording": public, "last_recording": last,
                "max_frame_age_s": _MAX_FRAME_AGE_S}

    def dispatch(self, action: str, args: dict) -> dict | None:
        args = {k: v for k, v in (args or {}).items() if not k.startswith("_")}
        if action == "start":
            return self.start()
        if action == "stop":
            return self.stop()
        if action == "info":
            return self._info()
        if action == "capture_photo":
            return self._capture_photo(args)
        if action == "record_video":
            return self._start_video_recording(args)
        if action == "list_cameras":
            return {"ok": True, "cameras": [self._freshness(side) for side in _SIDES]}
        if action == "config":
            camera = args.get("camera", self._camera)
            if camera not in _SIDES:
                return {"ok": False, "code": "INVALID_CAMERA",
                        "message": "camera must be left or right"}
            with self._recording_lock:
                if self._active_recording is not None and camera != self._camera:
                    return {"ok": False, "code": "RECORD_IN_PROGRESS",
                            "message": "Stop recording before changing the default camera"}
            with self._config_lock:
                self._camera = camera
            return {"ok": True, "camera": camera}
        return {"error": f"unknown action: {action}"}
