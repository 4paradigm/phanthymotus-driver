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
import math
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
_FRAME_WRITE_TIMEOUT_S = 3.0
_FFMPEG_FINALIZE_TIMEOUT_S = 10.0
_FFPROBE_TIMEOUT_S = 5.0
_ACP_CALLBACK_TIMEOUT_S = 5.0  # device._t800_acp_notify
_SCHEDULING_MARGIN_S = 2.0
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
        self._recording_lock = threading.Lock()
        self._active_recording: dict | None = None
        self._last_recording: dict | None = None
        self._acp_notify = acp_notify or _default_acp_notify
        self._node = Node("t800_vision_capture", context=ros2.ctx_core)
        ros2.executor_core.add_node(self._node)

    # ── tool definition ──────────────────────────────────────────────────────

    def get_tool(self) -> dict:
        # Track the background recording through the terminal ACP callback.
        # All frame writes share one overrun allowance, not one per frame.
        completion_timeout = math.ceil(
            _FIRST_FRAME_TIMEOUT_S
            + self._max_duration_s
            + _FRAME_WRITE_TIMEOUT_S
            + _FFMPEG_FINALIZE_TIMEOUT_S
            + _FFPROBE_TIMEOUT_S
            + _ACP_CALLBACK_TIMEOUT_S
            + _SCHEDULING_MARGIN_S
        )
        default_duration = min(5, self._max_duration_s)
        camera_property = {
            "type": "string", "enum": list(_SIDES), "default": "left",
            "description": "Odin2 双目中的哪一路：left 左目，right 右目；省略时默认使用左目。",
        }
        return {
            "name": CARD, "type": "actuator", "multiInstance": False,
            "description": f"拍下 T800 Odin2 左目或右目的当前画面（JPEG），或录制一段 1–{self._max_duration_s} 秒无声 MP4，返回文件路径，可直接用于飞书发送或存档。",
            "inputSchema": {
                "type": "object",
                "properties": {
                    "action": {"type": "string",
                               "enum": ["start", "capture_photo", "record_video",
                                        "stop_recording", "info", "stop"]},
                    "camera": camera_property,
                    "duration_s": {"type": "integer", "minimum": 1,
                                   "maximum": self._max_duration_s,
                                   "default": default_duration,
                                   "description": f"默认{default_duration}s,最大{self._max_duration_s}s"},
                },
                "required": ["action"],
                "additionalProperties": False,
                "x-action-params": {
                    "start": {"params": [], "description": "启用卡片；相机是否有画面看 info。"},
                    "capture_photo": {"params": ["camera"],
                                      "description": "等待所选相机的下一帧新画面并保存为 JPG，返回 file_path。"},
                    "record_video": {"params": ["duration_s", "camera"],
                                     "description": f"后台录制无声 H.264 MP4，默认 {default_duration} 秒；file_path 仅为目标路径，确认原任务 completed 后才能使用。"},
                    "stop_recording": {"params": [], "description": "提前结束并保存录像；以原录像的 ACP 完成结果为准。"},
                    "info": {"params": [], "description": "查看默认相机、保存目录、画面新鲜度、编码器与录像状态。"},
                    "stop": {"params": [], "description": "取消正在进行的录像并删除未完成的文件。"},
                },
                "x-hooks": {"on_interrupt_recording": {"action": "stop_recording"}},
                # A foreground ACP would block this tool's own stop calls.
                # Relayed JPEGs are shared; _recording_lock guards the one encoder.
                "x-completion": {"actions": ["record_video"],
                                 "background": True,
                                 "timeout": completion_timeout},
                "x-resource": "camera",
            },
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
        # CompressedImage permits an empty format for a JPEG stream.
        fmt = str(getattr(msg, "format", "")).strip().lower()
        if fmt and "jpeg" not in fmt and "jpg" not in fmt:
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
               timeout_s: float = _FIRST_FRAME_TIMEOUT_S, cancel: threading.Event | None = None,
               finish: threading.Event | None = None):
        deadline = time.monotonic() + timeout_s
        with self._condition:
            while True:
                if cancel is not None and cancel.is_set():
                    raise RuntimeError("Video recording was cancelled")
                if finish is not None and finish.is_set():
                    raise RuntimeError("Recording stopped before the first fresh frame")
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
        tmp = None
        side = args.get("camera", "left")
        try:
            if side not in _SIDES:
                raise ValueError("camera must be left or right")
            topic = self._ensure_subscription(side)
            # Only a frame that arrives after this request is accepted, so a
            # photo can never be an image cached before the call (or one cached
            # from the other side before a camera switch).
            with self._condition:
                sequence = self._streams[topic]["sequence"]
            data, received, _ = self._frame(topic, sequence, timeout_s=_FIRST_FRAME_TIMEOUT_S)
            path = self._new_path()
            tmp = path.with_suffix(".tmp")
            tmp.write_bytes(data)
            os.replace(tmp, path)
            return {"ok": True, "media_type": "photo", "camera": side,
                    "file_path": str(path), "bytes": len(data),
                    "captured_at": _timestamp(),
                    "frame_age_s": round(time.monotonic() - received, 3)}
        except Exception as exc:
            if tmp is not None:
                self._remove_partial(tmp)
            return {"ok": False, "code": "CAPTURE_FAILED", "message": str(exc)}

    # ── video ────────────────────────────────────────────────────────────────

    @staticmethod
    def _encoder_available() -> bool:
        return all(shutil.which(name) is not None for name in ("ffmpeg", "ffprobe"))

    @staticmethod
    def _write_frame(process, data: bytes, cancel: threading.Event,
                     recording_deadline: float) -> None:
        # Never block indefinitely on a wedged encoder, and never hold a
        # buffered stdin lock that would keep stop() from cancelling.
        pending = memoryview(data)
        deadline = min(recording_deadline, time.monotonic() + _FRAME_WRITE_TIMEOUT_S)
        while pending:
            if cancel.is_set():
                raise RuntimeError("Video recording was cancelled")
            if process.poll() is not None:
                raise RuntimeError("ffmpeg exited while recording")
            remaining = deadline - time.monotonic()
            if remaining <= 0:
                raise RuntimeError("ffmpeg input timed out")
            if select.select([], [process.stdin], [], min(0.1, remaining))[1]:
                try:
                    pending = pending[os.write(process.stdin.fileno(), pending):]
                except BlockingIOError:
                    pass

    @staticmethod
    def _encoder_error(errors, cause: str) -> RuntimeError:
        # pread leaves the child's file position alone if it is still exiting.
        try:
            fd = errors.fileno()
            detail = os.pread(fd, 2048, max(0, os.fstat(fd).st_size - 2048))
        except OSError:
            return RuntimeError(cause)
        text = detail.decode("utf-8", "replace").strip()
        return RuntimeError(f"{cause}: {text}" if text else cause)

    def _record_video(self, active: dict) -> dict:
        cancel = active["cancel"]
        topic = active["topic"]
        process = None
        path = active["path"]
        completed = False
        try:
            # Admission captures the baseline before the worker can be delayed.
            finish = active["finish"]
            frame = self._frame(topic, active["sequence"], timeout_s=_FIRST_FRAME_TIMEOUT_S,
                                cancel=cancel, finish=finish)
            target = self._fps * active["duration_s"]
            with tempfile.TemporaryFile() as errors:
                process = subprocess.Popen([
                    "ffmpeg", "-nostdin", "-y", "-loglevel", "error",
                    "-f", "mjpeg",
                    "-probesize", "32", "-analyzeduration", "0",
                    "-framerate", str(self._fps), "-i", "pipe:0", "-an",
                    "-c:v", "libx264", "-preset", "ultrafast", "-threads", "2",
                    "-vf", "scale=out_range=tv,pad=ceil(iw/2)*2:ceil(ih/2)*2",
                    "-pix_fmt", "yuv420p", "-color_range", "tv", "-vsync", "vfr",
                    "-frames:v", str(target), "-movflags", "+faststart", str(path),
                ], stdin=subprocess.PIPE, stdout=subprocess.DEVNULL, stderr=errors, bufsize=0)
                os.set_blocking(process.stdin.fileno(), False)
                with self._recording_lock:
                    active["process"] = process
                start = time.monotonic()
                write_deadline = start + active["duration_s"] + _FRAME_WRITE_TIMEOUT_S
                def write_frame(data):
                    try:
                        self._write_frame(process, data, cancel, write_deadline)
                    except (OSError, RuntimeError) as exc:
                        if cancel.is_set():
                            raise
                        raise self._encoder_error(errors, str(exc)) from exc

                frames = 0
                first_sequence = frame[2]
                while frames < target and not finish.is_set():
                    # Reuse a recent frame for a slower camera, but never keep
                    # encoding a stalled feed for the rest of the recording.
                    if frames:
                        with self._condition:
                            frame = self._streams[topic]["latest"]
                    if frame is None or time.monotonic() - frame[1] >= _MAX_FRAME_AGE_S:
                        raise RuntimeError("Camera stream stalled during video recording")
                    write_frame(frame[0])
                    frames += 1
                    finish.wait(max(0.0, start + frames / self._fps - time.monotonic()))
                if cancel.is_set():
                    raise RuntimeError("Video recording was cancelled")
                if not frames or (frames > 1 and frame[2] == first_sequence):
                    raise RuntimeError("Not enough fresh frames to record video")
                # Some MJPEG demuxers need the next SOI. Only send a duplicate
                # when the output cap will discard it, never pad an early stop.
                if frames == target:
                    write_frame(frame[0])
                process.stdin.close()
                encode_deadline = time.monotonic() + _FFMPEG_FINALIZE_TIMEOUT_S
                while process.poll() is None:
                    if cancel.wait(0.1):
                        raise RuntimeError("Video recording was cancelled")
                    if time.monotonic() >= encode_deadline:
                        raise RuntimeError("ffmpeg finalization timed out")
                if process.returncode != 0 or not path.exists() or path.stat().st_size == 0:
                    raise self._encoder_error(errors, "ffmpeg failed to create MP4")
            media = self._probe_video(path, frames, self._fps)
            if cancel.is_set():
                raise RuntimeError("Video recording was cancelled")
            result = {"ok": True, "media_type": "video", "camera": active["camera"],
                      "file_path": str(path), "recorded_duration_s": media["duration_s"],
                      "stopped_early": frames < target, "requested_duration_s": active["duration_s"],
                      "frames": frames, "bytes": path.stat().st_size,
                      "captured_at": _timestamp()}
            completed = True
            return result
        except Exception as exc:
            return {"ok": False,
                    "code": "RECORD_CANCELLED" if cancel.is_set() else "RECORD_FAILED",
                    "message": str(exc)}
        finally:
            try:
                if process is not None and process.poll() is None:
                    process.kill()
                    process.wait(timeout=2)
            except (OSError, subprocess.TimeoutExpired) as exc:
                log.warning("[vision_capture] ffmpeg cleanup failed: %s", exc)
            try:
                if process is not None and not process.stdin.closed:
                    process.stdin.close()
            finally:
                with self._recording_lock:
                    active["process"] = None
                if not completed:
                    self._remove_partial(path)

    @staticmethod
    def _probe_video(path: Path, expected_frames: int, fps: int) -> dict:
        """Verify both the fixed-duration and early-finish paths to one millisecond."""
        requested = expected_frames / fps
        metadata = json.loads(subprocess.check_output([
            "ffprobe", "-v", "error", "-select_streams", "v:0",
            "-show_entries", "format=duration:stream=duration,nb_frames", "-of", "json", str(path),
        ], stderr=subprocess.PIPE, timeout=_FFPROBE_TIMEOUT_S))
        if not metadata.get("streams"):
            raise RuntimeError("Completed file has no video stream")
        stream = metadata["streams"][0]
        duration = float(metadata["format"]["duration"])
        stream_duration = float(stream["duration"])
        frames = int(stream["nb_frames"])
        if (abs(duration - requested) > 0.001 or abs(stream_duration - requested) > 0.001
                or frames != expected_frames):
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
            # Release only after encoder/file cleanup, before any slow ACP I/O.
            if self._active_recording is active:
                self._active_recording = None
            active["released"].set()
        try:
            # Only the original recording reports a terminal result.
            self._acp_notify(active["action_id"], status, result, CARD)
        except Exception as exc:
            log.warning("[vision_capture] ACP completion failed: %s", exc)

    def _start_video_recording(self, args: dict) -> dict:
        requested = args.get("duration_s", min(5, self._max_duration_s))
        if type(requested) is not int or not 1 <= requested <= self._max_duration_s:
            return {"ok": False, "code": "INVALID_DURATION",
                    "message": f"duration_s must be an integer between 1 and {self._max_duration_s}"}
        if not self._encoder_available():
            return {"ok": False, "code": "RECORD_FAILED",
                    "message": "ffmpeg and ffprobe are required for record_video"}
        side = args.get("camera", "left")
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
            with self._condition:
                sequence = self._streams[topic]["sequence"]
            active = {"action_id": action_id, "state": "recording", "duration_s": requested,
                      "sequence": sequence,
                      "camera": side, "topic": topic, "started_at": queued_at,
                      "cancel": threading.Event(), "process": None, "path": path,
                      "finish": threading.Event(),
                      "released": threading.Event()}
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

    def _stop_recording(self) -> dict:
        """Request EOF, leaving finalization and the sole ACP callback to the worker."""
        with self._recording_lock:
            active = self._active_recording
            if active is None:
                return {"ok": True, "action": "stop_recording", "state": "idle",
                        "stop_requested": False, "message": "当前没有正在进行的录像。"}
            if active["cancel"].is_set():
                return {"ok": False, "action": "stop_recording", "state": "stopping",
                        "stop_requested": False, "code": "RECORD_CANCELLED",
                        "message": "录像正在取消，无法保存本次片段。"}
            active["state"] = "finalizing"
            active["finish"].set()
        with self._condition:
            self._condition.notify_all()
        return {"ok": True, "action": "stop_recording", "state": "finalizing",
                "stop_requested": True,
                "message": "已收到停止录制请求，正在处理视频。",
                "camera": active["camera"], "requested_duration_s": active["duration_s"],
                "action_id": active["action_id"]}

    # ── lifecycle and dispatch ───────────────────────────────────────────────

    def stop(self) -> dict:
        """Cancel an in-progress recording and wait for its cleanup; photos need nothing."""
        active = self._cancel_recording()
        if active is not None and active["thread"] is not threading.current_thread():
            active["released"].wait(timeout=6)
        return {"state": "idle"}

    def halt(self) -> dict:
        """Cancel an in-progress recording without waiting for the worker.

        The bundle's ``stop_all`` calls ``halt`` on every plugin first, then
        ``stop``; signalling here lets every card's output stop promptly, and
        only ``stop`` waits for media cleanup.
        """
        active = self._cancel_recording()
        if active is None:
            return {"state": "idle"}
        return {"state": "stopping", "action_id": active["action_id"]}

    def _cancel_recording(self) -> dict | None:
        with self._recording_lock:
            active = self._active_recording
            if active is None:
                return None
            active["cancel"].set()
            active["finish"].set()
            active["state"] = "stopping"
            process = active["process"]
        with self._condition:
            self._condition.notify_all()
        if process is not None and process.poll() is None:
            try:
                process.terminate()
            except ProcessLookupError:
                pass
        return active

    def _info(self) -> dict:
        cameras = [self._freshness(side) for side in _SIDES]
        default = next(c for c in cameras if c["camera"] == "left")
        with self._recording_lock:
            active = self._active_recording
            public = ({key: active[key] for key in
                       ("action_id", "state", "duration_s", "camera", "started_at")}
                      if active else None)
            last = self._last_recording
        return {"ok": default["ready"],
                "state": "ready" if default["ready"] else "waiting_for_camera",
                "camera": "left", "cameras": cameras,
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
            try:
                return self._start_video_recording(args)
            except Exception as exc:
                return {"ok": False, "code": "RECORD_FAILED", "message": str(exc)}
        if action == "stop_recording":
            return self._stop_recording()
        return {"error": f"unknown action: {action}"}
