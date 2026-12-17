"""Archive JPEG and silent H.264 MP4 from an existing FR3 RGB route."""

from contextlib import contextmanager
from dataclasses import dataclass
from datetime import datetime
import json
import logging
import math
import os
from pathlib import Path
import select
import shutil
import ssl
import subprocess
import tempfile
import threading
import time
from urllib.parse import urlsplit
import urllib.request
from uuid import uuid4

from common.snapshot_archive import (
    RecordingSlot, build_channel_path, publish_file, terminate_process, write_file_atomic,
)

LOG = logging.getLogger(__name__)
DATA_ROOT = Path("/opt/phanthy-motus/data")
DEFAULT_OUTPUT = DATA_ROOT / "vision_capture/franka/fr3"
FIRST_FRAME_S = 5.0
MAX_FRAME_AGE_S = 3.0
AUTO_SOURCE = "@auto"


def timestamp():
    return datetime.now().astimezone().isoformat(timespec="milliseconds")


def failure(code, exc):
    return {"ok": False, "code": code, "message": str(exc)}


@dataclass(frozen=True)
class Source:
    instance: str
    name: str
    topic: str
    frame_id: str
    binding: object
    fps: int | None

    def public(self):
        # The optical frame encodes the physical camera serial.
        return {"camera": "external", "external_instance_id": self.instance,
                "name": self.name, "topic": self.topic}


class JpegFrames:
    """A bounded mailbox for fresh JPEGs from a specific optical frame."""

    def __init__(self, node, source, cancel, check_source):
        self._clock = node.get_clock()
        self._started_ns = self._clock.now().nanoseconds
        self._frame_id = source.frame_id
        self._cancel = cancel
        self._check_source = check_source
        self._condition = threading.Condition()
        self._latest = None

    def receive(self, message):
        if message.header.frame_id != self._frame_id:
            return
        stamp = message.header.stamp
        stamp_ns = stamp.sec * 1_000_000_000 + stamp.nanosec
        age = (self._clock.now().nanoseconds - stamp_ns) / 1e9
        if stamp_ns < self._started_ns or not 0 <= age < MAX_FRAME_AGE_S:
            return
        if not any(fmt in message.format.lower() for fmt in ("jpeg", "jpg")):
            return
        data = bytes(message.data)
        if not data.startswith(b"\xff\xd8") or not data.endswith(b"\xff\xd9"):
            return
        with self._condition:
            if self._latest is None or stamp_ns > self._latest[0]:
                self._latest = (stamp_ns, time.monotonic() - age, data)
                self._condition.notify_all()

    def next(self, after, deadline, max_age=MAX_FRAME_AGE_S):
        while True:
            self.check()
            now = time.monotonic()
            with self._condition:
                frame = self._latest
                if frame and frame[0] > after and frame[1] <= deadline and now - frame[1] < max_age:
                    return frame
                remaining = deadline - now
                if remaining <= 0:
                    return None
                self._condition.wait(min(0.1, remaining))

    def check(self):
        if self._cancel.is_set():
            raise RuntimeError("Capture cancelled")
        self._check_source()


class VisionCapturePlugin:
    PREFIX = "vision_capture"

    def __init__(self, config, executor, camera, *, notify=None):
        self._executor = executor
        self._camera = camera
        self._output = Path(config.get("output_dir", DEFAULT_OUTPUT))
        self._fps = max(1, min(15, int(config.get("fps", 15))))
        self._max_duration = max(1, min(30, int(config.get("max_duration_s", 30))))
        self._default_duration = min(5, self._max_duration)
        self._instance = config.get("external_instance_id", "")
        self._lock = threading.RLock()
        self._recorder = RecordingSlot(self.PREFIX, lock=self._lock,
                                       notify=notify or self._deliver_terminal,
                                       response_timeout_s=5, join_timeout_s=5)
        self._enabled = False
        self._photo = None
        self._recording_source = None

    def get_tools(self):
        actions = {
            "start": ([], "启用拍照和录像卡"),
            "capture_photo": (["external_instance_id"], "把所选相机的新鲜 RGB 帧保存为 JPG"),
            "record_video": (["duration_s", "external_instance_id"], "录制无声 H.264 MP4，受理后等待完成"),
            "list_cameras": ([], "列出已运行且有新帧的 RGB 相机实例"),
            "info": ([], "查看当前选源、文件目录及录像状态"),
            "cancel": ([], "取消当前录像并清理该次未完成文件"),
            "stop": ([], "停止本卡并取消未完成的拍摄，保留原相机流"),
        }
        camera = {"type": "string", "enum": ["external"], "default": "external"}
        choices = [{"const": instance, "title": instance}
                   for instance in self._camera.configured_rgb_instances()]
        instance = {
            "type": "string", "default": "",
            "enum": ["", *(choice["const"] for choice in choices)],
            "oneOf": [{"const": "", "title": "沿用默认相机"}, *choices],
            "description": "仅用于这一次拍照或录像。",
        }
        return [{
            "name": self.PREFIX, "type": "actuator", "multiInstance": False,
            "description": "Save a fresh FR3 RGB JPEG or a silent H.264 MP4 from an active ext_camera.",
            "inputSchema": {
                "type": "object", "required": ["action"], "additionalProperties": False,
                "properties": {
                    "action": {"type": "string", "enum": list(actions)},
                    "camera": camera,
                    "external_instance_id": instance,
                    "duration_s": {"type": "integer", "minimum": 1, "maximum": self._max_duration,
                                   "default": self._default_duration},
                },
                "x-action-params": {name: {"params": params, "description": text}
                                    for name, (params, text) in actions.items()},
                "x-completion": {"actions": ["record_video"], "timeout": self._max_duration + 25},
            },
            "configSchema": {"type": "object", "properties": {
                "external_instance_id": {
                    "type": "string", "default": AUTO_SOURCE, "scope": "instance", "title": "默认 RGB 相机",
                    "oneOf": [{"const": AUTO_SOURCE, "title": "自动选择（仅一路 RGB 可用时）"}, *choices],
                    "description": "从已配置的 RGB 相机中选择。列表无机位时，先启动 RGB ext_camera 并刷新设备。",
                },
            }},
        }]

    def start(self):
        with self._lock:
            if not self._enabled and (self._photo is not None or self._recorder.active is not None):
                return {"ok": False, "state": "stopping"}
            self._enabled = True
        return {"ok": True, "state": "ready"}

    def _select(self, args):
        if args.get("camera", "external") != "external":
            raise ValueError("FR3 vision_capture requires an external RGB camera")
        instance = args.get("external_instance_id", "")
        if not isinstance(instance, str):
            raise ValueError("external_instance_id must be a string")
        instance = instance or self._instance
        sources = self._camera.rgb_sources()
        if not instance and len(sources) > 1:
            raise ValueError("Multiple RGB cameras are running; specify external_instance_id")
        if not instance:
            instance = next(iter(sources), "")
        if instance not in sources:
            raise ValueError("Select a running, fresh RGB ext_camera instance; depth and infrared are unsupported")
        return self._source(instance, sources[instance])

    @staticmethod
    def _source(instance, route):
        return Source(instance, route["name"], route["topic"], route["frame_id"],
                      route["binding"], route["fps"])

    def _check_source(self, source):
        route = self._camera.rgb_sources().get(source.instance)
        if route is None or route["binding"] is not source.binding:
            raise RuntimeError("Selected RGB route stopped, went stale or changed")

    @contextmanager
    def _subscribe(self, source, cancel):
        from rclpy.node import Node
        from rclpy.qos import qos_profile_sensor_data
        from sensor_msgs.msg import CompressedImage

        node = Node(f"fr3_capture_{uuid4().hex[:12]}", context=self._executor.context)
        try:
            frames = JpegFrames(node, source, cancel, lambda: self._check_source(source))
            node.create_subscription(CompressedImage, source.topic, frames.receive, qos_profile_sensor_data)
            self._executor.add_node(node)
            try:
                yield frames
            finally:
                self._executor.remove_node(node)
        finally:
            node.destroy_node()

    def _destination(self, folder, prefix, suffix):
        stamp = datetime.now().strftime("%Y%m%d_%H%M%S_%f")
        return self._output / folder / f"{prefix}_{stamp}_{uuid4().hex[:8]}{suffix}"

    @staticmethod
    def _temporary(path):
        return path.with_name(f".{path.stem}.{uuid4().hex}{path.suffix}")

    @staticmethod
    def _media(path, source, kind, captured_at):
        result = {"ok": True, "file_path": str(path), "media_type": kind,
                  "source": source.public(), "captured_at": captured_at}
        if path.is_relative_to(DATA_ROOT):
            result["channel_reply_path"] = build_channel_path(path, DATA_ROOT, channel_root="/work/resource")
        return result

    def _capture_photo(self, args):
        with self._lock:
            if not self._enabled:
                return failure("CAPTURE_FAILED", "vision_capture is stopped")
            if self._photo is not None:
                return failure("CAPTURE_FAILED", "A photo request is already in progress")
            try:
                source = self._select(args)
            except ValueError as exc:
                return failure("CAPTURE_FAILED", exc)
            if self._recorder.active is not None and source.binding is not self._recording_source.binding:
                return failure("RECORD_IN_PROGRESS", "Select the active recording's RGB source")
            cancel = self._photo = threading.Event()

        try:
            import cv2
            import numpy as np

            with self._subscribe(source, cancel) as frames:
                frame = frames.next(0, time.monotonic() + FIRST_FRAME_S)
                if frame is None:
                    raise RuntimeError("No fresh RGB JPEG received after the request")
                _, received, data = frame
                captured_at = timestamp()
            if cv2.imdecode(np.frombuffer(data, dtype=np.uint8), cv2.IMREAD_COLOR) is None:
                raise RuntimeError("Invalid JPEG from selected RGB camera")
            path = self._destination("photos", "IMG", ".jpg")
            @contextmanager
            def publish_guard():
                with self._lock:
                    frames.check()
                    yield

            write_file_atomic(path, data, publish_guard=publish_guard)
            return {**self._media(path, source, "photo", captured_at),
                    "frame_age_s": round(time.monotonic() - received, 3)}
        except Exception as exc:
            return failure("CAPTURE_FAILED", exc)
        finally:
            with self._lock:
                self._photo = None

    def _admit(self, args):
        duration = args.get("duration_s", self._default_duration)
        if type(duration) is not int or not 1 <= duration <= self._max_duration:
            return failure("INVALID_DURATION", f"duration_s must be an integer in [1, {self._max_duration}]")
        if not self._encoder_available():
            return failure("RECORD_FAILED", "ffmpeg and ffprobe are required")
        with self._lock:
            if not self._enabled:
                return failure("RECORD_FAILED", "vision_capture is stopped")
            if self._recorder.active is not None:
                return failure("RECORD_IN_PROGRESS", "A video recording is already in progress")
            try:
                source = self._select(args)
            except ValueError as exc:
                return failure("RECORD_FAILED", exc)
            if self._photo is not None:
                return failure("RECORD_FAILED", "Wait for the current photo request to complete")
            destination = self._destination("videos", "video", ".mp4")
            admitted = self._recorder.start(
                lambda session: self._record(session, source, destination), duration_s=duration)
            if not admitted["ok"]:
                return admitted
            self._recording_source = source
            queued_at = self._recorder.active.started_at
        return {**admitted, "state": "recording", "media_type": "video",
                "requested_duration_s": duration, "source": source.public(),
                "queued_at": queued_at, "file_path": str(destination),
                "message": "Recording accepted. The requested file is available after completion."}

    def response_sent(self, action_id):
        self._recorder.response_sent(action_id)

    def _record(self, session, source, destination):
        temporary = self._temporary(destination)
        session.set_temp_output(temporary)
        try:
            result = self._encode(session, source, temporary)
            with self._lock:
                if session.cancelled:
                    raise RuntimeError("Video recording was cancelled")
                self._check_source(source)
                publish_file(temporary, destination)
                session.set_final_output(destination)
            temporary.unlink()
            return {**self._media(destination, source, "video", result["captured_at"]),
                    "recorded_duration_s": result["duration_s"], "frames": result["frames"]}
        except Exception as exc:
            result = failure("RECORD_FAILED", exc)
            cleanup_error = session.discard_output()
            if cleanup_error:
                result["cleanup_error"] = cleanup_error
            return result

    def _encode(self, session, source, temporary):
        temporary.parent.mkdir(parents=True, exist_ok=True)
        with self._subscribe(source, session.cancel_event) as frames, tempfile.TemporaryFile() as errors:
            frame = frames.next(0, time.monotonic() + FIRST_FRAME_S)
            if frame is None:
                raise RuntimeError("No fresh RGB JPEG available for recording")
            captured_at = timestamp()
            process = subprocess.Popen(self._ffmpeg_command(temporary, session.duration_s),
                                       stdin=subprocess.PIPE, stdout=subprocess.DEVNULL,
                                       stderr=errors, bufsize=0)
            session.set_process(process)
            try:
                os.set_blocking(process.stdin.fileno(), False)
                written = self._feed_encoder(process, frames, frame, session, source)
                process.stdin.close()
                end = time.monotonic() + 10
                while process.poll() is None:
                    if session.cancel_event.wait(0.1):
                        raise RuntimeError("Video recording was cancelled")
                    if time.monotonic() >= end:
                        raise RuntimeError("ffmpeg finalization timed out")
                if process.returncode:
                    errors.seek(0)
                    detail = errors.read(1024).decode("utf-8", "replace").strip()
                    raise RuntimeError(detail or "ffmpeg failed to create MP4")
            finally:
                terminate_process(process)
                session.set_process(None)
        duration = self._probe(temporary, session.duration_s)
        with temporary.open("rb+") as stream:
            os.fsync(stream.fileno())
        return {"captured_at": captured_at, "duration_s": duration, "frames": written}

    def _ffmpeg_command(self, path, duration):
        filters = ("scale=out_range=tv,pad=ceil(iw/2)*2:ceil(ih/2)*2,"
                   f"setpts=PTS-STARTPTS,fps={self._fps},tpad=stop_mode=clone:stop=-1")
        return ["ffmpeg", "-hide_banner", "-nostdin", "-y", "-v", "error", "-xerror",
                "-use_wallclock_as_timestamps", "1", "-f", "mjpeg", "-probesize", "32",
                "-analyzeduration", "0", "-framerate", str(self._fps), "-i", "pipe:0",
                "-an", "-c:v", "libx264", "-preset", "ultrafast", "-threads", "2",
                "-vf", filters, "-frames:v", str(self._fps * duration),
                "-pix_fmt", "yuv420p", "-color_range", "tv", "-movflags", "+faststart", str(path)]

    def _feed_encoder(self, process, frames, frame, session, source):
        started = time.monotonic()
        deadline = started + session.duration_s
        max_gap = min(MAX_FRAME_AGE_S, max(0.5, 3 / (source.fps or self._fps)))
        last_written = frame
        self._write_frame(process, frame[2], session.cancel_event)
        count = 1
        next_write = started + 1 / self._fps
        # Monitor the input at the camera's rate, even for a low output fps.
        while time.monotonic() < deadline:
            next_frame = frames.next(frame[0], min(deadline, frame[1] + max_gap), max_gap)
            if next_frame is None:
                if time.monotonic() < deadline:
                    raise RuntimeError("RGB stream stalled before recording ended")
                break
            if next_frame[1] - frame[1] >= max_gap:
                raise RuntimeError("RGB stream stalled during recording")
            frame = next_frame
            now = time.monotonic()
            if next_write <= now < deadline:
                self._write_frame(process, frame[2], session.cancel_event)
                count += 1
                last_written = frame
                next_write = started + (int((now - started) * self._fps) + 1) / self._fps
        frames.check()
        if deadline - frame[1] >= max_gap:
            raise RuntimeError("RGB stream stalled before recording ended")
        if count < min(2, self._fps * session.duration_s):
            raise RuntimeError("Not enough fresh RGB frames to record video")
        # The MJPEG demuxer needs the next image boundary to flush its final packet.
        self._write_frame(process, last_written[2], session.cancel_event)
        return count

    @staticmethod
    def _write_frame(process, data, cancel):
        pending = memoryview(data)
        deadline = time.monotonic() + 3
        while pending:
            if cancel.is_set():
                raise RuntimeError("Video recording was cancelled")
            if process.poll() is not None or time.monotonic() >= deadline:
                raise RuntimeError("ffmpeg stopped accepting RGB frames")
            if select.select([], [process.stdin], [], 0.1)[1]:
                try:
                    pending = pending[os.write(process.stdin.fileno(), pending):]
                except BlockingIOError:
                    continue

    def _probe(self, file, requested):
        metadata = json.loads(subprocess.check_output(
            ["ffprobe", "-v", "error", "-show_entries",
             "format=duration:stream=codec_name,codec_type,width,height,duration,nb_frames",
             "-of", "json", str(file)], stderr=subprocess.PIPE, timeout=5))
        streams = metadata.get("streams", [])
        if len(streams) != 1 or streams[0].get("codec_type") != "video":
            raise RuntimeError("Expected a single video stream without audio")
        stream = streams[0]
        duration = float(metadata["format"]["duration"])
        stream_duration = float(stream["duration"])
        if (stream["codec_name"] != "h264" or min(stream["width"], stream["height"]) <= 0
                or not math.isfinite(duration) or not math.isfinite(stream_duration)
                or abs(duration - requested) > 0.001
                or abs(stream_duration - requested) > 0.001
                or int(stream["nb_frames"]) != self._fps * requested):
            raise RuntimeError("Encoded MP4 has invalid codec, dimensions, duration or frame count")
        return duration

    @staticmethod
    def _encoder_available():
        return all(shutil.which(name) for name in ("ffmpeg", "ffprobe"))

    @staticmethod
    def _notify_core(action_id, status, result):
        url = os.environ.get("AGENT_CORE_URL", "https://phanthy-motus:15678").rstrip("/")
        host = urlsplit(url)
        if host.scheme != "https":
            raise ValueError("FR3 ACP requires HTTPS")
        ca = os.environ.get("AGENT_CORE_CA_CERT")
        if not ca:
            raise RuntimeError("AGENT_CORE_CA_CERT is required for FR3 ACP")
        context = ssl.create_default_context(cafile=ca)
        if host.hostname in {"phanthy-motus", "localhost", "127.0.0.1", "::1"}:
            # Fleet-local self-signed certs may lack a SAN; verify the mounted CA.
            context.check_hostname = False
        payload = json.dumps({"action_id": action_id, "status": status, "result": result,
                              "tool": VisionCapturePlugin.PREFIX, "ts": time.time()}).encode()
        request = urllib.request.Request(url + "/api/acp/complete", data=payload,
                                         headers={"Content-Type": "application/json"}, method="POST")
        with urllib.request.urlopen(request, timeout=3, context=context) as response:
            reply = json.load(response)
        if not isinstance(reply, dict) or reply.get("ok") is not True or reply.get("action_id") != action_id:
            raise RuntimeError("Core did not acknowledge the recording action_id")

    def _deliver_terminal(self, action_id, status, result):
        try:
            self._notify_core(action_id, status, result)
        except Exception:
            LOG.exception("ACP terminal delivery failed for %s", action_id)

    def _interrupt(self, stop):
        with self._lock:
            if stop:
                self._enabled = False
                if self._photo is not None:
                    self._photo.set()
            session = self._recorder.active
            if session is None:
                state = "stopping" if stop and self._photo is not None else "idle"
                return {"ok": True, "state": state}
        result = self._recorder.stop(action_id=session.action_id)
        with self._lock:
            if stop and self._photo is not None:
                result["state"] = "stopping"
        return result

    def stop(self):
        return self._interrupt(stop=True)

    def _info(self):
        with self._lock:
            try:
                source = self._select({})
                camera_status = self._camera.rgb_sources().get(source.instance)
                problem = "" if camera_status else "Selected RGB route went stale"
            except ValueError as exc:
                source, camera_status, problem = None, None, str(exc)
            session = self._recorder.active
            active = ({"action_id": session.action_id, "state": session.state,
                       "source": self._recording_source.public(), "duration_s": session.duration_s,
                       "started_at": session.started_at} if session else None)
            state = "idle" if not self._enabled else ("ready" if camera_status else "waiting_for_camera")
            return {"ok": state == "ready", "state": state, "message": problem,
                    "camera": "external", "external_instance_id": self._instance,
                    "source": source.public() if source else None,
                    "latest_frame_age_s": camera_status.get("last_frame_age_s") if camera_status else None,
                    "output_dir": str(self._output), "photos_dir": str(self._output / "photos"),
                    "videos_dir": str(self._output / "videos"), "fps": self._fps,
                    "max_duration_s": self._max_duration, "encoder_available": self._encoder_available(),
                    "active_recording": active, "last_recording": self._recorder.last}

    def dispatch(self, action, args):
        if action == "start":
            return self.start()
        if action == "stop":
            return self.stop()
        if action == "cancel":
            return self._interrupt(stop=False)
        if action == "info":
            return self._info()
        if action == "list_cameras":
            return {"ok": True, "cameras": [self._source(key, route).public()
                    for key, route in self._camera.rgb_sources().items()]}
        if action == "capture_photo":
            return self._capture_photo(args)
        if action == "record_video":
            return self._admit(args)
        if action == "config":
            with self._lock:
                instance = args.get("external_instance_id", self._instance)
                if args.get("camera", "external") != "external" or not isinstance(instance, str):
                    return failure("INVALID_CAMERA", "Invalid camera configuration")
                if instance == AUTO_SOURCE:
                    instance = ""
                if self._recorder.active is not None and instance != self._instance:
                    return failure("RECORD_IN_PROGRESS", "Finish recording before changing the source")
                self._instance = instance
                return {"ok": True, "camera": "external", "external_instance_id": instance}
        return None
