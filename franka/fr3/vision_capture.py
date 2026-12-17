"""Archive JPEG and silent H.264 MP4 from an existing FR3 RGB route."""

from contextlib import contextmanager
from ipaddress import ip_address
from dataclasses import dataclass
from datetime import datetime
import logging
import os
from pathlib import Path
import shutil
import ssl
import subprocess
import tempfile
import threading
import time
from urllib.parse import urlsplit
from uuid import uuid4

from common.snapshot_archive import (
    Frame, RecordingSlot, acp_notify, build_channel_path, error, finish_encoder,
    mjpeg_h264_command, probe_silent_h264, publish_file, save_photo, terminate_process,
    write_encoder_frame,
)

LOG = logging.getLogger(__name__)
DATA_ROOT = Path("/opt/phanthy-motus/data")
DEFAULT_OUTPUT = DATA_ROOT / "vision_capture/franka/fr3"
FIRST_FRAME_S = 5.0
MAX_FRAME_AGE_S = 3.0
AUTO_SOURCE = "@auto"


def timestamp():
    return datetime.now().astimezone().isoformat(timespec="milliseconds")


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


@dataclass
class FreshPhoto:
    """Adapt the FR3 request's fresh-frame stream to the archive interface."""

    frames: JpegFrames
    captured_at: str = ""

    def take_frame(self):
        import cv2
        import numpy as np

        frame = self.frames.next(0, time.monotonic() + FIRST_FRAME_S)
        if frame is None:
            raise RuntimeError("No fresh RGB JPEG received after the request")
        _, received, data = frame
        self.captured_at = timestamp()
        if cv2.imdecode(np.frombuffer(data, dtype=np.uint8), cv2.IMREAD_COLOR) is None:
            raise RuntimeError("Invalid JPEG from selected RGB camera")
        return Frame(data, time.monotonic() - received)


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
            "capture_photo": (["external_instance_id"], "把所选相机的新鲜 RGB 帧保存为 JPG，无新帧时最多等待 5 秒"),
            "record_video": (["duration_s", "external_instance_id"], "录制无声 H.264 MP4，受理后等待完成"),
            "list_cameras": ([], "列出已运行且有新帧的 RGB 相机实例"),
            "info": ([], "查看当前选源、文件目录及录像状态"),
            "cancel": ([], "取消当前录像并清理该次未完成文件"),
            "stop": ([], "停止本卡并取消未完成的拍摄，保留原相机流"),
        }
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
                return error("CAPTURE_FAILED", "vision_capture is stopped")
            if self._photo is not None:
                return error("CAPTURE_FAILED", "A photo request is already in progress")
            try:
                source = self._select(args)
            except ValueError as exc:
                return error("CAPTURE_FAILED", str(exc))
            if self._recorder.active is not None and source.binding is not self._recording_source.binding:
                return error("RECORD_IN_PROGRESS", "Select the active recording's RGB source")
            cancel = self._photo = threading.Event()

        try:
            with self._subscribe(source, cancel) as frames:
                @contextmanager
                def publish_guard():
                    with self._lock:
                        frames.check()
                        yield

                photo = FreshPhoto(frames)
                result = save_photo(photo, self._output, publish_guard=publish_guard)

            if result["ok"]:
                result.update(source=source.public(), captured_at=photo.captured_at)
                path = Path(result["file_path"])
                if path.is_relative_to(DATA_ROOT):
                    result["channel_reply_path"] = build_channel_path(path, DATA_ROOT, channel_root="/work/resource")
                else:
                    result.pop("channel_reply_path")
            return result
        except Exception as exc:
            return error("CAPTURE_FAILED", str(exc))
        finally:
            with self._lock:
                self._photo = None

    def _admit(self, args):
        duration = args.get("duration_s", self._default_duration)
        if type(duration) is not int or not 1 <= duration <= self._max_duration:
            return error("INVALID_DURATION", f"duration_s must be an integer in [1, {self._max_duration}]")
        if not self._encoder_available():
            return error("RECORD_FAILED", "ffmpeg and ffprobe are required")
        with self._lock:
            if not self._enabled:
                return error("RECORD_FAILED", "vision_capture is stopped")
            if self._recorder.active is not None:
                return error("RECORD_IN_PROGRESS", "A video recording is already in progress")
            try:
                source = self._select(args)
            except ValueError as exc:
                return error("RECORD_FAILED", str(exc))
            if self._photo is not None:
                return error("RECORD_FAILED", "Wait for the current photo request to complete")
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
            temporary.unlink(missing_ok=True)
            return {**self._media(destination, source, "video", result["captured_at"]),
                    "recorded_duration_s": result["duration_s"], "frames": result["frames"]}
        except Exception as exc:
            result = error("RECORD_FAILED", str(exc))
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
            process = subprocess.Popen(mjpeg_h264_command(temporary, session.duration_s, self._fps),
                                       stdin=subprocess.PIPE, stdout=subprocess.DEVNULL,
                                       stderr=errors, bufsize=0)
            session.set_process(process)
            try:
                os.set_blocking(process.stdin.fileno(), False)
                written = self._feed_encoder(process, frames, frame, session, source)
                finish_encoder(process, errors, session.cancel_event)
            finally:
                terminate_process(process)
                session.set_process(None)
        duration = probe_silent_h264(temporary, session.duration_s, self._fps)
        with temporary.open("rb+") as stream:
            os.fsync(stream.fileno())
        return {"captured_at": captured_at, "duration_s": duration, "frames": written}

    def _feed_encoder(self, process, frames, frame, session, source):
        started = time.monotonic()
        deadline = started + session.duration_s
        max_gap = min(MAX_FRAME_AGE_S, max(0.5, 3 / (source.fps or self._fps)))
        last_written = frame
        write_encoder_frame(process, frame[2], session.cancel_event)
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
                write_encoder_frame(process, frame[2], session.cancel_event)
                count += 1
                last_written = frame
                next_write = started + (int((now - started) * self._fps) + 1) / self._fps
        frames.check()
        if deadline - frame[1] >= max_gap:
            raise RuntimeError("RGB stream stalled before recording ended")
        if count < min(2, self._fps * session.duration_s):
            raise RuntimeError("Not enough fresh RGB frames to record video")
        # The MJPEG demuxer needs the next image boundary to flush its final packet.
        write_encoder_frame(process, last_written[2], session.cancel_event)
        return count

    @staticmethod
    def _encoder_available():
        return all(shutil.which(name) for name in ("ffmpeg", "ffprobe"))

    @staticmethod
    def _notify_core(action_id, status, result):
        url = os.environ.get("AGENT_CORE_URL") or "https://localhost:15678"
        host = urlsplit(url)
        loopback = host.hostname == "localhost"
        if host.hostname and not loopback:
            try:
                loopback = ip_address(host.hostname).is_loopback
            except ValueError:
                pass
        if host.scheme != "https" and not (host.scheme == "http" and loopback):
            raise ValueError("FR3 ACP requires HTTPS except on loopback")

        ca = os.environ.get("AGENT_CORE_CA_CERT")
        context = None
        if host.scheme == "https" and ca:
            context = ssl.create_default_context(cafile=ca)
            if loopback or host.hostname == "phanthy-motus":
                # Fleet-local self-signed certs may lack a SAN; verify the mounted CA.
                context.check_hostname = False
        return acp_notify(action_id, status, result, VisionCapturePlugin.PREFIX,
                          retries=2, verify_ack=True, url=url, context=context,
                          hostname_whitelist=(host.hostname,) if loopback else ())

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
                return {"ok": True, "state": "idle"}
        return self._recorder.stop(action_id=session.action_id)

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
                if not isinstance(instance, str):
                    return error("INVALID_CAMERA", "Invalid camera configuration")
                if instance == AUTO_SOURCE:
                    instance = ""
                if self._recorder.active is not None and instance != self._instance:
                    return error("RECORD_IN_PROGRESS", "Finish recording before changing the source")
                self._instance = instance
                return {"ok": True, "camera": "external", "external_instance_id": instance}
        return None
