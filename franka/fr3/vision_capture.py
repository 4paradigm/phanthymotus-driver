"""Archive JPEG and silent H.264 MP4 from an existing FR3 RGB route."""

from collections import Counter
from contextlib import ExitStack, contextmanager
from dataclasses import dataclass
from datetime import datetime
import logging
from pathlib import Path
import shutil
import threading
import time
from uuid import uuid4

from common.ffmpeg import ffmpeg_executable
from common.snapshot_archive import (
    Frame, FrameUnavailable, RecordingSlot, acp_notify, build_channel_path, error,
    publish_file, save_photo,
)
from common.vendor_runtime import action_schema, tool
from franka.fr3.capture_encoder import encode_mjpeg_h264

LOG = logging.getLogger(__name__)
ARCHIVE_ROOT = Path("/opt/phanthy-motus/data/vision_capture")
DEFAULT_OUTPUT = ARCHIVE_ROOT / "franka/fr3"
FIRST_FRAME_S = 5.0
MAX_FRAME_AGE_S = 3.0
# Three frame periods at the slowest supported RGB rate (6 Hz), independent of output fps.
STALL_TIMEOUT_S = 0.5


def _frame_timestamp(stamp_ns):
    # The FR3 RGB header carries the ROS publication time, not a hardware clock.
    seconds, nanos = divmod(stamp_ns, 1_000_000_000)
    captured = datetime.fromtimestamp(seconds).replace(microsecond=nanos // 1000)
    return captured.astimezone().isoformat(timespec="milliseconds")


@dataclass(frozen=True)
class Source:
    instance: str
    name: str
    topic: str
    frame_id: str
    binding: object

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
class Recording:
    """Keep cancellation bound to the slot that admitted this take."""

    slot: RecordingSlot
    source: Source
    action_id: str
    duration_s: int
    started_at: str
    stopping: bool = False

    def info(self):
        # The result can be final while the admission gate or ACP still owns the slot.
        state = "stopping" if self.stopping or self.slot.last is not None else "recording"
        return {"action_id": self.action_id, "state": state, "source": self.source.public(),
                "duration_s": self.duration_s, "started_at": self.started_at}


class _PhotoFrames:
    """FrameSource over JpegFrames for the shared snapshot archive."""

    def __init__(self, frames):
        self._frames = frames
        self.captured_at = None

    def take_frame(self):
        import cv2
        import numpy as np

        frame = self._frames.next(0, time.monotonic() + FIRST_FRAME_S)
        if frame is None:
            raise FrameUnavailable("No fresh RGB JPEG received after the request")
        stamp_ns, received, data = frame
        if cv2.imdecode(np.frombuffer(data, dtype=np.uint8), cv2.IMREAD_COLOR) is None:
            raise RuntimeError("Invalid JPEG from selected RGB camera")
        self.captured_at = _frame_timestamp(stamp_ns)
        return Frame(data, max(0.0, time.monotonic() - received))

    def frame_info(self):
        return {}


class VisionCapturePlugin:
    PREFIX = "vision_capture"

    def __init__(self, config, executor, camera):
        self._executor = executor
        self._camera = camera
        labels = config.get("camera_labels") or {}
        self._camera_labels = {}
        for serial, title in labels.items():
            if isinstance(title, str) and title.strip():
                self._camera_labels[str(serial)] = (len(self._camera_labels), title.strip())
        self._output = Path(config.get("output_dir", DEFAULT_OUTPUT))
        self._fps = max(1, min(15, int(config.get("fps", 15))))
        self._max_duration = max(1, min(30, int(config.get("max_duration_s", 30))))
        self._default_duration = min(5, self._max_duration)
        self._lock = threading.RLock()
        self._recording = None
        self._last_recording = None
        self._enabled = False
        self._photo = None

    def _camera_choices(self):
        """Label fresh RGB routes by physical camera, keeping their instance IDs."""
        routes = []
        for key, route in self._camera.rgb_sources().items():
            rank, title = self._camera_labels.get(route.get("serial"), (len(self._camera_labels), key))
            routes.append((rank, key, title))
        counts = Counter(title for _, _, title in routes)
        choices = []
        for _, key, title in sorted(routes):
            if counts[title] > 1:
                title = f"{title} ({key})"
            choices.append({"const": key, "title": title})
        return choices

    def get_tools(self):
        choices = self._camera_choices()
        camera_params = ["external_instance_id"] if choices else []
        actions = {
            "start": ([], "启用拍照和录像卡"),
            "capture_photo": (camera_params, "把所选相机的新鲜 RGB 帧保存为 JPG，无新帧时最多等待 5 秒"),
            "record_video": (["duration_s", *camera_params], "录制无声 H.264 MP4，受理后等待完成"),
            "list_cameras": ([], "列出已运行且有新帧的 RGB 相机实例"),
            "info": ([], "查看当前选源、文件目录及录像状态"),
            "cancel": ([], "取消当前录像并清理该次未完成文件"),
            "stop": ([], "停止本卡并取消未完成的拍摄，保留原相机流"),
        }
        instance = {"type": "string", "title": "RGB 相机",
                    "description": "请选择拍摄机位。只有一路 RGB 可用时可省略。"}
        if choices:
            instance.update(enum=[choice["const"] for choice in choices], oneOf=choices)
        schema = action_schema(actions, {
            "external_instance_id": instance,
            "duration_s": {"type": "integer", "minimum": 1, "maximum": self._max_duration,
                           "default": self._default_duration},
        })
        schema["additionalProperties"] = False
        # Allow for admission, first frame, encoder shutdown, probing and ACP retries.
        schema["x-completion"] = {"actions": ["record_video"], "timeout": self._max_duration + 60}
        return [tool(self.PREFIX, "actuator",
                     "Save a fresh FR3 RGB JPEG or a silent H.264 MP4 from an active ext_camera.",
                     schema)]

    def start(self):
        with self._lock:
            if not self._enabled and (self._photo is not None or self._recording is not None):
                return error("CAPTURE_STOPPING", "Wait for the previous capture to finish stopping")
            self._enabled = True
        return {"ok": True, "state": "ready"}

    @staticmethod
    def _select_instance(sources, instance):
        if not isinstance(instance, str):
            raise ValueError("external_instance_id must be a string")
        if not instance and len(sources) > 1:
            raise ValueError("Multiple RGB cameras are running; specify external_instance_id")
        if not instance:
            instance = next(iter(sources), "")
        if instance not in sources:
            raise ValueError("No fresh RGB stream for this selection. Check list_cameras and refresh the camera menu.")
        return instance

    def _select(self, args):
        sources = self._camera.rgb_sources()
        instance = self._select_instance(sources, args.get("external_instance_id", ""))
        return self._source(instance, sources[instance])

    @staticmethod
    def _source(instance, route):
        return Source(instance, route["name"], route["topic"], route["frame_id"],
                      route["binding"])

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
        if path.is_relative_to(ARCHIVE_ROOT) and ".." not in path.parts:
            reply_path = build_channel_path(path, ARCHIVE_ROOT)
            if Path(reply_path).is_absolute():
                result["channel_reply_path"] = reply_path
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
            if self._recording is not None and source.binding is not self._recording.source.binding:
                return error("RECORD_IN_PROGRESS", "Select the active recording's RGB source")
            cancel = self._photo = threading.Event()

        try:
            with self._subscribe(source, cancel) as frames:
                return self._save_photo(frames, source)
        except Exception as exc:
            return error("CAPTURE_FAILED", str(exc))
        finally:
            with self._lock:
                self._photo = None

    def _save_photo(self, frames, source):
        photo = _PhotoFrames(frames)

        # Acquire only after fsync so stop can still interrupt a slow write.
        # Keep both locks through the archive's link, including on error paths.
        with ExitStack() as publication:
            def check_before_publish():
                publication.enter_context(self._lock)
                publication.enter_context(self._camera.hold_rgb_routes())
                frames.check()

            result = save_photo(photo, self._output, before_publish=check_before_publish)
        if not result.get("ok"):
            return result
        # The shared helper maps channel paths relative to output_dir; FR3
        # archives under <archive root>/franka/fr3 and maps from the root.
        result.pop("channel_reply_path", None)
        result.update(self._media(Path(result["file_path"]), source, "photo", photo.captured_at))
        return result

    def _admit(self, args):
        duration = args.get("duration_s", self._default_duration)
        if type(duration) is not int or not 1 <= duration <= self._max_duration:
            return error("INVALID_DURATION", f"duration_s must be an integer in [1, {self._max_duration}]")
        if not self._encoder_available():
            return error("RECORD_FAILED", "ffmpeg and ffprobe are required")
        with self._lock:
            if not self._enabled:
                return error("RECORD_FAILED", "vision_capture is stopped")
            if self._recording is not None:
                return error("RECORD_IN_PROGRESS", "A video recording is already in progress")
            try:
                source = self._select(args)
            except ValueError as exc:
                return error("RECORD_FAILED", str(exc))
            if self._photo is not None:
                return error("RECORD_FAILED", "Wait for the current photo request to complete")
            destination = self._destination("videos", "video", ".mp4")
            # RecordingSlot.stop() targets its current action. A fresh slot per
            # take lets a delayed cancel finish without stopping a later take.
            slot = RecordingSlot(self.PREFIX, lock=self._lock, notify=self._deliver_terminal,
                                 join_timeout_s=5)
            admitted = slot.start(
                lambda session: self._record(session, source, destination), duration_s=duration)
            if not admitted["ok"]:
                return admitted
            queued_at = datetime.now().astimezone().isoformat(timespec="milliseconds")
            self._recording = Recording(slot, source, str(admitted["action_id"]), duration, queued_at)
        return {**admitted, "state": "recording", "media_type": "video",
                "requested_duration_s": duration, "source": source.public(),
                "queued_at": queued_at, "file_path": str(destination),
                "message": "Recording accepted. Use file_path only after this action_id reports completed."}

    def response_sent(self, action_id):
        with self._lock:
            # RecordingSlot checks both the admission marker and the action ID.
            if self._recording is not None:
                self._recording.slot.response_sent(action_id)

    def _record(self, session, source, destination):
        temporary = self._temporary(destination)
        session.set_temp_output(temporary)
        try:
            result = self._encode(session, source, temporary)
            with self._lock, self._camera.hold_rgb_routes():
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
        with self._subscribe(source, session.cancel_event) as frames:
            frame = frames.next(0, time.monotonic() + FIRST_FRAME_S)
            if frame is None:
                raise RuntimeError("No fresh RGB JPEG available for recording")
            captured_at = _frame_timestamp(frame[0])
            images = self._recording_frames(frames, frame, session)
            duration, written = encode_mjpeg_h264(session, temporary, self._fps, images)
        return {"captured_at": captured_at, "duration_s": duration, "frames": written}

    def _recording_frames(self, frames, frame, session):
        started = time.monotonic()
        deadline = started + session.duration_s
        yield frame[2]
        next_write = started + 1 / self._fps
        # Monitor the input at the camera's rate, even for a low output fps.
        while time.monotonic() < deadline:
            frame_deadline = min(deadline, frame[1] + STALL_TIMEOUT_S)
            next_frame = frames.next(frame[0], frame_deadline, STALL_TIMEOUT_S)
            if next_frame is None:
                if time.monotonic() < deadline:
                    raise RuntimeError("RGB stream stalled before recording ended")
                break
            if next_frame[1] - frame[1] >= STALL_TIMEOUT_S:
                raise RuntimeError("RGB stream stalled during recording")
            frame = next_frame
            now = time.monotonic()
            if next_write <= now < deadline:
                yield frame[2]
                next_write = started + (int((now - started) * self._fps) + 1) / self._fps
        frames.check()
        if deadline - frame[1] >= STALL_TIMEOUT_S:
            raise RuntimeError("RGB stream stalled before recording ended")

    @staticmethod
    def _encoder_available():
        return ffmpeg_executable() is not None and shutil.which("ffprobe") is not None

    @staticmethod
    def _notify_core(action_id, status, result):
        return acp_notify(action_id, status, result, VisionCapturePlugin.PREFIX, retries=2,
                          verify_ack=True, allow_nan=False, verify_hostname=True)

    def _deliver_terminal(self, action_id, status, result):
        try:
            self._notify_core(action_id, status, result)
        except Exception:
            LOG.exception("ACP terminal delivery failed for %s", action_id)
        finally:
            with self._lock:
                self._last_recording = self._recording.slot.last
                self._recording = None

    def _interrupt(self, stop):
        with self._lock:
            photo = self._photo if stop else None
            if stop:
                self._enabled = False
                if photo is not None:
                    photo.set()
            session = self._recording
            if session is None:
                return {"ok": True, "state": "stopping" if photo is not None else "idle"}
            session.stopping = True
        result = session.slot.stop()
        # Joining the video worker does not wait for a concurrent photo write.
        if photo is not None:
            with self._lock:
                if self._photo is photo:
                    result["state"] = "stopping"
        return result

    def stop(self):
        return self._interrupt(stop=True)

    def _info(self):
        with self._lock:
            sources = self._camera.rgb_sources()
            try:
                instance = self._select_instance(sources, "")
                camera_status = sources[instance]
                source = self._source(instance, camera_status)
                problem = ""
            except ValueError as exc:
                source, camera_status, problem = None, None, str(exc)
            session = self._recording
            active = session.info() if session else None
            last = session.slot.last if session and session.slot.last else self._last_recording
            if not self._enabled:
                state = "stopping" if session or self._photo is not None else "idle"
            else:
                state = "ready" if sources else "waiting_for_camera"
            return {"ok": True, "state": state, "message": problem,
                    "camera": "external", "external_instance_id": source.instance if source else "",
                    "source": source.public() if source else None,
                    "latest_frame_age_s": camera_status.get("last_frame_age_s") if camera_status else None,
                    "output_dir": str(self._output), "photos_dir": str(self._output / "photos"),
                    "videos_dir": str(self._output / "videos"), "fps": self._fps,
                    "max_duration_s": self._max_duration, "encoder_available": self._encoder_available(),
                    "active_recording": active, "last_recording": last}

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
            return {"ok": True, "state": "listed", "cameras": [self._source(key, route).public()
                    for key, route in self._camera.rgb_sources().items()]}
        if action == "capture_photo":
            return self._capture_photo(args)
        if action == "record_video":
            return self._admit(args)
        return None
