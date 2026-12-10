"""Save JPEG photos and MP4 video from the Helios native colour cameras."""
import json
import os
from contextlib import suppress
from pathlib import Path, PurePosixPath
import re
import ssl
import subprocess
import sys
from threading import Event, RLock, Thread, Timer
import time
from urllib.request import Request, urlopen
from uuid import uuid4

from common.vendor_runtime import action_schema, tool
from .camera import camera_instance_id, selected_camera
from .camera_capture import SOURCES, jpeg_dimensions


DATA_DIR = Path("/opt/phanthy-motus/data")
CORE_RESOURCE_DIR = PurePosixPath("/work/resource")
FRAME_STALE_S = 2.0
DEFAULT_DURATION_S = 5
MAX_DURATION_S = 60
RESPONSE_WAIT_S = 5.0
LIFECYCLE_ACTIONS = ("start", "stop")
CAMERA_ACTIONS = ("capture_image", "record_video", "start_recording", "stop_recording")


class _CaptureActionId(str):
    """Carry an MCP response gate through serialization as a plain string."""

    __slots__ = ("response_written",)
    response_mark = "vision_capture_action"

    def __new__(cls, action_id):
        value = super().__new__(cls, action_id)
        value.response_written = Event()
        return value


class _MediaSession:
    def __init__(self, cameras, folder, notify):
        self.cameras = cameras
        self.folder = Path(folder)
        self.channel_dir = self.channel_output_dir()
        self.control = RLock()
        self.operation = RLock()
        self.notify = notify
        self.recording = None
        self.last_recording = None

    def channel_output_dir(self):
        override = os.environ.get("PHANTHY_CHANNEL_OUTPUT_DIR", "").strip()
        if override:
            path = PurePosixPath(override)
            if not path.is_absolute() or ".." in path.parts:
                raise ValueError("PHANTHY_CHANNEL_OUTPUT_DIR must be an absolute Core path without '..'")
            return path
        try:
            relative = self.folder.relative_to(DATA_DIR)
        except ValueError as exc:
            raise ValueError("Set PHANTHY_CHANNEL_OUTPUT_DIR for a media folder outside the persistent data mount") from exc
        return CORE_RESOURCE_DIR / relative.as_posix()

    def stop(self):
        with self.control:
            job = self.recording
            if job:
                job["cancel"].set()
                # Wake a sleeping worker and interrupt any blocking encoder write.
                job["finish"].set()
                process = job.get("process")
                if process is not None and process.poll() is None:
                    process.kill()
        if job:
            job["thread"].join(timeout=5)
            if job["thread"].is_alive():
                return {"state": "error", "error": "Recording is still stopping"}
        return {"state": "idle"}

    def path(self, stem, ext):
        if stem is None or stem == "":
            stem = ("IMG_" if ext == ".jpg" else "VID_") + uuid4().hex
        if not isinstance(stem, str) or not re.fullmatch(r"[A-Za-z0-9][A-Za-z0-9_-]{0,99}", stem):
            raise ValueError("Use letters, digits, underscores or hyphens, without an extension")
        return self.folder / (stem + ext)

    def result(self, path, state):
        return {"state": state, "filename": path.name, "path": str(path),
                "channel_reply_path": str(self.channel_dir / path.name),
                "mime": "image/jpeg" if path.suffix == ".jpg" else "video/mp4"}

    @staticmethod
    def publish_file(temporary, path):
        try:
            os.link(temporary, path)
        except FileExistsError as exc:
            raise ValueError(f"File already exists: {path.name}") from exc

    def record(self, job):
        path = job["path"]
        temp = path.with_name("." + job["id"] + ".mp4")
        process = None
        watchdog = None
        job["result"] = {"state": "error", "error": "Recording aborted"}
        try:
            fps = self.cameras.fps
            width, height = jpeg_dimensions(job["first_frame"])
            process = subprocess.Popen(
                ["gst-launch-1.0", "-q",
                 "fdsrc", "fd=0", "!", f"image/jpeg,width={width},height={height},framerate={fps}/1", "!",
                 "jpegdec", "!", "videoconvert", "!", "video/x-raw,format=I420", "!",
                 "x264enc", "speed-preset=ultrafast", "tune=zerolatency", "threads=2", "!",
                 "mp4mux", "!", "filesink", f"location={temp}"],
                stdin=subprocess.PIPE)
            with self.control:
                job["process"] = process
                if job["cancel"].is_set():
                    raise ValueError("Recording was cancelled")
            watchdog = Timer(MAX_DURATION_S + 12, process.kill)
            watchdog.daemon = True
            watchdog.start()
            base = time.monotonic()
            limit = round(job["duration"] * fps) if job["duration"] else MAX_DURATION_S * fps
            for i in range(limit):
                if job["cancel"].is_set() or (i and job["finish"].is_set()):
                    break
                frame = job["first_frame"] if i == 0 else job["capture"].frame_since(
                    time.monotonic() - FRAME_STALE_S, timeout=0)
                process.stdin.write(frame)
                job["finish"].wait(max(0, base + (i + 1) / fps - time.monotonic()))
            process.stdin.close()
            if process.wait(timeout=8):
                raise ValueError("Video encoding failed")
            with self.control:
                if job["cancel"].is_set():
                    job["result"] = {"state": "cancelled"}
                else:
                    # Publish only a completed file and never overwrite an existing recording.
                    self.publish_file(temp, path)
                    job["result"] = {**self.result(path, "recorded"), "camera": job["camera"]}
        except (OSError, ValueError, subprocess.TimeoutExpired) as exc:
            job["result"] = {"state": "cancelled"} if job["cancel"].is_set() else {"state": "error", "error": str(exc)}
        except Exception as exc:
            job["result"] = {"state": "cancelled"} if job["cancel"].is_set() else {
                "state": "error", "error": str(exc) or type(exc).__name__}
        finally:
            if watchdog is not None:
                watchdog.cancel()
            if process is not None and process.poll() is None:
                process.kill()
                process.wait()
            if process is not None and process.stdin is not None:
                with suppress(BrokenPipeError):
                    process.stdin.close()
            temp.unlink(missing_ok=True)
            with self.control:
                self.cameras.release(job["camera"])
                self.last_recording = job["result"]
                self.recording = None
            if job["duration"]:
                if isinstance(job["id"], _CaptureActionId):
                    job["id"].response_written.wait(RESPONSE_WAIT_S)
                self.notify(job, job["result"])

    def media(self, action, args, camera):
        self.folder.mkdir(parents=True, exist_ok=True)
        if action == "capture_image":
            path = self.path(args.get("image_name"), ".jpg")
            if path.exists():
                raise ValueError(f"File already exists: {path.name}")
            requested = time.monotonic()
            capture = self.cameras.acquire(camera)
            try:
                frame = capture.frame_since(requested)
                temp = self.folder / ("." + uuid4().hex + ".jpg")
                try:
                    temp.write_bytes(frame)
                    self.publish_file(temp, path)
                finally:
                    temp.unlink(missing_ok=True)
            finally:
                self.cameras.release(camera)
            return {**self.result(path, "captured"), "camera": camera}
        if action == "list":
            return {"state": "listed", "files": [self.result(p, "saved") for p in sorted(self.folder.iterdir())
                    if not p.name.startswith(".") and not p.is_symlink() and p.is_file() and p.suffix in (".jpg", ".mp4")]}
        if action == "delete":
            name = args.get("name", "")
            if not re.fullmatch(r"[A-Za-z0-9][A-Za-z0-9_-]{0,99}\.(jpg|mp4)", name):
                raise ValueError("Enter the complete file name, including .jpg or .mp4")
            (self.folder / name).unlink()
            return {"state": "deleted", "filename": name}
        if action == "stop_recording":
            with self.control:
                job = self.recording
                if job:
                    job["finish"].set()
            if not job:
                return {"state": "idle"}
            job["thread"].join(timeout=12)
            return job.get("result", {"state": "recording", "action_id": job["id"]})
        if action in ("start_recording", "record_video"):
            duration = float(args.get("duration", DEFAULT_DURATION_S)) if action == "record_video" else None
            if duration is not None and not 1 <= duration <= MAX_DURATION_S:
                raise ValueError(f"Recording duration must be between 1 and {MAX_DURATION_S} seconds")
            path = self.path(args.get("video_name"), ".mp4")
            with self.control:
                if self.recording:
                    raise ValueError("A recording is already in progress")
            if path.exists():
                raise ValueError(f"File already exists: {path.name}")
            requested = time.monotonic()
            capture = self.cameras.acquire(camera)
            started = False
            try:
                first_frame = capture.frame_since(requested)
                action_id = _CaptureActionId(uuid4().hex) if duration is not None else uuid4().hex
                job = {"id": action_id, "camera": camera, "capture": capture,
                       "instance_id": args.get("instance_id", ""),
                       "first_frame": first_frame, "path": path, "duration": duration,
                       "cancel": Event(), "finish": Event(),
                       "result": {"state": "error", "error": "Recording aborted"}}
                job["thread"] = Thread(target=self.record, args=(job,), daemon=True)
                with self.control:
                    if self.recording:
                        raise ValueError("A recording is already in progress")
                    self.recording = job
                    job["thread"].start()
                    started = True
            except Exception:
                if not started:
                    with self.control:
                        if self.recording and self.recording is locals().get("job"):
                            self.recording = None
                    self.cameras.release(camera)
                raise
            return {"state": "recording", "action_id": job["id"], "camera": camera}
        raise ValueError("Unsupported vision_capture action")


class VisionCapture:
    TOOL_NAME = "vision_capture"

    def __init__(self, cameras, *, folder=DATA_DIR / "images"):
        self.cameras = cameras
        self.folder = Path(folder)
        self._lock = RLock()
        self._instances = set()
        self._sessions = {camera: _MediaSession(cameras, self.folder, self.notify) for camera in SOURCES}
        self._catalog = _MediaSession(cameras, self.folder, self.notify)

    def get_tools(self):
        schema = action_schema(
            {
                "capture_image": (["camera", "image_name"], "Save a new JPEG snapshot"),
                "record_video": (["camera", "video_name", "duration"], "Record an MP4 for the specified duration"),
                "start_recording": (["camera", "video_name"], "Start an MP4 recording"),
                "stop_recording": (["camera"], "Finish and save the selected camera's recording"),
                "list": ([], "List saved media"),
                "delete": (["name"], "Delete the specified media file"),
                "info": (["camera"], "Discover media directories or inspect the selected camera"),
                "start": ([], "Prepare the card without opening a camera"),
                "stop": ([], "Cancel recordings associated with this card"),
            },
            {
                "instance_id": {"type": "string", "maxLength": 128, "description": "Canvas card instance ID for lifecycle calls"},
                "camera": {"type": "string", "enum": ["", *SOURCES], "default": "",
                           "oneOf": [{"const": "", "title": "Select Camera"}] + [
                               {"const": name, "title": source["label"]} for name, source in SOURCES.items()],
                           "description": "Physical camera to capture or record"},
                "image_name": {"type": "string", "description": "Optional file name without .jpg"},
                "video_name": {"type": "string", "description": "Optional file name without .mp4"},
                "name": {"type": "string", "description": "Complete file name, including .jpg or .mp4"},
                "duration": {"type": "number", "minimum": 1, "maximum": MAX_DURATION_S, "default": DEFAULT_DURATION_S,
                             "description": "Recording duration in seconds"},
            },
        )
        schema["allOf"] = [
            {"if": {"properties": {"action": {"enum": list(LIFECYCLE_ACTIONS)}}},
             "then": {"required": ["instance_id"]}},
            {"if": {"properties": {"action": {"enum": list(CAMERA_ACTIONS)}}},
             "then": {"required": ["camera"], "properties": {"camera": {"enum": list(SOURCES)}}}},
        ]
        schema["x-completion"] = {"actions": ["record_video"], "timeout": 80}
        definition = tool(self.TOOL_NAME, "actuator",
                          "Choose one of five Helios upper-body colour cameras in the Camera action field. "
                          "Save JPG photos or MP4 recordings from the selected camera. Completed files "
                          "return path, channel_reply_path and mime.", schema)
        definition["multiInstance"] = True
        return [definition]

    def notify(self, job, result):
        action_id = str(job["id"])
        url = os.environ.get("AGENT_CORE_URL", "").rstrip("/")
        if not url:
            print(f"[vision_capture] ACP delivery skipped for action_id={action_id}: AGENT_CORE_URL is unset",
                  file=sys.stderr, flush=True)
            return
        payload = {"action_id": action_id, "tool": self.TOOL_NAME, "ts": time.time(), "result": result,
                   "status": {"recorded": "completed", "cancelled": "cancelled"}.get(result["state"], "error")}
        try:
            # Core uses a self-signed certificate, including when its address is
            # overridden in deployment. Match the driver registration TLS policy.
            context = ssl.create_default_context()
            context.check_hostname = False
            context.verify_mode = ssl.CERT_NONE
            with urlopen(Request(url + "/api/acp/complete", json.dumps(payload).encode(),
                                 {"Content-Type": "application/json"}), timeout=3, context=context):
                pass
        except (OSError, ValueError) as exc:
            print(f"[vision_capture] ACP delivery failed for action_id={action_id}: {exc}",
                  file=sys.stderr, flush=True)

    def response_sent(self, action_id):
        if isinstance(action_id, _CaptureActionId):
            action_id.response_written.set()

    def start(self):
        pass  # The driver can start before any camera is needed.

    def stop(self):
        with self._lock:
            self._instances.clear()
            for session in self._sessions.values():
                with session.operation:
                    session.stop()

    def _stop_instance(self, instance):
        with self._lock:
            was_started = instance in self._instances
            self._instances.discard(instance)
            # Existing Core omits the ID on manual action calls. Release those
            # camera-scoped recordings when the last started card stops.
            last_card = was_started and not self._instances
            for session in self._sessions.values():
                with session.operation:
                    with session.control:
                        job = session.recording
                        matches = job and (job["instance_id"] == instance or
                                           (last_card and not job["instance_id"]))
                    if matches:
                        result = session.stop()
                        if result["state"] == "error":
                            if was_started:
                                self._instances.add(instance)
                            return result
        return {"state": "idle"}

    def dispatch(self, action, args):
        if args.get("_tool_name", self.TOOL_NAME) != self.TOOL_NAME:
            return None
        try:
            instance = camera_instance_id(args, required=action in LIFECYCLE_ACTIONS)
            if action in ("list", "delete"):
                return self._catalog.media(action, args, None)
            if action == "start":
                with self._lock:
                    self._instances.add(instance)
                return {"state": "ready"}
            if action == "stop":
                return self._stop_instance(instance)
            if action == "info":
                with self._lock:
                    ready = instance in self._instances if instance else bool(self._instances)
                result = {"state": "ready" if ready else "idle", "topic_out": [],
                          "output_dir": str(self.folder), "channel_output_dir": str(self._catalog.channel_dir)}
                if args.get("camera") not in (None, ""):
                    camera = selected_camera(args, None)
                    session = self._sessions[camera]
                    with session.control:
                        result.update(camera=camera, recording=bool(session.recording),
                                      last_recording=session.last_recording)
                        if session.recording:
                            result["state"] = "recording"
                return result
            if action not in CAMERA_ACTIONS:
                raise ValueError("Unsupported vision_capture action")
            camera = selected_camera(args, None)
            session = self._sessions[camera]
            with session.operation:
                return session.media(action, args, camera)
        except (OSError, ValueError, TypeError, RuntimeError) as exc:
            return {"state": "error", "error": str(exc)}
