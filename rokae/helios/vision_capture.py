"""Save JPEG photos and MP4 video from the Helios native colour cameras."""
import json
import os
from contextlib import suppress
from pathlib import Path, PurePosixPath
import re
import shutil
import ssl
import subprocess
from threading import Event, RLock, Thread, Timer
import time
from urllib.request import Request, urlopen
from uuid import uuid4

from common.vendor_runtime import action_schema, tool
from .camera import DEFAULT_CAMERA, camera_instance_id, camera_instance_tool, selected_camera


DATA_DIR = Path("/opt/phanthy-motus/data")
CORE_RESOURCE_DIR = PurePosixPath("/work/resource")
FRAME_STALE_S = 2.0
DEFAULT_DURATION_S = 5
MAX_DURATION_S = 60
INSTANCE_ACTIONS = ("start", "stop", "config", "capture_image", "record_video", "start_recording", "stop_recording")


class _MediaSession:
    def __init__(self, cameras, folder, notify):
        self.cameras = cameras
        self.folder = Path(folder)
        self.channel_dir = self.channel_output_dir()
        self.control = RLock()
        self.operation = RLock()
        self.camera = DEFAULT_CAMERA
        self.ready = False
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
        try:
            fps = self.cameras.fps
            process = subprocess.Popen(
                ["ffmpeg", "-nostdin", "-v", "error", "-threads", "2", "-f", "image2pipe", "-framerate", str(fps),
                 "-c:v", "mjpeg", "-i", "pipe:0", "-an", "-filter_threads", "1", "-c:v", "libx264", "-threads", "2", "-preset", "ultrafast",
                 "-pix_fmt", "yuv420p", str(temp)], stdin=subprocess.PIPE)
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
                self.notify(job, job["result"])

    def media(self, action, args, camera):
        self.folder.mkdir(parents=True, exist_ok=True)
        if action == "capture_image":
            path = self.path(args.get("image_name"), ".jpg")
            if path.exists():
                raise ValueError(f"File already exists: {path.name}")
            requested = time.monotonic()
            with self.control:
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
            if not shutil.which("ffmpeg"):
                raise ValueError("FFmpeg is unavailable")
            path = self.path(args.get("video_name"), ".mp4")
            with self.control:
                if self.recording:
                    raise ValueError("A recording is already in progress")
                if path.exists():
                    raise ValueError(f"File already exists: {path.name}")
                requested = time.monotonic()
                capture = self.cameras.acquire(camera)
                try:
                    job = {"id": uuid4().hex, "camera": camera, "capture": capture,
                           "first_frame": capture.frame_since(requested), "path": path, "duration": duration,
                           "cancel": Event(), "finish": Event()}
                    job["thread"] = Thread(target=self.record, args=(job,), daemon=True)
                    self.recording = job
                    job["thread"].start()
                except Exception:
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
        self._sessions = {}
        self._catalog = _MediaSession(cameras, self.folder, self.notify)

    def get_tools(self):
        schema = action_schema(
            {
                "capture_image": (["image_name"], "Save a new JPEG snapshot"),
                "record_video": (["video_name", "duration"], "Record an MP4 for the specified duration"),
                "start_recording": (["video_name"], "Start an MP4 recording"),
                "stop_recording": ([], "Finish and save the active recording"),
                "list": ([], "List saved media"),
                "delete": (["name"], "Delete the specified media file"),
                "info": ([], "Discover media directories or inspect a camera card instance"),
                "start": ([], "Prepare the selected camera for photo and video actions"),
                "stop": ([], "Cancel the active recording and release its camera"),
            },
            {
                "instance_id": {"type": "string", "maxLength": 128, "description": "Canvas card instance ID for configuration, lifecycle and capture actions"},
                "image_name": {"type": "string", "description": "Optional file name without .jpg"},
                "video_name": {"type": "string", "description": "Optional file name without .mp4"},
                "name": {"type": "string", "description": "Complete file name, including .jpg or .mp4"},
                "duration": {"type": "number", "minimum": 1, "maximum": MAX_DURATION_S, "default": DEFAULT_DURATION_S,
                             "description": "Recording duration in seconds"},
            },
        )
        schema["allOf"] = [{"if": {"properties": {"action": {"enum": list(INSTANCE_ACTIONS)}}},
                            "then": {"required": ["instance_id"]}}]
        schema["x-completion"] = {"actions": ["record_video"], "timeout": 80}
        definition = tool(self.TOOL_NAME, "actuator",
                          "Choose one of five Helios upper-body colour cameras in the card settings. "
                          "Save JPG photos or MP4 recordings from the selected camera. Completed files "
                          "return path, channel_reply_path and mime.", schema)
        return [camera_instance_tool(definition)]

    def notify(self, job, result):
        url = os.environ.get("AGENT_CORE_URL", "").rstrip("/")
        if not url:
            print("[vision_capture] ACP delivery skipped: set AGENT_CORE_URL in the driver deployment", flush=True)
            return
        payload = {"action_id": job["id"], "tool": self.TOOL_NAME, "ts": time.time(), "result": result,
                   "status": {"recorded": "completed", "cancelled": "cancelled"}.get(result["state"], "error")}
        try:
            context = ssl._create_unverified_context() if url == "https://127.0.0.1:15678" else None
            with urlopen(Request(url + "/api/acp/complete", json.dumps(payload).encode(),
                                 {"Content-Type": "application/json"}), timeout=3, context=context):
                pass
        except OSError as exc:
            print(f"[vision_capture] ACP delivery failed: {exc}", flush=True)

    def start(self):
        pass  # The driver can start before any camera is needed.

    def stop(self):
        with self._lock:
            sessions = list(self._sessions.values())
        for session in sessions:
            with session.operation:
                session.stop()
                session.ready = False

    def _session(self, instance, action):
        with self._lock:
            if instance not in self._sessions:
                if action in ("info", "stop"):
                    return None
                if action not in ("config", "start"):
                    raise ValueError("Unknown camera instance_id. Configure or start the card first")
                self._sessions[instance] = _MediaSession(self.cameras, self.folder, self.notify)
            return self._sessions[instance]

    def dispatch(self, action, args):
        if args.get("_tool_name", self.TOOL_NAME) != self.TOOL_NAME:
            return None
        try:
            instance = camera_instance_id(args, required=action in INSTANCE_ACTIONS)
            if action in ("list", "delete"):
                return self._catalog.media(action, args, None)
            if action == "info" and not instance:
                return {"state": "idle", "topic_out": [], "output_dir": str(self.folder),
                        "channel_output_dir": str(self._catalog.channel_dir)}
            if action not in INSTANCE_ACTIONS and action != "info":
                raise ValueError("Unsupported vision_capture action")
            if "camera" in args:
                selected_camera(args, DEFAULT_CAMERA)  # Reject invalid gear settings before registering an instance.
            session = self._session(instance, action)
            if session is None:
                # Discovery of new canvas cards must not register an active session.
                session = _MediaSession(self.cameras, self.folder, self.notify)
            with session.operation:
                camera = selected_camera(args, session.camera)
                if action in ("config", "start", "stop", "info"):
                    if action == "stop":
                        stopped = session.stop()
                        if stopped["state"] == "error":
                            return stopped
                        session.ready = False
                    with session.control:
                        if action in ("config", "start"):
                            if session.recording and camera != session.recording["camera"]:
                                raise ValueError("Finish the active recording before changing camera")
                            session.camera = camera
                            if action == "start":
                                session.ready = True
                        state = "ready" if session.ready else "idle"
                        if session.recording:
                            state = "recording"
                        elif action == "config" and not session.ready:
                            state = "configured"
                        return {"state": state, "camera": session.camera, "recording": bool(session.recording),
                                "last_recording": session.last_recording, "topic_out": [],
                                "output_dir": str(self.folder), "channel_output_dir": str(session.channel_dir)}
                if camera != session.camera:
                    raise ValueError("Change this card's camera in its instance settings")
                return session.media(action, args, camera)
        except (OSError, ValueError, TypeError, RuntimeError) as exc:
            return {"state": "error", "error": str(exc)}
