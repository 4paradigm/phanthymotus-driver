"""Save JPEG photos and MP4 video from the Helios native colour cameras."""
import os
from contextlib import suppress
from pathlib import Path, PurePosixPath
import subprocess
import sys
from threading import Event, RLock, Thread, Timer
import time
from uuid import uuid4

from common import snapshot_archive as archive
from common.vendor_runtime import action_schema, tool
from .camera import camera_instance_id, selected_camera
from .camera_capture import SOURCES, jpeg_dimensions


DATA_DIR = Path("/opt/phanthy-motus/data")
CORE_RESOURCE_DIR = PurePosixPath("/work/resource")
ENCODER_ERROR_BYTES = 1024
DEFAULT_DURATION_S = 5
MAX_DURATION_S = 60
RESPONSE_WAIT_S = 5.0
LIFECYCLE_ACTIONS = ("start", "stop")
CAMERA_ACTIONS = ("capture_image", "record_video", "start_recording", "stop_recording")


class _MediaFiles:
    """One persistent directory shared by all cameras, independent of recording state."""

    def __init__(self, folder):
        self.folder = Path(folder)
        self.channel_dir = self.channel_output_dir()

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

    def path(self, stem, ext):
        if stem is None or stem == "":
            stem = ("IMG_" if ext == ".jpg" else "VID_") + uuid4().hex
        stem, problem = archive.validate_filename(stem)
        if problem:
            raise ValueError(problem)
        path = self.folder / (stem + ext)
        if path.exists():
            raise ValueError(f"File already exists: {path.name}")
        self.folder.mkdir(parents=True, exist_ok=True)
        return path

    def result(self, path, state):
        return {"state": state, "filename": path.name, "path": str(path),
                "channel_reply_path": str(self.channel_dir / path.name),
                "mime": "image/jpeg" if path.suffix == ".jpg" else "video/mp4"}

    def manage(self, action, args):
        self.folder.mkdir(parents=True, exist_ok=True)
        if action == "list":
            return {"state": "listed", "files": [self.result(p, "saved") for p in sorted(self.folder.iterdir())
                    if not p.name.startswith(".") and not p.is_symlink() and p.is_file() and p.suffix in (".jpg", ".mp4")]}
        name = args.get("name")
        suffix = Path(name).suffix if isinstance(name, str) else ""
        if suffix not in (".jpg", ".mp4"):
            raise ValueError("Enter the complete file name, including .jpg or .mp4")
        result = archive.delete_file(self.folder, name, directory="", suffix=suffix)
        if not result["ok"]:
            raise ValueError(result["message"])
        return {"state": "deleted", "filename": name}


def _write_frames(job, pipe, fps):
    """Pace fast sources, but never replay a cached frame to fill a slow stream."""
    frame, received = job["first_frame"]
    duration = job["duration"] or MAX_DURATION_S
    base = time.monotonic()
    deadline = base + duration
    limit = round(duration * fps)
    for index in range(1, limit + 1):
        # fdsrc timestamps pipe reads. Reassemble each JPEG before decoding it.
        pipe.write(f"--frame\r\nContent-Type: image/jpeg\r\nContent-Length: {len(frame)}\r\n\r\n".encode())
        pipe.write(frame)
        pipe.write(b"\r\n")
        pipe.flush()
        if job["finish"].wait(min(deadline, base + index / fps) - time.monotonic()):
            break
        remaining = deadline - time.monotonic()
        if index == limit or remaining <= 0:
            break
        try:
            frame, received = job["capture"].frame_after(received, timeout=min(2 / fps, remaining))
        except ValueError:
            if job["finish"].is_set() or (remaining < 2 / fps and time.monotonic() >= deadline):
                break
            raise
        if job["finish"].is_set() or time.monotonic() >= deadline:
            break
    pipe.write(b"--frame--\r\n")


def _drain_encoder_errors(pipe, tail):
    """Drain concurrently so a full stderr pipe cannot block the encoder."""
    with pipe:
        for chunk in iter(lambda: pipe.read(4096), b""):
            tail.extend(chunk)
            del tail[:-ENCODER_ERROR_BYTES]


class _MediaSession:
    """One recording slot per physical camera, also supporting manual finish."""

    def __init__(self, cameras, files, notify, gate):
        self.cameras = cameras
        self.files = files
        self.control = RLock()
        self.operation = RLock()
        self.notify = notify
        self.recording = None
        self.last_recording = None
        self.gate = gate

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

    def record(self, job):
        path = job["path"]
        temp = path.with_name("." + job["id"] + ".mp4")
        process = None
        watchdog = None
        errors = bytearray()
        reader = None
        try:
            fps = self.cameras.fps
            width, height = jpeg_dimensions(job["first_frame"][0])
            process = subprocess.Popen(
                ["gst-launch-1.0", "-q",
                 "fdsrc", "fd=0", "do-timestamp=true", "!", "multipartdemux", "single-stream=true", "!",
                 f"image/jpeg,width={width},height={height},framerate={fps}/1", "!",
                 "jpegdec", "!", "videoconvert", "!", "video/x-raw,format=I420", "!",
                 "x264enc", "speed-preset=ultrafast", "tune=zerolatency", "threads=2", "!",
                 "mp4mux", "!", "filesink", f"location={temp}"],
                stdin=subprocess.PIPE, stderr=subprocess.PIPE)
            reader = Thread(target=_drain_encoder_errors, args=(process.stderr, errors), daemon=True)
            reader.start()
            with self.control:
                job["process"] = process
                if job["cancel"].is_set():
                    raise ValueError("Recording was cancelled")
            watchdog = Timer(MAX_DURATION_S + 12, process.kill)
            watchdog.daemon = True
            watchdog.start()
            _write_frames(job, process.stdin, fps)
            process.stdin.close()
            if process.wait(timeout=8):
                raise ValueError("Video encoding failed")
            with self.control:
                if job["cancel"].is_set():
                    job["result"] = {"state": "cancelled"}
                else:
                    # Publish only a completed file and never overwrite an existing recording.
                    archive.publish_file(temp, path)
                    job["result"] = {**self.files.result(path, "recorded"), "camera": job["camera"]}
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
            if reader is not None and reader.ident is not None:
                reader.join(timeout=1)
                detail = errors.decode("utf-8", errors="replace").strip()
                if detail and job["result"]["state"] == "error":
                    job["result"]["error"] += f": {detail}"
            archive.remove_partial(temp)
            try:
                self.cameras.release(job["camera"])
            except Exception as exc:
                # A published MP4 is still usable. Report cleanup separately to the caller.
                job["result"]["cleanup_error"] = str(exc)
            finally:
                with self.control:
                    self.last_recording = job["result"]
                    self.recording = None
            if job["duration"]:
                self.gate.wait(job["id"], RESPONSE_WAIT_S)
                self.notify(job, job["result"])

    def photo(self, args, camera):
        path = self.files.path(args.get("image_name"), ".jpg")
        requested = time.monotonic()
        capture = self.cameras.acquire(camera)
        try:
            frame, _ = capture.frame_after(requested)
            temp = self.files.folder / ("." + uuid4().hex + ".jpg")
            try:
                temp.write_bytes(frame)
                archive.publish_file(temp, path)
            finally:
                archive.remove_partial(temp)
        finally:
            self.cameras.release(camera)
        return {**self.files.result(path, "captured"), "camera": camera}

    def finish_recording(self):
        with self.control:
            job = self.recording
            if job:
                job["finish"].set()
        if not job:
            return {"state": "idle"}
        job["thread"].join(timeout=12)
        if job["thread"].is_alive():
            return {"state": "recording", "action_id": str(job["id"])}
        return job["result"]

    def begin_recording(self, action, args, camera):
        duration = args.get("duration", DEFAULT_DURATION_S) if action == "record_video" else None
        if action == "record_video" and (type(duration) not in (int, float) or not 1 <= duration <= MAX_DURATION_S):
            raise ValueError(f"Recording duration must be between 1 and {MAX_DURATION_S} seconds")
        path = self.files.path(args.get("video_name"), ".mp4")
        with self.control:
            if self.recording:
                raise ValueError("A recording is already in progress")
        requested = time.monotonic()
        capture = self.cameras.acquire(camera)
        action_id = archive.AdmittedAction(uuid4().hex) if duration is not None else uuid4().hex
        try:
            first_frame = capture.frame_after(requested)
            job = {"id": action_id, "camera": camera, "capture": capture,
                   "instance_id": args.get("instance_id", ""),
                   "first_frame": first_frame, "path": path, "duration": duration,
                   "cancel": Event(), "finish": Event(),
                   "result": {"state": "error", "error": "Recording aborted"}}
            job["thread"] = Thread(target=self.record, args=(job,), daemon=True)
            # operation serializes admission and stop for this camera.
            with self.control:
                if duration is not None:
                    self.gate.open(action_id)
                self.recording = job
                job["thread"].start()
        except Exception:
            with self.control:
                self.recording = None
                self.gate.close(action_id)
            self.cameras.release(camera)
            raise
        return {"state": "recording", "action_id": job["id"], "camera": camera}



class VisionCapture:
    TOOL_NAME = "vision_capture"

    def __init__(self, cameras, *, folder=DATA_DIR / "images"):
        self._files = _MediaFiles(folder)
        self.folder = self._files.folder
        self._lock = RLock()
        self._instances = set()
        self._gate = archive.CompletionGate()
        self._sessions = {camera: _MediaSession(cameras, self._files, self.notify, self._gate) for camera in SOURCES}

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
        status = {"recorded": "completed", "cancelled": "cancelled"}.get(result["state"], "error")
        archive.acp_notify(action_id, status, result, self.TOOL_NAME,
                           hostname_whitelist=("localhost", "127.0.0.1", "::1", "helios-core"))

    def response_sent(self, action_id):
        if isinstance(action_id, archive.AdmittedAction):
            self._gate.release(action_id)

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
                return self._files.manage(action, args)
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
                          "output_dir": str(self.folder), "channel_output_dir": str(self._files.channel_dir)}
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
                if action == "capture_image":
                    return session.photo(args, camera)
                if action == "stop_recording":
                    return session.finish_recording()
                return session.begin_recording(action, args, camera)
        except (OSError, ValueError, TypeError, RuntimeError) as exc:
            return {"state": "error", "error": str(exc)}
