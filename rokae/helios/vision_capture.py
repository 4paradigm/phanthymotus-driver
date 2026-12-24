"""Save JPEG photos and MP4 video from the Helios native colour cameras."""
import os
import math
from pathlib import Path, PurePosixPath
import subprocess
from threading import Event, RLock, Thread, Timer
import time
from uuid import uuid4

from common import snapshot_archive as archive
from common.vendor_runtime import action_schema, tool
from .camera import camera_instance_id, selected_camera
from .camera_capture import SOURCES, STARTUP_TIMEOUT_S, jpeg_dimensions


DATA_DIR = Path("/opt/phanthy-motus/data")
CORE_RESOURCE_DIR = PurePosixPath("/work/resource")
ENCODER_ERROR_BYTES = 1024
DEFAULT_DURATION_S = 5
MAX_DURATION_S = 60
ENCODER_WAIT_S = 8
ACP_COMPLETION_GRACE_S = 12
COMPLETION_TIMEOUT_S = (MAX_DURATION_S + math.ceil(STARTUP_TIMEOUT_S) +
                        ENCODER_WAIT_S + ACP_COMPLETION_GRACE_S)
LIFECYCLE_ACTIONS = ("start", "stop")
CAMERA_ACTIONS = ("capture_image", "record_video", "start_recording", "stop_recording")


def _error(code, message):
    return {**archive.error(code, message), "error": message}


class _MediaFiles:
    """One persistent directory shared by all cameras, independent of recording state."""

    def __init__(self, folder):
        self.folder = Path(folder)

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

    def video_path(self, stem):
        if stem is None or stem == "":
            stem = "VID_" + uuid4().hex
        stem, problem = archive.validate_filename(stem)
        if problem:
            raise ValueError(problem)
        path = self.folder / (stem + ".mp4")
        if path.exists():
            raise FileExistsError(f"File already exists: {path.name}")
        self.folder.mkdir(parents=True, exist_ok=True)
        return path

    def video_result(self, path):
        return {**archive.ok("recorded"), "filename": path.name, "file_path": str(path), "path": str(path),
                "channel_reply_path": str(self.channel_output_dir() / path.name),
                "mime": "video/mp4"}

    def manage(self, action, args):
        self.folder.mkdir(parents=True, exist_ok=True)
        if action == "list":
            result = archive.list_all(self.folder, directory="")
            channel_dir = self.channel_output_dir()
            result["files"] = [
                {**entry, "channel_reply_path": str(channel_dir / Path(entry["path"]).name)}
                for entry in result["files"] if not Path(entry["path"]).is_symlink()
            ]
            return result
        name = args.get("name")
        suffix = Path(name).suffix if isinstance(name, str) else ""
        if suffix not in (".jpg", ".mp4"):
            raise ValueError("Enter the complete file name, including .jpg or .mp4")
        result = archive.delete_by_ext(self.folder, name, directory="")
        if not result["ok"]:
            result["error"] = result["message"]
        return result


def _write_all(pipe, data):
    # Raw stdin can be closed by RecordingSlot.stop without waiting on a buffered writer lock.
    pending = memoryview(data)
    while pending:
        written = pipe.write(pending)
        if not written:
            raise BrokenPipeError("Video encoder stopped reading")
        pending = pending[written:]


def _write_frames(job, pipe, fps):
    """Pace fast sources, but never replay a cached frame to fill a slow stream."""
    frame, received = job["first_frame"]
    duration = job["duration"] or MAX_DURATION_S
    base = time.monotonic()
    deadline = base + duration
    limit = round(duration * fps)
    next_tick = base
    for index in range(1, limit + 1):
        # Skip missed slots after a pause instead of catching up with a burst.
        next_tick = max(next_tick, time.monotonic() - 1 / fps) + 1 / fps
        # fdsrc timestamps pipe reads. Reassemble each JPEG before decoding it.
        _write_all(pipe, f"--frame\r\nContent-Type: image/jpeg\r\nContent-Length: {len(frame)}\r\n\r\n".encode())
        _write_all(pipe, frame)
        _write_all(pipe, b"\r\n")
        if job["finish"].wait(min(deadline, next_tick) - time.monotonic()):
            break
        remaining = deadline - time.monotonic()
        if index == limit or remaining <= 0:
            break
        try:
            frame, received = job["capture"].frame_after(received, timeout=min(STARTUP_TIMEOUT_S, remaining))
        except ValueError:
            # End a short take at its deadline, but never turn one stalled frame into a movie.
            at_end = remaining < STARTUP_TIMEOUT_S and time.monotonic() >= deadline
            if job["finish"].is_set() or (index > 1 and at_end):
                break
            raise
        if job["finish"].is_set() or time.monotonic() >= deadline:
            break
    _write_all(pipe, b"--frame--\r\n")
    if job["duration"] is None and not job["finish"].is_set():
        job["duration_limit_reached"] = True


def _drain_encoder_errors(pipe, tail):
    """Drain concurrently so a full stderr pipe cannot block the encoder."""
    with pipe:
        for chunk in iter(lambda: pipe.read(4096), b""):
            tail.extend(chunk)
            del tail[:-ENCODER_ERROR_BYTES]


class _MediaSession:
    """Adapt the shared recording slot to one camera and its manual finish action."""

    def __init__(self, cameras, files, notify):
        self.cameras = cameras
        self.files = files
        self.operation = RLock()
        self.notify = notify
        self.recording = None
        self.pending_manual_result = None
        self.slot = archive.RecordingSlot(VisionCapture.TOOL_NAME, notify=self._complete,
                                          join_timeout_s=0.2, terminate_wait_s=0.2)
        self.control = self.slot.lock

    def _complete(self, action_id, status, result):
        with self.control:
            job = self.recording
            if not result["ok"]:
                result.update(state=status, error=result["message"])
        try:
            if job["duration"] is not None:
                self.notify(action_id, status, result)
        finally:
            with self.control:
                job["result"] = result
                if job["duration"] is None and status != "cancelled":
                    self.pending_manual_result = result
                self.recording = None
                job["done"].set()

    def stop(self):
        with self.control:
            self.pending_manual_result = None
            if self.recording:
                self.recording.setdefault("stopped_by", self.recording["instance_id"])
                self.recording["finish"].set()
        # Cancellation has already taken effect even when the encoder thread
        # needs longer than the short join window.  Report that state directly
        # instead of turning a successful stop request into an error.
        return self.slot.stop()

    def _release(self, camera, result):
        try:
            self.cameras.release(camera)
        except Exception as exc:
            # A published file is still usable. Preserve the primary outcome.
            result["cleanup_error"] = str(exc)

    def record(self, job, session):
        path = job["path"]
        temp = path.with_name("." + session.action_id + ".mp4")
        session.set_temp_output(temp)
        result = {}
        try:
            self._encode(job, session, temp)
            result = self.files.video_result(path)
            result["camera"] = job["camera"]
            if job.get("duration_limit_reached"):
                result["duration_limit_reached"] = True
            with self.control:
                if not session.cancelled and "stopped_by" not in job:
                    archive.publish_file(temp, path)
                    session.set_final_output(path)
                else:
                    # Never report a filename that this take did not publish.
                    result = archive.error("RECORD_CANCELLED", "Video recording was cancelled")
        except FileExistsError:
            result = _error("FILE_EXISTS", f"File already exists: {path.name}")
        except Exception as exc:
            result = _error("RECORD_FAILED", str(exc) or type(exc).__name__)
        finally:
            archive.remove_partial(temp)
            self._release(job["camera"], result)
        return result

    def _encode(self, job, session, temp):
        fps = self.cameras.fps
        width, height = jpeg_dimensions(job["first_frame"][0])
        errors = bytearray()
        with self.control:
            if session.cancelled:
                return
            process = subprocess.Popen(
                ["gst-launch-1.0", "-q",
                 "fdsrc", "fd=0", "do-timestamp=true", "!", "multipartdemux", "single-stream=true", "!",
                 f"image/jpeg,width={width},height={height},framerate={fps}/1", "!",
                 "jpegdec", "!", "videoconvert", "!", "video/x-raw,format=I420", "!",
                 "x264enc", "speed-preset=ultrafast", "tune=zerolatency", "threads=2", "!",
                 "mp4mux", "!", "filesink", f"location={temp}"],
                stdin=subprocess.PIPE, stderr=subprocess.PIPE, bufsize=0)
            session.set_process(process)
        reader = Thread(target=_drain_encoder_errors, args=(process.stderr, errors), daemon=True)
        watchdog = Timer(MAX_DURATION_S + 12, process.kill)
        watchdog.daemon = True
        try:
            reader.start()
            watchdog.start()
            _write_frames(job, process.stdin, fps)
            process.stdin.close()
            if process.wait(timeout=ENCODER_WAIT_S):
                raise ValueError("Video encoding failed")
        except Exception as exc:
            archive.terminate_process(process)
            if reader.ident is not None:
                reader.join(timeout=1)
            else:
                process.stderr.close()
            detail = errors.decode("utf-8", errors="replace").strip()
            if detail:
                raise ValueError(f"{exc}: {detail}") from exc
            raise
        finally:
            watchdog.cancel()
            session.set_process(None)

    def photo(self, args, camera):
        name = args.get("image_name")
        if name is not None and not isinstance(name, str):
            return _error("INVALID_ARGUMENT", archive.NAME_RULE)
        cameras = self.cameras
        capture = None

        class FrameSource:
            def take_frame(self):
                nonlocal capture
                requested = time.monotonic()
                capture = cameras.acquire(camera)
                frame, _ = capture.frame_after(requested)
                return archive.Frame(frame, None)

            def frame_info(self):
                return {}

        result = {}
        try:
            result = archive.save_photo(FrameSource(), self.files.folder, name, directory="",
                                        channel_root=self.files.channel_output_dir())
            if result["ok"]:
                result["path"] = result["file_path"]
                result["camera"] = camera
            else:
                result["error"] = result["message"].replace("file already exists", "File already exists")
        finally:
            if capture is not None:
                self._release(camera, result)
        return result

    def finish_recording(self):
        with self.control:
            job = self.recording
            if not job:
                result = self.pending_manual_result
                self.pending_manual_result = None
                return result or archive.ok("idle")
            job["finish"].set()
        if not job["done"].wait(12):
            return archive.ok("recording", action_id=str(job["id"]))
        with self.control:
            self.pending_manual_result = None
        return job["result"]

    def begin_recording(self, action, args, camera):
        duration = args.get("duration", DEFAULT_DURATION_S) if action == "record_video" else None
        if action == "record_video" and (type(duration) not in (int, float) or not 1 <= duration <= MAX_DURATION_S):
            raise ValueError(f"Recording duration must be between 1 and {MAX_DURATION_S} seconds")
        with self.control:
            if self.recording:
                return _error("RECORD_IN_PROGRESS", "A recording is already in progress")
        path = self.files.video_path(args.get("video_name"))
        requested = time.monotonic()
        released = False
        try:
            capture = self.cameras.acquire(camera)
        except Exception as exc:
            return _error("CAPTURE_FAILED", str(exc) or type(exc).__name__)
        try:
            job = {"camera": camera, "capture": capture, "instance_id": args.get("instance_id", ""),
                   "first_frame": capture.frame_after(requested), "path": path, "duration": duration,
                   "finish": Event(), "done": Event()}
            with self.control:
                reply = self.slot.start(lambda session: self.record(job, session), duration_s=duration)
                if not reply["ok"]:
                    # RecordingSlot carries the authoritative busy/error code.
                    # Preserve it instead of remapping it to INVALID_ARGUMENT.
                    released = True
                    result = {**reply, "error": reply.get("message", "Recording could not start")}
                    self._release(camera, result)
                    return result
                action_id = reply["action_id"]
                job["id"] = action_id
                self.pending_manual_result = None
                self.recording = job
                if duration is None:
                    # Manual recordings return their result via stop_recording, without ACP.
                    self.slot.response_sent(action_id)
                    action_id = str(action_id)
        except Exception as exc:
            if not released:
                released = True
                self.cameras.release(camera)
            return _error("CAPTURE_FAILED", str(exc) or type(exc).__name__)
        return archive.ok("recording", action_id=action_id, camera=camera)


class VisionCapture:
    PREFIX = TOOL_NAME = "vision_capture"

    def __init__(self, cameras, *, folder=DATA_DIR / "images"):
        self._files = _MediaFiles(folder)
        self.folder = self._files.folder
        self._lock = RLock()
        self._instances = set()
        self._sessions = {camera: _MediaSession(cameras, self._files, self.notify) for camera in SOURCES}

    def get_tools(self):
        schema = action_schema(
            {
                "capture_image": (["camera", "image_name"], "Save a new JPEG snapshot"),
                "record_video": (["camera", "video_name", "duration"], "Record an MP4 for the specified duration"),
                "start_recording": (["camera", "video_name"],
                                    f"Record up to {MAX_DURATION_S} seconds. Call stop_recording to get the file "
                                    "even after automatic completion."),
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
        for action in CAMERA_ACTIONS:
            schema["x-action-params"][action]["required"] = ["camera"]
        schema["x-action-params"]["delete"]["required"] = ["name"]
        schema["x-completion"] = {"actions": ["record_video"], "timeout": COMPLETION_TIMEOUT_S}
        definition = tool(self.TOOL_NAME, "actuator",
                          "Choose one of five Helios upper-body colour cameras in the Camera action field. "
                          "Save JPG photos or MP4 recordings from the selected camera. Completed files "
                          "return file_path, path, channel_reply_path and mime.", schema)
        definition["multiInstance"] = True
        return [definition]

    def notify(self, action_id, status, result):
        archive.acp_notify(action_id, status, result, self.TOOL_NAME, retries=2, require_ca_cert=True)

    def response_sent(self, action_id):
        for session in self._sessions.values():
            session.slot.response_sent(action_id)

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
            pending = None
            # Existing Core omits the ID on manual action calls. Release those
            # camera-scoped recordings when the last started card stops.
            last_card = was_started and not self._instances
            for session in self._sessions.values():
                with session.operation:
                    with session.control:
                        job = session.recording
                        matches = job and (job.get("stopped_by", job["instance_id"]) == instance or
                                           (last_card and not job["instance_id"] and "stopped_by" not in job))
                        if matches:
                            job["stopped_by"] = instance
                    if matches:
                        result = session.stop()
                        if result["state"] == "stopping":
                            pending = result
        return pending or archive.ok("idle")

    def dispatch(self, action, args):
        if args.get("_tool_name", self.TOOL_NAME) != self.TOOL_NAME:
            return None
        try:
            instance = camera_instance_id(args, required=action in LIFECYCLE_ACTIONS)
            # A bad media mapping must not prevent the rest of the driver from starting.
            if action in ("start", "capture_image", "start_recording", "record_video", "list", "info"):
                self._files.channel_output_dir()
            if action in ("list", "delete"):
                return self._files.manage(action, args)
            if action == "start":
                with self._lock:
                    self._instances.add(instance)
                return archive.ok("ready")
            if action == "stop":
                return self._stop_instance(instance)
            if action == "info":
                with self._lock:
                    ready = instance in self._instances if instance else bool(self._instances)
                result = {**archive.ok("ready" if ready else "idle"), "topic_out": [],
                          "output_dir": str(self.folder), "channel_output_dir": str(self._files.channel_output_dir())}
                if args.get("camera") not in (None, ""):
                    camera = selected_camera(args, None)
                    session = self._sessions[camera]
                    with session.control:
                        result.update(camera=camera, recording=bool(session.recording),
                                      last_recording=session.slot.last["result"] if session.slot.last else None)
                        if session.recording:
                            result["state"] = "stopping" if "stopped_by" in session.recording else "recording"
                else:
                    for session in self._sessions.values():
                        with session.control:
                            job = session.recording
                            if job and "stopped_by" in job and (not instance or job["stopped_by"] == instance):
                                result["state"] = "stopping"
                                break
                return result
            if action not in CAMERA_ACTIONS:
                raise ValueError("Unsupported vision_capture action")
            if not isinstance(args.get("camera"), str) or args["camera"] not in SOURCES:
                raise ValueError("Select a camera: " + ", ".join(SOURCES))
            camera = args["camera"]
            session = self._sessions[camera]
            with session.operation:
                if action == "capture_image":
                    return session.photo(args, camera)
                if action == "stop_recording":
                    return session.finish_recording()
                return session.begin_recording(action, args, camera)
        except FileExistsError as exc:
            return _error("FILE_EXISTS", str(exc))
        except (OSError, ValueError, TypeError, RuntimeError) as exc:
            return _error("INVALID_ARGUMENT" if isinstance(exc, ValueError) else "CAPTURE_FAILED", str(exc))
