"""Snapshot archive core for vision_capture cards.

The camera-independent half of a vision_capture card: how a captured JPEG becomes
a durable file, how saved media is listed and deleted, and how one asynchronous
recording runs from admission to its single ACP terminal event. Drivers own camera
selection and frame timing. They can stream JPEGs to ``encode_mjpeg_h264`` or use
their own encoder. Only the MJPEG adapter requires FFmpeg and ffprobe.

Contract for every card built on this module:

* Filenames are ``[A-Za-z0-9][A-Za-z0-9_-]{0,99}`` plus the media suffix: ASCII,
  no dots, no separators. A missing or empty name means "auto-name".
* Writes are atomic (hidden temp file, fsync, rename); a failed write leaves no file.
* Every synchronous result is ``{"ok": True, "state": ...}`` or
  ``{"ok": False, "state": "error", "code": ..., "message": ...}``.
* ``channel_reply_path`` re-reads ``PHANTHY_CHANNEL_OUTPUT_DIR`` on every call.
* The photo name parameter is ``image_name``; ``photo_name`` is accepted as a
  transition alias for cards that used that name.
"""

from __future__ import annotations

import json
import math
import os
import re
import select
import ssl
import subprocess
import tempfile
import threading
import time
import urllib.request
from collections import namedtuple
from contextlib import nullcontext
from datetime import datetime
from pathlib import Path
from typing import Protocol
from urllib.parse import urlsplit
from uuid import uuid4

DEFAULT_CHANNEL_ROOT = "/work/resource/vision_capture"
NAME_RULE = "文件名只能用 1-100 个字母、数字、'_' 或 '-'，不带扩展名"
_STEM = r"[A-Za-z0-9][A-Za-z0-9_-]{0,99}"
# Per-writer hidden temp prefix; guarantees unique temp names so two captures
# of the same image_name never share a temp inode (the race the previous
# version had: both writers opened the same .dest.jpg.tmp).
_TEMP_PREFIX = "."


# -- result envelope ------------------------------------------------------------

def ok(state, **payload):
    return {"ok": True, "state": state, **payload}


def error(code, message):
    return {"ok": False, "state": "error", "code": code, "message": message}


# -- frame source seam ----------------------------------------------------------

Frame = namedtuple("Frame", ["data", "age_s"])
Frame.__doc__ = """One JPEG frame. ``age_s`` is seconds since capture, or None if unknown."""


class FrameUnavailable(Exception):
    """A FrameSource has no frame fresh enough to archive; the message says why."""


class FrameSource(Protocol):
    """Driver adapter: the only thing the archive needs from a camera."""

    def take_frame(self) -> Frame:
        """Return a fresh frame, or raise FrameUnavailable."""

    def frame_info(self) -> dict:
        """Stream diagnostics for the card's info action."""


# -- names and paths ------------------------------------------------------------

def validate_filename(name):
    """Return ``(name, None)`` for a legal filename stem, else ``(None, reason)``."""
    if isinstance(name, str) and re.fullmatch(_STEM, name):
        return name, None
    return None, NAME_RULE


def build_channel_path(path, output_dir, *, channel_root=None):
    """Where the channel layer sees *path*, using the deployment override or the adapter default."""
    root = Path(os.environ.get("PHANTHY_CHANNEL_OUTPUT_DIR") or
                (DEFAULT_CHANNEL_ROOT if channel_root is None else channel_root))
    try:
        return str(root / Path(path).relative_to(output_dir))
    except ValueError:
        return str(path)


# -- photos ---------------------------------------------------------------------

def save_photo(source, output_dir, image_name=None, *, photo_name=None, auto_prefix="IMG",
               publish_guard=nullcontext, channel_path=None):
    """Archive one frame from *source* as ``<output_dir>/photos/<name>.jpg``.

    Checks run cheapest-first so a rejected request never touches the camera or
    the disk: name, then name collision, then the frame, then the JPEG bytes.
    The optional publish guard can reject a cancelled or replaced camera source.
    A channel_path callable maps the destination to the Core mount, returning
    None for files outside it. By default the output directory is the mount.
    """
    name, problem = _requested_name(image_name, photo_name)
    if problem:
        return error("INVALID_ARGUMENT", problem)
    output_dir = Path(output_dir)
    directory = output_dir / "photos"
    if name:
        path = directory / f"{name}.jpg"
        # rename 会静默覆盖同名文件：先拒绝，不覆盖旧照片。
        if path.exists():
            return error("FILE_EXISTS", f"file already exists: {path.name}")
    else:
        path = directory / f"{auto_prefix}_{datetime.now():%Y%m%d_%H%M%S_%f}_{uuid4().hex[:8]}.jpg"
    try:
        frame = source.take_frame()
    except FrameUnavailable as exc:
        return error("CAMERA_UNAVAILABLE", str(exc))
    except Exception as exc:
        return error("CAPTURE_FAILED", str(exc))
    data = bytes(frame.data or b"")
    if not data.startswith(b"\xff\xd8") or not data.endswith(b"\xff\xd9"):
        return error("CAMERA_UNAVAILABLE", "frame is not a complete JPEG")
    try:
        reply_path = build_channel_path(path, output_dir) if channel_path is None else channel_path(path)
        _publish(path, data, publish_guard=publish_guard)
    except FileExistsError:
        return error("FILE_EXISTS", f"file already exists: {path.name}")
    except OSError as exc:
        return error("SAVE_FAILED", str(exc))
    result = ok("captured", media_type="photo", file_path=str(path), filename=path.name,
                mime="image/jpeg", size=len(data),
                captured_at=datetime.now().astimezone().isoformat(timespec="seconds"))
    if reply_path is not None:
        result["channel_reply_path"] = reply_path
    if frame.age_s is not None:
        result["frame_age_s"] = round(max(frame.age_s, 0.0), 2)
    return result


def list_files(output_dir, directory="photos", suffix=".jpg", mime="image/jpeg"):
    """Published files in ``<output_dir>/<directory>``, newest first.

    *directory* defaults to ``"photos"``, so the default call only returns
    photos.  Callers passing ``directory="videos"`` and ``suffix=".mp4"`` get
    recordings.  A convenience overload (below) returns both when called with
    no ``directory``.
    """
    output_dir = Path(output_dir)
    folder = output_dir / directory
    entries = []
    if folder.is_dir():
        for path in folder.iterdir():
            # 点号开头的是尚未发布的临时文件。
            if path.name.startswith(".") or path.suffix.lower() != suffix or not path.is_file():
                continue
            try:
                stat = path.stat()
            except FileNotFoundError:
                continue  # 并发删除已移除该文件
            entries.append((stat.st_mtime, {
                "filename": path.name, "path": str(path),
                "channel_reply_path": build_channel_path(path, output_dir),
                "size": stat.st_size, "mime": mime}))
    entries.sort(key=lambda entry: entry[0], reverse=True)
    return ok("listed", files=[entry for _, entry in entries])


def list_all(output_dir):
    """List photos and videos in a single call (convenience for the card)."""
    photos = list_files(output_dir, "photos", ".jpg", "image/jpeg")
    videos = list_files(output_dir, "videos", ".mp4", "video/mp4")
    all_files = list(photos.get("files", [])) + list(videos.get("files", []))
    # Sort across both directories by mtime: filename prefixes differ
    # (photos vs videos, custom vs generated names), so name order is wrong.
    all_files.sort(key=_file_mtime, reverse=True)
    return ok("listed", files=all_files)


def _file_mtime(entry):
    try:
        return Path(entry["path"]).stat().st_mtime
    except (KeyError, FileNotFoundError):
        return 0.0


def delete_file(output_dir, name, *, directory="photos", suffix=".jpg"):
    """Delete one published file by its complete name (stem + *suffix*)."""
    # 整名匹配：拒绝路径分隔符、相对路径和隐藏的临时文件。
    if not isinstance(name, str) or not re.fullmatch(_STEM + re.escape(suffix), name, re.IGNORECASE):
        return error("INVALID_ARGUMENT", f"name must be a complete {suffix} filename")
    path = Path(output_dir) / directory / name
    if not path.is_file():
        return error("NOT_FOUND", f"file not found: {name}")
    try:
        path.unlink()
    except FileNotFoundError:
        return error("NOT_FOUND", f"file not found: {name}")  # 另一条删除请求先完成
    return ok("deleted", filename=name)


def delete_by_ext(output_dir, name):
    """Delete by filename without knowing the directory — tries .jpg then .mp4."""
    if not isinstance(name, str):
        return error("INVALID_ARGUMENT", "name must end with .jpg or .mp4")
    ext = Path(name).suffix.lower()
    if ext == ".jpg":
        return delete_file(output_dir, name, directory="photos", suffix=".jpg")
    if ext == ".mp4":
        return delete_file(output_dir, name, directory="videos", suffix=".mp4")
    return error("INVALID_ARGUMENT", "name must end with .jpg or .mp4")


def _requested_name(image_name, photo_name):
    """``image_name``, with ``photo_name`` accepted as a transition alias."""
    if image_name and photo_name and image_name != photo_name:
        return None, "image_name 与 photo_name 不一致；只填 image_name"
    name = image_name or photo_name
    if name is None or name == "":
        return None, None
    return validate_filename(name)


def publish_file(temporary, destination):
    """Publish a finished file under *destination*; never overwrite.

    ``os.link`` is atomic and exclusive on POSIX, so two publishers cannot both
    win and no half-written file ever appears under the final name. The caller
    removes *temporary* after a successful publish.
    """
    os.link(str(temporary), str(destination))


def _publish(path, data, *, publish_guard=nullcontext):
    """Write *data* to a unique hidden temp file, fsync, then publish exclusively.

    Each writer gets a unique temp file via ``uuid4``, so two captures of the
    same ``image_name`` never share a temp inode — the race the previous
    version had.  The destination is published via ``os.link(temp, dest)``
    which is atomic and exclusive on POSIX: only one link wins.
    The optional guard holds caller state stable just while publishing.
    """
    path.parent.mkdir(parents=True, exist_ok=True)
    unique = uuid4().hex
    temporary = path.with_name(f"{_TEMP_PREFIX}{path.name}.{unique}.tmp")
    try:
        with temporary.open("wb") as tmp:
            tmp.write(data)
            tmp.flush()
            os.fsync(tmp.fileno())
        with publish_guard():
            publish_file(temporary, path)
        temporary.unlink(missing_ok=True)
    except FileExistsError:
        temporary.unlink(missing_ok=True)
        raise
    except BaseException:
        temporary.unlink(missing_ok=True)
        raise


# -- ACP terminal event ---------------------------------------------------------

def acp_notify(action_id, status, result, tool, *, retries=0, verify_ack=False,
               hostname_whitelist=("localhost", "127.0.0.1"), url=None, context=None,
               direct=False, strict_json=False):
    """POST one terminal event to Agent Core's ``/api/acp/complete``.

    Never raises: a lost callback is logged and reported as False. TLS checks are
    skipped only for https URLs whose host is exactly in *hostname_whitelist*
    (the local self-signed Core), never by substring. An adapter-supplied
    *context* is used as-is for the entire delivery, including retries.
    Set *direct* to bypass proxies for a driver-local Core endpoint.
    With *strict_json*, reject non-finite numbers and non-JSON objects before sending.
    """
    url = (url or os.environ.get("AGENT_CORE_URL", "https://localhost:15678")).rstrip("/")
    body = {"action_id": action_id, "status": status, "result": result,
            "tool": tool, "ts": time.time()}
    try:
        payload = json.dumps(body, allow_nan=not strict_json, default=None if strict_json else str).encode()
    except (ValueError, TypeError):
        print(f"[{tool}] ACP callback failed for action {action_id}: invalid JSON payload", flush=True)
        return False
    if context is None:
        context = ssl.create_default_context()
        parts = urlsplit(url)
        if parts.scheme == "https" and parts.hostname in hostname_whitelist:
            context.check_hostname = False
            context.verify_mode = ssl.CERT_NONE
    if direct:
        opener = urllib.request.build_opener(
            urllib.request.ProxyHandler({}), urllib.request.HTTPSHandler(context=context))
        open_request = opener.open
    else:
        def open_request(request, timeout):
            return urllib.request.urlopen(request, timeout=timeout, context=context)

    failure = None
    for attempt in range(retries + 1):
        if attempt:
            time.sleep(0.5 * 2 ** (attempt - 1))
        request = urllib.request.Request(url + "/api/acp/complete", data=payload,
                                         headers={"Content-Type": "application/json"},
                                         method="POST")
        try:
            with open_request(request, timeout=3) as response:
                if verify_ack:
                    ack = json.loads(response.read())
                    if (not isinstance(ack, dict) or ack.get("ok") is not True
                            or ack.get("action_id") != action_id):
                        raise RuntimeError("Agent Core did not acknowledge this action_id")
            return True
        except Exception as exc:
            failure = exc
    print(f"[{tool}] ACP callback failed for action {action_id}: {failure}", flush=True)
    return False


# -- one asynchronous recording -------------------------------------------------

def remove_partial(path):
    """Delete an unfinished or cancelled output; return the error text on failure."""
    try:
        Path(path).unlink(missing_ok=True)
    except OSError as exc:
        print(f"[vision_capture] could not remove partial file {path}: {exc}", flush=True)
        return str(exc)
    return None


def terminate_process(process):
    """Close stdin, SIGTERM, wait 2 s, then SIGKILL. Safe on None or exited processes."""
    if process is None:
        return
    try:
        if process.stdin and not process.stdin.closed:
            process.stdin.close()
    except Exception:
        pass
    try:
        if process.poll() is None:
            process.terminate()
            process.wait(timeout=2)
    except Exception:
        try:
            if process.poll() is None:
                process.kill()
                process.wait(timeout=2)
        except Exception:
            pass


# -- MJPEG pipe to silent H.264 ---------------------------------------------------

def _mjpeg_h264_command(path, duration, fps):
    """Encode timestamped JPEG input into a silent constant-rate H.264 MP4."""
    # As on RM75, the fps filter sets the cadence. Pad and cap the frame
    # count so ending between ticks cannot shorten the file by one frame.
    # Avoid -vsync (removed in FFmpeg 9) and -fps_mode (absent in Jammy).
    filters = ("scale=out_range=tv,pad=ceil(iw/2)*2:ceil(ih/2)*2,"
               f"setpts=PTS-STARTPTS,fps={fps},tpad=stop_mode=clone:stop=-1")
    return ["ffmpeg", "-hide_banner", "-nostdin", "-y", "-v", "error", "-xerror",
            "-use_wallclock_as_timestamps", "1", "-f", "mjpeg", "-probesize", "32",
            "-analyzeduration", "0", "-framerate", str(fps), "-i", "pipe:0",
            "-an", "-c:v", "libx264", "-preset", "ultrafast", "-threads", "2",
            "-vf", filters, "-frames:v", str(fps * duration),
            "-pix_fmt", "yuv420p", "-color_range", "tv",
            "-movflags", "+faststart", str(path)]


def _write_encoder_frame(process, data, cancel):
    """Write one frame to a nonblocking encoder pipe with a bounded wait."""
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


def _probe_silent_h264(file, requested, fps):
    """Verify the single video stream and return the muxed duration."""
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
            or int(stream["nb_frames"]) != fps * requested):
        raise RuntimeError("Encoded MP4 has invalid codec, dimensions, duration or frame count")
    return duration


def _finish_encoder(process, errors, cancel):
    """Close encoder input and wait for a bounded, cancellable finalization."""
    process.stdin.close()
    end = time.monotonic() + 10
    while process.poll() is None:
        if cancel.wait(0.1):
            raise RuntimeError("Video recording was cancelled")
        if time.monotonic() >= end:
            raise RuntimeError("ffmpeg finalization timed out")
    if process.returncode:
        errors.seek(0)
        detail = errors.read(1024).decode("utf-8", "replace").strip()
        raise RuntimeError(detail or "ffmpeg failed to create MP4")


def encode_mjpeg_h264(session, path, fps, frames):
    """Write a verified, silent MP4 to a session-owned temporary path.

    The caller supplies a paced iterable of fresh JPEG bytes and publishes
    only after this returns (duration in seconds, input frame count).
    """
    if fps <= 0 or session.duration_s <= 0:
        raise ValueError("fps and duration must be positive")
    command = _mjpeg_h264_command(path, session.duration_s, fps)
    with tempfile.TemporaryFile() as errors:
        process = subprocess.Popen(command, stdin=subprocess.PIPE, stdout=subprocess.DEVNULL,
                                   stderr=errors, bufsize=0)
        session.set_process(process)
        try:
            os.set_blocking(process.stdin.fileno(), False)
            count = 0
            for data in frames:
                _write_encoder_frame(process, data, session.cancel_event)
                count += 1
            if not count or (count == 1 and fps * session.duration_s > 1):
                raise RuntimeError("Not enough fresh RGB frames to record video")
            # Give the MJPEG demuxer a boundary to flush the last packet.
            _write_encoder_frame(process, data, session.cancel_event)
            _finish_encoder(process, errors, session.cancel_event)
        finally:
            terminate_process(process)
            session.set_process(None)
    duration = _probe_silent_h264(path, session.duration_s, fps)
    with path.open("rb+") as stream:
        os.fsync(stream.fileno())
    return duration, count


class CompletionGate:
    """Hold each async action's completion until its dispatch response is sent.

    Agent Core registers the pending action only after the MCP response carries
    its ``action_id``; a fast failure would otherwise race that response and the
    completion would be lost.  The runtime releases the gate after writing the
    response (via the plugin's ``response_sent`` hook).
    """

    def __init__(self):
        self._events = {}
        self._lock = threading.Lock()

    def open(self, action_id):
        with self._lock:
            self._events[action_id] = threading.Event()

    def release(self, action_id):
        with self._lock:
            event = self._events.pop(action_id, None)
        if event is not None:
            event.set()

    def wait(self, action_id, timeout):
        """Wait for the release; drop the entry either way so it cannot leak."""
        with self._lock:
            event = self._events.get(action_id)
        if event is None:
            return True
        released = event.wait(timeout)
        with self._lock:
            self._events.pop(action_id, None)
        return released

    def close(self, action_id):
        with self._lock:
            self._events.pop(action_id, None)


class RecordingSession:
    """The adapter's view of one admitted recording.

    The adapter reads ``duration_s`` / ``include_audio`` / ``cancelled`` and
    calls ``set_process`` / ``set_temp_output`` / ``set_final_output`` /
    ``set_state``.  Every state change
    takes the slot's lock, so :meth:`RecordingSlot.stop` can terminate the
    encoder without racing the adapter; the mutable dict it replaced had two
    unowned halves.
    """

    def __init__(self, action_id, *, lock, duration_s, include_audio):
        self.action_id = action_id
        self.started_at = datetime.now().astimezone().isoformat(timespec="seconds")
        self.duration_s = duration_s
        self.include_audio = include_audio
        self.cancel_event = threading.Event()
        self.state = "recording"
        self.finished = False
        self.thread = None
        self._lock = lock
        self._process = None
        self._temp = None
        self._final = None

    @property
    def cancelled(self):
        return self.cancel_event.is_set()

    @property
    def process(self):
        with self._lock:
            return self._process

    def set_process(self, process):
        with self._lock:
            self._process = process

    # -- output file: the session owns every name this recording created ------

    def set_temp_output(self, temp):
        """Record the hidden temp the encoder is writing; this take owns it."""
        with self._lock:
            self._temp = Path(temp)

    def set_final_output(self, final):
        """Record the published name.  Call only after this take created it.

        The final name is registered after the publish succeeds, never before:
        a publish can refuse because the name already belongs to an earlier
        recording, and that file must survive a cancelled or failed take.
        """
        with self._lock:
            self._final = Path(final)

    @property
    def output(self):
        """``(temp, final)`` paths, either of which may be None."""
        with self._lock:
            return self._temp, self._final

    def discard_output(self):
        """Remove what this recording wrote and forget the names.

        Deletes the hidden temp and, if this take published it, the final name.
        Names are forgotten as they are deleted, so a cleanup that already ran
        (in the adapter's ``finally`` and again in the slot) runs dry the second
        time and never touches a file twice.
        """
        with self._lock:
            temp, final = self._temp, self._final
            self._temp = self._final = None
        error_text = None
        for path in (temp, final):
            if path is not None:
                failure = remove_partial(path)
                if failure and error_text is None:
                    error_text = failure
        return error_text

    def forget_output(self):
        """Forget the registered names without touching the files."""
        with self._lock:
            self._temp = self._final = None

    def set_state(self, state):
        with self._lock:
            self.state = state


class AdmittedAction(str):
    """The ``action_id`` of an admitted recording, marked as an admission.

    It serializes as the plain action_id, so the reply Agent Core sees is
    unchanged.  The runtime hands every marked string in a reply back after the
    reply is written; :meth:`RecordingSlot.response_sent` releases the gate only
    for this type, and a busy or stop reply carries a plain ``str``.

    ``response_mark`` is a class attribute on purpose: an instance attribute
    would need ``__dict__``, and the runtime would serialize the object as a
    mapping of its attributes instead of as the action_id string.
    """

    __slots__ = ()
    response_mark = "recording_admitted"


class RecordingSlot:
    """At most one recording at a time, from admission to exactly one ACP event.

    The adapter passes ``run(session) -> result`` to :meth:`start`; it runs on a
    daemon thread. ``session`` owns the cancel event, the encoder process and
    every output file this recording names; the adapter mutates it only through
    its methods.

    Cancellation wins until the terminal state is committed: output that finished
    encoding after a stop is deleted and reported as RECORD_CANCELLED. The slot
    frees only after the ACP event has been sent, so a new recording can never
    overtake the previous one's terminal event.
    """

    def __init__(self, tool, *, lock=None, failure_code="RECORD_FAILED", notify=None,
                 notify_retries=2, response_timeout_s=10.0, join_timeout_s=6.0):
        # RLock: _run holds the lock while it commits the terminal state and the
        # session methods it calls re-enter.
        self.lock = lock if lock is not None else threading.RLock()
        self.last = None  # {"action_id", "status", "result"} of the latest terminal event
        self._tool = tool
        self._failure_code = failure_code
        self._notify = notify
        self._notify_retries = notify_retries
        self._gate = CompletionGate()
        self._response_timeout_s = response_timeout_s
        self._join_timeout_s = join_timeout_s
        self._active = None

    @property
    def active(self):
        """Current session, or None. Hold the slot lock to read a consistent snapshot."""
        with self.lock:
            return self._active

    def start(self, run, **fields):
        """Admit one recording; the adapter's ``run`` receives a session."""
        duration_s = fields.pop("duration_s", None)
        include_audio = fields.pop("include_audio", False)
        if fields:
            raise TypeError(f"unexpected recording fields: {sorted(fields)}")
        with self.lock:
            if self._active is not None:
                # A plain str: this reply is about the active recording, which
                # already owns an open gate; it must not release anything.
                return {**error("RECORD_IN_PROGRESS", "A video recording is already in progress"),
                        "action_id": self._active.action_id}
            action_id = f"{self._tool}_record_video_{uuid4().hex}"
            session = RecordingSession(
                action_id, lock=self.lock,
                duration_s=duration_s, include_audio=include_audio)
            self._gate.open(action_id)
            thread = threading.Thread(target=self._run, args=(run, session), daemon=True,
                                      name=f"{self._tool}_record_video")
            session.thread = thread
            self._active = session
            try:
                thread.start()
            except Exception as exc:
                # 线程没起来：释放槽位，不留一个永远“进行中”的录像。
                self._active = None
                self._gate.close(action_id)
                return error(self._failure_code, f"cannot start recording thread: {exc}")
        # Only the admission reply may release the gate; the marker rides on the
        # action_id itself so the runtime never has to strip a private key.
        return ok("queued", action_id=AdmittedAction(session.action_id))

    def response_sent(self, action_id):
        """The runtime wrote the reply carrying *action_id*; release it if admitted."""
        if isinstance(action_id, AdmittedAction):
            self._gate.release(str(action_id))

    def stop(self, *, action_id=None):
        """Cancel the running recording, terminate its encoder, wait briefly."""
        with self.lock:
            session = self._active
            if session is None or (action_id is not None and session.action_id != action_id):
                return ok("idle")
            if not session.finished:
                session.set_state("stopping")
                session.cancel_event.set()
            process = session.process
        terminate_process(process)
        thread = session.thread
        if thread is not threading.current_thread():
            thread.join(timeout=self._join_timeout_s)
        return ok("stopping" if thread.is_alive() else "idle", action_id=session.action_id)

    def _run(self, run, session):
        try:
            result = run(session)
        except Exception as exc:
            result = {"ok": False, "code": self._failure_code, "message": str(exc)}
        if not isinstance(result, dict):
            result = {"ok": False, "code": self._failure_code,
                      "message": f"recorder returned {type(result).__name__}, not a result"}
        with self.lock:
            if session.cancelled:
                # Two sources, so a cancelled take cannot leave a file behind:
                # what the session registered, and the file the adapter reports
                # in its result if it finished after the stop.
                paths = [path for path in session.output if path is not None]
                reported = result.get("file_path") if result.get("ok") else None
                if reported and reported not in {str(path) for path in paths}:
                    paths.append(Path(reported))
                failures = [text for text in (remove_partial(path) for path in paths) if text]
                result = {"ok": False, "code": "RECORD_CANCELLED",
                          "message": "Video recording was cancelled"}
                if failures:
                    result["cleanup_error"] = failures[0]
                session.forget_output()
            status = ("completed" if result.get("ok") else
                      "cancelled" if result.get("code") == "RECORD_CANCELLED" else "error")
            self.last = {"action_id": session.action_id, "status": status, "result": result}
            session.set_state(status)
            session.finished = True
        try:
            # Agent Core registers the pending action only after it receives the
            # dispatch response carrying this action_id.
            if not self._gate.wait(session.action_id, self._response_timeout_s):
                print(f"[{self._tool}] dispatch response not confirmed after "
                      f"{self._response_timeout_s:g} s; "
                      f"notifying action {session.action_id} anyway", flush=True)
            if self._notify is not None:
                self._notify(session.action_id, status, result)
            else:
                # A dropped completion holds Agent Core's x-completion barrier
                # until timeout; retry transient HTTP failures a couple of times.
                acp_notify(session.action_id, status, result, self._tool,
                           retries=self._notify_retries)
        finally:
            with self.lock:
                if self._active is session:
                    self._active = None
