"""Save media from the shared Panther RGB stream."""

from datetime import datetime
import os
from pathlib import Path
import re
import select
import shutil
import subprocess
import tempfile
import threading
import time
from uuid import uuid4

from common.snapshot_archive import AdmittedAction, CompletionGate


_FILENAME = re.compile(r"(?:IMG_\d{8}_\d{6}_[0-9a-f]{32}\.jpg|VID_\d{8}_\d{6}_[0-9a-f]{32}\.mp4)")
MAX_DURATION_S = 30
MAX_TOTAL_MB = 2048
MIN_FREE_MB = 1024
VIDEO_FPS = 10
ENCODE_TIMEOUT_S = 20
SAMPLE_RATE = 16000  # Mono signed 16-bit PCM from audio._pulse_command.
AUDIO_START_TIMEOUT_S = 2.0


def _error(code, message):
    return {"ok": False, "state": "error", "code": code, "message": message}


def _align_audio(pcm: bytes, first_sample: float, start: float, duration: int) -> tuple[bytes, str]:
    """Match samples to the existing fixed-rate video, on one monotonic clock."""
    offset = round((first_sample - start) * SAMPLE_RATE) * 2
    size = duration * SAMPLE_RATE * 2
    begin = max(0, offset)
    data = pcm[max(0, -offset):size - offset] if begin < size else b""
    if not data:
        return b"", "unavailable"
    status = "recorded" if begin + len(data) == size else "interrupted"
    return (bytes(begin) + data).ljust(size, b"\0"), status


class _Microphone:
    """One take owns one PulseAudio client. No ROS context or shared mic process."""

    def __init__(self, config, cancel):
        self.config = config
        self.cancel = cancel
        self.ready = threading.Event()
        self.stop = threading.Event()
        self.pcm = bytearray()
        self.first_sample: float | None = None
        self.end: float | None = None
        self.thread = threading.Thread(target=self._read, name="panther_video_audio", daemon=True)

    def start(self):
        self.thread.start()
        deadline = time.monotonic() + AUDIO_START_TIMEOUT_S
        while not self.cancel.is_set() and time.monotonic() < deadline:
            if self.ready.wait(0.05):
                return
        # Discovery may still be probing sockets. It must not open a late stream.
        self.stop.set()

    def _read(self):
        try:
            from audio import CHUNK_BYTES, _pulse_command, _pulse_user, _resolve_pulse

            pulse = _resolve_pulse(self.config, "mic", cancel=self.cancel)
            if self.stop.is_set() or self.cancel.is_set():
                return
            with subprocess.Popen(
                _pulse_command("mic", pulse["device"]), **_pulse_user(pulse),
                env=dict(os.environ, PULSE_SERVER=pulse["server"]), bufsize=0,
                stdin=subprocess.DEVNULL, stdout=subprocess.PIPE, stderr=subprocess.DEVNULL,
            ) as proc:
                try:
                    assert proc.stdout is not None
                    # Bound storage even if the camera stalls or the pipe runs too fast.
                    limit = (MAX_DURATION_S + 6) * SAMPLE_RATE * 2
                    while not self.stop.is_set() and not self.cancel.is_set() and len(self.pcm) < limit:
                        if not select.select([proc.stdout], [], [], 0.05)[0]:
                            continue
                        chunk = proc.stdout.read(CHUNK_BYTES)
                        if not chunk:
                            break
                        self.pcm.extend(chunk)
                        if self.first_sample is None and len(self.pcm) >= 2:
                            self.first_sample = time.monotonic() - len(self.pcm) / (2 * SAMPLE_RATE)
                            self.ready.set()
                        if self.end is not None and self.first_sample is not None:
                            if self.first_sample + len(self.pcm) / (2 * SAMPLE_RATE) >= self.end:
                                break
                finally:
                    if proc.poll() is None:
                        proc.terminate()
                        try:
                            proc.wait(timeout=0.5)
                        except subprocess.TimeoutExpired:
                            proc.kill()
        except (OSError, RuntimeError, ValueError, subprocess.SubprocessError) as exc:
            # Missing device, unavailable server or broken pipe: preserve usable PCM.
            print(f"[vision_capture] microphone unavailable: {exc}", flush=True)
        finally:
            self.ready.set()

    def close(self):
        self.stop.set()
        self.thread.join(timeout=1.0)

    def finish(self, start, duration):
        if self.first_sample is None or self.stop.is_set():
            return b"", "unavailable"
        # The last JPEG is due at duration - 0.1 s. Drain the final PCM block too.
        self.thread.join(timeout=max(0.0, start + duration + 0.2 - time.monotonic()))
        pcm = bytes(self.pcm[:len(self.pcm) // 2 * 2])
        return _align_audio(pcm, self.first_sample, start, duration)


class VisionCapture:
    def __init__(self, camera, config, notify):
        self._camera = camera
        self.mic_config: dict | None = None
        self._gate = CompletionGate()
        self._notify = notify
        self._directory = Path(config.get("output_dir", "/opt/phanthy-motus/data/vision_capture/panther"))
        # The data mount is shared with the rest of the robot; saved media must
        # not be able to fill it.
        self._max_total = float(config.get("max_total_mb", MAX_TOTAL_MB)) * 1024 * 1024
        self._min_free = float(config.get("min_free_mb", MIN_FREE_MB)) * 1024 * 1024
        self._lock = threading.Lock()
        self._closed = False
        self._photo_active = False
        self._recording = None

    def _path(self, name):
        return self._directory / ("photos" if name.endswith(".jpg") else "videos") / name

    def _saved(self):
        """(mtime, entry) for every saved photo and video."""
        files = []
        for directory in (self._directory / "photos", self._directory / "videos"):
            if not directory.is_dir() or directory.is_symlink():
                continue
            for path in directory.iterdir():
                if not _FILENAME.fullmatch(path.name) or path != self._path(path.name):
                    continue
                try:
                    if not path.is_file() or path.is_symlink():
                        continue
                    stat = path.stat()
                except FileNotFoundError:
                    continue
                files.append((stat.st_mtime, {"filename": path.name, "file_path": str(path),
                                             "size_bytes": stat.st_size}))
        return files

    def _list(self):
        files = self._saved()
        files.sort(key=lambda item: item[0], reverse=True)
        return {"ok": True, "state": "listed", "files": [item[1] for item in files[:100]],
                "total": len(files)}

    def _storage_problem(self):
        used = sum(entry["size_bytes"] for _, entry in self._saved())
        if used >= self._max_total:
            return _error("STORAGE_FULL", f"saved media use {used / 1048576:.0f} MB, the limit is "
                          f"{self._max_total / 1048576:.0f} MB; delete files returned by list first")
        probe = self._directory if self._directory.exists() else self._directory.parent
        while not probe.exists() and probe != probe.parent:
            probe = probe.parent
        free = shutil.disk_usage(probe).free
        if free < self._min_free:
            return _error("STORAGE_FULL", f"only {free / 1048576:.0f} MB free on the data mount, "
                          f"{self._min_free / 1048576:.0f} MB must stay free")
        return None

    def _delete(self, name):
        if not isinstance(name, str) or not _FILENAME.fullmatch(name):
            return _error("INVALID_ARGUMENT", "use a photo or video filename returned by list")
        path = self._path(name)
        if path.parent.is_symlink() or path.is_symlink() or not path.is_file():
            return _error("NOT_FOUND", f"media file not found: {name}")
        try:
            path.unlink()
        except FileNotFoundError:
            return _error("NOT_FOUND", f"media file not found: {name}")
        return {"ok": True, "state": "deleted", "filename": name}

    def _photo(self):
        with self._lock:
            if self._closed:
                return _error("SHUTTING_DOWN", "media capture is shutting down")
            if self._photo_active or self._recording:
                return _error("RESOURCE_BUSY", "another media capture is in progress")
            self._photo_active = True
        try:
            problem = self._storage_problem()
            if problem:
                return problem
            payload = self._camera.capture_jpeg(timeout_s=3.0)
            when = datetime.now().astimezone()
            path = self._path(f"IMG_{when:%Y%m%d_%H%M%S}_{uuid4().hex}.jpg")
            path.parent.mkdir(parents=True, exist_ok=True)
            with tempfile.TemporaryDirectory(prefix=".capture-", dir=path.parent) as work:
                partial = Path(work) / "frame.jpg"
                partial.write_bytes(payload["data"])
                partial.replace(path)
            return {"ok": True, "state": "completed", "media_type": "photo",
                    "file_path": str(path), "filename": path.name,
                    "captured_at": when.isoformat(timespec="seconds"),
                    "frame_id": payload["frame_id"], "stamp": payload["stamp"]}
        except Exception as exc:
            return _error("CAPTURE_FAILED", self._camera._bounded_error(exc))
        finally:
            with self._lock:
                self._photo_active = False

    def response_sent(self, action_id):
        if isinstance(action_id, AdmittedAction):
            self._gate.release(str(action_id))

    def _start_video(self, duration, include_audio):
        if not isinstance(include_audio, bool):
            return _error("INVALID_AUDIO_OPTION", "include_audio must be a boolean")
        if isinstance(duration, bool) or not isinstance(duration, int) or not 1 <= duration <= MAX_DURATION_S:
            return _error("INVALID_ARGUMENT", f"duration_s must be an integer from 1 to {MAX_DURATION_S}")
        encoder = shutil.which("ffmpeg")
        if encoder is None:
            return _error("ENCODER_UNAVAILABLE", "ffmpeg is not installed")
        if not self._camera.rgb_available():
            return _error("CAPTURE_FAILED", "no RGB camera publisher; start camera_color first")
        problem = self._storage_problem()
        if problem:
            return problem
        # Name the file now: a completed ACP result reaches the model without
        # its fields, so the caller has to learn the filename from this reply.
        path = self._path(f"VID_{datetime.now():%Y%m%d_%H%M%S}_{uuid4().hex}.mp4")
        with self._lock:
            if self._closed:
                return _error("SHUTTING_DOWN", "media capture is shutting down")
            if self._photo_active or self._recording:
                return _error("RESOURCE_BUSY", "another media capture is in progress")
            action_id = f"panther_video_{uuid4().hex}"
            cancel = threading.Event()
            worker = threading.Thread(target=self._run_video,
                                      args=(encoder, duration, action_id, cancel, path, include_audio),
                                      name="panther_video", daemon=True)
            self._gate.open(action_id)
            self._recording = (action_id, cancel, worker)
            try:
                worker.start()
            except Exception:
                self._gate.close(action_id)
                self._recording = None
                raise
        return {"ok": True, "state": "recording", "action_id": AdmittedAction(action_id),
                "duration_s": duration, "audio_requested": include_audio,
                "filename": path.name, "file_path": str(path)}

    @staticmethod
    def _encode(encoder, source, target, cancel, pcm):
        command = [encoder, "-nostdin", "-loglevel", "error", "-f", "mjpeg", "-framerate", str(VIDEO_FPS),
                   "-i", str(source)]
        if pcm:
            audio = source.with_name("audio.raw")
            audio.write_bytes(pcm)
            command += ["-f", "s16le", "-ar", str(SAMPLE_RATE), "-ac", "1", "-i", str(audio),
                        "-c:a", "aac", "-b:a", "64k"]
        else:
            command.append("-an")
        command += ["-vf", "pad=ceil(iw/2)*2:ceil(ih/2)*2",
                   "-c:v", "libx264", "-preset", "ultrafast", "-threads", "2", "-pix_fmt", "yuv420p",
                   "-movflags", "+faststart", str(target)]
        with subprocess.Popen(command, stdout=subprocess.DEVNULL, stderr=subprocess.PIPE) as process:
            deadline = time.monotonic() + ENCODE_TIMEOUT_S
            try:
                while not cancel.is_set():
                    try:
                        _, err = process.communicate(timeout=0.2)
                    except subprocess.TimeoutExpired:
                        if time.monotonic() >= deadline:
                            raise TimeoutError("video encoding timed out")
                        continue
                    if process.returncode:
                        raise RuntimeError(err.decode(errors="replace")[-240:])
                    return
            finally:
                if process.poll() is None:
                    process.kill()
                    process.communicate()

    def _collect(self, source, duration, cancel, include_audio):
        mic = None
        if include_audio and self.mic_config:
            mic = _Microphone(self.mic_config, cancel)
            mic.start()
        try:
            if cancel.is_set():
                # The take is cancelled; _run_video discards audio_status with it.
                return b"", ""
            with source.open("wb") as output:
                first = self._camera.capture_jpeg(timeout_s=3.0)
                start = time.monotonic()
                if mic is not None:
                    mic.end = start + duration
                output.write(first["data"])
                for index in range(1, duration * VIDEO_FPS):
                    if cancel.wait(max(0.0, start + index / VIDEO_FPS - time.monotonic())):
                        break
                    if time.monotonic() > start + duration + 2.0:
                        raise TimeoutError("RGB frames arrived too slowly to record")
                    output.write(self._camera.capture_jpeg(timeout_s=0.75)["data"])
            if mic is not None and not cancel.is_set():
                return mic.finish(start, duration)
            return b"", "unavailable" if include_audio else "disabled"
        finally:
            if mic is not None:
                mic.close()

    def _run_video(self, encoder, duration, action_id, cancel, path, include_audio):
        status, result = "cancelled", {"ok": False, "state": "cancelled"}
        try:
            path.parent.mkdir(parents=True, exist_ok=True)
            with tempfile.TemporaryDirectory(prefix=".record-", dir=path.parent) as work:
                source, target = Path(work) / "frames.mjpeg", Path(work) / "video.mp4"
                pcm, audio_status = self._collect(source, duration, cancel, include_audio)
                if not cancel.is_set():
                    self._encode(encoder, source, target, cancel, pcm)
                with self._lock:
                    if not cancel.is_set():
                        if not target.is_file() or not target.stat().st_size:
                            raise RuntimeError("encoder did not produce a video")
                        target.replace(path)
                        status = "completed"
                        result = {"ok": True, "state": status, "media_type": "video", "duration_s": duration,
                                  "audio_requested": include_audio, "include_audio": bool(pcm),
                                  "audio_status": audio_status, "video_timing": "nominal_10fps",
                                  "file_path": str(path), "filename": path.name}
        except Exception as exc:
            if status != "completed" and not cancel.is_set():
                status, result = "error", _error("RECORD_FAILED", self._camera._bounded_error(exc))
        finally:
            try:
                if not self._gate.wait(action_id, timeout=5.0):
                    print(f"[vision_capture] dispatch response timeout for {action_id}", flush=True)
                self._notify(action_id, status, result, "vision_capture")
            finally:
                # Hold the slot until the ACP event is out, so the next take's
                # terminal event can never overtake this one's.
                with self._lock:
                    if self._recording and self._recording[0] == action_id:
                        self._recording = None

    def stop(self):
        with self._lock:
            if self._recording:
                self._recording[1].set()
                return {"state": "stopping", "action_id": self._recording[0]}
        return {"state": "idle"}

    def close(self):
        with self._lock:
            self._closed = True
            recording = self._recording
            if recording:
                recording[1].set()
        if recording:
            recording[2].join(timeout=4.0)

    def dispatch(self, args):
        action = args.get("action", "info")
        try:
            if action in ("start", "info"):
                available = self._camera.rgb_available()
                with self._lock:
                    recording = self._recording[0] if self._recording else None
                status = {"camera_available": available, "audio_available": bool(self.mic_config),
                          "action_id": recording,
                          "source_topic": self._camera.COLOR_TOPIC,
                          "photos_dir": str(self._directory / "photos"),
                          "videos_dir": str(self._directory / "videos")}
                if action == "start":
                    # Actuator lifecycle marker: the card is ready even before the
                    # RGB source runs; a capture reports the missing source itself.
                    return {"state": "ready", **status}
                return {"state": "recording" if recording else "ready" if available else "waiting_for_camera",
                        **status}
            if action == "capture_photo":
                return self._photo()
            if action == "record_video":
                return self._start_video(args.get("duration_s", 5), args.get("include_audio", False))
            if action == "stop":
                return self.stop()
            if action == "list":
                return self._list()
            if action == "delete":
                return self._delete(args.get("name"))
            return _error("INVALID_ARGUMENT", f"unsupported vision_capture action: {action}")
        except OSError as exc:
            return _error("MEDIA_IO_FAILED", self._camera._bounded_error(exc))
