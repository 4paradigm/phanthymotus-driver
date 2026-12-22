"""Persistent Q5 photo/video capture using the established camera worker."""

from __future__ import annotations

from datetime import datetime
from pathlib import Path
import subprocess
import threading
import time

from common import snapshot_archive as sa
from q5_acp import notify as _acp_notify


CARD = "vision_capture"
_FIRST_FRAME_TIMEOUT_S = 5.0
# Newest N entries only: the card surfaces a path and a channel path per
# file, so an archive captured over weeks must not flood the model context.
_LIST_LIMIT = 200


class Plugin:
    def __init__(self, plugin_config, namespace, executor, client):
        del namespace, executor
        self._worker = getattr(client, "camera_worker", None)
        self._output_dir = Path(str(plugin_config.get(
            "output_dir", "/opt/phanthy-motus/data/vision_capture"))).expanduser()
        self._fps = max(1, min(15, int(plugin_config.get("fps", 15))))
        self._max_duration_s = max(1, min(30, int(plugin_config.get("max_duration_s", 30))))
        self._recording_lock = threading.Lock()
        self._active_recording = None

    def get_tool(self):
        return {
            "name": CARD, "type": "actuator", "multiInstance": False,
            "description": ("Capture a Q5 RGB photo or record a video (1–30 seconds) to persistent storage; "
                            "list or delete what is already stored."),
            "inputSchema": {"type": "object", "properties": {
                "action": {"type": "string",
                           "enum": ["start", "capture_photo", "record_video", "list", "delete", "info", "stop"]},
                "duration_s": {"type": "integer", "minimum": 1, "maximum": 30, "default": 5,
                               "description": "默认值为5秒（可填写1–30秒）"},
                "name": {"type": "string",
                         "description": "delete 时填完整文件名，如 IMG_20261221_101500_123456.jpg 或 video_20261221_101500_123456.mp4"},
            }, "required": ["action"], "additionalProperties": False,
                "x-action-params": {
                    "start": {"params": [], "description": "检查相机 worker 是否就绪。"},
                    "capture_photo": {"params": [], "description": "拍摄并保存一张当前 RGB 照片。"},
                    "record_video": {"params": ["duration_s"], "description": "录制并保存 1–30 秒 RGB 视频，默认 5 秒。"},
                    "list": {"params": [], "description": "列出已保存的照片和视频，新的在前；每项带 path 与 channel_reply_path。"},
                    "delete": {"params": ["name"], "description": "按完整文件名删除照片或视频。"},
                    "info": {"params": [], "description": "查看保存目录与相机状态。"},
                    "stop": {"params": [], "description": "停止卡片。"},
                },
                "x-completion": {
                    "actions": ["record_video"],
                    "timeout": self._max_duration_s + 15,
                }},
        }

    def get_tools(self):
        return [self.get_tool()]

    def start(self):
        return {"state": "ready" if self._camera_ready() else "error"}

    def stop(self):
        # ``Q5Bundle.stop_all`` calls this during SIGTERM/redeploy.  Completing
        # the ACP action here prevents Agent Core from retaining a pending
        # recording while the daemon thread and its encoder are torn down.
        return self._stop_recording()

    def _camera_ready(self):
        return self._worker is not None and bool(getattr(self._worker, "_running", False))

    def _info(self):
        frame = None
        if self._camera_ready():
            try:
                frame, _ = self._frame(timeout_s=0)
            except RuntimeError:
                pass
        timestamp_ms = (frame or {}).get("timestamp_ms", 0)
        age = round(max(0.0, time.time() - timestamp_ms / 1000), 2) if timestamp_ms else None
        with self._recording_lock:
            active = dict(self._active_recording) if self._active_recording else None
        if active:
            active.pop("cancel_event", None)
            active.pop("thread", None)
        return {"ok": self._camera_ready(), "output_dir": str(self._output_dir),
                "photos_dir": str(self._output_dir / "photos"),
                "videos_dir": str(self._output_dir / "videos"), "fps": self._fps,
                "max_duration_s": self._max_duration_s, "latest_frame_age_s": age,
                "source": "q5_camera_worker", "active_recording": active}

    def _recording_path(self):
        with self._recording_lock:
            active = self._active_recording
            return active.get("path") if active else None

    def _list_media(self, args):
        # Delegate to the shared archive so this card keeps one shape with the
        # other vision_capture cards: filename, path, channel_reply_path, size,
        # mime.  Only channel_reply_path is openable from Agent Core, which
        # mounts the data directory at /work/resource.
        del args
        result = sa.list_all(self._output_dir, limit=_LIST_LIMIT)
        # A recording is written straight to its final name, so it would
        # otherwise be listed as a normal entry while still incomplete; a
        # caller could then try to open or delete half a file.
        recording = self._recording_path()
        if recording and result.get("ok"):
            active = Path(recording).name
            result["files"] = [f for f in result.get("files", []) if f.get("filename") != active]
        return result

    def _delete_media(self, args):
        name = args.get("name")
        recording = self._recording_path()
        if recording and isinstance(name, str) and Path(name).name == Path(recording).name:
            return sa.error("RESOURCE_BUSY", f"media file is being written: {name}")
        return sa.delete_by_ext(self._output_dir, name)

    def _frame(self, after_sequence=None, timeout_s=_FIRST_FRAME_TIMEOUT_S):
        if not self._camera_ready():
            raise RuntimeError("Q5 camera worker is unavailable")
        frame, sequence = self._worker.wait_for_frame("rgb", after_sequence, timeout_s)
        if not isinstance(frame, dict) or not frame.get("data"):
            raise RuntimeError("No RGB frame has arrived yet")
        timestamp_ms = frame.get("timestamp_ms", 0)
        if timestamp_ms and time.time() - timestamp_ms / 1000 > 3.0:
            frame, sequence = self._worker.wait_for_frame("rgb", sequence, timeout_s)
            if not isinstance(frame, dict) or not frame.get("data"):
                raise RuntimeError("No fresh RGB frame has arrived yet")
        return frame, sequence

    def _capture_photo(self, args):
        try:
            frame, _ = self._frame()
            directory = self._output_dir / "photos"
            directory.mkdir(parents=True, exist_ok=True)
            stamp = datetime.now().strftime("%Y%m%d_%H%M%S_%f")
            path = directory / f"IMG_{stamp}.jpg"
            path.write_bytes(frame["data"])
            return {"ok": True, "media_type": "photo", "file_path": str(path),
                    "captured_at": datetime.now().isoformat(timespec="seconds"),
                    "frame_age_s": round(max(0.0, time.time() - frame.get("timestamp_ms", 0) / 1000), 2)}
        except Exception as exc:
            return {"ok": False, "code": "CAPTURE_FAILED", "message": str(exc)}

    @staticmethod
    def _cancelled_result():
        return {"ok": False, "code": "RECORD_CANCELLED",
                "message": "Video recording was cancelled"}

    def _set_recording_value(self, active, key, value):
        if active is None:
            return
        with self._recording_lock:
            if self._active_recording is active:
                active[key] = value

    def _finish_recording(self, active, status, result):
        """Send one ACP terminal event and release the active-recording slot."""
        with self._recording_lock:
            if active.get("finished"):
                return False
            active["finished"] = True
            if self._active_recording is active:
                self._active_recording = None
            action_id = active["action_id"]
        _acp_notify(action_id, status, result, CARD)
        return True

    @staticmethod
    def _terminate_encoder(process):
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

    def _record_video(self, requested, cancel_event, active=None):
        process = None
        path = None
        completed = False
        try:
            _, sequence = self._frame()
            if cancel_event.is_set():
                return self._cancelled_result()
            directory = self._output_dir / "videos"
            directory.mkdir(parents=True, exist_ok=True)
            stamp = datetime.now().strftime("%Y%m%d_%H%M%S_%f")
            path = directory / f"video_{stamp}.mp4"
            self._set_recording_value(active, "path", str(path))
            process = subprocess.Popen([
                "ffmpeg", "-y", "-loglevel", "error", "-f", "mjpeg", "-r", str(self._fps), "-i", "-",
                "-an", "-c:v", "libx264", "-pix_fmt", "yuv420p", str(path),
            ], stdin=subprocess.PIPE, stderr=subprocess.PIPE)
            self._set_recording_value(active, "process", process)
            if cancel_event.is_set():
                return self._cancelled_result()
            frames, deadline = 0, time.monotonic() + requested
            while time.monotonic() < deadline and not cancel_event.is_set():
                # Require a later worker sequence for every encoded frame.  A
                # cache read without this sequence would encode the same JPEG
                # repeatedly when the camera has not published in this tick.
                tick = time.monotonic()
                frame, sequence = self._frame(
                    after_sequence=sequence,
                    timeout_s=max(0.25, 2.0 / self._fps),
                )
                process.stdin.write(frame["data"])
                frames += 1
                time.sleep(min(max(0.0, 1.0 / self._fps - (time.monotonic() - tick)),
                               max(0.0, deadline - time.monotonic())))
            process.stdin.close()
            stderr = process.stderr.read().decode("utf-8", "replace")
            if process.wait(timeout=10) != 0 or not path.exists():
                raise RuntimeError(stderr.strip() or "ffmpeg failed to create MP4")
            if cancel_event.is_set():
                return self._cancelled_result()
            completed = True
            return {"ok": True, "media_type": "video", "file_path": str(path),
                    "recorded_duration_s": requested, "frames": frames,
                    "captured_at": datetime.now().isoformat(timespec="seconds")}
        except Exception as exc:
            if cancel_event.is_set():
                return self._cancelled_result()
            return {"ok": False, "code": "RECORD_FAILED", "message": str(exc)}
        finally:
            if process is not None:
                try:
                    if process.stdin and not process.stdin.closed:
                        process.stdin.close()
                except Exception:
                    pass
                try:
                    if process.poll() is None:
                        process.kill()
                        process.wait(timeout=2)
                except Exception:
                    pass
            self._set_recording_value(active, "process", None)
            if not completed and path is not None:
                try:
                    path.unlink(missing_ok=True)
                except Exception:
                    pass

    def _record_video_async(self, active, requested):
        result = self._record_video(requested, active["cancel_event"], active)
        if result.get("ok"):
            status = "completed"
        elif result.get("code") == "RECORD_CANCELLED":
            status = "cancelled"
        else:
            status = "error"
        self._finish_recording(active, status, result)

    def _start_video_recording(self, args):
        try:
            requested = int(args.get("duration_s", 5))
        except (TypeError, ValueError):
            return {"ok": False, "code": "INVALID_DURATION", "message": "duration_s must be an integer"}
        if not 1 <= requested <= self._max_duration_s:
            return {"ok": False, "code": "INVALID_DURATION", "message": f"duration_s must be between 1 and {self._max_duration_s}"}
        if not self._camera_ready():
            return {"ok": False, "code": "RECORD_FAILED", "message": "Q5 camera worker is unavailable"}
        with self._recording_lock:
            if self._active_recording:
                return {"ok": False, "code": "RECORD_IN_PROGRESS", "message": "A video recording is already in progress",
                        "action_id": self._active_recording["action_id"]}
            action_id = f"vision_capture_record_video_{int(time.time() * 1000)}"
            cancel_event = threading.Event()
            active = {"action_id": action_id, "state": "recording", "duration_s": requested,
                      "started_at": datetime.now().isoformat(timespec="seconds"),
                      "cancel_event": cancel_event, "process": None, "path": None,
                      "finished": False}
            thread = threading.Thread(target=self._record_video_async,
                                      args=(active, requested), daemon=True,
                                      name="q5_vision_capture_record_video")
            active["thread"] = thread
            self._active_recording = active
            thread.start()
        return {"ok": True, "state": "queued", "action_id": action_id, "media_type": "video",
                "requested_duration_s": requested, "message": "Video recording started; completion will be reported asynchronously."}

    def _stop_recording(self):
        with self._recording_lock:
            active = self._active_recording
            if not active:
                return {"state": "idle", "message": "No video recording is in progress"}
            active["cancel_event"].set()
            process = active.get("process")
            partial_path = active.get("path")
        self._terminate_encoder(process)
        if partial_path:
            try:
                Path(partial_path).unlink(missing_ok=True)
            except Exception:
                pass
        result = self._cancelled_result()
        self._finish_recording(active, "cancelled", result)
        return {"ok": True, "state": "idle", "action_id": active["action_id"],
                "message": "Video recording cancelled"}

    def dispatch(self, action, args):
        if action == "start":
            return {"state": "ready" if self._camera_ready() else "error",
                    "message": "" if self._camera_ready() else "Q5 camera worker is unavailable"}
        if action == "info":
            return self._info()
        if action == "capture_photo":
            return self._capture_photo(args)
        if action == "record_video":
            return self._start_video_recording(args)
        if action == "list":
            return self._list_media(args)
        if action == "delete":
            return self._delete_media(args)
        if action == "stop":
            return self._stop_recording()
        return None


def make_plugin(plugin_config, namespace, executor, client):
    return Plugin(plugin_config, namespace, executor, client)
