"""Persistent Q5 photo/video capture using the established camera worker."""

from __future__ import annotations

from datetime import datetime
from pathlib import Path
import re
import shutil
import subprocess
import threading
import time

from q5_acp import notify as _acp_notify


CARD = "vision_capture"
_FIRST_FRAME_TIMEOUT_S = 5.0
# Sub-directory per media kind.  Fixed here so a tool argument can never point
# a listing or a deletion outside the two directories this card owns.
_MEDIA_DIRS = {"photo": "photos", "video": "videos"}
_SUFFIX_KIND = {".jpg": "photo", ".jpeg": "photo", ".png": "photo", ".mp4": "video"}
_SAFE_NAME = re.compile(r"^[^/\\]+\.(jpg|jpeg|png|mp4)$", re.IGNORECASE)
_LIST_LIMIT_MAX = 200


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
                "kind": {"type": "string", "enum": ["all", "photo", "video"], "default": "all",
                         "description": "list 时按类型过滤，默认 all"},
                "limit": {"type": "integer", "minimum": 1, "maximum": 200, "default": 50,
                          "description": "list 最多返回多少条，默认 50"},
                "name": {"type": "string",
                         "description": "delete 时填完整文件名，如 IMG_20261221_101500_123456.jpg 或 video_20261221_101500_123456.mp4"},
                "older_than_days": {"type": "integer", "minimum": 1,
                                    "description": "delete 时按天数批量清理：早于该天数的文件被删除"},
            }, "required": ["action"], "additionalProperties": False,
                "x-action-params": {
                    "start": {"params": [], "description": "检查相机 worker 是否就绪。"},
                    "capture_photo": {"params": [], "description": "拍摄并保存一张当前 RGB 照片。"},
                    "record_video": {"params": ["duration_s"], "description": "录制并保存 1–30 秒 RGB 视频，默认 5 秒。"},
                    "list": {"params": ["kind", "limit"], "description": "列出已保存的照片/视频与磁盘占用。"},
                    "delete": {"params": ["name", "older_than_days"],
                               "description": "删除指定文件，或清理早于 N 天的文件；不支持清空全部。"},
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

    def _media_dirs(self):
        return {kind: self._output_dir / sub for kind, sub in _MEDIA_DIRS.items()}

    def _usage(self):
        try:
            usage = shutil.disk_usage(self._output_dir)
        except OSError:
            # A missing output directory is normal before the first capture;
            # report null rather than failing the whole listing.
            return None
        return {"total_bytes": usage.total, "used_bytes": usage.used, "free_bytes": usage.free}

    def _list_media(self, args):
        kind = str(args.get("kind") or "all")
        if kind not in ("all", *_MEDIA_DIRS):
            return {"ok": False, "code": "INVALID_KIND",
                    "message": f"kind must be one of all/{'/'.join(_MEDIA_DIRS)}"}
        try:
            limit = int(args.get("limit") or 50)
        except (TypeError, ValueError):
            return {"ok": False, "code": "INVALID_LIMIT", "message": "limit must be an integer"}
        limit = max(1, min(_LIST_LIMIT_MAX, limit))

        dirs = {k: d for k, d in self._media_dirs().items() if kind in ("all", k)}
        files, total = [], 0
        for media_kind, directory in dirs.items():
            if not directory.is_dir():
                continue
            for path in directory.iterdir():
                if not path.is_file():
                    continue
                total += 1
                stat = path.stat()
                files.append({"name": path.name, "kind": media_kind, "bytes": stat.st_size,
                              "modified_at_ms": int(stat.st_mtime * 1000)})
        files.sort(key=lambda item: item["modified_at_ms"], reverse=True)
        return {"ok": True, "total": total, "limit": limit,
                "dirs": {k: str(d) for k, d in self._media_dirs().items()},
                "usage": self._usage(), "files": files[:limit]}

    def _recording_path(self):
        with self._recording_lock:
            active = self._active_recording
            return active.get("path") if active else None

    def _delete_media(self, args):
        name = args.get("name")
        days = args.get("older_than_days")
        if name and days is not None:
            return {"ok": False, "code": "INVALID_ARGS",
                    "message": "name 与 older_than_days 只能给一个"}
        if not name and days is None:
            return {"ok": False, "code": "INVALID_ARGS",
                    "message": "必须提供 name 或 older_than_days(>=1)；不支持清空全部"}

        dirs = self._media_dirs()
        recording = self._recording_path()

        if name:
            name = str(name)
            if not _SAFE_NAME.match(name):
                return {"ok": False, "code": "INVALID_NAME",
                        "message": "文件名不合法（不接受路径分隔符、.. 或未知扩展名）"}
            kind = _SUFFIX_KIND.get(Path(name).suffix.lower())
            if kind is None:
                return {"ok": False, "code": "INVALID_NAME", "message": "文件名不合法"}
            targets = [dirs[kind] / name]
        else:
            try:
                days = int(days)
            except (TypeError, ValueError):
                return {"ok": False, "code": "INVALID_ARGS", "message": "older_than_days must be an integer"}
            if days < 1:
                return {"ok": False, "code": "INVALID_ARGS",
                        "message": "older_than_days 必须 >= 1；不支持清空全部"}
            cutoff = time.time() - days * 86400
            targets = [path for directory in dirs.values() if directory.is_dir()
                       for path in directory.iterdir()
                       if path.is_file() and path.stat().st_mtime < cutoff]

        deleted, skipped, freed = [], [], 0
        for path in targets:
            if not path.exists():
                skipped.append({"name": path.name, "reason": "not_found"})
                continue
            resolved = path.resolve()
            if resolved.parent != path.parent.resolve():
                skipped.append({"name": path.name, "reason": "outside_media_dir"})
                continue
            if recording and str(resolved) == str(Path(recording).resolve()):
                skipped.append({"name": path.name, "reason": "recording_in_progress"})
                continue
            size = resolved.stat().st_size
            try:
                resolved.unlink()
            except OSError as exc:
                skipped.append({"name": path.name, "reason": f"unlink_failed: {exc}"})
                continue
            deleted.append(path.name)
            freed += size
        return {"ok": True, "deleted": deleted, "freed_bytes": freed, "skipped": skipped}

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
