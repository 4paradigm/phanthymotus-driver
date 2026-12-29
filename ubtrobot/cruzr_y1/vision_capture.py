"""JPEG photos and silent H.264 clips from Y1 head and wrist RGB streams."""

import os
import shutil
import socket
import subprocess
import tempfile
import threading
import time
from contextlib import contextmanager
from datetime import datetime, timezone
from pathlib import Path

from factory_ros import FACTORY_MAX_AGE_S, RECORD_FPS

from common import snapshot_archive as archive
from common.ffmpeg import ffmpeg_executable
from common.vendor_runtime import action_schema, tool

CAMERAS = {"head": "Head", "left_wrist": "Left Wrist", "right_wrist": "Right Wrist"}
FIRST_FRAME_S = 3
COLD_FIRST_FRAME_S = 5  # Temporary streams also wait for reader RPC and rosbridge subscription.
PREVIEW_FPS = 6
# Engineering limits, not measured Jetson throughput. Don't let scheduling
# drift exceed the shortest supported clip (one second) in either mode.
MAX_ENCODE_LAG_S = {PREVIEW_FPS: 1.0, RECORD_FPS: 1.0}
ENCODER_WRITE_TIMEOUT_S = 1.0  # Bound a single blocked send, as on Kuavo.
MAX_DURATION_S = 30
DEFAULT_DURATION_S = 5
ACTIONS = {
    "capture_photo": (["camera", "image_name"], "按需获取所选 RGB 相机的新帧，保存 JPEG。"),
    "record_video": (["camera", "duration_s"], "后台录制无声 MP4，单卡目标 30 fps，复用预览时为 6 fps。"),
    "list": ([], "按时间倒序列出本卡保存的照片和录像。"),
    "delete": (["name"], "按完整文件名删除一份存档。"),
    "cancel": ([], "取消当前录像并清理临时文件。"),
    "info": ([], "查看可用的 RGB 流、录制状态和最近一次拍摄结果。"),
    "start": ([], "启用拍摄卡，拍摄时按需取流。"),
    "stop": ([], "停止拍摄，保留相机预览。"),
}


class _Source:
    """One selected producer for the whole take, even if the canvas is reconfigured."""

    def __init__(self, camera, node, cancel, cameras, *, cold_start=False):
        self.cameras = cameras
        self.camera = camera
        self.node = node
        self.cancel = cancel
        self.requested = time.monotonic()
        self.deadline = self.requested + (COLD_FIRST_FRAME_S if cold_start else FIRST_FRAME_S)

    @contextmanager
    def connected(self, *, recording=False):
        # Pin an existing preview at dispatch. Cold start only after filename
        # checks or recording admission. Never stop somebody else's preview.
        if self.cancel.is_set():
            raise archive.FrameUnavailable("拍摄已停止")
        if self.node is not None:
            yield self
        else:
            with self.cameras.temporary_rgb(self.camera, recording=recording) as node:
                yield _Source(self.camera, node, self.cancel, self.cameras, cold_start=True)

    def latest(self, after=None, timeout=0):
        running, frame = self.node.latest_rgb(after, timeout)
        if not running:
            raise archive.FrameUnavailable(f"{self.camera} 彩色流已停止")
        return frame

    def take_frame(self):
        with self.connected() as source:
            return archive.Frame(source.wait_new()[1], None)  # Driver receipt, not exposure.

    def wait_new(self):
        while not self.cancel.is_set() and time.monotonic() < self.deadline:
            frame = self.latest()
            if frame and frame[0] > self.requested and time.monotonic() - frame[0] <= FACTORY_MAX_AGE_S:
                return frame
            self.cancel.wait(0.02)
        if self.cancel.is_set():
            raise archive.FrameUnavailable("拍摄已停止")
        raise archive.FrameUnavailable(f"{self.camera} 未收到新的 RGB 帧，请检查相机连接后重试")


class VisionCapture:
    NAME = "vision_capture"

    def __init__(self, cameras, root="/opt/phanthy-motus/data/vision_capture"):
        self.cameras = cameras
        self.root = Path(root)
        self.output = self.root / "cruzr_y1"
        self.encoder = ffmpeg_executable()
        self.slot = archive.RecordingSlot(self.NAME)
        self._lifecycle = threading.Lock()
        self._photo = threading.Lock()
        self._stopped = threading.Event()
        self._stopped.set()
        self._recording = None
        self._last_capture = None

    def get_tool(self):
        schema = action_schema(ACTIONS, {
            "camera": {"type": "string", "title": "Camera", "enum": list(CAMERAS), "default": "head",
                       "oneOf": [{"const": key, "title": label} for key, label in CAMERAS.items()],
                       "description": "RGB source. No camera card required."},
            "duration_s": {"type": "integer", "title": "Duration (s)", "minimum": 1, "maximum": MAX_DURATION_S,
                           "default": DEFAULT_DURATION_S, "description": "录像时长，1 至 30 秒。"},
            "image_name": {"type": "string", "title": "Image Name", "description": "可选照片名，1–100 个英文字母、数字、下划线或连字符，首字符为字母或数字，不含扩展名。留空自动生成。"},
            "name": {"type": "string", "title": "File Name", "description": "list 返回的完整文件名，包含 .jpg 或 .mp4。"},
        })
        labels = {"capture_photo": "Capture Photo", "record_video": "Record Video", "list": "List Files",
                  "delete": "Delete File", "cancel": "Cancel Recording", "info": "Info",
                  "start": "Start", "stop": "Stop"}
        schema["properties"]["action"]["oneOf"] = [{"const": key, "title": labels[key]} for key in ACTIONS]
        schema["x-action-params"]["delete"]["required"] = ["name"]
        schema.update({
            "additionalProperties": False, "x-resource": self.NAME,
            "x-hooks": {"on_interrupt_vision_capture": {"action": "cancel"}},
            "x-completion": {"actions": ["record_video"], "background": True,
                             "timeout": MAX_DURATION_S + 45, "grace": 45},
        })
        return tool(self.NAME, "actuator", "Y1 头部和双腕 RGB 拍照、无声录像与存档管理。", schema)

    def start(self):
        with self._lifecycle:
            self._stopped.clear()
            return {"state": "ready"}

    def stop(self):
        with self._lifecycle:
            self._stopped.set()
            result = self._cancel()
            # A photo waiting for its next frame wakes on _stopped.
            with self._photo:
                return result

    def _cancel(self):
        result = self.slot.stop()
        if result["state"] == "stopping":
            # The terminal callback may still be in transit after output closed.
            with self.slot.lock:
                last = self.slot.last
                if not last or last["action_id"] != result["action_id"]:
                    return archive.error("STOP_PENDING", "录像仍在收尾，请稍后重试停止")
                return archive.ok("idle", completion_pending=True)
        return archive.ok("idle")

    def response_sent(self, action_id):
        self.slot.response_sent(action_id)

    def _info(self):
        sources = {}
        for key in CAMERAS:
            node = self.cameras.rgb_source(key)
            running, frame = node.latest_rgb() if node else (False, None)
            sources[key] = {"running": running, "receive_age_s": (
                round(time.monotonic() - frame[0], 3) if running and frame else None)}
        with self.slot.lock:
            last = self.slot.last
            active = self.slot.active_action_id
            recording = self._recording if active and not (last and last["action_id"] == active) else None
            return archive.ok("idle" if self._stopped.is_set() else "ready", cameras=sources,
                              encoder_available=bool(self.encoder), output_dir=str(self.output),
                              active_recording=recording, last_recording=last, last_capture=self._last_capture)

    def _channel_path(self, path):
        return archive.build_channel_path(path, self.root)

    def _directory_error(self, *folders):
        for path in (self.root, self.output, *(self.output / name for name in folders)):
            if path.is_symlink():
                return archive.error("STORAGE_ERROR", f"存档目录 {path.name} 不能是符号链接")
        return None

    def dispatch(self, action, args):
        if not isinstance(action, str) or action not in ACTIONS:
            return archive.error("UNKNOWN_ACTION", "不支持此拍摄操作")
        if action == "start":
            return self.start()
        if action == "stop":
            return self.stop()
        if action == "info":
            return self._info()
        if action == "cancel":
            with self._lifecycle:
                return self._cancel()
        if self._stopped.is_set():
            return archive.error("STOPPED", "请先启动 vision_capture")
        args = args or {}
        try:
            if error := self._directory_error("photos", "videos"):
                return error
            if action == "list":
                files = [f for f in archive.list_all(self.output)["files"] if not Path(f["path"]).is_symlink()]
                # Canvas hides info. Surface measured cadence for the matching
                # last clip without writing sidecars or guessing from MP4 headers.
                with self.slot.lock:
                    last = (self.slot.last or {}).get("result", {})
                for item in files:
                    item["channel_reply_path"] = self._channel_path(item["path"])
                    if last.get("ok") and item["filename"] == last.get("filename"):
                        item.update({k: last[k] for k in ("fps", "source_fps", "source_frames", "repeated_frames")})
                return archive.ok("listed", files=files)
            if action == "delete":
                return archive.delete_by_ext(self.output, args.get("name"))
            key = args.get("camera", "head")
            if not isinstance(key, str) or key not in CAMERAS:
                return archive.error("INVALID_CAMERA", "请选择 head、left_wrist 或 right_wrist")
            node = self.cameras.rgb_source(key)
            if action == "capture_photo":
                return self._capture(key, node, args.get("image_name"))
            if action == "record_video":
                return self._admit(key, node, args.get("duration_s", DEFAULT_DURATION_S))
            return archive.error("UNKNOWN_ACTION", "不支持此拍摄操作")
        except OSError as exc:
            return archive.error("STORAGE_ERROR", str(exc))

    def _capture(self, key, node, name):
        if name is not None and not isinstance(name, str):
            return archive.error("INVALID_ARGUMENT", "照片名必须为字符串")
        if not self._photo.acquire(blocking=False):
            return archive.error("CAPTURE_IN_PROGRESS", "请等待上一张照片保存完成")
        try:
            if self._stopped.is_set():
                return archive.error("STOPPED", "拍摄已停止")
            source = _Source(key, node, self._stopped, self.cameras)
            result = archive.save_photo(source, self.output, name, auto_prefix=key)
            result["camera"] = key
            if result["ok"]:
                result["channel_reply_path"] = self._channel_path(result["file_path"])
            self._last_capture = result.copy()
            return result
        finally:
            self._photo.release()

    def _admit(self, key, node, duration):
        if type(duration) is not int or not 1 <= duration <= MAX_DURATION_S:
            return archive.error("INVALID_DURATION", "duration_s 须为 1 至 30 的整数")
        if not self.encoder:
            return archive.error("ENCODER_UNAVAILABLE", "录像需要 FFmpeg")
        with self._lifecycle, self.slot.lock:
            if self._stopped.is_set():
                return archive.error("STOPPED", "拍摄已停止")
            fps = PREVIEW_FPS if node is not None else RECORD_FPS
            reply = self.slot.start(lambda s: self._record(s, key, node, fps), duration_s=duration)
            if not reply["ok"]:
                reply.pop("action_id", None)
                return reply
            self._recording = {"camera": key, "duration_s": duration, "action_id": str(reply["action_id"]),
                               "target_fps": fps}
            return {**reply, "camera": key, "media_type": "video", "expected_duration_s": duration,
                    "target_fps": fps}

    def _record(self, session, key, node, fps):
        # The destination may have changed since dispatch admitted the worker.
        if error := self._directory_error("videos"):
            return error
        directory = self.output / "videos"
        directory.mkdir(parents=True, exist_ok=True)
        if shutil.disk_usage(directory).free < 64 * 1024**2:
            return archive.error("INSUFFICIENT_STORAGE", "录像需要至少 64 MiB 可用空间")
        stamp = datetime.now(timezone.utc).strftime("%Y%m%d_%H%M%SZ")
        path = directory / f"{key}_{stamp}_{session.action_id[-8:]}.mp4"
        source = _Source(key, node, session.cancel_event, self.cameras)
        with tempfile.NamedTemporaryFile(dir=directory, prefix=".take-", suffix=".mp4") as tmp:
            session.set_temp_output(tmp.name)
            try:
                with source.connected(recording=True) as active:
                    updates = _encode(session, active, self.encoder, tmp.name, fps)
            except archive.FrameUnavailable as exc:
                return archive.error("CAMERA_UNAVAILABLE", str(exc))
            if session.cancelled:
                return {}
            size = os.fstat(tmp.fileno()).st_size
            if not size:
                return archive.error("RECORD_FAILED", "录像文件为空")
            os.fchmod(tmp.fileno(), 0o644)
            os.fsync(tmp.fileno())
            if error := self._directory_error("videos"):
                return error
            archive.publish_file(tmp.name, path)
            session.set_final_output(path)
            return archive.ok("recorded", camera=key, filename=path.name, file_path=str(path),
                              channel_reply_path=self._channel_path(path), media_type="video",
                              mime="video/mp4", size=size, recorded_duration_s=session.duration_s,
                              frames=fps * session.duration_s, source_frames=updates, fps=fps,
                              source_fps=round(updates / session.duration_s, 2),
                              repeated_frames=fps * session.duration_s - updates, include_audio=False)


def _encode(session, source, executable, output, fps):
    """Time the output locally. Never queue up JPEGs or block the preview producer."""
    received, data = source.wait_new()
    count = session.duration_s * fps
    max_lag = MAX_ENCODE_LAG_S[fps]
    command = [
        executable, "-nostdin", "-v", "error", "-xerror", "-y",
        "-f", "mjpeg", "-framerate", str(fps), "-i", "pipe:0", "-an",
        "-c:v", "libx264", "-preset", "ultrafast", "-threads", "2", "-pix_fmt", "yuv420p",
        "-maxrate", "3M", "-bufsize", "3M", "-movflags", "+faststart",
        "-progress", "pipe:1", "-stats_period", "60", "-f", "mp4", output,
    ]
    # A bounded socket write also lets RecordingSlot terminate a blocked encoder.
    reader, writer = socket.socketpair()
    with reader, writer:
        writer.settimeout(ENCODER_WRITE_TIMEOUT_S)
        process = subprocess.Popen(command, stdin=reader, stdout=subprocess.PIPE, stderr=subprocess.DEVNULL)
        reader.close()
        session.set_process(process)
        try:
            start = time.monotonic()
            updates = 1
            for index in range(count):
                due = start + index / fps
                if session.cancel_event.wait(max(0, due - time.monotonic())):
                    return
                lag = time.monotonic() - due
                if lag > max_lag:
                    raise RuntimeError(f"{fps} fps 录像进度落后 {lag:.3f} 秒，超过 {max_lag:g} 秒，请降低负载后重试")
                if index:
                    # Absorb capture/encode jitter without stretching the clip or
                    # queuing frames. The preview path keeps its original cadence.
                    budget = max(0, due + 1 / fps - time.monotonic()) if fps == RECORD_FPS else 0
                    frame = source.latest(received, budget)
                    if not frame:
                        raise archive.FrameUnavailable(f"{source.camera} 录像期间无 RGB 帧，请检查相机连接")
                    age = time.monotonic() - frame[0]
                    if age > FACTORY_MAX_AGE_S:
                        raise archive.FrameUnavailable(
                            f"{source.camera} 断流 {age:.3f} 秒，超过 {FACTORY_MAX_AGE_S:g} 秒，请检查相机连接后重试")
                    updates += int(frame[0] != received)
                    received, data = frame
                try:
                    writer.sendall(data)
                except TimeoutError as exc:
                    raise RuntimeError(
                        f"{fps} fps 录像写入 FFmpeg 超时（{ENCODER_WRITE_TIMEOUT_S:g} 秒），请降低负载后重试") from exc
            if updates < 2:
                raise archive.FrameUnavailable("录像期间只收到一帧 RGB 画面")
            writer.close()
            progress, _ = process.communicate(timeout=8)
            if process.returncode or f"frame={count}".encode() not in progress.splitlines():
                raise RuntimeError("FFmpeg 未完成指定帧数的 H.264 录像")
            return updates
        finally:
            archive.terminate_process(process)
            process.stdout.close()
            session.set_process(None)
