"""JPEG photos and silent H.264 clips from Y1's running head and wrist previews."""

import os
import shutil
import socket
import subprocess
import tempfile
import threading
import time
from datetime import datetime, timezone
from pathlib import Path

from common import snapshot_archive as archive
from common.ffmpeg import ffmpeg_executable
from common.vendor_runtime import action_schema, tool

CAMERAS = {"head": "头部", "left_wrist": "左腕", "right_wrist": "右腕"}
FIRST_FRAME_S = 3
FPS = 6  # The Y1 reader throttles new RGB frames to one per 167 ms.
MAX_GAP_S = 1.0  # Allow jitter across several preview intervals, never loop a frozen feed.
MAX_DURATION_S = 30
DEFAULT_DURATION_S = 5
ACTIONS = {
    "capture_photo": (["camera", "image_name"], "从所选 RGB 预览获取一张新照片，保存 JPEG。"),
    "record_video": (["camera", "duration_s"], "后台录制无声 MP4。完成后在 info 或 list 查看文件。"),
    "list": ([], "按时间倒序列出本卡保存的照片和录像。"),
    "delete": (["name"], "按完整文件名删除一份存档。"),
    "cancel": ([], "取消当前录像并清理临时文件。"),
    "info": ([], "查看可用的 RGB 流、录制状态和最近一次拍摄结果。"),
    "start": ([], "启用拍摄卡，使用已运行的 camera 彩色流。"),
    "stop": ([], "停止拍摄，保留相机预览。"),
}


class _Source:
    """One selected producer for the whole take, even if the canvas is reconfigured."""

    def __init__(self, camera, node, cancel):
        self.camera = camera
        self.node = node
        self.cancel = cancel
        self.requested = time.monotonic()

    def latest(self):
        running, frame = self.node.latest_rgb()
        if not running:
            raise archive.FrameUnavailable(f"{self.camera} 彩色流已停止")
        return frame

    def take_frame(self):
        return archive.Frame(self.wait_new()[1], None)  # Only local receipt time is known.

    def wait_new(self):
        deadline = self.requested + FIRST_FRAME_S
        while not self.cancel.is_set() and time.monotonic() < deadline:
            frame = self.latest()
            if frame and frame[0] > self.requested and time.monotonic() - frame[0] <= MAX_GAP_S:
                return frame
            self.cancel.wait(0.02)
        if self.cancel.is_set():
            raise archive.FrameUnavailable("拍摄已停止")
        raise archive.FrameUnavailable(f"{self.camera} 未收到新的 RGB 帧，请检查相机预览")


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
            "camera": {"type": "string", "title": "拍摄视角", "enum": list(CAMERAS), "default": "head",
                       "oneOf": [{"const": key, "title": label} for key, label in CAMERAS.items()],
                       "description": "先启动 camera 的 rgb 通道。head 头部，left_wrist 左腕，right_wrist 右腕。"},
            "duration_s": {"type": "integer", "title": "录像时长（秒）", "minimum": 1, "maximum": MAX_DURATION_S,
                           "default": DEFAULT_DURATION_S, "description": "录像时长，1 至 30 秒。"},
            "image_name": {"type": "string", "title": "照片名", "description": "可选照片名，1–100 个英文字母、数字、下划线或连字符，首字符为字母或数字，不含扩展名。留空自动生成。"},
            "name": {"type": "string", "title": "文件名", "description": "list 返回的完整文件名，包含 .jpg 或 .mp4。"},
        })
        labels = {"capture_photo": "拍照", "record_video": "录像", "list": "查看文件",
                  "delete": "删除文件", "cancel": "取消录像", "info": "查看拍摄状态",
                  "start": "启动拍摄卡", "stop": "停止拍摄卡"}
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
            if any(p.is_symlink() for p in (self.root, self.output, self.output / "photos",
                                            self.output / "videos")):
                return archive.error("STORAGE_ERROR", "存档目录不能是符号链接")
            if action == "list":
                files = [f for f in archive.list_all(self.output)["files"] if not Path(f["path"]).is_symlink()]
                for item in files:
                    item["channel_reply_path"] = self._channel_path(item["path"])
                return archive.ok("listed", files=files)
            if action == "delete":
                return archive.delete_by_ext(self.output, args.get("name"))
            key = args.get("camera", "head")
            if not isinstance(key, str) or key not in CAMERAS:
                return archive.error("INVALID_CAMERA", "请选择 head、left_wrist 或 right_wrist")
            node = self.cameras.rgb_source(key)
            if node is None or not node.latest_rgb()[0]:
                return archive.error("CAMERA_UNAVAILABLE", f"请先在 camera 卡启动 {key} 的 rgb 预览")
            if action == "capture_photo":
                return self._capture(key, node, args.get("image_name"))
            return self._admit(key, node, args.get("duration_s", DEFAULT_DURATION_S))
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
            source = _Source(key, node, self._stopped)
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
            reply = self.slot.start(lambda s: self._record(s, key, node), duration_s=duration)
            if not reply["ok"]:
                reply.pop("action_id", None)
                return reply
            self._recording = {"camera": key, "duration_s": duration, "action_id": str(reply["action_id"])}
            return {**reply, "camera": key, "media_type": "video", "expected_duration_s": duration}

    def _record(self, session, key, node):
        directory = self.output / "videos"
        directory.mkdir(parents=True, exist_ok=True)
        if shutil.disk_usage(directory).free < 64 * 1024**2:
            return archive.error("INSUFFICIENT_STORAGE", "录像需要至少 64 MiB 可用空间")
        stamp = datetime.now(timezone.utc).strftime("%Y%m%d_%H%M%SZ")
        path = directory / f"{key}_{stamp}_{session.action_id[-8:]}.mp4"
        source = _Source(key, node, session.cancel_event)
        with tempfile.NamedTemporaryFile(dir=directory, prefix=".take-", suffix=".mp4") as tmp:
            session.set_temp_output(tmp.name)
            try:
                updates = _encode(session, source, self.encoder, tmp.name)
            except archive.FrameUnavailable as exc:
                return archive.error("CAMERA_UNAVAILABLE", str(exc))
            if session.cancelled:
                return {}
            size = os.fstat(tmp.fileno()).st_size
            if not size:
                return archive.error("RECORD_FAILED", "录像文件为空")
            os.fchmod(tmp.fileno(), 0o644)
            os.fsync(tmp.fileno())
            archive.publish_file(tmp.name, path)
            session.set_final_output(path)
            return archive.ok("recorded", camera=key, filename=path.name, file_path=str(path),
                              channel_reply_path=self._channel_path(path), media_type="video",
                              mime="video/mp4", size=size, recorded_duration_s=session.duration_s,
                              frames=FPS * session.duration_s, source_frames=updates, fps=FPS, include_audio=False)


def _encode(session, source, executable, output):
    """Time the output locally. Never queue up JPEGs or block the preview producer."""
    received, data = source.wait_new()
    count = session.duration_s * FPS
    command = [
        executable, "-nostdin", "-v", "error", "-xerror", "-y",
        "-f", "mjpeg", "-framerate", str(FPS), "-i", "pipe:0", "-an",
        "-c:v", "libx264", "-preset", "ultrafast", "-threads", "2", "-pix_fmt", "yuv420p",
        "-maxrate", "3M", "-bufsize", "3M", "-movflags", "+faststart",
        "-progress", "pipe:1", "-stats_period", "60", "-f", "mp4", output,
    ]
    # A bounded socket write also lets RecordingSlot terminate a blocked encoder.
    reader, writer = socket.socketpair()
    with reader, writer:
        writer.settimeout(MAX_GAP_S)
        process = subprocess.Popen(command, stdin=reader, stdout=subprocess.PIPE, stderr=subprocess.DEVNULL)
        reader.close()
        session.set_process(process)
        try:
            start = time.monotonic()
            updates = 1
            for index in range(count):
                due = start + index / FPS
                if session.cancel_event.wait(max(0, due - time.monotonic())):
                    return
                if time.monotonic() - due > MAX_GAP_S:
                    raise RuntimeError("视频编码跟不上采集速度")
                if index:
                    frame = source.latest()
                    if not frame or time.monotonic() - frame[0] > MAX_GAP_S:
                        raise archive.FrameUnavailable(f"{source.camera} 录像期间断流")
                    updates += int(frame[0] != received)
                    received, data = frame
                writer.sendall(data)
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
