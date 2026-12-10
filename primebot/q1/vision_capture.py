"""Capture photos and videos from the PrimeBot Q1 head camera."""
from __future__ import annotations

import json
import os
import re
import ssl
import subprocess
from dataclasses import dataclass, field
from datetime import datetime, timedelta, timezone
from pathlib import Path
from tempfile import TemporaryDirectory
from threading import Event, Lock, Thread
from time import time
from urllib.request import Request, urlopen
from uuid import uuid4

from common.vendor_runtime import action_schema, tool
from mic import CHANNELS, SAMPLE_RATE


BEIJING_TIME = timezone(timedelta(hours=8), name="UTC+08:00")
MEDIA_ROOT = Path("/opt/phanthy-motus/data")
CHANNEL_ROOT = Path("/work/resource")


def media_timestamp() -> str:
    """Generate a Beijing-time media timestamp independently of the container timezone."""
    return f"{datetime.now(BEIJING_TIME):%Y%m%d_%H%M%S_%f}"

def capture_image(rtsp_url: str, output_path: Path) -> None:
    """Read one video frame over RTSP/TCP and save it as a JPEG."""
    subprocess.run(
        [
            "ffmpeg",
            "-nostdin",
            "-hide_banner",
            "-loglevel", "error",
            "-n",
            "-rtsp_transport", "tcp",
            "-i", rtsp_url,
            "-map", "0:v:0",
            "-frames:v", "1",
            "-update", "1",
            str(output_path),
        ],
        check=True,
        timeout=15,
        capture_output=True,
        text=True,
    )

def start_video_process(
    rtsp_url: str, output_path: Path, duration: float | None = None,
    *, pulse_server: str = "", pulse_source: str = "",
) -> subprocess.Popen:
    """Record the camera and, when configured, the Q1 microphone."""
    command = [
        "ffmpeg", "-hide_banner", "-loglevel", "error", "-n",
        "-abort_on", "empty_output_stream",
        "-thread_queue_size", "512",
        "-rtsp_transport", "tcp", "-i", rtsp_url,
    ]
    audio = None
    try:
        if pulse_server:
            audio = subprocess.Popen(
                [
                    "parec", "--raw", "--format=s16le", f"--rate={SAMPLE_RATE}",
                    f"--channels={CHANNELS}", f"--device={pulse_source}",
                    "--channel-map=" + ",".join(f"aux{i}" for i in range(CHANNELS)),
                    "--latency-msec=32",
                ],
                stdout=subprocess.PIPE,
                env={**os.environ, "PULSE_SERVER": pulse_server},
            )
            command.extend([
                "-thread_queue_size", "256", "-f", "s16le", "-ar", str(SAMPLE_RATE),
                "-ac", str(CHANNELS), "-i", f"pipe:{audio.stdout.fileno()}",
                "-map", "1:a:0", "-af", "pan=mono|c0=0.5*c4+0.5*c5,volume=10",
                "-c:a", "aac", "-shortest",
            ])
        command.extend(["-map", "0:v:0", "-c:v", "copy"])
        if duration is not None:
            command.extend(["-t", str(duration)])
        command.extend(["-movflags", "+faststart", str(output_path)])
        return RecordingProcess(
            command, audio=audio,
            stdin=subprocess.PIPE if duration is None else subprocess.DEVNULL,
            stdout=subprocess.DEVNULL,
            pass_fds=(audio.stdout.fileno(),) if audio else (),
        )
    except BaseException:
        if audio is not None:
            audio.kill()
            audio.wait()
        raise
    finally:
        if audio is not None:
            audio.stdout.close()


class RecordingProcess(subprocess.Popen):
    """Tie the microphone process to the lifetime of its FFmpeg consumer."""

    def __init__(self, command, *, audio, **kwargs):
        self.audio = audio
        super().__init__(command, **kwargs)

    def wait(self, timeout=None):
        returncode = super().wait(timeout)
        if self.audio is not None:
            if self.audio.poll() is None:
                self.audio.kill()
            self.audio.wait()
        return returncode


@dataclass
class TimedRecording:
    action_id: str
    process: subprocess.Popen
    directory: TemporaryDirectory
    temporary_path: Path
    path: Path
    duration: float
    cancelled: bool = False
    finished: Event = field(default_factory=Event)


def stop_video_process(process: subprocess.Popen) -> None:
    """Ask FFmpeg to finalize the MP4 and exit."""
    try:
        process.communicate(input=b"q\n", timeout=10)
    except subprocess.TimeoutExpired:
        process.kill()
        process.communicate()
        raise RuntimeError("停止录像超时，MP4 未确认保存") from None

    if process.returncode != 0:
        raise RuntimeError(f"FFmpeg 录像失败，退出码：{process.returncode}")

def notify_capture_complete(action_id: str, result: dict) -> None:
    url = os.environ.get("AGENT_CORE_URL", "https://localhost:15678").rstrip("/")
    cafile = os.environ.get("AGENT_CORE_CA_FILE") or None
    context = ssl.create_default_context(cafile=cafile)
    # Agent Core's self-signed certificate has no subject alternative name.
    context.check_hostname = False
    if cafile is None:
        context.verify_mode = ssl.CERT_NONE
    payload = json.dumps({
        "action_id": action_id,
        "status": {"captured": "completed", "recorded": "completed", "cancelled": "cancelled"}.get(result.get("state"), "error"),
        "result": result,
        "tool": "vision_capture",
        "ts": time(),
    }).encode()
    request = Request(
        f"{url}/api/acp/complete", data=payload,
        headers={"Content-Type": "application/json"}, method="POST",
    )
    try:
        with urlopen(request, timeout=5, context=context):
            pass
    except (OSError, ValueError) as exc:
        print(f"[vision_capture] completion for {action_id} failed: {type(exc).__name__}", flush=True)


class VisionCaptureCard:
    PREFIX = "vision_capture"

    def get_tool(self) -> dict:
        definition = tool(
            self.PREFIX,
            "actuator",
            "拍摄 Q1 头部相机的照片或定时录制视频。",
            action_schema(
                {
                    "capture_image": (["image_name"], "抓拍一张 JPEG"),
                    "record_video": (["video_name", "duration"], "录制一段 MP4"),
                    "start_recording": (["video_name"], "开始持续录像"),
                    "stop_recording": ([], "停止录像并保存 MP4"),
                    "info": ([], "查询拍照卡状态"),
                    "start": ([], "启用拍照卡"),
                    "stop": ([], "停用拍照卡"),
                },
                {
                    "image_name": {"type": "string", "description": "照片文件名，不含 .jpg"},
                    "video_name": {"type": "string", "description": "视频文件名，不含 .mp4"},
                    "duration": {"type": "number", "description": "录像时长（秒），默认 5"},
                },
            ),
        )
        definition["inputSchema"]["x-completion"] = {"actions": ["capture_image", "record_video"], "timeout": 85}
        return definition

    def __init__(self, config: dict, *, pulse_server: str = "", pulse_source: str = "") -> None:
        self.rtsp_url = os.environ.get("Q1_VISION_RTSP_URL") or config["rtsp_url"]
        self.pulse_server = pulse_server
        self.pulse_source = pulse_source
        self.default_video_seconds = config.get("default_video_seconds", 5)
        self.output_dir = Path(config.get("output_dir", MEDIA_ROOT / "images"))
        channel_dir = os.environ.get("PHANTHY_CHANNEL_OUTPUT_DIR") or config.get("channel_output_dir")
        self.channel_dir = (
            Path(channel_dir) if channel_dir
            else CHANNEL_ROOT / self.output_dir.relative_to(MEDIA_ROOT)
        )
        self.enabled = False
        self.recording_lock = Lock()
        self.recording = None
        self.photo_cancel: Event | None = None
        self.timed_recording: TimedRecording | None = None

    def start(self) -> None:
        with self.recording_lock:
            self.enabled = True

    def stop(self) -> dict:
        with self.recording_lock:
            self.enabled = False
            if self.photo_cancel is not None:
                self.photo_cancel.set()
        return self._stop_recording()

    def dispatch(self, action: str, args: dict) -> dict:
        if action == "start":
            self.start()
            return {"state": "ready"}
        if action == "stop":
            result = self.stop()
            return result if "error" in result else {**result, "state": "idle"}
        if action == "info":
            with self.recording_lock:
                if self.recording or self.timed_recording:
                    return {"state": "recording"}
                if self.photo_cancel is not None:
                    return {"state": "capturing"}
                return {"state": "ready" if self.enabled else "idle"}
        if action == "capture_image":
            return self._start_photo(args.get("image_name"))
        if action == "start_recording":
            return self._start_recording(args.get("video_name"))
        if action == "stop_recording":
            return self._stop_recording()
        if action == "record_video":
            return self._start_timed_recording(args)
        return {"error": f"unsupported action: {action}"}

    def _start_photo(self, image_name: str | None) -> dict:
        if image_name is None or image_name == "":
            image_name = "IMG"
        if not isinstance(image_name, str) or not re.fullmatch(
            r"[A-Za-z0-9][A-Za-z0-9._-]{0,99}", image_name
        ) or image_name.lower().endswith((".jpg", ".jpeg")):
            return {"error": "image_name 必须是 1–100 字符的文件名，不含图片扩展名"}

        path = self.output_dir / f"{image_name}_{media_timestamp()}.jpg"
        with self.recording_lock:
            if not self.enabled or self.photo_cancel is not None:
                return {"error": "拍照卡未启用或已有拍照在进行"}
            action_id = f"q1_photo_{uuid4().hex}"
            cancelled = Event()
            self.photo_cancel = cancelled
            worker = Thread(
                target=self._finish_photo, args=(action_id, path, cancelled),
                name="q1-vision-photo", daemon=True,
            )
            try:
                worker.start()
            except RuntimeError:
                self.photo_cancel = None
                return {"error": "无法启动拍照"}
        return {
            "state": "capturing",
            "action_id": action_id,
            "filename": path.name,
            "path": str(path),
            "file_ready": False,
        }

    def _finish_photo(self, action_id: str, path: Path, cancelled: Event) -> None:
        try:
            result = self._capture_photo(path, cancelled)
        except Exception as exc:
            result = {"error": f"拍照失败：{type(exc).__name__}"}
        finally:
            with self.recording_lock:
                if cancelled.is_set() and result.get("state") != "captured":
                    result = {"state": "cancelled"}
                self.photo_cancel = None
        notify_capture_complete(action_id, result)

    def _capture_photo(self, path: Path, cancelled: Event) -> dict:
        try:
            self.output_dir.mkdir(parents=True, exist_ok=True)
            with TemporaryDirectory(dir=self.output_dir) as temp_dir:
                temporary_photo = Path(temp_dir) / "photo.jpg"
                capture_image(self.rtsp_url, temporary_photo)
                size = temporary_photo.stat().st_size
                if size == 0:
                    return {"error": "FFmpeg 没有生成有效的照片"}
                with self.recording_lock:
                    if cancelled.is_set():
                        return {"state": "cancelled"}
                    os.link(temporary_photo, path)
            return {
                "state": "captured",
                "filename": path.name,
                "path": str(path),
                "channel_reply_path": str(self.channel_dir / path.name),
                "mime": "image/jpeg",
                "size": size,
                "file_ready": True,
            }
        except FileExistsError:
            return {"error": f"照片已存在：{path.name}"}
        except (OSError, subprocess.SubprocessError) as exc:
            return {"error": f"拍照失败：{exc}"}

    def _start_timed_recording(self, args: dict) -> dict:
        duration = args.get("duration", self.default_video_seconds)
        if (
            isinstance(duration, bool)
            or not isinstance(duration, (int, float))
            or not 1 <= duration <= 60
        ):
            return {"error": "录像时长必须在 1–60 秒之间"}
        try:
            filename = self._video_filename(args.get("video_name"))
        except ValueError as exc:
            return {"error": str(exc)}

        with self.recording_lock:
            if not self.enabled or self.recording or self.timed_recording:
                return {"error": "拍照卡未启用或已有录像在进行"}
            try:
                directory, temporary_path, process = self._open_video(duration)
            except OSError as exc:
                return {"error": f"启动录像失败：{exc}"}
            recording = TimedRecording(
                f"q1_vision_{uuid4().hex}", process, directory, temporary_path,
                self.output_dir / filename, duration,
            )
            self.timed_recording = recording
            worker = Thread(
                target=self._finish_timed_recording, args=(recording,),
                name="q1-vision-recording", daemon=True,
            )
            try:
                worker.start()
            except RuntimeError:
                process.kill()
                process.wait()
                directory.cleanup()
                self.timed_recording = None
                return {"error": "无法启动定时录像"}
        return {
            "state": "recording",
            "action_id": recording.action_id,
            "filename": recording.path.name,
            "path": str(recording.path),
            "file_ready": False,
        }

    def _finish_timed_recording(self, recording: TimedRecording) -> None:
        try:
            result = self._wait_for_video(recording)
            with self.recording_lock:
                if recording.cancelled:
                    result = {"state": "cancelled"}
                elif not result:
                    try:
                        result = self._publish_video(recording.temporary_path, recording.path)
                        result["duration"] = recording.duration
                        result["file_ready"] = True
                    except (OSError, RuntimeError) as exc:
                        result = {"error": f"保存录像失败：{exc}"}
                self.timed_recording = None
            notify_capture_complete(recording.action_id, result)
        finally:
            try:
                recording.directory.cleanup()
            finally:
                recording.finished.set()

    @staticmethod
    def _wait_for_video(recording: TimedRecording) -> dict:
        try:
            returncode = recording.process.wait(timeout=recording.duration + 15)
        except subprocess.TimeoutExpired:
            recording.process.kill()
            recording.process.wait()
            return {"error": "定时录像超时"}
        return {"error": f"FFmpeg 录像失败，退出码：{returncode}"} if returncode else {}

    @staticmethod
    def _video_filename(video_name: str | None) -> str:
        if video_name is None or video_name == "":
            video_name = "VID"
        if (
            not isinstance(video_name, str)
            or not re.fullmatch(r"[A-Za-z0-9][A-Za-z0-9._-]{0,99}", video_name)
            or video_name.lower().endswith(".mp4")
        ):
            raise ValueError("video_name 必须是 1–100 字符的文件名，不含 .mp4")
        return f"{video_name}_{media_timestamp()}.mp4"

    def _open_video(self, duration: float | None = None):
        self.output_dir.mkdir(parents=True, exist_ok=True)
        directory = TemporaryDirectory(dir=self.output_dir)
        temporary_path = Path(directory.name) / "video.mp4"
        try:
            process = start_video_process(
                self.rtsp_url, temporary_path, duration,
                pulse_server=self.pulse_server, pulse_source=self.pulse_source,
            )
        except OSError:
            directory.cleanup()
            raise
        return directory, temporary_path, process

    def _publish_video(self, temporary_path: Path, path: Path) -> dict:
        size = temporary_path.stat().st_size
        if size == 0:
            raise RuntimeError("FFmpeg 没有生成有效的录像")
        os.link(temporary_path, path)
        return {
            "state": "recorded",
            "filename": path.name,
            "path": str(path),
            "channel_reply_path": str(self.channel_dir / path.name),
            "mime": "video/mp4",
            "size": size,
        }

    def _start_recording(self, video_name: str | None) -> dict:
        try:
            filename = self._video_filename(video_name)
        except ValueError as exc:
            return {"error": str(exc)}
        with self.recording_lock:
            if not self.enabled:
                return {"error": "vision_capture is stopped"}
            if self.recording is not None or self.timed_recording:
                return {"error": "已有一段录像正在进行"}
            try:
                directory, temporary_path, process = self._open_video()
            except OSError as exc:
                return {"error": f"启动录像失败：{exc}"}
            self.recording = (process, directory, temporary_path, filename)
        return {"state": "recording", "filename": filename}

    def _stop_recording(self) -> dict:
        with self.recording_lock:
            timed = self.timed_recording
            if timed is None:
                return self._stop_manual_recording()
            if not timed.cancelled:
                try:
                    timed.process.kill()
                except ProcessLookupError:
                    pass
                except OSError as exc:
                    return {"error": f"无法停止定时录像：{exc}"}
                timed.cancelled = True

        if not timed.finished.wait(timeout=10):
            return {"error": "等待定时录像停止超时", "action_id": timed.action_id}
        return {"state": "cancelled", "action_id": timed.action_id}

    def _stop_manual_recording(self) -> dict:
        if self.recording is None:
            return {"state": "idle", "message": "当前没有录像"}
        process, directory, temporary_path, filename = self.recording
        try:
            stop_video_process(process)
            return self._publish_video(temporary_path, self.output_dir / filename)
        except (OSError, RuntimeError) as exc:
            return {"error": f"保存录像失败：{exc}"}
        finally:
            self.recording = None
            directory.cleanup()
