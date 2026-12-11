"""Photos and recordings from the PrimeBot Q1 head camera.

Only the Q1 part lives here: reading the head camera's RTSP stream with FFmpeg
(a snapshot_archive ``FrameSource`` for photos, an encoder run for video, with
the onboard microphone as an optional audio track) and the card contract.
Naming, atomic publishing, the single-recording slot and the ACP terminal event,
which is held until the dispatch reply is out, come from
``common/snapshot_archive.py``.
"""
import os
import subprocess
from datetime import datetime
from pathlib import Path
from uuid import uuid4

from common import snapshot_archive as sa
from common.vendor_runtime import action_schema, tool
from mic import CHANNELS, SAMPLE_RATE

DEFAULT_RTSP_URL = "rtsp://127.0.0.1:2554/live_head_monocular_centra"
# Agent Core mounts /opt/phanthy-motus/data as /work/resource, which is where
# snapshot_archive's channel_reply_path points.
OUTPUT_DIR = "/opt/phanthy-motus/data/vision_capture"
DEFAULT_RECORD_S = 5
MAX_RECORD_S = 60
SNAPSHOT_TIMEOUT_S = 15

ACTIONS = {
    "capture_photo": (["image_name"], "抓拍头部相机当前画面，保存为 JPEG"),
    "record_video": (["video_name", "duration", "include_audio"],
                     f"录制一段 MP4（默认 {DEFAULT_RECORD_S} 秒，最长 {MAX_RECORD_S} 秒），完成后异步上报"),
    "info": ([], "查看存档目录和最近一次拍照、录像结果"),
}
PROPERTIES = {
    "image_name": {"type": "string", "description": "照片文件名，不含 .jpg；留空自动命名"},
    "video_name": {"type": "string", "description": "视频文件名，不含 .mp4；留空自动命名"},
    "duration": {"type": "number", "minimum": 1, "maximum": MAX_RECORD_S,
                 "default": DEFAULT_RECORD_S, "description": "录像时长（秒）"},
    "include_audio": {"type": "boolean", "default": True,
                      "description": "配置了 Q1 麦克风时录入音轨"},
}


class RtspFrames:
    """snapshot_archive FrameSource: one JPEG decoded from the RTSP stream."""

    def __init__(self, url):
        self.url = url

    def take_frame(self):
        command = ["ffmpeg", "-nostdin", "-hide_banner", "-loglevel", "error",
                   "-rtsp_transport", "tcp", "-i", self.url, "-map", "0:v:0", "-frames:v", "1",
                   "-q:v", "2", "-f", "image2pipe", "-c:v", "mjpeg", "pipe:1"]
        try:
            done = subprocess.run(command, capture_output=True, timeout=SNAPSHOT_TIMEOUT_S, check=True)
        except subprocess.TimeoutExpired:
            raise sa.FrameUnavailable(f"{SNAPSHOT_TIMEOUT_S} 秒内没有从相机流读到画面") from None
        except subprocess.CalledProcessError as exc:
            detail = exc.stderr.decode(errors="replace").strip()[-200:]
            raise sa.FrameUnavailable(f"FFmpeg 读取相机流失败：{detail}") from None
        return sa.Frame(done.stdout, None)

    def frame_info(self):
        return {"rtsp_url": self.url}


class RecordingProcess(subprocess.Popen):
    """FFmpeg that also reaps the microphone process feeding it."""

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


def start_recording_process(rtsp_url, output, duration, *, pulse_server="", pulse_source=""):
    """Record *duration* seconds of the camera to *output* (MP4), plus the mic when given."""
    command = ["ffmpeg", "-nostdin", "-hide_banner", "-loglevel", "error", "-y",
               "-thread_queue_size", "512", "-rtsp_transport", "tcp", "-i", rtsp_url]
    audio = None
    try:
        if pulse_server:
            audio = subprocess.Popen(
                ["parec", "--raw", "--format=s16le", f"--rate={SAMPLE_RATE}",
                 f"--channels={CHANNELS}", f"--device={pulse_source}",
                 "--channel-map=" + ",".join(f"aux{i}" for i in range(CHANNELS)),
                 "--latency-msec=32"],
                stdout=subprocess.PIPE, env={**os.environ, "PULSE_SERVER": pulse_server})
            command += ["-thread_queue_size", "256", "-f", "s16le", "-ar", str(SAMPLE_RATE),
                        "-ac", str(CHANNELS), "-i", f"pipe:{audio.stdout.fileno()}",
                        "-map", "1:a:0", "-af", "pan=mono|c0=0.5*c4+0.5*c5,volume=10",
                        "-c:a", "aac", "-shortest"]
        command += ["-map", "0:v:0", "-c:v", "copy", "-t", str(duration),
                    "-movflags", "+faststart", "-f", "mp4", str(output)]
        return RecordingProcess(command, audio=audio, stdin=subprocess.DEVNULL,
                                stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL,
                                pass_fds=(audio.stdout.fileno(),) if audio else ())
    except BaseException:
        if audio is not None:
            audio.kill()
            audio.wait()
        raise
    finally:
        if audio is not None:
            audio.stdout.close()


class VisionCaptureCard:
    PREFIX = "vision_capture"

    def __init__(self, config, *, pulse_server="", pulse_source=""):
        self.rtsp_url = os.environ.get("Q1_VISION_RTSP_URL") or config.get("rtsp_url", DEFAULT_RTSP_URL)
        self.output_dir = Path(config.get("output_dir", OUTPUT_DIR))
        self.pulse_server, self.pulse_source = pulse_server, pulse_source
        self.source = RtspFrames(self.rtsp_url)
        self.recorder = sa.RecordingSlot(self.PREFIX)
        self.last_photo = None

    def get_tool(self):
        schema = action_schema(ACTIONS, PROPERTIES)
        schema["x-completion"] = {"actions": ["record_video"], "timeout": MAX_RECORD_S + 30}
        return tool(self.PREFIX, "actuator", "用 Q1 头部相机拍照或录像，保存到机器人上。", schema)

    def start(self):
        return sa.ok("ready")

    def stop(self):
        return self.recorder.stop()

    def response_sent(self, action_id):
        self.recorder.response_sent(action_id)

    def dispatch(self, action, args):
        if action == "start":
            return self.start()
        if action == "stop":
            return self.stop()
        if action == "capture_photo":
            self.last_photo = sa.save_photo(self.source, self.output_dir, args.get("image_name"))
            return self.last_photo
        if action == "record_video":
            return self._record_video(args)
        if action == "info":
            return sa.ok("ready", output_dir=str(self.output_dir), rtsp_url=self.rtsp_url,
                         audio_available=bool(self.pulse_server),
                         last_photo=self.last_photo, last_recording=self.recorder.last)
        return None

    def _record_video(self, args):
        duration = args.get("duration", DEFAULT_RECORD_S)
        if type(duration) not in (int, float) or not 1 <= duration <= MAX_RECORD_S:
            return sa.error("INVALID_ARGUMENT", f"duration 应在 1 到 {MAX_RECORD_S} 秒之间")
        include_audio = args.get("include_audio", True)
        if type(include_audio) is not bool:
            return sa.error("INVALID_ARGUMENT", "include_audio 必须是布尔值")
        name = args.get("video_name") or f"VID_{datetime.now():%Y%m%d_%H%M%S_%f}_{uuid4().hex[:8]}"
        name, problem = sa.validate_filename(name)
        if problem:
            return sa.error("INVALID_ARGUMENT", problem)
        path = self.output_dir / "videos" / f"{name}.mp4"
        if path.exists():
            return sa.error("FILE_EXISTS", f"file already exists: {path.name}")
        audio = include_audio and bool(self.pulse_server)
        return self.recorder.start(lambda session: self._record(session, path, audio),
                                   duration_s=duration, include_audio=audio)

    def _record(self, session, path, audio):
        path.parent.mkdir(parents=True, exist_ok=True)
        temp = path.with_name(f".{path.name}.{uuid4().hex}.tmp")
        session.set_temp_output(temp)
        process = None
        try:
            process = start_recording_process(
                self.rtsp_url, temp, session.duration_s,
                pulse_server=self.pulse_server if audio else "", pulse_source=self.pulse_source)
            session.set_process(process)
            if session.cancelled:  # stop() ran before the encoder was registered
                sa.terminate_process(process)
            try:
                returncode = process.wait(timeout=session.duration_s + 15)
            except subprocess.TimeoutExpired:
                raise RuntimeError("录像超时，FFmpeg 未按时结束") from None
            if returncode and not session.cancelled:
                raise RuntimeError(f"FFmpeg 录像失败，退出码 {returncode}")
            size = temp.stat().st_size if temp.exists() else 0
            if not size:
                raise RuntimeError("FFmpeg 没有生成有效的录像")
            try:
                sa.publish_file(temp, path)
            except FileExistsError:
                session.discard_output()
                return sa.error("FILE_EXISTS", f"file already exists: {path.name}")
            session.set_final_output(path)
            sa.remove_partial(temp)
            return sa.ok("recorded", media_type="video", file_path=str(path), filename=path.name,
                         channel_reply_path=sa.build_channel_path(path, self.output_dir),
                         mime="video/mp4", size=size, duration_s=session.duration_s,
                         include_audio=audio)
        except BaseException:
            session.discard_output()
            raise
        finally:
            sa.terminate_process(process)
