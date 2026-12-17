"""Record the M20 front RGB camera on demand."""

import os
import re
import shutil
import subprocess
import tempfile
from datetime import datetime, timezone
from pathlib import Path

from common import snapshot_archive as archive
from common.vendor_runtime import action_schema, tool

CARD = "vision_capture"
DEFAULT_DURATION_S = 5
MAX_DURATION_S = 30
ENCODE_GRACE_S = 15
PROBE_TIMEOUT_S = 5
MIB = 1024**2
MAX_VIDEO_BYTES = 64 * MIB
MIN_FREE_BYTES = 64 * MIB
ERROR_TAIL_BYTES = 1024
# Agent Core adds this to expected_duration_s for probing, cleanup and ACP retries.
COMPLETION_GRACE_S = PROBE_TIMEOUT_S + 15
COMPLETION_TIMEOUT_S = MAX_DURATION_S + ENCODE_GRACE_S + COMPLETION_GRACE_S
RECORDING_NAME = re.compile(r"m20_front_[0-9]{8}_[0-9]{6}Z_[a-f0-9]{8}\.mp4")


class M20VisionCapturePlugin:
    def __init__(self, front_url, config):
        self.front_url = front_url
        self._output_dir = Path(config.get("output_dir", "/opt/phanthy-motus/data/vision_capture"))
        self._recording = archive.RecordingSlot(CARD)

    def get_tool(self):
        schema = action_schema({
            "info": ([], "查看存储根路径及最近一次录像结果"),
            "list": ([], "按时间倒序列出 M20 前置相机录像"),
            "delete": (["name"], "按完整文件名删除一条 M20 录像"),
            "start": ([], "启用录像卡"),
            "stop": ([], "取消当前录像"),
            "record_video": (["duration_s"], f"录制前置 RGB 视频，支持 1–{MAX_DURATION_S} 秒，默认 {DEFAULT_DURATION_S} 秒"),
        }, {
            "name": {"type": "string", "description": "list 返回的完整录像文件名，含 .mp4"},
            "duration_s": {"type": "integer", "minimum": 1, "maximum": MAX_DURATION_S,
                           "default": DEFAULT_DURATION_S},
        })
        schema["x-completion"] = {"actions": ["record_video"], "timeout": COMPLETION_TIMEOUT_S,
                                  "grace": COMPLETION_GRACE_S}
        return tool(CARD, "actuator", "山猫 M20 前置 RGB 视频录制", schema)

    def start(self):
        return archive.ok("ready")

    def stop(self):
        return self._recording.stop()

    def response_sent(self, action_id):
        self._recording.response_sent(action_id)

    def dispatch(self, action, args):
        if action == "info":
            return archive.ok("ready", output_dir=str(self._output_dir), last_recording=self._recording.last)
        if action == "list":
            result = archive.list_files(self._output_dir, "videos", ".mp4", "video/mp4")
            result["files"] = [item for item in result["files"] if RECORDING_NAME.fullmatch(item["filename"])]
            return result
        if action == "delete":
            name = args.get("name")
            if not isinstance(name, str) or not RECORDING_NAME.fullmatch(name):
                return archive.error("INVALID_ARGUMENT", "Use a complete M20 recording filename from list")
            return archive.delete_file(self._output_dir, name, directory="videos", suffix=".mp4")
        if action == "start":
            return self.start()
        if action == "stop":
            return self.stop()
        if action != "record_video":
            return archive.error("INVALID_ARGUMENT", "Unsupported vision_capture action")
        duration = args.get("duration_s", DEFAULT_DURATION_S)
        if type(duration) is not int or not 1 <= duration <= MAX_DURATION_S:
            return archive.error("INVALID_DURATION", f"duration_s must be an integer from 1 to {MAX_DURATION_S}")
        reply = self._recording.start(self._record, duration_s=duration)
        if reply["ok"]:
            reply["expected_duration_s"] = duration + ENCODE_GRACE_S
        return reply

    def _record(self, session):
        stamp = datetime.now(timezone.utc).strftime("%Y%m%d_%H%M%SZ")
        path = self._output_dir / "videos" / f"m20_front_{stamp}_{session.action_id[-8:]}.mp4"
        path.parent.mkdir(parents=True, exist_ok=True)
        required = MAX_VIDEO_BYTES + MIN_FREE_BYTES
        if shutil.disk_usage(path.parent).free < required:
            return archive.error("INSUFFICIENT_STORAGE", f"Recording requires {required // MIB} MiB free")
        temporary = path.with_name(f".{path.stem}.tmp")
        try:
            self._encode(session, temporary)
            if session.cancelled:
                return {}  # RecordingSlot supplies the cancellation result.
            size = temporary.stat().st_size
            # FFmpeg can finalize an MP4 at or just over -fs and still exit successfully.
            if size >= MAX_VIDEO_BYTES:
                return archive.error("VIDEO_TOO_LARGE", f"Recording reached the {MAX_VIDEO_BYTES // MIB} MiB limit")
            duration = self._probe_duration(temporary, session.duration_s)
            if shutil.disk_usage(path.parent).free < MIN_FREE_BYTES:
                return archive.error("INSUFFICIENT_STORAGE", f"Recording would leave less than {MIN_FREE_BYTES // MIB} MiB free")
            with temporary.open("rb+") as clip:
                os.fsync(clip.fileno())
            archive.publish_file(temporary, path)
            session.set_final_output(path)
            return archive.ok("recorded", media_type="video", file_path=str(path), filename=path.name,
                              channel_reply_path=archive.build_channel_path(path, self._output_dir),
                              mime="video/mp4", size=size, recorded_duration_s=duration)
        finally:
            if session.cancelled:
                session.set_temp_output(temporary)
            else:
                archive.remove_partial(temporary)

    def _encode(self, session, path):
        # Start the clip clock at the first keyframe, even when joining mid-GOP.
        video_filter = r"select=if(key\,st(0\,1)\,ld(0)),setpts=PTS-STARTPTS"
        # 30 s at 12 Mbit/s plus a 12 Mbit VBV buffer leaves room for MP4 overhead.
        command = ["ffmpeg", "-nostdin", "-loglevel", "error", "-rtsp_transport", "tcp",
                   "-fflags", "+discardcorrupt", "-threads", "4", "-filter_threads", "1",
                   "-i", self.front_url, "-map", "0:v:0", "-an",
                   "-vf", video_filter, "-t", str(session.duration_s),
                   "-c:v", "libx264", "-preset", "ultrafast", "-threads", "2", "-pix_fmt", "yuv420p",
                   "-crf", "23", "-maxrate", "12M", "-bufsize", "12M",
                   "-fs", str(MAX_VIDEO_BYTES), "-movflags", "+faststart", "-f", "mp4", str(path)]
        # Waiting on a process with an undrained stderr pipe can deadlock.
        with tempfile.TemporaryFile() as errors:
            process = subprocess.Popen(command, stderr=errors)
            session.set_process(process)
            try:
                # stop() may have run before the process was registered.
                if session.cancelled:
                    return
                code = process.wait(timeout=session.duration_s + ENCODE_GRACE_S)
                if code:
                    # Drop a cut-off first line to avoid returning a partial camera URL.
                    offset = max(0, errors.tell() - ERROR_TAIL_BYTES)
                    errors.seek(offset)
                    tail = errors.read(ERROR_TAIL_BYTES).decode("utf-8", "replace")
                    if offset:
                        tail = tail.partition("\n")[2]
                    tail = re.sub(r"(?i)rtsps?://\S+", "<camera>", tail).strip()
                    raise RuntimeError(f"FFmpeg recording failed (exit code {code}) {tail}".rstrip())
            except subprocess.TimeoutExpired:
                raise RuntimeError("FFmpeg recording timed out") from None
            finally:
                archive.terminate_process(process)
                session.set_process(None)

    @staticmethod
    def _probe_duration(path, requested):
        result = subprocess.check_output([
            "ffprobe", "-v", "error", "-select_streams", "v:0", "-show_entries", "stream=duration",
            "-of", "default=noprint_wrappers=1:nokey=1", str(path),
        ], text=True, timeout=PROBE_TIMEOUT_S).strip()
        duration = float(result) if result and result != "N/A" else 0.0
        # Allow RTSP timestamp jitter but still catch streams that end early with exit code 0.
        tolerance = min(requested * 0.1, 0.5)
        if not requested - tolerance <= duration <= requested + tolerance:
            raise RuntimeError(f"Expected {requested}s of video, got {duration}s")
        return duration
