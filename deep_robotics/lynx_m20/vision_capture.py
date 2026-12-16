"""Record the M20 front RGB camera on demand."""

import subprocess
from pathlib import Path

from common import snapshot_archive as archive
from common.vendor_runtime import action_schema, tool

CARD = "vision_capture"
DEFAULT_DURATION_S = 5
MAX_DURATION_S = 30
ENCODE_GRACE_S = 15
PROBE_TIMEOUT_S = 5
# Reserve 15 seconds for process cleanup and ACP notification retries.
COMPLETION_TIMEOUT_S = MAX_DURATION_S + ENCODE_GRACE_S + PROBE_TIMEOUT_S + 15


class M20VisionCapturePlugin:
    def __init__(self, streams, config):
        self._streams = streams
        self._output_dir = Path(config.get("output_dir", "/opt/phanthy-motus/data/vision_capture"))
        self._recording = archive.RecordingSlot(CARD)

    def get_tool(self):
        schema = action_schema({
            "info": ([], "查看录像目录及最近一次录像结果"),
            "start": ([], "启用录像卡"),
            "stop": ([], "取消当前录像"),
            "record_video": (["duration_s"], f"录制前置 RGB 视频，支持 1–{MAX_DURATION_S} 秒，默认 {DEFAULT_DURATION_S} 秒"),
        }, {
            "duration_s": {"type": "integer", "minimum": 1, "maximum": MAX_DURATION_S,
                           "default": DEFAULT_DURATION_S},
        })
        schema["x-completion"] = {"actions": ["record_video"], "timeout": COMPLETION_TIMEOUT_S}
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
        if action == "start":
            return self.start()
        if action == "stop":
            return self.stop()
        if action != "record_video":
            return archive.error("INVALID_ARGUMENT", "Unsupported vision_capture action")
        duration = args.get("duration_s", DEFAULT_DURATION_S)
        if type(duration) is not int or not 1 <= duration <= MAX_DURATION_S:
            return archive.error("INVALID_DURATION", f"duration_s must be an integer from 1 to {MAX_DURATION_S}")
        return self._recording.start(self._record, duration_s=duration)

    def _record(self, session):
        path = self._output_dir / "videos" / f"{session.action_id}.mp4"
        path.parent.mkdir(parents=True, exist_ok=True)
        temporary = path.with_name(f".{path.stem}.tmp")
        try:
            self._encode(session, temporary)
            if session.cancelled:
                return {}  # RecordingSlot supplies the cancellation result.
            duration = self._probe_duration(temporary, session.duration_s)
            size = temporary.stat().st_size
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
        # Transcode the camera's H.265 stream to H.264 for browser playback.
        command = ["ffmpeg", "-nostdin", "-loglevel", "fatal", "-rtsp_transport", "tcp",
                   "-i", self._streams["camera_front"]["url"], "-map", "0:v:0", "-an",
                   "-vf", "setpts=PTS-STARTPTS", "-t", str(session.duration_s),
                   "-c:v", "libx264", "-preset", "ultrafast", "-threads", "2", "-pix_fmt", "yuv420p",
                   "-movflags", "+faststart", "-f", "mp4", str(path)]
        process = subprocess.Popen(command)
        session.set_process(process)
        try:
            # stop() may have run before the process was registered.
            if session.cancelled:
                return
            code = process.wait(timeout=session.duration_s + ENCODE_GRACE_S)
            if code:
                raise RuntimeError(f"FFmpeg recording failed (exit code {code})")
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
