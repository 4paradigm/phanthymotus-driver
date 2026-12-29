"""Encode and validate the FR3 camera's timestamped MJPEG stream."""

import json
import math
import os
import select
import subprocess
import tempfile
import time

from common.ffmpeg import ffmpeg_executable
from common.snapshot_archive import terminate_process


def _mjpeg_h264_command(path, duration, fps):
    """Encode timestamped JPEG input into a silent constant-rate H.264 MP4."""
    # As on RM75, the fps filter sets the cadence. Pad and cap the frame
    # count so ending between ticks cannot shorten the file by one frame.
    # Avoid -vsync (removed in FFmpeg 9) and -fps_mode (absent in Jammy).
    filters = ("scale=out_range=tv,pad=ceil(iw/2)*2:ceil(ih/2)*2,"
               f"setpts=PTS-STARTPTS,fps={fps},tpad=stop_mode=clone:stop=-1")
    return [ffmpeg_executable() or "ffmpeg",
            "-hide_banner", "-nostdin", "-y", "-v", "error", "-xerror",
            "-use_wallclock_as_timestamps", "1", "-f", "mjpeg", "-probesize", "32",
            "-analyzeduration", "0", "-framerate", str(fps), "-i", "pipe:0",
            "-an", "-c:v", "libx264", "-preset", "ultrafast", "-threads", "2",
            "-vf", filters, "-frames:v", str(fps * duration),
            "-pix_fmt", "yuv420p", "-color_range", "tv",
            "-movflags", "+faststart", str(path)]


def _write_encoder_frame(process, data, cancel):
    """Return False if the encoder closed its pipe before the full frame was written."""
    pending = memoryview(data)
    deadline = time.monotonic() + 3
    while pending:
        if cancel.is_set():
            raise RuntimeError("Video recording was cancelled")
        if time.monotonic() >= deadline:
            raise RuntimeError("ffmpeg frame write timed out")
        if process.poll() is not None:
            return False
        if select.select([], [process.stdin], [], 0.1)[1]:
            try:
                pending = pending[os.write(process.stdin.fileno(), pending):]
            except BlockingIOError:
                continue
            except BrokenPipeError:
                return False
    return True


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
    try:
        process.stdin.close()
    except BrokenPipeError:
        # The encoder may have exited before EOF. Report its diagnostic below.
        pass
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
            finished = False
            for data in frames:
                if finished:
                    # Keep checking source freshness and cancellation until the deadline.
                    continue
                if _write_encoder_frame(process, data, session.cancel_event):
                    count += 1
                else:
                    # -frames:v can be satisfied before the input ends. Check the
                    # exit status now and still require the complete MP4 probe below.
                    _finish_encoder(process, errors, session.cancel_event)
                    finished = True
            if not count or (count == 1 and fps * session.duration_s > 1):
                raise RuntimeError("Not enough fresh RGB frames to record video")
            if not finished:
                # An extra MJPEG boundary only flushes a still-open encoder.
                _write_encoder_frame(process, data, session.cancel_event)
                _finish_encoder(process, errors, session.cancel_event)
        finally:
            terminate_process(process)
            session.set_process(None)
    with path.open("rb+") as stream:
        os.fsync(stream.fileno())
    duration = _probe_silent_h264(path, session.duration_s, fps)
    return duration, count
