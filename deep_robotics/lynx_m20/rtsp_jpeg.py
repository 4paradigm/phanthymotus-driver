"""Lynx M20 low-latency HEVC capture using FFmpeg's MJPEG image pipe."""

from common.ffmpeg import ffmpeg_executable


def rtsp_jpeg_command(url: str, *, width: int, height: int, fps: int) -> list[str]:
    """Wait for a keyframe, cap frame rate without duplication and pad to the requested size."""
    executable = ffmpeg_executable()
    if not executable:
        raise FileNotFoundError("FFmpeg not found")
    video_filter = (
        r"select=if(key\,st(0\,1)\,ld(0)),"
        rf"select=isnan(prev_selected_t)+gt(floor(t*{fps}+1e-6)\,floor(prev_selected_t*{fps}+1e-6)),"
        f"scale='min({width},iw)':'min({height},ih)':force_original_aspect_ratio=decrease:"
        f"force_divisible_by=2:flags=fast_bilinear,pad={width}:{height}:(ow-iw)/2:(oh-ih)/2"
    )
    return [
        executable, "-nostdin", "-hide_banner", "-loglevel", "error", "-xerror",
        "-rtsp_transport", "tcp", "-timeout", "5000000", "-threads", "2",
        "-fflags", "+discardcorrupt", "-flags", "low_delay", "-err_detect", "explode",
        "-filter_threads", "1", "-i", url, "-map", "0:v:0", "-an", "-vf", video_filter, "-fps_mode", "vfr",
        "-threads", "1", "-q:v", "5", "-f", "image2pipe", "-vcodec", "mjpeg", "pipe:1",
    ]


def latest_jpeg_frames(chunks):
    """Yield the newest complete JPEG per read and keep the partial next frame."""
    buffer = bytearray()
    for chunk in chunks:
        buffer.extend(chunk)
        end = buffer.rfind(b"\xff\xd9")
        if end < 0:
            if len(buffer) > 8 * 1024 * 1024:
                del buffer[:-1]  # A start marker may straddle reads.
            continue
        start = buffer.rfind(b"\xff\xd8", 0, end)
        if start >= 0:
            yield buffer[start:end + 2]
        del buffer[:end + 2]
