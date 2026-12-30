"""Lynx M20 low-latency HEVC capture using FFmpeg's MJPEG image pipe."""

from common.ffmpeg import ffmpeg_executable
from common.mjpeg import MJPEG_PIPE


def rtsp_jpeg_command(url: str, *, width: int, height: int, fps: int) -> list[str]:
    """Wait for a keyframe, cap frame rate without duplication and pad to the requested size."""
    executable = ffmpeg_executable()
    if not executable:
        raise FileNotFoundError("FFmpeg not found")
    video_filter = (
        r"select=if(key\,st(0\,1)\,ld(0)),"
        "setpts=PTS-STARTPTS,"
        rf"select=isnan(prev_selected_t)+gt(ceil(t*{fps}-0.5)\,ceil(prev_selected_t*{fps}-0.5)),"
        f"scale='min({width},iw)':'min({height},ih)':force_original_aspect_ratio=decrease:"
        f"force_divisible_by=2:flags=fast_bilinear,pad={width}:{height}:(ow-iw)/2:(oh-ih)/2"
    )
    return [
        executable, "-nostdin", "-hide_banner", "-loglevel", "error",
        "-rtsp_transport", "tcp", "-timeout", "5000000", "-threads", "2",
        "-fflags", "+discardcorrupt", "-flags", "low_delay", "-err_detect", "explode",
        "-filter_threads", "1", "-i", url, "-map", "0:v:0", "-an", "-vf", video_filter, "-fps_mode", "vfr",
        "-q:v", "5", *MJPEG_PIPE,
    ]
