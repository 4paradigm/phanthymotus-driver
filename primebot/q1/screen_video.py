"""Encode Q1 screen renderings as short, silent, robot-local MP4 files."""
from pathlib import Path
import struct
import subprocess
import tempfile
import time


FPS = 25
MAX_VIDEO_BYTES = 4 * 1024 * 1024
MAX_INPUT_BYTES = 32 * 1024 * 1024
ENCODE_TIMEOUT = 8
# The card renders fixed-size PNGs. Reject mismatched dimensions before decoding.
_HEADER = b"\x89PNG\r\n\x1a\n" + struct.pack(">I4sII", 13, b"IHDR", 800, 480)


def _remaining(deadline):
    if deadline is None:
        return ENCODE_TIMEOUT
    remaining = deadline - time.monotonic()
    if remaining <= 0:
        raise RuntimeError("屏幕视频准备超时，请简化绘图或缩短时长")
    return min(ENCODE_TIMEOUT, remaining)


def _write_frames(stream, frames, count, deadline):
    """Spool bounded frames without materializing a second copy of the animation."""
    written = 0
    for written, frame in enumerate(frames, 1):
        if written > count:
            raise ValueError(f"视频需要 {count} 帧")
        if not isinstance(frame, bytes) or not frame.startswith(_HEADER):
            raise ValueError("视频帧须为 800×480 PNG")
        if stream.tell() + len(frame) > MAX_INPUT_BYTES:
            raise ValueError("视频帧总量超过 32 MiB，请简化绘图或缩短时长")
        stream.write(frame)
        _remaining(deadline)
    if written != count:
        raise ValueError(f"视频需要 {count} 帧")
    stream.seek(0)


def encode_mp4(png, seconds, *, frames=None, deadline=None):
    """Repeat one PNG or use the supplied sequence of exactly 25 PNGs per second."""
    if type(seconds) is not int or not 1 <= seconds <= 10:
        raise ValueError("视频时长须为 1 至 10 的整数秒")
    count = seconds * FPS
    _remaining(deadline)
    try:
        with tempfile.TemporaryDirectory(prefix="q1-screen-") as directory:
            output = Path(directory) / "screen.mp4"
            with tempfile.TemporaryFile(dir=directory) as source:
                _write_frames(source, (png,) if frames is None else frames,
                              1 if frames is None else count, deadline)
                # Decode a static PNG only once, even for a ten-second clip.
                pad = ["-vf", f"tpad=stop_mode=clone:stop={count - 1}"] if frames is None else []
                cmd = [
                    "ffmpeg", "-nostdin", "-v", "error", "-xerror", "-f", "image2pipe",
                    "-framerate", str(FPS), "-c:v", "png", "-threads", "1", "-i", "pipe:0",
                    "-an", *pad, "-frames:v", str(count), "-c:v", "libx264", "-profile:v",
                    "baseline", "-level:v", "3.1", "-pix_fmt", "yuv420p", "-crf", "16",
                    "-g", str(FPS), "-threads", "2", "-movflags", "+faststart", str(output),
                ]
                try:
                    subprocess.run(cmd, stdin=source, stdout=subprocess.DEVNULL,
                                   stderr=subprocess.DEVNULL, check=True, timeout=_remaining(deadline))
                except FileNotFoundError:
                    raise RuntimeError("驱动缺少 FFmpeg，无法生成屏幕视频") from None
            with output.open("rb") as encoded:
                data = encoded.read(MAX_VIDEO_BYTES + 1)
    except subprocess.TimeoutExpired:
        raise RuntimeError("FFmpeg 编码超时，请缩短时长或简化绘图") from None
    except subprocess.CalledProcessError:
        raise RuntimeError("FFmpeg 编码失败，请检查视频帧与 libx264 支持") from None
    except OSError:
        raise RuntimeError("屏幕视频生成失败，请检查驱动临时目录和 FFmpeg 执行权限") from None
    if len(data) > MAX_VIDEO_BYTES:
        raise RuntimeError("生成的视频超过 4 MiB，请缩短时长或简化绘图")
    if data[4:8] != b"ftyp":
        raise RuntimeError("FFmpeg 未生成有效的 MP4")
    return data
