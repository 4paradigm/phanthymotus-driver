"""V4L2 ISP capture shared by the onboard relay and the local RGB card."""
import os
import stat
import subprocess
from ipaddress import IPv4Address
from pathlib import Path

ISP_WIDTH = 960
ISP_HEIGHT = 696
ISP_CAPS = f"video/x-raw,format=NV12,width={ISP_WIDTH},height={ISP_HEIGHT}"
CONVERT_THREADS = 4


def isp_command(device, fps, quality, max_width):
    width = min(max_width, ISP_WIDTH)
    height = ISP_HEIGHT * width // (2 * ISP_WIDTH) * 2
    return [
        "gst-launch-1.0", "-q", "v4l2src", f"device={device}", "io-mode=mmap",
        "!", f"{ISP_CAPS},framerate=30/1",
        "!", "queue", "leaky=downstream", "max-size-buffers=1", "max-size-bytes=0", "max-size-time=0",
        "!", "videorate", "drop-only=true", f"max-rate={fps}",
        "!", f"video/x-raw,framerate={fps}/1",
        "!", "videoscale", f"n-threads={CONVERT_THREADS}",
        "!", f"video/x-raw,width={width},height={height}",
        "!", "videoconvert", f"n-threads={CONVERT_THREADS}",
        "!", "jpegenc", f"quality={quality}",
        "!", "fdsink", "fd=1", "sync=false",
    ]


def check_isp_device(path):
    device = Path(path).stat()
    if not stat.S_ISCHR(device.st_mode):
        raise ValueError("板载采集需要 V4L2 字符设备")
    # Compose can rename the node, so verify its kernel device identity.
    device_id = f"{os.major(device.st_rdev)}:{os.minor(device.st_rdev)}"
    sysfs_name = Path("/sys/dev/char") / device_id / "name"
    if sysfs_name.read_text(encoding="ascii").strip() != "rkisp_selfpath":
        raise ValueError("板载采集只允许打开 rkisp_selfpath")


def stop_capture(source):
    try:
        if source.poll() is None:
            source.terminate()
            try:
                source.wait(timeout=1)
            except subprocess.TimeoutExpired:
                source.kill()
                source.wait(timeout=1)
    finally:
        for pipe in (source.stdout, source.stderr):
            if pipe is not None:
                pipe.close()


def isp_tcp_address(endpoint):
    host, _, port = endpoint.partition(":")
    try:
        ip = IPv4Address(host)
        number = int(port)
        if not (ip.is_unspecified or ip.is_multicast) and 1 <= number <= 65535:
            return str(ip), number
    except ValueError:
        pass
    raise ValueError("Q1_CAMERA_ISP_TCP must be a specific IPv4 address and port")


def isp_settings(config, *, connected, captures):
    fps = config.get("isp_fps", 15)
    quality = config.get("isp_jpeg_quality", 80)
    width = config.get("max_width", 640)
    if connected and (override := os.environ.get("Q1_CAMERA_ISP_FPS")):
        fps = int(override)
    if captures and (override := os.environ.get("Q1_CAMERA_ISP_JPEG_QUALITY")):
        quality = int(override)
    if type(fps) is not int or not 1 <= fps <= 30:
        raise ValueError("camera_rgb.isp_fps 必须是 1–30 的整数")
    if captures and (type(quality) is not int or not 1 <= quality <= 100):
        raise ValueError("camera_rgb.isp_jpeg_quality 必须是 1–100 的整数")
    if type(width) is not int or not 320 <= width <= 1920 or width % 2:
        raise ValueError("camera_rgb.max_width 必须是 320–1920 的偶数")
    return fps, quality, width
