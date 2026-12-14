"""山猫 M20 前后相机 lane 的 RTSP 取流声明与 MJPEG 分帧（纯函数，不 import rclpy）。

供应商只给 RTSP：`rtsp://<host>:8554/video1`（前）与 `video2`（后），编码是 **H.265**。
把这条地址原样丢给画布是取不到画面的，原因有两条，都不是配置问题：

1. RTSP 不是浏览器协议，画布没有 RTSP 客户端；
2. H.265 在浏览器端的解码支持不完整，即使拿到了裸流也不保证能出画。

因此本卡做的是**真实取流**：用 ffmpeg（自带 hevc 解码器）解 H.265，再转成
`image/jpeg` 发布到 ROS 2 话题，画布按 `image/jpeg` 渲染。同仓库其他厂商的
相机卡走的也是这条路径。H.265 原始编码仍然在 `codec` 字段里如实标注，不假装
它是 JPEG。

这个模块只放可离线单测的东西：地址拼接、ffmpeg 命令、JPEG 分帧、SOF 尺寸解析、
`motus.camera/1` 声明。真正的子进程与发布在 device.py 的插件里。
"""

from __future__ import annotations

import struct

# lane -> 供应商 RTSP 路径尾号（video1 前视，video2 后视）
LANES = {"camera_front": 1, "camera_rear": 2}
DEFAULT_PORT = 8554
SOURCE_CODEC = "h265"

# 出厂未提供相机内参，也没有可用的实测视场角；这里只给校核过的取值域，
# 不给具体数字——填一个没测过的 fov 比留 null 更危险。
DEFAULT_FPS = 15
DEFAULT_MAX_WIDTH = 640
DEFAULT_QUALITY = 5

FPS_RANGE = (1, 30)
WIDTH_RANGE = (160, 1920)
QUALITY_RANGE = (2, 31)

# 单帧上限：正常 640 宽 15 fps 的 JPEG 只有几十 KB，超过这个量一定是丢帧后
# 的分帧错乱，宁可丢弃缓冲区重新同步。
MAX_BUFFER_BYTES = 8 * 1024 * 1024


def validate_lane(lane: str) -> str:
    """把 lane 名规范成已知的相机。未知名字直接报错，不猜。"""
    if lane not in LANES:
        raise ValueError(f"unknown camera lane {lane!r}; expected one of {sorted(LANES)}")
    return lane


def rtsp_url(host: str, lane: str, port: int = DEFAULT_PORT) -> str:
    """供应商 RTSP 地址。host 为空时报错，避免拼出 `rtsp://:8554/...`。"""
    validate_lane(lane)
    if not host:
        raise ValueError("camera host must not be empty")
    if not isinstance(port, int) or isinstance(port, bool) or not 1 <= port <= 65535:
        raise ValueError(f"camera port must be an int in [1, 65535], got {port!r}")
    return f"rtsp://{host}:{port}/video{LANES[lane]}"


def _int_in_range(value, name: str, low: int, high: int) -> int:
    if isinstance(value, bool) or not isinstance(value, int) or not low <= value <= high:
        raise ValueError(f"camera {name} must be an int in [{low}, {high}], got {value!r}")
    return value


def validate_options(fps: int = DEFAULT_FPS, max_width: int = DEFAULT_MAX_WIDTH,
                     quality: int = DEFAULT_QUALITY) -> dict:
    """取流参数区间校验。越界抛 ValueError，不 clamp。"""
    return {
        "fps": _int_in_range(fps, "fps", *FPS_RANGE),
        "max_width": _int_in_range(max_width, "max_width", *WIDTH_RANGE),
        "quality": _int_in_range(quality, "quality", *QUALITY_RANGE),
    }


def ffmpeg_command(url: str, fps: int = DEFAULT_FPS, max_width: int = DEFAULT_MAX_WIDTH,
                   quality: int = DEFAULT_QUALITY) -> list:
    """拉 RTSP(H.265) 并输出 MJPEG 到 stdout 的 argv。

    用 argv 列表而不是 shell 字符串：地址里不会出现需要转义的字符，也不给注入留口子。
    `-rtsp_transport tcp` 是必须的——UDP 在实验室 Wi-Fi 上丢包会直接花屏。
    """
    options = validate_options(fps, max_width, quality)
    return [
        "ffmpeg", "-nostdin", "-hide_banner", "-loglevel", "error",
        "-rtsp_transport", "tcp", "-fflags", "nobuffer", "-flags", "low_delay",
        "-i", str(url), "-an",
        "-vf", f"fps={options['fps']},scale='min({options['max_width']},iw)':-2",
        "-q:v", str(options["quality"]),
        "-f", "image2pipe", "-vcodec", "mjpeg", "pipe:1",
    ]


class MjpegSplitter:
    """把 ffmpeg 的字节流切成一张张完整 JPEG。

    不做逐帧校验（那是解码器的事），只保证交给发布端的一定是 `FFD8 ... FFD9`
    的完整帧——半帧发到 DDS 上会让画布一直等下一帧。
    """

    SOI = b"\xff\xd8"
    EOI = b"\xff\xd9"

    def __init__(self, max_buffer: int = MAX_BUFFER_BYTES):
        self._buffer = bytearray()
        self._max_buffer = max_buffer
        self.dropped_bytes = 0

    def feed(self, chunk: bytes) -> list:
        if chunk:
            self._buffer.extend(chunk)
        frames = []
        while True:
            start = self._buffer.find(self.SOI)
            if start < 0:
                # 没有帧头，只留最后一个字节：它可能是被截断的 0xFF。
                self.dropped_bytes += max(0, len(self._buffer) - 1)
                self._buffer[:] = self._buffer[-1:]
                break
            if start:
                self.dropped_bytes += start
                del self._buffer[:start]
            end = self._buffer.find(self.EOI, 2)
            if end < 0:
                if len(self._buffer) > self._max_buffer:
                    # 缓冲区已经超过单帧上限，说明永远等不到帧尾；整段丢弃重新同步。
                    self.dropped_bytes += len(self._buffer)
                    self._buffer.clear()
                break
            frames.append(bytes(self._buffer[:end + 2]))
            del self._buffer[:end + 2]
        return frames

    @property
    def pending_bytes(self) -> int:
        return len(self._buffer)


# JPEG 里带尺寸的 SOF 标记：C0-CF 中除 C4(DHT)、C8(JPG)、CC(DAC) 之外都是 SOF。
_SOF_MARKERS = {0xC0, 0xC1, 0xC2, 0xC3, 0xC5, 0xC6, 0xC7,
                0xC9, 0xCA, 0xCB, 0xCD, 0xCE, 0xCF}


def jpeg_dimensions(frame: bytes):
    """读 JPEG 的 (width, height)，读不出来返回 None。

    比让 ffmpeg 额外打印分辨率再解析日志更可靠：尺寸就在帧里，不需要第二个进程。
    """
    if not frame or frame[:2] != MjpegSplitter.SOI:
        return None
    index = 2
    total = len(frame)
    while index + 3 < total:
        if frame[index] != 0xFF:
            index += 1
            continue
        marker = frame[index + 1]
        if marker in (0xD8, 0xD9) or 0xD0 <= marker <= 0xD7:
            index += 2
            continue
        if index + 4 > total:
            return None
        (length,) = struct.unpack(">H", frame[index + 2:index + 4])
        if length < 2:
            return None
        if marker in _SOF_MARKERS:
            if index + 9 > total:
                return None
            height, width = struct.unpack(">HH", frame[index + 5:index + 9])
            return (width, height) if width and height else None
        index += 2 + length
    return None


def declaration(url: str, lane: str, topic: str, *, width=None, height=None,
                config=None) -> list:
    """这一路的 `motus.camera/1` 声明。

    `width`/`height` 在拿到第一帧之前是 null —— 出厂没给分辨率，猜一个会让下游
    按错误尺寸算像素偏移。拿到首帧后再用实测值覆盖。
    """
    validate_lane(lane)
    if not topic:
        raise ValueError("camera declaration needs the ROS topic it publishes on")
    from common.camera_info import build

    config = dict(config or {})
    return [build(
        topic=topic,
        format="image/jpeg",
        id=f"deep_robotics/lynx_m20/{lane}",
        width=width,
        height=height,
        distortion_model=config.get("distortion_model", "unknown"),
        D=config.get("D"),
        K=config.get("K"),
        half_fov_rad=config.get("half_fov_rad"),
        half_fov_v_rad=config.get("half_fov_v_rad"),
        source=config.get("source") or ("manual" if config.get("K") or config.get("half_fov_rad") else "unknown"),
        measured_on=config.get("measured_on", ""),
        pipeline=[f"deep_robotics/lynx_m20/{lane}"],
        vendor={
            "transport": "rtsp",
            "source_codec": SOURCE_CODEC,
            "source_rtsp": url,
            "note": ("供应商只提供 H.265 over RTSP；本卡用 ffmpeg 解码后以 image/jpeg 发布，"
                     "width/height 为实测输出尺寸。出厂未给内参，fov/K 留空直到实测。"),
        },
    )]
