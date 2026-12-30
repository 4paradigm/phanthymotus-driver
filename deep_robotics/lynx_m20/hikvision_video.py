"""Continuous libav decode in a child process with credentials supplied on stdin."""

import ipaddress
import json
import struct
import subprocess
import sys
import threading
import time
from contextlib import closing, suppress
from importlib import util
from urllib.parse import quote

FRAME_HEADER = struct.Struct("!IHH")  # JPEG byte length and encoded width/height
MAX_FRAME = 8 * 1024 * 1024
CLOSE_STEP_S = 0.5
FRAME_TIMEOUT_S = 8
MJPEG_QSCALE = 5
AUTH, CHANNEL, CONNECTION, CODEC = 71, 72, 73, 74
EXIT_ERRORS = {
    AUTH: "RTSP authentication or access denied",
    CHANNEL: "RTSP channel not found",
    CONNECTION: "RTSP connection failed",
    CODEC: "RTSP video decode or encode failed",
}
PREVIEW_SCHEMA = {
    "target_fps": {"type": "integer", "minimum": 1, "maximum": 30, "default": 25},
    "preview_width": {"type": "integer", "minimum": 2, "maximum": 2688, "default": 704},
    "preview_height": {"type": "integer", "minimum": 2, "maximum": 1520, "default": 576},
}


def video_settings(cfg: dict) -> dict:
    settings = {}
    for key, rule in PREVIEW_SCHEMA.items():
        value = cfg.get(key, rule["default"])
        if type(value) is not int or not rule["minimum"] <= value <= rule["maximum"]:
            raise ValueError("invalid video setting")
        settings[key] = value
    host = str(ipaddress.IPv4Address(cfg["host"]))
    port = cfg.get("rtsp_port", 554)
    channel = cfg.get("rtsp_channel_id")
    if type(port) is not int or not 1 <= port <= 65535:
        raise ValueError("invalid RTSP port")
    # Only physical input 1 (101 main, 102 preview) is visible light.
    if type(channel) is not int or channel // 100 != 1:
        raise ValueError("invalid visible-light channel")
    return dict(settings=settings, host=host, port=port, channel=channel)


class VideoError(RuntimeError):
    """Fixed diagnostic safe to expose to the preview operator."""


class DecoderUnavailable(VideoError):
    """An incomplete decoder installation cannot be fixed by reconnecting RTSP."""

    EXIT_CODE = 78
    MESSAGE = "PyAV decoder unavailable"


def check_decoder() -> None:
    """Check availability before reading credentials. Only the child imports libav."""
    if util.find_spec("av") is None:
        raise DecoderUnavailable(DecoderUnavailable.MESSAGE)


class Video:
    """The camera worker owns the process. Only the reader drains its stdout."""

    def __init__(self):
        self.available = threading.Condition()
        self.pending = None
        self.frames = self.overwritten = 0
        self.reader = threading.Thread(target=self._read, daemon=True, name="hikvision-reader")
        self.process = subprocess.Popen(
            [sys.executable, "-m", "deep_robotics.lynx_m20.hikvision_video"],
            stdin=subprocess.PIPE, stdout=subprocess.PIPE, stderr=subprocess.DEVNULL,
        )

    def _read(self):
        # Drain continuously, even when the Core bridge is busy publishing.
        with closing(self.process.stdout) as pipe:
            try:
                while header := pipe.read(FRAME_HEADER.size):
                    size, width, height = FRAME_HEADER.unpack(header)
                    if not 0 < size <= MAX_FRAME:
                        return
                    frame = pipe.read(size)
                    if len(frame) != size:
                        return
                    with self.available:
                        if self.pending is not None:
                            self.overwritten += 1
                        self.frames += 1
                        self.last = time.monotonic()
                        self.pending = (frame, (width, height), self.last)
                        self.available.notify()
            except (OSError, struct.error):
                return

    def samples(self, manifest, credentials, cancel):
        # The owner can close us even if writing the manifest or starting the reader fails.
        settings = manifest["settings"]
        self.last = time.monotonic()
        with closing(self.process.stdin) as pipe:
            pipe.write(json.dumps(dict(manifest, credentials=credentials)).encode())
        self.reader.start()
        while not cancel.is_set():
            with self.available:
                if self.available.wait_for(lambda: self.pending is not None, 0.2):
                    sample, self.pending = self.pending, None
                elif not self.reader.is_alive():
                    break
                elif time.monotonic() - self.last >= FRAME_TIMEOUT_S:
                    raise VideoError("RTSP frame timeout")
                else:
                    continue
            frame, (width, height), _ = sample
            if not (frame.startswith(b"\xff\xd8") and frame.endswith(b"\xff\xd9")
                    and 2 <= width <= settings["preview_width"] and 2 <= height <= settings["preview_height"]):
                raise VideoError("invalid preview frame")
            yield sample
        if cancel.is_set():
            return
        try:
            status = self.process.wait(timeout=0.05)  # EOF may precede exit.
        except subprocess.TimeoutExpired:
            raise VideoError("RTSP reader exited") from None
        if status == DecoderUnavailable.EXIT_CODE:
            raise DecoderUnavailable(DecoderUnavailable.MESSAGE)
        raise VideoError(EXIT_ERRORS.get(status, "RTSP decoder exited"))

    def close(self):
        for signal in (self.process.terminate, self.process.kill):
            if self.process.poll() is not None:
                break
            with suppress(ProcessLookupError):
                signal()
            with suppress(subprocess.TimeoutExpired):
                self.process.wait(timeout=CLOSE_STEP_S)
                break
        else:
            raise RuntimeError("RTSP decoder did not stop")
        if self.reader.ident is None:
            self.process.stdout.close()
        else:
            self.reader.join(timeout=CLOSE_STEP_S)
            if self.reader.is_alive():
                raise RuntimeError("RTSP reader did not stop")


def decode() -> None:
    """The only process importing libav; no impact on other Cards' logging."""
    data = json.loads(sys.stdin.buffer.read())
    try:
        import av
    except Exception:
        sys.exit(DecoderUnavailable.EXIT_CODE)

    av.logging.set_level(av.logging.PANIC)
    try:
        _stream(av, data)
    except (av.error.HTTPUnauthorizedError, av.error.HTTPForbiddenError):
        sys.exit(AUTH)
    except av.error.HTTPNotFoundError:
        sys.exit(CHANNEL)
    except (ConnectionError, TimeoutError, av.error.ExitError):
        sys.exit(CONNECTION)
    except (av.error.InvalidDataError, av.error.DecoderNotFoundError, av.error.EncoderNotFoundError):
        sys.exit(CODEC)


def _stream(av, data):
    from fractions import Fraction

    settings = data["settings"]
    user, password = (quote(value, safe="") for value in data["credentials"])
    url = f"rtsp://{user}:{password}@{data['host']}:{data['port']}/Streaming/Channels/{data['channel']}"
    with av.open(
        url,
        format="rtsp",
        timeout=(4, 3),  # PyAV open/read seconds. Either timeout enters bounded reconnect.
        options={
            "rtsp_transport": "tcp",
            "allowed_media_types": "video",
            "analyzeduration": "200000",
            "probesize": "65536",
        },
    ) as source:
        stream = source.streams.video[0]
        stream.codec_context.thread_count = 2
        encoder = None
        origin_ns = time.monotonic_ns()
        last_bucket = -1
        count = 0
        for frame in source.decode(stream):
            # PTS can disappear or reset. Only arrival time controls output cadence.
            elapsed_ns = time.monotonic_ns() - origin_ns
            bucket = elapsed_ns * settings["target_fps"] // 1_000_000_000
            if bucket == last_bucket:
                continue
            last_bucket = bucket
            ratio = min(
                1,
                settings["preview_width"] / frame.width,
                settings["preview_height"] / frame.height,
            )
            width = max(2, int(frame.width * ratio) // 2 * 2)
            height = max(2, int(frame.height * ratio) // 2 * 2)
            if encoder is None or (encoder.width, encoder.height) != (width, height):
                encoder = av.CodecContext.create("mjpeg", "w")
                encoder.width, encoder.height = width, height
                encoder.pix_fmt = "yuvj420p"
                encoder.time_base = Fraction(1, settings["target_fps"])
                encoder.thread_count = 1
                encoder.qmin = encoder.qmax = MJPEG_QSCALE
                encoder.open()
            output = frame.reformat(width=width, height=height, format="yuvj420p")
            output.pts, output.time_base = count, encoder.time_base
            count += 1
            for packet in encoder.encode(output):
                raw = bytes(packet)
                if len(raw) > MAX_FRAME:
                    raise ValueError("encoded frame too large")
                sys.stdout.buffer.write(FRAME_HEADER.pack(len(raw), width, height))
                sys.stdout.buffer.write(raw)
                sys.stdout.buffer.flush()


if __name__ == "__main__":
    try:
        decode()
    except Exception:
        # Exceptions from libav can embed the full input URL.
        sys.exit(1)
