"""Continuous libav decode in a child process with credentials supplied on stdin."""

import ipaddress
import json
import queue
import struct
import subprocess
import sys
import threading
import time
from importlib import util
from importlib.machinery import EXTENSION_SUFFIXES
from pathlib import Path
from urllib.parse import quote

from deep_robotics.lynx_m20.hikvision_client import positive_id

MAX_FRAME = 8 * 1024 * 1024
CLOSE_STEP_S = 0.5
FRAME_TIMEOUT_S = 8
MJPEG_QSCALE = 5
PYAV_ROOT = Path("/opt/lynx-m20/pyav")
PYAV_VERSION = "15.1.0"
# HIKMICRO 1xx selects physical input 1 (101 main, 102 preview).
# Keep the family check independent of the selected stream profile.
CAMERA_INPUTS = {"inspection_camera": 1}


PREVIEW_SCHEMA = {
    "target_fps": {"type": "integer", "minimum": 1, "maximum": 30, "default": 25},
    "preview_width": {"type": "integer", "minimum": 2, "maximum": 2688, "default": 704},
    "preview_height": {"type": "integer", "minimum": 2, "maximum": 1520, "default": 576},
}


def video_settings(cfg: dict, *, require_transport: bool = True) -> tuple[dict, str, int, int]:
    if require_transport and cfg.get("allow_insecure_rtsp") is not True:
        raise ValueError("plaintext RTSP requires explicit allow_insecure_rtsp approval")
    settings = {}
    for key, rule in PREVIEW_SCHEMA.items():
        value = cfg.get(key, rule["default"])
        if type(value) is not int or not rule["minimum"] <= value <= rule["maximum"]:
            raise ValueError("invalid video setting")
        settings[key] = value
    host = str(ipaddress.IPv4Address(cfg["host"]))
    port = cfg.get("rtsp_port", 554)
    if type(port) is not int or not 1 <= port <= 65535:
        raise ValueError("invalid RTSP port")
    channel = positive_id(cfg.get("rtsp_channel_id"))
    if CAMERA_INPUTS.get(cfg.get("camera_name")) != channel // 100:
        raise ValueError("RTSP channel does not belong to this physical camera")
    return settings, host, port, channel


class VideoError(RuntimeError):
    """Fixed diagnostic safe to expose to the preview operator."""


class DecoderUnavailable(VideoError):
    """An incomplete decoder installation cannot be fixed by reconnecting RTSP."""

    EXIT_CODE = 78
    MESSAGE = "offline PyAV decoder unavailable"


class DecoderCleanupError(VideoError):
    """Hand an incompletely started decoder back to its owner for stop()."""

    def __init__(self, video):
        super().__init__("RTSP decoder startup failed; RTSP decoder did not stop")
        self.video = video


class Video:
    """One camera owns one decoder, one reader and one replaceable frame slot."""

    @staticmethod
    def decoder_available() -> bool:
        # Compose always mounts a directory, empty on robots without the optional wheel.
        try:
            if not PYAV_ROOT.is_dir():
                return util.find_spec("av") is not None  # Local development outside Compose.
            return (
                (PYAV_ROOT / "av" / "__init__.py").is_file()
                and (PYAV_ROOT / "av" / ("_core" + EXTENSION_SUFFIXES[0])).is_file()
                and (PYAV_ROOT / f"av-{PYAV_VERSION}.dist-info" / "RECORD").is_file()
                and any((PYAV_ROOT / "av.libs").glob("*avcodec*"))
            )
        except OSError:
            return False

    def __init__(self, cfg, credentials):
        settings, host, port, channel = video_settings(cfg)
        # libav opens the URL inside the child. Neither ps nor a subprocess
        # error can expose authentication. The child has no inherited stderr.
        command = [sys.executable, "-m", "deep_robotics.lynx_m20.hikvision_video"]
        manifest = json.dumps(
            {
                "settings": settings,
                "host": host,
                "port": port,
                "channel": channel,
                "credentials": credentials,
            }
        )
        self.pending = queue.Queue(maxsize=1)
        self.closed = threading.Event()
        self.close_lock = threading.Lock()
        self.frames = self.overwritten = 0
        self.started = time.monotonic()
        self.last = None
        self.process = subprocess.Popen(
            command,
            stdin=subprocess.PIPE,
            stdout=subprocess.PIPE,
            stderr=subprocess.DEVNULL,
            bufsize=0,
        )
        try:
            remaining = memoryview(manifest.encode("utf-8"))
            while remaining:
                sent = self.process.stdin.write(remaining)
                if not sent:
                    raise OSError("decoder input closed")
                remaining = remaining[sent:]
            self.process.stdin.close()
            self.reader = threading.Thread(
                target=self._read, daemon=True, name=f"hikvision-video-{channel}"
            )
            self.reader.start()
        except BaseException as startup:
            try:
                self.close()
            except Exception as cleanup:
                if not isinstance(startup, Exception):
                    raise startup from cleanup
                raise DecoderCleanupError(self) from startup
            raise

    def _read_exact(self, size: int) -> bytes:
        data = bytearray()
        while len(data) < size:
            if self.closed.is_set():
                raise EOFError
            chunk = self.process.stdout.read(min(size - len(data), 65536))
            if not chunk:
                raise EOFError
            data.extend(chunk)
        return bytes(data)

    def _read(self) -> None:
        try:
            while not self.closed.is_set():
                (size,) = struct.unpack("!I", self._read_exact(4))
                if not 0 < size <= MAX_FRAME:
                    return
                frame = self._read_exact(size)
                captured = time.monotonic()
                self.frames += 1
                self.last = captured
                try:
                    self.pending.put_nowait((frame, captured))
                except queue.Full:
                    try:
                        self.pending.get_nowait()
                        self.overwritten += 1
                    except queue.Empty:
                        pass
                    # The reader is the only producer.
                    self.pending.put_nowait((frame, captured))
        except (EOFError, OSError, ValueError):
            return
        finally:
            # Only the reader may close its pipe, even if stop() timed out.
            self.process.stdout.close()

    def next_frame(self, timeout=0.2):
        try:
            return self.pending.get(timeout=timeout)
        except queue.Empty:
            status = self.process.poll()
            if status == DecoderUnavailable.EXIT_CODE:
                raise DecoderUnavailable(DecoderUnavailable.MESSAGE)
            if status is not None:
                raise VideoError("RTSP decoder exited")
            if not self.reader.is_alive():
                raise VideoError("RTSP reader exited")
            since = self.started if self.last is None else self.last
            if time.monotonic() - since >= FRAME_TIMEOUT_S:
                raise VideoError("RTSP frame timeout")
            return None

    def close(self):
        with self.close_lock:
            self._close()

    def _close(self):
        self.closed.set()
        reader = getattr(self, "reader", None)
        try:
            if self.process.poll() is None:
                try:
                    self.process.terminate()
                except ProcessLookupError:
                    pass
                try:
                    self.process.wait(timeout=CLOSE_STEP_S)
                except subprocess.TimeoutExpired:
                    try:
                        self.process.kill()
                    except ProcessLookupError:
                        pass
                    try:
                        self.process.wait(timeout=CLOSE_STEP_S)
                    except subprocess.TimeoutExpired:
                        raise RuntimeError("RTSP decoder did not stop") from None
            if reader is not None and reader.ident is not None:
                reader.join(timeout=CLOSE_STEP_S)
                if reader.is_alive():
                    raise RuntimeError("RTSP reader did not stop")
        finally:
            # Startup can fail before a reader takes ownership.
            if reader is None or reader.ident is None:
                self.process.stdout.close()
            if not self.process.stdin.closed:
                self.process.stdin.close()


def _load_av():
    """Load only the av package in the decoder child. Never put the mount on sys.path."""
    if not PYAV_ROOT.is_dir():
        import av

        return av
    spec = util.spec_from_file_location("av", PYAV_ROOT / "av" / "__init__.py")
    av = util.module_from_spec(spec)
    sys.modules["av"] = av  # PyAV imports its own submodules by absolute name.
    spec.loader.exec_module(av)
    if av.__version__ != PYAV_VERSION:
        raise ImportError
    return av


def decode() -> None:
    """The only process importing libav; no impact on other Cards' logging."""
    from fractions import Fraction

    try:
        av = _load_av()
    except Exception:
        sys.exit(DecoderUnavailable.EXIT_CODE)

    av.logging.set_level(av.logging.PANIC)
    data = json.loads(sys.stdin.buffer.read())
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
                sys.stdout.buffer.write(struct.pack("!I", len(raw)))
                sys.stdout.buffer.write(raw)
                sys.stdout.buffer.flush()


if __name__ == "__main__":
    try:
        decode()
    except Exception:
        # Exceptions from libav can embed the full input URL.
        sys.exit(1)
