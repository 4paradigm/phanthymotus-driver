"""Fresh front-camera photos with validated JPEGs and no-clobber commits."""

from contextlib import contextmanager, ExitStack
from datetime import datetime
from io import BytesIO
import math
import os
from pathlib import Path
import re
import stat
import subprocess
import time
from uuid import uuid4
import warnings

from PIL import Image, ImageFile

from common.vendor_runtime import action_schema, tool


_MEDIA_NAME = re.compile(r"[A-Za-z0-9][A-Za-z0-9._-]{0,99}")
_RESERVED = re.compile(r"(?:CON|PRN|AUX|NUL|COM[1-9]|LPT[1-9])(?:\.|$)", re.I)


def validate_jpeg(data, timeout_s=2.0):
    # LOAD_TRUNCATED_IMAGES is deliberately never enabled. verify() alone is
    # insufficient for JPEG: load() must also decode the complete pixel stream.
    if not data.startswith(b"\xff\xd8") or not data.endswith(b"\xff\xd9"):
        raise ValueError("Incomplete JPEG frame")
    if ImageFile.LOAD_TRUNCATED_IMAGES:
        raise ValueError("Strict JPEG decoding is disabled")
    with warnings.catch_warnings():
        warnings.simplefilter("error", UserWarning)
        with Image.open(BytesIO(data)) as image:
            if image.format != "JPEG":
                raise ValueError("Expected JPEG")
            image.verify()
        with Image.open(BytesIO(data)) as image:
            image.load()
            if min(image.size) <= 0:
                raise ValueError("Empty JPEG image")
    # libjpeg (and therefore Pillow) can conceal missing entropy-coded blocks
    # when a damaged producer supplies an early EOI. Reject FFmpeg diagnostics
    # as well as a nonzero exit; never persist a concealed partial image.
    result = subprocess.run([
        "ffmpeg", "-nostdin", "-hide_banner", "-loglevel", "error",
        "-xerror", "-err_detect", "explode", "-threads", "1",
        "-f", "image2pipe", "-vcodec", "mjpeg", "-i", "pipe:0",
        "-an", "-f", "null", "-",
    ], input=data, stdout=subprocess.DEVNULL, stderr=subprocess.PIPE,
        timeout=timeout_s, check=False)
    if result.returncode or result.stderr.strip():
        raise ValueError("JPEG decode validation failed: " +
                         result.stderr[:300].decode("utf-8", "replace"))


@contextmanager
def photo_directory(root):
    """Pin each directory; never follow symlinks or Windows reparse points.

    POSIX operations stay relative to pinned directory fds. On Windows handles
    deny FILE_SHARE_DELETE so checked ancestors cannot be swapped during commit.
    """
    if ".." in root.parts:
        raise ValueError("Output directory must not contain '..'")
    root = Path(os.path.abspath(root))
    parts = root.parts[1:] + ("photos",)
    with ExitStack() as stack:
        current = Path(root.anchor)
        if os.name == "posix":
            flags = os.O_RDONLY | os.O_DIRECTORY | os.O_NOFOLLOW
            fd = os.open(current, flags)
            stack.callback(os.close, fd)
            for part in parts:
                try:
                    fd = os.open(part, flags, dir_fd=fd)
                except FileNotFoundError:
                    try:
                        os.mkdir(part, mode=0o755, dir_fd=fd)
                    except FileExistsError:
                        pass
                    fd = os.open(part, flags, dir_fd=fd)
                stack.callback(os.close, fd)
                current /= part
            yield current, fd
        elif os.name == "nt":
            import ctypes
            from ctypes import wintypes
            kernel = ctypes.WinDLL("kernel32", use_last_error=True)
            create = kernel.CreateFileW
            create.argtypes = [wintypes.LPCWSTR, wintypes.DWORD, wintypes.DWORD,
                               wintypes.LPVOID, wintypes.DWORD, wintypes.DWORD, wintypes.HANDLE]
            create.restype = wintypes.HANDLE
            close = kernel.CloseHandle
            close.argtypes = [wintypes.HANDLE]
            for part in (None, *parts):
                if part is not None:
                    current /= part
                handle = create(str(current), 0, 3, None, 3, 0x02200000, None)
                if handle == wintypes.HANDLE(-1).value and ctypes.get_last_error() == 2 and part is not None:
                    try:
                        current.mkdir(mode=0o755)
                    except FileExistsError:
                        pass
                    handle = create(str(current), 0, 3, None, 3, 0x02200000, None)
                if handle == wintypes.HANDLE(-1).value:
                    raise ctypes.WinError(ctypes.get_last_error())
                stack.callback(close, handle)
                info = current.lstat()
                if (not stat.S_ISDIR(info.st_mode)
                        or info.st_file_attributes & stat.FILE_ATTRIBUTE_REPARSE_POINT):
                    raise ValueError("Symlink/reparse output directory is forbidden")
            yield current, None
        else:
            raise RuntimeError("Atomic capture is unsupported on this platform")


def atomic_photo(root, name, data):
    with photo_directory(root) as (directory, directory_fd):
        temporary = f".capture-{uuid4().hex}.tmp"
        options = {"dir_fd": directory_fd} if directory_fd is not None else {}
        source = temporary if options else directory / temporary
        target = name if options else directory / name
        fd = os.open(source, os.O_WRONLY | os.O_CREAT | os.O_EXCL, 0o644, **options)
        try:
            output = os.fdopen(fd, "wb")
            fd = None
            with output:
                output.write(data)
                output.flush()
                os.fsync(output.fileno())
            # link is an atomic create-if-absent on both NTFS and POSIX. Never
            # fall back to replace/rename: a competing target must survive.
            if options:
                os.link(source, target, src_dir_fd=directory_fd,
                        dst_dir_fd=directory_fd, follow_symlinks=False)
            else:
                os.link(source, target)
        finally:
            if fd is not None:
                os.close(fd)
            try:
                os.unlink(source, **options)
            except FileNotFoundError:
                pass
        return directory / name


class VisionCapturePlugin:
    def __init__(self, config, camera):
        self.camera = camera
        output_dir = ((os.environ.get("M20_VISION_CAPTURE_OUTPUT_DIR") or "").strip()
                      or config.get("output_dir")
                      or "/opt/phanthy-motus/data/vision_capture")
        self._output_dir = Path(output_dir).expanduser()
        self._timeout_s = float(config.get("timeout_s", 5.0))
        if not math.isfinite(self._timeout_s) or not 0 < self._timeout_s <= 30:
            raise ValueError("vision_capture.timeout_s must be in (0, 30]")

    def get_tool(self):
        schema = action_schema({
            "capture_photo": (["photo_name"], "Capture one fresh front-camera JPEG; name is optional."),
            "info": ([], "Show source and output directory."),
            "start": ([], "Ready the capture card; start camera_front separately."),
            "stop": ([], "Leave the shared camera stream unchanged."),
        }, {"photo_name": {"type": "string", "description": "Optional JPG file name without .jpg"}})
        schema["additionalProperties"] = False
        return tool("vision_capture", "actuator", "Capture fresh M20/M20 Pro front-camera JPEG photos", schema)

    def start(self):
        return {"state": "ready"}

    def stop(self):
        return {"state": "idle"}

    def _source(self):
        return {"camera": "front", "name": "M20 built-in front camera",
                "topic": self.camera.topic_out[0]["topic"]}

    def _capture_photo(self, args):
        requested_at = time.monotonic()
        try:
            if set(args) - {"action", "photo_name", "_tool_name"}:
                raise ValueError("Only photo_name is accepted; output paths are configured by the operator")
            stem = args.get("photo_name")
            if stem is not None and stem != "":
                if (not isinstance(stem, str) or not _MEDIA_NAME.fullmatch(stem)
                        or ".." in stem or stem.lower().endswith((".", ".jpg")) or _RESERVED.match(stem)):
                    raise ValueError("photo_name must be a safe 1-100 character filename stem")
            else:
                stem = f"IMG_{datetime.now():%Y%m%d_%H%M%S_%f}_{uuid4().hex}"
            data, received, _ = self.camera.capture_frame(requested_at, self._timeout_s)
            remaining = requested_at + self._timeout_s - time.monotonic()
            if remaining <= 0:
                raise TimeoutError("Capture timed out before JPEG validation")
            validate_jpeg(data, timeout_s=min(2.0, remaining))
            if time.monotonic() >= requested_at + self._timeout_s:
                raise TimeoutError("Capture timed out before writing photo")
            path = atomic_photo(self._output_dir, f"{stem}.jpg", data)
            return {"ok": True, "media_type": "photo", "file_path": str(path),
                    "captured_at": datetime.now().astimezone().isoformat(timespec="milliseconds"),
                    "frame_age_s": round(time.monotonic() - received, 3)}
        except Exception as exc:
            return {"ok": False, "code": "CAPTURE_FAILED", "message": str(exc)}

    def dispatch(self, action, args):
        if action == "capture_photo":
            return self._capture_photo(args)
        if action == "start":
            return self.start()
        if action == "stop":
            return self.stop()
        if action == "info":
            status = self.camera.stream_status()
            ready = status.get("stream_state") == "running"
            return {"ok": ready, "state": "ready" if ready else "waiting_for_camera",
                    "source": self._source(), "output_dir": str(self._output_dir),
                    "photos_dir": str(self._output_dir / "photos")}
        return None
