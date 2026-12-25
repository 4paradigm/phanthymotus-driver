"""Shared 3-camera MJPEG relay and on-demand fresh snapshot capture for LimX TRON2."""

from __future__ import annotations

import asyncio
import base64
from datetime import datetime
import io
import logging
import math
import struct
import time
from typing import Any, AsyncIterator, Dict, List, Optional, Sequence, Tuple

import aiohttp

from .config import AppConfig
from .constants import CAMERA_LABELS, CAMERA_ORDER, CAMERA_TOPICS
from .transport import RobotControlError

LOG = logging.getLogger("rua.robot.cameras")

MAX_FRAME_BYTES = 4 * 1024 * 1024
MAX_DIMENSION = 4096
STREAM_FRAME_TIMEOUT_S = 4.0
IDLE_GRACE_S = 10.0
MIN_BBOX_SPAN = 0.02
CROP_JPEG_QUALITY = 90
HALF_SCALE_JPEG_QUALITY = 80
VALID_SCALES = ("full", "half")
WS_FRAME_MAGIC = b"RC"
WS_FRAME_HEADER = struct.Struct(">2sBBHHI")
WS_CAMERA_IDS: Dict[str, int] = {name: idx for idx, name in enumerate(CAMERA_ORDER)}


def encode_ws_camera_frame(
    camera: str,
    scale: str,
    width: int,
    height: int,
    frame_seq: int,
    jpeg_bytes: bytes,
) -> bytes:
    """Pack a camera JPEG frame with a compact 12-byte big-endian binary header."""
    norm_cam = normalize_camera_name(camera)
    norm_scale = normalize_scale(scale)
    cam_id = WS_CAMERA_IDS[norm_cam]
    flags = 1 if norm_scale == "half" else 0
    header = WS_FRAME_HEADER.pack(
        WS_FRAME_MAGIC,
        cam_id,
        flags,
        max(0, min(65535, int(width))),
        max(0, min(65535, int(height))),
        int(frame_seq) & 0xFFFFFFFF,
    )
    return header + jpeg_bytes


def decode_ws_camera_frame(packet: bytes) -> Tuple[str, str, int, int, int, bytes]:
    """Unpack a binary WebSocket camera frame into (camera, scale, width, height, seq, jpeg)."""
    if len(packet) < WS_FRAME_HEADER.size:
        raise ValueError("Truncated WebSocket camera frame")
    magic, cam_id, flags, width, height, seq = WS_FRAME_HEADER.unpack_from(packet, 0)
    if magic != WS_FRAME_MAGIC:
        raise ValueError(f"Invalid WebSocket camera frame magic: {magic!r}")
    if not 0 <= cam_id < len(CAMERA_ORDER):
        raise ValueError(f"Invalid camera id: {cam_id}")
    scale = "half" if (flags & 1) else "full"
    return CAMERA_ORDER[cam_id], scale, width, height, seq, packet[WS_FRAME_HEADER.size :]


def normalize_scale(scale: Optional[str]) -> str:
    if scale is None:
        return "full"
    s = str(scale).strip().lower()
    if s not in VALID_SCALES:
        raise RobotControlError(
            f"不支持的分辨率选项 {scale!r}，可选: full（全分辨率）, half（半分辨率）",
            code="invalid_scale",
        )
    return s


def scale_jpeg(jpeg_bytes: bytes, scale: str) -> Tuple[bytes, Tuple[int, int]]:
    """Return full-res bytes unchanged or half-width/half-height JPEG."""
    s = normalize_scale(scale)
    if s == "full":
        return jpeg_bytes, parse_jpeg_dimensions(jpeg_bytes)
    from PIL import Image

    with Image.open(io.BytesIO(jpeg_bytes)) as img:
        w, h = img.size
        new_w, new_h = max(1, w // 2), max(1, h // 2)
        resized = img.resize((new_w, new_h), Image.Resampling.BILINEAR)
        if resized.mode not in ("RGB", "L"):
            resized = resized.convert("RGB")
        buf = io.BytesIO()
        resized.save(buf, format="JPEG", quality=HALF_SCALE_JPEG_QUALITY)
        return buf.getvalue(), (new_w, new_h)


CAMERA_ALIASES = {
    "left_wrist": "left_wrist",
    "left": "left_wrist",
    "camera_left": "left_wrist",
    "head": "head",
    "top": "head",
    "camera": "head",
    "right_wrist": "right_wrist",
    "right": "right_wrist",
    "camera_right": "right_wrist",
}


def normalize_camera_name(name: str) -> str:
    key = CAMERA_ALIASES.get(str(name).strip().lower())
    if key is None:
        raise RobotControlError(
            f"不支持的相机名称 {name!r}，可选: left_wrist, head, right_wrist",
            code="invalid_camera",
        )
    return key


def parse_jpeg_dimensions(data: bytes) -> Tuple[int, int]:
    """Validate JPEG framing (SOI..EOI) and return (width, height) without full decode."""
    if not (4 <= len(data) <= MAX_FRAME_BYTES) or not data.startswith(b"\xff\xd8") or not data.endswith(b"\xff\xd9"):
        raise ValueError("Invalid JPEG framing or size")
    pos = 2
    dims: Optional[Tuple[int, int]] = None
    n = len(data)
    while pos < n - 2:
        if data[pos] != 0xFF:
            raise ValueError("Invalid JPEG marker prefix")
        while pos < n and data[pos] == 0xFF:
            pos += 1
        if pos >= n:
            break
        marker = data[pos]
        pos += 1
        if marker in (0xD8, 0xD9, 0x00) or 0xD0 <= marker <= 0xD7:
            continue
        if pos + 2 > n:
            break
        length = int.from_bytes(data[pos : pos + 2], "big")
        if length < 2 or pos + length > n - 2:
            raise ValueError("Truncated JPEG segment")
        if marker in (0xC0, 0xC1, 0xC2):
            if length < 8:
                raise ValueError("Truncated SOF segment")
            height = int.from_bytes(data[pos + 3 : pos + 5], "big")
            width = int.from_bytes(data[pos + 5 : pos + 7], "big")
            if not (1 <= width <= MAX_DIMENSION and 1 <= height <= MAX_DIMENSION):
                raise ValueError("Unsupported JPEG dimensions")
            dims = (width, height)
        if marker == 0xDA:
            if dims is None:
                raise ValueError("Missing JPEG dimensions before scan")
            return dims
        pos += length
    if dims is not None:
        return dims
    raise ValueError("Missing JPEG dimensions")


def crop_jpeg(jpeg_bytes: bytes, bbox: Sequence[float]) -> Tuple[bytes, Tuple[int, int], List[int]]:
    if not isinstance(bbox, (list, tuple)) or len(bbox) != 4:
        raise RobotControlError("bbox 必须为 [left, top, right, bottom]", code="invalid_bbox")
    left, top, right, bottom = (float(v) for v in bbox)
    if not all(math.isfinite(v) for v in (left, top, right, bottom)):
        raise RobotControlError("bbox 必须为有限数值", code="invalid_bbox")
    if not (0.0 <= left < right <= 1.0 and 0.0 <= top < bottom <= 1.0):
        raise RobotControlError("bbox 须满足 0 <= left < right <= 1 且 0 <= top < bottom <= 1", code="invalid_bbox")
    if (right - left) < MIN_BBOX_SPAN or (bottom - top) < MIN_BBOX_SPAN:
        raise RobotControlError(f"bbox 宽高至少为 {MIN_BBOX_SPAN}", code="invalid_bbox")
    from PIL import Image

    with Image.open(io.BytesIO(jpeg_bytes)) as img:
        w, h = img.size
        x1 = max(0, min(w - 1, int(math.floor(left * w))))
        y1 = max(0, min(h - 1, int(math.floor(top * h))))
        x2 = max(x1 + 1, min(w, int(math.ceil(right * w))))
        y2 = max(y1 + 1, min(h, int(math.ceil(bottom * h))))
        cropped = img.crop((x1, y1, x2, y2))
        if cropped.mode not in ("RGB", "L"):
            cropped = cropped.convert("RGB")
        buf = io.BytesIO()
        cropped.save(buf, format="JPEG", quality=CROP_JPEG_QUALITY)
        return buf.getvalue(), cropped.size, [x1, y1, x2, y2]


async def _read_multipart_jpeg(reader: aiohttp.MultipartReader) -> Tuple[bytes, Tuple[int, int]]:
    try:
        part = await reader.next()
    except AssertionError as exc:
        raise ValueError("Malformed multipart boundary") from exc
    if not isinstance(part, aiohttp.BodyPartReader):
        raise ValueError("Expected multipart JPEG frame")
    ctype = part.headers.get("Content-Type", "").split(";")[0].strip().lower()
    if ctype and ctype != "image/jpeg":
        raise ValueError(f"Unexpected frame Content-Type: {ctype}")
    buf = bytearray()
    while not part.at_eof():
        chunk = await part.read_chunk(16384)
        if not chunk:
            break
        buf.extend(chunk)
        if len(buf) > MAX_FRAME_BYTES:
            raise ValueError("Camera frame exceeds max size")
    raw = bytes(buf)
    dims = parse_jpeg_dimensions(raw)
    return raw, dims


class CameraRelay:
    """Shared single-upstream MJPEG relay with fan-out and fresh snapshot capture."""

    def __init__(self, name: str, topic: str, stream_url: str, snapshot_url: str) -> None:
        self.name = name
        self.label = CAMERA_LABELS[name]
        self.topic = topic
        self.stream_url = stream_url
        self.snapshot_url = snapshot_url

        self._session: Optional[aiohttp.ClientSession] = None
        self._task: Optional[asyncio.Task] = None
        self._idle_task: Optional[asyncio.Task] = None
        self._viewers = 0
        self._waiters: List[asyncio.Event] = []
        self._stopping = False

        self.frame_seq = 0
        self.last_frame: Optional[bytes] = None
        self._half_cache_seq = -1
        self._half_cache_bytes: Optional[bytes] = None
        self._half_cache_dims: Optional[Tuple[int, int]] = None
        self.width: Optional[int] = None
        self.height: Optional[int] = None
        self.last_frame_at: Optional[float] = None
        self.last_received_wall: Optional[float] = None
        self.frames_received = 0
        self.fps = 0.0
        self._fps_window_start: Optional[float] = None
        self._fps_window_frames = 0
        self.last_error: Optional[str] = None

    def bind_session(self, session: aiohttp.ClientSession) -> None:
        self._session = session

    def _is_streaming(self) -> bool:
        return self._task is not None and not self._task.done()

    def info(self) -> Dict[str, Any]:
        age = None if self.last_frame_at is None else round(max(0.0, time.monotonic() - self.last_frame_at), 3)
        streaming = self._is_streaming()
        available = age is not None and age < 3.0
        state = (
            "streaming"
            if streaming and available
            else "reconnecting"
            if streaming and self.last_error
            else "connecting"
            if streaming
            else "idle"
        )
        return {
            "name": self.name,
            "label": self.label,
            "topic": self.topic,
            "state": state,
            "available": available,
            "viewers": self._viewers,
            "width": self.width,
            "height": self.height,
            "fps": round(self.fps, 1),
            "frames_received": self.frames_received,
            "age_s": age,
            "last_error": self.last_error,
            "stream_path": f"/api/robot/cameras/{self.name}/stream",
            "snapshot_path": f"/api/robot/cameras/{self.name}/snapshot",
        }

    def _record_frame(self, data: bytes, dims: Tuple[int, int]) -> None:
        now = time.monotonic()
        self.last_frame = data
        self.width, self.height = dims
        self.last_frame_at = now
        self.last_received_wall = time.time()
        self.frame_seq += 1
        self.frames_received += 1
        self.last_error = None

        if self._fps_window_start is None:
            self._fps_window_start = now
            self._fps_window_frames = 1
        else:
            self._fps_window_frames += 1
            elapsed = now - self._fps_window_start
            if elapsed >= 1.0:
                self.fps = self._fps_window_frames / elapsed
                self._fps_window_start = now
                self._fps_window_frames = 0

        for waiter in list(self._waiters):
            waiter.set()

    def _ensure_stream_running(self) -> None:
        if self._idle_task is not None and not self._idle_task.done():
            self._idle_task.cancel()
            self._idle_task = None
        if not self._is_streaming() and not self._stopping:
            self._task = asyncio.create_task(self._stream_loop(), name=f"cam_relay_{self.name}")

    def _schedule_idle_stop(self) -> None:
        if self._viewers > 0 or self._stopping:
            return
        if self._idle_task is not None and not self._idle_task.done():
            self._idle_task.cancel()

        async def _stop_after_grace() -> None:
            await asyncio.sleep(IDLE_GRACE_S)
            if self._viewers == 0:
                await self._stop_stream_task()

        self._idle_task = asyncio.create_task(_stop_after_grace(), name=f"cam_idle_{self.name}")

    async def _stop_stream_task(self) -> None:
        if self._task is not None and not self._task.done():
            self._task.cancel()
            await asyncio.gather(self._task, return_exceptions=True)
        self._task = None
        self.fps = 0.0

    async def close(self) -> None:
        self._stopping = True
        if self._idle_task is not None and not self._idle_task.done():
            self._idle_task.cancel()
            await asyncio.gather(self._idle_task, return_exceptions=True)
            self._idle_task = None
        await self._stop_stream_task()
        for waiter in list(self._waiters):
            waiter.set()

    async def _stream_loop(self) -> None:
        while not self._stopping:
            try:
                assert self._session is not None
                timeout = aiohttp.ClientTimeout(total=None, sock_connect=3.0, sock_read=5.0)
                async with self._session.get(
                    self.stream_url,
                    timeout=timeout,
                    allow_redirects=False,
                    auto_decompress=False,
                    headers={"Accept": "multipart/x-mixed-replace"},
                ) as resp:
                    if resp.status != 200:
                        raise ValueError(f"Upstream camera HTTP {resp.status}")
                    reader = aiohttp.MultipartReader.from_response(resp)
                    while not self._stopping:
                        data, dims = await asyncio.wait_for(_read_multipart_jpeg(reader), STREAM_FRAME_TIMEOUT_S)
                        self._record_frame(data, dims)
            except asyncio.CancelledError:
                break
            except Exception as exc:
                self.last_error = f"{type(exc).__name__}: {exc}" if str(exc) else type(exc).__name__
                self.fps = 0.0
                LOG.debug("Camera %s stream error: %s", self.name, self.last_error)
                await asyncio.sleep(1.0)

    async def _get_scaled_frame(self, frame_seq: int, jpeg: bytes, scale: str) -> bytes:
        payload, _ = await self._get_scaled_frame_with_dims(frame_seq, jpeg, scale)
        return payload

    async def _get_scaled_frame_with_dims(
        self,
        frame_seq: int,
        jpeg: bytes,
        scale: str,
    ) -> Tuple[bytes, Tuple[int, int]]:
        if scale == "full":
            dims = (self.width or 0, self.height or 0)
            if dims[0] <= 0 or dims[1] <= 0:
                dims = parse_jpeg_dimensions(jpeg)
            return jpeg, dims
        if self._half_cache_seq == frame_seq and self._half_cache_bytes is not None and self._half_cache_dims is not None:
            return self._half_cache_bytes, self._half_cache_dims
        scaled, dims = await asyncio.to_thread(scale_jpeg, jpeg, "half")
        self._half_cache_seq = frame_seq
        self._half_cache_bytes = scaled
        self._half_cache_dims = dims
        return scaled, dims

    def add_viewer(self, waiter: Optional[asyncio.Event] = None) -> asyncio.Event:
        """Register an active stream viewer and ensure upstream camera relay is running."""
        evt = waiter if waiter is not None else asyncio.Event()
        self._viewers += 1
        self._waiters.append(evt)
        self._ensure_stream_running()
        return evt

    def remove_viewer(self, waiter: asyncio.Event) -> None:
        """Unregister a stream viewer and schedule upstream idle stop when no viewers remain."""
        try:
            self._waiters.remove(waiter)
        except ValueError:
            pass
        self._viewers = max(0, self._viewers - 1)
        if self._viewers == 0:
            self._schedule_idle_stop()

    async def get_latest_scaled_frame(self, scale: str = "full") -> Optional[Tuple[int, bytes, Tuple[int, int]]]:
        """Return (frame_seq, jpeg_bytes, (width, height)) for the most recent cached frame."""
        frame = self.last_frame
        seq = self.frame_seq
        if frame is None or seq <= 0:
            return None
        norm_scale = normalize_scale(scale)
        payload, dims = await self._get_scaled_frame_with_dims(seq, frame, norm_scale)
        return seq, payload, dims

    async def iter_mjpeg(self, *, max_fps: Optional[float] = 5.0, scale: str = "full") -> AsyncIterator[bytes]:
        """Async generator yielding multipart/x-mixed-replace chunks for HTTP streaming."""
        norm_scale = normalize_scale(scale)
        waiter = self.add_viewer()
        min_interval = (1.0 / max_fps) if (max_fps is not None and max_fps > 0) else 0.0
        last_sent_seq = -1
        last_sent_at = 0.0
        try:
            # Immediately push cached recent frame if available for instant UI paint.
            if self.last_frame is not None and self.last_frame_at is not None and (time.monotonic() - self.last_frame_at) < 2.0:
                seq = self.frame_seq
                payload = await self._get_scaled_frame(seq, self.last_frame, norm_scale)
                last_sent_seq = seq
                last_sent_at = time.monotonic()
                yield self._format_mjpeg_part(payload)

            while not self._stopping:
                if self.frame_seq > last_sent_seq and self.last_frame is not None:
                    if min_interval > 0.0:
                        now = time.monotonic()
                        sleep_for = min_interval - (now - last_sent_at)
                        if sleep_for > 0.0:
                            await asyncio.sleep(sleep_for)
                    frame = self.last_frame
                    seq = self.frame_seq
                    if frame is not None and seq > last_sent_seq:
                        payload = await self._get_scaled_frame(seq, frame, norm_scale)
                        last_sent_seq = seq
                        last_sent_at = time.monotonic()
                        yield self._format_mjpeg_part(payload)
                    continue

                waiter.clear()
                try:
                    await asyncio.wait_for(waiter.wait(), timeout=2.0)
                except asyncio.TimeoutError:
                    continue
        finally:
            self.remove_viewer(waiter)

    @staticmethod
    def _format_mjpeg_part(jpeg: bytes) -> bytes:
        header = (
            f"--frame\r\n"
            f"Content-Type: image/jpeg\r\n"
            f"Content-Length: {len(jpeg)}\r\n\r\n"
        ).encode("ascii")
        return header + jpeg + b"\r\n"

    async def capture_fresh(self, *, timeout_s: float = 5.0) -> Tuple[bytes, Tuple[int, int], float]:
        """Capture one guaranteed-fresh post-request JPEG frame."""
        # If the live MJPEG relay is actively delivering frames, wait for the next frame.
        if (
            self._is_streaming()
            and self.last_frame_at is not None
            and (time.monotonic() - self.last_frame_at) < 2.0
        ):
            before_seq = self.frame_seq
            deadline = time.monotonic() + timeout_s
            waiter = asyncio.Event()
            self._waiters.append(waiter)
            try:
                while time.monotonic() < deadline and self._is_streaming():
                    if self.frame_seq > before_seq and self.last_frame is not None and self.width and self.height:
                        return self.last_frame, (self.width, self.height), time.monotonic()
                    waiter.clear()
                    remaining = max(0.05, deadline - time.monotonic())
                    try:
                        await asyncio.wait_for(waiter.wait(), timeout=min(remaining, 1.5))
                    except asyncio.TimeoutError:
                        break
            finally:
                try:
                    self._waiters.remove(waiter)
                except ValueError:
                    pass

        # Otherwise fetch fresh snapshot directly from TRON2 web_video_server (~270ms).
        if self._session is None:
            raise RobotControlError("相机 HTTP 客户端未就绪", code="camera_not_ready", http_status=503)
        req_timeout = aiohttp.ClientTimeout(total=timeout_s, sock_connect=min(3.0, timeout_s), sock_read=timeout_s)
        try:
            async with self._session.get(
                self.snapshot_url,
                timeout=req_timeout,
                allow_redirects=False,
                auto_decompress=False,
            ) as resp:
                if resp.status == 200:
                    data = await resp.read()
                    dims = parse_jpeg_dimensions(data)
                    self._record_frame(data, dims)
                    return data, dims, time.monotonic()
        except Exception as exc:
            LOG.debug("Snapshot endpoint failed for %s (%s); falling back to stream", self.name, exc)

        # Fallback: pull a single frame from MJPEG stream URL.
        try:
            async with self._session.get(
                self.stream_url,
                timeout=req_timeout,
                allow_redirects=False,
                auto_decompress=False,
                headers={"Accept": "multipart/x-mixed-replace"},
            ) as resp:
                if resp.status != 200:
                    raise RobotControlError(
                        f"相机 {self.label} 服务不可用 (HTTP {resp.status})",
                        code="camera_unavailable",
                        http_status=503,
                    )
                reader = aiohttp.MultipartReader.from_response(resp)
                data, dims = await asyncio.wait_for(_read_multipart_jpeg(reader), min(STREAM_FRAME_TIMEOUT_S, timeout_s))
                self._record_frame(data, dims)
                return data, dims, time.monotonic()
        except RobotControlError:
            raise
        except Exception as exc:
            self.last_error = f"{type(exc).__name__}: {exc}"
            raise RobotControlError(
                f"无法从 {self.label} 获取图像: {exc}",
                code="camera_unavailable",
                http_status=503,
            ) from exc


class CameraHub:
    """Manages TRON2's three RGB cameras: left_wrist, head, right_wrist."""

    def __init__(self, config: AppConfig, session: Optional[aiohttp.ClientSession] = None) -> None:
        self.config = config
        self._external_session = session
        self._session: Optional[aiohttp.ClientSession] = session
        self.relays: Dict[str, CameraRelay] = {
            name: CameraRelay(
                name=name,
                topic=CAMERA_TOPICS[name],
                stream_url=config.camera_stream_url(CAMERA_TOPICS[name]),
                snapshot_url=config.camera_snapshot_url(CAMERA_TOPICS[name]),
            )
            for name in CAMERA_ORDER
        }

    async def start(self) -> None:
        if self._session is None:
            self._session = aiohttp.ClientSession(
                trust_env=False,
                timeout=aiohttp.ClientTimeout(total=10),
            )
        for relay in self.relays.values():
            relay.bind_session(self._session)

    async def stop(self) -> None:
        await asyncio.gather(*(relay.close() for relay in self.relays.values()), return_exceptions=True)
        if self._external_session is None and self._session is not None:
            await self._session.close()
            self._session = None

    def get_relay(self, name: str) -> CameraRelay:
        return self.relays[normalize_camera_name(name)]

    def list_info(self) -> List[Dict[str, Any]]:
        return [self.relays[name].info() for name in CAMERA_ORDER]

    async def capture_one(
        self,
        name: str,
        *,
        bbox: Optional[Sequence[float]] = None,
        scale: str = "full",
        timeout_s: float = 5.0,
    ) -> Tuple[Dict[str, Any], bytes]:
        norm_scale = normalize_scale(scale)
        relay = self.get_relay(name)
        jpeg, (orig_w, orig_h), mono = await relay.capture_fresh(timeout_s=timeout_s)
        meta: Dict[str, Any] = {
            "camera": relay.name,
            "label": relay.label,
            "original_width": orig_w,
            "original_height": orig_h,
            "width": orig_w,
            "height": orig_h,
            "scale": norm_scale,
            "bytes": len(jpeg),
            "bbox": None,
            "age_s": round(max(0.0, time.monotonic() - mono), 3),
        }
        if bbox is not None:
            jpeg, (crop_w, crop_h), px_box = await asyncio.to_thread(crop_jpeg, jpeg, bbox)
            meta.update(
                {
                    "width": crop_w,
                    "height": crop_h,
                    "bytes": len(jpeg),
                    "bbox": [float(v) for v in bbox],
                    "crop_pixels": px_box,
                }
            )
        elif norm_scale == "half":
            jpeg, (scaled_w, scaled_h) = await asyncio.to_thread(scale_jpeg, jpeg, "half")
            meta.update(
                {
                    "width": scaled_w,
                    "height": scaled_h,
                    "bytes": len(jpeg),
                }
            )
        return meta, jpeg

    async def capture_many(
        self,
        cameras: Optional[Sequence[str]] = None,
        *,
        bbox: Optional[Sequence[float]] = None,
        scale: str = "full",
        as_base64: bool = False,
        timeout_s: float = 5.0,
    ) -> Dict[str, Any]:
        norm_scale = normalize_scale(scale)
        names = [normalize_camera_name(c) for c in cameras] if cameras else list(CAMERA_ORDER)
        dedup: List[str] = []
        for n in names:
            if n not in dedup:
                dedup.append(n)
        if bbox is not None and len(dedup) != 1:
            raise RobotControlError("bbox 局部裁剪仅支持单相机采集", code="invalid_bbox")

        results = await asyncio.gather(
            *(self.capture_one(n, bbox=bbox, scale=norm_scale, timeout_s=timeout_s) for n in dedup)
        )
        items: List[Dict[str, Any]] = []
        raw_map: Dict[str, bytes] = {}
        for meta, jpeg in results:
            entry = dict(meta)
            if as_base64:
                entry["mime_type"] = "image/jpeg"
                entry["data_base64"] = base64.b64encode(jpeg).decode("ascii")
            else:
                raw_map[meta["camera"]] = jpeg
            items.append(entry)

        payload: Dict[str, Any] = {
            "captured_at": datetime.now().astimezone().isoformat(timespec="milliseconds"),
            "cameras": dedup,
            "images": items,
        }
        if not as_base64:
            payload["raw_bytes"] = raw_map
        return payload
