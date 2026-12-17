"""Independent on-demand 15 Hz Depth camera cards (image/depth-zlib) via TRON2 read-only bridge.

All 3 depth channels publish sensor_msgs/msg/CompressedImage with:
  format = "16UC1; compressedDepth zlib"
  topic_out format = "image/depth-zlib" (NEVER deprecated image/depth-z16)
  decompressed payload = byte-exact 614,400 bytes (480x640 little-endian uint16 mm)
  invalid values [0, 65535] rejected if entire frame is invalid.
"""

from __future__ import annotations

import array
import asyncio
import inspect
import sys
import time
import zlib
from typing import Any, Dict, List, Optional, Tuple

from common import camera_info as common_camera_info
from camera import normalize_distortion_model, _publish_with_stamp

DEPTH_CAMERA_SOURCES: Dict[str, Tuple[str, str, str]] = {
    'camera_depth': ('/limx_tron2/camera_depth', 'head', 'top_depth_optical_frame'),
    'camera_left_depth': ('/limx_tron2/camera_left_depth', 'left_wrist', 'left_depth_optical_frame'),
    'camera_right_depth': ('/limx_tron2/camera_right_depth', 'right_wrist', 'right_depth_optical_frame'),
}

DEPTH_WIDTH = 640
DEPTH_HEIGHT = 480
DEPTH_BYTES = DEPTH_HEIGHT * DEPTH_WIDTH * 2  # 614,400 bytes (<u2 mm)
DEPTH_MSG_FORMAT = '16UC1; compressedDepth zlib'
DEPTH_TOPIC_FORMAT = 'image/depth-zlib'
INVALID_DEPTH_VALUES = (0, 65535)
DEPTH_SCALE_M = 0.001
DEPTH_UNIT = 'mm'

FRAME_TIMEOUT = 3.0
START_TIMEOUT = 8.0
PUBLISH_FPS_LIMIT = 15
PUBLISH_INTERVAL = 1.0 / PUBLISH_FPS_LIMIT


def scale_camera_matrix(k_9: List[float], src_w: int, src_h: int, dst_w: int, dst_h: int) -> List[float]:
    """Proportionally scale 3x3 intrinsic matrix K from (src_w, src_h) to (dst_w, dst_h)."""
    if len(k_9) != 9 or src_w <= 0 or src_h <= 0:
        return list(k_9)
    sx = float(dst_w) / float(src_w)
    sy = float(dst_h) / float(src_h)
    k = [float(v) for v in k_9]
    return [
        k[0] * sx, k[1] * sx, k[2] * sx,
        k[3] * sy, k[4] * sy, k[5] * sy,
        k[6], k[7], k[8],
    ]


def resize_depth_nearest_u16(
    raw_u16_le: bytes, src_w: int, src_h: int, dst_w: int = DEPTH_WIDTH, dst_h: int = DEPTH_HEIGHT
) -> bytes:
    """Pure-stdlib INTER_NEAREST resize for 16UC1 little-endian depth buffers (e.g. D405 848x480 -> 640x480)."""
    if src_w <= 0 or src_h <= 0 or dst_w <= 0 or dst_h <= 0:
        raise ValueError('Depth dimensions must be positive')
    if len(raw_u16_le) != src_w * src_h * 2:
        raise ValueError(f'Expected {src_w * src_h * 2} bytes for {src_w}x{src_h} uint16 depth')
    if src_w == dst_w and src_h == dst_h:
        return raw_u16_le

    src = array.array('H')
    src.frombytes(raw_u16_le)
    if sys.byteorder != 'little':
        src.byteswap()

    x_map = [min(src_w - 1, int((x + 0.5) * src_w / dst_w)) for x in range(dst_w)]
    y_map = [min(src_h - 1, int((y + 0.5) * src_h / dst_h)) for y in range(dst_h)]

    dst = array.array('H', [0] * (dst_w * dst_h))
    for dy, sy in enumerate(y_map):
        src_row = sy * src_w
        dst_row = dy * dst_w
        for dx, sx in enumerate(x_map):
            dst[dst_row + dx] = src[src_row + sx]

    if sys.byteorder != 'little':
        dst.byteswap()
    return dst.tobytes()


def decode_depth_zlib(depth_zlib: bytes) -> Optional[bytes]:
    """Bound decompression to one exact 640x480 little-endian uint16 frame."""
    if not isinstance(depth_zlib, (bytes, bytearray)) or not depth_zlib:
        return None
    try:
        decompressor = zlib.decompressobj()
        raw = decompressor.decompress(depth_zlib, DEPTH_BYTES + 1)
    except zlib.error:
        return None
    if (len(raw) != DEPTH_BYTES or not decompressor.eof
            or decompressor.unused_data or decompressor.unconsumed_tail):
        return None
    return raw


def validate_depth_zlib(depth_zlib: bytes) -> bool:
    """Verify bounded zlib depth with at least one valid pixel."""
    raw = decode_depth_zlib(depth_zlib)
    if raw is None:
        return False
    arr = array.array('H')
    arr.frombytes(raw)
    if sys.byteorder != 'little':
        arr.byteswap()
    return any(v != 0 and v != 65535 for v in arr)


def compress_depth_u16_le(raw_u16_le: bytes, src_w: int = DEPTH_WIDTH, src_h: int = DEPTH_HEIGHT) -> bytes:
    """Resize (INTER_NEAREST if needed), validate non-empty pixels, and zlib-compress depth."""
    resized = resize_depth_nearest_u16(raw_u16_le, src_w, src_h, DEPTH_WIDTH, DEPTH_HEIGHT)
    if len(resized) != DEPTH_BYTES:
        raise ValueError(f'Depth buffer must be exactly {DEPTH_BYTES} bytes')
    arr = array.array('H')
    arr.frombytes(resized)
    if sys.byteorder != 'little':
        arr.byteswap()
    if not any(v != 0 and v != 65535 for v in arr):
        raise ValueError('Depth frame contains only invalid pixels (0 or 65535)')
    return zlib.compress(resized, level=1)


class DepthCameraStream:
    """Read-only 15 Hz depth camera card backed by Tron4BridgeClient."""

    def __init__(self, card_name: str, topic: str, bridge_cam: str, frame_id: str, publish, bridge) -> None:
        self.card_name = card_name
        self.topic = topic
        self.bridge_cam = bridge_cam
        self.frame_id = frame_id
        self.publish = publish
        self.bridge = bridge

        self.active = False
        self.received_at: Optional[float] = None
        self.last_frame_at: Optional[float] = None
        self.frame_bytes: Optional[int] = None
        self.frames_received = 0
        self.frames_published = 0
        self.bad_frames_skipped = 0
        self.error: Optional[str] = None
        self._measurement_time_verified = False
        self._last_publish_mono: Optional[float] = None
        self._loop = None
        self.first_frame: Optional[asyncio.Event] = None
        self.lock: Optional[asyncio.Lock] = None
        self.epoch = 0

    def camera_info(self) -> Dict[str, Any]:
        meta = self.bridge.get_camera_meta(self.bridge_cam) if self.bridge is not None else None
        rgb_i = meta.get('rgb_intrinsics') if isinstance(meta, dict) else None
        dep_i = meta.get('depth_intrinsics') if isinstance(meta, dict) else None
        ext = meta.get('depth_to_color') if isinstance(meta, dict) else None
        if not isinstance(rgb_i, dict):
            rgb_i = None
        if not isinstance(dep_i, dict):
            dep_i = None
        if not isinstance(ext, dict):
            ext = None
        k_val = None
        if dep_i is not None and isinstance(dep_i.get('K'), list) and len(dep_i['K']) == 9:
            if (dep_i.get('width') != DEPTH_WIDTH or dep_i.get('height') != DEPTH_HEIGHT) and dep_i.get('width') and dep_i.get('height'):
                k_val = scale_camera_matrix(dep_i['K'], int(dep_i['width']), int(dep_i['height']), DEPTH_WIDTH, DEPTH_HEIGHT)
            else:
                k_val = list(dep_i['K'])
        d_val = list(dep_i['D']) if (dep_i is not None and isinstance(dep_i.get('D'), list)) else None
        frame_id = (meta.get('depth_frame_id') if isinstance(meta, dict) else None) or self.frame_id
        source = 'vendor-spec' if k_val is not None else 'unknown'
        dist_model = normalize_distortion_model(dep_i.get('distortion_model')) if dep_i is not None else 'unknown'
        decl = common_camera_info.build(
            topic=self.topic,
            id=f'limx/tron2/{self.bridge_cam}_depth',
            format=DEPTH_TOPIC_FORMAT,
            width=DEPTH_WIDTH,
            height=DEPTH_HEIGHT,
            distortion_model=dist_model,
            D=d_val,
            K=k_val,
            source=source,
            pipeline=['limx/tron2/depth_camera'],
            vendor={
                'frame_id': frame_id,
                'depth_aligned_to_rgb': False,
                'depth_scale_m': DEPTH_SCALE_M,
                'depth_unit': DEPTH_UNIT,
                'invalid_depth_values': list(INVALID_DEPTH_VALUES),
                'ros_distortion_model': dep_i.get('distortion_model') if dep_i is not None else None,
            },
        )
        decl.update({
            'frame_id': frame_id,
            'depth_aligned_to_rgb': False,
            'depth_scale_m': DEPTH_SCALE_M,
            'depth_unit': DEPTH_UNIT,
            'invalid_depth_values': list(INVALID_DEPTH_VALUES),
            'rgb_intrinsics': rgb_i,
            'depth_intrinsics': dep_i,
            'extrinsics': {'depth_to_color': ext} if ext is not None else None,
        })
        return decl

    def info(self) -> Dict[str, Any]:
        age = None if self.last_frame_at is None else max(0.0, time.monotonic() - self.last_frame_at)
        available = self.active and age is not None and age < FRAME_TIMEOUT
        state = ('running' if available
                 else 'reconnecting' if self.active and (self.error or (self.bridge is not None and not self.bridge.connected))
                 else 'starting' if self.active else 'idle')
        return {
            'state': state,
            'read_only': True,
            'active': self.active,
            'available': available,
            'frames_received': self.frames_received,
            'frames_published': self.frames_published,
            'bad_frames_skipped': self.bad_frames_skipped,
            'width': DEPTH_WIDTH,
            'height': DEPTH_HEIGHT,
            'last_frame_bytes': self.frame_bytes,
            'publish_fps_limit': PUBLISH_FPS_LIMIT,
            'received_at': self.received_at,
            'reception_age_seconds': age,
            'measurement_time_verified': bool(available and self._measurement_time_verified),
            'depth_aligned_to_rgb': False,
            'depth_scale_m': DEPTH_SCALE_M,
            'depth_unit': DEPTH_UNIT,
            'invalid_depth_values': list(INVALID_DEPTH_VALUES),
            'last_error': self.error,
            'camera_info': [self.camera_info()],
            'topic_out': [{'topic': self.topic, 'format': DEPTH_TOPIC_FORMAT}],
        }

    def _accept_depth(self, depth_zlib: bytes, now: float, *, stamp_ns: Optional[int] = None) -> None:
        if not self.active:
            return
        self.frames_received += 1
        if not validate_depth_zlib(depth_zlib):
            self.bad_frames_skipped += 1
            return
        # Bridge already paces at 15 Hz; publish every validated frame without secondary throttle jitter.
        stamp_verified = _publish_with_stamp(self.publish, self.topic, depth_zlib, stamp_ns=stamp_ns)
        self.frame_bytes = len(depth_zlib)
        self._last_publish_mono = self.last_frame_at = now
        self.received_at = time.time()
        self.frames_published += 1
        self._measurement_time_verified = bool(stamp_verified)
        self.error = None
        if self.first_frame is not None:
            self.first_frame.set()

    def _on_bridge_pair(self, cam_name, _r_ts, d_ts, _rw, _rh, _rgb_jpeg, depth_zlib, _recv_ns) -> None:
        if not self.active or cam_name != self.bridge_cam:
            return
        now = time.monotonic()
        loop = self._loop
        if loop is not None and not loop.is_closed():
            try:
                loop.call_soon_threadsafe(lambda: self._accept_depth(depth_zlib, now, stamp_ns=d_ts))
                return
            except RuntimeError:
                pass
        self._accept_depth(depth_zlib, now, stamp_ns=d_ts)

    async def call(self, action: str) -> Dict[str, Any]:
        if action == 'info':
            return self.info()
        if action not in ('start', 'stop'):
            raise ValueError('Unsupported depth camera action')
        if self.lock is None:
            self.lock = asyncio.Lock()
        async with self.lock:
            if action == 'stop':
                await self._close()
                return self.info()
            if self.bridge is None:
                raise ValueError('TRON2 read-only bridge client is not configured')
            if not self.active:
                self.active = True
                self.error = None
                self._last_publish_mono = None
                self._loop = asyncio.get_running_loop()
                self.first_frame = asyncio.Event()
                self.epoch += 1
                self.bridge.add_pair_listener(f'depth:{self.topic}', self._on_bridge_pair)
                self.bridge.acquire(f'depth:{self.topic}', need_stream=True)
            epoch, first_frame = self.epoch, self.first_frame
        try:
            await asyncio.wait_for(first_frame.wait(), START_TIMEOUT)
        except asyncio.TimeoutError as exc:
            async with self.lock:
                if epoch == self.epoch:
                    await self._close()
            raise ValueError('Depth camera did not provide a valid frame; check 10.192.1.4 read-only bridge') from exc
        if epoch != self.epoch or not self.info()['available']:
            raise ValueError('Depth camera start was stopped or no recent frame is available')
        return self.info()

    async def _close(self) -> None:
        self.active = False
        self.epoch += 1
        if self.bridge is not None:
            self.bridge.remove_pair_listener(f'depth:{self.topic}')
            if hasattr(self.bridge, 'release_async'):
                await self.bridge.release_async(f'depth:{self.topic}')
            else:
                self.bridge.release(f'depth:{self.topic}')
        if self.first_frame is not None:
            self.first_frame.set()
        self.last_frame_at = self.received_at = None
        self.frame_bytes = None
        self._measurement_time_verified = False
        self._last_publish_mono = None
        self.error = None

    async def close(self) -> None:
        if self.lock is None:
            self.lock = asyncio.Lock()
        async with self.lock:
            await self._close()
