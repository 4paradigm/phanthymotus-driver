"""Independent on-demand RGB relays (15 Hz): bridge-synced with HTTP MJPEG fallback."""
import asyncio
import inspect
import time
import aiohttp

from common import camera_info as common_camera_info

CAMERA_SOURCES = {
    'camera': ('/limx_tron2/camera', '/camera/top/color/image_raw/compressed'),
    'camera_left': ('/limx_tron2/camera_left', '/camera/left/color/image_rect_raw/compressed'),
    'camera_right': ('/limx_tron2/camera_right', '/camera/right/color/image_rect_raw/compressed'),
}
CAMERA_FRAME_IDS = {
    '/limx_tron2/camera': 'tron2_head_camera',
    '/limx_tron2/camera_left': 'tron2_left_wrist_camera',
    '/limx_tron2/camera_right': 'tron2_right_wrist_camera',
}
TOPIC = CAMERA_SOURCES['camera'][0]
MAX_FRAME = 4 * 1024 * 1024
MAX_DIMENSION = 4096
FRAME_TIMEOUT = 3
START_TIMEOUT = 8
PUBLISH_FPS_LIMIT = 15
PUBLISH_INTERVAL = 1.0 / PUBLISH_FPS_LIMIT
BRIDGE_FRESH_S = 1.5


def normalize_distortion_model(model):
    """Map ROS CameraInfo distortion_model strings onto motus.camera/1 enum."""
    raw = str(model or '').strip().lower()
    if raw in ('pinhole', 'plumb_bob', 'rational_polynomial'):
        return 'pinhole'
    if raw in ('fisheye', 'kannala_brandt'):
        return 'fisheye'
    if raw == 'equidistant':
        return 'equidistant'
    return 'unknown'


def is_valid_capture_stamp_ns(stamp_ns):
    """Return True iff stamp_ns is a valid epoch-domain capture timestamp (within +/-60s of wall clock)."""
    if not isinstance(stamp_ns, int) or isinstance(stamp_ns, bool) or stamp_ns <= 0:
        return False
    return abs(time.time_ns() - stamp_ns) <= 60_000_000_000


def _publish_with_stamp(publish, topic, data, stamp_ns=None):
    valid_stamp = stamp_ns if is_valid_capture_stamp_ns(stamp_ns) else None
    if valid_stamp is not None:
        try:
            sig = inspect.signature(publish)
            if 'stamp_ns' in sig.parameters or any(
                p.kind == inspect.Parameter.VAR_KEYWORD for p in sig.parameters.values()
            ):
                publish(topic, data, stamp_ns=valid_stamp)
                return True
        except (TypeError, ValueError):
            pass
    publish(topic, data)
    return False


def jpeg_size(data):
    """Check bounded JPEG framing and declared dimensions; do not re-encode."""
    if not 4 <= len(data) <= MAX_FRAME or not data.startswith(b'\xff\xd8') or not data.endswith(b'\xff\xd9'):
        raise ValueError('Invalid JPEG framing or size')
    pos = 2
    dimensions = None
    while pos < len(data)-2:
        if data[pos] != 0xff:
            raise ValueError('Invalid JPEG header')
        while pos < len(data) and data[pos] == 0xff:
            pos += 1
        if pos >= len(data):
            break
        marker = data[pos]; pos += 1
        if marker in (0xd8, 0xd9, 0x00) or 0xd0 <= marker <= 0xd7:
            raise ValueError('Unexpected JPEG header marker')
        if pos+2 > len(data):
            break
        length = int.from_bytes(data[pos:pos+2], 'big')
        if length < 2 or pos+length > len(data)-2:
            raise ValueError('Truncated JPEG segment')
        if marker in (0xc0, 0xc1, 0xc2):
            if length < 8:
                raise ValueError('Truncated JPEG dimensions')
            height = int.from_bytes(data[pos+3:pos+5], 'big')
            width = int.from_bytes(data[pos+5:pos+7], 'big')
            if not 1 <= width <= MAX_DIMENSION or not 1 <= height <= MAX_DIMENSION:
                raise ValueError('Unsupported JPEG dimensions')
            dimensions = (width, height)
        if marker == 0xda:
            if dimensions is None or pos+length >= len(data)-2:
                raise ValueError('Missing JPEG dimensions or scan')
            return dimensions
        pos += length
    raise ValueError('Missing JPEG scan')


async def next_frame(reader):
    try:
        return await read_frame(reader)
    except AssertionError as exc:
        # aiohttp uses assertions for malformed multipart delimiters/EOF.
        # Treat bad vendor framing as a reconnectable stream failure.
        raise ValueError('Malformed camera multipart framing') from exc


async def read_frame(reader):
    part = await reader.next()
    if not isinstance(part, aiohttp.BodyPartReader):
        raise ValueError('Expected one JPEG multipart frame')
    if part.headers.get('Content-Type', '').split(';')[0].strip().lower() != 'image/jpeg':
        raise ValueError('Expected JPEG camera frame')
    data = bytearray()
    while not part.at_eof():
        data.extend(await part.read_chunk(16384))
        if len(data) > MAX_FRAME:
            raise ValueError('Camera frame exceeds size limit')
    dimensions = jpeg_size(data)
    return bytes(data), dimensions


class CameraStream:
    def __init__(self, url, publish, session=None, topic=TOPIC, *, bridge=None, bridge_cam=None, card_name=None):
        self.url, self.publish, self.session = url, publish, session
        self.topic = topic
        self.bridge = bridge
        self.bridge_cam = bridge_cam
        self.card_name = card_name or topic.rsplit('/', 1)[-1]
        self.task = None
        self.active = False
        self.received_at = self.last_frame_at = None
        self.width = self.height = self.frame_bytes = None
        self.last_frame = None
        self.frame_seq = 0
        self._frame_waiters = []
        self.frames_received = self.frames_published = 0
        self.error = None
        self.stream_source = None
        self._measurement_time_verified = False
        self._last_bridge_at = 0.0
        self._last_publish_mono = None
        self._loop = None
        # Construct synchronization only inside an async lifecycle call. Info
        # and discovery remain usable without an event loop (also Python 3.9).
        self.first_frame = None
        self.lock = None
        self.epoch = 0

    def _bridge_fresh(self):
        return (self.bridge is not None and self.bridge.connected
                and self._last_bridge_at > 0.0
                and (time.monotonic() - self._last_bridge_at) < BRIDGE_FRESH_S)

    def camera_info(self):
        """Return motus.camera/1 declaration validated by common.camera_info.build()."""
        meta = self.bridge.get_camera_meta(self.bridge_cam) if (self.bridge is not None and self.bridge_cam) else None
        rgb_i = meta.get('rgb_intrinsics') if isinstance(meta, dict) else None
        if not isinstance(rgb_i, dict):
            rgb_i = None
        k_raw = rgb_i.get('K') if (rgb_i is not None and isinstance(rgb_i.get('K'), list) and len(rgb_i['K']) == 9) else None
        d_raw = rgb_i.get('D') if (rgb_i is not None and isinstance(rgb_i.get('D'), list)) else None
        width = rgb_i.get('width') if rgb_i is not None else self.width
        height = rgb_i.get('height') if rgb_i is not None else self.height
        if width is not None and width <= 0:
            width = None
        if height is not None and height <= 0:
            height = None
        frame_id = ((meta.get('rgb_frame_id') if isinstance(meta, dict) else None)
                    or CAMERA_FRAME_IDS.get(self.topic, 'unknown'))
        source = 'vendor-spec' if k_raw is not None else 'unknown'
        dist_model = normalize_distortion_model(rgb_i.get('distortion_model')) if rgb_i is not None else 'unknown'
        decl = common_camera_info.build(
            topic=self.topic,
            id=f'limx/tron2/{self.bridge_cam or self.card_name}',
            format='image/jpeg',
            width=width,
            height=height,
            distortion_model=dist_model,
            D=d_raw,
            K=k_raw,
            source=source,
            pipeline=['limx/tron2/camera'],
            vendor={
                'frame_id': frame_id,
                'stream_source': self.stream_source or 'unknown',
                'ros_distortion_model': rgb_i.get('distortion_model') if rgb_i is not None else None,
            },
        )
        decl['frame_id'] = frame_id
        return decl

    def info(self):
        age = None if self.last_frame_at is None else max(0, time.monotonic()-self.last_frame_at)
        available = self.active and age is not None and age < FRAME_TIMEOUT
        state = 'running' if available else 'reconnecting' if self.active and self.error \
                else 'starting' if self.active else 'idle'
        return {'state': state, 'read_only': True, 'active': self.active, 'available': available,
                'frames_received': self.frames_received, 'frames_published': self.frames_published,
                'width': self.width, 'height': self.height, 'last_frame_bytes': self.frame_bytes,
                'publish_fps_limit': PUBLISH_FPS_LIMIT, 'received_at': self.received_at,
                'reception_age_seconds': age, 'measurement_time_verified': bool(available and self._measurement_time_verified),
                'stream_source': self.stream_source,
                'last_error': self.error,
                'camera_info': [self.camera_info()],
                'topic_out': [{'topic': self.topic, 'format': 'image/jpeg'}]}

    def _accept_frame(self, data, dimensions, *, source, now=None, stamp_ns=None):
        now = time.monotonic() if now is None else now
        self.frames_received += 1
        self.last_frame = (data, dimensions, now)
        self.frame_seq += 1
        for waiter in list(self._frame_waiters):
            waiter.set()
        # Bridge already paces at 15 Hz; apply strict 15 Hz throttle only to HTTP MJPEG fallback.
        if source != 'tron4_bridge' and self._last_publish_mono is not None and now - self._last_publish_mono < PUBLISH_INTERVAL:
            return
        stamp_verified = _publish_with_stamp(self.publish, self.topic, data, stamp_ns=stamp_ns)
        self.width, self.height = dimensions
        self.frame_bytes = len(data)
        self._last_publish_mono = self.last_frame_at = now
        self.received_at = time.time()
        self.frames_published += 1
        self.stream_source = source
        self._measurement_time_verified = bool(source == 'tron4_bridge' and stamp_verified)
        self.error = None
        if self.first_frame is not None:
            self.first_frame.set()

    def _on_bridge_pair(self, cam_name, r_ts, _d_ts, _rw, _rh, rgb_jpeg, _depth_zlib, _recv_ns):
        if not self.active or cam_name != self.bridge_cam:
            return
        try:
            dimensions = jpeg_size(rgb_jpeg)
        except ValueError:
            return
        now = time.monotonic()
        self._last_bridge_at = now
        loop = self._loop
        if loop is not None and not loop.is_closed():
            try:
                loop.call_soon_threadsafe(
                    lambda: self._accept_frame(rgb_jpeg, dimensions, source='tron4_bridge', now=now, stamp_ns=r_ts)
                )
                return
            except RuntimeError:
                pass
        self._accept_frame(rgb_jpeg, dimensions, source='tron4_bridge', now=now, stamp_ns=r_ts)

    async def call(self, action):
        if action == 'info':
            return self.info()
        if action not in ('start', 'stop'):
            raise ValueError('Unsupported camera action')
        if self.lock is None:
            self.lock = asyncio.Lock()
        async with self.lock:
            if action == 'stop':
                await self._close()
                return self.info()
            if self.session is None and self.bridge is None:
                raise ValueError('Camera HTTP session is not ready')
            if not self.active:
                self.active = True
                self.error = None
                self.stream_source = None
                self._last_bridge_at = 0.0
                self._last_publish_mono = None
                self._loop = asyncio.get_running_loop()
                self.first_frame = asyncio.Event()
                self.epoch += 1
                if self.bridge is not None and self.bridge_cam:
                    self.bridge.add_pair_listener(f'rgb:{self.topic}', self._on_bridge_pair)
                    self.bridge.acquire(f'rgb:{self.topic}', need_stream=True)
                self.task = asyncio.create_task(self.run(self.epoch))
            epoch, first_frame = self.epoch, self.first_frame
        # Do not hold the lifecycle lock while waiting: stop must promptly abort
        # a starting stream, and an old failed start must not stop a newer one.
        try:
            await asyncio.wait_for(first_frame.wait(), START_TIMEOUT)
        except asyncio.TimeoutError as exc:
            async with self.lock:
                if epoch == self.epoch:
                    await self._close()
            raise ValueError('Camera did not provide a frame; check vendor camera service') from exc
        if epoch != self.epoch or not self.info()['available']:
            raise ValueError('Camera start was stopped or no recent frame is available')
        return self.info()

    def unavailable(self):
        self.last_frame_at = self.received_at = None
        self.width = self.height = self.frame_bytes = None
        self.last_frame = None
        if self.first_frame is not None:
            self.first_frame.clear()
        for waiter in list(self._frame_waiters):
            waiter.set()

    async def _close(self):
        self.active = False
        self.epoch += 1
        if self.bridge is not None and self.bridge_cam:
            self.bridge.remove_pair_listener(f'rgb:{self.topic}')
            if hasattr(self.bridge, 'release_async'):
                await self.bridge.release_async(f'rgb:{self.topic}')
            else:
                self.bridge.release(f'rgb:{self.topic}')
        if self.first_frame is not None:
            self.first_frame.set()  # wake a start waiter before discarding its event
        if self.task:
            self.task.cancel()
            await asyncio.gather(self.task, return_exceptions=True)
            self.task = None
        self.last_frame_at = self.received_at = None
        self.width = self.height = self.frame_bytes = None
        self.last_frame = None
        self.stream_source = None
        self._measurement_time_verified = False
        self._last_bridge_at = 0.0
        self._last_publish_mono = None
        self.error = None
        for waiter in list(self._frame_waiters):
            waiter.set()

    async def capture_fresh(self, timeout=START_TIMEOUT):
        """Capture one post-request JPEG frame without using a stale cached image.

        Reuses the active bridge/MJPEG relay when running; otherwise opens one bounded
        read-only GET on the configured vendor MJPEG URL for a single frame.
        """
        if self.active:
            before_seq = self.frame_seq
            deadline = time.monotonic() + timeout
            waiter = asyncio.Event()
            self._frame_waiters.append(waiter)
            try:
                while self.active:
                    if self.frame_seq > before_seq and self.last_frame is not None:
                        return self.last_frame
                    remaining = deadline - time.monotonic()
                    if remaining <= 0:
                        raise ValueError('Timed out waiting for a fresh camera frame')
                    waiter.clear()
                    try:
                        await asyncio.wait_for(waiter.wait(), remaining)
                    except asyncio.TimeoutError as exc:
                        raise ValueError('Timed out waiting for a fresh camera frame') from exc
                raise ValueError('Camera stream was stopped during capture')
            finally:
                try:
                    self._frame_waiters.remove(waiter)
                except ValueError:
                    pass
        if self.session is None:
            raise ValueError('Camera HTTP session is not ready')
        if not self.url:
            raise ValueError('Camera URL is not configured')
        req_timeout = aiohttp.ClientTimeout(total=timeout, sock_connect=min(3, timeout), sock_read=timeout)
        try:
            async with self.session.get(self.url, timeout=req_timeout, allow_redirects=False,
                    auto_decompress=False, headers={'Accept': 'multipart/x-mixed-replace'}) as response:
                if response.status != 200:
                    raise ValueError('Camera HTTP service unavailable')
                if response.headers.get('Content-Type', '').split(';')[0].strip().lower() != 'multipart/x-mixed-replace' \
                        or response.headers.get('Content-Encoding', 'identity').lower() != 'identity':
                    raise ValueError('Expected uncompressed multipart camera stream')
                reader = aiohttp.MultipartReader.from_response(response)
                data, dimensions = await asyncio.wait_for(next_frame(reader), min(FRAME_TIMEOUT, timeout))
                return data, dimensions, time.monotonic()
        except (OSError, aiohttp.ClientError, asyncio.TimeoutError) as exc:
            raise ValueError('Camera did not provide a frame; check vendor camera service') from exc

    async def close(self):
        if self.lock is None:
            self.lock = asyncio.Lock()
        async with self.lock:
            await self._close()

    async def run(self, epoch):
        while self.active and epoch == self.epoch:
            # Prefer bridge-synced RGB when bridge is delivering fresh pairs (<40ms RGB-Depth sync).
            if self._bridge_fresh():
                await asyncio.sleep(0.2)
                continue
            if self.session is None or not self.url:
                await asyncio.sleep(0.2)
                continue
            try:
                timeout = aiohttp.ClientTimeout(total=None, sock_connect=3, sock_read=5)
                async with self.session.get(self.url, timeout=timeout, allow_redirects=False, auto_decompress=False,
                        headers={'Accept': 'multipart/x-mixed-replace'}) as response:
                    if response.status != 200:
                        raise ValueError('Camera HTTP service unavailable')
                    if response.headers.get('Content-Type', '').split(';')[0].strip().lower() != 'multipart/x-mixed-replace' \
                            or response.headers.get('Content-Encoding', 'identity').lower() != 'identity':
                        raise ValueError('Expected uncompressed multipart camera stream')
                    reader = aiohttp.MultipartReader.from_response(response)
                    while self.active and epoch == self.epoch:
                        if self._bridge_fresh():
                            break
                        data, dimensions = await asyncio.wait_for(next_frame(reader), FRAME_TIMEOUT)
                        if self._bridge_fresh():
                            break
                        self._accept_frame(data, dimensions, source='http_mjpeg')
            except (OSError, ValueError, RuntimeError, aiohttp.ClientError, asyncio.TimeoutError) as exc:
                if self._bridge_fresh():
                    continue
                self.error = type(exc).__name__
                self.unavailable()
                await asyncio.sleep(1)
