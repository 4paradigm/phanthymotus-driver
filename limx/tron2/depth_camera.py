"""On-demand RUA1 wrist depth relay. No device access or listening socket."""
import asyncio
import copy
import json
import os
import struct
import time
import zlib

from camera import CameraStream, FRAME_TIMEOUT, MAX_FRAME, PUBLISH_INTERVAL, jpeg_size

DEPTH_SOURCES = {
    'camera_left_depth': ('/limx_tron2/camera_left_depth', 'left'),
    'camera_right_depth': ('/limx_tron2/camera_right_depth', 'right'),
}
DEPTH_FORMAT = '16UC1; compressedDepth zlib'
DEPTH_SIZE = (640, 480)
DEPTH_BYTES = 640 * 480 * 2
MAX_DEPTH = 1024 * 1024
MAX_JSON = 256 * 1024
HEADER = struct.Struct('>4sBBBBIQ')
PAIR = struct.Struct('>QQHHII')
WALL_EPOCH_NS = 1_577_836_800_000_000_000  # 2020-01-01, matching RUA1


def output(topic):
    return [{'topic': topic, 'format': 'image/depth-zlib'}]


def depth_tool(name, metadata=None):
    topic, side = DEPTH_SOURCES[name]
    return {'name': name, 'type': 'sensor', 'multiInstance': False,
            'description': f'Read-only TRON2 {side} wrist depth via RUA1; unaligned 640x480 uint16 mm.',
            'inputSchema': {'type': 'object', 'additionalProperties': False,
                            'properties': {'action': {'type': 'string', 'enum': ['info', 'start', 'stop']},
                                           **(metadata or {})}},
            'topic_out': output(topic)}


def validate_depth(data):
    if not 0 < len(data) <= MAX_DEPTH:
        raise ValueError('Invalid compressed depth size')
    decoder = zlib.decompressobj()
    try:
        raw = decoder.decompress(data, DEPTH_BYTES + 1)
    except zlib.error as exc:
        raise ValueError('Invalid compressed depth') from exc
    if (len(raw) != DEPTH_BYTES or not decoder.eof or decoder.unconsumed_tail or decoder.unused_data
            or not any(v not in (0, 65535) for v in memoryview(raw).cast('H'))):
        raise ValueError('Expected a single nonempty 640x480 depth frame')


async def packet(reader):
    magic, kind, cam, flags, reserved, size, stamp = HEADER.unpack(await reader.readexactly(HEADER.size))
    limit = PAIR.size + MAX_FRAME + MAX_DEPTH if kind == 3 else MAX_JSON
    if (magic != b'RUA1' or kind not in (1, 2, 3, 4) or flags or reserved or not 0 < size <= limit
            or cam not in (0, 1, 2) or (kind != 3 and cam != 0)):
        raise ValueError('Invalid RUA1 header')
    return kind, cam, stamp, await reader.readexactly(size)


class DepthCameraStream(CameraStream):
    def __init__(self, name, publish):
        topic, self.side = DEPTH_SOURCES[name]
        super().__init__(None, publish, topic=topic)
        self.cam = 1 if self.side == 'left' else 2
        self.meta = None
        self.meta_at = self.rgb_stamp = self.depth_stamp = 0
        self.bridge_stamp = self.last_pub_ns = 0

    def _prepare(self):
        self.host = os.environ.get('TRON2_BRIDGE_HOST', '').strip()
        port = os.environ.get('TRON2_BRIDGE_PORT', '19400')
        if not self.host or not port.isdecimal() or len(port) > 5 or not 1 <= int(port) <= 65535:
            raise ValueError('Configure TRON2_BRIDGE_HOST and valid TRON2_BRIDGE_PORT')
        self.port = int(port)

    def info(self):
        status = super().info()
        status.update(topic_out=output(self.topic), depth_aligned_to_rgb=False, depth_scale_m=.001,
                      depth_unit='mm', invalid_depth_values=[0, 65535])
        return status

    def camera_meta(self):
        return copy.deepcopy(self.meta) if self.info()['available'] else None

    def _metadata(self, data):
        doc = json.loads(data.decode('utf-8'))
        cameras = doc.get('cameras') if isinstance(doc, dict) else None
        meta = cameras.get(self.side + '_wrist') if isinstance(cameras, dict) else None
        if (not isinstance(meta, dict) or type(meta.get('cam_id')) is not int or meta['cam_id'] != self.cam
                or meta.get('rs_name') != self.side or meta.get('depth_scale_m') != .001
                or meta.get('depth_unit') != 'mm' or meta.get('depth_aligned_to_rgb') is not False
                or meta.get('depth_frame_id') != self.side + '_depth_optical_frame'
                or meta.get('rgb_frame_id') != 'tron2_' + self.side + '_wrist_camera'):
            raise ValueError('Mismatched RUA1 wrist metadata')
        if self.meta is not None and self.meta != meta:
            self.unavailable()
        self.meta, self.meta_at = meta, time.monotonic()

    async def _frame(self, reader):
        while True:
            kind, cam, bridge, data = await packet(reader)
            if kind == 1:
                self._metadata(data)
            if kind == 3 and cam == self.cam:
                break
        if self.meta is None or time.monotonic() - self.meta_at > 5 or len(data) < PAIR.size:
            raise ValueError('Missing current RUA1 metadata or pair')
        rgb, depth, w, h, n, m = PAIR.unpack_from(data)
        received_ns = time.time_ns()
        if (not 0 < n <= MAX_FRAME or not 0 < m <= MAX_DEPTH or PAIR.size + n + m != len(data)
                or rgb <= self.rgb_stamp or depth <= self.depth_stamp or abs(rgb - depth) > 22_000_000
                or not bridge or bridge < self.bridge_stamp
                # On Shanghai DACH_TRON2A_379, librealsense global_time led the bridge clock by up to 123 ms.
                or any(cap >= WALL_EPOCH_NS and not -500_000_000 <= bridge - cap < 10**9
                       for cap in (rgb, depth))):
            raise ValueError('Invalid or stale RUA1 pair')
        self.bridge_stamp, self.rgb_stamp, self.depth_stamp = bridge, rgb, depth
        self.frames_received += 1
        if self.last_frame_at is not None and time.monotonic() - self.last_frame_at < PUBLISH_INTERVAL:
            return None
        # Transport only the bridge-local age, never its absolute clock, to local ROS.
        # A 1 us step survives conversion from ROS nanoseconds to float epoch seconds.
        stamp_ns = max(self.last_pub_ns + 1000, received_ns - max(0, min(10**9, bridge - depth)))
        if jpeg_size(data[PAIR.size:-m]) != (w, h):
            raise ValueError('Invalid RUA1 RGB size')
        raw = data[-m:]
        await asyncio.to_thread(validate_depth, raw)
        return raw, stamp_ns

    async def run(self, epoch):
        while self.active and self.epoch == epoch:
            writer = None
            try:
                reader, writer = await asyncio.wait_for(asyncio.open_connection(self.host, self.port), FRAME_TIMEOUT)
                writer.write(b'{"cmd":"mode","mode":"stream"}\n')
                await asyncio.wait_for(writer.drain(), FRAME_TIMEOUT)
                while self.active and self.epoch == epoch:
                    frame = await asyncio.wait_for(self._frame(reader), FRAME_TIMEOUT)
                    if not self.active or self.epoch != epoch:
                        return
                    if frame is None:
                        continue
                    data, stamp_ns = frame
                    self.publish(self.topic, data, stamp_ns=stamp_ns)
                    self.last_pub_ns = stamp_ns
                    self.width, self.height = DEPTH_SIZE
                    self.frames_published += 1
                    self.frame_bytes = len(data)
                    self.received_at, self.last_frame_at = time.time(), time.monotonic()
                    self.error = None
                    self.first_frame.set()
            except (OSError, EOFError, ValueError, RuntimeError, asyncio.TimeoutError) as exc:
                self.error = type(exc).__name__
                self.unavailable()
            finally:
                self.meta = None
                if writer:
                    writer.close()
            await asyncio.sleep(1)
