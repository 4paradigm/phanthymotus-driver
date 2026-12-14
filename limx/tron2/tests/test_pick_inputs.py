"""Offline RUA1, ROS wiring and stationary observations. No sockets or ROS context."""
import asyncio
import json
import os
from pathlib import Path
import struct
import sys
import time
from types import SimpleNamespace as NS
import unittest
from unittest.mock import AsyncMock, Mock, patch
import zlib

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
import camera
import depth_camera as dc
from pick_place import inputs as ip
from ros2 import JsonPublisher


CFG = dict(rgb_intrinsics=dict(width=848, height=480), depth_intrinsics=dict(width=640, height=480))
Z = zlib.compress(b'\x2c\x01' * (640 * 480))
CUP = dict(name='cup', position=[0, .2], confidence=.8)


def jpeg(size=(848, 480)):
    return (b'\xff\xd8\xff\xc0\x00\x0b\x08' + struct.pack('>HH', *reversed(size)) +
            b'\x01\x01\x11\x00\xff\xda\x00\x08\x01\x01\x00\x00\x3f\x00\x01\x02\xff\xd9')


def image(stamp, data, depth=False):
    frame = 'left_depth_optical_frame' if depth else 'tron2_left_wrist_camera'
    ts = NS(sec=int(stamp), nanosec=int((stamp % 1) * 10**9))
    return NS(header=NS(frame_id=frame, stamp=ts), data=data, format=dc.DEPTH_FORMAT if depth else 'jpeg')


class FakeBus:
    def __init__(self):
        self.callbacks = {}
        self.sources = (1, 2, 3, 4)

    def observation_sources(self, *topics):
        return self.sources

    def subscribe_image(self, topic, callback):
        self.callbacks[topic] = callback
        return topic

    subscribe_json = subscribe_image

    def unsubscribe(self, topic):
        del self.callbacks[topic]

    def feed(self, stamp=None, rgb_size=(848, 480), depth=None, objects=None):
        stamp = time.time() if stamp is None else stamp
        items = [CUP] if objects is None else objects
        self.callbacks[ip.RGB](image(stamp, jpeg(rgb_size)))
        self.callbacks[ip.DEPTH](image(stamp, Z if depth is None else depth, True))
        self.callbacks[ip.OBJECTS](json.dumps(dict(timestamp=stamp, latency_ms=0, count=len(items), objects=items)))


class InputsTests(unittest.IsolatedAsyncioTestCase):
    def setUp(self):
        self.bus = FakeBus()
        self.inputs = ip.ObservationInputs(self.bus)
        self.args = dict(input_topics=list(reversed(ip.TOPICS)))
        self.inputs.start(self.args)
        self.cancel = asyncio.Event()

    async def test_wait_for_new_synchronized_frames(self):
        self.bus.feed()
        self.inputs.require_ready(CFG)
        self.assertEqual([row['topic'] for row in ip.TOPIC_IN], [ip.DEPTH, ip.RGB, ip.OBJECTS])
        after = time.time()
        await asyncio.sleep(0)
        self.bus.feed(objects=[])
        self.assertIsNone(self.inputs._pair(after))
        await asyncio.to_thread(self.bus.feed, objects=[dict(CUP, bbox=[1, 2, 3, 4])])
        result = await self.inputs.snapshot(after, self.cancel)
        self.assertEqual(result['rgb_size'], (848, 480))
        self.assertEqual(result['depth'], Z)
        self.assertEqual(result['objects'], [CUP])
        sync = result['synchronization']
        self.assertGreater(min(sync[k] for k in ('rgb_timestamp', 'depth_timestamp', 'objects_timestamp')), after)
        self.assertFalse(sync['measurement_time_verified'])
        self.cancel.set()
        with self.assertRaises(RuntimeError):
            await self.inputs.snapshot(after, self.cancel)

    async def test_skew_stale_reordered_and_wrong_calibration(self):
        self.bus.feed()
        with self.assertRaises(ValueError):
            self.inputs.require_ready(dict(CFG, rgb_intrinsics=CFG['depth_intrinsics']))
        stamp = time.time()
        with patch.object(ip.time, 'time', return_value=stamp + .3):
            self.bus.callbacks[ip.OBJECTS](json.dumps(dict(timestamp=stamp+.3, latency_ms=0, count=0, objects=[])))
            with self.assertRaises(ValueError):
                self.inputs.require_ready(CFG)
        self.bus.feed(stamp-5)
        self.assertFalse(self.inputs.info()['fresh'])
        await asyncio.sleep(0)
        self.bus.feed()
        self.inputs.require_ready(CFG)
        identity = self.inputs.identity()
        self.bus.callbacks[ip.RGB](image(stamp, jpeg()))
        self.assertNotEqual(identity, self.inputs.identity())
        self.bus.feed()
        with patch.object(ip.time, 'time', return_value=stamp + 2):
            self.assertFalse(self.inputs.info()['fresh'])
        self.bus.feed()
        self.assertNotEqual(identity, self.inputs.identity())

    async def test_wrong_wire_rebinding_and_disconnection(self):
        self.bus.feed()
        with self.assertRaises(ValueError):
            self.inputs.start(dict(input_topics=[ip.RGB, ip.DEPTH, '/limx_tron2/camera_right/objects']))
        self.assertFalse(self.bus.callbacks)
        self.inputs.start(self.args)
        old = self.bus.callbacks[ip.RGB]
        self.inputs.start(self.args)
        await asyncio.sleep(0)  # Advance beyond the new subscription cutoff.
        self.bus.feed()
        old(None)
        self.inputs.require_ready(CFG)
        before = self.inputs.identity()
        self.bus.sources = (1, 2, 3, 5)
        self.assertNotEqual(before, self.inputs.identity())
        with self.assertRaises(ValueError):
            self.inputs.require_ready(CFG)
        self.bus.feed()
        task = asyncio.create_task(self.inputs.snapshot(time.time(), self.cancel))
        await asyncio.sleep(0)
        self.bus.sources = None
        with self.assertRaises(RuntimeError):
            await task
        self.inputs.stop()
        self.assertEqual(self.inputs.info()['state'], 'idle')

    async def test_vop_limits_and_malformed_frames(self):
        sample = dict(timestamp=time.time(), objects=[CUP], count=1)
        for overrides in (dict(count=True), dict(count=0), dict(input_topic='/other'), dict(error='failed'),
                          dict(objects=[CUP]*1001, count=1001), dict(timestamp=float('nan')), dict(latency_ms=-1),
                          dict(objects=[dict(CUP, name='杯'*86)]), dict(objects=[dict(CUP, position=[False, 0])]),
                          dict(objects=[dict(CUP, confidence=1.01)]), dict(objects=[1]), dict(extra='杯'*90000)):
            with self.assertRaises(ValueError):
                ip.detection(json.dumps(dict(sample, **overrides), ensure_ascii=False))
        self.assertEqual(len(ip.detection(json.dumps(dict(sample, objects=[CUP]*1000, count=1000)))[2]), 1000)
        self.bus.feed()
        msg = image(time.time(), jpeg())
        msg.header.frame_id = 'tron2_right_wrist_camera'
        self.bus.callbacks[ip.RGB](msg)
        self.assertFalse(self.inputs.info()['fresh'])
        with patch.object(ip, 'SYNC_TIMEOUT', 0), self.assertRaises(RuntimeError):
            await self.inputs.snapshot(time.time(), self.cancel)


class BusTests(unittest.TestCase):
    def test_depth_publish_and_unique_rgb_subscriber(self):
        bus = JsonPublisher.__new__(JsonPublisher)
        bus.image_topics = {ip.RGB, ip.DEPTH}
        bus.image_type = lambda: image(0, b'')
        bus.publishers = {ip.DEPTH: Mock()}
        bus.publish(ip.DEPTH, Z, stamp_ns=10**9 + 7)
        msg = bus.publishers[ip.DEPTH].publish.call_args.args[0]
        self.assertEqual(ip.image(ip.DEPTH, msg), (1.000000007, (640, 480), Z))
        node = bus.node = Mock()
        node.get_name.return_value = 'driver'
        node.get_namespace.return_value = '/'
        endpoints = [[NS(node_name=name, node_namespace='/', endpoint_gid=[i])] for i, name in
                     enumerate(('driver', 'driver', 'vop_left', 'vop_left'), 1)]
        node.get_publishers_info_by_topic.side_effect = dict(zip(ip.TOPICS, endpoints)).get
        node.get_subscriptions_info_by_topic.return_value = endpoints[-1]
        self.assertTrue(bus.observation_sources(*ip.TOPICS))
        endpoints[0].append(endpoints[0][0])
        self.assertIsNone(bus.observation_sources(*ip.TOPICS))
        endpoints[0].pop()
        endpoints[3][0].node_name = 'vop_right'
        self.assertIsNone(bus.observation_sources(*ip.TOPICS))


META = dict(cam_id=1, rs_name='left', serial_number='test', rgb_frame_id='tron2_left_wrist_camera',
            depth_frame_id='left_depth_optical_frame', depth_unit='mm', depth_scale_m=.001,
            depth_aligned_to_rgb=False, rgb_intrinsics=None, depth_intrinsics=None, depth_to_color=None)


def wire(kind, data, cam=0):
    return dc.HEADER.pack(b'RUA1', kind, cam, 0, 0, len(data), time.time_ns()) + data


def pair(stamp, skew=0):
    rgb = jpeg()
    return dc.PAIR.pack(stamp-skew, stamp, 848, 480, len(rgb), len(Z)) + rgb + Z


class BridgeTests(unittest.IsolatedAsyncioTestCase):
    async def test_demand_only_publish_then_disconnect(self):
        reader, writer = asyncio.StreamReader(), Mock(drain=AsyncMock())
        send = Mock()
        with patch('asyncio.open_connection', new=AsyncMock(return_value=(reader, writer))) as connect, \
                patch.dict(os.environ, TRON2_BRIDGE_HOST='fake.test', TRON2_BRIDGE_PORT='19400'):
            stream = dc.DepthCameraStream('camera_left_depth', send)
            self.assertEqual((await stream.call('info'))['topic_out'], dc.depth_tool('camera_left_depth')['topic_out'])
            connect.assert_not_called()
            stamp = time.time_ns()
            reader.feed_data(wire(1, json.dumps(dict(cameras=dict(left_wrist=META))).encode()) +
                             wire(3, pair(stamp), 2) + wire(3, pair(stamp), 1))
            await asyncio.gather(stream.call('start'), stream.call('start'))
            connect.assert_awaited_once_with('fake.test', 19400)
            writer.write.assert_called_once_with(b'{"cmd":"mode","mode":"stream"}\n')
            send.assert_called_once_with(ip.DEPTH, Z, stamp_ns=stamp)
            self.assertEqual(stream.camera_meta(), META)
            generation = stream.generation
            reader.feed_eof()
            for _ in range(10):
                if stream.camera_meta() is None:
                    break
                await asyncio.sleep(0)
            self.assertIsNone(stream.camera_meta())
            self.assertGreater(stream.generation, generation)
            self.assertEqual((await stream.call('stop'))['state'], 'idle')
            writer.close.assert_called_once()

    async def test_invalid_packets_and_depth(self):
        stream = dc.DepthCameraStream('camera_left_depth', Mock())
        stream._metadata(json.dumps(dict(cameras=dict(left_wrist=META))).encode())
        with self.assertRaises(ValueError):
            stream._metadata(json.dumps(dict(cameras=dict(left_wrist=dict(META, cam_id=2)))).encode())
        stamp = time.time_ns()
        for data in (dc.HEADER.pack(b'RUA1', 3, 1, 0, 0, 10**8, stamp), b'x'*dc.HEADER.size,
                     wire(3, pair(stamp)+b'x', 1), wire(3, pair(stamp, 23_000_000), 1),
                     wire(3, pair(stamp-2*10**9), 1), wire(3, b'x', 1)):
            reader = asyncio.StreamReader()
            reader.feed_data(data)
            reader.feed_eof()
            with self.assertRaises(ValueError):
                await stream._frame(reader)
        for payload in (Z+b'x', Z[:-1], zlib.compress(b'x'*(dc.DEPTH_BYTES+1)),
                        zlib.compress(b'\xff'*dc.DEPTH_BYTES), zlib.compress(b'\0'*dc.DEPTH_BYTES)):
            with self.assertRaises(ValueError):
                dc.validate_depth(payload)

    async def test_no_endpoint_and_start_timeout(self):
        stream = dc.DepthCameraStream('camera_right_depth', Mock())
        with patch.dict(os.environ, TRON2_BRIDGE_HOST=''), self.assertRaises(ValueError):
            await stream.call('start')
        with patch.dict(os.environ, TRON2_BRIDGE_HOST='fake.test'), patch.object(camera, 'START_TIMEOUT', .03), \
                patch('asyncio.open_connection', new=AsyncMock(return_value=(asyncio.StreamReader(), Mock(drain=AsyncMock())))):
            with self.assertRaises(ValueError):
                await stream.call('start')
        self.assertIsNone(stream.task)
