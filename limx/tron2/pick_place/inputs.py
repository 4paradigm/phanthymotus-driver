"""Fresh, bounded observations on the existing TRON2 ROS executor."""
import asyncio
from collections import deque
import json
import math
import threading
import time

from camera import CAMERA_SOURCES, MAX_FRAME, jpeg_size
from depth_camera import DEPTH_FORMAT, DEPTH_SIZE, DEPTH_SOURCES, MAX_DEPTH, MAX_JSON, validate_depth
from ros2 import DEPTH_FRAMES, IMAGE_FRAMES


def _wrist_topics(side):
    if side not in ('left', 'right'):
        raise ValueError('Expected left or right wrist')
    rgb = CAMERA_SOURCES[f'camera_{side}'][0]
    depth = DEPTH_SOURCES[f'camera_{side}_depth'][0]
    return rgb, depth, rgb + '/objects'


def topic_in(side, require_objects=True):
    rgb, depth, objects = _wrist_topics(side)
    ports = [{'topic': depth, 'format': 'image/depth-zlib', 'desc': '深度图像'},
             {'topic': rgb, 'format': 'image/jpeg', 'desc': 'RGB 图像'}]
    if require_objects:
        ports.append({'topic': objects, 'format': 'data/json', 'desc': 'VOP 物品列表'})
    return ports


TOPICS = _wrist_topics('left')
RGB, DEPTH, OBJECTS = TOPICS
TOPIC_IN = topic_in('left')
TOPIC_IN_RGBD = TOPIC_IN[:2]
MAX_AGE = 1.
MAX_SKEW = .15
SYNC_TIMEOUT = 5.


def number(value):
    return type(value) in (int, float) and math.isfinite(value)


def detection(raw, expected_rgb=RGB):
    if not isinstance(raw, str) or len(raw) > MAX_JSON or len(raw.encode()) > MAX_JSON:
        raise ValueError('Invalid VOP message size')
    item = json.loads(raw)
    if (not isinstance(item, dict) or item.get('error')
            or item.get('input_topic', expected_rgb) != expected_rgb):
        raise ValueError('Invalid VOP source')
    stamp, latency = item.get('timestamp'), item.get('latency_ms', 0)
    objects, count = item.get('objects'), item.get('count')
    if (not number(stamp) or not number(latency) or not 0 <= latency < MAX_AGE * 1000
            or not isinstance(objects, list) or len(objects) > 1000
            or type(count) is not int or count != len(objects)):
        raise ValueError('Invalid VOP timestamps or object count')
    clean = []
    for obj in objects:
        if not isinstance(obj, dict):
            raise ValueError('Invalid VOP object')
        name, pos, score = obj.get('name'), obj.get('position'), obj.get('confidence')
        if (not isinstance(name, str) or not name.strip() or len(name.encode()) > 256
                or not isinstance(pos, list) or len(pos) != 2
                or any(not number(x) or abs(x) > 1 for x in pos)
                or not number(score) or not 0 <= score <= 1):
            raise ValueError('Invalid VOP object fields')
        clean.append(dict(name=name, position=pos, confidence=score))
    # The real VOP discards header.stamp; latency excludes time spent in its frame queue.
    return stamp, stamp - latency / 1000, clean


def image(topic, msg):
    rgb = topic in IMAGE_FRAMES
    frame = IMAGE_FRAMES.get(topic) if rgb else DEPTH_FRAMES.get(topic)
    if frame is None:
        raise ValueError('Unknown image topic')
    stamp = msg.header.stamp
    if (msg.format != ('jpeg' if rgb else DEPTH_FORMAT) or msg.header.frame_id != frame
            or type(stamp.sec) is not int or type(stamp.nanosec) is not int
            or not 0 <= stamp.nanosec < 10**9 or len(msg.data) > (MAX_FRAME if rgb else MAX_DEPTH)):
        raise ValueError('Unexpected wrist image')
    raw = bytes(msg.data)
    if rgb:
        size = jpeg_size(raw)
    else:
        validate_depth(raw)
        size = DEPTH_SIZE
    return stamp.sec + stamp.nanosec / 1e9, size, raw


class ObservationInputs:
    def __init__(self, publisher, require_objects=True):
        self.publisher = publisher
        self.require_objects = require_objects
        self._bind('left')
        self.lock = threading.RLock()
        self.handles = []
        self.epoch = self.generation = 0
        self.sources = None
        self.errors = {}

    def _bind(self, side):
        self.side = side
        self.rgb_topic, self.depth_topic, self.objects_topic = _wrist_topics(side)
        self.topics = (self.rgb_topic, self.depth_topic)
        if self.require_objects:
            self.topics += (self.objects_topic,)
        self.streams = {topic: deque(maxlen=8) for topic in self.topics}

    def start(self, args):
        self.stop()
        topics = args.get('input_topics')
        if (self.publisher is None or not isinstance(topics, list) or len(topics) != len(self.topics)
                or not all(isinstance(t, str) for t in topics) or args.get('input_topic', topics[0]) not in topics):
            raise ValueError('Expected a complete set of wrist inputs')
        for side in ('left', 'right'):
            expected = _wrist_topics(side)[:len(self.topics)]
            if set(topics) == set(expected):
                break
        else:
            raise ValueError('Connect all inputs from the same wrist')
        with self.lock:
            self._bind(side)
            epoch = self.epoch
            try:
                for topic in self.topics:
                    subscribe = (self.publisher.subscribe_json if topic == self.objects_topic
                                 else self.publisher.subscribe_image)
                    self.handles.append(subscribe(topic, lambda msg, t=topic: self._receive(epoch, t, msg)))
                self._refresh()
            except Exception as exc:
                self.stop()
                raise RuntimeError('Failed to subscribe to wrist inputs') from exc

    def _reset(self):
        self.generation += 1
        self.errors.clear()
        self.since = time.time()
        for frames in self.streams.values():
            frames.clear()

    def stop(self):
        with self.lock:
            self.epoch += 1
            self.sources = None
            self._reset()
            handles, self.handles = self.handles, []
        for handle in handles:
            self.publisher.unsubscribe(handle)

    def _refresh(self):
        if not self.handles:
            return
        try:
            sources = self.publisher.observation_sources(*self.topics)
        except Exception:
            sources = None
        now, mono = time.time(), time.monotonic()
        if sources != self.sources or any(rows and not (-.01 <= now - rows[-1][0] < MAX_AGE
                and 0 <= mono - rows[-1][3] < MAX_AGE) for rows in self.streams.values()):
            self._reset()
            self.sources = sources

    def _receive(self, epoch, topic, msg):
        received = time.monotonic()
        try:
            stamp, meta, data = (detection(msg, self.rgb_topic) if topic == self.objects_topic
                                 else image(topic, msg))
        except (TypeError, ValueError, OverflowError, RecursionError, AttributeError):
            stamp = None
        with self.lock:
            if self.epoch != epoch:
                return
            self._refresh()
            if not self.sources:
                return
            rows = self.streams[topic]
            if (stamp is None or not -.01 <= time.time() - stamp < MAX_AGE or (rows and stamp <= rows[-1][0])
                    or (topic == self.rgb_topic and rows and meta != rows[-1][1])):
                self._reset()
                self.errors[topic] = 'Invalid, stale or reordered frame'
                return
            if stamp <= self.since or (topic == self.objects_topic and meta <= self.since):
                return
            rows.append((stamp, meta, data, received))
            self.errors.pop(topic, None)

    def identity(self):
        with self.lock:
            self._refresh()
            return self.generation, self.sources

    def info(self):
        with self.lock:
            self._refresh()
            active = bool(self.handles)
            fresh = bool(self.sources and not self.errors and all(self.streams.values()))
            state = 'running' if fresh else 'error' if self.errors else 'starting' if active else 'idle'
            return dict(state=state, active=active, fresh=fresh, errors=dict(self.errors),
                        side=self.side, topic_in=topic_in(self.side, self.require_objects))

    def require_ready(self, cfg):
        with self.lock:
            if cfg.get('arm') != self.side:
                raise ValueError('Wrist inputs do not match the configured arm')
            if not self.info()['fresh'] or self._pair(self.since, warmup=True) is None:
                raise ValueError('Require fresh synchronized wrist inputs')
            for topic, key in ((self.rgb_topic, 'rgb_intrinsics'), (self.depth_topic, 'depth_intrinsics')):
                calib = cfg[key]
                if self.streams[topic][-1][1] != (calib['width'], calib['height']):
                    raise ValueError('Wrist image dimensions differ from calibration')

    def _pair(self, after, warmup=False):
        cutoff = max(after, time.time() - MAX_AGE)
        rgb = [row for row in self.streams[self.rgb_topic] if row[0] > cutoff]
        if self.require_objects:
            # Drop the first inference after stopping: VOP has a one-frame pending queue.
            detections = [row for row in self.streams[self.objects_topic] if row[1] > cutoff]
            if len(detections) < (1 if warmup else 2):
                return None
            published, started, objects, _ = detections[-1]
            rgb = [row for row in rgb if row[0] <= started + .001]
        depth = [row for row in self.streams[self.depth_topic] if row[0] > cutoff]
        if not rgb or not depth:
            return None
        rs, size, _, _ = rgb[-1]
        ds, _, z, _ = min(depth, key=lambda row: abs(row[0] - rs))
        if abs(ds - rs) > MAX_SKEW:
            return None
        sync = dict(rgb_timestamp=rs, depth_timestamp=ds, rgb_depth_skew_ms=round(abs(ds - rs) * 1000, 2),
                    timestamp_source='rgb_relay/depth_relay', measurement_time_verified=False)
        frame = dict(rgb_size=size, depth=z, synchronization=sync)
        if self.require_objects:
            if abs(started - rs) > MAX_SKEW:
                return None
            sync.update(objects_timestamp=published, detection_rgb_skew_ms=round(abs(started - rs) * 1000, 2),
                        timestamp_source='rgb_relay/depth_relay/vop_processing')
            frame['objects'] = objects
        return frame

    async def snapshot(self, after, cancelled):
        identity = self.identity()
        deadline = time.monotonic() + SYNC_TIMEOUT
        while time.monotonic() < deadline:
            if cancelled.is_set():
                raise RuntimeError('Observation cancelled')
            with self.lock:
                if self.identity() != identity or not self.sources or self.errors:
                    raise RuntimeError('Wrist input lost or changed during observation')
                result = self._pair(after)
                if result:
                    return result
            await asyncio.sleep(.025)
        raise RuntimeError('Timed out waiting for fresh synchronized wrist inputs')
