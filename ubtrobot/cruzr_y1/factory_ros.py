"""One bounded WebSocket reader per requested camera stream or joint feed.

Read existing factory streams, never claim USB or switch controller modes.
Reconnection replays subscriptions only; it never replays motion commands.
"""
from __future__ import annotations
import base64
import json
import math
import threading
import time
from telemetry import source_timing

CAMERAS = {'camera-head-rgbd': 'head_front_rgbd',
           'camera-left-arm-rgbd': 'wrist_left_rgbd', 'camera-right-arm-rgbd': 'wrist_right_rgbd'}


def text_field(value):
    if isinstance(value, str):
        return value
    if not isinstance(value, dict) or type(value.get('size')) is not int or not 0 <= value['size'] <= 256:
        raise ValueError('invalid_factory_fixed_string')
    return base64.b64decode(value['data'], validate=True)[:value['size']].decode('utf-8')


def image_frame(message, stream_id):
    width, height, step = [message.get(k) for k in ('width', 'height', 'step')]
    if any(type(v) is not int or v <= 0 for v in (width, height, step)) or step*height > 8*1024*1024:
        raise ValueError('factory_image_geometry_invalid')
    raw = base64.b64decode(message['data'], validate=True)
    if len(raw) < step*height:
        raise ValueError('factory_image_truncated')
    header = dict(message.get('header') or {})
    header['frame_id'] = text_field(header.get('frame_id', ''))
    return {'stream_id': stream_id, 'width': width, 'height': height, 'step': step,
            'encoding': text_field(message['encoding']), 'frame_id': header['frame_id'],
            'header': header, 'timing': source_timing({'header': header}),
            'is_big_endian': bool(message.get('is_bigendian')),
            'data_bytes': raw[:step*height],
            'timestamp': (header.get('stamp') or {}), 'source': 'factory_rosbridge'}


class Subscription:
    def __init__(self, url, topics, convert, max_age=1, throttle_ms=100):
        self.url, self.topics, self.convert = url, topics, convert
        self.max_age = max_age
        self.throttle_ms = throttle_ms
        self.lock, self.stop_event = threading.Lock(), threading.Event()
        self.latest = None
        self.received = None
        self.ws = None
        self.thread = None
        self.error = 'waiting_for_factory_stream'
        self.info = None

    def start(self):
        self.thread = threading.Thread(target=self._run, daemon=True, name='y1-factory-reader')
        self.thread.start()
        return self

    def _run(self):
        import websocket
        while not self.stop_event.is_set():
            ws = None
            try:
                ws = websocket.create_connection(self.url, timeout=2, http_proxy_host=None,
                                                  enable_multithread=True, skip_utf8_validation=True)
                with self.lock:
                    if self.stop_event.is_set():
                        return
                    self.ws = ws
                for index, (topic, kind) in enumerate(self.topics):
                    ws.send(json.dumps({'op': 'subscribe', 'id': str(index), 'topic': topic,
                                        'type': kind, 'queue_length': 1, 'throttle_rate': self.throttle_ms}))
                while not self.stop_event.is_set():
                    try:
                        raw = ws.recv()
                    except websocket.WebSocketTimeoutException:
                        continue
                    if len(raw) > 12*1024*1024:
                        raise ValueError('factory_packet_too_large')
                    packet = json.loads(raw)
                    if packet.get('op') != 'publish':
                        continue
                    if packet['topic'].endswith('/info'):
                        with self.lock:
                            self.info = packet['msg']
                        continue
                    value = self.convert(packet['msg'])
                    with self.lock:
                        # Do not refresh a cached source frame's receipt age.
                        old_stamp = (self.latest or {}).get('timing', {}).get('source_stamp_ns')
                        stamp = value.get('timing', {}).get('source_stamp_ns')
                        if stamp is not None and old_stamp is not None and stamp <= old_stamp:
                            continue
                        self.latest = value
                        self.received = time.monotonic()
                        self.error = ''
            except Exception as exc:
                with self.lock:
                    self.error = type(exc).__name__
            finally:
                if ws is not None:
                    ws.close()
                with self.lock:
                    self.ws = None
                    self.latest = None
                    self.received = None
            self.stop_event.wait(1)

    def snapshot(self):
        with self.lock:
            if self.latest is None or self.received is None:
                raise RuntimeError('factory_source_loading: '+self.error)
            if time.monotonic()-self.received > self.max_age:
                raise RuntimeError('factory_source_stale')
            return {**self.latest, 'camera_info_raw': self.info,
                    'transport':{'source':'factory_rosbridge','subscription_throttle_ms':self.throttle_ms,
                                 'wire_encoding':'binary' if 'data_bytes' in self.latest else 'json',
                                 'receive_age_s':time.monotonic()-self.received,
                                 'raw_queue_length':1}}

    def close(self):
        self.stop_event.set()
        with self.lock:
            ws = self.ws
        if ws is not None:
            ws.close()
        if self.thread is not None:
            self.thread.join(timeout=3)


def joint_sample(message):
    names, positions = message.get('name'), message.get('position')
    if (not isinstance(names, list) or not isinstance(positions, list) or not names or
            len(names) != len(positions) or len(names) > 200 or len(set(names)) != len(names)):
        raise ValueError('factory_joint_shape_invalid')
    states = []
    for index, (name, position) in enumerate(zip(names, positions)):
        if not isinstance(name, str) or not isinstance(position, (int, float)) or not math.isfinite(position):
            raise ValueError('factory_joint_value_invalid')
        item = {'joint_id': name, 'position': position}
        for field in ('velocity', 'effort'):
            values = message.get(field) or []
            if index < len(values) and isinstance(values[index], (float, int)) and math.isfinite(values[index]):
                item[field] = values[index]
        states.append(item)
    return {'states': states, 'coverage': names, 'all_joints': False,
            'source': '/mc/joint_states', 'header': message.get('header'), 'timing': source_timing(message)}


MANIP_FEEDS = {
    'left_eef': ('/mc/manipulation/left_eef_calibrated/PoseStamped', 'geometry_msgs/PoseStamped', 'pose', 50, 1.5),
    'right_eef': ('/mc/manipulation/right_eef_calibrated/PoseStamped', 'geometry_msgs/PoseStamped', 'pose', 50, 1.5),
    'left_ft': ('/mc/ft_states/L_hand_ft', 'geometry_msgs/WrenchStamped', 'wrench', 50, 1.5),
    'right_ft': ('/mc/ft_states/R_hand_ft', 'geometry_msgs/WrenchStamped', 'wrench', 50, 1.5),
    'payload': ('/mc/manipulation/payload_state', 'std_msgs/String', 'string', 200, 60.0),
}


def _finite_vec(container, keys, error):
    if not isinstance(container, dict):
        raise ValueError(error)
    out = {}
    for k in keys:
        v = container.get(k)
        if isinstance(v, bool) or not isinstance(v, (int, float)) or not math.isfinite(v):
            raise ValueError(error)
        out[k] = float(v)
    return out


def _normalize_header(message):
    raw = message.get('header') if isinstance(message, dict) else None
    if not isinstance(raw, dict):
        return {}
    header = dict(raw)
    if 'frame_id' in header and header['frame_id'] is not None:
        header['frame_id'] = text_field(header['frame_id'])
    return header


def pose_sample(message, source):
    pose = message.get('pose') if isinstance(message, dict) else None
    if not isinstance(pose, dict):
        raise ValueError('factory_pose_invalid')
    position = _finite_vec(pose.get('position'), ('x', 'y', 'z'), 'factory_pose_position_invalid')
    orientation = _finite_vec(pose.get('orientation'), ('x', 'y', 'z', 'w'), 'factory_pose_orientation_invalid')
    header = _normalize_header(message)
    return {'position': position, 'orientation': orientation, 'source': source,
            'header': header, 'timing': source_timing({'header': header})}


def wrench_sample(message, source):
    wrench = message.get('wrench') if isinstance(message, dict) else None
    if not isinstance(wrench, dict):
        raise ValueError('factory_wrench_invalid')
    force = _finite_vec(wrench.get('force'), ('x', 'y', 'z'), 'factory_wrench_force_invalid')
    torque = _finite_vec(wrench.get('torque'), ('x', 'y', 'z'), 'factory_wrench_torque_invalid')
    header = _normalize_header(message)
    return {'force': force, 'torque': torque, 'source': source,
            'header': header, 'timing': source_timing({'header': header})}


def string_sample(message, source):
    data = message.get('data') if isinstance(message, dict) else None
    if not isinstance(data, str):
        raise ValueError('factory_string_invalid')
    return {'data': data, 'source': source, 'timing': source_timing(message)}


def _feed_converter(kind, topic):
    if kind == 'pose':
        return lambda msg: pose_sample(msg, topic)
    if kind == 'wrench':
        return lambda msg: wrench_sample(msg, topic)
    if kind == 'string':
        return lambda msg: string_sample(msg, topic)
    raise ValueError('unknown_factory_feed_kind: ' + str(kind))


class FactorySensors:
    _DEFAULT_OWNER = 'default'

    def __init__(self, url='ws://192.168.1.112:9090'):
        self.url, self.lock, self.readers, self._owners = url, threading.RLock(), {}, {}

    def _ensure_reader_locked(self, key, camera_id, stream):
        if key not in self.readers:
            if camera_id:
                name = CAMERAS[camera_id]
                base = f'/sensor/camera/{name}/{stream}'
                reader = Subscription(self.url, [(base+'/raw', 'shm_msgs/Image512k'),
                                                   (base+'/info', 'sensor_msgs/CameraInfo')],
                                      lambda msg: image_frame(msg, stream), throttle_ms=167)
            else:
                reader = Subscription(self.url, [('/mc/joint_states', 'sensor_msgs/JointState')], joint_sample, throttle_ms=33)
            self.readers[key] = reader.start()
        return self.readers[key]

    def start(self, camera_id=None, stream='color'):
        key = (camera_id, stream) if camera_id else ('joints', '')
        with self.lock:
            self._ensure_reader_locked(key, camera_id, stream)
            self._owners.setdefault(key, set()).add(self._DEFAULT_OWNER)
        return {'streams': [stream], 'read_only': True}

    def acquire(self, camera_id=None, stream='color'):
        """Atomically acquire a reference-counted lease on a factory reader."""
        key = (camera_id, stream) if camera_id else ('joints', '')
        token = object()
        with self.lock:
            if key in self.readers and key not in self._owners:
                self._owners[key] = {self._DEFAULT_OWNER}
            self._ensure_reader_locked(key, camera_id, stream)
            self._owners.setdefault(key, set()).add(token)
        return (key, token)

    def release(self, lease):
        """Release a previously acquired lease; closes the reader only when no owners remain."""
        key, token = lease
        reader = None
        with self.lock:
            owners = self._owners.get(key)
            if owners is None or token not in owners:
                return {'state': 'idle', 'read_only': True}
            owners.discard(token)
            if not owners:
                self._owners.pop(key, None)
                reader = self.readers.pop(key, None)
        if reader:
            reader.close()
        return {'state': 'idle', 'read_only': True}

    def read(self, camera_id=None, stream='color'):
        key = (camera_id, stream) if camera_id else ('joints', '')
        with self.lock:
            reader = self.readers.get(key)
        if reader is None:
            raise RuntimeError('factory_subscription_not_started')
        return reader.snapshot()

    def stop(self, camera_id=None, stream='color'):
        key = (camera_id, stream) if camera_id else ('joints', '')
        reader = None
        with self.lock:
            owners = self._owners.get(key)
            if owners is not None:
                owners.discard(self._DEFAULT_OWNER)
                if not owners:
                    self._owners.pop(key, None)
                    reader = self.readers.pop(key, None)
            else:
                reader = self.readers.pop(key, None)
        if reader:
            reader.close()
        return {'state': 'idle', 'read_only': True}

    def start_feed(self, name):
        if name not in MANIP_FEEDS:
            raise ValueError('unknown_factory_feed: ' + str(name))
        topic, msg_type, kind, throttle_ms, max_age = MANIP_FEEDS[name]
        key = ('feed', name)
        with self.lock:
            if key not in self.readers:
                reader = Subscription(self.url, [(topic, msg_type)], _feed_converter(kind, topic),
                                      max_age=max_age, throttle_ms=throttle_ms)
                self.readers[key] = reader.start()
        return {'feed': name, 'topic': topic, 'read_only': True}

    def read_feed(self, name):
        if name not in MANIP_FEEDS:
            raise ValueError('unknown_factory_feed: ' + str(name))
        with self.lock:
            reader = self.readers.get(('feed', name))
        if reader is None:
            raise RuntimeError('factory_subscription_not_started')
        return reader.snapshot()

    def stop_feed(self, name):
        with self.lock:
            reader = self.readers.pop(('feed', name), None)
        if reader:
            reader.close()
        return {'state': 'idle', 'feed': name, 'read_only': True}

    def close(self):
        with self.lock:
            readers, self.readers, self._owners = list(self.readers.values()), {}, {}
        for reader in readers:
            reader.close()
