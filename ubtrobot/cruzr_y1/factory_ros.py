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
from head_calibration import matches_head_optics
from head_camera import HEAD_ID, JOINT_PERIOD_MS, HeadTimeline

CAMERAS = {'camera-head-rgbd': 'head_front_rgbd',
           'camera-left-arm-rgbd': 'wrist_left_rgbd', 'camera-right-arm-rgbd': 'wrist_right_rgbd'}
WRIST_IDS = ('camera-left-arm-rgbd', 'camera-right-arm-rgbd')
# Private RGB-D reader key, not a vendor stream type. It shares the color
# topic with preview but owns its own subscription, throttle and lifetime.
RECORD_COLOR = 'record_color'
RECORD_FPS = 30
FACTORY_MAX_AGE_S = 1.0


def text_field(value):
    if isinstance(value, str):
        return value
    if not isinstance(value, dict) or type(value.get('size')) is not int or not 0 <= value['size'] <= 256:
        raise ValueError('invalid_factory_fixed_string')
    return base64.b64decode(value['data'], validate=True)[:value['size']].decode('utf-8')


def image_frame(message, stream_id, *, receipt_ns=None, receipt_monotonic_s=None):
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
            'header': header, 'timing': source_timing({'header': header}, receipt_ns,
                                                       receipt_monotonic_s=receipt_monotonic_s),
            'is_big_endian': bool(message.get('is_bigendian')),
            'data_bytes': raw[:step*height],
            'timestamp': (header.get('stamp') or {}), 'source': 'factory_rosbridge'}


class Subscription:
    def __init__(self, url, topics, convert, max_age=FACTORY_MAX_AGE_S, throttle_ms=100, *,
                 head_timeline=None, head_preview=False):
        self.head_preview = head_preview
        self.head_timeline = head_timeline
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
                        received, wall_ns = time.monotonic(), time.time_ns()
                    except websocket.WebSocketTimeoutException:
                        continue
                    if len(raw) > 12*1024*1024:
                        raise ValueError('factory_packet_too_large')
                    packet = json.loads(raw)
                    if packet.get('op') != 'publish':
                        continue
                    if self.head_timeline is not None:
                        if packet['topic'] == '/mc/joint_states':
                            self.head_timeline.observe(packet['msg'], wall_ns, received)
                        continue
                    if packet['topic'].endswith('/info'):
                        with self.lock:
                            self.info = packet['msg']
                        continue
                    if packet['topic'].endswith('/raw'):
                        value = self.convert(packet['msg'], receipt_ns=wall_ns, receipt_monotonic_s=received)
                    else:
                        value = self.convert(packet['msg'])
                    with self.lock:
                        # Do not refresh a cached source frame's receipt age.
                        old_stamp = (self.latest or {}).get('timing', {}).get('source_stamp_ns')
                        stamp = value.get('timing', {}).get('source_stamp_ns')
                        if stamp is not None and old_stamp is not None and stamp <= old_stamp:
                            if self.head_preview and old_stamp - stamp > 500_000_000:
                                # A backward board-clock step needs fresh headers
                                # and calibration, not a wait for the old epoch.
                                raise ValueError('head_source_clock_reset')
                            continue
                        self.latest = value
                        self.received = received
                        self.error = ''
            except Exception as exc:
                with self.lock:
                    self.error = type(exc).__name__
            finally:
                if self.head_timeline is not None:
                    self.head_timeline.reset()
                if ws is not None:
                    ws.close()
                with self.lock:
                    self.ws = None
                    self.latest = None
                    self.received = None
                    self.info = None  # A reconnect must acquire its own calibration.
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


class FactorySensors:
    def __init__(self, url='ws://192.168.1.112:9090'):
        self.url, self.lock, self.readers = url, threading.RLock(), {}
        self.head_feedback = None

    def start(self, camera_id=None, stream='color'):
        key = (camera_id, stream) if camera_id else ('joints', '')
        with self.lock:
            if key not in self.readers:
                if camera_id:
                    name = CAMERAS[camera_id]
                    recording = stream == RECORD_COLOR
                    channel = 'color' if recording else stream
                    base = f'/sensor/camera/{name}/{channel}'
                    reader = Subscription(self.url, [(base+'/raw', 'shm_msgs/Image512k'),
                                                       (base+'/info', 'sensor_msgs/CameraInfo')],
                                          lambda msg, **timing: image_frame(msg, stream, **timing),
                                          throttle_ms=1000 // RECORD_FPS if recording else 167,
                                          head_preview=camera_id == HEAD_ID and not recording)
                else:
                    reader = Subscription(self.url, [('/mc/joint_states', 'sensor_msgs/JointState')], joint_sample, throttle_ms=33)
                self.readers[key] = reader.start()
        return {'streams': [stream], 'read_only': True}

    def read(self, camera_id=None, stream='color', *, head_sync=False):
        key = (camera_id, stream) if camera_id else ('joints', '')
        with self.lock:
            reader = self.readers.get(key)
            color = self.readers.get((camera_id, 'color')) if stream == 'depth' else None
        if reader is None:
            raise RuntimeError('factory_subscription_not_started')
        sample = reader.snapshot()
        if color is not None:
            # Hardware D2C produces the same optics for both channels. Check
            # static geometry only, never pair the latest frames by arrival.
            with color.lock:
                color_info = color.info
            depth_info = sample.get('camera_info_raw')
            if color_info and depth_info:
                def optics(info):
                    if camera_id in WRIST_IDS and (not isinstance(info, dict)
                            or not isinstance(info.get('header') or {}, dict)):
                        return None
                    return ((info.get('header') or {}).get('frame_id'), info.get('width'),
                            info.get('height'), info.get('distortion_model'),
                            info.get('k', info.get('K')), info.get('d', info.get('D')))
                if optics(color_info) != optics(depth_info):
                    if camera_id not in WRIST_IDS:
                        raise RuntimeError('factory_rgbd_calibration_mismatch')
                    # Preserve the wrist image for preview, never its disputed
                    # registration. The publisher enforces any pinned optics.
                    sample['camera_info_raw'] = None
                    sample['camera_info_error'] = 'factory_rgbd_calibration_mismatch'
        if (head_sync and camera_id == HEAD_ID and stream in ('color', 'depth')
                and matches_head_optics(sample.get('camera_info_raw'))):
            # Separate reader: image traffic must not bias the offset estimator.
            # Never start, borrow, or close the joints card's own subscription.
            with self.lock:
                if self.readers.get(key) is not reader:
                    raise RuntimeError('camera_stream_stopped')
                if self.head_feedback is None:
                    self.head_feedback = Subscription(
                        self.url, [('/mc/joint_states', 'sensor_msgs/JointState')], None,
                        throttle_ms=JOINT_PERIOD_MS, head_timeline=HeadTimeline()).start()
                timeline = self.head_feedback.head_timeline
            timing = sample.get('timing', {})
            sample['head_sync'] = timeline.pair(timing.get('source_stamp_ns'),
                                                receipt_ns=timing.get('receipt_stamp_ns'))
        return sample

    def stop(self, camera_id=None, stream='color'):
        key = (camera_id, stream) if camera_id else ('joints', '')
        with self.lock:
            reader = self.readers.pop(key, None)
            feedback = None
            if camera_id == HEAD_ID and not any((HEAD_ID, s) in self.readers for s in ('color', 'depth')):
                feedback, self.head_feedback = self.head_feedback, None
        if feedback:
            feedback.close()
        if reader:
            reader.close()
        return {'state': 'idle', 'read_only': True}

    def close(self):
        with self.lock:
            readers, self.readers = list(self.readers.values()), {}
            if self.head_feedback:
                readers.append(self.head_feedback)
                self.head_feedback = None
        for reader in readers:
            reader.close()
