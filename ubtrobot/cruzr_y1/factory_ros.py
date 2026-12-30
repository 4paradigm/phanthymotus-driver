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
    def __init__(self, url, topics, convert, max_age=FACTORY_MAX_AGE_S, throttle_ms=100):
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


ARM_STATE_TOPIC = '/mc/avatar_hw/actuator_state'


def arm_motor_sample(message):
    """Raw Avatar-01 diagnostics. The safety gate applies ``arm_safety`` conservatively."""
    from arm_model import ALL_ARM_JOINTS
    timing = source_timing(message)
    if timing['source_stamp_ns'] is None:
        raise ValueError('motor_stamp_missing')
    items = message.get('act_item')
    if not isinstance(items, list) or len(items) not in (14, 15):
        raise ValueError('motor_coverage_invalid')
    by_id = {}
    for item in items:
        ident = item.get('id') if isinstance(item, dict) else None
        if type(ident) is not int or not 1 <= ident <= 15 or ident in by_id:
            raise ValueError('motor_id_invalid')
        by_id[ident] = item
    if 15 in by_id and by_id[15].get('name') != 'prismatic_motor':
        raise ValueError('unexpected_motor')
    motors = []
    for ident, joint in enumerate(ALL_ARM_JOINTS, 1):
        item = by_id.get(ident, {})
        if item.get('name') != joint.removesuffix('_joint') + '_motor':
            raise ValueError(f'motor_mapping_mismatch:{ident}')
        for key, low, high in [('status',0,65535), ('control_mode',-128,127), ('error_code',0,65535)]:
            if type(item.get(key)) is not int or not low <= item[key] <= high:
                raise ValueError(f'invalid_motor_field:{ident}:{key}')
        motors.append({k:item[k] for k in ('id','name','status','control_mode','error_code')})
    return {'timing':timing, 'source':ARM_STATE_TOPIC, 'motors':motors,
            'nonzero_error_ids':[m['id'] for m in motors if m['error_code']],
            'estop':None, 'fault':None, 'lead_through':None}


class ArmSafetySample:
    """Convert one actuator frame, retaining the previous frame's error ids."""

    def __init__(self):
        self.previous = set()

    def __call__(self, message):
        sample = arm_motor_sample(message)
        previous = self.previous
        self.previous = set(sample.get('nonzero_error_ids') or [])
        return {**sample, 'previous_nonzero_error_ids': sorted(previous)}


class FactorySensors:
    def __init__(self, url='ws://192.168.1.112:9090'):
        self.url, self.lock, self.readers = url, threading.RLock(), {}
        self.motor_query = threading.Lock()
        self.joint_owners = set()
        self.arm_reader = None

    def arm_diagnostics(self, connect=None):
        """Bounded, dedicated read; never start or stop the shared joints stream."""
        if connect is None:
            from websocket import create_connection as connect
        if not self.motor_query.acquire(blocking=False):
            raise RuntimeError('motor_query_busy')
        try:
            ws = connect(self.url, timeout=1, http_proxy_host=None)
            try:
                ws.send(json.dumps({'op':'subscribe', 'topic':ARM_STATE_TOPIC,
                                    'type':'mc_state_msgs/ActuatorState', 'queue_length':1, 'throttle_rate':50}))
                deadline = time.monotonic() + 1
                previous = received = errors = None
                while time.monotonic() < deadline:
                    ws.settimeout(max(.001, deadline-time.monotonic()))
                    try:
                        raw = ws.recv()
                    except Exception as exc:
                        # The socket's own timeout is what is left until the deadline.
                        if time.monotonic() >= deadline - .01:
                            raise RuntimeError('motor_feedback_timeout') from exc
                        raise
                    if len(raw) > 128*1024:
                        raise ValueError('motor_frame_too_large')
                    packet = json.loads(raw)
                    if packet.get('op') != 'publish' or packet.get('topic') != ARM_STATE_TOPIC:
                        continue
                    sample = arm_motor_sample(packet['msg'])
                    stamp = sample['timing']['source_stamp_ns']
                    if previous is not None:
                        gap = stamp - previous
                        if not 0 < gap <= 150_000_000 or time.monotonic() - received > .15:
                            raise RuntimeError('motor_feedback_gap_or_duplicate')
                        return {**sample, 'source_gap_ms':gap/1e6, 'previous_nonzero_error_ids':errors}
                    previous, received, errors = stamp, time.monotonic(), sample['nonzero_error_ids']
                raise RuntimeError('motor_feedback_timeout')
            finally:
                ws.close(timeout=.2)
        finally:
            self.motor_query.release()

    def arm_safety(self):
        """Per-arm sources for the driver's e-stop/fault gate.

        The robot-level EStopControl remains the emergency-stop authority; the
        arm motors have no separate JointControl status entry. The actuator
        topic adds per-arm emergency-stop mode and fault hints. Its fields have
        no public enum, so a nonzero status or error code, a retained previous-frame
        error, or the documented ERROR control mode is treated as a fault, and
        only the documented EMERGENCY_STOP mode is treated as an arm e-stop.
        On the healthy Y1 arms tested on 2026-12-30 the observed values were
        status=0, error_code=0 and control_mode=2; any other status still fails
        closed because the vendor enum is not published.
        A clean read does not by itself prove an e-stop was released; the
        system EStopControl source does that.

        The actuator state is read through one persistent subscription and a
        timestamped snapshot. Estop polling and the teach safety monitor can
        read it concurrently without opening a new WebSocket or taking the
        motor-diagnostics lock on every call.
        """
        with self.lock:
            if self.arm_reader is None:
                self.arm_reader = Subscription(
                    self.url,
                    [(ARM_STATE_TOPIC, 'mc_state_msgs/ActuatorState')],
                    ArmSafetySample(),
                    throttle_ms=50,
                ).start()
            reader = self.arm_reader
        sample = None
        deadline = time.monotonic() + FACTORY_MAX_AGE_S
        while sample is None:
            try:
                sample = reader.snapshot()
            except RuntimeError as exc:
                if (not str(exc).startswith('factory_source_loading')
                        or time.monotonic() >= deadline):
                    raise
                time.sleep(.02)
        motors = sample.get('motors') if isinstance(sample, dict) else None
        if not isinstance(motors, list) or len(motors) != 14:
            raise RuntimeError('arm_motor_coverage_invalid')
        previous = set(sample.get('previous_nonzero_error_ids') or [])
        result = {}
        for side, prefix in (('left_arm', 'L_'), ('right_arm', 'R_')):
            arm = [m for m in motors if isinstance(m, dict) and str(m.get('name', '')).startswith(prefix)]
            if len(arm) != 7:
                raise RuntimeError('arm_motor_coverage_invalid')
            result[side] = {
                'available': True,
                'estop': any(m.get('control_mode') == 4 for m in arm),
                'fault': any(m.get('error_code') != 0 or m.get('id') in previous
                             or m.get('control_mode') == 6 or m.get('status') != 0 for m in arm),
            }
        return result

    def start(self, camera_id=None, stream='color', owner='default'):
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
                                          lambda msg: image_frame(msg, stream),
                                          throttle_ms=1000 // RECORD_FPS if recording else 167)
                else:
                    reader = Subscription(self.url, [('/mc/joint_states', 'sensor_msgs/JointState')], joint_sample, throttle_ms=33)
                self.readers[key] = reader.start()
            if not camera_id:
                self.joint_owners.add(str(owner) if owner else 'default')
        return {'streams': [stream], 'read_only': True}

    def read(self, camera_id=None, stream='color'):
        key = (camera_id, stream) if camera_id else ('joints', '')
        with self.lock:
            reader = self.readers.get(key)
        if reader is None:
            raise RuntimeError('factory_subscription_not_started')
        return reader.snapshot()

    def stop(self, camera_id=None, stream='color', owner='default'):
        key = (camera_id, stream) if camera_id else ('joints', '')
        with self.lock:
            if not camera_id:
                self.joint_owners.discard(str(owner) if owner else 'default')
                if self.joint_owners:
                    return {'state': 'running', 'read_only': True, 'deferred': True,
                            'owners': sorted(self.joint_owners)}
            reader = self.readers.pop(key, None)
            if not camera_id:
                self.joint_owners.clear()
        if reader:
            reader.close()
        return {'state': 'idle', 'read_only': True}

    def close(self):
        with self.lock:
            readers, self.readers = list(self.readers.values()), {}
            arm_reader, self.arm_reader = self.arm_reader, None
            self.joint_owners.clear()
        for reader in readers:
            reader.close()
        if arm_reader is not None:
            arm_reader.close()
