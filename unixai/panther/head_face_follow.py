"""Panther visual follow. Only the driver process owns the head publisher."""
import json
import math
import multiprocessing as mp
import os
import queue
import threading
import time
from uuid import uuid4

NAME = 'head_face_follow'
MAX_AGE = 0.45
YAW_DEADBAND = .045
PITCH_DEADBAND = .07


def people(data, now):
    stamp = data['timestamp']
    latency = data.get('latency_ms', 0)
    objects = data['objects']
    if (type(stamp) not in (int, float) or type(latency) not in (int, float)
            or not 0 <= latency <= 1000 * MAX_AGE or not 0 <= now - stamp <= MAX_AGE
            or now - stamp + latency / 1000 > MAX_AGE or data.get('error')
            or data.get('available') is False or not isinstance(objects, list)
            or len(objects) > 256 or data.get('count', len(objects)) != len(objects)):
        raise ValueError('invalid or stale VOP frame')
    boxes = []
    for obj in objects:
        if obj['name'] not in ('person', 'human', '人'):
            continue
        score = obj['confidence']
        if type(score) not in (float, int) or not 0.55 <= score <= 1:
            continue
        x, y, u, v = obj['bbox']
        if (all(type(a) in (float, int) for a in (x, y, u, v))
                and 0 <= x < u <= 640 and 0 <= y < v <= 480):
            boxes.append((x, y, u, v))
    return stamp - latency / 1000, boxes


def choose(boxes, faces, anchor):
    candidates = []
    for x, y, w, h in faces:
        cx, cy = x + w / 2, y + h / 2
        if any(l <= cx <= r and t <= cy <= t + .6 * (b - t) for l, t, r, b in boxes):
            point = (cx / 320 - 1, cy / 240 - 1)
            candidates.append((math.dist(point, anchor or (0, 0)), point))
    candidates.sort()
    if not candidates or (anchor and candidates[0][0] > .35):
        return None
    if len(candidates) > 1 and candidates[1][0] - candidates[0][0] < .12:
        return None
    return candidates[0][1]


def _receive(topic, out, done):
    # Keep FastDDS in the Core domain, separate from the vendor ROS context.
    os.environ.update(RMW_IMPLEMENTATION='rmw_fastrtps_cpp',
                      FASTRTPS_DEFAULT_PROFILES_FILE='/opt/phanthy-motus/dds-local.xml')
    import cv2
    import numpy as np
    import rclpy
    from rclpy.qos import QoSProfile, ReliabilityPolicy
    from sensor_msgs.msg import CompressedImage
    from std_msgs.msg import String

    cv2.setNumThreads(1)
    root = getattr(getattr(cv2, 'data', None), 'haarcascades', '/usr/share/opencv4/haarcascades')
    detector = cv2.CascadeClassifier(os.path.join(root, 'haarcascade_frontalface_default.xml'))
    if detector.empty():
        raise RuntimeError('missing OpenCV face cascade')
    rclpy.init(domain_id=int(os.getenv('AGENT_CORE_ROS_DOMAIN_ID', '42')))
    node = rclpy.create_node('panther_face_input', enable_rosout=False, start_parameter_services=False)
    qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)
    image = None
    last = 0
    anchor = None
    seen = 0

    def rgb(msg):
        nonlocal image
        image = time.time(), msg.data

    def detect(msg):
        nonlocal last, anchor, seen, image
        now = time.time()
        point = None
        observed = now
        if now - seen > .8:
            anchor = None
        try:
            data = json.loads(msg.data) if len(msg.data) <= 262144 else None
            observed, boxes = people(data, now)
            if data['timestamp'] <= last:
                return
            last = data['timestamp']
            if image and boxes and abs(image[0] - observed) <= .25:
                received, raw = image
                image = None
                observed = min(observed, received)
                gray = cv2.imdecode(np.frombuffer(raw, np.uint8), cv2.IMREAD_GRAYSCALE)
                if gray is not None and gray.shape == (480, 640):
                    faces = detector.detectMultiScale(gray, 1.15, 5, minSize=(32, 32))
                    point = choose(boxes, faces, anchor)
        except (ValueError, TypeError, KeyError, OverflowError, cv2.error):
            point = None
        if point is not None:
            anchor, seen = point, now
        out.put((observed, point), timeout=.3)

    node.create_subscription(CompressedImage, topic, rgb, qos)
    node.create_subscription(String, topic + '/objects', detect, qos)
    try:
        while not done.is_set():
            rclpy.spin_once(node, timeout_sec=.1)
    finally:
        node.destroy_node()
        rclpy.shutdown()


def step(point, current, previous, limits, speed, dt):
    target = []
    # Image right is negative yaw; image down is positive controller pitch.
    axes = ((-point[0], YAW_DEADBAND, 4.0), (point[1], PITCH_DEADBAND, 2.0))
    for (error, deadband, gain), q, prev, (lo, hi) in zip(axes, current, previous, limits):
        if not lo <= q <= hi or not math.isfinite(q):
            raise RuntimeError('head feedback outside limits')
        delta = math.copysign(min(1, max(0, abs(error) - deadband) * gain), error) * speed * dt
        lead = math.radians(2)
        if abs(prev - q) > lead + 1e-6:
            raise RuntimeError('head feedback lag')
        target.append(max(lo, q - lead, min(hi, q + lead, prev + delta)))
    return target


class HeadFaceFollow:
    name = NAME

    def __init__(self, device, camera):
        self.device = device
        self.camera = camera
        self.topic = camera + '/objects'
        self.bound = False
        self.state = 'idle'
        self.yaw_limit = None
        self.error = None

    def get_tool(self):
        return {'name': NAME, 'type': 'actuator', 'multiInstance': False,
                'description': 'Panther 头部跟随：连接 camera_color → VOP，保持人脸居中',
                'topic_in': [{'topic': self.topic, 'format': 'data/json', 'desc': 'VOP person + bbox'}],
                'topic_out': [], 'inputSchema': {
                    'type': 'object', 'additionalProperties': False,
                    'properties': {'action': {'type': 'string', 'default': 'follow',
                                              'enum': ['follow', 'pause', 'start', 'stop', 'info', 'cancel']},
                                   'input_topic': {'type': 'string', 'enum': [self.topic]}},
                    'x-action-params': {'follow': {'params': []}, 'pause': {'params': []}},
                    'x-resource': 'head',
                    'x-hooks': {'on_interrupt_motion': {'action': 'stop'}, 'on_interrupt_all': {'action': 'stop'}},
                    'x-completion': {'background': True, 'timeout': 0, 'silent_completion': True}}}

    def start(self):
        pass

    def stop(self):
        return self.dispatch('stop', {})

    def response_sent(self, action_id):
        if str(action_id).startswith('panther_follow_'):
            self.device._head_gesture_gate.release(str(action_id))

    def dispatch(self, action, args):
        dev = self.device
        with dev._head_arb_lock:
            with dev._head_lock:
                active = dev._head_active
                owned = active and active['action'] == 'follow'
            if action in ('stop', 'cancel', 'pause'):
                if action == 'stop':
                    self.bound = False
                return dev._stop_head('cancelled_by_request', 5) if owned else {'state': 'idle'}
            if action in ('start', 'follow'):
                topics = args.get('input_topics') or []
                if args.get('input_topic'):
                    topics = [args['input_topic'], *topics]
                if topics:
                    self.bound = all(t == self.topic for t in topics)
                    if not self.bound:
                        if owned:
                            dev._stop_head('input_changed', 5)
                        raise ValueError('expected ' + self.topic)
            if action in ('info', 'start'):
                return {'state': self.state, 'input_connected': self.bound, 'error': self.error,
                        'yaw_limit': self.yaw_limit if self.state == 'tracking' else None,
                        'speed_deg_s': active['speed_deg_s'] if owned else None,
                        'topic_in': self.get_tool()['topic_in'], 'topic_out': []}
            if action != 'follow' or not self.bound:
                raise ValueError('connect camera_color → VOP → head_face_follow and select follow')
            if owned:
                return {'state': self.state, 'action_id': active['action_id']}
            if active:
                raise RuntimeError('head busy')
            _, cfg, _ = dev._head_preflight('head')
            speed, rate = dev._head_motion_timing(cfg, 'high')
            ident = 'panther_follow_' + uuid4().hex
            job = dict(action='follow', action_id=ident, stop=threading.Event(), speed='high', speed_deg_s=speed)
            self.yaw_limit = None
            self.state, self.error = 'waiting_for_data', None
            dev._head_gesture_gate.open(ident)
            try:
                dev._start_head_worker(job, self.run, (job, rate), NAME)
            except Exception:
                dev._head_gesture_gate.close(ident)
                self.state = 'idle'
                raise
            return {'state': 'queued', 'action_id': ident}

    def run(self, job, rate):
        dev = self.device
        ident = job['action_id']
        status, result = 'cancelled', {'action': 'follow'}
        try:
            self.track(job, rate)
        except Exception as exc:
            status = 'error'
            result['error'] = self.error = str(exc)
        finally:
            with dev._head_lock:
                if dev._head_active is job:
                    dev._head_active = None
                    self.state = 'error' if self.error else 'idle'
            dev.finish_face_follow(ident, status, result)

    def track(self, job, rate):
        ctx = mp.get_context('spawn')
        frames, done = ctx.Queue(3), ctx.Event()
        proc = ctx.Process(target=_receive, args=(self.camera, frames, done), daemon=True)
        proc.start()
        try:
            self.control(job, rate, frames, proc)
        finally:
            done.set()
            proc.join(1)
            if proc.is_alive():
                proc.terminate()
                proc.join(1)
            frames.close()

    def control(self, job, rate, frames, proc):
        from contracts import HEAD_JOINTS
        from std_msgs.msg import Float64MultiArray
        dev = self.device
        speed = math.radians(job['speed_deg_s'])
        previous = point = None
        stamp = 0
        while not job['stop'].wait(1 / rate):
            if not proc.is_alive():
                raise RuntimeError('face input process exited')
            now = time.time()
            if not 0 <= now - stamp <= MAX_AGE:
                point = previous = None
                self.state = 'waiting_for_data'
            while True:
                try:
                    ts, xy = frames.get_nowait()
                except queue.Empty:
                    break
                if ts <= stamp or not 0 <= time.time() - ts <= MAX_AGE:
                    continue
                stamp = ts
                if xy is None or point is None or math.dist(point, xy) > .35:
                    self.state = 'waiting_face' if xy is None else 'acquiring'
                    previous = None
                else:
                    self.state = 'tracking'
                point = xy
            if self.state != 'tracking':
                continue
            current, _, limits = dev._head_preflight('head')
            q = [current[k] for k in HEAD_JOINTS]
            old = previous or q
            target = step(point, q, old, [limits[k] for k in HEAD_JOINTS], speed, 1 / rate)
            lo, hi = limits[HEAD_JOINTS[0]]
            self.yaw_limit = ('right' if point[0] > YAW_DEADBAND and target[0] <= lo else
                              'left' if point[0] < -YAW_DEADBAND and target[0] >= hi else None)
            if job['stop'].is_set() or not 0 <= time.time() - stamp <= MAX_AGE:
                continue
            if target != old:
                msg = Float64MultiArray()
                msg.data = target
                dev._head_pub.publish(msg)
            previous = target
