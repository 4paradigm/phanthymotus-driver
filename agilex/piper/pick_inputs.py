"""Synchronize Pick and Drop's RGB, depth and VOP input metadata."""
from collections import deque
import json
import math
import threading
import time

from agilex.piper.monitor import JOINT_NAMES

CHANNELS = ('rgb', 'depth', 'objects', 'joints')
FORMATS = ('image/jpeg', 'image/depth-zlib', 'data/json', 'sensor/skeleton')
MAX_SKEW_MS = 200
MAX_DEPTH_BYTES = 1024 * 1024


class PickInputs:
    def __init__(self, runtime, sources=None):
        self.runtime = runtime
        self.lock = threading.RLock()
        self.node = None
        self.topics = ()
        self.sources = sources
        self.channels = (*CHANNELS[:3], 'left_joints', 'right_joints') if sources else CHANNELS
        self.formats = (*FORMATS[:3], 'sensor/skeleton', 'sensor/skeleton') if sources else FORMATS
        self.frames = {channel: deque(maxlen=240) for channel in self.channels}

    def bind(self, args):
        topics = args.get('input_topics', [])
        config = self.runtime.config.get('pick_and_drop') or {}
        rgb = self.sources['front'] if self.sources else config.get('camera_topic')
        depth = config.get('depth_topic')
        if not isinstance(rgb, str) or not isinstance(depth, str):
            raise ValueError('Configure the calibrated RGB and depth topics.')
        joints = (self.sources['left_joints'], self.sources['right_joints']) if self.sources else (
            self.runtime.topic.rsplit('/', 1)[0] + '/state/joints',)
        ordered = (rgb, depth, rgb + '/objects', *joints)
        if not isinstance(topics, list) or len(topics) != len(ordered) or any(
                not isinstance(topic, str) for topic in topics) or set(topics) != set(ordered):
            raise ValueError('Connect the calibrated RGB, depth, matching VOP and required PiPER joints streams.')
        with self.lock:
            if self.topics == tuple(ordered):
                return
            self.close()
            self._subscribe(tuple(ordered))

    def _subscribe(self, topics):
        from rclpy.node import Node
        from rclpy.qos import qos_profile_sensor_data
        from sensor_msgs.msg import CompressedImage
        from std_msgs.msg import String

        ros2 = self.runtime.ros2
        if ros2 is None:
            raise RuntimeError('Pick and Drop requires the Core ROS2 context.')
        name = self.runtime.topic.strip('/').replace('/', '_') + '_pick_inputs'
        node = Node(name, context=ros2.ctx_core)
        try:
            for channel, topic, msg_type in zip(self.channels, topics, (CompressedImage, CompressedImage, *([String] * (len(topics) - 2)))):
                node.create_subscription(msg_type, topic,
                    lambda msg, kind=channel: self.receive(node, kind, msg), qos_profile_sensor_data)
            ros2.executor_core.add_node(node)
        except Exception:
            node.destroy_node()
            raise
        self.node = node
        self.topics = topics

    def close(self):
        with self.lock:
            node, self.node = self.node, None
            self.topics = ()
            for buffer in self.frames.values():
                buffer.clear()
        if node is not None:
            try:
                self.runtime.ros2.executor_core.remove_node(node)
            finally:
                node.destroy_node()

    def receive(self, node, channel, msg):
        if channel.endswith('joints'):
            try:
                if len(msg.data) > 262144:
                    return
                doc = json.loads(msg.data)
                entries = doc['joints']
                timestamp_ms = doc['timestamp_ms']
                if (doc.get('format') != 'sensor/skeleton' or doc.get('position_unit') != 'rad'
                        or type(timestamp_ms) not in (int, float) or len(entries) != len(JOINT_NAMES)):
                    return
                angles = {entry['name']: entry['q'] for entry in entries}
                if set(angles) != set(JOINT_NAMES) or any(type(q) not in (int, float)
                                                         or not math.isfinite(q) for q in angles.values()):
                    return
                data = tuple(math.degrees(angles[name]) for name in JOINT_NAMES)
                if not all(map(math.isfinite, data)):
                    return
            except (ValueError, TypeError, KeyError, AttributeError, OverflowError):
                return
        elif channel == 'objects':
            try:
                if len(msg.data) > 262144:
                    return
                doc = json.loads(msg.data)
                stamp = doc['timestamp']
                latency = doc.get('latency_ms', 0)
                objects = doc['objects']
                if (type(stamp) not in (int, float) or type(latency) not in (int, float)
                        or not math.isfinite(stamp) or not math.isfinite(latency)
                        or latency < 0 or not isinstance(objects, list)):
                    return
                data = [obj['position'] for obj in objects if isinstance(obj, dict)
                        and isinstance(obj.get('position'), list) and len(obj['position']) == 2
                        and all(type(v) in (int, float) and -1 <= v <= 1 for v in obj['position'])]
                timestamp_ms = stamp * 1000 - latency
            except (ValueError, TypeError, KeyError, AttributeError, OverflowError):
                return
        else:
            expected = 'jpeg' if channel == 'rgb' else '16UC1; compressedDepth zlib'
            if msg.format != expected or not msg.data:
                return
            stamp = msg.header.stamp
            timestamp_ms = stamp.sec * 1000 + stamp.nanosec // 1_000_000
            if channel == 'depth' and len(msg.data) > MAX_DEPTH_BYTES:
                return
            data = bytes(msg.data) if channel == 'depth' and self.sources else None
        if not math.isfinite(timestamp_ms) or timestamp_ms <= 0:
            return
        with self.lock:
            if node is self.node:
                self.frames[channel].append((timestamp_ms, data))

    def measured_joints(self, side=None):
        with self.lock:
            buffer = self.frames[f'{side}_joints' if self.sources else 'joints']
            if not buffer:
                raise RuntimeError('No valid measured joints sample from the connected PiPER card.')
            stamp, angles = max(buffer, key=lambda item: item[0])
        if not 0 <= time.time() * 1000 - stamp <= 500:
            raise RuntimeError('The connected PiPER joints sample is stale.')
        return angles

    def verify(self, target, *, include_depth=False):
        stamp = target.get('timestamp_ms')
        width, height = target['image_size_px']
        x, y, w, h = target['object']['bbox_px']
        with self.lock:
            if not self.topics or target['input_topic'] != self.topics[0] or not stamp:
                raise RuntimeError('Inspect the connected RGB stream before previewing.')
            if not any(s == stamp for s, _ in self.frames['rgb']):
                raise RuntimeError('The RGB frame from Scene Inspect is not available in Pick and Drop.')
            depth_stamp, payload = min(self.frames['depth'], key=lambda item: abs(item[0] - stamp),
                                       default=(math.inf, None))
            depth_skew = abs(depth_stamp - stamp)
            if depth_skew > MAX_SKEW_MS or (include_depth and not payload):
                raise RuntimeError('No synchronized depth frame for the selected observation.')
            matches = [abs(s - stamp) for s, positions in self.frames['objects']
                       if abs(s - stamp) <= MAX_SKEW_MS and any(
                           x <= (u + 1) * width / 2 < x + w
                           and y <= (v + 1) * height / 2 < y + h for u, v in positions)]
            if not matches:
                raise RuntimeError('No synchronized VOP detection overlaps the selected object.')
            result = {'rgb_timestamp_ms': stamp, 'depth_skew_ms': depth_skew, 'vop_skew_ms': min(matches)}
            if include_depth:
                result['depth_payload'] = payload
            return result
