"""Read-only inspection of coloured tabletop blocks from a bound RGB camera."""
from copy import deepcopy
import threading
import time
from uuid import uuid4

from common.vendor_runtime import action_schema, tool


# OpenCV hue is on [0, 179]. Red wraps around zero.
HUE_RANGES = {'red': ((0, 10), (170, 179)), 'yellow': ((20, 35),),
              'green': ((40, 85),), 'blue': ((95, 135),)}
COLOR_NAMES = {'red': '红色', 'yellow': '黄色', 'green': '绿色', 'blue': '蓝色'}


def detect_blocks(image):
    import cv2

    hsv = cv2.cvtColor(image, cv2.COLOR_BGR2HSV)
    min_area = image.shape[0] * image.shape[1] * 0.0005
    objects = []
    for color, ranges in HUE_RANGES.items():
        mask = cv2.inRange(hsv, (ranges[0][0], 100, 65), (ranges[0][1], 255, 255))
        for low, high in ranges[1:]:
            mask |= cv2.inRange(hsv, (low, 100, 65), (high, 255, 255))
        contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
        for contour in contours:
            area = cv2.contourArea(contour)
            if area < min_area:
                continue
            rectangle = cv2.minAreaRect(contour)
            (cx, cy), (width, height), angle = rectangle
            if min(width, height) <= 0 or area < 0.75 * width * height:
                continue
            polygon = cv2.approxPolyDP(contour, 0.02 * cv2.arcLength(contour, True), True)
            corners = polygon.reshape(4, 2).tolist() if len(polygon) == 4 and cv2.isContourConvex(polygon) else None
            objects.append({'color': color, 'center_px': [float(cx), float(cy)],
                            'rectangle_px': corners,
                            'bbox_px': list(cv2.boundingRect(contour)), 'image_angle_deg': float(angle)})
    return sorted(objects, key=lambda item: (item['color'], *item['center_px']))


class SceneTransport:
    def __init__(self, ros2, source, output, callback):
        from rclpy.node import Node
        from rclpy.qos import QoSProfile, ReliabilityPolicy
        from sensor_msgs.msg import CompressedImage
        from std_msgs.msg import String

        self.ros2 = ros2
        self.node = Node(output.strip('/').replace('/', '_'), context=ros2.ctx_core)
        self.attached = False
        self.message_type = String
        try:
            qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)
            self.node.create_subscription(CompressedImage, source, callback, qos)
            self.publisher = self.node.create_publisher(String, output, 10)
            ros2.executor_core.add_node(self.node)
            self.attached = True
        except Exception:
            self.close()
            raise

    def publish(self, text):
        self.publisher.publish(self.message_type(data=text))

    def close(self):
        try:
            if self.attached:
                self.ros2.executor_core.remove_node(self.node)
        finally:
            self.node.destroy_node()


class SceneInspect:
    def __init__(self, namespace, ros2, transport_factory=SceneTransport):
        self.ros2 = ros2
        self.topic = f'/{namespace}/piper/scene_inspect/text'
        self.topics = [{'topic': self.topic, 'format': 'text/plain'}]
        self.transport_factory = transport_factory
        self.lock = threading.RLock()
        self.transport = None
        self.source = None
        self.frame = None
        self.observation = None
        self.observation_received_at = None
        self.generation = 0

    def get_tools(self):
        schema = action_schema({'inspect': ([], 'Inspect the latest overhead RGB frame.'),
                                'resolve_object': (['object_id'], 'Read a target from the latest inspection.'),
                                'info': ([], 'Read source and stream status.')},
                               {'object_id': {'type': 'string', 'description': 'ID returned by inspect.'}})
        return [tool('scene_inspect', 'processor',
                     'Inspect red, yellow, green and blue blocks in an overhead RGB image.',
                     schema, topic_in=[{'format': 'image/jpeg'}], topic_out=self.topics)]

    def start(self):
        # Core binds the source when starting the canvas card.
        pass

    def _bind(self, source):
        if not isinstance(source, str) or not source.startswith('/'):
            raise ValueError('Connect an overhead RGB camera to Scene Inspect.')
        with self.lock:
            if self.transport is not None and source == self.source:
                return self.info()
            if self.ros2 is None:
                raise RuntimeError('Scene Inspect requires the Core ROS2 context.')
            self.stop()
            generation = self.generation
            self.transport = self.transport_factory(
                self.ros2, source, self.topic, lambda msg: self._receive(msg, generation))
            self.source = source
            return self.info()

    def _receive(self, message, generation):
        with self.lock:
            if generation == self.generation:
                stamp = message.header.stamp
                self.frame = (bytes(message.data), stamp.sec * 1000 + stamp.nanosec // 1_000_000,
                              time.monotonic())

    def stop(self):
        with self.lock:
            self.generation += 1
            transport, self.transport = self.transport, None
            self.source = self.frame = self.observation = self.observation_received_at = None
            if transport is not None:
                transport.close()
            return self.info()

    def info(self):
        with self.lock:
            state = 'idle'
            if self.transport is not None:
                state = 'running' if self.frame and time.monotonic() - self.frame[2] <= 2 else 'loading'
            return {'state': state, 'input_topic': self.source, 'topic_out': self.topics}

    def inspect(self):
        import cv2
        import numpy as np

        with self.lock:
            frame, generation = self.frame, self.generation
            if self.transport is None or frame is None or time.monotonic() - frame[2] > 2:
                raise RuntimeError('No recent overhead camera frame is available.')
        data, stamp, received_at = frame
        image = cv2.imdecode(np.frombuffer(data, dtype=np.uint8), cv2.IMREAD_COLOR)
        if image is None:
            raise RuntimeError('The overhead camera frame is not a decodable image.')
        observation_id = uuid4().hex
        objects = detect_blocks(image)
        lines = []
        for index, item in enumerate(objects, 1):
            item['object_id'] = f'{observation_id}:{index}'
            x, y = item['center_px']
            lines.append(f'{COLOR_NAMES[item["color"]]}方块 {item["object_id"]}，中心像素 ({x:.1f}, {y:.1f})')
        text = '顶视相机观察：' + ('；'.join(lines) if lines else '未检测到四色方块。')
        result = {'observation_id': observation_id, 'timestamp_ms': stamp or None,
                  'image_size_px': [image.shape[1], image.shape[0]], 'objects': objects, 'text': text}
        with self.lock:
            if generation != self.generation or self.transport is None:
                raise RuntimeError('Camera binding changed during inspection.')
            self.transport.publish(text)
            self.observation = deepcopy(result)
            self.observation_received_at = received_at
        return result

    def resolve_object(self, object_id, *, max_age=None):
        with self.lock:
            observation = self.observation
            if observation is not None:
                for item in observation['objects']:
                    if item['object_id'] == object_id:
                        if max_age is not None and time.monotonic() - self.observation_received_at > max_age:
                            raise ValueError('The observation expired. Inspect the scene again.')
                        return deepcopy({
                            'observation_id': observation['observation_id'],
                            'timestamp_ms': observation['timestamp_ms'],
                            'image_size_px': observation['image_size_px'],
                            'input_topic': self.source,
                            'object': item,
                            'objects': observation['objects'],
                        })
        raise ValueError('Unknown object_id for the latest observation. Run inspect and choose an object again.')

    def dispatch(self, action, args):
        if action == 'start':
            return self._bind(args.get('input_topic'))
        if action == 'resolve_object':
            return self.resolve_object(args.get('object_id'))
        if action in {'stop', 'info', 'inspect'}:
            return getattr(self, action)()
        raise ValueError('Unsupported Scene Inspect action.')
