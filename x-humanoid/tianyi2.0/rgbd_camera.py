"""One calibrated depth stream shared by original sensor cards and consumers.

The vendor must already express depth in the color optical reference frame.
Different intrinsics still require reprojection: sampling color along the depth
rays also removes its distortion. The resulting two 640x480 images share K.
"""
from collections import deque
from contextlib import ExitStack
from array import array
from copy import copy, deepcopy
import json
import math
import os
import queue
import struct
import threading
import time
import uuid
import zlib

import numpy as np

from common.camera_info import build as build_camera_info
from camera_mount import BodyMountSource, quaternion_to_rotation_matrix
from capture_clock import host_clock_reference


# Orthonormalized nominal standing-walk body_from_camera rigid transform observed
# on Tianyi 2.0 (t = [0.0742, 0.0075, 1.4921] m, optical z pitched down ~7.03 deg,
# yaw -0.27 deg). Used only as a TF-unavailable static fallback when live /tf is
# absent; live capture-time TF always takes precedence.
TIANYI_NOMINAL_BODY_FROM_CAMERA = (
    (-0.005142984761087, -0.122350695283126, 0.992473605226599, 0.074186267539436),
    (-0.999978683791337, 0.004621725320300, -0.004612116434833, 0.007519384397914),
    (-0.004022644738477, -0.992476169496678, -0.122371856693067, 1.492072074195778),
    (0.0, 0.0, 0.0, 1.0),
)


def make_geometry(color, depth, *, registered):
    if not registered or not color.header.frame_id or color.header.frame_id != depth.header.frame_id:
        raise ValueError('vendor-registered common optical reference is required')
    for info in (color, depth):
        k = np.asarray(info.k, float).reshape(3, 3)
        if (info.width <= 0 or info.height <= 0 or not np.isfinite(k).all() or
                k[0, 0] <= 0 or k[1, 1] <= 0 or not np.allclose(k[2], [0, 0, 1]) or
                k[0, 1] != 0 or k[1, 0] != 0):
            raise ValueError('invalid source pinhole intrinsics')
    if np.any(np.asarray(depth.d) != 0):
        raise ValueError('registered depth must have rectified rays')
    if color.distortion_model not in ('plumb_bob', 'rational_polynomial') or len(color.d) not in (5, 8):
        raise ValueError('unsupported source color distortion')
    distortion = np.zeros(8)
    distortion[:len(color.d)] = color.d
    if not np.isfinite(distortion).all():
        raise ValueError('invalid color distortion')
    width, height = depth.width, depth.height
    crop_w, crop_h = min(width, height * 4 // 3), min(height, width * 3 // 4)
    left, top = (width - crop_w) // 2, (height - crop_h) // 2
    k = np.asarray(depth.k, float).reshape(3, 3).copy()
    sx, sy = 640 / crop_w, 480 / crop_h
    k[0, 0] *= sx
    k[1, 1] *= sy
    k[0, 2] = (k[0, 2] - left + .5) * sx - .5
    k[1, 2] = (k[1, 2] - top + .5) * sy - .5
    u, v = np.meshgrid(np.arange(640), np.arange(480))
    def project(matrix):
        x, y = (u - matrix[0, 2]) / matrix[0, 0], (v - matrix[1, 2]) / matrix[1, 1]
        r2 = x*x + y*y
        k1, k2, p1, p2, k3, k4, k5, k6 = distortion
        radial = (1 + k1*r2 + k2*r2**2 + k3*r2**3) / (1 + k4*r2 + k5*r2**2 + k6*r2**3)
        xd = x*radial + 2*p1*x*y + p2*(r2 + 2*x*x)
        yd = y*radial + p1*(r2 + 2*y*y) + 2*p2*x*y
        maps = dict(color_x=(color.k[0]*xd + color.k[2]).astype(np.float32),
                    color_y=(color.k[4]*yd + color.k[5]).astype(np.float32),
                    depth_x=(depth.k[0]*x + depth.k[2]).astype(np.float32),
                    depth_y=(depth.k[4]*y + depth.k[5]).astype(np.float32))
        valid = np.ones((480, 640), dtype=bool)
        for kind, camera in (('color', color), ('depth', depth)):
            mx, my = maps[kind+'_x'], maps[kind+'_y']
            valid &= (np.isfinite(mx) & np.isfinite(my) & (mx >= 0) & (mx <= camera.width-1)
                      & (my >= 0) & (my <= camera.height-1))
        return maps, valid

    maps, valid = project(k)
    if not valid.all():
        # Keep a centered 4:3 window fully inside both measured image fields.
        # A one-pixel margin protects interpolation between the sampled rays.
        radius = np.maximum(np.abs(u-320.)/320., np.abs(v-240.)/240.)
        extent = float(radius[~valid].min()) - 1./240.
        if extent <= 0:
            raise ValueError('RGB-D has no usable common central field of view')
        zoom = 1./extent
        k[:2] *= zoom
        k[0, 2] += 320.*(1.-zoom)
        k[1, 2] += 240.*(1.-zoom)
        maps, valid = project(k)
        if not valid.all():
            raise ValueError('RGB-D common field cannot be rectified without missing image rays')
    return dict(K=k, frame_id=depth.header.frame_id, **maps)


def camera_declarations(root, geometry, clock, *, color_topic=None, depth_topic=None):
    common = dict(id=root + '/rectified',
                  width=640, height=480, K=geometry['K'].ravel().tolist(), D=[0.] * 5,
                  distortion_model='pinhole', source='derived-from-K',
                  vendor=dict(frame_id=geometry['frame_id'], clock_id=clock,
                              registration='registered_rectified',
                              registration_source='orbbec_hw_registered_common_optical_rays',
                              timestamp_semantics='source_capture_mapped'))
    color = build_camera_info(**common, topic=color_topic or root + '/color', format='image/jpeg')
    depth = build_camera_info(**common, topic=depth_topic or root + '/depth', format='image/depth-zlib')
    depth['vendor'].update(depth_unit='mm', depth_source='measured')
    return [color, depth]


def _stamp(msg):
    return msg.header.stamp.sec * 10**9 + msg.header.stamp.nanosec


def _cdr_header_stamp_ns(raw):
    """Extract std_msgs/Header stamp (ns) from CDRv1-encoded ROS 2 Image bytes.

    Returns None if the payload does not start with a recognized CDRv1
    encapsulation header so callers fall back to full deserialization.
    """
    if len(raw) < 12 or raw[0] != 0:
        return None
    endian = raw[1]
    if endian == 1:
        sec, nanosec = struct.unpack_from('<iI', raw, 4)
    elif endian == 0:
        sec, nanosec = struct.unpack_from('>iI', raw, 4)
    else:
        return None
    if nanosec >= 1_000_000_000:
        return None
    return sec * 1_000_000_000 + nanosec


class _MountNode:
    """TF stays on robot domain 0; mount packets follow images to domain 42."""
    def __init__(self, source, output):
        self.source, self.output = source, output

    def __getattr__(self, name):
        return getattr(self.source, name)

    def create_publisher(self, *args, **kwargs):
        return self.output.create_publisher(*args, **kwargs)

    def destroy_publisher(self, publisher):
        if self.output.destroy_publisher(publisher) is False:
            # Bridged publishers are not registered with the ROS output node.
            publisher.destroy()


class _ExecutorRunner:
    """Spin a SingleThreadedExecutor on a daemon thread and shut down cleanly."""
    def __init__(self, context, node, name, *, on_error=None, stop_on_context_shutdown=True):
        from rclpy.executors import SingleThreadedExecutor
        self.executor = SingleThreadedExecutor(context=context)
        self.executor.add_node(node)
        self.stopped = threading.Event()
        self._on_error = on_error
        if stop_on_context_shutdown:
            context.on_shutdown(self.request_stop)
        self.thread = threading.Thread(target=self._spin, name=name, daemon=True)
        self.thread.start()

    def request_stop(self):
        # Context shutdown may hold its lock; let the spin thread clean up.
        self.stopped.set()
        self.executor.wake()

    def _spin(self):
        from rclpy.executors import ExternalShutdownException, ShutdownException
        try:
            while not self.stopped.is_set():
                self.executor.spin_once(timeout_sec=.05)
        except (ExternalShutdownException, ShutdownException):
            pass
        except Exception as error:
            if not self.stopped.is_set():
                self.stopped.set()
                if self._on_error is not None:
                    self._on_error(error)
        finally:
            self.stopped.set()
            self.executor.shutdown(timeout_sec=5)

    def stop(self, timeout=5):
        self.request_stop()
        self.thread.join(timeout=timeout)
        if self.thread.is_alive():
            raise RuntimeError(f'{self.thread.name} callbacks did not stop')


class _TianyiBodyMount(BodyMountSource):
    """Release TF subscriptions only after their executor has finished taking messages."""
    def __init__(self, context, output, root, **kwargs):
        from rclpy.node import Node
        joint_source = kwargs.pop('joint_source', None)
        accel_source = kwargs.pop('accel_source', None)
        with ExitStack() as rollback:
            source = Node('tianyi_body_mount_tf', context=context)
            rollback.callback(source.destroy_node)
            fk_lock = threading.Lock()
            fk_source = None
            body_frame = kwargs.get('body_frame', 'base_link')
            def _fk_fallback(stamp_ns, child_frame):
                nonlocal fk_source
                with fk_lock:
                    if fk_source is None:
                        from head_body_mount import HeadBodyMountSource
                        fk_kwargs = {'body_frame': body_frame}
                        if joint_source is not None:
                            fk_kwargs['joint_source'] = joint_source
                        if accel_source is not None:
                            fk_kwargs['accel_source'] = accel_source
                        fk_sub_node = (
                            None if (joint_source is not None and accel_source is not None)
                            else source
                        )
                        fk_source = HeadBodyMountSource(
                            fk_sub_node, None, root + '/body_mount',
                            **fk_kwargs,
                        )
                        self._fk_source = fk_source
                        if fk_sub_node is not None:
                            runner = getattr(self, '_runner', None)
                            if runner is not None:
                                runner.executor.wake()
                pkt = fk_source.compute_packet(stamp_ns, child_frame)
                if pkt.get('status') == 'available' and 'matrix' in pkt:
                    return pkt['matrix'], 'calibrated_joint_fk'
                return None
            kwargs.setdefault('fallback_provider', _fk_fallback)
            self._fk_source = None
            super().__init__(_MountNode(source, output), root, **kwargs)
            rollback.callback(super().close)
            self._runner = _ExecutorRunner(
                context, source, 'tianyi_body_mount_tf',
                on_error=self._on_tf_error, stop_on_context_shutdown=False)
            rollback.callback(self._runner.stop)
            rollback.pop_all()

    def _on_tf_error(self, error):
        with self._lock:
            self._setup_reason = f'body mount TF callbacks: {error}'
            self.reset()

    def close(self):
        if getattr(self, '_runner', None) is None:
            super().close()
            return
        self._runner.stop(timeout=5)
        self._runner = None
        super().close()
        self.node.source.destroy_node()


_MIN_IMAGE_AGE_NS = -50_000_000
_MAX_IMAGE_AGE_NS = 500_000_000
_STARTUP_CLOCK_MIN_FRAMES = 15
_IMAGE_PAIR_SKEW_NS = 20_000_000
# Camera gyro/accel and color optical sensors are rigidly mounted on the same
# PCB (published via /tf_static). Refresh cached TF extrinsics periodically and
# immediately on set_transform_static, frame change, or lifecycle restart.
_IMU_EXTRINSICS_CACHE_TTL_S = 10.0
_IMU_EXTRINSICS_MISSING_TRANS_TTL_S = 1.0
_FK_ACCEL_UPDATE_INTERVAL_S = 0.05  # 20 Hz advisory gravity pitch cross-check


def _fresh_images(*images, reserve_ns=0):
    now = time.time_ns()
    return all(0 < _stamp(image) and _MIN_IMAGE_AGE_NS <= now - _stamp(image) <= _MAX_IMAGE_AGE_NS - reserve_ns
               for image in images)


class RgbdCameraPlugin:
    def __init__(self, config, namespace, ros2, *, clock_step_fn=None, restart_camera_fn=None,
                 joint_source=None):
        import rclpy
        from rclpy.context import Context
        from rclpy.node import Node
        self.root = '/' + namespace + '/camera/rgbd'
        self.clients = {}
        self.client_epochs = {}
        self._clock_step_fn = clock_step_fn
        self._restart_camera_fn = restart_camera_fn
        self.joint_source = joint_source
        self._fk_accel_lock = threading.Lock()
        self._fk_imu_pitch_down = None
        self._fk_imu_stamp_ns = 0
        self._fk_imu_last_update_mono = 0.0
        self._imu_extrinsics_cache = {}
        self._imu_tf_generation = 0
        self.lifecycle_lock = threading.RLock()
        self.image_publish_lock = threading.Lock()
        self.frame_interval_ns = round(1_000_000_000 / max(1., min(float(config.get('hz', 10)), 15.)))
        self.clock = 'orbbec_head_global_ros_header'
        # A separate participant prevents body traffic from starving camera
        # receive queues. It uses the same vendor profile and robot domain 0.
        self._body_context = ros2.ctx_tianyi
        self._source_context = Context()
        rclpy.init(context=self._source_context, domain_id=0)
        self.sub_node = Node('tianyi_rgbd_source', context=self._source_context)
        self.pub_node = Node('tianyi_rgbd_output', context=ros2.ctx_core)
        ros2.executor_core.add_node(self.pub_node)
        self.lock = threading.RLock()
        self.imu_lock = threading.RLock()
        self.running = self.registered = self.attached = False
        self.color_pub = self.depth_pub = self.client = None
        self.image_subscriptions = set()
        self.geometry = None
        self.infos, self.signature = {}, None
        self.color_monitor = None
        self.imu_observer = None
        self.imu_subscriptions = set()
        self.pending = queue.Queue(maxsize=1)
        self.worker = None
        self.stop_event = threading.Event()
        self.count = 0
        self.image_streams = {kind: dict(received=0, last_capture_ns=None, last_arrival_ns=None)
                              for kind in ('color', 'depth')}
        self.last_publish_ns = None
        self.last_depth_timing = None
        self.error = None
        self.future = None
        self.parameter_stage = 'service'
        self.parameter_values = {}
        self.imu_enabled = config.get('imu_enabled', True)
        self.capture_tf_wait_s = max(0., min(.15, float(config.get('capture_tf_wait_ms', 40)) / 1000))
        self.body_mount_fixed_matrix = config.get('body_mount_fixed_matrix')
        self.imu_attached = False
        self.imu_reason = 'waiting for camera motion samples and TF'
        self.imu_samples = {kind: deque(maxlen=512) for kind in ('gyro', 'accel')}
        self.imu_epoch = None
        self.imu_last_stamp = 0
        self.imu_publication_attempts = self.imu_max_capture_gap_ns = 0
        self.imu_translation_reason = 'waiting for camera motion TF translation'
        self.body_mount = None
        self._camera_runner = None
        self._camera_executor = None
        self._camera_spin = None
        self.imu_node = None
        self._body_context.on_shutdown(self._source_context.try_shutdown)
        self._source_runner = _ExecutorRunner(
            self._source_context, self.sub_node, 'tianyi_rgbd_images',
            on_error=lambda err: self._on_executor_error('camera source callbacks: ' + str(err)))
        self._source_executor = self._source_runner.executor
        self._source_spin = self._source_runner.thread
        if self.imu_enabled:
            # Large image fragments must not queue ahead of camera motion.
            self._camera_context = Context()
            rclpy.init(context=self._camera_context, domain_id=0)
            self._source_context.on_shutdown(self._camera_context.try_shutdown)
            self.imu_node = Node('tianyi_rgbd_imu_source', context=self._camera_context)
            self._camera_runner = _ExecutorRunner(
                self._camera_context, self.imu_node, 'tianyi_rgbd_ros',
                on_error=lambda err: self._on_executor_error('camera callbacks: ' + str(err)))
            self._camera_executor = self._camera_runner.executor
            self._camera_spin = self._camera_runner.thread

    def _on_executor_error(self, message):
        with self.lock, self.imu_lock:
            self.error = message
            self.running = False
            self.stop_event.set()

    @property
    def color_topic(self):
        return self.root.rsplit('/camera/rgbd', 1)[0] + '/camera/head'

    @property
    def depth_topic(self):
        return self.root.rsplit('/camera/rgbd', 1)[0] + '/camera/head/depth'

    def acquire(self, kind):
        with self.lifecycle_lock:
            with self.lock, self.imu_lock:
                if kind in self.clients and self.running:
                    if kind == 'imu':
                        self._attach_imu()
                    return
            if not self.running:
                self.stop()
            with self.lock, self.imu_lock:
                self.clients[kind] = self.sub_node.get_clock().now().nanoseconds
                self.client_epochs[kind] = uuid.uuid4().hex
                if kind in self.image_streams:
                    self.image_streams[kind].update(forwarded=0, last_publish_ns=None, sampled_capture_ns=0)
                    self.image_streams[kind].pop('resume_at_ns', None)
                    if kind == 'depth':
                        self.last_depth_timing = None
                if kind == 'imu':
                    self.imu_epoch = uuid.uuid4().hex
                    self.imu_last_stamp = 0
                    self._imu_extrinsics_cache.clear()
                    for samples in self.imu_samples.values():
                        samples.clear()
            try:
                self.start()
            except Exception:
                with self.lock:
                    self.clients.pop(kind, None)
                    self.client_epochs.pop(kind, None)
                self.stop()
                raise

    def release(self, kind):
        with self.lifecycle_lock:
            with self.image_publish_lock, self.lock, self.imu_lock:
                self.clients.pop(kind, None)
                self.client_epochs.pop(kind, None)
                last = not self.clients
            if last:
                self.stop()

    def _publishes(self, kind, stamp, epoch=None):
        return (kind in self.clients and stamp >= self.clients[kind] and
                (epoch is None or epoch == self.client_epochs[kind]))

    def _outputs(self):
        return [{'topic': self.color_topic, 'format': 'image/jpeg'},
                {'topic': self.depth_topic, 'format': 'image/depth-zlib'},
                {'topic': self.root + '/imu', 'format': 'sensor/imu'},
                {'topic': self.root + '/body_mount', 'format': 'state/extrinsic'}]

    def _declarations(self):
        declarations = camera_declarations(self.root, self.geometry, self.clock,
            color_topic=self.color_topic, depth_topic=self.depth_topic) if self.geometry is not None else []
        if self.registered:
            # The verified global source mode maps exposure timestamps to the
            # host realtime clock; retain the original headers and source ID.
            # No SDK mapping uncertainty bound is asserted here.
            reference = host_clock_reference()
            if reference is not None:
                for entry in declarations:
                    entry['vendor']['clock_reference'] = deepcopy(reference)
        if getattr(self, 'body_mount', None) is not None:
            for entry in declarations:
                entry['vendor']['body_mount'] = self.body_mount.declaration()
        return declarations

    def _body_mount_status(self):
        if getattr(self, 'body_mount', None) is not None:
            return self.body_mount.status()
        return dict(status='unavailable', reason='body mount source not started', accuracy_validated=False)

    def _source_status(self, kind=None):
        """Bounded current-start evidence; no image payloads or source messages."""
        with self.lock:
            stream = getattr(self, 'image_streams', {}).get(kind, {})
            forwarded = self.count if kind is None else stream.get('forwarded', 0)
            published = (getattr(self, 'last_publish_ns', None) if kind is None
                         else stream.get('last_publish_ns'))
            parameters = dict(stage='validated' if self.registered else
                              getattr(self, 'parameter_stage', 'service'),
                              **getattr(self, 'parameter_values', {}))
            infos = {kind: kind in getattr(self, 'infos', {}) for kind in ('color', 'depth')}
            if not self.running:
                stage, reason = 'stopped', self.error or 'RGB-D source stopped'
            elif not self.registered:
                stage = 'parameter_' + parameters['stage']
                reason = self.error or {
                    'service': 'waiting for /ob_camera_head/ob_camera_head/get_parameters service',
                    'request': 'waiting to request source registration and global capture clock parameters',
                    'response': 'waiting for source registration and global capture clock parameter response',
                    'validation': 'waiting for valid registered depth and source global capture clock parameters',
                }[parameters['stage']]
            elif self.geometry is None:
                missing = [kind for kind, received in infos.items() if not received]
                stage = 'camera_info' if missing else 'rectified_geometry'
                reason = self.error or ('waiting for ' + ' and '.join(missing) + ' CameraInfo' if missing else
                                       'waiting for source images to validate rectified RGB-D geometry')
            elif not forwarded or self.error:
                stage, reason = 'first_calibrated_output', self.error or 'waiting for first calibrated RGB-D output'
            elif published is not None and time.time_ns() - published > max(_MAX_IMAGE_AGE_NS, 2 * self.frame_interval_ns):
                stage, reason = 'output_stale', 'no recent calibrated ' + (kind or 'image') + ' output'
            else:
                stage, reason = 'ready', None
            return dict(state='available' if stage == 'ready' else 'unavailable', stage=stage,
                        **({'reason': reason[:256]} if reason else {}), parameters=parameters,
                        camera_info=infos, rectified_geometry_ready=self.geometry is not None,
                        first_calibrated_output=forwarded > 0,
                        streams=dict({kind: dict(value) for kind, value in getattr(self, 'image_streams', {}).items()},
                                     forwarded=forwarded,
                                     last_publish_ns=published,
                                     last_depth_timing=getattr(self, 'last_depth_timing', None)))

    def start(self):
        from sensor_msgs.msg import Image, CameraInfo, CompressedImage
        from rclpy.qos import qos_profile_sensor_data
        from rcl_interfaces.srv import GetParameters
        with self.lifecycle_lock:
            with self.lock, self.imu_lock:
                if self._source_runner.stopped.is_set():
                    raise RuntimeError(self.error or 'camera source callback executor stopped; restart the driver')
                if self._camera_runner is not None and self._camera_runner.stopped.is_set():
                    raise RuntimeError(self.error or 'camera callback executor stopped; restart the driver')
                if self.running:
                    if 'imu' in self.clients:
                        self._attach_imu()
                    return
            if self.worker is not None:
                self.stop()
            with self.lock, self.imu_lock:
                if not self.attached:
                    if self.color_pub is None:
                        self.color_pub = self.pub_node.create_publisher(CompressedImage, self.color_topic, qos_profile_sensor_data)
                    if self.depth_pub is None:
                        self.depth_pub = self.pub_node.create_publisher(CompressedImage, self.depth_topic, qos_profile_sensor_data)
                    # Keep the latest images without draining a long backlog after a callback stall.
                    image_qos = copy(qos_profile_sensor_data)
                    image_qos.depth = 2
                    try:
                        from rclpy.serialization import deserialize_message as _deserialize_image
                    except ImportError:
                        _deserialize_image = None
                    for kind in ('color', 'depth'):
                        for name, msg_type, callback, qos in (('camera_info', CameraInfo, self._info, qos_profile_sensor_data),
                                                              ('image_raw', Image, self._image, image_qos)):
                            topic = f'/ob_camera_head/{kind}/{name}'
                            if topic not in self.image_subscriptions:
                                if name == 'image_raw' and _deserialize_image is not None:
                                    try:
                                        self.sub_node.create_subscription(
                                            msg_type, topic,
                                            lambda msg, k=kind, mt=msg_type, ds=_deserialize_image: self._image_raw(k, msg, mt, ds),
                                            qos, raw=True)
                                    except TypeError:
                                        self.sub_node.create_subscription(msg_type, topic,
                                            lambda msg, k=kind, cb=callback: cb(k, msg), qos)
                                else:
                                    self.sub_node.create_subscription(msg_type, topic,
                                        lambda msg, k=kind, cb=callback: cb(k, msg), qos)
                                self.image_subscriptions.add(topic)
                    if self.client is None:
                        self.client = self.sub_node.create_client(GetParameters, '/ob_camera_head/ob_camera_head/get_parameters')
                    self.sub_node.create_timer(.05, self._parameters)
                    self.attached = True
                self.registered = False
                self.geometry = None
                self.signature = None
                self.infos.clear()
                self.count = 0
                self.image_streams = {kind: dict(received=0, last_capture_ns=None, last_arrival_ns=None)
                                      for kind in ('color', 'depth')}
                self._startup_clock_retry_at = 0.
                self._startup_clock_restart_requested = False
                self._startup_clock_restarting = False
                self.last_publish_ns = None
                self.last_depth_timing = None
                self.future = None
                self.parameter_stage = 'service'
                self.parameter_values = {}
                self.error = None
                self.imu_epoch = uuid.uuid4().hex
                self.imu_last_stamp = 0
                self.imu_publication_attempts = self.imu_max_capture_gap_ns = 0
                self.imu_translation_reason = 'waiting for camera motion TF translation'
                self._imu_extrinsics_cache.clear()
                with self._fk_accel_lock:
                    self._fk_imu_pitch_down = None
                    self._fk_imu_stamp_ns = 0
                    self._fk_imu_last_update_mono = 0.0
                for samples in self.imu_samples.values():
                    samples.clear()
                self.imu_reason = 'waiting for camera motion samples and TF'
                self._attach_imu()
                if self.body_mount is not None:
                    self.body_mount.close()
                body_frame = os.environ.get('CAMERA_BODY_FRAME', 'base_link')
                mount_kwargs = dict(
                    body_frame=body_frame,
                    camera_frame=lambda: self.geometry['frame_id'] if self.geometry is not None else None,
                    clock_id=lambda: self.clock,
                    fixed_matrix=self.body_mount_fixed_matrix,
                    origin='ground_projected' if body_frame == 'base_link' else None,
                )
                joint_source = getattr(self, 'joint_source', None)
                if joint_source is not None:
                    mount_kwargs['joint_source'] = joint_source
                if self.imu_enabled:
                    mount_kwargs['accel_source'] = self._latest_fk_accel
                self.body_mount = _TianyiBodyMount(
                    self._source_context, self.pub_node, self.root, **mount_kwargs)
                self.stop_event.clear()
                worker = threading.Thread(target=self._work, name='tianyi_rgbd_source', daemon=True)
                worker.start()
                self.worker = worker
                self.running = True
                self._parameters()

    def _attach_imu(self):
        if not self.imu_enabled or self.imu_attached:
            return
        try:
            from sensor_msgs.msg import Imu
            from std_msgs.msg import String
            from rclpy.qos import QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
            # Keep 200 ms of 100 Hz history across short callback stalls. Deeper
            # queues accumulate stale captures under mixed sensor load instead
            # of catching up. Admission still rejects captures over 500 ms old.
            motion_qos = QoSProfile(depth=20, reliability=ReliabilityPolicy.BEST_EFFORT)
            for kind in ('gyro', 'accel'):
                if kind not in self.imu_subscriptions:
                    self.imu_node.create_subscription(Imu, '/ob_camera_head/' + kind + '/sample',
                        lambda msg, k=kind: self._motion_sample(k, msg), motion_qos)
                    self.imu_subscriptions.add(kind)
            from tf2_ros import Buffer, TransformListener
            if not hasattr(self, 'imu_listener'):
                if isinstance(Buffer, type):
                    plugin = self
                    class _StaticTrackingBuffer(Buffer):
                        def set_transform_static(self, transform, authority):
                            if hasattr(Buffer, 'set_transform_static'):
                                super().set_transform_static(transform, authority)
                            plugin._imu_tf_generation += 1
                    self.imu_buffer = _StaticTrackingBuffer()
                else:
                    self.imu_buffer = Buffer()
                self.imu_listener = TransformListener(self.imu_buffer, self.imu_node)
            self.imu_pub = self.pub_node.create_publisher(String, self.root + '/imu', qos_profile_sensor_data)
            self.imu_attached = True
        except Exception as error:
            self.imu_reason = 'camera motion unavailable: ' + str(error)

    def _update_fk_accel(self, msg):
        lock = getattr(self, '_fk_accel_lock', None)
        if lock is None:
            return
        now_mono = time.monotonic()
        if self._fk_imu_stamp_ns and (now_mono - self._fk_imu_last_update_mono) < _FK_ACCEL_UPDATE_INTERVAL_S:
            return
        a = getattr(msg, 'linear_acceleration', None)
        if a is None:
            return
        norm = math.sqrt(a.x * a.x + a.y * a.y + a.z * a.z)
        if not 8.0 <= norm <= 11.5:
            return
        pitch = math.atan2(-a.z, -a.y)
        stamp_ns = time.time_ns()
        with lock:
            self._fk_imu_last_update_mono = now_mono
            if self._fk_imu_pitch_down is None:
                self._fk_imu_pitch_down = pitch
            else:
                # At 20 Hz (50 ms), alpha=0.55 matches 1 - 0.85^5 of the 100 Hz
                # EMA so fast head tilts (~34 deg/s) keep <2 deg tracking lag.
                self._fk_imu_pitch_down = 0.45 * self._fk_imu_pitch_down + 0.55 * pitch
            self._fk_imu_stamp_ns = stamp_ns

    def _latest_fk_accel(self):
        with self._fk_accel_lock:
            return self._fk_imu_pitch_down, self._fk_imu_stamp_ns

    def _motion_sample(self, kind, msg):
        if kind == 'accel':
            self._update_fk_accel(msg)
        if self.imu_observer is not None:
            self.imu_observer(kind, msg)
        if self.imu_attached:
            self._imu(kind, msg)

    def _imu_extrinsics(self, msg):
        frame = msg.header.frame_id
        if not frame:
            raise ValueError('camera motion frame is missing')
        target = self.geometry['frame_id']
        cache = getattr(self, '_imu_extrinsics_cache', None)
        if cache is None:
            cache = self._imu_extrinsics_cache = {}
        tf_gen = getattr(self, '_imu_tf_generation', 0)
        cache_key = (target, frame)
        now_mono = time.monotonic()
        cached = cache.get(cache_key)
        if cached is not None:
            c_gen, c_ts, c_rot, c_trans = cached
            ttl = _IMU_EXTRINSICS_CACHE_TTL_S if c_trans is not None else _IMU_EXTRINSICS_MISSING_TRANS_TTL_S
            if c_gen == tf_gen and (now_mono - c_ts) < ttl:
                return c_rot, c_trans
        time_cls = getattr(self, '_rclpy_time_cls', None)
        if time_cls is None:
            from rclpy.time import Time as time_cls
            self._rclpy_time_cls = time_cls
        # Each motion stream has its own real frame and capture timestamp.
        transform = self.imu_buffer.lookup_transform(
            target, frame, time_cls.from_msg(msg.header.stamp))
        if (transform.header.frame_id != target or
                transform.child_frame_id != frame):
            raise ValueError('camera motion TF frame mismatch')
        if _stamp(msg) <= 0 or _stamp(transform) != _stamp(msg):
            raise ValueError('camera motion TF capture timestamp mismatch')
        try:
            rotation = quaternion_to_rotation_matrix(transform.transform.rotation)
        except ValueError:
            raise ValueError('camera motion TF quaternion is not a unit rotation') from None
        try:
            t = transform.transform.translation
            translation = [float(t.x), float(t.y), float(t.z)]
            if not all(math.isfinite(v) for v in translation):
                raise ValueError('nonfinite camera motion TF translation')
        except (AttributeError, TypeError, ValueError):
            translation = None
        cache[cache_key] = (tf_gen, now_mono, rotation, translation)
        return rotation, translation

    def _imu(self, kind, msg):
        # Image callbacks/publication can stall; motion has its own executor
        # and lock. Lifecycle changes acquire source lock then this lock.
        with self.imu_lock:
            if not self.running or not self.imu_enabled:
                return
            try:
                if not self.registered:
                    raise ValueError('waiting for source global capture clock confirmation')
                if self.geometry is None:
                    raise ValueError('waiting for RGB-D camera optical calibration')
                stamp = _stamp(msg)
                if not self._publishes('imu', stamp):
                    return
                now = self.sub_node.get_clock().now().nanoseconds
                if stamp <= 0 or not -50_000_000 <= now-stamp <= 500_000_000:
                    raise ValueError('stale, future or invalid camera motion capture stamp')
                if not msg.header.frame_id:
                    raise ValueError('camera motion frame is missing')
                vector = getattr(msg, 'angular_velocity' if kind == 'gyro' else 'linear_acceleration')
                if not (math.isfinite(vector.x) and math.isfinite(vector.y) and math.isfinite(vector.z)):
                    raise ValueError('nonfinite camera motion measurement')
                if kind == 'gyro' and stamp <= self.imu_last_stamp:
                    raise ValueError('nonmonotonic camera gyro capture stamp')
                self.imu_samples[kind].append(msg)
                gyro_samples, accel_samples = self.imu_samples['gyro'], self.imu_samples['accel']
                while gyro_samples and accel_samples:
                    gyro = gyro_samples[0]
                    gyro_stamp = _stamp(gyro)
                    while len(accel_samples) > 1 and _stamp(accel_samples[1]) <= gyro_stamp:
                        accel_samples.popleft()
                    accel = min(accel_samples, key=lambda sample: abs(_stamp(sample)-gyro_stamp))
                    accel_stamp = _stamp(accel)
                    if abs(gyro_stamp-accel_stamp) > 20_000_000:
                        self.imu_reason = 'camera gyro/accel capture skew exceeds 20ms'
                        if _stamp(accel_samples[-1]) > gyro_stamp:
                            gyro_samples.popleft()
                            continue
                        break
                    gyro_samples.popleft()
                    if (gyro_stamp <= self.imu_last_stamp or
                            any(not -50_000_000 <= now-s <= 500_000_000 for s in (gyro_stamp, accel_stamp))):
                        raise ValueError('stale or nonmonotonic camera motion capture stamp')
                    if self.imu_last_stamp and gyro_stamp-self.imu_last_stamp > 500_000_000:
                        self.imu_epoch = uuid.uuid4().hex
                    gyro_rotation, gyro_translation = self._imu_extrinsics(gyro)
                    accel_rotation, accel_translation = self._imu_extrinsics(accel)
                    packet = dict(schema='motus.imu/1', source_id='/ob_camera_head/gyro+accel',
                        epoch=self.imu_epoch, stamp_ns=gyro_stamp, accel_stamp_ns=accel_stamp,
                        stamp_source='measurement', clock_id=self.clock,
                        camera_frame_id=self.geometry['frame_id'], gyro_frame_id=gyro.header.frame_id,
                        accel_frame_id=accel.header.frame_id,
                        camera_from_gyro=gyro_rotation, camera_from_accel=accel_rotation,
                        rotation_source='tf', units=dict(angular_velocity='rad/s', linear_acceleration='m/s^2'),
                        angular_velocity=[gyro.angular_velocity.x, gyro.angular_velocity.y, gyro.angular_velocity.z],
                        linear_acceleration=[accel.linear_acceleration.x, accel.linear_acceleration.y, accel.linear_acceleration.z])
                    self.imu_translation_reason = 'camera motion TF translation missing or invalid'
                    if gyro_translation is not None and accel_translation is not None:
                        packet.update(camera_from_gyro_translation=gyro_translation,
                                      camera_from_accel_translation=accel_translation, translation_source='tf')
                        self.imu_translation_reason = None
                    now = self.sub_node.get_clock().now().nanoseconds
                    if any(not -50_000_000 <= now-s <= 500_000_000 for s in (gyro_stamp, accel_stamp)):
                        raise ValueError('camera motion capture became stale during TF processing')
                    str_cls = getattr(self, '_std_string_cls', None)
                    if str_cls is None:
                        from std_msgs.msg import String as str_cls
                        self._std_string_cls = str_cls
                    if self._publishes('imu', gyro_stamp):
                        self.imu_publication_attempts += 1
                        if self.imu_pub.publish(str_cls(data=json.dumps(packet, allow_nan=False))) is False:
                            raise RuntimeError('IMU bridge write failed')
                        if self.imu_last_stamp:
                            self.imu_max_capture_gap_ns = max(self.imu_max_capture_gap_ns, gyro_stamp-self.imu_last_stamp)
                    self.imu_last_stamp = gyro_stamp
                    self.imu_reason = None
            except Exception as error:
                self.imu_reason = 'camera motion unavailable: ' + str(error)

    def _imu_status(self):
        with self.imu_lock:
            if not getattr(self, 'imu_enabled', True):
                return dict(state='disabled', reason='camera motion source disabled',
                            fusion=dict(state='unavailable', reason='camera motion source disabled'))
            reason = getattr(self, 'imu_reason', 'waiting for camera motion samples and TF')
            if not self.running:
                reason = 'camera motion source stopped'
            elif getattr(self, 'imu_last_stamp', 0) and self.sub_node.get_clock().now().nanoseconds-self.imu_last_stamp > 500_000_000:
                reason = 'camera motion source stale'
            translation_reason = getattr(self, 'imu_translation_reason', 'waiting for camera motion TF translation')
            return dict(state='unavailable' if reason else 'available', **({'reason': reason} if reason else {}),
                        publication_attempts=getattr(self, 'imu_publication_attempts', 0),
                        max_capture_gap_ns=getattr(self, 'imu_max_capture_gap_ns', 0),
                        fusion=dict(state='unavailable' if translation_reason else 'available',
                                    **({'reason': translation_reason} if translation_reason else {})))

    def _parameters(self):
        from rcl_interfaces.srv import GetParameters
        with self.lock:
            if (not self.running or self.registered or self.future is not None
                    or getattr(self, '_startup_clock_restarting', False)):
                return
            if not self.client.service_is_ready():
                self.parameter_stage = 'service'
                self.error = None
                return
            self.parameter_stage = 'request'
            request = GetParameters.Request()
            request.names = ['depth_registration', 'time_domain', 'enable_sync_host_time']
            try:
                self.future = self.client.call_async(request)
            except Exception as error:
                self.error = ('source parameter request failed: ' + str(error))[:256]
                return
            self.parameter_stage = 'response'
            self.error = None
            self.future.add_done_callback(self._parameter_response)

    def _parameter_response(self, future):
        with self.lock:
            if not self.running or future is not self.future:
                return
            self.future = None
            try:
                values = future.result().values
                self.parameter_values = dict(depth_registration=values[0].bool_value,
                    time_domain=values[1].string_value[:64], enable_sync_host_time=values[2].bool_value)
                self.parameter_stage = 'validation'
                self.registered = (values[0].bool_value and values[1].string_value == 'global' and values[2].bool_value)
                self.error = (None if self.registered else
                              'Orbbec requires registered depth and source global capture time')
            except Exception as error:
                self.error = ('source parameter response failed: ' + str(error))[:256]

    def _info(self, kind, msg):
        with self.lock:
            if self.running:
                self.infos[kind] = msg

    def _image_raw(self, kind, raw, msg_type, deserialize_fn):
        """Filter raw CDR Image bytes by header stamp before deserializing pixels.

        Orbbec publishes 30 Hz RGB (921 KB) + 30 Hz depth (614 KB) = 46 MB/s.
        Skipping full ROS Image deserialization on stopped, stale, and throttled
        frames avoids allocating ~34 MB/s of discarded Python array('B') buffers
        under the GIL while keeping watchdog, counters, and cadence identical.
        """
        if not isinstance(raw, (bytes, bytearray, memoryview)):
            return self._image(kind, raw)
        if not self.running:
            if kind == 'color' and self.color_monitor is not None:
                self.color_monitor(None)
            return
        capture = _cdr_header_stamp_ns(raw)
        if capture is not None:
            skip = False
            with self.lock:
                if not self.running:
                    if kind == 'color' and self.color_monitor is not None:
                        self.color_monitor(None)
                    return
                stream = self.image_streams[kind]
                previous = stream.get('last_capture_ns')
                arrival = time.time_ns()
                age = arrival - capture
                future_streak = (stream.get('future_streak', 0) + 1
                                 if capture > 0 and age < _MIN_IMAGE_AGE_NS else 0)
                if capture <= 0 or not _MIN_IMAGE_AGE_NS <= age <= _MAX_IMAGE_AGE_NS:
                    skip = True
                elif not self.registered or set(self.infos) != {'color', 'depth'}:
                    skip = True
                elif self.signature is not None:
                    signature = tuple((tuple(self.infos[k].k), tuple(self.infos[k].d),
                                       self.infos[k].width, self.infos[k].height,
                                       self.infos[k].header.frame_id) for k in ('color', 'depth'))
                    if signature == self.signature:
                        last = stream.get('sampled_capture_ns', 0)
                        if not self._publishes(kind, capture) or capture - last < self.frame_interval_ns:
                            skip = True
                        else:
                            peer = 'depth' if kind == 'color' else 'color'
                            peer_stream = self.image_streams[peer]
                            peer_stamp = peer_stream.get('sampled_capture_ns', 0)
                            skew = capture - peer_stamp
                            if capture < stream.get('resume_at_ns', 0) and abs(skew) > _IMAGE_PAIR_SKEW_NS:
                                peer_raw = peer_stream.get('last_capture_ns')
                                if peer_raw and any(abs(peer_raw - stamp) <= _IMAGE_PAIR_SKEW_NS
                                                    for stamp in (capture, previous) if stamp is not None):
                                    skip = True
                if skip:
                    stream.update(received=stream['received'] + 1, last_capture_ns=capture,
                                  last_arrival_ns=arrival, future_streak=future_streak)
            if skip:
                if kind == 'color' and self.color_monitor is not None:
                    self.color_monitor(None)
                return
        msg = deserialize_fn(bytes(raw), msg_type)
        return self._image(kind, msg)

    def _image(self, kind, msg):
        if kind == 'color' and self.color_monitor is not None:
            self.color_monitor(msg)
        with self.lock:
            if not self.running:
                return
            stream = self.image_streams[kind]
            previous = stream.get('last_capture_ns')
            capture, arrival = _stamp(msg), time.time_ns()
            age = arrival - capture
            future_streak = (stream.get('future_streak', 0) + 1
                             if capture > 0 and age < _MIN_IMAGE_AGE_NS else 0)
            stream.update(received=stream['received']+1, last_capture_ns=capture,
                          last_arrival_ns=arrival, future_streak=future_streak)
            if capture <= 0 or not _MIN_IMAGE_AGE_NS <= age <= _MAX_IMAGE_AGE_NS:
                return
            if not self.registered or set(self.infos) != {'color', 'depth'}:
                return
            try:
                signature = tuple((tuple(self.infos[k].k), tuple(self.infos[k].d), self.infos[k].width,
                                   self.infos[k].height, self.infos[k].header.frame_id) for k in ('color', 'depth'))
                if self.signature is not None and signature != self.signature:
                    raise ValueError('source calibration changed; restart RGB-D source')
                info = self.infos[kind]
                if msg.header.frame_id != info.header.frame_id or msg.width != info.width or msg.height != info.height:
                    if kind not in self.clients:
                        return
                    raise ValueError('source image geometry differs from calibration')
                if self.signature is None:
                    self.geometry = make_geometry(self.infos['color'], self.infos['depth'], registered=self.registered)
                    self.signature = signature
                last = stream.get('sampled_capture_ns', 0)
                if not self._publishes(kind, capture) or capture - last < self.frame_interval_ns:
                    return
                peer = 'depth' if kind == 'color' else 'color'
                peer_stream = self.image_streams[peer]
                peer_stamp = peer_stream.get('sampled_capture_ns', 0)
                skew = capture - peer_stamp
                if capture < stream.get('resume_at_ns', 0) and abs(skew) > _IMAGE_PAIR_SKEW_NS:
                    # Either callback may arrive first. Align only streams
                    # whose native captures actually overlap in this interval.
                    peer_raw = peer_stream.get('last_capture_ns')
                    if peer_raw and any(abs(peer_raw - stamp) <= _IMAGE_PAIR_SKEW_NS
                                        for stamp in (capture, previous) if stamp is not None):
                        return
                # A fresh but late frame may have missed a sample selected by
                # its peer. Publish it now, then rejoin the common cadence
                # after this stream's minimum interval; no peer is required.
                if (peer_stamp >= last + self.frame_interval_ns - _IMAGE_PAIR_SKEW_NS
                        and _IMAGE_PAIR_SKEW_NS < skew < self.frame_interval_ns
                        and peer in self.clients):
                    stream['resume_at_ns'] = peer_stamp + 2 * self.frame_interval_ns
                else:
                    stream.pop('resume_at_ns', None)
                # Keep one latest sample per output. A busy worker may already
                # have taken the previous batch. Neither input waits for its peer.
                try:
                    batch = self.pending.get_nowait()
                except queue.Empty:
                    batch = {}
                batch[kind] = (msg, self.client_epochs.get(kind))
                self.pending.put_nowait(batch)
                stream['sampled_capture_ns'] = capture
            except (ValueError, TypeError) as error:
                with self.imu_lock:
                    self.error = str(error)
                    self.running = False
                    self.stop_event.set()

    def _startup_capture_problem(self):
        if (not self.running or self.stop_event.is_set() or not self.registered
                or self.count or self.imu_publication_attempts
                or set(self.infos) != {'color', 'depth'}):
            return None
        now = time.time_ns()
        ages = []
        for stream in self.image_streams.values():
            capture, arrival = stream['last_capture_ns'], stream['last_arrival_ns']
            if (stream['received'] < _STARTUP_CLOCK_MIN_FRAMES or not capture
                    or not 0 <= now - arrival <= 250_000_000):
                return None
            ages.append(arrival - capture)
        if all(stream.get('future_streak', 0) >= _STARTUP_CLOCK_MIN_FRAMES
               for stream in self.image_streams.values()):
            return 'future'
        if all(age > _MAX_IMAGE_AGE_NS for age in ages):
            return 'stale'
        return None

    def _recover_startup_clock(self):
        if self._restart_camera_fn is None:
            return
        with self.lock, self.imu_lock:
            now = time.monotonic()
            if self._startup_clock_restart_requested or now < self._startup_clock_retry_at:
                return
            problem = self._startup_capture_problem()
            if problem is None:
                return
            self._startup_clock_retry_at = now + 1.
        if problem == 'stale':
            # Old frames can also be caused by delivery backlog. Check the host
            # clocks before attributing them to the camera clock mapping.
            if self._clock_step_fn is None:
                return
            step = self._clock_step_fn()
            if step is None or abs(step) <= _MAX_IMAGE_AGE_NS:
                return
            reason = f'host clock shifted {step / 1e6:+.0f} ms since Orbbec startup'
        else:
            # Delivery delay cannot account for captures timestamped after receipt.
            reason = 'both Orbbec streams report future capture timestamps'
        with self.lock, self.imu_lock:
            # A fresh frame or a stop can arrive while querying systemd.
            if self._startup_capture_problem() != problem:
                return
            self._startup_clock_restart_requested = self._startup_clock_restarting = True
            self.registered = False
            self.geometry = self.signature = None
            for stream in self.image_streams.values():
                stream.pop('sampled_capture_ns', None)
                stream.pop('resume_at_ns', None)
            for samples in self.imu_samples.values():
                samples.clear()
            try:
                self.pending.get_nowait()
            except queue.Empty:
                pass
        try:
            if not self.stop_event.is_set():
                error = self._restart_camera_fn(startup_recovery=True)
                print(f'[RGB-D] {reason}: '
                      + (f'camera restart failed: {error}' if error else 'restarted camera service'), flush=True)
        finally:
            with self.lock:
                self.infos.clear()
                self.parameter_stage = 'service'
                self.parameter_values = {}
                self._startup_clock_restarting = False

    def _encode_image(self, kind, image, zlib_compress):
        import cv2
        from sensor_msgs.msg import CompressedImage
        bpp = 3 if kind == 'color' else 2
        if (image.width <= 0 or image.height <= 0 or image.step < image.width * bpp
                or len(image.data) != image.height * image.step):
            return None
        output = CompressedImage()
        output.header = deepcopy(image.header)
        g = self.geometry
        if kind == 'color':
            if image.encoding not in ('rgb8', 'bgr8'):
                return None
            if image.step == image.width * bpp:
                rgb = np.frombuffer(image.data, np.uint8).reshape(image.height, image.width, 3)
            else:
                pixels = np.frombuffer(image.data, np.uint8).reshape(image.height, image.step)[:, :image.width * bpp]
                rgb = pixels.reshape(image.height, image.width, 3)
            if image.encoding == 'rgb8':
                rgb = cv2.cvtColor(rgb, cv2.COLOR_RGB2BGR)
            cmaps = g.get('_color_maps')
            if cmaps is None:
                if hasattr(cv2, 'convertMaps') and hasattr(cv2, 'CV_16SC2'):
                    cmaps = cv2.convertMaps(g['color_x'], g['color_y'], cv2.CV_16SC2)
                else:
                    cmaps = (g['color_x'], g['color_y'])
                g['_color_maps'] = cmaps
            rectified = cv2.remap(rgb, cmaps[0], cmaps[1], cv2.INTER_LINEAR)
            ok, jpg = cv2.imencode('.jpg', rectified, [cv2.IMWRITE_JPEG_QUALITY, 90])
            if not ok:
                raise ValueError('RGB-D color encoding failed')
            output.format, output.data = 'jpeg', array('B', jpg.tobytes())
        else:
            if image.encoding != '16UC1' or image.is_bigendian:
                return None
            if image.step == image.width * 2:
                z16 = np.frombuffer(image.data, dtype='<u2').reshape(image.height, image.width)
            else:
                pixels = np.frombuffer(image.data, np.uint8).reshape(image.height, image.step)[:, :image.width * 2]
                z16 = np.ascontiguousarray(pixels).view('<u2').reshape(image.height, image.width)
            depth_identity = g.get('_depth_identity')
            if depth_identity is None:
                dx, dy = g['depth_x'], g['depth_y']
                depth_identity = (
                    dx.shape == (480, 640)
                    and float(np.max(np.abs(dx - np.arange(640, dtype=np.float32)))) < 1e-4
                    and float(np.max(np.abs(dy - np.arange(480, dtype=np.float32)[:, None]))) < 1e-4
                )
                g['_depth_identity'] = depth_identity
            if depth_identity and z16.shape == (480, 640):
                metric = z16
            else:
                dmaps = g.get('_depth_maps')
                if dmaps is None:
                    if hasattr(cv2, 'convertMaps') and hasattr(cv2, 'CV_16SC2'):
                        dmaps = cv2.convertMaps(g['depth_x'], g['depth_y'], cv2.CV_16SC2, nninterpolation=True)
                    else:
                        dmaps = (g['depth_x'], g['depth_y'])
                    g['_depth_maps'] = dmaps
                metric = cv2.remap(z16, dmaps[0], dmaps[1], cv2.INTER_NEAREST)
            output.format = '16UC1; compressedDepth zlib'
            output.data = array('B', zlib_compress(metric.astype('<u2', copy=False).tobytes(), 1))
        return output

    def _work(self):
        try:
            from deflate import zlib_compress
            compression_backend = 'libdeflate'
        except ImportError:
            zlib_compress = zlib.compress
            compression_backend = 'stdlib-zlib'
        while not self.stop_event.is_set():
            self.body_mount.retry_pending()
            try:
                batch = self.pending.get(timeout=.1)
            except queue.Empty:
                self._recover_startup_clock()
                continue
            try:
                started_ns = time.time_ns()
                started = time.monotonic()
                outputs = {}
                for kind, (image, epoch) in batch.items():
                    with self.lock:
                        wanted = self._publishes(kind, _stamp(image), epoch)
                    if wanted and _fresh_images(image):
                        output = self._encode_image(kind, image, zlib_compress)
                        if output is not None:
                            outputs[kind] = output
                if not outputs:
                    continue
                encoded = time.monotonic()
                wait_s = self.capture_tf_wait_s
                if self.count and wait_s and _fresh_images(*outputs.values(), reserve_ns=round(wait_s * 1e9) + 20_000_000):
                    self.body_mount.wait_for_capture(max(map(_stamp, outputs.values())), timeout_s=wait_s)
                tf_ready = time.monotonic()
                with self.image_publish_lock:
                    with self.lock:
                        if not self.running or self.stop_event.is_set():
                            continue
                        outputs = {kind: msg for kind, msg in outputs.items()
                                   if self._publishes(kind, _stamp(msg), batch[kind][1]) and _fresh_images(msg)}
                    if not outputs:
                        continue
                    for stamp in sorted({_stamp(msg) for msg in outputs.values()}):
                        self.body_mount.publish(stamp)
                    first_sent = True
                    for kind, msg in outputs.items():
                        publisher = self.color_pub if kind == 'color' else self.depth_pub
                        # Freshness was already validated for the whole synchronized
                        # batch above before emitting body_mount/color; do not drop
                        # an already-encoded depth frame if body_mount or color
                        # bridge serialization pushed the wall clock past 500 ms.
                        if publisher.publish(msg) is False:
                            continue
                        published = time.time_ns()
                        with self.lock:
                            stream = self.image_streams[kind]
                            stream['forwarded'] = stream.get('forwarded', 0) + 1
                            stream['last_publish_ns'] = published
                            if kind == 'depth':
                                self.last_depth_timing = dict(
                                    capture_ns=_stamp(msg), worker_started_ns=started_ns,
                                    published_ns=published, compression_backend=compression_backend,
                                    prepare_ms=round((encoded - started) * 1000, 1),
                                    tf_wait_ms=round((tf_ready - encoded) * 1000, 1))
                            if first_sent:
                                self.count += 1
                                first_sent = False
                            self.last_publish_ns = published
            except Exception as error:
                with self.lock, self.imu_lock:
                    self.error = str(error)
                    self.running = False
                    self.stop_event.set()

    def stop(self):
        with self.lifecycle_lock:
            with self.lock, self.imu_lock:
                self.running = False
                self.stop_event.set()
                if self.future is not None:
                    future, self.future = self.future, None
                    future.cancel()
            if self.worker is not None:
                self.worker.join(timeout=5)
                if self.worker.is_alive():
                    raise RuntimeError('RGB-D source worker did not stop')
                self.worker = None
            with self.lock, self.imu_lock:
                if self.body_mount is not None:
                    self.body_mount.close()
                if hasattr(self, '_imu_extrinsics_cache'):
                    self._imu_extrinsics_cache.clear()
                for samples in self.imu_samples.values():
                    samples.clear()
                while True:
                    try:
                        self.pending.get_nowait()
                    except queue.Empty:
                        break


class RgbdInputCard:
    """Original sensor card, with one shared calibrated camera owner."""
    def __init__(self, source, kind, display=None):
        self.source, self.kind, self.display = source, kind, display
        self.running = False
        self.lock = threading.RLock()

    def get_tool(self):
        if self.display is not None:
            tool = deepcopy(self.display.get_tool())
        else:
            tool = dict(name='camera_depth', type='sensor', inputSchema={'type': 'object', 'properties': {}},
                        description='天轶配准毫米深度，显示、里程计和 Point Cloud 共用', topic_out=[])
        port = next(p for p in self.source._outputs() if p['format'] ==
                    {'color': 'image/jpeg', 'depth': 'image/depth-zlib', 'imu': 'sensor/imu'}[self.kind])
        port = dict(port, description='相机 IMU（里程计输入）' if self.kind == 'imu' else '配准相机数据')
        if self.kind == 'imu':
            port['name'] = 'camera_imu'
        if self.kind == 'color':
            tool['topic_out'] = [port]
        else:
            tool['topic_out'].append(port)
        with self.source.lock:
            tool['camera_info'] = [d for d in self.source._declarations() if d['topic'] == port['topic']]
            tool['imu_status'] = self.source._imu_status()
            tool['body_mount_status'] = self.source._body_mount_status()
            tool['source_status'] = self.source._source_status(self.kind if self.kind != 'imu' else None)
        return tool

    def start(self):
        with self.lock:
            if self.running:
                self.source.acquire(self.kind)
                return
            if self.display is not None:
                self.display.start()
            try:
                self.source.acquire(self.kind)
            except Exception:
                if self.display is not None:
                    self.display.stop()
                raise
            self.running = True

    def stop(self):
        with self.lock:
            if not self.running:
                return
            self.source.release(self.kind)
            if self.display is not None:
                self.display.stop()
            self.running = False

    def dispatch(self, action, args):
        if action == 'start':
            with self.lock:
                self.start()
                epoch = self.source.client_epochs[self.kind]
            deadline = time.monotonic() + 10.
            while time.monotonic() < deadline:
                with self.source.lock:
                    ready = (self.source._imu_status()['state'] == 'available' if self.kind == 'imu' else
                             self.source._source_status(self.kind)['state'] == 'available')
                    if ready or not self.source.running or self.source.client_epochs.get(self.kind) != epoch:
                        break
                time.sleep(.05)
        elif action == 'stop':
            self.stop()
        elif action == 'info':
            pass
        elif self.kind == 'imu' and action in ('read', 'get', 'imu') and self.display is not None:
            return self.display.dispatch(action, args)
        else:
            return None
        with self.source.lock:
            if action == 'start' and self.source.client_epochs.get(self.kind) != epoch:
                return {'state': 'idle', 'message': 'camera start cancelled'}
            tool = self.get_tool()
            ready = tool['source_status']['state'] == 'available'
            state = 'running' if self.running and self.source.running else 'idle'
            startup_error = None
            if self.kind in ('color', 'depth') and self.running and not ready:
                state = 'error' if action == 'start' else 'unavailable'
                if action == 'start':
                    startup_error = 'RGB-D startup incomplete: ' + tool['source_status']['reason']
            return dict(state=state,
                        topic_out=tool['topic_out'], camera_info=tool['camera_info'],
                        source_status=tool['source_status'],
                        imu_status=tool['imu_status'], body_mount_status=tool['body_mount_status'],
                        **({'reason': tool['source_status']['reason']}
                           if self.kind in ('color', 'depth') and self.running and not ready else {}),
                        **({'error': startup_error or self.source.error}
                           if startup_error or self.source.error else {}))
