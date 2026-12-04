"""Optional capture-time TF evidence; never a camera owner or calibration claim.

Consumers must provide NumPy (already declared by the Tianyi image).
"""
from collections import OrderedDict
import json
import threading
import time
import uuid

import numpy as np


def _matrix(transform, parent, child, stamp_ns):
    if transform.header.frame_id != parent or transform.child_frame_id != child:
        raise ValueError('TF response frames do not match requested body and optical frames')
    stamp = transform.header.stamp
    if stamp.sec * 10**9 + stamp.nanosec != stamp_ns:
        raise ValueError('TF response timestamp differs from capture timestamp; zero/latest TF is forbidden')
    t, q = transform.transform.translation, transform.transform.rotation
    translation = np.array([t.x, t.y, t.z], dtype=float)
    quaternion = np.array([q.x, q.y, q.z, q.w], dtype=float)
    if (not np.isfinite(translation).all() or not np.isfinite(quaternion).all() or
            not np.isclose(quaternion @ quaternion, 1., rtol=0., atol=1e-5)):
        raise ValueError('TF must contain finite translation and a unit quaternion')
    x, y, z, w = quaternion / np.linalg.norm(quaternion)
    result = np.eye(4)
    result[:3, :3] = [[1-2*(y*y+z*z), 2*(x*y-z*w), 2*(x*z+y*w)],
                     [2*(x*y+z*w), 1-2*(x*x+z*z), 2*(y*z-x*w)],
                     [2*(x*z-y*w), 2*(y*z+x*w), 1-2*(x*x+y*y)]]
    result[:3, 3] = translation
    return result.tolist()


class BodyMountSource:
    def __init__(self, node, root, *, body_frame, camera_frame, clock_id, capture_evidence=None):
        self.capture_evidence = capture_evidence
        self.node, self.topic = node, root + '/body_mount'
        self.body_frame, self.camera_frame, self.clock_id = body_frame, camera_frame, clock_id
        self.publisher = self.buffer = self.listener = None
        self._lock = threading.RLock()
        self._tf_updated = threading.Event()
        self._retry_thread = None
        self._closed = False
        self._setup_reason = None
        self.reset()
        try:
            from std_msgs.msg import String
            from rclpy.qos import qos_profile_sensor_data
            self.publisher = node.create_publisher(String, self.topic, qos_profile_sensor_data)
        except Exception as error:
            self._setup_reason = 'body mount publisher unavailable: ' + str(error)
        if capture_evidence is not None:
            self._reason = self._setup_reason or self._reason
            return
        try:
            from tf2_ros import Buffer, TransformListener
            if self.publisher is not None:
                # Only wake the publisher here. Never write to a bridge socket
                # from the native TF listener's callback.
                def wake_pending():
                    if self._pending:
                        self._tf_updated.set()

                class CaptureBuffer(Buffer):
                    def set_transform(self, transform, authority):
                        super().set_transform(transform, authority)
                        wake_pending()

                    def set_transform_static(self, transform, authority):
                        super().set_transform_static(transform, authority)
                        wake_pending()

                self.buffer = CaptureBuffer()
            else:
                self.buffer = Buffer()
            self.listener = TransformListener(self.buffer, node)
            if self.publisher is not None:
                self._retry_thread = threading.Thread(target=self._retry_on_tf,
                    name='capture_mount_retry', daemon=True)
                self._retry_thread.start()
        except Exception as error:
            reason = 'body mount tf2_ros unavailable: ' + str(error)
            self._setup_reason = (self._setup_reason + '; ' + reason) if self._setup_reason else reason
        if self._setup_reason:
            self._reason = self._setup_reason

    @staticmethod
    def _value(value):
        return value() if callable(value) else value

    def declaration(self):
        result = dict(schema='motus.camera_mount/1', topic=self.topic,
                    parent_frame=self._value(self.body_frame), child_frame=self._value(self.camera_frame),
                    source='tf', version='capture_tf_v1', epoch=self.epoch, mode='dynamic',
                    length_unit='m', transform_direction='body_from_camera',
                    status='unavailable' if self._reason else 'available', reason=self._reason,
                    accuracy_validated=False)
        if self.capture_evidence is not None:
            result['provenance'] = self.capture_evidence.provenance
            result['synchronization_budget_ns'] = 50_000_000
        return result

    def status(self):
        return dict(self.declaration(), stamp_ns=self._stamp_ns)

    def wait_for_capture(self, stamp_ns, *, timeout_s=.15):
        """Let native TF arrive without publishing or substituting another stamp.

        Call outside camera locks: the TF listener shares its image executor.
        The delivery wait does not change the synchronization or error budget.
        """
        if self._closed or self.buffer is None or self.capture_evidence is not None:
            return
        try:
            from rclpy.time import Time
            from rclpy.clock import ClockType
            from rclpy.duration import Duration
            self.buffer.can_transform(self._value(self.body_frame), self._value(self.camera_frame),
                Time(nanoseconds=stamp_ns, clock_type=ClockType.ROS_TIME), timeout=Duration(seconds=timeout_s))
        except Exception:
            pass  # publish() retains the exact lookup failure and diagnostic.

    def _lookup(self, packet):
        from rclpy.time import Time
        from rclpy.clock import ClockType
        stamp = packet['stamp_ns']
        transform = self.buffer.lookup_transform(packet['parent_frame'], packet['child_frame'],
            Time(nanoseconds=stamp, clock_type=ClockType.ROS_TIME))
        return _matrix(transform, packet['parent_frame'], packet['child_frame'], stamp)

    def _retry_on_tf(self):
        while self._tf_updated.wait():
            self._tf_updated.clear()
            with self._lock:
                if self._closed:
                    return
                self._retry_pending()

    def retry_pending(self):
        with self._lock:
            self._retry_pending()

    def _queue_pending(self, packet):
        first = not self._pending
        self._pending.setdefault(packet['stamp_ns'], (time.monotonic() + 2., dict(packet)))
        if len(self._pending) > 128:
            self._pending.popitem(last=False)
        if first:
            # TF may have arrived between the failed lookup and registration.
            self._tf_updated.set()

    def _retry_pending(self):
        waiting_for_tf = False
        for stamp in sorted(self._pending):
            if self._closed:
                return
            deadline, packet = self._pending[stamp]
            if (time.monotonic() >= deadline or packet['parent_frame'] != self._value(self.body_frame)
                    or packet['child_frame'] != self._value(self.camera_frame)
                    or packet['clock_id'] != self._value(self.clock_id)):
                del self._pending[stamp]
                continue
            try:
                if 'matrix' not in packet:
                    if waiting_for_tf:
                        continue
                    packet['matrix'] = self._lookup(packet)
            except Exception as error:
                if 'extrapolation into the future' in str(error).lower():
                    # Later lookups must wait, but already measured packets may
                    # only be waiting for the bridge to accept their bytes.
                    waiting_for_tf = True
                    continue
                del self._pending[stamp]
                continue
            from std_msgs.msg import String
            try:
                measured = dict(packet, status='available', reason=None)
                if self.publisher.publish(String(data=json.dumps(measured, allow_nan=False))) is False:
                    continue
                self._remember_measurement(measured)
            except Exception:
                continue  # Retry transport only within the original deadline.
            del self._pending[stamp]
            if stamp == self._stamp_ns:
                self._reason = None

    def _remember_measurement(self, packet):
        previous = self._last_measurement
        if previous is None or packet['stamp_ns'] >= previous['stamp_ns']:
            self._last_measurement = packet

    def publish(self, stamp_ns):
        with self._lock:
            return self._publish(stamp_ns)

    def _publish(self, stamp_ns):
        if self._closed:
            return False
        # Keep the requested capture and the last successful measurement distinct.
        self._reason = self._setup_reason
        self._stamp_ns = stamp_ns
        packet = None
        waiting_for_tf = False
        try:
            packet = self.declaration()
            packet.pop('topic')
            packet.update(stamp_ns=stamp_ns, clock_id=self._value(self.clock_id), stamp_source='measurement')
            if type(stamp_ns) is not int or stamp_ns <= 0:
                raise ValueError('positive integer capture timestamp required; latest TF is forbidden')
            if not packet['parent_frame'] or not packet['child_frame'] or not packet['clock_id']:
                raise ValueError('body frame, actual camera optical frame and capture clock are required')
            if packet['parent_frame'] == packet['child_frame']:
                raise ValueError('body frame must differ from camera optical frame')
            if self._last_measurement and any(self._last_measurement[k] != packet[k]
                    for k in ('parent_frame', 'child_frame', 'clock_id', 'epoch')):
                self._last_measurement = None
                self._pending.clear()
            if self._setup_reason:
                raise RuntimeError(self._setup_reason)
            if self.capture_evidence is not None:
                packet['matrix'] = self.capture_evidence.lookup(
                    stamp_ns, packet['parent_frame'], packet['child_frame'], packet['clock_id'])
            else:
                packet['matrix'] = self._lookup(packet)
        except Exception as error:
            if (packet is not None and self.buffer is not None and self.capture_evidence is None and
                    'extrapolation into the future' in str(error).lower()):
                waiting_for_tf = True
                self._queue_pending(packet)
            if not waiting_for_tf:
                self._last_measurement = None
                self._pending.clear()
            self._reason = 'body mount unavailable: ' + str(error)
            if packet is not None:
                self._reason += ' ({} <- {})'.format(packet['parent_frame'], packet['child_frame'])
        try:
            packet.update(status='unavailable' if self._reason else 'available', reason=self._reason)
            previous = self._last_measurement
            if waiting_for_tf and previous and previous['stamp_ns'] <= stamp_ns:
                packet['previous_measurement'] = {key: previous[key] for key in ('matrix', 'stamp_ns')}
            from std_msgs.msg import String
            if self.publisher is None:
                return False
            if self.publisher.publish(String(data=json.dumps(packet, allow_nan=False))) is False:
                raise RuntimeError('bridge rejected body mount packet')
            if self._reason is None:
                self._remember_measurement(packet)
                self._pending.pop(stamp_ns, None)
        except Exception as error:
            if packet is not None and 'matrix' in packet and self.capture_evidence is None:
                self._queue_pending(packet)
            self._reason = 'body mount publish unavailable: ' + str(error)
        return self._reason is None

    def reset(self):
        with self._lock:
            self._last_measurement = None
            self._pending = OrderedDict()
            self.epoch = uuid.uuid4().hex
            self._stamp_ns = None
            self._reason = self._setup_reason or 'waiting for capture-time body-camera TF'

    def close(self):
        self._closed = True
        self._tf_updated.set()
        if self._retry_thread is not None:
            self._retry_thread.join(timeout=5)
            if self._retry_thread.is_alive():
                raise RuntimeError('body mount publisher did not stop')
        with self._lock:
            self._pending.clear()
            self._reason = 'body mount source stopped'
        if self.listener is not None:
            try:
                self.listener.unregister()
            except Exception:
                pass
        if self.publisher is not None:
            try:
                self.node.destroy_publisher(self.publisher)
            except Exception:
                pass
        self.listener = self.buffer = self.publisher = None
