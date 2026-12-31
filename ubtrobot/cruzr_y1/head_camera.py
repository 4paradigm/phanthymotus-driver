"""Capture-time alignment for the factory head RGB-D camera on Y1 030."""
from collections import deque
import json
import threading
import time
import uuid

from head_calibration import CALIBRATION_VERSION, GROUND_OFFSET_M, HEAD_FRAME, head_matrix
from telemetry import header_stamp_ns

HEAD_ID = 'camera-head-rgbd'
MS = 1_000_000
MAX_CAPTURE_AGE_NS = 500 * MS
JOINT_PERIOD_MS = 20
MAX_JOINT_GAP_NS = 80 * MS
CLOCK_JUMP_NS = 40 * MS


class HeadTimeline:
    """One rolling window shared by the two camera channels, in the reader process.

    Small live joint packets carry the same vision-board clock as image headers.
    The minimum receipt - source over the window estimates the clock offset,
    including the shortest one-way delay. It is NOT verified clock sync.
    Never estimate it from image delivery or latched CameraInfo.
    """

    def __init__(self):
        self._updated = threading.Condition()
        self._samples = deque(maxlen=64)
        self._reason = 'waiting_for_lift_feedback'
        self._baseline = None

    def reset(self, reason='lift_feedback_disconnected'):
        with self._updated:
            self._samples.clear()
            self._baseline = None
            self._reason = reason
            self._updated.notify_all()

    def observe(self, msg, wall_ns, mono_s):
        names, values = msg.get('name'), msg.get('position')
        stamp = header_stamp_ns(msg.get('header'))
        if (not stamp or not isinstance(names, list) or not isinstance(values, list)
                or len(names) != len(values) or names.count('prismatic_joint') != 1):
            self.reset('invalid_lift_sample')
            return
        q = values[names.index('prismatic_joint')]
        if type(q) not in (int, float) or not -.35001 < q < .40001:
            self.reset('invalid_lift_position')
            return
        with self._updated:
            if self._samples:
                prev, old_q, wall, mono = self._samples[-1]
                dt = stamp - prev
                if dt == 0:
                    return  # A replay cannot refresh receipt age.
                elapsed = round((mono_s - mono) * 1e9)
                jump = (dt < 0 or dt - elapsed > CLOCK_JUMP_NS
                        or abs(wall_ns - wall - elapsed) > CLOCK_JUMP_NS)
                if jump or dt > MAX_JOINT_GAP_NS or abs(q - old_q) > .3 * dt / 1e9 + .001:
                    self._samples.clear()
                    self._reason = 'lift_time_or_position_discontinuity'
                if jump:
                    self._baseline = None
                elif self._baseline is not None:
                    # Limit positive drift to 1 ms/s. Sustained queueing must not
                    # become a new clock offset as earlier samples roll out.
                    self._baseline += max(0, elapsed) // 1000
            delta = wall_ns - stamp
            self._baseline = delta if self._baseline is None else min(delta, self._baseline)
            self._samples.append((stamp, q, wall_ns, mono_s))
            self._updated.notify_all()

    def pair(self, source_ns, *, receipt_ns=None):
        """Interpolate only between actual joint samples, without extrapolation."""
        with self._updated:
            pair = self._pair_locked(source_ns)
            # Independent sockets can deliver the exposure just before the
            # closing joint sample. Wait once, only for that missing sample.
            # Condition.wait releases the timeline for both feeds and reset.
            if (pair.get('error') != 'capture_outside_lift_history'
                    or type(receipt_ns) is not int or source_ns + self._baseline > receipt_ns
                    or not 0 < source_ns - self._samples[-1][0] <= JOINT_PERIOD_MS * MS):
                return pair
            timeout = JOINT_PERIOD_MS / 1000
            deadline = time.monotonic() + timeout
            if not self._updated.wait(timeout) or time.monotonic() > deadline:
                return pair
            return self._pair_locked(source_ns)

    def _pair_locked(self, source_ns):
        samples = list(self._samples)
        reason = self._reason
        baseline = self._baseline
        if type(source_ns) is not int or source_ns <= 0:
            return {'error': 'missing_capture_stamp'}
        if len(samples) < 4 or samples[-1][0] - samples[0][0] < 50 * MS:
            return {'error': reason}
        _, _, wall, mono = samples[-1]
        elapsed = round((time.monotonic() - mono) * 1e9)
        if not 0 <= elapsed <= 120 * MS:
            return {'error': 'stale_lift_feedback'}
        if abs(time.time_ns() - wall - elapsed) > CLOCK_JUMP_NS:
            return {'error': 'host_clock_discontinuity'}
        offsets = [receipt - t for t, _, receipt, _ in samples]
        offset = min(baseline, min(offsets))
        if offsets[-1] - offset > CLOCK_JUMP_NS:
            return {'error': 'unstable_lift_clock'}
        for (a, q0, _, _), (b, q1, _, _) in zip(samples, samples[1:]):
            if a <= source_ns <= b:
                q = q0 + (q1 - q0) * ((source_ns - a) / (b - a))
                return {'source_stamp_ns': source_ns, 'offset_ns': offset,
                        'lift_m': q, 'bracket_ns': [a, b],
                        'offset_spread_ns': max(offsets) - offset}
        return {'error': 'capture_outside_lift_history'}


class HeadCapture:
    """Per-stream adapter. Only depth owns a mount publisher."""

    def __init__(self, namespace, depth):
        self.namespace = namespace
        self.depth = depth
        self.publisher = None
        self.reset()

    def reset(self):
        self.epoch = uuid.uuid4().hex
        self.last_stamp = 0
        self.status = {'status': 'unavailable', 'reason': 'waiting_for_camera_info'}

    def declaration(self):
        return dict(schema='motus.camera_mount/1', mode='dynamic', length_unit='m',
                    parent_frame='base_link', origin='ground_projected', child_frame=HEAD_FRAME,
                    transform_direction='body_from_camera', source='calibrated_joint_fk',
                    version=CALIBRATION_VERSION, epoch=self.epoch, accuracy_validated=False)

    def vendor(self, topic):
        fields = dict(clock_id='host_realtime', timestamp_semantics='source_capture_mapped',
                      clock_reference=dict(domain_id=self.namespace, clock_id='host_realtime',
                                           timestamp_basis='host_realtime'))
        if self.depth:
            fields.update(body_mount_required=True,
                          body_mount=dict(self.declaration(), topic=topic + '/body_mount'))
        return fields

    def _send(self, packet):
        if self.publisher is None:
            raise ValueError('head_mount_publisher_unavailable')
        from std_msgs.msg import String
        self.publisher.publish(String(data=json.dumps(packet, allow_nan=False, separators=(',', ':'))))

    def unavailable(self, reason):
        self.status = dict(status='unavailable', reason=reason)
        if self.depth and self.publisher is not None:
            # Without a valid pair there is no measurement timestamp or matrix.
            self._send(dict(self.declaration(), **self.status, clock_id='host_realtime'))

    def publish(self, timing, pair):
        """Map source time without ever changing the worker's raw deduplication key."""
        if not pair or pair.get('error'):
            raise ValueError((pair or {}).get('error', 'waiting_for_lift_feedback'))
        source = timing.get('source_stamp_ns')
        if (type(source) is not int or source <= 0 or pair['source_stamp_ns'] != source
                or type(pair['offset_ns']) is not int):
            raise ValueError('head_capture_timestamp_mismatch')
        stamp = source + pair['offset_ns']
        receipt = timing.get('receipt_stamp_ns')
        if (type(receipt) is not int or not 0 < stamp <= receipt
                or not 0 <= time.time_ns() - stamp <= MAX_CAPTURE_AGE_NS):
            raise ValueError('head_capture_stale_or_future')
        if stamp <= self.last_stamp:
            raise ValueError('head_capture_clock_regression')
        a, b = pair['bracket_ns']
        if not (a <= source <= b and 0 < b - a <= MAX_JOINT_GAP_NS):
            raise ValueError('invalid_lift_bracket')
        matrix = head_matrix(pair['lift_m'])
        mapping = dict(method='vision_joint_min_delay', verified=False, uncertainty_ns=None,
                       offset_ns=pair['offset_ns'], offset_spread_ns=pair['offset_spread_ns'])
        timing.update(stamp_ns=stamp, stamp_source='source_capture_mapped',
                      clock_id='host_realtime', clock_mapping=mapping)
        if self.depth:
            self._send(dict(self.declaration(), status='available', stamp_ns=stamp,
                            stamp_source='measurement', clock_id='host_realtime', matrix=matrix))
            if not 0 <= time.time_ns() - stamp <= MAX_CAPTURE_AGE_NS:
                raise ValueError('head_capture_stale_or_future')
        self.last_stamp = stamp
        self.status = dict(status='available', stamp_ns=stamp, source_stamp_ns=source,
                           lift_m=pair['lift_m'], bracket_ns=pair['bracket_ns'],
                           clock_mapping=mapping, calibration=CALIBRATION_VERSION,
                           ground_offset_m=GROUND_OFFSET_M, accuracy_validated=False)
