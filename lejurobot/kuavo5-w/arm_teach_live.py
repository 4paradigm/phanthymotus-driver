"""Read-only BaseArm readiness and bounded, feedback-checked teaching playback.

The card owns the timer and ACP. Each admission reserves the same physical
channels as the PICO player. No controller service calls are made here.
"""
import math
import time
from copy import copy

from arm_teach_plan import APPROACH_SPEED, MAX_SPEED, next_sample, sample
from arm_teach_schema import RATES
from kuavo_teleop.model import ARM_NAMES
from kuavo_teleop.teach import CHANNELS, MAX_STEP_RAD, MODES, publish_arm_target


ARM_SLICE = {'left': slice(0, 7), 'right': slice(7, 14), 'arms': slice(0, 14)}
NAMES = ARM_NAMES['left'] + ARM_NAMES['right']
PERIOD = MAX_STEP_RAD / MAX_SPEED
# Software abort thresholds, not hardware safety limits. Use the arm card's
# convergence tolerance and require new samples over both sensor and host time.
ARRIVAL_RAD = .035
TRACKING_RAD = .12
MAX_GAP_S = .25
SETTLE_TIMEOUT_S = 5.


def arm_snapshot(sensors):
    snap = sensors.teleop_snapshot()
    if tuple(snap['joint_names'][4:18]) != NAMES:
        raise ValueError('双臂关节顺序与 Kuavo 5-W 不匹配')
    q = snap['q'][4:18]
    if len(q) != 14 or not all(map(math.isfinite, q)):
        raise ValueError('双臂实测角度无效')
    return snap, q


def require_ready(bundle):
    if bundle is None:
        raise ValueError('真机回放需要启用 arm 卡')
    with bundle.tracker.lock:
        blocker = bundle.control_blocker()
        if blocker:
            raise RuntimeError(blocker)
        bundle.state.require_motion(MODES)


def _error(a, b):
    return max(abs(x - y) for x, y in zip(a, b))


class ArmStream:
    """A live playback session. The owning card serializes all method calls."""

    def __init__(self, bundle, owner, side, snap, q, session, allowed_rates):
        self.bundle, self.owner = bundle, owner
        self.section = ARM_SLICE[side]
        self.model = snap['model_sha256']
        self.body = snap['q'][:4]
        self.target = list(q)
        self.session = session
        self.allowed_rates = allowed_rates
        self.leases = {}
        self.published = 0
        self.tracking = 0.
        self.phase = 'playback'
        self._rejoin = None
        self.settled = False
        self._last_stamp = snap['capture_ns']
        self._stable = None

    def _measure(self):
        b = self.bundle
        if self.session[1] != b.ros1.connection:
            raise ConnectionError('ROS 连接已变化，请重新回放')
        if self.session[0] != b._stop_epoch:
            raise InterruptedError('控制已停止，请重新回放')
        if any(not b.tracker.current(c, aid) for c, aid in self.leases.items()):
            raise InterruptedError('示教回放控制权已被取消')
        require_ready(b)
        snap, q = arm_snapshot(b.sensors)
        if snap['model_sha256'] != self.model or _error(snap['q'][:4], self.body) > .025:
            raise RuntimeError('模型或下身姿态发生变化，请重新检查')
        b.sensors.validate_joint_target('arm', q)
        if snap['capture_ns'] < self._last_stamp:
            raise RuntimeError('关节反馈时间回退')
        self.tracking = _error(q, self.target)
        if not self.published and self.tracking > ARRIVAL_RAD:
            raise ValueError('实测关节已偏离回放起点或暂停位置')
        if self.tracking > TRACKING_RAD:
            raise RuntimeError(f'示教跟随误差过大（{self.tracking:.3f} rad）')
        return snap, q

    def checkpoint(self):
        # The cancelled action may still be delivering its final ACP result.
        # Give the resumed action its own lease set and progress counters.
        stream = copy(self)
        stream.leases = {}
        stream.published = 0
        return stream

    def acquire(self):
        b = self.bundle
        with b.tracker.lock:
            snap, _ = self._measure()
            b.sensors.validate_joint_target('arm', self.target)
            self._last_stamp = snap['capture_ns']
            try:
                for channel in CHANNELS:
                    self.leases[channel], _ = b.tracker.begin(channel, self.owner, notify=False)
            except Exception:
                self.release()
                raise

    def release(self):
        # Completion goes through the card's admission gate once, independently
        # of these internal leases (including on a bundle-wide cancellation).
        with self.bundle.tracker.lock:
            for channel, aid in self.leases.items():
                self.bundle.tracker.finish(channel, aid, self.owner, 'cancelled', {})
            self.leases.clear()

    def _arrived(self, snap, now):
        if now - self._issued > SETTLE_TIMEOUT_S:
            raise TimeoutError('未从持续更新的反馈确认双臂到位')
        at, ns = snap['captured_at'], snap['capture_ns']
        if at < self._issued or self.tracking > ARRIVAL_RAD:
            self._stable = None
        elif self._stable is None:
            self._stable = (at, ns)
        elif at - self._stable[0] >= .2 and ns - self._stable[1] >= 200_000_000:
            return True
        return False

    def tick(self, run):
        """Advance only the worker's clock. Stalls never create catch-up jumps."""
        b = self.bundle
        with b.tracker.lock:
            snap, measured = self._measure()
            now = time.monotonic()
            dt = now - run.updated
            if dt > MAX_GAP_S or now - snap['captured_at'] > MAX_GAP_S:
                raise RuntimeError('回放或关节反馈中断')
            if snap['capture_ns'] == self._last_stamp:
                return False
            self._last_stamp = snap['capture_ns']
            if self.phase in ('settling_start', 'settling_end'):
                if self._arrived(snap, now):
                    self.settled = self.phase == 'settling_end'
                    self.phase = 'completed' if self.settled else 'playback'
                return self.settled
            dt = min(dt, PERIOD)
            # A little drift is possible between admission and the first new
            # measurement, especially on resume. Rejoin from the measured pose
            # without advancing the playback clock or moving the other arm.
            if not self.published:
                self._rejoin = self.target[self.section]
                self.target = list(measured)
            if self._rejoin is not None:
                current = self.target[self.section]
                error = _error(current, self._rejoin)
                if error:
                    u = min(1., APPROACH_SPEED * dt / error)
                    target = self.target.copy()
                    target[self.section] = [a + u * (b - a) for a, b in zip(current, self._rejoin)]
                    publish_arm_target(b, target)
                    self.target = target
                    self.published += 1
                    if u == 1.:
                        self._rejoin = None
                    return False
                self._rejoin = None
            approaching = self.phase == 'approach'
            if approaching:
                cursor = min(0., run.cursor + dt)
                pose = sample(run.approach, run.approach[-1][0] + cursor)
            else:
                cursor, pose = next_sample(run.path, run.cursor, dt * RATES[run.rate],
                                           preserve_nodes=run.timing != 'recorded')
            # Kuavo accepts only a 14-position message. The other arm holds
            # its measured starting pose throughout this session.
            target = self.target.copy()
            target[self.section] = pose
            if _error(target, self.target) > MAX_SPEED * dt + 1e-9:
                raise RuntimeError('回放单步位移超过限速')
            publish_arm_target(b, target)
            self.published += 1
            self.target = target
            run.cursor = cursor
            if cursor >= (0. if approaching else run.path[-1][0]):
                self.phase = 'settling_start' if approaching else 'settling_end'
                self._stable = None
                self._issued = time.monotonic()
            return False

    def status(self):
        return {'phase': 'rejoining' if self._rejoin is not None else self.phase, 'published': self.published,
                'tracking_error_rad': round(self.tracking, 5),
                'measured_convergence': self.settled,
                'physical_stop_confirmed': False,
                'target_joints_deg': [round(math.degrees(x), 5) for x in self.target[self.section]]}
