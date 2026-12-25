"""Bounded S10 relative motion. No ROS subscriptions or independent velocity publisher."""
from dataclasses import dataclass
import math
import time

from chassis_settings import NAVIGATION
from common.vendor_runtime import action_schema, tool
from display_odometry import attitude


NAME = 'loco_relative_move'
MAX_AGE = 0.25
TIMEOUT = 50.0
POSITION_TOLERANCE = 0.05
ANGLE_TOLERANCE = math.radians(3)
TEST_ANGLE_DEG = 15
TEST_YAW_RATE = .20
ZERO = (0., 0., 0.)


def definition():
    schema = action_schema({
        'move': (['x_m', 'y_m', 'confirm'], '按启动机身系平移 0.1–3 米，需连续 LIO 位姿。'),
        'rotate': (['angle_deg', 'confirm'], '按机身 IMU 原地旋转，绝对角度 5–360 度。'),
        'status': ([], '查询当前动作进度或上次结果。'),
        'check_rotation': ([], '只读检查实发权限、底盘占用和旋转反馈；不切换模式或发送运动指令。'),
        'check_lio': ([], '只读检查两路 LIO 收帧、位姿有效性和使能服务可见性；不启动 LIO 或运动。'),
        'enable_lio': (['confirm'], '显式请求启动原厂 LIO，不运动；默认禁用。用 check_lio 核实是否出帧。'),
        'stop_move': ([], '停止本卡的移动或旋转。'),
    }, {
        'x_m': {'type': 'number', 'minimum': -3, 'maximum': 3, 'description': '前正后负（米）'},
        'y_m': {'type': 'number', 'minimum': -3, 'maximum': 3, 'description': '左正右负（米）'},
        'angle_deg': {'type': 'number', 'minimum': -360, 'maximum': 360, 'description': '左正右负（度）'},
        'confirm': {'type': 'boolean', 'description': '确认本次操作。运动前须清空现场；enable_lio 仅请求启动定位。'},
    })
    schema.update({'x-resource': 'base', 'x-is-dangerous': True,
                   'x-completion': {'actions': ['move', 'rotate'], 'timeout': 60},
                   'x-hooks': {event: {'action': 'stop_move'} for event in
                               ('on_interrupt_motion', 'on_interrupt_all')}})
    return tool(NAME, 'actuator', '山猫 S10 Pro 相对位移与定角旋转。需静止站立、导航模式和导航平地步态；不避障。', schema)


def target(action, args):
    def number(key, limit):
        value = args.get(key, 0)
        if type(value) not in (float, int) or not -limit <= value <= limit:
            raise ValueError(f'invalid {key}')
        return float(value)

    if action == 'rotate':
        angle = number('angle_deg', 360)
        if abs(angle) < 5 or 'x_m' in args or 'y_m' in args:
            raise ValueError('rotate requires only angle_deg, magnitude 5–360')
        return 0., 0., math.radians(angle)
    x, y = number('x_m', 3), number('y_m', 3)
    if action != 'move' or 'angle_deg' in args or not 0.1 <= math.hypot(x, y) <= 3:
        raise ValueError('move requires x_m and/or y_m, distance 0.1–3 m')
    return x, y, 0.


def _wrap(rad):
    return math.atan2(math.sin(rad), math.cos(rad))


def _local(x, y, yaw):
    c, s = math.cos(yaw), math.sin(yaw)
    return x*c+y*s, y*c-x*s


def _stationary(velocity):
    vx, vy, wz = velocity
    return math.hypot(vx, vy) <= .03 and abs(wz) <= .05


def _trial_stationary(history, bias):
    """Check a fixed, independently measured standing offset. Never auto-zero a moving base."""
    if (not isinstance(bias, (list, tuple)) or len(bias) != 2
            or any(type(v) not in (int, float) or not -.045 <= v <= .045 for v in bias)
            or math.hypot(*bias) > .045):
        raise ValueError('INVALID_TRIAL_BIAS')
    if len(history) < 11:
        return False
    previous = None
    for stamp, at, velocity in history:
        if not stamp or None in velocity:
            return False
        if previous and not (0 < stamp-previous[0] <= 100 and 0 < at-previous[1] <= .12):
            return False
        vx, vy, wz = velocity
        if not (math.hypot(vx, vy) < .05 and math.dist((vx, vy), bias) <= .008 and abs(wz) < .02):
            return False
        previous = (stamp, at)
    return history[-1][1]-history[0][1] >= .4 and history[-1][0]-history[0][0] >= 400


@dataclass(frozen=True)
class Feedback:
    yaw: float
    velocity: tuple
    # Source times in seconds and receipt times on the monotonic clock.
    clocks: tuple
    position: tuple = ()
    segment: tuple = ()
    trial_stationary: bool | None = None

    def stationary(self):
        if self.trial_stationary is not None:
            return self.trial_stationary
        return _stationary(self.velocity)


class LioEnable:
    """One explicit commissioning request per bundle. The robot node owns the client."""
    def __init__(self, command):
        self.command = command if type(command) is int and -(2**31) <= command < 2**31 else None
        self.client = self.future = None
        self.sent_at = None

    def status(self):
        if self.command is None:
            return {'state': 'disabled'}
        if self.sent_at is None:
            return {'state': 'not_requested'}
        future = self.future
        if future is not None and future.done():
            try:
                return {'state': 'replied', 'vendor_result': future.result().result}
            except Exception:
                return {'state': 'unconfirmed'}
        return {'state': 'pending' if time.monotonic() - self.sent_at < 5 else 'unconfirmed'}

    def request(self, nodes):
        # Serialized by chassis_lifecycle. Never retry an ambiguous service write.
        if self.command is None:
            return {'ok': False, 'code': 'LIO_ENABLE_NOT_CONFIGURED'}
        if self.sent_at is not None:
            return {'ok': False, 'code': 'LIO_ALREADY_REQUESTED', 'request': self.status()}
        if nodes is None:
            return {'ok': False, 'code': 'ROS_UNAVAILABLE'}
        diag = nodes._display_pose.control_diagnostics()
        if diag['lio_ready']:
            return {'state': 'already_ready', 'lio_ready': True}
        streams = diag['streams'].values()
        if any(s['reason'] != 'no_frames' for s in streams):
            return {'ok': False, 'code': 'CHECK_LIO_FIRST', **diag}
        with nodes._motion_lock:
            speed = nodes.relative_speed
        if (not speed or not speed[0] or not 0 <= time.monotonic()-speed[1] <= MAX_AGE
                or None in speed[2] or not _stationary(speed[2])):
            return {'ok': False, 'code': 'STATIONARY_FEEDBACK_REQUIRED'}
        try:
            from drdds.srv import StdSrvInt32
            if self.client is None:
                self.client = nodes.robot.create_client(StdSrvInt32, '/LIO_ENABLE')
            if not self.client.service_is_ready():
                return {'ok': False, 'code': 'LIO_SERVICE_NOT_READY'}
            message = StdSrvInt32.Request(command=self.command)
            self.sent_at = time.monotonic()
            self.future = self.client.call_async(message)
        except Exception:
            code = 'LIO_REQUEST_UNCONFIRMED' if self.sent_at is not None else 'LIO_SERVICE_UNAVAILABLE'
            return {'ok': False, 'code': code}
        return {'state': 'request_sent', 'lio_ready': False}


def feedback(motion, translate, trial_bias=None):
    """Use only native observations. No integration of commands or display mileage."""
    nodes = motion.nodes
    if nodes is None:
        raise ValueError('ROS_UNAVAILABLE')
    if motion.standing_problem(MAX_AGE):
        raise ValueError('NOT_STANDING')
    if not motion.native.snapshot().get('connected'):
        raise ValueError('DISCONNECTED')
    for key, expected in {**NAVIGATION, 'Charge': 0, 'HES': 0}.items():
        value, stamp = motion.settings.reported(key)
        if value != expected or stamp is None or not 0 <= time.monotonic()-stamp <= 1.0:
            raise ValueError('INVALID_' + key.upper())
    with nodes._motion_lock:
        imu, speed = nodes.relative_imu, nodes.relative_speed
        history = tuple(nodes.relative_history) if trial_bias is not None and not translate else ()
    if not imu or not speed:
        raise ValueError('NO_FEEDBACK')
    imu_stamp, imu_at, payload = imu
    speed_stamp, speed_at, velocity = speed
    if not imu_stamp or not speed_stamp or None in velocity:
        raise ValueError('INVALID_FEEDBACK')
    cov = payload.get('orientation_covariance')
    orientation = attitude([payload.get('orientation_'+k) for k in 'wxyz'])
    if not orientation or (cov and cov[0] == -1):
        raise ValueError('INVALID_IMU')
    roll, pitch, yaw = orientation[1]
    if max(abs(roll), abs(pitch)) > math.radians(15):
        raise ValueError('EXCESS_TILT')
    clocks = ((speed_stamp / 1000, speed_at), (imu_stamp / 1e9, imu_at))
    position = segment = ()
    if translate:
        key, sample, first = nodes._display_pose.control_sample()
        position = (*sample.xyz[:2], sample.rpy[2])
        segment = (key, sample.frame, sample.child, first.stamp_ns)
        clocks += ((sample.stamp_ns / 1e9, sample.arrival),)
    trial_still = None
    if not translate and trial_bias is not None:
        trial_still = _trial_stationary(history, trial_bias)
    return Feedback(yaw, velocity, clocks, position, segment, trial_still)


class RelativeController:
    """One bounded move. Angles are accumulated, not reduced to the shortest arc."""
    def __init__(self, goal, sample, now, *, rotation_test_only=False, trial_bias=None):
        self.trial_bias = trial_bias if rotation_test_only else None
        self.x, self.y, self.angle = goal
        self.max_yaw_rate = TEST_YAW_RATE if rotation_test_only else .4
        self.start = self.previous = sample
        self.dx = self.dy = self.turn = 0.
        self.remaining = self.best = abs(self.angle) or math.hypot(self.x, self.y)
        self.last_progress = self.last_tick = now
        self.settling = None
        self.started = False
        self.deadline = now + (5. if rotation_test_only else TIMEOUT)
        self._validate(sample, now)
        if not sample.stationary():
            raise ValueError('NOT_STATIONARY')

    def _validate(self, sample, now):
        if sample.segment != self.start.segment:
            raise ValueError('LIO_SEGMENT_CHANGED')
        if not all(math.isfinite(v) for v in (sample.yaw, *sample.position, *sample.velocity)):
            raise ValueError('INVALID_FEEDBACK')
        vx, vy, wz = sample.velocity
        if math.hypot(vx, vy) > (.10 if self.angle else .40) or abs(wz) > (.7 if self.angle else .3):
            raise ValueError('UNEXPECTED_MOTION')
        for (ts, at), (prev, last) in zip(sample.clocks, self.previous.clocks):
            if not (ts > 0 and 0 <= now-at <= MAX_AGE and 0 <= ts-prev <= .4
                    and 0 <= at-last <= .4 and abs((ts-prev)-(at-last)) < .2):
                raise ValueError('STALE_FEEDBACK')
            if ts == prev and at != last:
                raise ValueError('REPEATED_SOURCE_TIME')
        for (ts, at), (ts0, at0) in zip(sample.clocks, self.start.clocks):
            if abs((ts-ts0) - (at-at0)) > MAX_AGE:
                raise ValueError('SOURCE_TIME_DRIFT')

    def result(self):
        if self.angle:
            return {'action': 'rotate', 'feedback': 'imu', 'angle_deg': math.degrees(self.angle),
                    'actual_angle_deg': math.degrees(self.turn), 'error_deg': math.degrees(self.angle-self.turn)}
        return {'action': 'move', 'feedback': self.start.segment[0], 'x_m': self.x, 'y_m': self.y,
                'actual_x_m': self.dx, 'actual_y_m': self.dy, 'error_m': self.remaining}

    def step(self, sample, now):
        """Return (vx, vy, wz), None after a confirmed stop, or fail closed."""
        if now >= self.deadline:
            raise ValueError('TIMEOUT')
        dt = now-self.last_tick
        if not 0 <= dt <= .35:
            raise ValueError('CONTROL_GAP')
        self._validate(sample, now)
        if not self.started:
            if not sample.stationary():
                raise ValueError('NOT_STATIONARY')
            if any(current[0] == initial[0] for current, initial in zip(sample.clocks, self.start.clocks)):
                return ZERO
            self.started = True
        delta = _wrap(sample.yaw-self.previous.yaw)
        if abs(delta) > .08 + 1.2*dt:
            raise ValueError('IMU_JUMP')
        self.turn += delta
        if self.angle:
            error = self.angle-self.turn
            self.remaining = abs(error)
            tolerance = ANGLE_TOLERANCE
            if error*self.angle < 0 and self.remaining > tolerance:
                raise ValueError('OVERSHOOT')
            command = (0., 0., max(-self.max_yaw_rate, min(self.max_yaw_rate, 1.4*error)))
        else:
            x, y, yaw = sample.position
            x0, y0, yaw0 = self.start.position
            px, py, _ = self.previous.position
            if math.hypot(x-px, y-py) > .06 + .6*dt:
                raise ValueError('LIO_JUMP')
            heading = _wrap(yaw-yaw0)
            if abs(heading) > .25 or abs(_wrap(heading-self.turn)) > .15:
                raise ValueError('HEADING_DRIFT')
            self.dx, self.dy = _local(x-x0, y-y0, yaw0)
            ex, ey = self.x-self.dx, self.y-self.dy
            self.remaining = math.hypot(ex, ey)
            tolerance = POSITION_TOLERANCE
            if ex*self.x + ey*self.y < 0 and self.remaining > tolerance:
                raise ValueError('OVERSHOOT')
            vx, vy = _local(ex, ey, heading)
            scale = min(.9, .2/max(self.remaining, .001))
            command = (vx*scale, vy*scale, 0.)
        self.previous, self.last_tick = sample, now
        if self.remaining > self.best + (.12 if self.angle else .08):
            raise ValueError('DIVERGING')
        if self.remaining <= tolerance:
            if not sample.stationary():
                self.settling = None
            elif self.settling is None:
                self.settling = now
            elif now-self.settling >= .4:
                return None
            return ZERO
        self.settling = None
        if self.remaining < self.best - .01:
            self.best, self.last_progress = self.remaining, now
        if now-self.last_progress > 2.0:
            raise ValueError('NO_PROGRESS')
        return command
