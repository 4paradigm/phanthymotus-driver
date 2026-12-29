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
        'prepare': (['confirm'], '一键准备：必要时起身，切换导航模式、导航平地步态。逐项等反馈，不平移、不旋转。'),
        'move': (['x_m', 'y_m', 'confirm'], '按启动机身系平移 0.1–3 米，需连续 LIO 位姿。'),
        'rotate': (['angle_deg', 'confirm'], '按机身 IMU 原地旋转，绝对角度 5–360 度。'),
        'status': ([], '查询当前动作进度或上次结果。'),
        'check_rotation': ([], '只读检查实发权限、底盘占用和旋转反馈；不切换模式或发送运动指令。'),
        'check_lio': ([], '只读检查两路 LIO 收帧、位姿有效性和使能服务可见性；不启动 LIO 或运动。'),
        'enable_lio': (['confirm'], '等待原厂 LIO 服务就绪后请求一次，不运动。用 check_lio 核实进度和位姿。'),
        'stop_move': ([], '停止移动或旋转，或取消后续准备步骤。已发出的起身命令无法撤回。'),
    }, {
        'x_m': {'type': 'number', 'minimum': -3, 'maximum': 3, 'description': '前正后负（米）'},
        'y_m': {'type': 'number', 'minimum': -3, 'maximum': 3, 'description': '左正右负（米）'},
        'angle_deg': {'type': 'number', 'minimum': -360, 'maximum': 360, 'description': '左正右负（度）'},
        'confirm': {'type': 'boolean', 'description': '确认本次操作。运动前须清空现场；enable_lio 仅请求启动定位。'},
    })
    schema.update({'x-resource': 'base', 'x-is-dangerous': True,
                   'x-completion': {'actions': ['prepare', 'move', 'rotate'], 'timeout': 60},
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


def _near_bias(velocity, bias):
    vx, vy, wz = velocity
    return math.hypot(vx, vy) < .05 and math.dist((vx, vy), bias) <= .008 and abs(wz) < .02


def _validate_bias(bias):
    if (not isinstance(bias, (list, tuple)) or len(bias) != 2
            or any(type(v) not in (int, float) or not -.045 <= v <= .045 for v in bias)
            or math.hypot(*bias) > .045):
        raise ValueError('INVALID_TRIAL_BIAS')


def _trial_stationary(history, bias):
    """Check a fixed, independently measured standing offset. Never auto-zero a moving base."""
    _validate_bias(bias)
    if len(history) < 11:
        return False
    previous = None
    for stamp, at, velocity in history:
        if not stamp or None in velocity:
            return False
        if previous and not (0 < stamp-previous[0] <= 100 and 0 < at-previous[1] <= .12):
            return False
        if not _near_bias(velocity, bias):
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
    """Bounded discovery on the robot executor; never retry a service write."""
    WAIT_S = 30.
    QUIET_S = 1.

    def __init__(self, command, servo):
        self.command = command if type(command) is int and -(2**31) <= command < 2**31 else None
        self.servo = servo
        self.client = self.future = self.timer = None
        self.sent_at = self.quiet_since = self.last_stamp = None
        self.wait_status = {'state': 'not_requested'}
        self.generation = 0

    def status(self):
        if self.command is None:
            return {'state': 'disabled'}
        if self.sent_at is None:
            return self.wait_status.copy()
        future = self.future
        if future is None:
            return {'state': 'unconfirmed'}
        if future.done():
            try:
                return {'state': 'replied', 'vendor_result': future.result().result}
            except Exception:
                return {'state': 'unconfirmed'}
        return {'state': 'pending' if time.monotonic() - self.sent_at < 5 else 'unconfirmed'}

    def _finish(self, state, **details):
        self.wait_status = {'state': state, **details}
        timer, self.timer = self.timer, None
        self.generation += 1
        if timer is not None:
            try:
                timer.cancel()
                self.nodes.robot.destroy_timer(timer)
            except RuntimeError:
                # A shutting-down ROS context must not prevent stop_move.
                # The generation check already disarmed this callback.
                pass

    def cancel(self):
        # Caller holds chassis_lifecycle. A sent request cannot be recalled.
        if self.timer is not None:
            self._finish('cancelled')

    def request(self, nodes):
        # Serialized with cancellation and every timer tick by chassis_lifecycle.
        if self.command is None:
            return {'ok': False, 'code': 'LIO_ENABLE_NOT_CONFIGURED'}
        if self.sent_at is not None:
            return {'ok': False, 'code': 'LIO_ALREADY_REQUESTED', 'request': self.status()}
        if nodes is None:
            return {'ok': False, 'code': 'ROS_UNAVAILABLE'}
        if self.timer is not None:
            return self.status()
        self.nodes = nodes
        self.last_poll = time.monotonic()
        self.deadline = self.last_poll + self.WAIT_S
        self.quiet_since = self.last_stamp = None
        try:
            from drdds.srv import StdSrvInt32
            if self.client is None:
                self.client = nodes.robot.create_client(StdSrvInt32, '/LIO_ENABLE')
            self.message = StdSrvInt32.Request(command=self.command)
            self.wait_status = {'state': 'waiting', 'reason': 'discovery'}
            # Discard callbacks queued before a cancellation or explicit retry.
            generation = self.generation
            self.timer = nodes.robot.create_timer(.25, lambda: self._poll(generation))
            self._advance()
        except Exception:
            self._finish('error', ok=False, code='LIO_SERVICE_UNAVAILABLE')
        return self.status()

    def _poll(self, generation):
        # Never block the robot executor behind an actuator or a service reply.
        lock = self.servo.chassis_lifecycle
        if not lock.acquire(blocking=False):
            return
        try:
            if generation == self.generation and self.timer is not None:
                self._advance()
        except Exception:
            # Marked sent BEFORE call_async: even an exception may mean delivery.
            self._finish('error', ok=False, code='LIO_SERVICE_UNAVAILABLE')
        finally:
            lock.release()

    def _wait(self, reason):
        self.quiet_since = self.last_stamp = None
        self.wait_status = {'state': 'waiting', 'reason': reason}

    def _advance(self):
        now = time.monotonic()
        if now >= self.deadline:
            return self._finish('timeout', reason=self.wait_status['reason'])
        if now-self.last_poll > .5:
            # A stalled executor is not evidence of quiet, stationary observations.
            self.quiet_since = self.last_stamp = None
        self.last_poll = now
        if self.servo.base_in_use():
            return self._finish('error', ok=False, code='BASE_BUSY')
        diag = self.nodes._display_pose.control_diagnostics()
        if diag['lio_ready']:
            return self._finish('already_ready', lio_ready=True)
        streams = diag['streams'].values()
        if any(s['last_rx_ms_ago'] is not None for s in streams):
            # A producer is already active, even if its first pose is not usable yet.
            if any(s['reason'] == 'waiting_for_continuous_odometry' for s in streams):
                return self._finish('frames_detected', lio_ready=False)
            return self._finish('error', ok=False, code='CHECK_LIO_FIRST')
        for field in ('Charge', 'HES'):
            value, at = self.servo.motion.settings.reported(field)
            if at is None or not 0 <= time.monotonic()-at <= 1.:
                return self._wait('basic_status')
            if value != 0:
                return self._finish('error', ok=False, code='INVALID_' + field.upper())
        with self.nodes._motion_lock:
            speed = self.nodes.relative_speed
        if (not speed or not speed[0] or not 0 <= time.monotonic()-speed[1] <= MAX_AGE
                or None in speed[2]):
            return self._wait('motion_feedback')
        if not _stationary(speed[2]):
            return self._finish('error', ok=False, code='STATIONARY_FEEDBACK_REQUIRED')
        if not self.client.service_is_ready():
            return self._wait('service_discovery')
        if not streams or any(not s['publisher_selected'] or s['reason'] != 'no_frames' for s in streams):
            return self._wait('odometry_discovery')
        if self.last_stamp is not None and not 0 < speed[0]-self.last_stamp <= 500:
            return self._wait('motion_feedback')
        self.last_stamp = speed[0]
        if self.quiet_since is None:
            self.quiet_since = now
        if now-self.quiet_since < self.QUIET_S:
            self.wait_status = {'state': 'waiting', 'reason': 'observing_streams'}
            return
        self.sent_at = time.monotonic()
        self.future = self.client.call_async(self.message)
        self._finish('request_sent')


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
    return _observations(nodes, translate, trial_bias)


def _observations(nodes, translate, trial_bias):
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


class Preparation:
    """One chassis owner and one ACP result; no retries, rollback or velocity commands."""
    steps = ('stand_up', 'mode', 'gait', 'ready')

    def __init__(self, motion, bias):
        if bias is not None:
            _validate_bias(bias)
        self.bias = bias
        self.sent = []
        self.waiting = None
        self.since = self.last_tick = time.monotonic()
        self.deadline = self.since + 20.
        self.stable = None
        self.previous = None
        self.stage, _, _, _ = self._observe(motion)

    def result(self):
        return {'action': 'prepare', 'stage': self.stage, 'sent': list(self.sent)}

    def _observe(self, motion):
        nodes = motion.nodes
        if nodes is None or not motion.native.snapshot().get('connected'):
            raise ValueError('DISCONNECTED')
        for key in ('HES', 'Charge'):
            value, at = motion.settings.reported(key)
            if value != 0 or at is None or not 0 <= time.monotonic()-at <= 1:
                raise ValueError('INVALID_' + key.upper())
        mode, mode_at = motion.settings.reported('ControlUsageMode')
        if mode not in (0, 1, 2) or mode_at is None or not 0 <= time.monotonic()-mode_at <= 1:
            raise ValueError('INVALID_CONTROLUSAGEMODE')
        with nodes._motion_lock:
            state, gait, at = nodes.motion_state, nodes.gait_state, nodes.motion_received_at
            battery = nodes.relative_battery
            height, height_at = nodes.body_height_m, nodes.body_height_received_at
        now = time.monotonic()
        if not battery or not 0 <= now-battery[1] <= 5:
            raise ValueError('NO_FRESH_BATTERY')
        if battery[0] <= 15:
            raise ValueError('LOW_BATTERY')
        if at is None or not 0 <= now-at <= MAX_AGE or gait is None:
            raise ValueError('STALE_FEEDBACK')
        # This S10 also reports 0 when resting. Never infer a lying posture from 0 alone.
        if state == 0 and self.waiting != 'stand_up' and not (
                gait == 0 and height_at is not None and 0 <= now-height_at <= MAX_AGE
                and height is not None and .02 <= height < .14):
            raise ValueError('UNKNOWN_POSTURE')
        if state not in (0, 4, 1, 17):
            raise ValueError('UNKNOWN_POSTURE')
        sample = _observations(nodes, False, self.bias if state in (1, 17) else None)
        now = time.monotonic()
        if any(not 0 <= now-arrival <= MAX_AGE for _, arrival in sample.clocks):
            raise ValueError('STALE_FEEDBACK')
        if self.previous and any(t <= prev for (t, _), (prev, _) in zip(sample.clocks, self.previous)):
            raise ValueError('STALE_FEEDBACK')
        self.previous = sample.clocks
        if state not in (1, 17):
            stage = 'stand_up'
        elif mode != NAVIGATION['ControlUsageMode']:
            stage = 'mode'
        elif gait != NAVIGATION['Gait']:
            stage = 'gait'
        else:
            stage = 'ready'
        return stage, sample, at, mode_at

    def step(self, motion):
        now = time.monotonic()
        if now >= self.deadline or now-self.last_tick > .5:
            raise ValueError('PREPARE_TIMEOUT')
        self.last_tick = now
        stage, sample, at, mode_at = self._observe(motion)
        if self.waiting:
            report = mode_at if self.waiting == 'mode' else at
            if stage == self.waiting or report <= self.since:
                if now-self.since >= (8 if self.waiting == 'stand_up' else 4):
                    raise ValueError('TIMEOUT_' + self.waiting.upper())
                return False
            self.waiting = None
        if stage in self.sent or self.steps.index(stage) < self.steps.index(self.stage):
            raise ValueError('PREPARATION_STATE_CHANGED')
        if self.stage != stage:
            self.stage, self.stable, self.since = stage, None, now
        # The nav-only calibration history cannot exist before changing gait.
        still = sample.stationary()
        if self.bias is not None and stage in ('mode', 'gait'):
            still = _near_bias(sample.velocity, self.bias)
        if not still:
            self.stable = None
            if now-self.since > 3:
                raise ValueError('NOT_STATIONARY')
            return False
        if self.stable is None:
            self.stable = now
        if now-self.stable < .4:
            return False
        if stage == 'ready':
            return True
        expiry = min(now + .1, *(arrival + MAX_AGE for _, arrival in sample.clocks))
        if stage == 'stand_up':
            result = motion.native.send(0x00100001, 0x00200002, {'MotionParam': 1}, valid_until=expiry)
        else:
            key = 'ControlUsageMode' if stage == 'mode' else 'Gait'
            result = motion.settings.send(key, NAVIGATION[key], valid_until=expiry)
        if result.get('state') != 'sent':
            raise RuntimeError('PREPARE_SEND_FAILED')
        self.sent.append(stage)
        self.waiting, self.since, self.stable = stage, time.monotonic(), None
        return False


class RelativeController:
    """One bounded move. Angles are accumulated, not reduced to the shortest arc."""
    def __init__(self, goal, sample, now, *, rotation_test_only=False, trial_bias=None):
        self.trial_bias = trial_bias if rotation_test_only else None
        self.x, self.y, self.angle = goal
        self.max_yaw_rate = TEST_YAW_RATE if rotation_test_only else .4
        self.start = self.previous = sample
        self.dx = self.dy = self.turn = 0.
        self.motion_guard = None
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
        speed = math.hypot(vx, vy)
        max_speed, max_yaw = (.10, .7) if self.angle else (.40, .3)
        if speed > max_speed or abs(wz) > max_yaw:
            self.motion_guard = {
                'vx_m_s': vx, 'vy_m_s': vy, 'speed_m_s': speed, 'max_speed_m_s': max_speed,
                'wz_rad_s': wz, 'max_abs_wz_rad_s': max_yaw,
                'speed_exceeded': speed > max_speed, 'yaw_rate_exceeded': abs(wz) > max_yaw,
                'velocity_age_ms': round((now-sample.clocks[0][1])*1000, 1),
            }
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
        diagnostics = {'motion_guard': self.motion_guard.copy()} if self.motion_guard else {}
        if self.angle:
            return {**diagnostics, 'action': 'rotate', 'feedback': 'imu', 'angle_deg': math.degrees(self.angle),
                    'actual_angle_deg': math.degrees(self.turn), 'error_deg': math.degrees(self.angle-self.turn)}
        return {**diagnostics, 'action': 'move', 'feedback': self.start.segment[0], 'x_m': self.x, 'y_m': self.y,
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
