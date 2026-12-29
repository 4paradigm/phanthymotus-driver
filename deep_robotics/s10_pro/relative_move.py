"""Bounded S10 relative motion. No ROS subscriptions or independent velocity publisher."""
from collections import deque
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
# Linear (m/s), angular (rad/s). Never exceed the previous S10 command limits.
SPEEDS = {'slow': (.10, .18), 'normal': (.15, .30), 'fast': (.20, .40)}
LINEAR_ACCEL = .20     # m/s², command ramp only, not measured braking capability
ANGULAR_ACCEL = .50   # rad/s² for straight-line heading hold
TURN_ACCEL = .25      # rad/s², avoid a sharp onset on the first steps
TURN_START_CAP = .08  # rad/s until both heading sensors confirm progress
TURN_PULSE_WINDOW = .6
TURN_GUARD_OBSERVE = 1.2  # seconds, read-only after an emergency zero
LINEAR_BRAKE = .06    # m/s², conservative planning envelope, not a stop guarantee
ANGULAR_BRAKE = .10   # rad/s², planning envelope only
POSITION_AIM = .02
APPROACH_S = .45  # planning allowance for command and gait response, not a measured stopping time
APPROACH_GAIN = .65
ANGLE_AIM = math.radians(2)
LINEAR_SLOW_ZONE = .20  # metres remaining
ANGULAR_SLOW_ZONE = math.radians(12)
RESPONSE_TIMEOUT = 1.5
SETTLE_TIMEOUT = 2.
MAX_TURN_DRIFT = .05


def _zone_cap(remaining, zone, limit):
    # This is an upper bound only: never force a minimum crawl through a stop.
    return limit * min(1., max(.30, remaining / zone))


def _profile(error, previous, dt, cap, gain, accel, brake, *, latency=0.):
    """Limit speed by remaining distance, a braking envelope and ramp-up.

    A zero or smaller request takes effect immediately, including emergency stops.
    """
    if error * previous < 0:
        return 0.
    distance = abs(error)
    # Solve v * latency + v² / (2 * brake) <= distance for the admissible speed.
    lag = brake * latency
    braking_cap = math.sqrt(lag*lag + 2 * brake * distance) - lag
    speed = min(cap, gain * distance, braking_cap, abs(previous) + accel * min(dt, .1))
    return math.copysign(speed, error)


def definition():
    schema = action_schema({
        'prepare': (['confirm'], '一键准备：按需起身、切导航模式及平地步态，验证 LIO 稳定。部署授权后可单次开启共享 LIO；不平移、不旋转。'),
        'move': (['x_m', 'speed', 'confirm'], '仅沿启动机身 X 轴前进或后退 0.1–3 米，保持航向，不支持横移。'),
        'rotate': (['angle_deg', 'speed', 'confirm'], '按 IMU 旋转 5–360 度，需连续 LIO 监测位置漂移。试验模式限 5–15 度。'),
        'status': ([], '查询当前动作进度或上次结果。'),
        'check_rotation': ([], '只读检查实发权限、底盘占用和旋转反馈；不切换模式或发送运动指令。'),
        'check_lio': ([], '只读检查两路 LIO 收帧、位姿有效性和使能服务可见性；不启动 LIO 或运动。'),
        'enable_lio': (['confirm'], '等待原厂 LIO 服务就绪后请求一次，不运动。用 check_lio 核实进度和位姿。'),
        'stop_move': ([], '停止移动或旋转，或取消后续准备步骤。已发出的起身命令无法撤回。'),
    }, {
        'x_m': {'type': 'number', 'minimum': -3, 'maximum': 3, 'description': '前正后负（米）'},
        'angle_deg': {'type': 'number', 'minimum': -360, 'maximum': 360, 'description': '左正右负（度）'},
        'speed': {'type': 'string', 'enum': list(SPEEDS), 'default': 'normal', 'description': '速度档位，仍受试验限速。'},
        'confirm': {'type': 'boolean', 'description': '确认本次操作。运动前须清空现场；enable_lio 仅请求启动定位。'},
    })
    schema.update({'x-resource': 'base', 'x-is-dangerous': True,
                   'x-completion': {'actions': ['prepare', 'move', 'rotate'], 'timeout': 60},
                   'x-hooks': {event: {'action': 'stop_move'} for event in
                               ('on_interrupt_motion', 'on_interrupt_all')}})
    return tool(NAME, 'actuator', '山猫 S10 Pro 相对位移与定角旋转。需静止站立、导航模式和导航平地步态；不避障。', schema)


def action_args(action, args):
    """Canvas hides inactive controls but posts their last values, including old Y fields."""
    extra = set(args) - {'action', '_tool_name', 'confirm', 'speed', 'x_m', 'y_m', 'angle_deg'}
    if extra:
        raise ValueError(f'{action}: unexpected fields: {", ".join(sorted(extra))}')
    if action in ('prepare', 'enable_lio'):
        return {'confirm': args.get('confirm')}
    if action == 'move':
        # Never turn a legacy diagonal/lateral request into unintended forward travel.
        y = args.get('y_m', 0)
        if type(y) not in (int, float) or y != 0:
            raise ValueError('S10 does not support lateral motion; remove legacy y_m')
    key = 'x_m' if action == 'move' else 'angle_deg'
    return {k: args[k] for k in (key, 'speed', 'confirm') if k in args}


def target(action, args):
    args = action_args(action, args)

    def number(key, limit):
        value = args.get(key, 0)
        if type(value) not in (float, int) or not -limit <= value <= limit:
            raise ValueError(f'invalid {key}')
        return float(value)

    speed = args.get('speed', 'normal')
    if not isinstance(speed, str) or speed not in SPEEDS:
        raise ValueError('speed must be slow, normal or fast')
    if action == 'rotate':
        angle = number('angle_deg', 360)
        if abs(angle) < 5:
            raise ValueError('rotate requires angle_deg, magnitude 5–360')
        return 0., 0., math.radians(angle)
    x = number('x_m', 3)
    if action != 'move' or abs(x) < .1:
        raise ValueError('move requires x_m, magnitude 0.1–3 m')
    return x, 0., 0.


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
    QUIET_S = 3.
    REPLY_S = 6.

    def __init__(self, command, servo):
        # S10 Pro LIO 1.0.19: 1 was verified on hardware. 0 would stop shared LIO.
        self.command = 1 if type(command) is int and command == 1 else None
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
        return {'state': 'pending' if time.monotonic() - self.sent_at < self.REPLY_S else 'unconfirmed'}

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
        # A queued timer or an inline preparation can be cancelled, not a sent request.
        if self.wait_status['state'] == 'waiting':
            self._finish('cancelled')

    def _begin(self, nodes):
        from drdds.srv import StdSrvInt32
        self.nodes = nodes
        self.last_poll = self.observation_start = time.monotonic()
        self.deadline = self.last_poll + self.WAIT_S
        self.quiet_since = self.last_stamp = None
        if self.client is None:
            self.client = nodes.robot.create_client(StdSrvInt32, '/LIO_ENABLE')
        self.message = StdSrvInt32.Request(command=self.command)
        self.wait_status = {'state': 'waiting', 'reason': 'discovery'}

    def prepare_tick(self, nodes, *, begin):
        # The chassis worker is the sole owner during prepare. No timer and no
        # lifecycle lock here: it would invert lifecycle -> motion._condition.
        if self.sent_at is not None or self.command is None:
            return
        if self.timer is not None:
            raise ValueError('LIO_REQUEST_PENDING')
        try:
            if begin:
                if nodes._display_pose.control_diagnostics()['lio_ready']:
                    return self._finish('already_ready', lio_ready=True)
                self._begin(nodes)
            if self.wait_status['state'] == 'waiting':
                self._advance(preparing=True)
        except Exception:
            self._finish('error', ok=False, code='LIO_SERVICE_UNAVAILABLE')
        if self.sent_at is None and self.wait_status['state'] == 'error':
            raise ValueError(self.wait_status['code'])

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
        try:
            self._begin(nodes)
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

    def _advance(self, *, preparing=False):
        now = time.monotonic()
        if now >= self.deadline:
            return self._finish('timeout', reason=self.wait_status['reason'])
        if now-self.last_poll > .5:
            # A stalled executor is not evidence of quiet, stationary observations.
            self.quiet_since = self.last_stamp = None
        self.last_poll = now
        if not preparing and self.servo.base_in_use():
            return self._finish('error', ok=False, code='BASE_BUSY')
        diag = self.nodes._display_pose.control_diagnostics()
        if diag['lio_ready']:
            return self._finish('already_ready', lio_ready=True)
        streams = diag['streams'].values()
        # A mode transition can stop publishing without removing either publisher.
        # Ignore only historical arrivals predating this observation. A single
        # new frame (even malformed) vetoes the write for this entire request.
        elapsed_ms = (time.monotonic()-self.observation_start)*1000
        if any(s['last_rx_ms_ago'] is not None and s['last_rx_ms_ago'] <= elapsed_ms for s in streams):
            if preparing or any(s['reason'] == 'waiting_for_continuous_odometry' for s in streams):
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
            history = tuple(self.nodes.lio_speed_history)
        if (not speed or not speed[0] or not 0 <= time.monotonic()-speed[1] <= MAX_AGE
                or None in speed[2]):
            return self._wait('motion_feedback')
        if not self._quiet(speed[2]):
            return self._finish('error', ok=False, code='STATIONARY_FEEDBACK_REQUIRED')
        if not self.client.service_is_ready():
            return self._wait('service_discovery')
        if len(streams) != 2 or any(not s['publisher_selected'] for s in streams):
            return self._wait('odometry_discovery')
        if self.last_stamp is not None and not 0 < speed[0]-self.last_stamp <= 500:
            return self._wait('motion_feedback')
        self.last_stamp = speed[0]
        if self.quiet_since is None:
            self.quiet_since = now
        if now-self.quiet_since < self.QUIET_S:
            self.wait_status = {'state': 'waiting', 'reason': 'observing_streams'}
            return
        # The 250 ms discovery timer alone can miss short bursts of movement.
        if (len(history) < 20 or history[-1] != speed
                or any(not ts or at < self.quiet_since or not self._quiet(v) for ts, at, v in history)
                or any(not 0 < b[0]-a[0] <= 250 or not 0 < b[1]-a[1] <= MAX_AGE
                       for a, b in zip(history, history[1:]))):
            return self._wait('motion_history')
        robot = self.nodes.robot
        if (dict(robot.get_service_names_and_types()).get('/LIO_ENABLE') != ['drdds/srv/StdSrvInt32']
                or any(robot.count_publishers(t) != 1 for t in (*diag['streams'], '/MOTION_INFO'))):
            return self._finish('error', ok=False, code='LIO_GRAPH_CHANGED')
        # The separate pose reader may have received a frame during graph checks.
        latest = self.nodes._display_pose.control_diagnostics()
        if latest['lio_ready']:
            return self._finish('already_ready', lio_ready=True)
        elapsed_ms = (time.monotonic()-self.observation_start)*1000
        if any(not s['publisher_selected'] or (s['last_rx_ms_ago'] is not None
               and s['last_rx_ms_ago'] <= elapsed_ms) for s in latest['streams'].values()):
            return self._finish('error', ok=False, code='CHECK_LIO_FIRST')
        if not self.client.service_is_ready() or time.monotonic()-speed[1] > MAX_AGE:
            return self._wait('service_discovery')
        self.sent_at = time.monotonic()
        self.future = self.client.call_async(self.message)
        self._finish('request_sent')

    @staticmethod
    def _quiet(velocity):
        # #995's stationary gate is only for the shared service, never for driving.
        vx, vy, wz = velocity
        return None not in velocity and math.hypot(vx, vy) < .05 and abs(wz) < .02


def feedback(motion, trial_bias=None):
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
    return _observations(nodes, True, trial_bias)


def _observations(nodes, require_pose, trial_bias):
    with nodes._motion_lock:
        imu, speed = nodes.relative_imu, nodes.relative_speed
        history = tuple(nodes.relative_history) if trial_bias is not None else ()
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
    if require_pose:
        key, sample, first = nodes._display_pose.control_sample()
        position = (*sample.xyz[:2], sample.rpy[2])
        segment = (key, sample.frame, sample.child, first.stamp_ns)
        clocks += ((sample.stamp_ns / 1e9, sample.arrival),)
    trial_still = None
    if trial_bias is not None:
        trial_still = _trial_stationary(history, trial_bias)
        if trial_still and require_pose:
            trial_still = nodes._display_pose.stationary_pose(key, sample)
    return Feedback(yaw, velocity, clocks, position, segment, trial_still)


class Preparation:
    """One chassis owner and one ACP result; no retries, rollback or velocity commands."""
    steps = ('stand_up', 'mode', 'gait', 'ready')

    def __init__(self, motion, bias, lio=None):
        self.lio = lio
        self.lio_since = self.pose_anchor = self.pose_source = None
        self.lio_ready = False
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
        stage = 'lio' if self.lio_since is not None and not self.lio_ready else self.stage
        return {'action': 'prepare', 'stage': stage, 'sent': list(self.sent),
                'lio_ready': self.lio_ready, 'pose_source': self.pose_source,
                'lio_request': self.lio.status() if self.lio else {'state': 'observe_only'}}

    def finish(self):
        if self.lio and self.lio_since is not None:
            self.lio.cancel()

    def _check_pose(self, nodes, now):
        begin = self.lio_since is None
        if begin:
            self.lio_since = now
            self.deadline = now + LioEnable.WAIT_S
        if self.lio:
            self.lio.prepare_tick(nodes, begin=begin)
        try:
            key, pose, first = nodes._display_pose.control_sample()
        except ValueError:
            self.pose_anchor = self.pose_source = None
            return False
        # Demand a full second of stable post-gait poses on one source/segment.
        if pose.arrival <= self.lio_since:
            return False
        self.pose_source = key
        segment = (key, first.stamp_ns, pose.frame, pose.child)
        if self.pose_anchor is None or segment != self.pose_anchor[0]:
            self.pose_anchor = (segment, pose)
            return False
        anchor = self.pose_anchor[1]
        if (math.dist(pose.xyz[:2], anchor.xyz[:2]) > .01
                or abs(_wrap(pose.rpy[2]-anchor.rpy[2])) > math.radians(.5)):
            self.pose_anchor = (segment, pose)
            return False
        self.lio_ready = min(pose.arrival-anchor.arrival, (pose.stamp_ns-anchor.stamp_ns)/1e9) >= 1.
        return self.lio_ready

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
        if self.previous:
            for (t, arrival), (prev, last) in zip(sample.clocks, self.previous):
                if t < prev or arrival < last or (t == prev and arrival != last):
                    raise ValueError('STALE_FEEDBACK')
        self.fresh = not self.previous or all(t > prev for (t, _), (prev, _) in zip(sample.clocks, self.previous))
        if self.fresh:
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
        if now >= self.deadline and self.lio_since is not None:
            raise ValueError('LIO_NOT_STABLE')
        if now >= self.deadline or now-self.last_tick > .5:
            raise ValueError('PREPARE_TIMEOUT')
        self.last_tick = now
        stage, sample, at, mode_at = self._observe(motion)
        if not self.fresh:
            # A 10 Hz tick may precede the next ROS callback. Never advance or
            # send a command on a duplicate. MAX_AGE still bounds the wait.
            return False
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
            # Let a just-raised chassis finish shifting its weight. Never resend
            # stand_up or extend the overall preparation deadline.
            wait = 10 if stage in ('mode', 'gait') and 'stand_up' in self.sent else 5
            if self.lio_since is not None or now-self.since > wait:
                raise ValueError('NOT_STATIONARY')
            return False
        if self.stable is None:
            self.stable = now
        if now-self.stable < .4:
            return False
        if stage == 'ready':
            return self._check_pose(motion.nodes, now)
        expiry = min(now + .1, *(arrival + MAX_AGE for _, arrival in sample.clocks))
        # Even a failed/ambiguous write may have reached the chassis. Keep the
        # pending window on error, but only report confirmed sends in `sent`.
        self.waiting, self.since = stage, now
        if stage == 'stand_up':
            result = motion.native.send(0x00100001, 0x00200002, {'MotionParam': 1}, valid_until=expiry)
        else:
            key = 'ControlUsageMode' if stage == 'mode' else 'Gait'
            result = motion.settings.send(key, NAVIGATION[key], valid_until=expiry)
        if result.get('state') != 'sent':
            raise RuntimeError('PREPARE_SEND_FAILED')
        self.sent.append(stage)
        self.since, self.stable = time.monotonic(), None
        return False


class MotionResponse:
    """Check the primary command axis against fresh /MOTION_INFO, not pose alone."""
    def __init__(self, turning, bias):
        self.axis = 2 if turning else 0
        self.offset = bias[0] if not turning and bias is not None else 0.
        # The calibrated admission check already requires |wz| < .02 rad/s
        # and ≤.008 m/s horizontal residual for 11 samples. Never auto-zero.
        if bias is not None:
            self.deadband = .02 if turning else .015
        else:
            self.deadband = .05 if turning else .03
        self.since = self.deadline = None
        self.forward = self.reverse = 0
        self.observed = False
        self.demand = self.measured = None
        self.turn_pulse = None
        self.pulse_pairs = 0

    def track(self, command, now):
        self.demand = command[self.axis]
        if self.demand and self.since is None:
            self.since, self.deadline = now, now + RESPONSE_TIMEOUT

    def _paired_turn(self, along, arrival, turn, heading):
        # Steps can alternate between yaw pulses and quiet weight transfers.
        # Never bridge a reverse sample, count quiet time as movement, or accept
        # two isolated velocity spikes without independent IMU AND LIO progress.
        if along < -self.deadband:
            self.turn_pulse = None
        if along <= self.deadband:
            return False
        last = self.turn_pulse
        self.turn_pulse = (arrival, turn, heading)
        if last is None or self.forward != 1 or not 0 < arrival-last[0] <= TURN_PULSE_WINDOW:
            return False
        sign = math.copysign(1., self.demand)
        if min(sign*(turn-last[1]), sign*(heading-last[2])) < math.radians(.5):
            return False
        self.pulse_pairs += 1
        return True

    def check(self, sample, previous, now, turn, heading):
        if not self.demand:
            return
        stamp, arrival = sample.clocks[0]
        if stamp > previous.clocks[0][0] and arrival > self.since:
            self.measured = sample.velocity[self.axis] - self.offset
            along = math.copysign(1., self.demand) * self.measured
            self.reverse = self.reverse + 1 if along < -self.deadband else 0
            self.forward = self.forward + 1 if along > self.deadband else 0
            if self.reverse >= 2:
                raise ValueError('MOTION_REVERSED')
            paired = self.axis == 2 and self._paired_turn(along, arrival, turn, heading)
            if self.forward >= 2 or paired:
                self.observed = True
                self.deadline = arrival + RESPONSE_TIMEOUT
        # Once confirmed, a deliberate slow approach can fall below the deadband.
        # Pose progress is still mandatory and reversal detection remains active.
        if self.observed and abs(self.demand) <= self.deadband:
            self.deadline = now + RESPONSE_TIMEOUT
        if now >= self.deadline:
            raise ValueError('NO_MOTION_RESPONSE')

    def result(self):
        return {'axis': 'yaw_rad_s' if self.axis else 'x_m_s', 'observed': self.observed,
                'command': self.demand, 'measured': self.measured, 'reverse_samples': self.reverse,
                'turn_pulse_pairs': self.pulse_pairs}


class RelativeController:
    """One bounded move. Angles are accumulated, not reduced to the shortest arc."""
    def __init__(self, goal, sample, now, *, rotation_test_only=False, trial_bias=None,
                 speed='normal', allow_trim=False):
        self.x, lateral, self.angle = goal
        if lateral != 0 or (self.x and self.angle):
            raise ValueError('UNSUPPORTED_MOTION_AXES')
        self.trial_bias = trial_bias
        self.speed = speed
        self.max_linear, self.max_yaw_rate = SPEEDS[speed]
        if rotation_test_only:
            self.max_yaw_rate = min(self.max_yaw_rate, TEST_YAW_RATE)
        self.allow_trim = allow_trim and not rotation_test_only and not self.angle
        self.corrections = 0
        self.command = ZERO
        self.start = self.previous = sample
        self.dx = self.dy = self.turn = self.heading = self.peak_drift = 0.
        self.zero_since = None
        self.stop_x = self.stop_age_ms = self.stop_turn = None
        self.guard_zero_at = None
        self.turn_trace = deque(maxlen=24)
        self.started_at = now
        self.approach_latency = APPROACH_S
        self.approach_speed = 0.
        self.settle_wait = None
        self.settled = False
        self.motion_guard = None
        self.response = MotionResponse(bool(self.angle), trial_bias)
        self.remaining = self.best = abs(self.angle) or abs(self.x)
        self.last_progress = self.last_tick = now
        self.settling = None
        self.started = False
        self.deadline = now + (5. if rotation_test_only else TIMEOUT)
        self._validate(sample, now)
        self.approach_anchor = (sample.clocks[1 if self.angle else 2][0], 0.)
        if not sample.stationary():
            raise ValueError('NOT_STATIONARY')

    def _validate(self, sample, now):
        self._validate_feedback(sample, now)
        vx, vy, wz = sample.velocity
        speed = math.hypot(vx, vy)
        max_speed, max_yaw = (.10, .7) if self.angle else (.40, .3)
        if speed > max_speed or abs(wz) > max_yaw:
            self.motion_guard = {
                'vx_m_s': vx, 'vy_m_s': vy, 'speed_m_s': speed, 'max_speed_m_s': max_speed,
                'wz_rad_s': wz, 'max_abs_wz_rad_s': max_yaw,
                'speed_exceeded': speed > max_speed, 'yaw_rate_exceeded': abs(wz) > max_yaw,
                'velocity_age_ms': round((now-sample.clocks[0][1])*1000, 1),
                'elapsed_ms': round((now-self.started_at)*1000),
            }
            raise ValueError('UNEXPECTED_MOTION')

    def _validate_feedback(self, sample, now):
        if not sample.segment or len(sample.position) != 3 or len(sample.clocks) != 3:
            raise ValueError('NO_CONTINUOUS_LIO')
        if sample.segment != self.start.segment:
            raise ValueError('LIO_SEGMENT_CHANGED')
        if not all(math.isfinite(v) for v in (sample.yaw, *sample.position, *sample.velocity)):
            raise ValueError('INVALID_FEEDBACK')
        for (ts, at), (prev, last) in zip(sample.clocks, self.previous.clocks):
            if not (ts > 0 and 0 <= now-at <= MAX_AGE and 0 <= ts-prev <= .4
                    and 0 <= at-last <= .4 and abs((ts-prev)-(at-last)) < .2):
                raise ValueError('STALE_FEEDBACK')
            if ts == prev and at != last:
                raise ValueError('REPEATED_SOURCE_TIME')
        for (ts, at), (ts0, at0) in zip(sample.clocks, self.start.clocks):
            if abs((ts-ts0) - (at-at0)) > MAX_AGE:
                raise ValueError('SOURCE_TIME_DRIFT')

    def _trace_turn(self, sample, now):
        self.turn_trace.append((round((now-self.started_at)*1000), round(self.command[2], 4),
                                *(round(v, 4) for v in sample.velocity), round(math.degrees(self.turn), 3),
                                round(math.degrees(self.heading), 3), round(self.dx, 4), round(self.dy, 4),
                                *(round((now-at)*1000) for _, at in sample.clocks)))

    def guard_stopped(self, now):
        # Called only after a successful zero write. This fault is terminal.
        self.guard_zero_at = now
        self.command = ZERO
        if self.stop_turn is None:
            self.stop_turn = self.turn

    def observe_guard_stop(self, sample, now):
        """Read-only coast measurement. Never infer completion or restart a turn."""
        if self.guard_zero_at is None or not 0 <= now-max(self.last_tick, self.guard_zero_at) <= .35:
            raise ValueError('CONTROL_GAP')
        self._validate_feedback(sample, now)
        self._observe_pose(sample, now-self.last_tick)
        self._trace_turn(sample, now)
        self.previous, self.last_tick = sample, now
        return now-self.guard_zero_at >= TURN_GUARD_OBSERVE or now >= self.deadline

    def result(self):
        diagnostics = {'motion_guard': self.motion_guard.copy()} if self.motion_guard else {}
        source = self.start.segment[0]
        if self.zero_since is not None and not self.settled:
            diagnostics['settle_wait'] = self.settle_wait
            diagnostics['last_velocity'] = self.previous.velocity
        if not self.angle:
            diagnostics.update(stop_x_m=self.stop_x, stop_pose_age_ms=self.stop_age_ms,
                               coast_x_m=None if self.stop_x is None else self.dx-self.stop_x)
        else:
            diagnostics.update(stop_angle_deg=None if self.stop_turn is None else math.degrees(self.stop_turn),
                               coast_angle_deg=None if self.stop_turn is None else math.degrees(self.turn-self.stop_turn),
                               turn_trace=list(self.turn_trace))
        stage = 'settled' if self.settled else 'settling' if self.zero_since is not None else 'tracking'
        if self.guard_zero_at is not None:
            stage = 'guard_stop'
            diagnostics['guard_observed_ms'] = max(0, round((self.last_tick-self.guard_zero_at)*1000))
        return {**diagnostics, 'action': 'rotate' if self.angle else 'move',
                'motion_response': self.response.result(),
                'stage': stage, 'settled': self.settled, 'corrections': self.corrections, 'speed': self.speed,
                'feedback': 'imu' if self.angle else source, 'pose_source': source,
                'x_m': self.x, 'actual_x_m': self.dx, 'actual_y_m': self.dy,
                'error_m': math.hypot(self.x-self.dx, self.dy),
                'angle_deg': math.degrees(self.angle), 'actual_angle_deg': math.degrees(self.turn),
                'error_deg': math.degrees(self.angle-self.turn), 'lio_yaw_deg': math.degrees(self.heading),
                'peak_turn_drift_m': self.peak_drift if self.angle else None}

    def _observe_pose(self, sample, dt):
        delta = _wrap(sample.yaw-self.previous.yaw)
        if abs(delta) > .08 + 1.2*dt:
            raise ValueError('IMU_JUMP')
        x, y, yaw = sample.position
        x0, y0, yaw0 = self.start.position
        px, py, prev_yaw = self.previous.position
        if math.hypot(x-px, y-py) > .06 + .6*dt:
            raise ValueError('LIO_JUMP')
        self.turn += delta
        self.heading += _wrap(yaw-prev_yaw)
        self.dx, self.dy = _local(x-x0, y-y0, yaw0)
        if self.angle:
            self.peak_drift = max(self.peak_drift, math.hypot(self.dx, self.dy))
            if self.peak_drift > MAX_TURN_DRIFT:
                raise ValueError('ROTATION_DRIFT')
        elif abs(self.dy) > POSITION_TOLERANCE:
            raise ValueError('LATERAL_DRIFT')
        if abs(self.heading-self.turn) > .15 or (not self.angle and abs(self.heading) > .25):
            raise ValueError('HEADING_DRIFT')

    def _approach_aim(self, sample, now):
        # Use IMU turn or longitudinal LIO displacement, not commanded speed or
        # biased standing velocity. The source stamp and receipt must match the axis.
        if self.angle:
            clock, position, goal = sample.clocks[1], self.turn, self.angle
            aim, tolerance = ANGLE_AIM, ANGLE_TOLERANCE
        else:
            clock, position, goal = sample.clocks[2], self.dx, self.x
            aim, tolerance = POSITION_AIM, POSITION_TOLERANCE
        stamp, arrival = clock
        self.approach_latency = APPROACH_S + (now-arrival)
        t0, p0 = self.approach_anchor
        if stamp-t0 >= .18:
            self.approach_speed = max(0., math.copysign(1., goal)*(position-p0)/(stamp-t0))
            self.approach_anchor = (stamp, position)
        return min(tolerance, max(aim, self.approach_speed*self.approach_latency))

    def _settle(self, sample, now):
        # Latch zero: a single noisy report must not restart a stopped chassis.
        if self.zero_since is None:
            self.zero_since = now
            self.settle_wait = 'post_zero_feedback'
            if self.angle:
                self.stop_turn = self.turn
            else:
                self.stop_x = self.dx
                self.stop_age_ms = round((now-sample.clocks[-1][1])*1000, 1)
            return ZERO
        # Only finish an already open stable window at zero. Never start a
        # new window or a correction during this bounded grace period.
        grace = now-self.zero_since >= SETTLE_TIMEOUT
        if grace and (self.settling is None or now-self.zero_since >= SETTLE_TIMEOUT+.6):
            raise ValueError('SETTLE_TIMEOUT')
        if not sample.stationary() or any(at <= self.zero_since for _, at in sample.clocks):
            if grace:
                raise ValueError('SETTLE_TIMEOUT')
            self.settle_wait = 'stationary_check' if not sample.stationary() else 'post_zero_feedback'
            self.settling = None
            return ZERO
        self.settle_wait = 'stable_window'
        if self.settling is not None:
            anchor, turn = self.settling
            if (math.dist(sample.position[:2], anchor.position[:2]) > .01
                    or abs(self.turn-turn) > math.radians(.5)
                    or abs(_wrap(sample.position[2]-anchor.position[2])) > math.radians(.5)):
                self.settle_wait = 'pose_changed'
                if grace:
                    raise ValueError('SETTLE_TIMEOUT')
                self.settling = None
        if self.settling is None:
            self.settling = (sample, self.turn)
            return ZERO
        if any(min(t-t0, at-at0) < .4 for (t, at), (t0, at0) in zip(sample.clocks, anchor.clocks)):
            return ZERO
        self.settle_wait = 'final_check'
        if max(abs(self.angle-self.turn), abs(self.angle-self.heading)) > ANGLE_TOLERANCE:
            raise ValueError('FINAL_HEADING_ERROR')
        position_error = math.hypot(self.x-self.dx, self.dy)
        if not self.response.observed:
            raise ValueError('NO_MOTION_RESPONSE')
        if position_error > POSITION_TOLERANCE:
            # Only trim a longitudinal shortfall. Never chase lateral error.
            if (grace or not self.allow_trim or self.corrections >= 2 or position_error > .07
                    or self.remaining <= POSITION_TOLERANCE):
                raise ValueError('FINAL_POSITION_ERROR')
            self.corrections += 1
            self.response = MotionResponse(False, self.trial_bias)
            self.started = False
            self.zero_since = self.settling = None
            self.stop_x = self.stop_age_ms = None
            self.approach_anchor = (sample.clocks[-1][0], self.dx)
            self.approach_speed = 0.
            self.last_progress, self.best = now, self.remaining
            return ZERO
        self.settled = True
        return None

    def _track(self, dt, now):
        # Brake against projected remaining travel. Bound the effect of one noisy
        # derivative estimate to half the remaining distance; only _settle latches zero.
        projected = max(.5*self.remaining, self.remaining-self.approach_speed*self.approach_latency)
        if self.angle:
            cap = _zone_cap(self.remaining, ANGULAR_SLOW_ZONE, self.max_yaw_rate)
            # Do not wind up the yaw request while the feet are repositioning.
            # Keep one continuous target, not a chain of stop/restart commands.
            sign = math.copysign(1., self.angle)
            if (min(self.turn*sign, self.heading*sign) < .01 or now-self.last_progress > .4
                    or math.hypot(*self.previous.velocity[:2]) >= .075):
                cap = min(cap, TURN_START_CAP)
            rate = _profile(math.copysign(projected, self.angle), self.command[2], dt, cap,
                            1.4, TURN_ACCEL, ANGULAR_BRAKE, latency=self.approach_latency)
            return 0., 0., rate
        cap = _zone_cap(self.remaining, LINEAR_SLOW_ZONE, self.max_linear)
        if self.corrections:
            cap = min(.05, cap)
        vx = _profile(math.copysign(projected, self.x), self.command[0], dt, cap, APPROACH_GAIN,
                      LINEAR_ACCEL, LINEAR_BRAKE, latency=self.approach_latency)
        # Small heading hold only when both sensors agree on the direction of drift.
        yaw_error = -self.heading if self.heading*self.turn > 0 and abs(self.heading) > math.radians(.5) else 0.
        rate = _profile(yaw_error, self.command[2], dt, .08, .8, ANGULAR_ACCEL, ANGULAR_BRAKE)
        return vx, 0., rate

    def step(self, sample, now):
        """Return (vx, vy, wz), None after a confirmed stop, or fail closed."""
        if self.guard_zero_at is not None:
            raise ValueError('UNEXPECTED_MOTION')
        if now >= self.deadline:
            raise ValueError('TIMEOUT')
        dt = now-self.last_tick
        if not 0 <= dt <= .35:
            raise ValueError('CONTROL_GAP')
        self._validate(sample, now)
        if not self.started:
            if not sample.stationary():
                raise ValueError('NOT_STATIONARY')
            if any(current[0] == initial[0] for current, initial in zip(sample.clocks, self.previous.clocks)):
                return ZERO
            self.started = True
        self._observe_pose(sample, dt)
        if self.angle:
            self._trace_turn(sample, now)
        if self.zero_since is None:
            self.response.check(sample, self.previous, now, self.turn, self.heading)
        self.previous, self.last_tick = sample, now
        goal, position = (self.angle, self.turn) if self.angle else (self.x, self.dx)
        self.remaining = abs(goal-position)
        passed = (goal-position)*goal <= 0
        tolerance = ANGLE_TOLERANCE if self.angle else POSITION_TOLERANCE
        aim = self._approach_aim(sample, now)
        if self.corrections and math.hypot(self.remaining, self.dy) > .07:
            raise ValueError('FINAL_POSITION_ERROR')
        if passed and self.remaining > tolerance:
            raise ValueError('OVERSHOOT')
        # A same-sign velocity report must not mask actual travel behind the start.
        if goal*position < 0 and abs(position) > tolerance:
            raise ValueError('POSE_REVERSED')
        if self.remaining > self.best + (.12 if self.angle else .08):
            raise ValueError('DIVERGING')
        if self.zero_since is not None or passed or self.remaining <= aim:
            self.command = ZERO
            return self._settle(sample, now)
        if self.remaining < self.best - .01:
            self.best, self.last_progress = self.remaining, now
        if (not self.angle and self.response.observed and now-self.last_progress >= .8
                and math.hypot(self.remaining, self.dy) <= POSITION_TOLERANCE
                and 0 < abs(self.command[0]) <= .03):
            # A crawl inside tolerance may be below the gait's useful speed.
            # Stop and verify the final pose, never claim success from a stall.
            self.allow_trim = False
            self.command = ZERO
            return self._settle(sample, now)
        if now-self.last_progress > 2.0:
            raise ValueError('NO_PROGRESS')
        self.command = self._track(dt, now)
        self.response.track(self.command, now)
        return self.command
