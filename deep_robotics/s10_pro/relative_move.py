"""Bounded S10 relative motion. No ROS subscriptions or independent velocity publisher."""
from collections import deque
from dataclasses import dataclass
import math
import time

from chassis_settings import GAITS, MODES, NAVIGATION
from common.vendor_runtime import action_schema, tool
from display_odometry import attitude


NAME = 'loco_relative_move'
MAX_AGE = 0.25
TIMEOUT = 50.0
MIN_SETUP_BATTERY_PERCENT = 5
POSITION_TOLERANCE = 0.05
ANGLE_TOLERANCE = math.radians(3)
TEST_ANGLE_DEG = 15
TEST_YAW_RATE = .20
ZERO = (0., 0., 0.)
# Linear (m/s), angular (rad/s). Never exceed the previous S10 command limits.
SPEEDS = {'slow': (.10, .25), 'normal': (.15, .30), 'fast': (.20, .40)}
LINEAR_ACCEL = .20     # m/s², command ramp only, not measured braking capability
ANGULAR_ACCEL = .50   # rad/s² for straight-line heading hold
TURN_MAX_COAST_S = .9  # bound the estimate, not a measured stopping guarantee
TURN_STEP_S = .1       # 10 Hz driver tick
SHORT_TURN_MAX = math.radians(15)
TURN_COAST_WINDOW = .8  # verified zero-only turn; 020 pulses up to ~0.71 s
TURN_SETTLE_SPEED = .18     # horizontal m/s after zero, target already met
TURN_ZERO_RADIUS = .03       # extra observation beyond the active drive radius
TURN_ZERO_TRAVEL = .08       # also limit the vector from the first zero pose
QUIET_RECOVERY_S = 1.
SETTLE_BIAS_TOLERANCE = .012  # m/s, never used for admission
SHORT_COAST_RADIUS = .10
TURN_PROGRESS = math.radians(.5)  # minimum new progress on both headings
TURN_PAUSE_S = .4
TURN_CAUTION_CAP = .08
TURN_LAUNCH_S = .8
TURN_DRIFT_CAUTION = .025
TURN_PULSE_WINDOW = .6
TURN_YAW_GUARD = 1.0  # absolute measured rad/s, independent of command limits
TRIAL_YAW_GUARD = .70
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
TURN_LAUNCH_DRIFT = .05  # unconfirmed yaw and restricted commissioning
MAX_TURN_DRIFT = .40     # confirmed turns up to 20° keep this bound
TURN_DRIFT_SWITCH = math.radians(20)  # beyond this, displacement scales
TURN_DRIFT_PER_RAD = .45  # extra metres per radian past the switch
REVERSE_REBOUND_ALLOWANCE = .02  # 020: 1.96 and 2.21 cm on 30 cm reverse runs
TURN_DRIFT_CONFIRM = math.radians(2.)


def _zone_cap(remaining, zone, limit):
    # This is an upper bound only: never force a minimum crawl through a stop.
    return limit * min(1., max(.30, remaining / zone))


def _profile(error, previous, dt, cap, gain, accel, brake, *, latency=0., distance_limit=None):
    """Limit speed by remaining distance, a braking envelope and ramp-up.

    A zero or smaller request takes effect immediately, including emergency stops.
    """
    if error * previous < 0:
        return 0.
    distance = abs(error)
    # Solve v * latency + v² / (2 * brake) <= distance for the admissible speed.
    lag = brake * latency
    braking_distance = distance if distance_limit is None else min(distance, distance_limit)
    braking_cap = math.sqrt(lag*lag + 2 * brake * braking_distance) - lag
    speed = min(cap, gain * distance, braking_cap, abs(previous) + accel * min(dt, .1))
    return math.copysign(speed, error)


def definition(*, allow_move_rotate=False):
    schema = action_schema({
        'stand_up': (['confirm'], '① 起身并确认站稳，不切模式或步态。完成后执行 prepare。'),
        'prepare': (['confirm'], '② 站稳后切导航模式、平地步态并验证 LIO。授权时可按需单次开启共享 LIO，不起身。'),
        'move': (['x_m', 'speed', 'confirm'], '仅沿启动机身 X 轴前进或后退 0.1–3 米，保持航向，不支持横移。'),
        'rotate': (['angle_deg', 'speed', 'confirm'], '定角转向 5–360°，完整模式按档位固定角速度，按实测角度提前停车，停稳后验收（±3°），不回正位置。需连续 LIO，仍有异常位移停车保护。试验模式限 5–15°。'),
        'status': ([], '查询当前动作进度或上次结果。'),
        'check_rotation': ([], '只读检查实发权限、底盘占用和旋转反馈；不切换模式或发送运动指令。'),
        'check_lio': ([], '只读检查两路 LIO 收帧、位姿有效性和使能服务可见性；不启动 LIO 或运动。'),
        'enable_lio': (['confirm'], '等待原厂 LIO 服务就绪后请求一次，不运动。用 check_lio 核实进度和位姿。'),
        'stand_down': (['confirm'], '普通或导航平地站稳后确认趴下，无需先 prepare，不受 Driver 电量门槛限制，等待低姿态反馈。'),
        'stop_move': ([], '仅停车或取消后续步骤，不改变姿态。已发送的起身或趴下命令无法撤回。'),
    }, {
        'x_m': {'type': 'number', 'minimum': -3, 'maximum': 3, 'description': '前正后负（米）'},
        'angle_deg': {'type': 'number', 'minimum': -360, 'maximum': 360, 'description': '左正右负（度）'},
        'speed': {'type': 'string', 'enum': list(SPEEDS), 'default': 'normal', 'description': '完整模式转向 slow/normal/fast 分别为 0.25/0.30/0.40 rad/s，试验模式另有限速。'},
        'confirm': {'type': 'boolean', 'description': '确认本次操作。运动前须清空现场；enable_lio 仅请求启动定位。'},
    })
    if allow_move_rotate:
        schema['properties']['yaw_deg'] = {
            'type': 'number', 'minimum': -90, 'maximum': 90, 'default': 0,
            'description': '0 仅直行；非零时先走 0.1–1 m，停稳后相对当时朝向转 10–90°，左正右负。转向有额外位移，不保证最终位置。'}
        schema['x-action-params']['move'] = {
            'params': ['x_m', 'yaw_deg', 'speed', 'confirm'],
            'description': '沿初始机身 X 前后移动，可选停稳后定角转向。分段验收，不横移、不回正位置。'}
    schema.update({'x-resource': 'base', 'x-is-dangerous': True,
                   'x-completion': {'actions': ['stand_up', 'prepare', 'move', 'rotate', 'stand_down'], 'timeout': 60},
                   'x-hooks': {event: {'action': 'stop_move'} for event in
                               ('on_interrupt_motion', 'on_interrupt_all')}})
    return tool(NAME, 'actuator', '山猫 S10 Pro 相对位移与定角旋转。需静止站立、导航模式和导航平地步态；不避障。', schema)


def action_args(action, args):
    """Canvas hides inactive controls but posts their last values, including old Y fields."""
    extra = set(args) - {'action', '_tool_name', 'confirm', 'speed', 'x_m', 'y_m', 'angle_deg', 'yaw_deg'}
    if extra:
        raise ValueError(f'{action}: unexpected fields: {", ".join(sorted(extra))}')
    if action in ('stand_up', 'prepare', 'enable_lio', 'stand_down'):
        return {'confirm': args.get('confirm')}
    if action == 'move':
        # Never turn a legacy diagonal/lateral request into unintended forward travel.
        y = args.get('y_m', 0)
        if type(y) not in (int, float) or y != 0:
            raise ValueError('S10 does not support lateral motion; remove legacy y_m')
        return {k: args[k] for k in ('x_m', 'yaw_deg', 'speed', 'confirm') if k in args}
    return {k: args[k] for k in ('angle_deg', 'speed', 'confirm') if k in args}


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
    yaw = number('yaw_deg', 90)
    if yaw and (abs(x) > 1 or abs(yaw) < 10):
        raise ValueError('combined move requires |x_m| 0.1–1 and |yaw_deg| 10–90')
    return x, 0., math.radians(yaw)


def _wrap(rad):
    return math.atan2(math.sin(rad), math.cos(rad))


def _local(x, y, yaw):
    c, s = math.cos(yaw), math.sin(yaw)
    return x*c+y*s, y*c-x*s


def _stationary(velocity):
    vx, vy, wz = velocity
    return math.hypot(vx, vy) <= .03 and abs(wz) <= .05


def _near_bias(velocity, bias, tol=.008):
    vx, vy, wz = velocity
    return math.hypot(vx, vy) < .05 and math.dist((vx, vy), bias) <= tol and abs(wz) < .02


def _validate_bias(bias):
    if (not isinstance(bias, (list, tuple)) or len(bias) != 2
            or any(type(v) not in (int, float) or not -.045 <= v <= .045 for v in bias)
            or math.hypot(*bias) > .045):
        raise ValueError('INVALID_TRIAL_BIAS')


def _trial_stationary(history, bias, *, tol=.008):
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
        if not _near_bias(velocity, bias, tol):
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
    pitch_rad: float = 0.
    settle_stationary: bool = False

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


def feedback(motion, trial_bias=None, *, source=None):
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
    return _observations(nodes, True, trial_bias, source)


def _observations(nodes, require_pose, trial_bias, source=None, *, all_gaits=False):
    with nodes._motion_lock:
        imu, speed = nodes.relative_imu, nodes.relative_speed
        history = ()
        if trial_bias is not None:
            history = (tuple(nodes.lio_speed_history)[-11:] if all_gaits else tuple(nodes.relative_history))
            if all_gaits and (not history or history[-1] != speed):
                raise ValueError('NOT_STATIONARY')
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
        key, sample, first = nodes._display_pose.control_sample(source=source)
        position = (*sample.xyz[:2], sample.rpy[2])
        segment = (key, sample.frame, sample.child, first.stamp_ns)
        clocks += ((sample.stamp_ns / 1e9, sample.arrival),)
    trial_still = None
    settle_still = False
    if trial_bias is not None:
        trial_still = _trial_stationary(history, trial_bias)
        if require_pose and (trial_still or _trial_stationary(history, trial_bias, tol=SETTLE_BIAS_TOLERANCE)):
            settle_still = nodes._display_pose.stationary_pose(key, sample)
            trial_still = trial_still and settle_still
    return Feedback(yaw, velocity, clocks, position, segment, trial_still, pitch, settle_still)


class Preparation:
    """One chassis owner and one ACP result; no retries, rollback or velocity commands."""
    action = 'prepare'
    success_reason = 'navigation_ready'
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
        self.regression_at = self.regressed_stage = None
        self.stage, _, _, _ = self._observe(motion)
        if self.action == 'prepare' and self.stage == 'stand_up':
            raise ValueError('STAND_UP_REQUIRED')

    def result(self):
        stage = 'lio' if self.lio_since is not None and not self.lio_ready else self.stage
        return {'action': 'prepare', 'stage': stage, 'sent': list(self.sent),
                'regressed_stage': self.regressed_stage, 'waiting': self.waiting,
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
        # A depleted or missing battery report must not prevent lowering the
        # body or interrupt verification after the posture write.
        if self.action != 'stand_down':
            if not battery or not 0 <= now-battery[1] <= 5:
                raise ValueError('NO_FRESH_BATTERY')
            if battery[0] < MIN_SETUP_BATTERY_PERCENT:
                raise ValueError('LOW_BATTERY')
        if at is None or not 0 <= now-at <= MAX_AGE or gait is None:
            raise ValueError('STALE_FEEDBACK')
        # This S10 also reports 0 when resting. Never infer a lying posture from 0 alone.
        self.low = (state in (0, 4) and gait == 0 and height_at is not None and 0 <= now-height_at <= MAX_AGE
                    and height is not None and .02 <= height < .14)
        if state == 0 and self.waiting not in ('stand_up', 'stand_down') and not self.low:
            raise ValueError('UNKNOWN_POSTURE')
        if state not in (0, 4, 1, 17):
            raise ValueError('UNKNOWN_POSTURE')
        self.observed_settings = (mode, gait)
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
        if stage == 'stand_up':
            raise ValueError('STAND_UP_REQUIRED')
        # Mode and gait arrive on different channels. On regression freeze
        # the sequence without acknowledging or replaying a pending write.
        if self.steps.index(stage) < self.steps.index(self.stage):
            self.stable = None
            self.regressed_stage = stage
            if self.regression_at is None:
                self.regression_at = now
            if (self.lio_since is not None or now-self.regression_at >= .6
                    or (self.waiting and now-self.since >= 4)):
                raise ValueError('PREPARATION_STATE_CHANGED')
            return False
        self.regression_at = None
        if self.waiting:
            report = mode_at if self.waiting == 'mode' else at
            if stage == self.waiting or report <= self.since:
                if now-self.since >= 4:
                    raise ValueError('TIMEOUT_' + self.waiting.upper())
                return False
            self.waiting = None
        if stage in self.sent:
            raise ValueError('PREPARATION_STATE_CHANGED')
        if self.stage != stage:
            self.stage, self.stable, self.since = stage, None, now
        # The nav-only calibration history cannot exist before changing gait.
        still = sample.stationary()
        if self.bias is not None and stage in ('mode', 'gait'):
            still = _near_bias(sample.velocity, self.bias)
        if not still:
            self.stable = None
            if self.lio_since is not None or now-self.since > 5:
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
        key = 'ControlUsageMode' if stage == 'mode' else 'Gait'
        result = motion.settings.send(key, NAVIGATION[key], valid_until=expiry)
        if result.get('state') != 'sent':
            raise RuntimeError('PREPARE_SEND_FAILED')
        self.sent.append(stage)
        self.since, self.stable = time.monotonic(), None
        return False


class StandUp(Preparation):
    """First click: only a posture write. Never infer readiness for navigation."""
    action = 'stand_up'
    success_reason = 'standing_confirmed'

    def __init__(self, motion, bias):
        super().__init__(motion, bias)
        if self.stage != 'stand_up':
            self.stage = 'verify_standing'

    def result(self):
        return {'action': self.action, 'stage': self.stage, 'sent': list(self.sent),
                'waiting': self.waiting, 'next_action': 'prepare' if self.stage == 'standing' else None}

    def step(self, motion):
        now = time.monotonic()
        if now >= self.deadline or now-self.last_tick > .5:
            raise ValueError('TIMEOUT_STAND_UP')
        self.last_tick = now
        stage, sample, at, _ = self._observe(motion)
        if not self.fresh:
            return False
        if self.waiting and now-self.since >= 8:
            raise ValueError('TIMEOUT_STAND_UP')
        if stage != 'stand_up':
            if at <= self.since:
                return False
            if self.stage != 'verify_standing':
                self.stage, self.stable = 'verify_standing', None
            # Wait for continuous standing feedback, independent of transient
            # navigation mode/gait changes reported while rising. Navigation
            # history is not populated yet in the ordinary flat gait.
            quiet = sample.stationary()
            if self.bias is not None and stage in ('mode', 'gait'):
                quiet = _near_bias(sample.velocity, self.bias)
            if not quiet:
                self.stable = None
                return False
            if self.stable is None:
                self.stable = at
            if at-self.stable < .5:
                return False
            self.stage, self.waiting = 'standing', None
            return True
        if self.waiting or self.stage != 'stand_up':
            self.stable = None
            if not self.waiting:
                raise ValueError('PREPARATION_STATE_CHANGED')
            return False
        if not self.low:
            raise ValueError('UNKNOWN_POSTURE')
        if not sample.stationary():
            self.stable = None
            return False
        if self.stable is None:
            self.stable = at
        if at-self.stable < .4:
            return False
        expiry = min(now+.1, *(arrival+MAX_AGE for _, arrival in sample.clocks))
        self.waiting, self.since, self.stable = self.action, now, None
        result = motion.native.send(0x00100001, 0x00200002, {'MotionParam': 1}, valid_until=expiry)
        if result.get('state') != 'sent':
            raise RuntimeError('STAND_UP_SEND_FAILED')
        self.sent.append(self.action)
        self.since = time.monotonic()
        return False


class StandDown(Preparation):
    """Lower from a stationary flat stance without changing mode or gait."""
    action = 'stand_down'
    success_reason = 'resting_confirmed'

    def __init__(self, motion, bias):
        super().__init__(motion, bias)
        self.deadline = self.since + 15.
        if self.low:
            self.stage = 'verify_rest'
        elif self.stage == 'stand_up':
            raise ValueError('NOT_STANDING')
        else:
            self.initial_settings = self.observed_settings
            mode, gait = self.initial_settings
            if mode not in (MODES['normal'], MODES['navigation']) or gait not in (
                    GAITS['basic_flat'], GAITS['navigation_flat']):
                raise ValueError('UNSUPPORTED_LOWERING_STANCE')
            self.prepared = self.stage == 'ready'
            self.stage = 'stand_down'
            self._require_still(motion)

    def _require_still(self, motion):
        if self.prepared:
            # Retain the existing pose guard for a navigation-ready base.
            sample = feedback(motion, self.bias)
        else:
            # Ordinary gait has no navigation history or guaranteed LIO. Use
            # the all-gait MotionInfo window, not an automatic mode change.
            sample = _observations(motion.nodes, False, self.bias, all_gaits=True)
        if not sample.stationary() or any(not 0 <= time.monotonic()-at <= MAX_AGE for _, at in sample.clocks):
            raise ValueError('NOT_STATIONARY')
        return sample

    def result(self):
        return {'action': self.action, 'stage': self.stage, 'sent': list(self.sent)}

    def step(self, motion):
        now = time.monotonic()
        if now >= self.deadline or now-self.last_tick > .5:
            raise ValueError('TIMEOUT_STAND_DOWN')
        self.last_tick = now
        stage, sample, at, _ = self._observe(motion)
        if not self.fresh:
            return False
        if self.stage == 'verify_rest':
            if not self.low or not sample.stationary() or at <= self.since:
                self.stable = None
                return False
            if self.stable is None:
                self.stable = now
            if now-self.stable < .4:
                return False
            self.waiting = None
            self.stage = 'resting'
            return True
        if stage == 'stand_up' or self.observed_settings != self.initial_settings:
            raise ValueError('PREPARATION_STATE_CHANGED')
        obs = self._require_still(motion)
        if self.stable is None:
            self.stable = now
        if now-self.stable < .4:
            return False
        expiry = min(now+.1, *(arrival+MAX_AGE for _, arrival in obs.clocks))
        self.waiting, self.since = self.action, now
        result = motion.native.send(0x00100001, 0x00200002, {'MotionParam': 4}, valid_until=expiry)
        if result.get('state') != 'sent':
            raise RuntimeError('STAND_DOWN_SEND_FAILED')
        self.sent.append(self.action)
        self.stage, self.stable, self.since = 'verify_rest', None, time.monotonic()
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
        self.reverse_disagreements = 0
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

    def check(self, sample, previous, now, turn, heading, *, forward_step=0.):
        if not self.demand:
            return
        stamp, arrival = sample.clocks[0]
        if self.reverse >= 2 and (stamp <= previous.clocks[0][0]
                                  or sample.velocity[0]-self.offset <= self.deadband):
            # No fresh forward recovery on the very next tick: fail closed.
            raise ValueError('MOTION_REVERSED')
        if stamp > previous.clocks[0][0] and arrival > self.since:
            prior = self.measured
            self.measured = sample.velocity[self.axis] - self.offset
            along = math.copysign(1., self.demand) * self.measured
            self.reverse = self.reverse + 1 if along < -self.deadband else 0
            self.forward = self.forward + 1 if along > self.deadband else 0
            if self.reverse >= 2:
                # One conflicting weak pair during established forward travel.
                # Require fresh positive body-X progress *between* those reports;
                # neither old displacement nor repeated LIO can excuse reversal.
                conflict = (self.axis == 0 and self.demand > 0 and self.observed
                            and self.reverse == 2 and not self.reverse_disagreements
                            and prior is not None and min(prior, self.measured) >= -.04
                            and self.since < previous.clocks[2][1] < sample.clocks[2][1]
                            and 0 < sample.clocks[2][0]-previous.clocks[2][0] <= .16
                            and 0 < arrival-previous.clocks[0][1] <= .15
                            and now-min(arrival, sample.clocks[2][1]) <= .1
                            and .005 <= forward_step <= .035)
                if not conflict:
                    raise ValueError('MOTION_REVERSED')
                self.reverse_disagreements += 1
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
                'reverse_disagreements': self.reverse_disagreements,
                'turn_pulse_pairs': self.pulse_pairs}


class TurnEvidence:
    """A rate report is not proof that the base changed heading.

    Use actual signed, unwrapped progress on both clocks. A delayed LIO sample
    may confirm a previous IMU step, but a repeated pose cannot refresh it.
    """
    def __init__(self, sign):
        self.sign = sign
        self.confirmed_at = self.last_progress_at = self.last_pair = None
        self.progress = self.high_water = 0.
        self.state = 'waiting'

    def observe(self, sample, turn, heading, response, now):
        if response.since is None:
            return
        pair = sample.clocks[1:3]
        self.progress = min(self.sign*turn, self.sign*heading)
        fresh = all(at > response.since for _, at in pair) and (
            self.last_pair is None or all(t > old[0] for (t, _), old in zip(pair, self.last_pair)))
        if (fresh and response.observed and not response.reverse
                and self.progress >= self.high_water+TURN_PROGRESS):
            self.last_pair = pair
            self.high_water = self.progress
            self.last_progress_at = now
            if self.confirmed_at is None:
                self.confirmed_at = now
        if response.reverse:
            self.state = 'opposite_pulse'
        elif self.confirmed_at is None:
            self.state = 'rate_only' if response.observed else 'waiting'
        elif now-self.last_progress_at > TURN_PAUSE_S or self.progress < TURN_PROGRESS:
            self.state = 'paused'
        else:
            self.state = 'turning'


class YawRatePlan:
    """Fixed full-mode yaw setpoint; restricted trials keep the commissioning ramp."""
    def __init__(self, angle, limit, trial):
        self.sign = math.copysign(1., angle)
        self.limit = min(limit, TEST_YAW_RATE) if trial else limit
        self.trial = trial
        self.phase = 'start'
        self.peak = self.closing = self.request = 0.
        self.braking = False
        self.launch_vx = None
        self.evidence = TurnEvidence(self.sign)
        self.launch_rate = None
        self.nominal_s = None if trial else abs(angle)/self.limit
        self.drive_budget_s = None if trial else min(TIMEOUT, 2.5*self.nominal_s + RESPONSE_TIMEOUT)
        self.coast_s = None
        self.coast_rejected = False
        self.started_at = None

    def fixed_rate(self, now):
        if self.started_at is None:
            self.started_at = now
            self.launch_rate = self.limit
        self.phase = 'cruise' if self.evidence.confirmed_at is not None else 'launch'
        self.peak = self.limit
        return self.sign*self.limit

    def stop_margin(self, sample, previous, now, turn, heading):
        # Estimate a first-order coast time from the initial velocity rise:
        # tau = dt * (setpoint - rate) / delta_rate. This is a bounded
        # prediction only; never substitute it for either measured heading.
        if self.started_at is None:
            return ANGLE_AIM
        rate = self.sign*sample.velocity[2]
        prior = self.sign*previous.velocity[2]
        dt = sample.clocks[0][0]-previous.clocks[0][0]
        if (self.coast_s is None and 0 < dt <= MAX_AGE and now-self.started_at <= TURN_LAUNCH_S
                and sample.clocks[0][1] > self.started_at and rate >= .02):
            if rate >= self.limit*.95:
                self.coast_s = 0.
            elif prior > 0 and rate-prior >= .01:
                self.coast_s = min(TURN_MAX_COAST_S, dt*(self.limit-rate)/(rate-prior))
        # A small initial rate increment can imply a very long time constant
        # on a pulsed gait. Cross-check the integrated step response against
        # BOTH measured angles, allowing for their different arrival times.
        # Keep the original estimate for the settling budget and diagnostics.
        elapsed = now-self.started_at
        if (not self.coast_rejected and self.coast_s is not None and self.coast_s > .1
                and .3 <= elapsed <= TURN_LAUNCH_S and self.evidence.state == 'turning'
                and all(t > old[0] and now-at <= .15
                        for (t, at), old in zip(sample.clocks, previous.clocks))):
            expected = self.limit*(elapsed + self.coast_s*math.expm1(-elapsed/self.coast_s))
            if min(self.sign*turn, self.sign*heading) > expected + math.radians(1.5):
                self.coast_rejected = True
        age = now-sample.clocks[1][1]
        coast = .1 if self.coast_rejected or self.coast_s is None else self.coast_s
        # For a first-order response the residual travel is v*tau plus
        # outstanding demand during sensor delay. Avoid counting that delay
        # twice when the velocity sample is newer than the IMU sample.
        age = min(age, now-sample.clocks[0][1], now-self.started_at)
        lead = min(self.limit, max(0., rate))*coast + self.limit*(age+TURN_STEP_S/2)
        return max(ANGLE_AIM, lead)

    def trial_rate(self, *, remaining, dt, latency, closing, confirmed, caution):
        cap = _zone_cap(remaining, ANGULAR_SLOW_ZONE, self.limit)
        if caution or not confirmed:
            self.phase = 'caution'
            cap = min(cap, TURN_CAUTION_CAP)
        else:
            self.phase = 'cruise'
        # Limit v so v*latency + v²/(2*b) fits in the projected angle.
        # Retain closing speed across brief quiet intervals between footfalls.
        self.closing = max(closing, self.closing-ANGULAR_BRAKE*dt)
        space = max(.5*remaining, remaining-self.closing*latency)
        lag = ANGULAR_BRAKE*latency
        safe_rate = math.sqrt(lag*lag + 2*ANGULAR_BRAKE*space)-lag
        desired = min(cap, safe_rate, 1.4*space)
        desired = min(desired, self.request + .25*min(dt, .1))
        # Never accelerate back out of the terminal zone on a quiet step.
        if confirmed and remaining <= ANGULAR_SLOW_ZONE:
            self.braking = True
        if self.braking and self.request:
            desired = min(desired, self.request)
        if self.phase == 'cruise' and (self.braking or desired < self.request-1e-6):
            self.phase = 'brake'
        self.request = desired
        self.peak = max(self.peak, desired)
        return self.sign*desired


class RelativeController:
    """One bounded move. Angles are accumulated, not reduced to the shortest arc."""
    def __init__(self, goal, sample, now, *, rotation_test_only=False, trial_bias=None,
                 speed='normal', allow_trim=False):
        self.x, lateral, self.angle = goal
        if lateral != 0 or (self.x and self.angle):
            raise ValueError('UNSUPPORTED_MOTION_AXES')
        self.trial_bias = trial_bias
        self.speed = speed
        self.max_linear, yaw_limit = SPEEDS[speed]
        if rotation_test_only and speed == 'slow':
            yaw_limit = .18  # do not increase the restricted commissioning tier
        self.yaw_plan = YawRatePlan(self.angle, yaw_limit, rotation_test_only) if self.angle else None
        self.allow_trim = allow_trim and not rotation_test_only and not self.angle
        self.require_turn_ready = False
        self.turn_ready_waited = False
        self.corrections = 0
        self.command = ZERO
        self.start = self.previous = self.observed_pose = sample
        self.dx = self.dy = self.turn = self.heading = self.peak_drift = 0.
        self.zero_since = None
        self.stop_x = self.stop_age_ms = self.stop_turn = None
        self.stop_trigger = self.stop_aim = self.stop_speed = None
        self.guard_zero_at = None
        self.turn_trace = deque(maxlen=24)
        self.turn_stop_aim = None
        self.turn_command_s = None
        self.turn_response_seed = False
        self.turn_drift_limit = TURN_LAUNCH_DRIFT
        self.turn_stop_xy = self.turn_stop_age_ms = None
        self.turn_coast_peak = 0.
        self.coast_radius_used = False
        self.quiet_recovery = False
        self.lagged_launch = self.counter_pulse = self.lio_waited = False
        self.launch_recheck = self.coast_recheck = False
        self.lio_problem = self.lio_wait_at = None
        self.coast_verified = False
        self.coast_spike_stamp = None
        self.reverse_lead_credit = self.reverse_credit_now = 0.
        self.reverse_plan_offset = 0.
        self.launch_wait = False
        self.quiet_since = None
        self.reverse_trace = deque(maxlen=48)
        self.reverse_braking = False
        self.reverse_peak_x = None
        self.started_at = now
        self.approach_latency = APPROACH_S
        self.approach_speed = 0.
        self.settle_wait = None
        self.settled = False
        self.motion_guard = None
        self.turn_speed_warnings = 0
        self.first_turn_speed_warning = None
        self.peak_horizontal_speed = 0.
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

    def wait_for_lio(self, now):
        # Only a previously confirmed turn at zero may miss one tick. Do not
        # renew the feedback clocks, extend a deadline or synthesize a pose.
        if (self.lio_waited or not self.coast_verified or self.guard_zero_at is not None
                or self.coast_recheck or self.command != ZERO or self.zero_since is None
                or now >= self.deadline or now-self.zero_since >= SETTLE_TIMEOUT
                or not 0 < now-self.last_tick <= .15 or not self.target_met()
                or not (self.previous.stationary() or (self.trial_bias is not None
                        and _near_bias(self.previous.velocity, self.trial_bias, SETTLE_BIAS_TOLERANCE)))):
            return False
        self.lio_waited = True
        self.lio_wait_at = now
        self.settling = None
        self.settle_wait = 'fresh_lio'
        return True

    def _lagged_launch_pair(self, sample, now, imu, lio):
        # 10 Hz LIO may be identical for two ticks. Its previous real step can
        # corroborate ONE rate pair, but cannot widen the radius or buy time.
        sign = self.yaw_plan.sign
        stamp, at = sample.clocks[2]
        return (not self.lagged_launch and not self.yaw_plan.trial and not self.response.observed
                and self.response.forward == 1 and self.yaw_plan.evidence.confirmed_at is None
                and self.command[2]*sign > 0 and now-self.response.since <= .5
                and (stamp, at) == self.previous.clocks[2] and at > self.response.since
                and now-at <= .125 and sample.position == self.previous.position
                and all(t > old[0] and now-arrival <= .10 and arrival > self.response.since
                        for (t, arrival), old in zip(sample.clocks[:2], self.previous.clocks))
                and min(sign*sample.velocity[2], sign*self.previous.velocity[2]) >= .15
                and sign*imu >= math.radians(2.) and sign*(imu-self.turn) >= TURN_PROGRESS
                and sign*lio >= TURN_PROGRESS and abs(imu-lio) <= math.radians(2.)
                and math.hypot(self.dx, self.dy) <= .015)

    def _validate(self, sample, now):
        self._validate_feedback(sample, now)
        if self.lio_wait_at is not None:
            if (now-self.lio_wait_at > .15 or any(t <= old[0] or at <= self.lio_wait_at
                    for (t, at), old in zip(sample.clocks, self.previous.clocks))):
                raise ValueError('STALE_FEEDBACK')
            self.lio_wait_at = None
        vx, vy, wz = sample.velocity
        speed = math.hypot(vx, vy)
        if self.angle:
            max_speed = .10
            max_yaw = TRIAL_YAW_GUARD if self.yaw_plan.trial else TURN_YAW_GUARD
        else:
            max_speed, max_yaw = .40, .3
        # On 020 the first clear sign of translation was a longitudinal
        # velocity change while neither heading had progressed. The raw speed
        # was still below the hard limit; don't wait for a second surge. This
        # extra veto never subtracts bias from the absolute safety limits.
        baseline = self.yaw_plan.launch_vx if self.yaw_plan else None
        delta_vx = vx-baseline if baseline is not None else 0.
        fresh_turn = (baseline is not None and self.zero_since is None and self.response.since is not None
                      and sample.clocks[0][0] > self.previous.clocks[0][0]
                      and sample.clocks[0][1] > self.response.since)
        # Preview only: an unsafe frame never advances the accepted pose.
        imu = self.turn+_wrap(sample.yaw-self.previous.yaw)
        lio = self.heading+_wrap(sample.position[2]-self.previous.position[2])
        translation_without_yaw = (fresh_turn and abs(delta_vx) >= .04 and abs(wz) < .03
                                   and max(abs(imu), abs(lio)) < math.radians(.2))
        # A genuine launch surge travels without turning: the body has
        # displaced while both headings stay nearly still. Speed alone is
        # normal for a turning chassis, so also require a 3 cm displacement
        # before treating it as a surge. Never arm it before the first command.
        launch_surge = (fresh_turn and self.yaw_plan.evidence.confirmed_at is None
                        and speed >= .09 and abs(delta_vx) >= .09
                        and (self.yaw_plan.trial or math.dist(sample.position[:2], self.start.position[:2]) >= .03)
                        and min(self.yaw_plan.sign*imu, self.yaw_plan.sign*lio) < TURN_PROGRESS)
        # Only established, currently progressing turns may treat the old
        # 0.10 m/s threshold as advisory. Keep an independent hard ceiling.
        progressing = (self.angle and self.zero_since is None and self.guard_zero_at is None
                       and self.yaw_plan.evidence.state == 'turning'
                       and now-self.yaw_plan.evidence.last_progress_at <= TURN_PAUSE_S
                       and min(self.yaw_plan.sign*imu, self.yaw_plan.sign*lio) >= TURN_PROGRESS
                       and min(self.yaw_plan.sign*imu, self.yaw_plan.sign*lio)
                       >= self.yaw_plan.evidence.high_water-TURN_PROGRESS)
        # The first dual-heading confirmation can be on the very frame that
        # carries a weight-transfer pulse. Require prior velocity confirmation,
        # fresh signed advances on both sensors and a small launch displacement.
        # step() still validates jumps, radius and actual evidence before drive.
        confirming = paired_launch = False
        if (fresh_turn and not self.yaw_plan.trial and self.guard_zero_at is None
                and self.yaw_plan.evidence.confirmed_at is None and not self.response.reverse
                and all(t > old[0] and at > self.response.since and now-at <= .10
                        for (t, at), old in zip(sample.clocks, self.previous.clocks))):
            sign = self.yaw_plan.sign
            radius = math.dist(sample.position[:2], self.start.position[:2])
            if (sign*imu >= math.radians(1.) and sign*lio >= TURN_PROGRESS
                    and min(sign*(imu-self.turn), sign*(lio-self.heading)) >= TURN_PROGRESS):
                confirming = (self.response.observed and sign*wz >= .08
                              and sign*lio >= math.radians(1.) and radius <= .035)
                # The current rate will complete the first consecutive pair.
                # This narrower path never accepts an isolated yaw pulse.
                paired_launch = (not self.response.observed and self.response.forward == 1
                                 and sign*wz >= .15 and radius <= .015)
        lagged = fresh_turn and max_speed < speed <= .11 and self._lagged_launch_pair(sample, now, imu, lio)
        recheck_failed = False
        if self.launch_recheck:
            sign = self.yaw_plan.sign
            recheck_failed = not (now-self.last_tick <= .15
                                  and all(t > old[0] and now-at <= .125
                                          for (t, at), old in zip(sample.clocks, self.previous.clocks))
                                  and sign*(lio-self.heading) >= TURN_PROGRESS
                                  and sign*imu >= math.radians(2.) and sign*wz >= -.05)
            self.launch_recheck = False
        if self.coast_recheck:
            recheck_failed = not (now-self.last_tick <= .15
                                  and all(t > old[0] and now-at <= .125
                                          for (t, at), old in zip(sample.clocks, self.previous.clocks))
                                  and speed <= .10 and abs(wz) <= .15
                                  and max(abs(self.angle-imu), abs(self.angle-lio)) <= ANGLE_TOLERANCE)
            self.coast_recheck = False
        coast = counter = False
        if (self.coast_verified and self.command == ZERO and self.guard_zero_at is None
                and now-self.zero_since <= TURN_COAST_WINDOW
                and all(at > self.zero_since for _, at in sample.clocks)
                and max(abs(self.angle-imu), abs(self.angle-lio)) <= ANGLE_TOLERANCE):
            xy = _local(sample.position[0]-self.start.position[0], sample.position[1]-self.start.position[1],
                        self.start.position[2])
            peak = max(self.turn_coast_peak, math.dist(xy, self.turn_stop_xy))
            coast = abs(wz) <= .30 and peak <= TURN_ZERO_TRAVEL
            # 020: isolated opposite-rate pulse after zero. Not an increase
            # to the normal 0.18 m/s band or the active radial guard.
            counter = (not self.counter_pulse and .10 < speed <= .11 and peak <= .085
                       and -.42 <= wz*self.yaw_plan.sign < -.30 and self._heading_in_tolerance()
                       and abs(self.previous.velocity[2]) <= .10 and math.hypot(*self.previous.velocity[:2]) <= .10
                       and math.dist(xy, (self.dx, self.dy)) <= .02
                       and max(abs(self.turn-imu), abs(self.heading-lio)) <= math.radians(1.)
                       and all(t > old[0] and now-at <= .10
                               for (t, at), old in zip(sample.clocks, self.previous.clocks)))
        effective_speed_limit = max_speed
        if progressing:
            effective_speed_limit = .25
        elif confirming:
            effective_speed_limit = .15
        elif paired_launch or lagged or counter:
            effective_speed_limit = .11
        elif coast:
            effective_speed_limit = TURN_SETTLE_SPEED
        if lagged:
            self.lagged_launch = self.launch_recheck = True
        if counter:
            self.counter_pulse = self.coast_recheck = True
        if (coast or counter) and max_speed < speed <= effective_speed_limit:
            self.coast_spike_stamp = sample.clocks[0][0]
        if self.angle and sample.clocks[0][0] > self.previous.clocks[0][0]:
            self.peak_horizontal_speed = max(self.peak_horizontal_speed, speed)
            if not recheck_failed and max_speed < speed <= effective_speed_limit:
                self.turn_speed_warnings += 1
                if self.first_turn_speed_warning is None:
                    self.first_turn_speed_warning = self._turn_event(sample, now, imu, lio)
        if recheck_failed or speed > effective_speed_limit or abs(wz) > max_yaw or translation_without_yaw or launch_surge:
            self.motion_guard = {
                'recheck_failed': recheck_failed,
                'translation_without_yaw': translation_without_yaw, 'delta_vx_m_s': delta_vx,
                'launch_surge': launch_surge, 'frame_imu_deg': math.degrees(imu),
                'frame_lio_deg': math.degrees(lio), 'prior_yaw_command_rad_s': self.command[2],
                'vx_m_s': vx, 'vy_m_s': vy, 'speed_m_s': speed,
                'max_speed_m_s': effective_speed_limit, 'turn_progressing': bool(progressing),
                'wz_rad_s': wz, 'max_abs_wz_rad_s': max_yaw,
                'speed_exceeded': speed > effective_speed_limit, 'yaw_rate_exceeded': abs(wz) > max_yaw,
                'velocity_age_ms': round((now-sample.clocks[0][1])*1000, 1),
                'elapsed_ms': round((now-self.started_at)*1000),
            }
            if self.angle:
                self.motion_guard['frame'] = self._turn_event(sample, now, imu, lio)
            raise ValueError('UNEXPECTED_MOTION')

    def _turn_event(self, sample, now, imu, lio):
        # A preview only. Do not advance pose, clocks or the progress watchdog.
        x, y, _ = sample.position
        x0, y0, yaw0 = self.start.position
        return {'elapsed_ms': (now-self.started_at)*1000,
                'prior_yaw_command_rad_s': self.command[2], 'velocity': tuple(sample.velocity),
                'imu_deg': math.degrees(imu), 'lio_deg': math.degrees(lio),
                'xy_m': _local(x-x0, y-y0, yaw0),
                'age_ms': tuple((now-at)*1000 for _, at in sample.clocks),
                'source_elapsed_ms': tuple((ts-origin[0])*1000 for (ts, _), origin in
                                           zip(sample.clocks, self.start.clocks))}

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

    def _mark_turn_zero(self, now):
        # Last validated pose, never the speed-rejected frame. Preserve the
        # first zero even if a velocity fault occurs during ordinary settling.
        if self.turn_stop_xy is None:
            self.stop_turn = self.turn
            if self.yaw_plan.started_at is not None:
                self.turn_command_s = now-self.yaw_plan.started_at
            self.turn_stop_xy = (self.dx, self.dy)
            self.turn_stop_age_ms = round((now-self.previous.clocks[2][1])*1000, 1)

    def guard_stopped(self, now):
        # Called only after a successful zero write. This fault is terminal.
        self.guard_zero_at = now
        self.command = ZERO
        self._mark_turn_zero(now)

    def observe_guard_stop(self, sample, now):
        """Read-only coast measurement. Never infer completion or restart a turn."""
        if self.guard_zero_at is None or not 0 <= now-max(self.last_tick, self.guard_zero_at) <= .35:
            raise ValueError('CONTROL_GAP')
        self._validate_feedback(sample, now)
        self._observe_pose(sample, now-self.last_tick)
        self._trace_turn(sample, now)
        self.previous, self.last_tick = sample, now
        return now-self.guard_zero_at >= TURN_GUARD_OBSERVE or now >= self.deadline

    def _confirmed_drift_limit(self):
        # A turning chassis walks an arc; displacement grows with target angle.
        # Keep the strict 40 cm bound up to 20° and only scale beyond it.
        # This is a workspace guard, not a precision target.
        angle = abs(self.angle)
        if angle <= TURN_DRIFT_SWITCH:
            return MAX_TURN_DRIFT
        return MAX_TURN_DRIFT + TURN_DRIFT_PER_RAD*(angle-TURN_DRIFT_SWITCH)

    def target_met(self):
        # Accuracy only. This is not proof of a successful stop.
        if self.angle:
            return self._heading_in_tolerance()
        return math.hypot(self.x-self.dx, self.dy) <= POSITION_TOLERANCE

    def _heading_in_tolerance(self):
        return max(abs(self.angle-self.turn), abs(self.angle-self.heading)) <= ANGLE_TOLERANCE

    def result(self):
        diagnostics = {'motion_guard': self.motion_guard.copy()} if self.motion_guard else {}
        source = self.start.segment[0]
        if self.zero_since is not None and not self.settled:
            diagnostics['settle_wait'] = self.settle_wait
            diagnostics['last_velocity'] = self.previous.velocity
        if not self.angle:
            diagnostics.update(stop_trigger=self.stop_trigger, stop_aim_m=self.stop_aim,
                               stop_approach_m_s=self.stop_speed,
                               stop_x_m=self.stop_x, stop_pose_age_ms=self.stop_age_ms,
                               coast_x_m=None if self.stop_x is None else self.dx-self.stop_x)
            if self.x < 0:
                diagnostics.update(reverse_trace=list(self.reverse_trace),
                                   reverse_lead_credit_m=self.reverse_lead_credit,
                                   reverse_stop_credit_m=self.reverse_credit_now,
                                   reverse_plan_offset_m=self.reverse_plan_offset,
                                   peak_reverse_x_m=self.reverse_peak_x,
                                   rebound_m=None if self.reverse_peak_x is None else self.dx-self.reverse_peak_x)
        else:
            if self.turn_stop_xy is not None:
                x, y = self.turn_stop_xy
                diagnostics.update(turn_stop_xy_m=[x, y], turn_stop_pose_age_ms=self.turn_stop_age_ms,
                                   turn_coast_xy_m=[self.dx-x, self.dy-y],
                                   turn_coast_peak_m=self.turn_coast_peak)
            evidence = self.yaw_plan.evidence
            diagnostics.update(lagged_launch=self.lagged_launch, counter_pulse=self.counter_pulse,
                               lio_waited=self.lio_waited, coast_spike_observed=self.coast_spike_stamp is not None,
                               turn_speed_warnings=self.turn_speed_warnings,
                               first_turn_speed_warning=(self.first_turn_speed_warning.copy()
                                                         if self.first_turn_speed_warning else None),
                               peak_horizontal_speed_m_s=self.peak_horizontal_speed,
                               turn_evidence=evidence.state,
                               nominal_turn_s=self.yaw_plan.nominal_s,
                               estimated_coast_s=self.yaw_plan.coast_s,
                               coast_estimate_rejected=self.yaw_plan.coast_rejected,
                               turn_command_s=self.turn_command_s,
                               turn_drive_budget_s=self.yaw_plan.drive_budget_s,
                               launch_yaw_rate_rad_s=(None if self.yaw_plan.launch_rate is None else
                                                      self.yaw_plan.sign*self.yaw_plan.launch_rate),
                               confirmed_progress_deg=math.degrees(evidence.high_water),
                               turn_confirmed_after_zero=(self.zero_since is not None and
                                                          evidence.confirmed_at is not None and
                                                          evidence.confirmed_at > self.zero_since),
                               turn_confirmed_ms=(None if evidence.confirmed_at is None else
                                                  round((evidence.confirmed_at-self.started_at)*1000)),
                               turn_displacement_m=math.hypot(self.dx, self.dy),
                               turn_drift_limit_m=self.turn_drift_limit,
                               coast_radius_used=self.coast_radius_used,
                               heading_target_met=(self._heading_in_tolerance()
                                                   if self.settle_wait == 'final_check' and evidence.confirmed_at is not None
                                                   else None),
                               stop_angle_deg=None if self.stop_turn is None else math.degrees(self.stop_turn),
                               coast_angle_deg=None if self.stop_turn is None else math.degrees(self.turn-self.stop_turn),
                               turn_trace=list(self.turn_trace), turn_phase=self.yaw_plan.phase,
                               peak_yaw_command_rad_s=self.yaw_plan.peak,
                               stop_aim_deg=self.turn_stop_aim)
        stage = 'settled' if self.settled else 'settling' if self.zero_since is not None else 'tracking'
        if self.guard_zero_at is not None:
            stage = 'guard_stop'
            diagnostics['guard_observed_ms'] = max(0, round((self.last_tick-self.guard_zero_at)*1000))
        return {**diagnostics, 'action': 'rotate' if self.angle else 'move', 'target_met': self.target_met(),
                'requested': {'x_m': None if self.angle else self.x, 'angle_deg': math.degrees(self.angle),
                              'speed': self.speed},
                'actual': {'x_m': self.dx, 'y_m': self.dy, 'angle_deg': math.degrees(self.turn),
                           'lio_yaw_deg': math.degrees(self.heading)},
                # A top-level 'error' is a refusal to some MCP consumers.
                'target_error': {'position_m': None if self.angle else math.hypot(self.x-self.dx, self.dy),
                                 'angle_deg': math.degrees(self.angle-self.turn),
                                 'lio_angle_deg': math.degrees(self.angle-self.heading)},
                'motion_response': self.response.result(), 'launch_waited': self.launch_wait,
                'quiet_recovery': self.quiet_recovery, 'lio_problem': self.lio_problem,
                'stage': stage, 'settled': self.settled, 'corrections': self.corrections, 'speed': self.speed,
                'feedback': 'imu' if self.angle else source, 'pose_source': source,
                'x_m': self.x, 'actual_x_m': self.dx, 'actual_y_m': self.dy,
                # Keep the legacy numeric field for clients that display it.
                # On turns it is displacement only, never a target error.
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
        # A radial guard may terminate before `previous` advances. Report the
        # same measured pose as the terminal result, never a failed jump check.
        self.observed_pose = sample
        if self.angle:
            if self.turn_stop_xy is not None:
                self.turn_coast_peak = max(self.turn_coast_peak,
                                           math.dist(self.turn_stop_xy, (self.dx, self.dy)))
            self.peak_drift = max(self.peak_drift, math.hypot(self.dx, self.dy))
            if self.peak_drift > self.turn_drift_limit:
                if self.guard_zero_at is not None:
                    # Keep observing a fault without ever converting it to success.
                    self.motion_guard['drift_exceeded_after_zero'] = True
                elif (self.coast_verified and self.command == ZERO and self.zero_since is not None
                      and abs(self.angle) >= math.radians(45)
                      and abs(self.angle-self.stop_turn) <= ANGLE_TOLERANCE
                      and self._heading_in_tolerance()
                      and self.peak_drift <= self.turn_drift_limit + TURN_ZERO_RADIUS
                      and self.turn_coast_peak <= TURN_ZERO_TRAVEL
                      and (self.coast_radius_used or self.last_tick+dt-self.zero_since <= 1.)):
                    # Zero is latched. Keep ownership and require normal physical
                    # settling. Neither the active drive radius nor trim changes.
                    self.coast_radius_used = True
                else:
                    raise ValueError('ROTATION_DRIFT')
        elif abs(self.dy) > POSITION_TOLERANCE:
            raise ValueError('LATERAL_DRIFT')
        if abs(self.heading-self.turn) > .15 or (not self.angle and abs(self.heading) > .25):
            raise ValueError('HEADING_DRIFT')

    def _approach_aim(self, sample, now, previous):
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
        lead = self.approach_speed*self.approach_latency
        if self.zero_since is not None:
            return aim  # preserve diagnostics at the first zero
        self.reverse_credit_now = 0.
        if (self.x < 0 and not self.corrections
                and self.response.observed and abs(sample.velocity[0]) <= .06):
            # Discount only the low-speed gait allowance, not pose age.
            # Taper to zero compensation above 5 cm/s; preserve fast braking.
            credit = REVERSE_REBOUND_ALLOWANCE * min(1., max(0., (.07-self.approach_speed)/.02))
            if (self.reverse_braking and self.approach_speed <= .06 and sample.velocity[0] < 0
                    and now-min(arrival, sample.clocks[0][1]) <= .15):
                # Keep ≥1 cm and the full pose-age term. The offset is applied
                # to the planning envelope only, never to the acceptance error.
                floor = max(.01, self.approach_speed*(now-arrival))
                self.reverse_credit_now = min(credit, max(0., max(lead, aim)-floor))
                return min(tolerance, max(lead, aim)-self.reverse_credit_now)
            lead -= min(credit, self.approach_speed*APPROACH_S)
        elif (self.x < 0 and not self.corrections and self.reverse_braking
              and self.response.observed and -.030001 <= self.command[0] < 0
              and -.105 < sample.velocity[0] < -.06 and self.approach_speed < .10
              and sample.clocks[0][0] > previous.clocks[0][0] and stamp > previous.clocks[2][0]
              and now-min(arrival, sample.clocks[0][1]) <= .10):
            slowing = sample.velocity[0]-previous.velocity[0]
            if sample.velocity[0] > -.10 and slowing >= .005:
                allowance = REVERSE_REBOUND_ALLOWANCE
            elif (self.trial_bias is not None and -.09 <= sample.velocity[0]-self.trial_bias[0] < 0
                  and slowing >= .003 and previous.velocity[0] < -.10
                  and self.dx < _local(previous.position[0]-self.start.position[0],
                                       previous.position[1]-self.start.position[1], self.start.position[2])[0]):
                # 020: raw -0.1003 was -0.0884 m/s after standing bias.
                # Require independent rearward travel and retain half the lead credit.
                allowance = REVERSE_REBOUND_ALLOWANCE/2
            else:
                allowance = 0.
            # Moving a virtual reverse target 2 cm farther is equivalent to
            # subtracting 2 cm from the braking lead. Never move the actual
            # target, consume the pose-age term, or stack with low-speed credit.
            credit = min(allowance, self.approach_speed*APPROACH_S)
            self.reverse_credit_now = min(credit, max(0., lead-aim))
            self.reverse_lead_credit = max(self.reverse_lead_credit, self.reverse_credit_now)
            lead -= credit
        return min(tolerance, max(aim, lead))

    def _check_short_turn_response(self, sample, now):
        # A short command may end before two velocity reports arrive. Keep
        # checking the ORIGINAL demand, never drive or promote the drift limit.
        plan = self.yaw_plan
        if (plan is None or plan.trial or abs(self.angle) > SHORT_TURN_MAX
                or plan.evidence.confirmed_at is not None or self.response.since is None
                or now-self.zero_since > MAX_AGE+TURN_STEP_S
                or now >= self.response.deadline):
            return
        # Require aligned evidence that motion began during the command.
        # A turn starting entirely after zero cannot count as our response.
        self._seed_turn_response(sample)
        if not self.turn_response_seed:
            return
        self.response.check(sample, self.previous, now, self.turn, self.heading)
        plan.evidence.observe(sample, self.turn, self.heading, self.response, now)

    def _check_lagging_coast_pose(self, sample, now):
        # IMU can reach the stop point before the next 10 Hz LIO frame.
        # The new sample must already have passed the original 5 cm guard.
        plan = self.yaw_plan
        if (not plan or plan.trial or self.coast_verified or abs(self.angle) > SHORT_TURN_MAX
                or self.turn_drift_limit != TURN_LAUNCH_DRIFT or self.command != ZERO
                or plan.evidence.state != 'turning' or plan.evidence.confirmed_at > self.zero_since
                or now-self.zero_since > MAX_AGE or self.stop_turn*plan.sign < TURN_DRIFT_CONFIRM):
            return
        if (all(at > self.zero_since for _, at in sample.clocks[1:])
                and min(self.turn*plan.sign, self.heading*plan.sign) >= TURN_DRIFT_CONFIRM
                and self._heading_in_tolerance()):
            self.turn_drift_limit = SHORT_COAST_RADIUS
            self.coast_verified = True

    def _seed_turn_response(self, sample):
        sign = self.yaw_plan.sign
        if (all(self.response.since < at <= self.zero_since for _, at in sample.clocks)
                and sign*sample.velocity[2] >= .02
                and min(sign*self.turn, sign*self.heading) >= math.radians(.2)):
            self.turn_response_seed = True

    def _settle(self, sample, now):
        # Latch zero: a single noisy report must not restart a stopped chassis.
        if self.zero_since is None:
            self.zero_since = now
            self.settle_wait = 'post_zero_feedback'
            if self.angle:
                self._mark_turn_zero(now)
                self.coast_verified = (not self.yaw_plan.trial and self.turn_drift_limit >= MAX_TURN_DRIFT
                                       and self.yaw_plan.evidence.state == 'turning')
                if (self.response.since is not None and not self.yaw_plan.trial
                        and abs(self.angle) <= SHORT_TURN_MAX):
                    self._seed_turn_response(sample)
            else:
                self.stop_x = self.dx
                if self.x < 0:
                    self.reverse_peak_x = self.dx
                self.stop_age_ms = round((now-sample.clocks[-1][1])*1000, 1)
            return ZERO
        if self.x < 0:
            self.reverse_peak_x = min(self.reverse_peak_x, self.dx)
        # Only finish an already open stable window at zero. Never start a
        # new window or a correction during this bounded grace period.
        # A fixed-rate turn can take longer to coast than a ramped stop.
        # This allowance is zero-command observation only, never extra drive.
        settle_limit = SETTLE_TIMEOUT
        if self.angle and not self.yaw_plan.trial:
            settle_limit += 2*(self.yaw_plan.coast_s or 0.)
        # A calibrated standstill needs its own rolling velocity/pose history
        # before the independent 0.4 s settling window can even begin. Only
        # allow bounded zero-only recovery if already quiet and near the goal.
        if (now-self.zero_since >= settle_limit and self.settling is None
                and self.trial_bias is not None and not (self.angle and self.yaw_plan.trial)
                and self.response.observed and self.target_met()
                and _near_bias(sample.velocity, self.trial_bias, SETTLE_BIAS_TOLERANCE)):
            self.quiet_recovery = True
        if self.quiet_recovery:
            if not _near_bias(sample.velocity, self.trial_bias, SETTLE_BIAS_TOLERANCE):
                raise ValueError('SETTLE_TIMEOUT')
            settle_limit += QUIET_RECOVERY_S
        grace = now-self.zero_since >= settle_limit
        if grace and (self.settling is None or now-self.zero_since >= settle_limit+.6):
            raise ValueError('SETTLE_TIMEOUT')
        if self.coast_spike_stamp == sample.clocks[0][0]:
            self.settling = None
            self.settle_wait = 'turn_coast'
            return ZERO
        still = sample.stationary() or (sample.settle_stationary and self.trial_bias is not None
                                       and not (self.angle and self.yaw_plan.trial) and self.target_met())
        if not still or any(at <= self.zero_since for _, at in sample.clocks):
            if grace:
                raise ValueError('SETTLE_TIMEOUT')
            self.settle_wait = 'stationary_check' if not still else 'post_zero_feedback'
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
        # A quiet first half-step can precede a weight transfer after reverse.
        if self.x < 0 and now-self.zero_since < .8:
            return ZERO
        if any(min(t-t0, at-at0) < .4 for (t, at), (t0, at0) in zip(sample.clocks, anchor.clocks)):
            return ZERO
        self.settle_wait = 'final_check'
        if self.angle and not self.target_met():
            raise ValueError('FINAL_HEADING_ERROR')
        if not self.response.observed:
            raise ValueError('NO_MOTION_RESPONSE')
        # A turn has no XY target. Safety checks above are independent of
        # task accuracy; never run the translation check or trim a turn.
        if self.angle:
            if self.yaw_plan.evidence.confirmed_at is None:
                raise ValueError('TURN_RESPONSE_UNCONFIRMED')
            self.settled = True
            return None
        position_error = math.hypot(self.x-self.dx, self.dy)
        if position_error > POSITION_TOLERANCE:
            # Only trim a longitudinal shortfall. Never chase lateral error.
            if (grace or self.quiet_recovery or not self.allow_trim or self.corrections >= 2 or position_error > .07
                    or self.remaining <= POSITION_TOLERANCE):
                raise ValueError('FINAL_POSITION_ERROR')
            self.corrections += 1
            self.response = MotionResponse(False, self.trial_bias)
            self.started = False
            self.zero_since = self.settling = None
            self.stop_x = self.stop_age_ms = self.reverse_peak_x = None
            self.approach_anchor = (sample.clocks[-1][0], self.dx)
            self.approach_speed = 0.
            self.last_progress, self.best = now, self.remaining
            return ZERO
        if self.require_turn_ready and not sample.stationary():
            # The relaxed end-of-move tolerance is not permission to start
            # yaw. Hold zero within the original settle budget and keep all
            # position, freshness and stability checks active on every tick.
            self.turn_ready_waited = True
            self.settle_wait = 'turn_admission'
            return ZERO
        self.settled = True
        return None

    def _track_turn(self, dt, now):
        plan = self.yaw_plan
        vx, vy, _ = self.previous.velocity
        if plan.launch_vx is None:
            plan.launch_vx = vx
        if not plan.trial:
            # Allow intermittent steps down to 40% of nominal speed. Never
            # refresh the budget on later packets or extend the global limit.
            if plan.started_at is not None and now-plan.started_at >= plan.drive_budget_s:
                raise ValueError('TIMEOUT')
            return 0., 0., plan.fixed_rate(now)
        caution = math.hypot(vx, vy) >= .075 or self.peak_drift >= TURN_DRIFT_CAUTION
        rate = plan.trial_rate(remaining=self.remaining, dt=dt, latency=self.approach_latency,
                               closing=self.approach_speed, confirmed=plan.evidence.state == 'turning',
                               caution=caution)
        return 0., 0., rate

    def _track(self, dt, now):
        if self.angle:
            return self._track_turn(dt, now)
        # Brake against projected remaining travel. Bound the effect of one noisy
        # derivative estimate to half the remaining distance; only _settle latches zero.
        projected = max(.5*self.remaining, self.remaining-self.approach_speed*self.approach_latency)
        cap = _zone_cap(self.remaining, LINEAR_SLOW_ZONE, self.max_linear)
        if self.corrections:
            cap = min(.05, cap)
        gain = APPROACH_GAIN
        # Avoid latching a transient low command at the 6 cm boundary. On
        # 020 two short runs reached that boundary at only 0.021 m/s. Blend
        # the reverse gain *before* the latch; keep all braking/zone limits.
        if self.x < 0 and not self.corrections:
            blend = min(1., max(0., (.10-self.remaining)/.04))
            gain += (1.2-APPROACH_GAIN)*blend*blend*(3.-2.*blend)
            if self.response.observed and self.remaining <= .10:
                # The final acceleration burst also preceded a 5.5 cm miss
                # on a 50 cm run. Taper the cap for every reverse distance.
                cap = min(cap, .03 + .015*(1.-blend))
        if self.x < 0 and not self.corrections and (self.reverse_braking or self.remaining <= .06):
            # Shape all three tiers for rebound *before* the crawl stalls.
            # Keep the actual target, stop latch and a non-increasing cap.
            self.reverse_braking = True
            self.reverse_plan_offset = REVERSE_REBOUND_ALLOWANCE if self.response.observed else 0.
            projected += self.reverse_plan_offset
            u = min(1., max(0., (self.remaining+self.reverse_plan_offset-.03)/.02))
            cap = min(cap, .01 + .02*u*u*(3.-2.*u))
            if self.command[0] < 0:
                cap = min(cap, -self.command[0])
            # During a near-stationary crawl fade the existing command in
            # the last 0.3 s of the stall window. No extra ticks, no restart.
            quiet_s = now-self.last_progress
            if (self.response.observed and self.approach_speed < .015 and quiet_s > .5
                    and math.hypot(self.remaining, self.dy) <= POSITION_TOLERANCE):
                left = max(0., .8-quiet_s)
                if left > 0 and self.command[0] < 0:
                    cap = min(cap, -self.command[0]*left/min(.3, left+dt))
        vx = _profile(math.copysign(projected, self.x), self.command[0], dt, cap, gain,
                      LINEAR_ACCEL, LINEAR_BRAKE, latency=self.approach_latency,
                      distance_limit=self.remaining)
        # Small heading hold only when both sensors agree on the direction of drift.
        yaw_error = -self.heading if self.heading*self.turn > 0 and abs(self.heading) > math.radians(.5) else 0.
        rate = _profile(yaw_error, self.command[2], dt, .08, .8, ANGULAR_ACCEL, ANGULAR_BRAKE)
        return vx, 0., rate

    def _wait_for_quiet(self, sample, now):
        # Admission already required stationarity. Only debounce a small
        # post-admission fluctuation, never wait through motion or a trim.
        if (self.corrections or (self.yaw_plan and self.yaw_plan.trial)
                or now-self.started_at > 1. or math.hypot(*sample.velocity[:2]) >= .05
                or abs(sample.velocity[2]) >= .02
                or math.dist(sample.position[:2], self.start.position[:2]) > .005
                or max(abs(_wrap(sample.yaw-self.start.yaw)),
                       abs(_wrap(sample.position[2]-self.start.position[2]))) > math.radians(.5)):
            raise ValueError('NOT_STATIONARY')
        self.launch_wait = True
        if not sample.stationary():
            self.quiet_since = None
        elif self.quiet_since is None:
            self.quiet_since = now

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
            if self.launch_wait or not sample.stationary():
                self._wait_for_quiet(sample, now)
                if self.quiet_since is None or now-self.quiet_since < .2:
                    self.previous, self.last_tick = sample, now
                    return ZERO
            if any(current[0] == initial[0] for current, initial in zip(sample.clocks, self.previous.clocks)):
                return ZERO
            self.started = True
            if self.launch_wait:
                self.last_progress = now
                # Use the original admitted reference, not just the last quiet
                # observation, when integrating the first heading delta.
                self.previous = self.start
        previous_x = self.dx
        self._observe_pose(sample, dt)
        if self.angle:
            self._trace_turn(sample, now)
        elif self.x < 0:
            self.reverse_trace.append((round((now-self.started_at)*1000), round(self.command[0], 5),
                                       round(self.dx, 5), round(sample.velocity[0], 5),
                                       round(math.degrees(sample.pitch_rad), 3),
                                       round((now-sample.clocks[-1][1])*1000)))
        if self.zero_since is None:
            self.response.check(sample, self.previous, now, self.turn, self.heading,
                                forward_step=self.dx-previous_x if self.x > 0 and not self.corrections else 0.)
            if self.angle:
                evidence = self.yaw_plan.evidence
                if not self.launch_recheck:
                    evidence.observe(sample, self.turn, self.heading, self.response, now)
                # Never promote a failed launch, trial or post-zero movement.
                if (not self.yaw_plan.trial and evidence.state == 'turning'
                        and evidence.high_water >= TURN_DRIFT_CONFIRM):
                    self.turn_drift_limit = self._confirmed_drift_limit()
        else:
            self._check_short_turn_response(sample, now)
            self._check_lagging_coast_pose(sample, now)
        previous = self.previous
        self.previous, self.last_tick = sample, now
        goal, position = (self.angle, self.turn) if self.angle else (self.x, self.dx)
        self.remaining = abs(goal-position)
        passed = (goal-position)*goal <= 0
        tolerance = ANGLE_TOLERANCE if self.angle else POSITION_TOLERANCE
        if self.angle and not self.yaw_plan.trial:
            aim = (self.yaw_plan.stop_margin(sample, previous, now, self.turn, self.heading)
                   if self.zero_since is None else 0.)
        else:
            aim = self._approach_aim(sample, now, previous)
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
            if self.zero_since is None and self.angle:
                self.turn_stop_aim = math.degrees(aim)
                self.yaw_plan.phase = 'settle'
            if self.zero_since is None and not self.angle:
                self.stop_trigger = 'crossed' if passed else 'approach'
                self.stop_aim, self.stop_speed = aim, self.approach_speed
            self.command = ZERO
            return self._settle(sample, now)
        if self.angle:
            # A gyro spike, IMU-only movement or stale LIO must not buy more
            # time. The overall deadline and the rate watchdog still apply.
            self.best = min(self.best, self.remaining)
            if self.yaw_plan.evidence.last_progress_at is not None:
                self.last_progress = self.yaw_plan.evidence.last_progress_at
        elif self.remaining < self.best - (.005 if -.20 <= self.x < 0 and self.reverse_braking else .01):
            # A 5 mm new best is meaningful in the final crawl of a short
            # reverse. Repeated positions or rebound cannot renew this window.
            self.best, self.last_progress = self.remaining, now
        if (not self.angle and self.response.observed and now-self.last_progress >= .8
                and math.hypot(self.remaining, self.dy) <= POSITION_TOLERANCE
                and 0 < abs(self.command[0]) <= .03):
            # A crawl inside tolerance may be below the gait's useful speed.
            # Stop and verify the final pose, never claim success from a stall.
            self.allow_trim = False
            self.stop_trigger = 'crawl_stall'
            self.stop_aim, self.stop_speed = aim, self.approach_speed
            self.command = ZERO
            return self._settle(sample, now)
        if now-self.last_progress > 2.0:
            raise ValueError('NO_PROGRESS')
        velocity = self._track(dt, now)
        if self.response.reverse >= 2:
            velocity = (min(velocity[0], self.command[0], .03), 0., 0.)
        self.command = velocity
        self.response.track(self.command, now)
        return self.command


class MoveRotate:
    """Two independent measurement frames under one chassis lease and deadline."""
    def __init__(self, move, angle):
        if move.angle or not .1 <= abs(move.x) <= 1 or not math.radians(10) <= abs(angle) <= math.pi/2:
            raise ValueError('INVALID_MOVE_ROTATE')
        self.move, self.angle = move, angle
        self.turn = None
        self.handoff_waited = False
        self.move.allow_trim = False
        self.move.require_turn_ready = True

    @property
    def phase(self):
        return 'translate' if self.turn is None else 'rotate' if self.turn.started else 'handoff'

    def begin_turn(self, sample, now, zero_count):
        m = self.move
        if (self.turn is not None or not m.settled or not m.target_met() or not zero_count
                or m.command != ZERO or sample is not m.observed_pose):
            raise ValueError('MOVE_NOT_SETTLED')
        m._validate_feedback(sample, now)
        if m.deadline-now < abs(self.angle)/SPEEDS[m.speed][1] + SETTLE_TIMEOUT:
            raise ValueError('INSUFFICIENT_TURN_TIME')
        turn = RelativeController((0., 0., self.angle), sample, now, trial_bias=m.trial_bias, speed=m.speed)
        turn.deadline = m.deadline
        self.turn = turn
        return turn

    def check_handoff(self, sample, now):
        # A distinct tick after the zero write must still be stationary at the
        # waypoint. No automatic restart on a stale pose or external push.
        c = self.turn
        c._validate_feedback(sample, now)
        p = c.start
        x, y = self.net_xy(sample)
        if now >= c.deadline or now-c.started_at > .35:
            raise ValueError('HANDOFF_TIMEOUT')
        if (math.hypot(self.move.x-x, y) > POSITION_TOLERANCE
                or math.dist(sample.position[:2], p.position[:2]) > .01
                or max(abs(_wrap(sample.yaw-p.yaw)), abs(_wrap(sample.position[2]-p.position[2]))) > math.radians(.5)):
            raise ValueError('HANDOFF_NOT_STATIONARY')
        if not sample.stationary():
            if (c.trial_bias is None or not sample.settle_stationary
                    or not _near_bias(sample.velocity, c.trial_bias, SETTLE_BIAS_TOLERANCE)):
                raise ValueError('HANDOFF_NOT_STATIONARY')
            self.handoff_waited = True
            return False
        if any(t <= t0 or at <= c.started_at for (t, at), (t0, _) in zip(sample.clocks, p.clocks)):
            # Keep the original timestamp, pose and deadline. Never count a
            # delayed pre-zero report as authority for the first yaw write.
            self.handoff_waited = True
            return False
        return True

    def net_xy(self, sample):
        x, y, yaw = self.move.start.position
        return _local(sample.position[0]-x, sample.position[1]-y, yaw)

    def summary(self):
        m, r = self.move, self.turn
        x, y = self.net_xy((r or m).observed_pose)
        return {'action': 'move', 'combined': True, 'segment': self.phase, 'handoff_waited': self.handoff_waited,
                'turn_ready_waited': m.turn_ready_waited,
                'target_x_m': m.x, 'target_angle_deg': math.degrees(self.angle),
                'move_x_m': m.dx, 'move_y_m': m.dy, 'move_error_m': math.hypot(m.x-m.dx, m.dy),
                'move_settled': m.settled, 'turn_settled': bool(r and r.settled),
                'turn_imu_deg': math.degrees(r.turn) if r else None,
                'turn_lio_deg': math.degrees(r.heading) if r else None,
                'turn_drift_m': math.hypot(r.dx, r.dy) if r else None,
                'net_x_m': x, 'net_y_m': y,
                'net_imu_deg': math.degrees(m.turn + (r.turn if r else 0.)),
                'net_lio_deg': math.degrees(m.heading + (r.heading if r else 0.)),
                'target_met': bool(m.settled and r and r.target_met()),
                'settled': bool(m.settled and r and r.settled)}

    def result(self):
        summary = self.summary()
        angle = summary['target_angle_deg']
        return {**summary, 'speed': self.move.speed,
                'requested': {'x_m': self.move.x, 'yaw_deg': angle, 'speed': self.move.speed},
                'actual': {'x_m': summary['net_x_m'], 'y_m': summary['net_y_m'],
                           'yaw_deg': summary['net_imu_deg'], 'lio_yaw_deg': summary['net_lio_deg']},
                'target_error': {'move_position_m': summary['move_error_m'],
                                 'turn_imu_deg': angle-summary['turn_imu_deg'] if self.turn else None,
                                 'turn_lio_deg': angle-summary['turn_lio_deg'] if self.turn else None},
                'segments': {'move': self.move.result(), 'rotate': self.turn.result() if self.turn else None}}
