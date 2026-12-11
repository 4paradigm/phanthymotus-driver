"""Read-only stationary-base checks for G1 directional pointing."""
import json
import math
import threading
import time


def _number(value):
    if type(value) not in (float, int) or not math.isfinite(value):
        raise ValueError('invalid numeric feedback')
    return float(value)


def _vector3(value):
    if not isinstance(value, (list, tuple)) or len(value) != 3:
        raise ValueError('invalid three-axis feedback')
    return tuple(_number(v) for v in value)


class DirectionalStationaryGuard:
    # The odometry publisher supplies position, velocity and IMU orientation.
    # There is no odometry acquisition stamp; use local receipt time for it.
    DEFAULTS = dict(hold_s=.5, feedback_timeout_s=.25, max_sample_gap_s=.25,
                    max_speed_m_s=.02, max_yaw_rate_rad_s=.03,
                    max_drift_m=.02, max_yaw_drift_rad=.03, max_tilt_deg=10.,
                    lowstate_timeout_s=.1, max_leg_speed_rad_s=.1,
                    max_leg_drift_rad=.03,
                    max_knee_flexion_rad=.65, max_hip_pitch_rad=.65)

    def __init__(self, low_state, config=None, *, clock=time.monotonic,
                 wall_clock=time.time):
        self.clock, self.wall_clock = clock, wall_clock
        self.low_state = low_state
        self.config = dict(self.DEFAULTS)
        for key, value in (config or {}).items():
            if (key not in self.DEFAULTS or type(value) not in (int, float)
                    or not math.isfinite(value) or value < 0
                    or (key != 'hold_s' and value == 0)):
                raise ValueError('invalid_stationary_setting:' + str(key))
            if key != 'hold_s' and value > self.DEFAULTS[key]:
                raise ValueError('stationary_limit_too_permissive:' + key)
            self.config[key] = float(value)
        # Migrate older profiles that omitted the dwell or explicitly set it to zero.
        self.config['hold_s'] = max(self.config['hold_s'], self.DEFAULTS['hold_s'])
        self._max_gap_s = min(self.config['max_sample_gap_s'], self.config['feedback_timeout_s'])
        self._lock = threading.RLock()
        self._closed = False
        self._fsm = None
        self._fsm_stamp = None
        self._fsm_error = 'fsm_missing'
        self._odom_received = None
        self._odom_error = 'odometry_missing'
        self._speed = self._yaw_rate = None
        self._observed_low_ns = self._leg_speed = None
        self._reset_observation()

    def _reset_observation(self):
        self._origin = None
        self._strict_since = None
        self._qualified = False
        self._lower_reference = None
        self._last_low_stamp = None
        self._lower_fault = None

    def update_fsm(self, data):
        with self._lock:
            if self._closed:
                return
            now = self.clock()
            try:
                stamp = _number(data['ts'])
                mode, submode = data['fsm_id'], data['fsm_mode']
                if type(mode) is not int or type(submode) is not int:
                    raise ValueError('invalid_fsm')
            except (KeyError, TypeError, ValueError, OverflowError):
                self._fsm, self._fsm_error = None, 'fsm_invalid'
                self._reset_observation()
                return
            if not 0 <= self.wall_clock() - stamp <= self.config['feedback_timeout_s']:
                self._fsm, self._fsm_error = None, 'fsm_stale'
                self._reset_observation()
                return
            if self._fsm_stamp is not None and stamp <= self._fsm_stamp:
                self._fsm, self._fsm_error = None, 'fsm_time_not_advancing'
                self._reset_observation()
                return
            if self._fsm is not None:
                if (not 0 <= now - self._fsm['received'] <= self._max_gap_s
                        or not 0 <= self.wall_clock() - self._fsm_stamp <= self.config['feedback_timeout_s']
                        or stamp - self._fsm_stamp > self._max_gap_s):
                    self._reset_observation()
            previous_mode = self._fsm['fsm_mode'] if self._fsm else None
            self._fsm_stamp = stamp
            self._fsm = dict(fsm_id=mode, fsm_mode=submode, received=now)
            if mode != 500 or submode not in (0, 1):
                self._reset_observation()
            elif submode == 1:
                self._strict_since = None
                if previous_mode != 1 and self._qualified:
                    self._verify_lower_body()

    def _fsm_reason(self, now):
        if self._fsm is None:
            return self._fsm_error
        timeout = self.config['feedback_timeout_s']
        if not (0 <= now - self._fsm['received'] <= self._max_gap_s and
                0 <= self.wall_clock() - self._fsm_stamp <= timeout):
            return 'fsm_stale'
        if self._fsm['fsm_id'] != 500 or self._fsm['fsm_mode'] not in (0, 1):
            return 'fsm_not_operational'
        return None

    def _lower_body(self, *, prime=False):
        self._observed_low_ns = self._leg_speed = None
        try:
            if self.low_state is None:
                return 'lowstate_missing'
            gaps = self.low_state.gaps
            sample = self.low_state.snapshot()
            if sample is None:
                return 'lowstate_missing'
            now = self.clock()
            stamp = _number(sample.sampled_ns)
            received = _number(sample.received_ns)
            self._observed_low_ns = stamp
            if not (0 <= now - stamp / 1e9 <= self.config['lowstate_timeout_s']
                    and stamp <= received <= now * 1e9 + 1):
                return 'lowstate_stale'
            if (gaps != self.low_state.gaps or
                    (self._last_low_stamp is not None and stamp < self._last_low_stamp)):
                return 'lowstate_discontinuity'
            self._last_low_stamp = stamp
            motors = sample.message.motor_state
            legs_and_waist = [motors[i] for i in range(13)]
            if any(type(m.mode) is not int or not 0 < m.mode <= 255 for m in legs_and_waist):
                return 'lower_body_motor_inactive'
            q = tuple(_number(m.q) for m in legs_and_waist)
            dq = tuple(abs(_number(m.dq)) for m in legs_and_waist)
            self._leg_speed = max(dq[:12])
            if self._leg_speed > self.config['max_leg_speed_rad_s']:
                return 'legs_moving'
            if dq[12] > self.config['max_yaw_rate_rad_s']:
                return 'waist_turning'
            if any(abs(q[i]) > self.config['max_knee_flexion_rad'] for i in (3, 9)):
                return 'knees_not_upright'
            if any(abs(q[i]) > self.config['max_hip_pitch_rad'] for i in (0, 6)):
                return 'hips_not_upright'
            if prime:
                self._lower_reference = (q, gaps)
                return None
            if self._lower_reference is None:
                return 'lower_body_reference_missing'
            origin_q, origin_gaps = self._lower_reference
            if gaps != origin_gaps:
                return 'lowstate_discontinuity'
            if any(abs(q[i] - origin_q[i]) > self.config['max_leg_drift_rad'] for i in range(12)):
                return 'leg_drift'
            if abs(q[12] - origin_q[12]) > self.config['max_yaw_drift_rad']:
                return 'waist_drift'
        except (AttributeError, TypeError, ValueError, IndexError, OverflowError, RuntimeError):
            return 'lowstate_invalid'
        return None

    def _verify_lower_body(self):
        reason = self._lower_body()
        if reason:
            self._reset_observation()
            self._lower_fault = reason

    def _motion_reason(self, position, velocity, rpy, yaw_rate):
        self._speed, self._yaw_rate = math.hypot(*velocity), yaw_rate
        if self._speed > self.config['max_speed_m_s']:
            return 'base_moving'
        if abs(yaw_rate) > self.config['max_yaw_rate_rad_s']:
            return 'base_turning'
        roll, pitch, yaw = rpy
        if math.degrees(max(abs(roll), abs(pitch))) > self.config['max_tilt_deg']:
            return 'odometry_tilt'
        if self._origin:
            _, origin_position, origin_yaw = self._origin
            if math.dist(position, origin_position) > self.config['max_drift_m']:
                return 'base_drift'
            if abs(math.remainder(yaw - origin_yaw, math.tau)) > self.config['max_yaw_drift_rad']:
                return 'base_yaw_drift'
        return None

    def update_odom(self, data):
        with self._lock:
            if self._closed:
                return
            now = self.clock()
            previous = self._odom_received
            self._odom_received = now
            try:
                position = _vector3(data['position'])
                velocity = _vector3(data['velocity'])
                roll, pitch, yaw = _vector3(data['imu']['rpy'])
                yaw = math.remainder(yaw, math.tau)
                rate = _number(data['yaw_speed'])
            except (KeyError, TypeError, ValueError, OverflowError):
                self._odom_error = 'odometry_invalid'
                self._speed = self._yaw_rate = None
                self._reset_observation()
                return
            if previous is not None and not 0 < now - previous <= self._max_gap_s:
                self._reset_observation()
            self._odom_error = self._motion_reason(position, velocity, (roll, pitch, yaw), rate)
            if self._odom_error or self._fsm_reason(now):
                self._reset_observation()
                return
            if self._origin is None:
                self._origin = (now, position, yaw)
            if self._fsm['fsm_mode'] == 0:
                if self._strict_since is None:
                    self._strict_since = now
                if now - self._strict_since + 1e-9 >= self.config['hold_s']:
                    self._qualified = True
                    self._lower_fault = None
                    if self._lower_body(prime=True):
                        self._lower_reference = None
            elif self._qualified:
                self._verify_lower_body()

    def check(self):
        """Require continuous stationary 500/0 evidence for each new arm claim."""
        return self._check(execution=False)

    def check_execution(self):
        """Recheck a session admitted in 500/0, including verified static 500/1."""
        return self._check(execution=True)

    def _check(self, *, execution):
        with self._lock:
            now = self.clock()
            reason = 'closed' if self._closed else self._fsm_reason(now)
            age = None if self._odom_received is None else now - self._odom_received
            if reason is None:
                if age is not None and not 0 <= age <= self._max_gap_s:
                    reason = 'odometry_stale'
                else:
                    reason = self._odom_error
            if reason:
                self._reset_observation()
            elif self._fsm['fsm_mode'] == 1:
                if not execution:
                    reason = 'fsm_not_operational'
                elif self._qualified:
                    self._verify_lower_body()
                    reason = self._lower_fault
                else:
                    reason = self._lower_fault or 'fsm_not_operational'
            # Only new qualifying odometry frames can extend the observed hold.
            since = self._origin[0] if execution and self._origin else self._strict_since
            dwell = self._odom_received - since if since is not None else 0.
            if reason is None and (not self._qualified or dwell + 1e-9 < self.config['hold_s']):
                reason = 'settling'
            low_age = (None if self._observed_low_ns is None else
                       self.clock() - self._observed_low_ns / 1e9)
            return dict(stationary=reason is None, reason=reason or 'stationary_observed',
                        guard_kind='stationary_base', dwell_s=dwell,
                        required_dwell_s=self.config['hold_s'], odometry_age_s=age,
                        fsm_id=self._fsm['fsm_id'] if self._fsm else None,
                        fsm_mode=self._fsm['fsm_mode'] if self._fsm else None,
                        speed_m_s=self._speed, yaw_rate_rad_s=self._yaw_rate,
                        lowstate_age_s=low_age, max_leg_speed_rad_s=self._leg_speed,
                        time_basis='odometry_receive_and_fsm_publish_and_receive')

    def close(self):
        with self._lock:
            self._closed = True
            self._fsm = None
            self._reset_observation()


def create_stationary_node(namespace, guard):
    """Listen to the bundle's existing locomotion state and odometry publishers."""
    from rclpy.node import Node
    from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy, DurabilityPolicy
    from std_msgs.msg import String
    node = Node('g1_directional_stationary')
    qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT,
                     history=HistoryPolicy.KEEP_LAST, durability=DurabilityPolicy.VOLATILE)

    def receive(update, message):
        try:
            data = json.loads(message.data)
        except (ValueError, TypeError):
            data = {}
        update(data if isinstance(data, dict) else {})

    try:
        node.create_subscription(String, f'/{namespace}/loco/motion_state',
                                 lambda msg: receive(guard.update_fsm, msg), qos)
        node.create_subscription(String, f'/{namespace}/loco/state',
                                 lambda msg: receive(guard.update_odom, msg), qos)
    except Exception:
        guard.close()
        node.destroy_node()
        raise
    return node
