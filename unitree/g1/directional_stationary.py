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
                    # Older installations may supply these LowState settings.
                    lowstate_timeout_s=.1, max_leg_speed_rad_s=.1,
                    max_knee_flexion_rad=.65, max_hip_pitch_rad=.65)

    def __init__(self, low_state, config=None, *, clock=time.monotonic,
                 wall_clock=time.time):
        self.clock, self.wall_clock = clock, wall_clock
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
        self._origin = None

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
                self._fsm, self._fsm_error, self._origin = None, 'fsm_invalid', None
                return
            if not 0 <= self.wall_clock() - stamp <= self.config['feedback_timeout_s']:
                self._fsm, self._fsm_error, self._origin = None, 'fsm_stale', None
                return
            if self._fsm_stamp is not None and stamp <= self._fsm_stamp:
                self._fsm, self._fsm_error, self._origin = None, 'fsm_time_not_advancing', None
                return
            if self._fsm is not None:
                if (not 0 <= now - self._fsm['received'] <= self._max_gap_s
                        or not 0 <= self.wall_clock() - self._fsm_stamp <= self.config['feedback_timeout_s']
                        or stamp - self._fsm_stamp > self._max_gap_s):
                    self._origin = None
            self._fsm_stamp = stamp
            self._fsm = dict(fsm_id=mode, fsm_mode=submode, received=now)
            if mode != 500 or submode != 0:
                self._origin = None

    def _fsm_reason(self, now):
        if self._fsm is None:
            return self._fsm_error
        timeout = self.config['feedback_timeout_s']
        if not (0 <= now - self._fsm['received'] <= self._max_gap_s and
                0 <= self.wall_clock() - self._fsm_stamp <= timeout):
            return 'fsm_stale'
        if self._fsm['fsm_id'] != 500 or self._fsm['fsm_mode'] != 0:
            return 'fsm_not_operational'
        return None

    def _motion_reason(self, position, velocity, rpy, yaw_rate):
        if math.hypot(*velocity) > self.config['max_speed_m_s']:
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
                self._odom_error, self._origin = 'odometry_invalid', None
                return
            if previous is not None and not 0 < now - previous <= self._max_gap_s:
                self._origin = None
            self._odom_error = self._motion_reason(position, velocity, (roll, pitch, yaw), rate)
            if self._odom_error or self._fsm_reason(now):
                self._origin = None
            elif self._origin is None:
                self._origin = (now, position, yaw)

    def check(self):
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
                self._origin = None
            # Only new qualifying odometry frames can extend the observed hold.
            dwell = self._odom_received - self._origin[0] if self._origin else 0.
            if reason is None and dwell + 1e-9 < self.config['hold_s']:
                reason = 'settling'
            return dict(stationary=reason is None, reason=reason or 'stationary_observed',
                        guard_kind='stationary_base', dwell_s=dwell,
                        required_dwell_s=self.config['hold_s'], odometry_age_s=age,
                        fsm_id=self._fsm['fsm_id'] if self._fsm else None,
                        fsm_mode=self._fsm['fsm_mode'] if self._fsm else None,
                        time_basis='odometry_receive_and_fsm_publish_and_receive')

    def close(self):
        with self._lock:
            self._closed = True
            self._fsm = self._origin = None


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
