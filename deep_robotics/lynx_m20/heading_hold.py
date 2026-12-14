"""Lynx M20 yaw controller. The driver serializes all calls and owns transport."""

import math


def number(value):
    if isinstance(value, bool) or not isinstance(value, (int, float)) or not math.isfinite(value):
        raise ValueError("expected a finite number")
    return float(value)


def wrap(angle):
    return (angle + math.pi) % math.tau - math.pi


def clamp(value, limit):
    return max(-limit, min(limit, value))


class HeadingHold:
    SENSOR_AGE = 0.3
    SAFETY_AGE = 2.0
    INTERVAL = 0.05
    MAX_RATE = 0.35  # rad/s
    MAX_SLEW = 1.0  # rad/s²
    MAX_TRAVEL = math.radians(45)
    MAX_ERROR = math.radians(35)

    def __init__(self, config):
        self.config = config
        self.samples = {}
        self.active = False
        self.started = None
        self.elapsed = 0.0
        self.target = self.error = self.last_update_ts = None
        self.correction = 0.0
        self.slip = False

    def calibration(self):
        cfg = self.config
        left, right = cfg.get("left_indices"), cfg.get("right_indices")
        signs = cfg.get("wheel_directions")
        if (not isinstance(left, list) or not isinstance(right, list)
                or len(left) != 2 or len(right) != 2
                or any(type(i) is not int or not 0 <= i < 16 for i in left + right)
                or len(set(left + right)) != 4 or not isinstance(signs, list)
                or len(signs) != 4 or any(number(s) not in (-1, 1) for s in signs)):
            raise ValueError("heading_hold requires calibrated wheel indices and directions")
        radius = number(cfg.get("wheel_radius_m"))
        track = number(cfg.get("track_width_m"))
        scale = number(cfg.get("nav_yaw_scale"))
        if radius <= 0 or track <= 0 or scale == 0 or abs(scale) * self.MAX_RATE > 1:
            raise ValueError("invalid heading_hold wheel geometry or NAV_CMD yaw scale")
        return left + right, signs, radius / track, scale

    def observe(self, key, msg, now, *, source_now=None):
        if not self.config.get("enabled") or key not in (
            "imu", "joints", "motion_info", "hard_estop", "charge_status",
        ):
            return
        sample_time = now
        try:
            if key in ("imu", "joints"):
                stamp = msg.header.stamp
                source_ns = stamp.sec * 1_000_000_000 + stamp.nanosec
                previous = self.samples.get(key)
                if source_now is not None:
                    source_age = (source_now - source_ns) / 1e9
                    if not -0.05 <= source_age < self.SENSOR_AGE:
                        raise ValueError("sensor source timestamp outside freshness window")
                    sample_time -= max(0.0, source_age)
                if source_ns <= 0 or (previous and source_ns <= previous[2]):
                    return
                if key == "imu":
                    if msg.orientation_covariance[0] == -1 or msg.angular_velocity_covariance[0] == -1:
                        raise ValueError("IMU estimate unavailable")
                    q = msg.orientation
                    x, y, z, w = (number(v) for v in (q.x, q.y, q.z, q.w))
                    norm = math.hypot(x, y, z, w)
                    if not 0.9 <= norm <= 1.1:
                        raise ValueError("invalid quaternion")
                    x, y, z, w = (v / norm for v in (x, y, z, w))
                    yaw = math.atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z))
                    # Project body angular velocity to Euler yaw rate on slopes.
                    roll = math.atan2(2 * (w * x + y * z), 1 - 2 * (x * x + y * y))
                    sin_pitch = 2 * (w * y - z * x)
                    if abs(sin_pitch) > 0.95:
                        raise ValueError("IMU pitch outside supported range")
                    gyro = (math.sin(roll) * number(msg.angular_velocity.y)
                            + math.cos(roll) * number(msg.angular_velocity.z)) / math.sqrt(1 - sin_pitch**2)
                    value = (yaw, gyro)
                else:
                    indices, signs, geometry, _ = self.calibration()
                    joints = msg.data.joints_data
                    if len(joints) != 16:
                        raise ValueError("unexpected joint count")
                    speeds = [number(joints[i].velocity) * sign for i, sign in zip(indices, signs)]
                    value = (sum(speeds[2:]) - sum(speeds[:2])) * geometry / 2
            elif key == "motion_info":
                source_ns, value = None, msg.data.motion_state.state
            elif key == "hard_estop":
                source_ns, value = None, msg.value
            else:
                source_ns, value = None, (msg.state, msg.error_code)
            self.samples[key] = (sample_time, value, source_ns)
        except (AttributeError, IndexError, TypeError, ValueError, OverflowError):
            self.samples.pop(key, None)

    def fault(self, now):
        for key, expected in (("hard_estop", 0), ("motion_info", 17), ("charge_status", (0, 0))):
            sample = self.samples.get(key)
            if not sample or now - sample[0] >= self.SAFETY_AGE or sample[1] != expected:
                return f"{key}_unsafe_or_stale"
        for key in ("imu", "joints"):
            sample = self.samples.get(key)
            if not sample or now - sample[0] >= self.SENSOR_AGE:
                return f"{key}_stale"
        return None

    def enable(self, now, *, target_yaw_deg, max_corr_rate, tolerance_deg=2, timeout_s=30):
        if self.config.get("enabled") is not True:
            raise ValueError("heading_hold disabled by configuration")
        if self.active:
            raise ValueError("heading_hold already active")
        _, _, _, self.nav_yaw_scale = self.calibration()
        target = number(target_yaw_deg)
        self.max_rate = number(max_corr_rate)
        self.tolerance = math.radians(number(tolerance_deg))
        self.timeout = number(timeout_s)
        if not (0 < self.max_rate <= self.MAX_RATE and 0 < self.tolerance < self.MAX_ERROR
                and 0 < self.timeout <= 60):
            raise ValueError("heading_hold limits out of range")
        fault = self.fault(now)
        if fault:
            raise ValueError(fault)
        self.yaw = self.samples["imu"][1][0]
        error = wrap(math.radians(target % 360) - self.yaw)
        if abs(error) > self.MAX_ERROR:
            raise ValueError("yaw_error_limit")
        self.target = wrap(math.radians(target % 360))
        self.error = error
        self.started = self.updated = now
        self.last_sent = now
        self.deadline = now + self.timeout
        self.elapsed = self.travel = self.integral = self.correction = 0.0
        self.last_pair = tuple(self.samples[key][2] for key in ("imu", "joints"))
        self.last_update_ts = None
        self.slip = False
        self.active = True

    def tick(self, now, wall_time):
        if now >= self.deadline:
            return "timeout"
        fault = self.fault(now)
        if fault:
            return fault
        imu, joints = (self.samples[key] for key in ("imu", "joints"))
        measured, gyro = imu[1]
        if abs(wrap(self.target - measured)) > self.MAX_ERROR:
            return "yaw_error_limit"
        dt = now - self.updated
        pair = (imu[2], joints[2])
        if dt < self.INTERVAL or not all(a > b for a, b in zip(pair, self.last_pair)):
            return None
        if abs(imu[0] - joints[0]) > 0.15:
            return "sensor_pair_skew"
        self.travel += abs(self.correction) * dt
        if self.travel >= self.MAX_TRAVEL:
            return "cumulative_correction_limit"
        self.slip = abs(joints[1] - gyro) > 0.35
        wheel_weight = 0.0 if self.slip else 0.25
        rate = gyro + wheel_weight * (joints[1] - gyro)
        predicted = wrap(self.yaw + rate * dt)
        self.yaw = wrap(predicted + 0.5 * wrap(measured - predicted))
        self.error = wrap(self.target - self.yaw)
        if abs(self.error) > self.MAX_ERROR:
            return "yaw_error_limit"
        self.integral = clamp(self.integral + 0.5 * self.error * dt, self.max_rate / 2)
        proportional = self.error if abs(self.error) > self.tolerance else self.error * 0.5
        requested = clamp(1.5 * proportional + self.integral - 0.1 * rate, self.max_rate)
        self.correction += clamp(requested - self.correction, self.MAX_SLEW * dt)
        self.updated, self.last_update_ts, self.last_pair = now, wall_time, pair
        return None

    def deactivate(self, now):
        self.elapsed = now - self.started
        self.active = self.slip = False
        self.correction = 0.0

    def state(self, now):
        return {
            "active": self.active,
            "target_yaw_deg": None if self.target is None else math.degrees(self.target),
            "yaw_error_deg": None if self.error is None else math.degrees(self.error),
            "slip_flag": self.slip,
            "correction": self.correction,
            "last_update_ts": self.last_update_ts,
            "hold_elapsed_s": now - self.started if self.active else self.elapsed,
        }
