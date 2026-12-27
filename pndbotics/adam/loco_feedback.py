"""Read-only Adam rt/lowstate diagnostics, owned by the state node's lock."""

import math
from collections.abc import Sequence

from leg_odometry import MAX_DT_S, normalize_quaternion


def _vector(values, size):
    if (not isinstance(values, Sequence) or isinstance(values, (str, bytes, bytearray))
            or len(values) != size):
        return None
    try:
        if all(type(v) in (int, float) and math.isfinite(v) for v in values):
            return tuple(values)
    except OverflowError:
        pass
    return None


class AdamFeedback:
    """Use one DDS sample for all axes. No RPC, ROS subscription or motor writer."""

    def __init__(self):
        self._tick = None
        self._received_s = None
        self._received_ms = None
        self._status = "waiting"
        self._quat = self._wz = None
        self.clear_linear()

    def clear_linear(self):
        self._vx = self._vy = None
        self._linear = "unavailable"
        self._previous_usable = False

    def update(self, state, now_s, now_ms, *, odom_enabled, planar):
        # tick is a uint32 count, not a wall-clock timestamp. Replaying a cached
        # sample must never create zero displacement with a new receipt stamp.
        tick = getattr(state, "tick", None)
        self._status = "received"
        if type(tick) is not int or not 0 <= tick < 2**32:
            self._status = "missing_tick" if tick is None else "invalid_tick"
        elif self._tick is not None:
            advance = (tick - self._tick) % 2**32
            if advance == 0:
                self._status = "duplicate_tick"
            elif advance >= 2**31:
                self._status = "out_of_order_tick"

        previous_usable = self._previous_usable
        self.clear_linear()
        self._quat = self._wz = None
        if self._status != "received":
            return
        self._tick = tick
        self._received_s, self._received_ms = now_s, now_ms
        imu = getattr(state, "imu_state", None)
        quat = _vector(getattr(imu, "quaternion", None), 4)
        self._quat = normalize_quaternion(*quat) if quat else None
        gyro = _vector(getattr(imu, "gyroscope", None), 3)
        self._wz = gyro[2] if gyro else None
        if not odom_enabled:
            return

        motors = getattr(state, "motor_state", None)
        angles = None
        if isinstance(motors, Sequence) and len(motors) >= 12:
            angles = _vector([getattr(m, "q", None) for m in motors[:12]], 12)
        if angles is None or self._quat is None:
            self._linear = "invalid_leg_angles" if angles is None else "invalid_quaternion"
            return
        # A delta spanning a rejected frame is not a preview measurement.
        # Rebuild this gate locally without disturbing the publisher's baseline.
        self._previous_usable = planar is not None
        if previous_usable and planar is not None:
            self._vx, self._vy = planar
        self._linear = "estimated" if self._vx is not None else "no_valid_delta"

    def snapshot(self, now_s, *, active):
        age = None if self._received_s is None else now_s - self._received_s
        status = self._status if active else "inactive"
        if status == "received" and not 0 <= age <= MAX_DT_S:
            status = "stale"
        valid = status == "received"
        return {
            "source": "rt/lowstate", "status": status, "last_tick": self._tick,
            "received_at_ms": self._received_ms,
            "receipt_age_ms": round(age * 1000, 2) if age is not None else None,
            "max_receipt_age_ms": MAX_DT_S * 1000, "sample_age_ms": None,
            "linear_source": "adam_pro_kinematics" if self._linear != "unavailable" else None,
            "linear_status": self._linear if valid else status,
            "vx_m_s": self._vx if valid else None, "vy_m_s": self._vy if valid else None,
            "wz_source": "imu_state.gyroscope[2]", "wz_rad_s": self._wz if valid else None,
            "wz_status": ("measured" if self._wz is not None else "invalid_gyro") if valid else status,
            "quaternion_wxyz": self._quat if valid else None,
            "accuracy_validated": False,
            "note": "仅供联调。线速度为腿部运动学估算，时间为本机接收时间。RL SetVelocity 标为预留，不能据此判断停稳。",
        }
