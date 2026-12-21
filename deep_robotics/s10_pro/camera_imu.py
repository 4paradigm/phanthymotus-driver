from __future__ import annotations

import math
import threading
import time
from uuid import uuid4

# Body forward/left/up to front optical right/down/forward.
OPTICAL_FROM_FLU = ((0., -1., 0.), (0., 0., -1.), (1., 0., 0.))
OPTICAL_FRAME = "s10_pro_camera_front_optical"
CLOCK = "s10_pro_imu_ros_header"
# https://developer.deeprobotics.cn/docs/s10/guide/hardware/mechanics/
# Body coordinates of the IMU origin, converted from mm to m.
MANUAL_M = (.00952, .03409, .05630)
TIMEOUT_NS = 500_000_000
FUTURE_NS = 50_000_000
MAX_DRIFT_PPM = 1_000
FUSION_REASON = "separate_capture_clocks"


def _lever_arm(imu_m, camera_m):
    # t_camera_from_imu = R_camera_from_body @ (p_imu - p_camera).
    delta = [x - y for x, y in zip(imu_m, camera_m)]
    return [round(sum(a*b for a, b in zip(row, delta)), 8) for row in OPTICAL_FROM_FLU]


def _vector(msg, key):
    cov = msg.get(key + "_covariance")
    if isinstance(cov, (list, tuple)) and cov and cov[0] == -1:
        return None
    vector = msg.get(key)
    if not isinstance(vector, dict):
        return None
    xyz = [vector.get(axis) for axis in "xyz"]
    if all(type(x) in (float, int) and math.isfinite(x) for x in xyz):
        return [float(x) for x in xyz]
    return None


class CameraImu:

    def __init__(self, source, camera_m):
        self.source = source
        self.translation = tuple(_lever_arm(MANUAL_M, camera_m))
        self._lock = threading.Lock()
        self._epoch = uuid4().hex
        self._stamp = self._received = self._offset = None
        self._frame = None
        self._reason = "waiting_for_body_imu"
        self._attempts = self._max_gap = 0
        self._rejected = self._bridge_failures = 0

    def status(self):
        with self._lock:
            reason = self._reason
            if not reason and time.monotonic_ns() - self._received > TIMEOUT_NS:
                reason = "stale_body_imu"
            return {
                "state": "unavailable" if reason else "available",
                **({"reason": reason} if reason else {}),
                "epoch": self._epoch if self._stamp is not None else None,
                "publication_attempts": self._attempts,
                "rejected_samples": self._rejected,
                "bridge_failures": self._bridge_failures,
                "max_capture_gap_ns": self._max_gap,
                "fusion": {"state": "unavailable", "reason": FUSION_REASON},
            }

    def _reject(self, reason):
        self._rejected += 1
        self._reason = reason

    def publication_failed(self):
        with self._lock:
            self._bridge_failures += 1
            self._reason = "imu_bridge_error"

    def sample(self, values, stamp_ns, now_ns):
        with self._lock:
            if type(stamp_ns) is not int or not 0 < stamp_ns < 2**63:
                return self._reject("invalid_measurement_stamp")
            gyro = _vector(values, "angular_velocity")
            accel = _vector(values, "linear_acceleration")
            if gyro is None or accel is None:
                return self._reject("invalid_six_axis_sample")
            header = values.get("header")
            if not isinstance(header, dict):
                return self._reject("invalid_measurement_stamp")
            frame = header.get("frame_id", "")
            if frame not in ("", "base_link", "body"):
                return self._reject("unsupported_input_frame")
            # Compare elapsed times without mixing absolute robot and board clocks.
            offset = now_ns - stamp_ns
            if stamp_ns == self._stamp:
                return self._reject("duplicate_or_reordered_stamp")
            if self._received is None or now_ns - self._received > TIMEOUT_NS:
                if self._received is not None:
                    self._epoch = uuid4().hex
                self._offset = offset
            else:
                gap = stamp_ns - self._stamp
                if gap <= 0:
                    return self._reject("duplicate_or_reordered_stamp")
                if not -FUTURE_NS <= offset - self._offset <= TIMEOUT_NS:
                    return self._reject("capture_clock_discontinuity")
                if frame != self._frame or gap > TIMEOUT_NS:
                    self._epoch = uuid4().hex
                    self._offset = offset
                else:
                    self._max_gap = max(self._max_gap, gap)
                    # Track slow clock drift without absorbing a sudden backlog.
                    # The estimate is only a guard. Never shift the measurement.
                    elapsed = now_ns - self._received
                    drift = elapsed * MAX_DRIFT_PPM // 1_000_000
                    self._offset = min(self._offset + drift, offset)
            self._stamp, self._received, self._frame = stamp_ns, now_ns, frame
            self._reason = None
            self._attempts += 1
            # One ROS Imu message carries both vectors with the same capture stamp.
            # Preserve native vectors and let consumers rotate them exactly once.
            axes = frame or "s10_pro_imu_flu_model"
            return {
                "schema": "motus.imu/1", "source_id": self.source,
                "epoch": self._epoch, "stamp_ns": stamp_ns, "accel_stamp_ns": stamp_ns,
                "stamp_source": "measurement", "clock_id": CLOCK,
                "camera_frame_id": OPTICAL_FRAME, "gyro_frame_id": axes,
                "accel_frame_id": axes, "camera_from_gyro": OPTICAL_FROM_FLU,
                "camera_from_accel": OPTICAL_FROM_FLU,
                "rotation_source": "s10_front_flu_model",
                "units": {"angular_velocity": "rad/s", "linear_acceleration": "m/s^2"},
                "angular_velocity": gyro, "linear_acceleration": accel,
                "camera_from_gyro_translation": self.translation,
                "camera_from_accel_translation": self.translation,
                "translation_source": "s10_manual_mount",
            }
