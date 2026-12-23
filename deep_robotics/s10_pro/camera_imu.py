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
# Chosen guard tolerance. A delay growing by up to 1 ms/s can look like drift.
MAX_DRIFT_PPM = 1_000
FUSION_REASON = "separate_capture_clocks"


def _clock_mapping():
    # The ROS header carries source time. No mapping to camera time has been measured.
    return {"verified": False, "uncertainty_ns": None}


def _lever_arm(imu_m, camera_m):
    # t_camera_from_imu = R_camera_from_body @ (p_imu - p_camera).
    delta = [x - y for x, y in zip(imu_m, camera_m)]
    return [round(sum(a*b for a, b in zip(row, delta)), 8) for row in OPTICAL_FROM_FLU]


def imu_vector(msg, key):
    # sensor_msgs/Imu uses all zeros for unknown covariance and -1 in
    # element zero for a missing estimate of this particular quantity.
    if not isinstance(msg, dict):
        return None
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


def imu_preview(values, stamp_ns):
    """Tianyi state/imu layout. A missing group never inherits the previous value."""
    state = {"available": False, "timestamp_ms": (
        stamp_ns // 1_000_000 if stamp_ns is not None else int(time.time() * 1000))}
    for name in ("linear_acceleration", "angular_velocity"):
        vector = imu_vector(values, name)
        if vector is not None:
            state[name] = dict(zip("xyz", vector))
            state["available"] = True
    if not state["available"]:
        state.update(source=None, reason="waiting_for_upstream_imu" if values is None else "invalid_upstream_imu")
    return state


class CameraImu:

    def __init__(self, source, camera_m):
        self.source = source
        self.translation = tuple(_lever_arm(MANUAL_M, camera_m))
        self._lock = threading.Lock()
        self._epoch = uuid4().hex
        self._stamp = self._received = self._offset = None
        self._frame = None
        self._input_frame_id = None
        self._reason = "waiting_for_body_imu"
        self._attempts = self._max_gap = 0
        self._rejected = 0
        self._failures = {"sample": 0, "encoding": 0, "bridge": 0}
        self._last_error_log = {}

    def status(self):
        with self._lock:
            reason = self._reason
            if not reason and time.monotonic_ns() - self._received > TIMEOUT_NS:
                reason = "stale_body_imu"
            return {
                "state": "unavailable" if reason else "available",
                **({"reason": reason} if reason else {}),
                "epoch": self._epoch if self._stamp is not None else None,
                "input_frame_id": self._input_frame_id,
                "publication_attempts": self._attempts,
                "rejected_samples": self._rejected,
                **{f"{stage}_failures": n for stage, n in self._failures.items()},
                "max_capture_gap_ns": self._max_gap,
                "clock_mapping": _clock_mapping(),
                "fusion": {"state": "unavailable", "reason": FUSION_REASON},
            }

    def _reject(self, reason):
        self._rejected += 1
        if reason != self._reason:
            now = time.monotonic()
            if now - self._last_error_log.get(reason, -math.inf) >= 10:
                self._last_error_log[reason] = now
                print(f"[ros2] camera IMU rejected: {reason}", flush=True)
        self._reason = reason

    def record_failure(self, stage, error=None):
        # Count every failure. Only unexpected exceptions need an extra log.
        with self._lock:
            self._failures[stage] += 1
            self._reason = f"imu_{stage}_error"
            now = time.monotonic()
            if error is None or now - self._last_error_log.get(stage, -math.inf) < 10:
                return
            self._last_error_log[stage] = now
        print(f"[ros2] camera IMU {stage} failed: {type(error).__name__}", flush=True)

    def sample(self, values, stamp_ns, now_ns):
        with self._lock:
            header = values.get("header") if isinstance(values, dict) else None
            frame = header.get("frame_id", "") if isinstance(header, dict) else None
            self._input_frame_id = frame if isinstance(frame, str) else None
            if not isinstance(header, dict) or type(stamp_ns) is not int or not 0 < stamp_ns < 2**63:
                return self._reject("invalid_measurement_stamp")
            if frame not in ("", "base_link", "body"):
                return self._reject("unsupported_input_frame")
            gyro = imu_vector(values, "angular_velocity")
            accel = imu_vector(values, "linear_acceleration")
            if gyro is None or accel is None:
                return self._reject("invalid_six_axis_sample")
            # A timeout allows a new delay baseline only for a newer measurement.
            if self._stamp is not None and stamp_ns <= self._stamp:
                return self._reject("duplicate_or_reordered_stamp")
            # Compare elapsed times without mixing absolute robot and board clocks.
            offset = now_ns - stamp_ns
            if self._received is None or now_ns - self._received > TIMEOUT_NS:
                if self._received is not None:
                    self._epoch = uuid4().hex
                self._offset = offset
            else:
                gap = stamp_ns - self._stamp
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
                "clock_mapping": _clock_mapping(),
            }
