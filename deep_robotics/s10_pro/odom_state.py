import copy
import math
import threading
import time
from collections import deque

from display_odometry import MAX_AGE_S, attitude

IMU_AGE_S = .25


def _chassis_imu(payload, state):
    """Tianyi chassis IMU fields, sourced exclusively from the S10 body IMU."""
    result = {}
    mask = 0
    for key, field, bit in (("linear_acceleration", "accelerometer", 2),
                            ("angular_velocity", "gyroscope", 4)):
        if key in state:
            result[field] = [state[key][axis] for axis in "xyz"]
            mask |= bit
    cov = payload.get("orientation_covariance")
    q = [payload.get("orientation_" + k) for k in "wxyz"]
    if not (isinstance(cov, (list, tuple)) and cov and cov[0] == -1):
        valid = attitude(q)
        if valid:
            result["quaternion"], result["euler_angle"] = valid
            mask |= 1 | 512
    # Match the field spelling and bit positions used by Tianyi.
    ordered = {k: result[k] for k in ("quaternion", "accelerometer", "gyroscope", "euler_angle")
               if k in result}
    return {"available": bool(mask), "availibilityBitMap": mask, **ordered}


def _motion_snapshot(twist, received_ms, imu_sample, now, pose=None, reason=None, storage_error=None):
    """Tianyi loco_state semantics using actual S10 sources and receipt times."""
    vx, vy, wz = twist[0], twist[1], twist[5]
    # Keep chassis attitude separate from the pose measured by LIO.
    stamps, errors = {}, {}
    if pose:
        stamps["pose"] = pose["displacement"]["stamp_ms"]
    else:
        errors["pose"] = reason or "missing_or_invalid_odometry_pose"
    if received_ms is not None:
        stamps["speed"] = received_ms
    if None in (vx, vy, wz):
        status = "unknown"
        errors["speed"] = "missing_or_invalid_measured_speed"
    else:
        # S10 standing bias can exceed 0.037 m/s. Classify the display only.
        status = "moving" if math.hypot(vx, vy) >= .05 or abs(wz) >= .02 else "stationary"

    imu = {"available": False}
    if imu_sample and 0 <= now - imu_sample[0] <= IMU_AGE_S:
        _, stamps["imu"], imu = imu_sample
    if not imu["available"]:
        errors["imu"] = "no_valid_chassis_imu_fields"
    length = pose.get("length") if pose else None
    if length is None:
        errors["length"] = ((pose or {}).get("length_error")
                            or storage_error
                            or "missing_or_invalid_total_odometry")
    else:
        stamps["length"] = stamps["pose"]
    snapshot = {
        "timestamp_ms": max(stamps.values(), default=None), "sample_timestamps_ms": stamps,
        # Tianyi's flag requires complete odometry pose AND velocity.
        "available": bool(pose) and None not in (vx, vy, wz),
        "source": "s10_motion_info+lio_xy_estimate" if length is not None else "s10_motion_info",
        "pose_source": pose["pose_source"] if pose else None,
        "frame_id": pose["frame_id"] if pose else None,
        "child_frame_id": pose["child_frame_id"] if pose else None,
        "units": {"linear": "m/s", "angular": "rad/s", "length": "m"},
        "position": pose["position"] if pose else None,
        "rpy": pose["rpy"] if pose else None,
        "velocity": [vx, vy, None],
        "yaw_speed": wz, "v": vx, "w": wz, "length": length,
        "displacement": pose["displacement"] if pose else None,
        "motion_status": status, "mode": None, "body_height": None,
        "unavailable_fields": ["mode", "body_height"],
        "imu": imu, "errors": errors,
    }
    return snapshot


def empty_snapshot():
    return _motion_snapshot([None] * 6, None, None, 0.)


class OdomTelemetry:
    """Cache display measurements and calculate freshness with monotonic time."""

    def __init__(self):
        self._lock = threading.Lock()
        self._latest = empty_snapshot()
        self._body = None
        self._samples = 0
        self._last = self._pose_at = self._imu_at = None
        self._mileage = None
        self._updates = deque(maxlen=100)
        self._speed_stamp = self._speed_advanced = self._speed_received = None

    def observe_body(self, payload):
        self._body = (time.monotonic(), int(time.time() * 1000), payload)

    def _body_imu(self):
        sample = self._body
        if sample is None:
            return None
        arrival, stamp, payload = sample
        state = {}
        for key in ("linear_acceleration", "angular_velocity"):
            covariance = payload.get(key + "_covariance")
            if isinstance(covariance, (tuple, list)) and covariance and covariance[0] == -1:
                continue
            vector = {axis: payload.get(key + "_" + axis) for axis in "xyz"}
            if all(type(v) in (float, int) and math.isfinite(v) for v in vector.values()):
                state[key] = vector
        return arrival, stamp, _chassis_imu(payload, state)

    def motion(self, twist, robot_ms, odometry):
        received_ms = int(time.time() * 1000)
        now, imu = time.monotonic(), self._body_imu()
        try:
            pose, reason = odometry.read(now, robot_ms)
            storage_error = odometry.storage_error if not pose else None
        except Exception:
            pose, reason, storage_error = None, "odometry_reader_unavailable", None
        snapshot = _motion_snapshot(twist, received_ms, imu, now, pose, reason, storage_error)
        pose_at = pose["received_at"] if pose else None
        imu_at = imu[0] if "imu" in snapshot["sample_timestamps_ms"] else None
        return self._update(snapshot, now, robot_ms, pose_at, imu_at)

    @staticmethod
    def _clear_speed(snapshot, reason):
        snapshot.update(velocity=[None, None, None], yaw_speed=None, v=None, w=None,
                        motion_status="unknown", available=False)
        snapshot["errors"]["speed"] = reason

    def _update(self, snapshot, now, robot_ms, pose_at, imu_at):
        stamps = snapshot["sample_timestamps_ms"]
        errors = snapshot["errors"]
        with self._lock:
            if robot_ms is not None and robot_ms > 0:
                if robot_ms != self._speed_stamp:
                    self._speed_stamp, self._speed_advanced = robot_ms, now
                    self._speed_received = stamps["speed"]
                else:
                    stamps["speed"] = self._speed_received
                    snapshot["timestamp_ms"] = max(stamps.values())
                    if now - self._speed_advanced > MAX_AGE_S:
                        self._clear_speed(snapshot, "frozen_motion_stamp")
            else:
                self._speed_stamp = self._speed_advanced = self._speed_received = None

            if snapshot["length"] is not None:
                self._mileage = snapshot["length"], stamps["length"]
            elif errors.get("length") == "lio_mileage_storage_unavailable":
                self._mileage = None
            elif self._mileage is not None:
                snapshot["length"], stamps["length"] = self._mileage
                snapshot["source"] = "s10_motion_info+lio_xy_estimate"
                errors["length"] = "stale_lio_mileage"

            self._last, self._pose_at, self._imu_at = now, pose_at, imu_at
            self._samples += 1
            self._latest = snapshot
            self._updates.append((now, stamps.get("pose"), stamps.get("imu"),
                                  stamps.get("length") if "length" not in errors else None))
        return snapshot

    def _view(self, now):
        sample = copy.deepcopy(self._latest)
        errors = sample["errors"]
        if self._last is not None and now - self._last > MAX_AGE_S:
            self._clear_speed(sample, "stale_motion_info")
        if self._pose_at is not None and now - self._pose_at > MAX_AGE_S:
            sample.update(available=False, position=None, rpy=None, displacement=None,
                          pose_source=None, frame_id=None, child_frame_id=None)
            errors["pose"] = "stale_odometry_pose"
            if sample["length"] is not None:
                errors["length"] = "stale_lio_mileage"
        if self._imu_at is not None and now - self._imu_at > IMU_AGE_S:
            sample["imu"] = {"available": False}
            errors["imu"] = "stale_chassis_imu"
        return sample

    def read(self, *, timeout_only=False):
        with self._lock:
            now = time.monotonic()
            if timeout_only and self._last is not None and now - self._last <= MAX_AGE_S:
                return None
            return self._view(now)

    def info(self):
        with self._lock:
            now = time.monotonic()
            view = self._view(now)
            age = None if self._last is None else max(0, round(1000 * (now - self._last)))
            recent = [r for r in self._updates if now - r[0] <= 2.]

            def rate(index):
                if len(recent) < 2 or age is None or age > MAX_AGE_S * 1000:
                    return 0.
                times = [r[0] for i, r in enumerate(recent)
                         if r[index] is not None and (not i or r[index] != recent[i-1][index])]
                if len(times) < 2 or now - times[-1] > MAX_AGE_S or times[-1] <= times[0]:
                    return 0.
                return round((len(times)-1)/(times[-1]-times[0]), 2)

            return {
                "state": ("waiting" if not self._samples else
                          "running" if view["available"] else "error"),
                "available": view["available"], "samples": self._samples,
                "last_sample_ago_ms": age, "errors": view["errors"],
                "sampling": {"transport": "ros2", "pose_speed_hz": rate(0),
                             "pose_hz": rate(1), "imu_hz": rate(2), "length_hz": rate(3)},
            }
