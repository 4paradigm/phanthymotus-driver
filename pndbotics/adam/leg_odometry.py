"""Kinematic leg odometry for PNDbotics Adam Pro (31-DOF).

Estimates body-frame linear velocity, angular velocity, stance foot contact,
and accumulated displacement from ``rt/lowstate`` (12 leg joint angles + IMU
quaternion/gyroscope) using the exact leg kinematic chains from
``resource/adam_pro.urdf`` (including the tilted +/-0.61087 rad hip origins).

Read-only sensor module: never publishes ``rt/lowcmd`` and is safe to run
alongside RL locomotion to provide dead-reckoning fallback when visual
odometry degrades. Emits synchronized dual outputs: flat scalar ``data/json``
for dashboard tile rendering (like ``imu``) and standard ``motus.odom/1``
on ``state/odom`` for Agent Core odometry consumers.
"""

from __future__ import annotations

import json
import logging
from logging.handlers import RotatingFileHandler
import math
from pathlib import Path
import queue
import threading
import time
import uuid

from common import odom as _odom

# Exact URDF kinematic chains from pndbotics/adam/resource/adam_pro.urdf
# Each entry: (joint_name, motor_index, xyz_m, rpy_rad, axis_xyz)
LEG_CHAINS: dict[str, tuple[tuple[str, int, tuple[float, float, float], tuple[float, float, float], tuple[float, float, float]], ...]] = {
    "left": (
        ("hipPitch_Left", 0, (0.0, 0.096192, -0.033241), (-0.61087, 0.0, 0.0), (0.0, 1.0, 0.0)),
        ("hipRoll_Left", 1, (-0.0255, 0.069, 0.0), (0.61087, 0.0, 0.0), (1.0, 0.0, 0.0)),
        ("hipYaw_Left", 2, (0.044, 0.0, -0.0525), (0.0, 0.0, 0.0), (0.0, 0.0, 1.0)),
        ("kneePitch_Left", 3, (0.0, -0.0355, -0.369), (0.0, 0.0, 0.0), (0.0, 1.0, 0.0)),
        ("anklePitch_Left", 4, (0.0, 0.0, -0.37), (0.0, 0.0, 0.0), (0.0, 1.0, 0.0)),
        ("ankleRoll_Left", 5, (0.0, 0.0, 0.0), (0.0, 0.0, 0.0), (1.0, 0.0, 0.0)),
    ),
    "right": (
        ("hipPitch_Right", 6, (0.0, -0.096192, -0.033241), (0.61087, 0.0, 0.0), (0.0, 1.0, 0.0)),
        ("hipRoll_Right", 7, (-0.0255, -0.069, 0.0), (-0.61087, 0.0, 0.0), (1.0, 0.0, 0.0)),
        ("hipYaw_Right", 8, (0.044, 0.0, -0.0525), (0.0, 0.0, 0.0), (0.0, 0.0, 1.0)),
        ("kneePitch_Right", 9, (0.0, 0.0355, -0.369), (0.0, 0.0, 0.0), (0.0, 1.0, 0.0)),
        ("anklePitch_Right", 10, (0.0, 0.0, -0.37), (0.0, 0.0, 0.0), (0.0, 1.0, 0.0)),
        ("ankleRoll_Right", 11, (0.0, 0.0, 0.0), (0.0, 0.0, 0.0), (1.0, 0.0, 0.0)),
    ),
}

# Representative sole contact point in toeLeft/toeRight frame.
SOLE_POINT_M = (0.0375, 0.0, -0.055)

# Stance-foot selection thresholds.
# Primary cue: the stance foot is stationary in the world, so its implied body
# displacement magnitude is smallest (same principle as noetix/bumi).
# Secondary cue: when one foot is clearly lifted above the other (> 3 cm), the
# lower foot is preferred.
SWING_DELTA_RATIO = 1.5
SWING_DELTA_EPS_M = 0.002
CLEAR_LIFT_Z_M = 0.030

# Reject single-step jumps above this distance as sensor glitches / resets.
MAX_STEP_DELTA_M = 0.25
# Minimum anchor-to-anchor XY displacement (m) before adding to scalar distance_m.
# Using an anchor point filters stationary encoder jitter without dropping slow walking.
DISTANCE_DEADBAND_M = 0.002
# Gaps wider than this reset the kinematic reference and stop stale publishing.
MAX_DT_S = 0.5
MIN_DT_S = 1e-4

# Valid IMU quaternion norm envelope; zero / degenerate quaternions are rejected
# instead of silently snapping to identity yaw=0.
MIN_QUAT_NORM = 0.5
MAX_QUAT_NORM = 1.5

Mat3 = tuple[tuple[float, float, float], tuple[float, float, float], tuple[float, float, float]]
Vec3 = tuple[float, float, float]


def _mat_mul(a: Mat3, b: Mat3) -> Mat3:
    return (
        (
            a[0][0] * b[0][0] + a[0][1] * b[1][0] + a[0][2] * b[2][0],
            a[0][0] * b[0][1] + a[0][1] * b[1][1] + a[0][2] * b[2][1],
            a[0][0] * b[0][2] + a[0][1] * b[1][2] + a[0][2] * b[2][2],
        ),
        (
            a[1][0] * b[0][0] + a[1][1] * b[1][0] + a[1][2] * b[2][0],
            a[1][0] * b[0][1] + a[1][1] * b[1][1] + a[1][2] * b[2][1],
            a[1][0] * b[0][2] + a[1][1] * b[1][2] + a[1][2] * b[2][2],
        ),
        (
            a[2][0] * b[0][0] + a[2][1] * b[1][0] + a[2][2] * b[2][0],
            a[2][0] * b[0][1] + a[2][1] * b[1][1] + a[2][2] * b[2][1],
            a[2][0] * b[0][2] + a[2][1] * b[1][2] + a[2][2] * b[2][2],
        ),
    )


def _mat_vec(m: Mat3, v: Vec3) -> Vec3:
    return (
        m[0][0] * v[0] + m[0][1] * v[1] + m[0][2] * v[2],
        m[1][0] * v[0] + m[1][1] * v[1] + m[1][2] * v[2],
        m[2][0] * v[0] + m[2][1] * v[1] + m[2][2] * v[2],
    )


def _mat_T_vec(m: Mat3, v: Vec3) -> Vec3:
    return (
        m[0][0] * v[0] + m[1][0] * v[1] + m[2][0] * v[2],
        m[0][1] * v[0] + m[1][1] * v[1] + m[2][1] * v[2],
        m[0][2] * v[0] + m[1][2] * v[1] + m[2][2] * v[2],
    )


def _rot_rpy(roll: float, pitch: float, yaw: float) -> Mat3:
    cr, sr = math.cos(roll), math.sin(roll)
    cp, sp = math.cos(pitch), math.sin(pitch)
    cy, sy = math.cos(yaw), math.sin(yaw)
    return (
        (cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr),
        (sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr),
        (-sp, cp * sr, cp * cr),
    )


def _rot_axis(axis: Vec3, angle: float) -> Mat3:
    ax, ay, az = axis
    c = math.cos(angle)
    s = math.sin(angle)
    t = 1.0 - c
    return (
        (t * ax * ax + c, t * ax * ay - s * az, t * ax * az + s * ay),
        (t * ax * ay + s * az, t * ay * ay + c, t * ay * az - s * ax),
        (t * ax * az - s * ay, t * ay * az + s * ax, t * az * az + c),
    )


def normalize_quaternion(w: float, x: float, y: float, z: float) -> tuple[float, float, float, float] | None:
    """Validate and normalize a quaternion, returning None for invalid/zero input."""
    if not (math.isfinite(w) and math.isfinite(x) and math.isfinite(y) and math.isfinite(z)):
        return None
    norm = math.sqrt(w * w + x * x + y * y + z * z)
    if not math.isfinite(norm) or norm < MIN_QUAT_NORM or norm > MAX_QUAT_NORM:
        return None
    return (w / norm, x / norm, y / norm, z / norm)


def quat_to_rot_matrix(w: float, x: float, y: float, z: float) -> Mat3 | None:
    """Convert quaternion (w, x, y, z) to body-to-world rotation matrix, or None if invalid."""
    q = normalize_quaternion(w, x, y, z)
    if q is None:
        return None
    w, x, y, z = q
    return (
        (1.0 - 2.0 * (y * y + z * z), 2.0 * (x * y - z * w), 2.0 * (x * z + y * w)),
        (2.0 * (x * y + z * w), 1.0 - 2.0 * (x * x + z * z), 2.0 * (y * z - x * w)),
        (2.0 * (x * z - y * w), 2.0 * (y * z + x * w), 1.0 - 2.0 * (x * x + y * y)),
    )


def quat_to_yaw(w: float, x: float, y: float, z: float) -> float | None:
    q = normalize_quaternion(w, x, y, z)
    if q is None:
        return None
    w, x, y, z = q
    return math.atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z))


def foot_position_body(side: str, joint_q: list[float] | tuple[float, ...]) -> Vec3:
    """Compute sole contact point in pelvis (body) frame for left or right leg."""
    rot: Mat3 = ((1.0, 0.0, 0.0), (0.0, 1.0, 0.0), (0.0, 0.0, 1.0))
    px, py, pz = 0.0, 0.0, 0.0
    for _, idx, xyz, rpy, axis in LEG_CHAINS[side]:
        dx, dy, dz = _mat_vec(rot, xyz)
        px += dx
        py += dy
        pz += dz
        if rpy != (0.0, 0.0, 0.0):
            rot = _mat_mul(rot, _rot_rpy(*rpy))
        rot = _mat_mul(rot, _rot_axis(axis, float(joint_q[idx])))
    sx, sy, sz = _mat_vec(rot, SOLE_POINT_M)
    return (px + sx, py + sy, pz + sz)


def odom_interface(rate_hz: float = 10.0) -> dict:
    """Return the validated ``motus.odom/1`` interface declaration."""
    return _odom.build_interface(
        provides=_odom.AXES,
        frame=_odom.BODY_FRAME,
        rate_hz=float(rate_hz),
        pose_drift="unbounded",
        timing={"stamp_source": "received"},
    )


def _select_stance(dl: Vec3, dr: Vec3, left_z: float, right_z: float) -> tuple[str, dict, Vec3]:
    """Select stance foot using implied displacement magnitude + height consistency.

    A swing foot moves rapidly relative to the pelvis while the stance foot is
    anchored to the ground; choosing the foot with smaller world displacement
    (and preferring the lower foot when clearly lifted) avoids treating a swing
    foot as the stance reference.
    """
    norm_l = math.sqrt(dl[0] ** 2 + dl[1] ** 2 + dl[2] ** 2)
    norm_r = math.sqrt(dr[0] ** 2 + dr[1] ** 2 + dr[2] ** 2)
    z_diff = left_z - right_z

    if z_diff <= -CLEAR_LIFT_Z_M:
        return "left", {"left": True, "right": False, "stance": "left"}, dl
    if z_diff >= CLEAR_LIFT_Z_M:
        return "right", {"left": False, "right": True, "stance": "right"}, dr

    # Both feet are near ground height: pick the foot with smaller motion if
    # one is clearly swinging faster than the other.
    if norm_r > max(SWING_DELTA_EPS_M, norm_l * SWING_DELTA_RATIO):
        return "left", {"left": True, "right": False, "stance": "left"}, dl
    if norm_l > max(SWING_DELTA_EPS_M, norm_r * SWING_DELTA_RATIO):
        return "right", {"left": False, "right": True, "stance": "right"}, dr

    avg = (0.5 * (dl[0] + dr[0]), 0.5 * (dl[1] + dr[1]), 0.5 * (dl[2] + dr[2]))
    return "both", {"left": True, "right": True, "stance": "both"}, avg


class AdamLegOdometry:
    """Stateful kinematic leg-odometry integrator for Adam Pro."""

    def __init__(self, rate_hz: float = 10.0):
        self._rate_hz = float(rate_hz)
        self._lock = threading.Lock()
        self._reset_locked()

    def _reset_locked(self):
        self._prev_t_s: float | None = None
        self._prev_feet_world: dict[str, Vec3] | None = None
        self._origin_yaw: float | None = None
        self._x = 0.0
        self._y = 0.0
        self._z = 0.0
        self._yaw = 0.0
        self._distance = 0.0
        self._last_dist_x = 0.0
        self._last_dist_y = 0.0
        self._stance = "unknown"
        self._contact = {"left": False, "right": False, "stance": "unknown"}
        self._twist_window: list[list[float | None]] = []
        self._latest_stamp_ms: int | None = None
        self._latest_update_s: float | None = None
        self._dirty = False
        self._sample_count = 0

    def pause(self):
        """Pause kinematic integration while preserving accumulated pose.

        Clears the previous foot reference and twist window so any motion while
        stopped cannot be integrated or cause a velocity spike upon restart.
        """
        with self._lock:
            self._prev_t_s = None
            self._prev_feet_world = None
            self._twist_window.clear()
            self._dirty = False

    def update(self, motor_q: list[float], quat_wxyz: tuple[float, float, float, float],
               gyro_xyz: tuple[float, float, float] | None,
               timestamp_s: float, stamp_ms: int) -> bool:
        """Ingest one lowstate sample. Returns False and ignores invalid frames."""
        if len(motor_q) < 12 or not all(math.isfinite(motor_q[i]) for i in range(12)):
            return False
        if len(quat_wxyz) != 4:
            return False
        if not math.isfinite(timestamp_s):
            return False

        rot_wb = quat_to_rot_matrix(*quat_wxyz)
        raw_yaw = quat_to_yaw(*quat_wxyz)
        if rot_wb is None or raw_yaw is None:
            return False

        left_body = foot_position_body("left", motor_q)
        right_body = foot_position_body("right", motor_q)
        left_world = _mat_vec(rot_wb, left_body)
        right_world = _mat_vec(rot_wb, right_body)

        wx = wy = wz = None
        if gyro_xyz is not None and len(gyro_xyz) >= 3:
            if all(math.isfinite(gyro_xyz[i]) for i in range(3)):
                wx, wy, wz = float(gyro_xyz[0]), float(gyro_xyz[1]), float(gyro_xyz[2])

        with self._lock:
            if self._origin_yaw is None:
                self._origin_yaw = raw_yaw
            self._yaw = math.atan2(
                math.sin(raw_yaw - self._origin_yaw),
                math.cos(raw_yaw - self._origin_yaw),
            )
            self._latest_stamp_ms = int(stamp_ms)
            self._latest_update_s = float(timestamp_s)
            self._dirty = True
            self._sample_count += 1

            vx = vy = vz = None
            if self._prev_t_s is not None and self._prev_feet_world is not None:
                dt = timestamp_s - self._prev_t_s
                if MIN_DT_S <= dt <= MAX_DT_S:
                    prev_l = self._prev_feet_world["left"]
                    prev_r = self._prev_feet_world["right"]
                    dl = (prev_l[0] - left_world[0], prev_l[1] - left_world[1], prev_l[2] - left_world[2])
                    dr = (prev_r[0] - right_world[0], prev_r[1] - right_world[1], prev_r[2] - right_world[2])
                    stance, contact, delta_w = _select_stance(dl, dr, left_world[2], right_world[2])
                    self._stance = stance
                    self._contact = contact

                    step_norm = math.sqrt(delta_w[0] ** 2 + delta_w[1] ** 2 + delta_w[2] ** 2)
                    if step_norm <= MAX_STEP_DELTA_M:
                        cy = math.cos(-self._origin_yaw)
                        sy = math.sin(-self._origin_yaw)
                        dx_rel = cy * delta_w[0] - sy * delta_w[1]
                        dy_rel = sy * delta_w[0] + cy * delta_w[1]
                        self._x += dx_rel
                        self._y += dy_rel
                        self._z += delta_w[2]
                        seg_xy = math.hypot(
                            self._x - self._last_dist_x,
                            self._y - self._last_dist_y,
                        )
                        if seg_xy >= DISTANCE_DEADBAND_M:
                            self._distance += seg_xy
                            self._last_dist_x = self._x
                            self._last_dist_y = self._y

                        vel_b = _mat_T_vec(rot_wb, (delta_w[0] / dt, delta_w[1] / dt, delta_w[2] / dt))
                        vx, vy, vz = vel_b
            else:
                z_diff = left_world[2] - right_world[2]
                if z_diff <= -CLEAR_LIFT_Z_M:
                    self._stance, self._contact = "left", {"left": True, "right": False, "stance": "left"}
                elif z_diff >= CLEAR_LIFT_Z_M:
                    self._stance, self._contact = "right", {"left": False, "right": True, "stance": "right"}
                else:
                    self._stance, self._contact = "both", {"left": True, "right": True, "stance": "both"}

            self._prev_t_s = timestamp_s
            self._prev_feet_world = {"left": left_world, "right": right_world}
            self._twist_window.append([vx, vy, vz, wx, wy, wz])
            if len(self._twist_window) > 32:
                self._twist_window = self._twist_window[-32:]
        return True

    def build_samples(self, now_s: float | None = None) -> tuple[dict, dict] | None:
        """Drain new samples into ``(flat_json, motus_odom_v1)``, or None when stale/empty."""
        with self._lock:
            if not self._dirty or self._latest_stamp_ms is None or self._latest_update_s is None:
                return None
            if now_s is not None and (now_s - self._latest_update_s) > MAX_DT_S:
                self._dirty = False
                self._twist_window.clear()
                return None
            window_count = len(self._twist_window)
            twist = _odom.mean_twist(self._twist_window)
            self._twist_window.clear()
            self._dirty = False
            pose_x = round(self._x, 4)
            pose_y = round(self._y, 4)
            pose_z = round(self._z, 4)
            yaw_rad = round(self._yaw, 4)
            yaw_deg = round(math.degrees(self._yaw), 2)
            distance_m = round(self._distance, 4)
            flat_sample = {
                "pose_m_x": pose_x,
                "pose_m_y": pose_y,
                "pose_m_z": pose_z,
                "yaw_deg": yaw_deg,
                "yaw_rad": yaw_rad,
                "distance_m": distance_m,
                "linear_vel_m_s_x": round(twist[0], 4) if twist[0] is not None else None,
                "linear_vel_m_s_y": round(twist[1], 4) if twist[1] is not None else None,
                "linear_vel_m_s_z": round(twist[2], 4) if twist[2] is not None else None,
                "angular_vel_rad_s_x": round(twist[3], 4) if twist[3] is not None else None,
                "angular_vel_rad_s_y": round(twist[4], 4) if twist[4] is not None else None,
                "angular_vel_rad_s_z": round(twist[5], 4) if twist[5] is not None else None,
                "contact_stance": self._stance,
                "contact_left": bool(self._contact["left"]),
                "contact_right": bool(self._contact["right"]),
                "samples": window_count,
                "stamp_ms": self._latest_stamp_ms,
            }
            odom_sample = _odom.build_sample(
                stamp_ms=self._latest_stamp_ms,
                twist=twist,
                frame=_odom.BODY_FRAME,
                pose={"x": pose_x, "y": pose_y, "z": pose_z, "yaw": yaw_rad},
                contact=dict(self._contact),
                vendor={
                    "source": "adam_pro_kinematics",
                    "distance_m": distance_m,
                    "yaw_deg": yaw_deg,
                    "samples": window_count,
                    "accuracy_validated": False,
                },
            )
            return flat_sample, odom_sample


class LegStateReader:
    """Dedicated read-only participant. Never reinitialize the SDK singleton."""

    def __init__(self, interface, shared_domain):
        from cyclonedds.domain import Domain, DomainParticipant
        from pndbotics_sdk_py.core.channel import Channel
        from pndbotics_sdk_py.core.channel_config import ChannelConfigAutoDetermine, ChannelConfigHasInterface
        from pndbotics_sdk_py.idl.pnd_adam.msg.dds_ import LowState_

        # Cyclone only permits one Domain instance per ID in this process.
        self._domain = None
        if shared_domain != 0:
            config = (ChannelConfigHasInterface.replace("$__IF_NAME__$", interface)
                      if interface else ChannelConfigAutoDetermine)
            self._domain = Domain(0, config)
        self._participant = DomainParticipant(0)
        self._channel = Channel(self._participant, "rt/lowstate", LowState_)
        self._channel.SetReader()

    def read(self):
        return self._channel.Read(timeout=0.2)

    def close(self):
        self._channel.CloseReader()


class _OdomFile(RotatingFileHandler):
    def handleError(self, record):
        # Propagate writes/rollover failures to the logger worker only.
        raise


class OdomRecorder:
    """Bounded, nonblocking JSONL sink for the same samples shown in the UI."""

    def __init__(self, path, max_bytes=16 * 1024 * 1024, backups=3):
        self.path = Path(path)
        self.session = uuid.uuid4().hex
        self.dropped = 0
        self.last_stamp_ms = None
        self._limit = max_bytes
        self._backups = backups
        self._queue = queue.Queue(maxsize=256)
        self._closing = threading.Event()
        self._thread = threading.Thread(target=self._write, name="adam_odom_log", daemon=True)
        self._thread.start()

    def submit(self, sample):
        if self._closing.is_set():
            return
        try:
            self._queue.put_nowait(dict(sample, session_id=self.session, dds_domain_id=0))
        except queue.Full:
            self.dropped += 1

    def _write(self):
        sink = None
        retry_at = 0.0
        try:
            while not self._closing.is_set() or not self._queue.empty():
                try:
                    row = self._queue.get(timeout=0.2)
                except queue.Empty:
                    continue
                if time.monotonic() < retry_at:
                    self.dropped += 1
                    continue
                try:
                    if sink is None:
                        self.path.parent.mkdir(parents=True, exist_ok=True)
                        sink = _OdomFile(self.path, maxBytes=self._limit,
                                         backupCount=self._backups, encoding="utf-8")
                    line = json.dumps(row, allow_nan=False, separators=(",", ":"))
                    sink.emit(logging.LogRecord("leg_odometry", logging.INFO, "", 0, line, (), None))
                    self.last_stamp_ms = row["stamp_ms"]
                except (OSError, ValueError, TypeError) as exc:
                    self.dropped += 1
                    retry_at = time.monotonic() + 5
                    logging.getLogger(__name__).warning("Leg odometry recording failed: %s", exc)
        finally:
            if sink is not None:
                sink.close()

    def close(self):
        self._closing.set()
        self._thread.join(timeout=2)
