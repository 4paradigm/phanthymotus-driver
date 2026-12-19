"""Dynamic `motus.camera_mount/1` for the Go2 RealSense depth stream.

Follows `deep_robotics/s10_pro/front_depth.py`: every published depth frame is
paired, under the same stamp, with a ground-projected `base_link <- optical`
transform, so navi can drop floor pixels by height (`body_z > 0.20 m`). A dog
pitches as it walks; one static matrix would let the floor creep into the
corridor ahead, which is what stopped the Go2 at ~1.35 m with "前方被挡住了".

The transform is the measured camera mount (relative to the trunk centre, the
Go2 `base_link`), levelled by the live IMU roll/pitch and lifted by the live
`body_height`, both from `rt/sportmodestate`. A missing, stale or implausible
pose is published as `status: "unavailable"` rather than guessed.

The mount itself must be measured on the robot (`realsense_mount` in
config.yaml). Until it is, no mount is declared and navi stays in 2D mode,
saying so in `degraded`.
"""
from __future__ import annotations

import math
import threading
import time

SCHEMA = "motus.camera_mount/1"
VERSION = "1"
SOURCE = "go2_sportmodestate_body_height_imu"
#: The capture process maps RealSense global-time stamps onto this clock.
CLOCK_ID = "go2_realsense_global_time_host_realtime"
# Estimated freshness limit, not a measured synchronization guarantee. Compare
# DDS receipt with mapped capture time (both host realtime). At USB 2's 6 fps
# a single queued frame (~167 ms) can exceed it even with a live pose feed.
# Reject that pairing rather than projecting with a potentially newer attitude.
MAX_POSE_SKEW_NS = 100_000_000
#: A standing Go2 carries its trunk ~0.3 m up; below this it is lying down.
MIN_BODY_HEIGHT_M = 0.10
MAX_BODY_HEIGHT_M = 0.60

_FIELDS = ("forward_m", "left_m", "up_m", "pitch_down_deg")


def parse_config(raw):
    """Validated mount, or None when it has not been measured yet."""
    if raw is None:
        return None
    if not isinstance(raw, dict):
        raise ValueError("realsense_mount must be a mapping")
    unknown = set(raw).difference(_FIELDS, {"measured_on"})
    if unknown:
        raise ValueError("Unknown realsense_mount fields: " + ", ".join(sorted(map(str, unknown))))
    out = {}
    for key in _FIELDS:
        value = raw.get(key)
        if isinstance(value, bool) or not isinstance(value, (int, float)) or not math.isfinite(value):
            raise ValueError(f"realsense_mount.{key} must be a finite number")
        out[key] = float(value)
    for key in ("forward_m", "left_m", "up_m"):
        if abs(out[key]) > 1.0:
            raise ValueError(f"realsense_mount.{key} must be within 1 m of the trunk centre")
    if not -90.0 <= out["pitch_down_deg"] <= 90.0:
        raise ValueError("realsense_mount.pitch_down_deg must be within [-90, 90]")
    measured_on = raw.get("measured_on")
    if not isinstance(measured_on, str) or not measured_on.strip():
        raise ValueError("realsense_mount.measured_on must record when the mount was measured")
    out["measured_on"] = measured_on.strip()
    return out


def _matmul(a, b):
    return [[sum(a[i][k] * b[k][j] for k in range(3)) for j in range(3)] for i in range(3)]


def body_from_optical(mount):
    """4x4 `base_link <- camera_optical` for a forward camera pitched down.

    Optical axes are x right, y down, z forward; body axes are x forward,
    y left, z up. Roll and yaw of the mount are taken as zero.
    """
    p = math.radians(mount["pitch_down_deg"])
    cp, sp = math.cos(p), math.sin(p)
    level = [[0., 0., 1.], [-1., 0., 0.], [0., -1., 0.]]
    pitch_down = [[cp, 0., sp], [0., 1., 0.], [-sp, 0., cp]]
    r = _matmul(pitch_down, level)
    t = (mount["forward_m"], mount["left_m"], mount["up_m"])
    return [[*r[0], t[0]], [*r[1], t[1]], [*r[2], t[2]], [0., 0., 0., 1.]]


def ground_projected(body_from_camera, height_m, roll_rad, pitch_rad):
    """Level the trunk-frame transform by roll/pitch and lift it by body height.

    Same composition as s10's `_ground_body_from_camera`:
    `R_level_from_body = R_y(pitch) @ R_x(roll)` moves gravity onto -Z, and the
    trunk centre sits `height_m` above the ground projection.
    """
    r_bc = [row[:3] for row in body_from_camera[:3]]
    t_bc = [row[3] for row in body_from_camera[:3]]
    cr, sr = math.cos(roll_rad), math.sin(roll_rad)
    cp, sp = math.cos(pitch_rad), math.sin(pitch_rad)
    r_lv = [[cp, sp * sr, sp * cr], [0., cr, -sr], [-sp, cp * sr, cp * cr]]
    r = _matmul(r_lv, r_bc)
    t = [sum(r_lv[i][k] * t_bc[k] for k in range(3)) + (float(height_m) if i == 2 else 0.)
         for i in range(3)]
    return [[*r[0], t[0]], [*r[1], t[1]], [*r[2], t[2]], [0., 0., 0., 1.]]


def declaration(*, topic, frame_id, epoch):
    """The `vendor.body_mount` entry of the depth `camera_info`."""
    return {
        "schema": SCHEMA, "mode": "dynamic", "topic": topic, "length_unit": "m",
        "transform_direction": "body_from_camera", "parent_frame": "base_link",
        "origin": "ground_projected", "child_frame": frame_id,
        "epoch": epoch, "version": VERSION, "accuracy_validated": False,
    }


def sample(*, frame_id, epoch, stamp_ns, body_from_camera, pose, reason=None):
    """One per-frame message from the pose and reason returned by PoseCache.at()."""
    payload = {
        "schema": SCHEMA, "mode": "dynamic", "length_unit": "m",
        "transform_direction": "body_from_camera", "parent_frame": "base_link",
        "origin": "ground_projected", "child_frame": frame_id,
        "epoch": epoch, "version": VERSION, "clock_id": CLOCK_ID,
        "stamp_ns": stamp_ns, "stamp_source": "measurement" if stamp_ns else "unavailable",
    }
    if pose is None:
        payload["status"] = "unavailable"
        payload["reason"] = reason or "missing or stale body height or IMU attitude"
        return payload
    payload.update(
        status="available", source=SOURCE, accuracy_validated=False,
        matrix=ground_projected(body_from_camera, pose["height_m"],
                                pose["roll_rad"], pose["pitch_rad"]))
    return payload


class PoseCache:
    """Latest trunk pose from `rt/sportmodestate`, read by the capture loop."""

    def __init__(self, clock=time.time_ns):
        self._clock = clock
        self._lock = threading.Lock()
        self._pose = None

    def on_state(self, msg):
        """DDS callback: keep only plausible poses, stamped on receipt."""
        try:
            height = float(msg.body_height)
            roll, pitch = float(msg.imu_state.rpy[0]), float(msg.imu_state.rpy[1])
        except Exception:                                     # noqa: BLE001
            return
        if not all(map(math.isfinite, (height, roll, pitch))):
            return
        pose = {"height_m": height, "roll_rad": roll, "pitch_rad": pitch,
                "stamp_ns": self._clock()}
        with self._lock:
            self._pose = pose

    def at(self, stamp_ns):
        """The pose for a frame captured at `stamp_ns`, or (None, reason)."""
        with self._lock:
            pose = self._pose
        if pose is None:
            return None, "no rt/sportmodestate received"
        if abs(pose["stamp_ns"] - stamp_ns) > MAX_POSE_SKEW_NS:
            return None, "body pose is stale relative to the depth frame"
        if not MIN_BODY_HEIGHT_M <= pose["height_m"] <= MAX_BODY_HEIGHT_M:
            return None, f"body_height {pose['height_m']:.2f} m is not a standing pose"
        return pose, None
