"""On-demand RGB registration and stationary, time-bracketed wrist localization."""
import json
from pathlib import Path
import time

import cv2
import numpy as np

from .handeye import base_link6, transform, validate
from .inputs import _intrinsic, register_depth


def load_profile(directory, side, bus, serial):
    path = Path(directory) / f"wrist_{side}.json"
    try:
        profile = json.loads(path.read_text(encoding="utf-8"))
    except OSError as exc:
        raise ValueError("WRIST_CAMERA_REQUIRES_EYE_IN_HAND_CALIBRATION") from exc
    validate(profile, side, bus, serial)
    return profile


def align(pair, profile):
    """Use native 640x400 depth coordinates, never the padded canvas rows."""
    p = np.asarray(pair["factory"], float)
    native = pair["native"]
    if (p.shape != (30,) or not np.isfinite(p).all() or native.shape != (400, 640)
            or native.dtype != np.uint16 or pair["bgr"].shape != (480, 640, 3)):
        raise ValueError("INVALID_DC1_CALIBRATION_OR_FRAME")
    if not 0 <= pair["skew_ms"] <= 50:
        raise ValueError("WRIST_READ_SKEW")
    kd = _intrinsic([[p[0], 0, p[2]], [0, p[1], p[3]], [0, 0, 1]])
    if np.any(p[20:25]):
        raise ValueError("EXPECTED_RECTIFIED_DC1_DEPTH")
    extrinsic = transform(p[8:17].reshape(3, 3), p[17:20])
    k = _intrinsic(profile["K"])
    d = np.asarray(profile["D"], float)
    # A different sensor mode, lens or crop invalidates the measured optical model.
    if (not np.allclose([k[0, 0], k[1, 1]], p[4:6], rtol=0.08)
            or not np.allclose(k[:2, 2], p[6:8], atol=20, rtol=0)):
        raise ValueError("WRIST_RGB_INTRINSICS_MISMATCH")
    if d.shape != (5,) or not np.isfinite(d).all():
        raise ValueError("INVALID_WRIST_DISTORTION")
    rgb = cv2.cvtColor(cv2.undistort(pair["bgr"], k, d), cv2.COLOR_BGR2RGB)
    mm = register_depth(native, kd, k, extrinsic, rgb.shape[:2])
    if not mm.any():
        raise ValueError("NO_REGISTERED_DEPTH")
    return dict(pair, rgb=rgb, K=k, depth_mm=mm)


def _joints(arm):
    faults = arm.get("faults") or {}
    if (not arm.get("connected") or not arm.get("fresh") or arm.get("busy")
            or not 0 <= time.time() - arm["feedback_time"] < 0.2
            or faults.get("error_code") or faults.get("motor_faults")):
        raise ValueError("ARM_FEEDBACK_UNAVAILABLE")
    return np.asarray(arm["joints_deg"], float)


def stationary_pair(snapshot, camera):
    """Bound receive times by fresh feedback. No interpolation across moving poses."""
    before = snapshot()
    start = _joints(before)
    deadline = time.monotonic() + 1.25
    first = time.time_ns() + 150_000_000  # discard frames queued before settling
    while time.monotonic() < deadline:
        pair = camera()
        after = snapshot()
        end = _joints(after)
        if start.shape != (6,) or end.shape != (6,) or not np.allclose(start, end, atol=0.15, rtol=0):
            raise ValueError("HOLD_WRIST_STILL")
        if (first <= pair["stamp_ns"] <= pair["frames"][1] <= after["feedback_time"] * 1e9
                and 0 <= time.monotonic() - pair["received"] <= 0.45):
            return pair, after
        time.sleep(0.025)
    raise ValueError("NO_FRESH_BRACKETED_PAIR")


def locate(pair, arm, profile, pixel=None):
    pose = base_link6(arm["joints_deg"]) @ np.asarray(profile["link6_from_camera"])
    mm = pair["depth_mm"]
    result = dict(base_from_camera=pose.tolist(), valid_pixels=int(np.count_nonzero(mm)),
                  read_skew_ms=pair["skew_ms"], image_stamp_ns=str(pair["stamp_ns"]))
    if pixel is not None:
        if (not isinstance(pixel, list) or len(pixel) != 2 or any(type(i) is not int for i in pixel)
                or not 2 <= pixel[0] < 638 or not 2 <= pixel[1] < 478):
            raise ValueError("INVALID_WRIST_PIXEL")
        xy = cv2.undistortPoints(np.array([[pixel]], float), pair["K"], np.asarray(profile["D"]), P=pair["K"])
        u, v = np.rint(xy.ravel()).astype(int)
        if not 2 <= u < 638 or not 2 <= v < 478:
            raise ValueError("INVALID_WRIST_PIXEL")
        patch = mm[v-2:v+3, u-2:u+3]
        valid = patch[patch > 0]
        if valid.size < 15 or np.ptp(valid) > 30 or not mm[v, u]:
            raise ValueError("UNRELIABLE_WRIST_DEPTH")
        z = float(np.median(valid))
        xyz = np.linalg.solve(pair["K"], [u, v, 1]) * z
        result.update(pixel=pixel, depth_mm=z, base_xyz_mm=(pose @ np.r_[xyz, 1])[:3].tolist())
    return result
