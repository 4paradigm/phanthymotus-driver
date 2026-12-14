"""RobotEra Q5's D455 camera geometry declarations (`motus.camera/1`).

Kept free of ``rclpy`` imports (following ``noetix/bumi/camera_specs.py``) so
unit tests verify these declarations on any host without ROS installed.

Q5 launches its Intel RealSense D455 at ``848x480x30`` for both color and
aligned-to-color depth (``robotera/q5_bundle/config.yaml``). When downstream
``vop`` / ``visual_depth`` / ``measure`` receive no ``camera_info``, they fall
back to a 640x480 assumption — producing a 1.325x horizontal box shift and
``?x?cm`` unknown dimensions in ``measure/view``.
"""

from __future__ import annotations

import math
import re

# Intel RealSense D455 RGB datasheet FOV (full angle, degrees, 16:10 1280x800
# native sensor). Used only as a pre-stream fallback before live CameraInfo K
# arrives from `/camera/camera/color/camera_info`.
_RGB_FULL_H_DEG = 90.0
_RGB_FULL_V_DEG = 65.0

_DEFAULT_WIDTH = 848
_DEFAULT_HEIGHT = 480

SPECS = {
    "camera_rgb": {
        "id": "robotera/q5/camera_rgb",
        "pipeline": ["robotera/q5/camera_rgb"],
        "vendor": {
            "note": (
                "Intel D455 datasheet nominal RGB FOV 90x65 deg (16:10 sensor); "
                "pre-stream fallback derives aspect-cropped angles from the "
                "configured profile and is replaced by live /camera/camera/color/camera_info "
                "intrinsics (K/D) once RealSense publishes."
            ),
        },
    },
    "camera_depth": {
        # Aligned depth uses the RGB optical grid so downstream consumers join
        # VOP detections and depth samples under one camera identity.
        "id": "robotera/q5/camera_rgb",
        "pipeline": [
            "robotera/q5/camera_depth_sensor",
            "realsense/align-to-color",
            "robotera/q5/camera_rgb",
        ],
        "vendor": {
            "note": (
                "Aligned depth is reprojected onto the D455 RGB pixel grid "
                "(aligned_depth_to_color); geometry matches camera_rgb."
            ),
            "depth_aligned_to": "color",
        },
    },
}


def _half(full_deg: float) -> float:
    return math.radians(full_deg) / 2.0


def parse_profile_size(profile: str | None) -> tuple[int, int]:
    """Parse ``'WxHxFPS'`` into ``(width, height)``, defaulting to 848x480."""
    if isinstance(profile, str):
        match = re.fullmatch(r"\s*(\d+)x(\d+)(?:x\d+)?\s*", profile)
        if match:
            width, height = int(match.group(1)), int(match.group(2))
            if width > 0 and height > 0:
                return width, height
    return _DEFAULT_WIDTH, _DEFAULT_HEIGHT


def _cropped_half_fovs(width: int, height: int) -> tuple[float, float]:
    """Derive aspect-cropped horizontal/vertical half-FOVs from D455 90x65 deg.

    On the 16:10 D455 RGB sensor:
    - Wider modes such as 848x480 (16:9) keep horizontal FOV (~90 deg) and crop vertically.
    - Narrower modes such as 640x480 (4:3) keep vertical FOV (~65 deg) and crop horizontally.
    """
    tan_h_native = math.tan(_half(_RGB_FULL_H_DEG))
    tan_v_native = math.tan(_half(_RGB_FULL_V_DEG))
    native_aspect = tan_h_native / tan_v_native
    target_aspect = width / float(height)
    if target_aspect >= native_aspect:
        half_h = _half(_RGB_FULL_H_DEG)
        half_v = math.atan(tan_h_native / target_aspect)
    else:
        half_v = _half(_RGB_FULL_V_DEG)
        half_h = math.atan(tan_v_native * target_aspect)
    return half_h, half_v


def _is_finite_number(value) -> bool:
    return (
        isinstance(value, (int, float))
        and not isinstance(value, bool)
        and math.isfinite(float(value))
    )


def intrinsics_from_ros_camera_info(msg) -> dict | None:
    """Extract normalized intrinsics from a ``sensor_msgs/CameraInfo`` message."""
    if msg is None:
        return None
    width = getattr(msg, "width", None)
    height = getattr(msg, "height", None)
    k_raw = getattr(msg, "k", None)
    if k_raw is None:
        k_raw = getattr(msg, "K", None)
    if not _is_finite_number(width) or not _is_finite_number(height):
        return None
    width_i, height_i = int(width), int(height)
    if width_i <= 0 or height_i <= 0 or k_raw is None:
        return None
    try:
        k = [float(v) for v in k_raw]
    except (TypeError, ValueError):
        return None
    if len(k) != 9 or not all(math.isfinite(v) for v in k):
        return None
    fx, ppx, fy, ppy = k[0], k[2], k[4], k[5]
    if fx <= 0.0 or fy <= 0.0:
        return None
    d_raw = getattr(msg, "d", None)
    if d_raw is None:
        d_raw = getattr(msg, "D", None)
    coeffs: list[float] = []
    if d_raw is not None:
        try:
            coeffs = [float(v) for v in d_raw]
        except (TypeError, ValueError):
            coeffs = []
        if not all(math.isfinite(v) for v in coeffs):
            coeffs = []
    model = str(getattr(msg, "distortion_model", "") or "")
    return {
        "width": width_i,
        "height": height_i,
        "fx": fx,
        "fy": fy,
        "ppx": ppx,
        "ppy": ppy,
        "model": model,
        "coeffs": coeffs,
    }


def _from_intrinsics(spec: dict, intrinsics: dict) -> dict:
    width = intrinsics.get("width")
    height = intrinsics.get("height")
    fx = intrinsics.get("fx")
    fy = intrinsics.get("fy")
    ppx = intrinsics.get("ppx")
    ppy = intrinsics.get("ppy")
    if not all(_is_finite_number(v) for v in (width, height, fx, fy, ppx, ppy)):
        return {}
    if int(width) <= 0 or int(height) <= 0 or float(fx) <= 0.0 or float(fy) <= 0.0:
        return {}

    coeffs_raw = intrinsics.get("coeffs") or []
    try:
        coeffs = [float(c) for c in coeffs_raw]
    except (TypeError, ValueError):
        coeffs = []
    if not all(math.isfinite(c) for c in coeffs):
        coeffs = []

    model_name = str(intrinsics.get("model") or "")
    has_nonzero = any(abs(c) >= 1e-9 for c in coeffs)
    rectified = bool(coeffs) and not has_nonzero
    model = "pinhole" if (rectified or (not coeffs and model_name in ("none", ""))) else "unknown"

    vendor = dict(spec.get("vendor") or {})
    vendor["ros_distortion_model"] = model_name or "unspecified"
    return {
        "width": int(width),
        "height": int(height),
        "distortion_model": model,
        "D": coeffs or None,
        "K": [
            float(fx), 0.0, float(ppx),
            0.0, float(fy), float(ppy),
            0.0, 0.0, 1.0,
        ],
        "half_fov_rad": None,
        "half_fov_v_rad": None,
        "source": "derived-from-K",
        "measured_on": "RealSense D455, 运行时 CameraInfo 内参",
        "vendor": vendor,
    }


def declare(
    tool_name: str,
    topic: str,
    fmt: str,
    intrinsics: dict | None = None,
    color_profile: str | None = None,
) -> list[dict]:
    """Build ``motus.camera/1`` declarations for a Q5 camera tool's ``info()``."""
    from common.camera_info import build

    spec = SPECS.get(tool_name)
    if not spec:
        return []

    width, height = parse_profile_size(color_profile)
    half_h, half_v = _cropped_half_fovs(width, height)
    fields = {
        "width": width,
        "height": height,
        "half_fov_rad": half_h,
        "half_fov_v_rad": half_v,
        "source": "vendor-spec",
        "measured_on": "",
        "vendor": dict(spec.get("vendor") or {}),
    }
    if isinstance(intrinsics, dict):
        runtime = _from_intrinsics(spec, intrinsics)
        if runtime:
            fields.update(runtime)

    return [
        build(
            topic=topic,
            format=fmt,
            id=spec["id"],
            pipeline=spec.get("pipeline") or [spec["id"]],
            **fields,
        )
    ]


def safe_declare(
    tool_name: str,
    topic: str,
    fmt: str,
    intrinsics: dict | None = None,
    color_profile: str | None = None,
) -> list[dict]:
    """Best-effort wrapper around ``declare()`` for live ``info()`` handlers."""
    try:
        return declare(
            tool_name,
            topic,
            fmt,
            intrinsics=intrinsics,
            color_profile=color_profile,
        )
    except Exception as exc:  # noqa: BLE001
        print(f"[camera_specs] failed to build declaration for {tool_name}: {exc}", flush=True)
        return []
