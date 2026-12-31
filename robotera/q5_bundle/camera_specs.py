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
import zlib

import head_body_mount

# Intel RealSense D455 RGB datasheet FOV (full angle, degrees, 16:10 1280x800
# native sensor). Used only as a pre-stream fallback before live CameraInfo K
# arrives from `/camera/camera/color/camera_info`.
_RGB_FULL_H_DEG = 90.0
_RGB_FULL_V_DEG = 65.0

_DEFAULT_WIDTH = 848
_DEFAULT_HEIGHT = 480

# README_dev § Depth Rendering: image/depth-zlib carries no header dimensions;
# consumers (ActuCore navi and the dashboard DecompressionStream renderer)
# expect a 640x480 little-endian uint16 millimetre buffer.
DEPTH_CONTRACT_WIDTH = 640
DEPTH_CONTRACT_HEIGHT = 480
DEPTH_CONTRACT_SIZE = (DEPTH_CONTRACT_WIDTH, DEPTH_CONTRACT_HEIGHT)
DEPTH_ROS_FORMAT = "16UC1; compressedDepth zlib"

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
                "(aligned_depth_to_color) and published as 640x480 uint16 mm "
                "image/depth-zlib with scaled intrinsics matching camera_rgb's FOV."
            ),
            "depth_aligned_to": "color",
            "registration_to_color": "registered",
            "depth_unit": "mm",
            "depth_encoding": DEPTH_ROS_FORMAT,
        },
    },
}


def depth_to_contract(depth):
    """Nearest-neighbour resample of a (H, W) uint16 depth array to 640x480."""
    import numpy as np

    if depth.ndim != 2:
        raise ValueError(f"depth array must be 2-D, got shape {depth.shape}")
    height, width = depth.shape
    if height <= 0 or width <= 0:
        raise ValueError(f"invalid depth dimensions: {width}x{height}")
    out_w, out_h = DEPTH_CONTRACT_SIZE
    if (width, height) == (out_w, out_h):
        return depth
    rows = (np.arange(out_h) * height) // out_h
    cols = (np.arange(out_w) * width) // out_w
    return depth[rows[:, None], cols]


def encode_depth_zlib(
    raw_bytes: bytes | bytearray | memoryview,
    width: int,
    height: int,
    step: int,
    *,
    is_bigendian: int = 0,
    compression_level: int = 1,
) -> bytes:
    """Decode ROS 16UC1 depth image bytes into 640x480 little-endian uint16 zlib."""
    import numpy as np

    w, h, s = int(width), int(height), int(step)
    if w <= 0 or h <= 0 or s < w * 2:
        raise ValueError(f"invalid depth geometry width={w} height={h} step={s}")
    needed = h * s
    buf = np.frombuffer(raw_bytes, dtype=np.uint8)
    if buf.size < needed:
        raise ValueError(f"short depth buffer: need {needed} bytes, got {buf.size}")
    dtype = np.dtype(">u2" if is_bigendian else "<u2")
    depth = (
        buf[:needed]
        .reshape(h, s)[:, : w * 2]
        .reshape(h, w, 2)
        .view(dtype)
        .reshape(h, w)
    )
    resized = depth_to_contract(depth)
    contiguous = np.ascontiguousarray(resized, dtype="<u2")
    level = max(1, min(9, int(compression_level)))
    return zlib.compress(contiguous.tobytes(), level)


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


def _from_intrinsics(
    spec: dict,
    intrinsics: dict,
    *,
    target_size: tuple[int, int] | None = None,
) -> dict:
    width = intrinsics.get("width")
    height = intrinsics.get("height")
    fx = intrinsics.get("fx")
    fy = intrinsics.get("fy")
    ppx = intrinsics.get("ppx")
    ppy = intrinsics.get("ppy")
    if not all(_is_finite_number(v) for v in (width, height, fx, fy, ppx, ppy)):
        return {}
    src_w, src_h = int(width), int(height)
    if src_w <= 0 or src_h <= 0 or float(fx) <= 0.0 or float(fy) <= 0.0:
        return {}

    out_w, out_h = target_size if target_size is not None else (src_w, src_h)
    sx = float(out_w) / float(src_w)
    sy = float(out_h) / float(src_h)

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
    if (out_w, out_h) != (src_w, src_h):
        vendor["source_size"] = [src_w, src_h]
        vendor["resized"] = f"{src_w}x{src_h} -> {out_w}x{out_h}"
    return {
        "width": out_w,
        "height": out_h,
        "distortion_model": model,
        "D": coeffs or None,
        "K": [
            float(fx) * sx, 0.0, float(ppx) * sx,
            0.0, float(fy) * sy, float(ppy) * sy,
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
    *,
    namespace: str | None = None,
    mount_topic: str | None = None,
    mount_epoch: str | None = None,
    frame_id: str | None = None,
) -> list[dict]:
    """Build ``motus.camera/1`` declarations for a Q5 camera tool's ``info()``."""
    from common.camera_info import build

    spec = SPECS.get(tool_name)
    if not spec:
        return []

    src_width, src_height = parse_profile_size(color_profile)
    is_depth_zlib = tool_name == "camera_depth" and fmt == "image/depth-zlib"
    target_size = DEPTH_CONTRACT_SIZE if is_depth_zlib else None
    out_width, out_height = target_size if target_size is not None else (src_width, src_height)

    # Resampling 848x480 -> 640x480 stretches pixels horizontally without
    # cropping the lens FOV; always derive pre-stream FOV from the source grid.
    half_h, half_v = _cropped_half_fovs(src_width, src_height)
    vendor = dict(spec.get("vendor") or {})
    if is_depth_zlib and (src_width, src_height) != DEPTH_CONTRACT_SIZE:
        vendor["source_size"] = [src_width, src_height]
        vendor["resized"] = f"{src_width}x{src_height} -> {out_width}x{out_height}"
    fields = {
        "width": out_width,
        "height": out_height,
        "half_fov_rad": half_h,
        "half_fov_v_rad": half_v,
        "source": "vendor-spec",
        "measured_on": "",
        "vendor": vendor,
    }
    pipeline = list(spec.get("pipeline") or [spec["id"]])
    effective_src = (src_width, src_height)
    if isinstance(intrinsics, dict):
        runtime = _from_intrinsics(spec, intrinsics, target_size=target_size)
        if runtime:
            fields.update(runtime)
            effective_src = (int(intrinsics["width"]), int(intrinsics["height"]))
    if is_depth_zlib and effective_src != DEPTH_CONTRACT_SIZE:
        pipeline.append("robotera/q5/depth_to_640x480")

    # Attach dynamic body_mount + host_realtime clock pairing AFTER merging
    # runtime CameraInfo so live intrinsics never clobber mount metadata.
    if is_depth_zlib and mount_topic and mount_epoch:
        resolved_frame = str(frame_id or head_body_mount.DEFAULT_CHILD_FRAME)
        resolved_ns = str(namespace or "").strip()
        if not resolved_ns:
            stripped = str(mount_topic).strip("/")
            resolved_ns = stripped.split("/", 1)[0] if stripped else "q5"
        merged_vendor = dict(fields.get("vendor") or {})
        merged_vendor["frame_id"] = resolved_frame
        merged_vendor["clock_id"] = head_body_mount.DEFAULT_CLOCK_ID
        # ActuCore navi/camera.py:mount_topic() requires "source_capture_mapped"
        # for dynamic pose-paired mounts; Q5 NUC->Orin LAN RTT is ~1 ms while
        # NUC wall clock can skew several seconds, so Orin stamps depth and
        # /joint_states together on host_realtime receipt.
        merged_vendor["timestamp_semantics"] = "source_capture_mapped"
        merged_vendor["clock_reference"] = {
            "domain_id": resolved_ns,
            "clock_id": head_body_mount.DEFAULT_CLOCK_ID,
            "timestamp_basis": head_body_mount.DEFAULT_CLOCK_ID,
        }
        merged_vendor["body_mount_required"] = True
        merged_vendor["body_mount"] = head_body_mount.build_declaration(
            mount_topic,
            epoch=mount_epoch,
            child_frame=resolved_frame,
        )
        fields["vendor"] = merged_vendor

    return [
        build(
            topic=topic,
            format=fmt,
            id=spec["id"],
            pipeline=pipeline,
            **fields,
        )
    ]


def safe_declare(
    tool_name: str,
    topic: str,
    fmt: str,
    intrinsics: dict | None = None,
    color_profile: str | None = None,
    *,
    namespace: str | None = None,
    mount_topic: str | None = None,
    mount_epoch: str | None = None,
    frame_id: str | None = None,
) -> list[dict]:
    """Best-effort wrapper around ``declare()`` for live ``info()`` handlers."""
    try:
        return declare(
            tool_name,
            topic,
            fmt,
            intrinsics=intrinsics,
            color_profile=color_profile,
            namespace=namespace,
            mount_topic=mount_topic,
            mount_epoch=mount_epoch,
            frame_id=frame_id,
        )
    except Exception as exc:  # noqa: BLE001
        print(f"[camera_specs] failed to build declaration for {tool_name}: {exc}", flush=True)
        return []
