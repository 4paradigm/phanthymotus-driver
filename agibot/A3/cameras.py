"""A3 Ultra camera inventory, depth contract resize, and motus.camera/1 declarations.

Pure Python (no rclpy) so tests run without ROS. `jazzy_relay.py` keeps its own
copy of the stream map and depth resize because it runs under host Jazzy Python;
`tests/test_cameras.py` verifies both stay in sync.
"""
from __future__ import annotations

import math
import struct

VENDOR_ID = "agibot/a3"

# Physical cameras and Intel D400 datasheet HFOV (valid only at listed aspects).
PHYSICAL = {
    "head_left_fisheye": {
        "title": "头部左鱼眼", "lens": "fisheye", "model": None,
        "urdf_link": "ultra_head_fisheye_camera_left_Link",
    },
    "head_right_fisheye": {
        "title": "头部右鱼眼", "lens": "fisheye", "model": None,
        "urdf_link": "ultra_head_fisheye_camera_right_Link",
    },
    "head_rear_fisheye": {
        "title": "头部后鱼眼", "lens": "fisheye", "model": None,
        "urdf_link": "ultra_head_fisheye_camera_back_Link",
    },
    "head_stereo_left_fisheye": {
        "title": "头部双目左", "lens": "fisheye", "model": None,
        "urdf_link": "ultra_head_stereo_camera_Link",
    },
    "head_stereo_right_fisheye": {
        "title": "头部双目右", "lens": "fisheye", "model": None,
        "urdf_link": "ultra_head_stereo_camera_Link",
    },
    "armpit_right_fisheye": {
        "title": "右腋下鱼眼", "lens": "fisheye", "model": None, "urdf_link": None,
    },
    "chest_front_d457": {
        "title": "胸前 D457", "lens": "realsense", "model": "Intel RealSense D457",
        "urdf_link": None,
        "datasheet": {"rgb": {"hfov_deg": 90.0, "aspects": [(16, 10)]},
                      "depth": {"hfov_deg": 87.0, "aspects": [(16, 9)]}},
    },
    "waist_front_d415": {
        "title": "腰前 D415", "lens": "realsense", "model": "Intel RealSense D415",
        "urdf_link": None,
        "datasheet": {"rgb": {"hfov_deg": 69.0, "aspects": [(16, 9)]},
                      "depth": {"hfov_deg": 65.0, "aspects": [(16, 9)]}},
    },
}

_FORMATS = {"rgb": "image/jpeg", "depth": "image/depth-zlib"}


def _stream(camera, channel, robot_topic, title):
    return {"camera": camera, "channel": channel, "robot_topic": robot_topic,
            "format": _FORMATS[channel], "title": title}


# 10 active A3 camera streams (wrist D405 pair emits no frames, omitted).
STREAMS = {
    "head_left_fisheye": _stream(
        "head_left_fisheye", "rgb", "/hal/head_left_fisheye_camera/rgb", "头部左鱼眼相机 RGB"),
    "head_right_fisheye": _stream(
        "head_right_fisheye", "rgb", "/hal/head_right_fisheye_camera/rgb", "头部右鱼眼相机 RGB"),
    "head_rear_fisheye": _stream(
        "head_rear_fisheye", "rgb", "/hal/head_rear_fisheye_camera/rgb", "头部后鱼眼相机 RGB"),
    "head_stereo_left_fisheye": _stream(
        "head_stereo_left_fisheye", "rgb", "/hal/head_stereo_left_fisheye_camera/rgb",
        "头部双目交互左相机 RGB"),
    "head_stereo_right_fisheye": _stream(
        "head_stereo_right_fisheye", "rgb", "/hal/head_stereo_right_fisheye_camera/rgb",
        "头部双目交互右相机 RGB"),
    "armpit_right_fisheye": _stream(
        "armpit_right_fisheye", "rgb", "/hal/armpit_right_fisheye_camera/rgb", "右腋下鱼眼相机 RGB"),
    "chest_front_d457_rgb": _stream(
        "chest_front_d457", "rgb", "/hal/chest_front_d457_camera/rgb", "胸前 D457 相机 RGB"),
    "chest_front_d457_depth": _stream(
        "chest_front_d457", "depth", "/hal/chest_front_d457_camera/depth", "胸前 D457 相机深度"),
    "waist_front_d415_rgb": _stream(
        "waist_front_d415", "rgb", "/hal/waist_front_d415_camera/rgb", "腰前 D415 相机 RGB"),
    "waist_front_d415_depth": _stream(
        "waist_front_d415", "depth", "/hal/waist_front_d415_camera/depth", "腰前 D415 相机深度"),
}

DEPTH_CONTRACT = (640, 480)


def depth_to_contract(depth):
    """Nearest-neighbour stretch of a (H, W) uint16 depth frame to DEPTH_CONTRACT."""
    import numpy as np
    height, width = depth.shape
    out_w, out_h = DEPTH_CONTRACT
    if (width, height) == (out_w, out_h):
        return depth
    rows = (np.arange(out_h) * height) // out_h
    cols = (np.arange(out_w) * width) // out_w
    return depth[rows[:, None], cols]


def stream_id(key: str) -> str:
    spec = STREAMS[key]
    return f"{VENDOR_ID}/{spec['camera']}/{spec['channel']}"


def jpeg_size(data) -> tuple | None:
    """Return (width, height) from a JPEG SOF marker, or None."""
    data = bytes(data)
    if len(data) < 4 or data[:2] != b"\xff\xd8":
        return None
    i = 2
    while i + 4 <= len(data):
        if data[i] != 0xFF:
            i += 1
            continue
        marker = data[i + 1]
        if marker in (0xD8, 0x01) or 0xD0 <= marker <= 0xD7 or marker == 0xFF:
            i += 1 if marker == 0xFF else 2
            continue
        (length,) = struct.unpack(">H", data[i + 2:i + 4])
        if 0xC0 <= marker <= 0xCF and marker not in (0xC4, 0xC8, 0xCC):
            if i + 9 > len(data):
                return None
            height, width = struct.unpack(">HH", data[i + 5:i + 9])
            return (width, height) if width and height else None
        i += 2 + length
    return None


def _matches_aspect(size, aspects, tolerance=0.01) -> bool:
    ratio = size[0] / float(size[1])
    return any(abs(ratio - a / float(b)) <= tolerance * (a / float(b)) for a, b in aspects)


def _is_finite_number(value) -> bool:
    return (
        not isinstance(value, bool)
        and isinstance(value, (int, float))
        and math.isfinite(float(value))
    )


def _validate_calibration(calibration) -> dict | None:
    """Validate an A3 per-stream calibration dict, or return None."""
    if not isinstance(calibration, dict):
        return None
    raw_w, raw_h = calibration.get("width"), calibration.get("height")
    if (isinstance(raw_w, bool) or isinstance(raw_h, bool)
            or not isinstance(raw_w, int) or not isinstance(raw_h, int)
            or raw_w <= 0 or raw_h <= 0):
        return None
    k_raw = calibration.get("K")
    if (not isinstance(k_raw, (list, tuple)) or len(k_raw) != 9
            or not all(_is_finite_number(v) for v in k_raw)):
        return None
    k = [float(v) for v in k_raw]
    if k[0] <= 0.0 or k[4] <= 0.0:
        return None
    if abs(k[6]) > 1e-12 or abs(k[7]) > 1e-12 or abs(k[8] - 1.0) > 1e-6:
        return None

    d = None
    if "D" in calibration and calibration["D"] is not None:
        d_raw = calibration["D"]
        if not isinstance(d_raw, (list, tuple)) or not all(_is_finite_number(v) for v in d_raw):
            return None
        d = [float(v) for v in d_raw]

    raw_model = calibration.get("distortion_model") or ""
    if not isinstance(raw_model, str):
        return None
    allowed_models = ("", "pinhole", "fisheye", "equidistant", "unknown",
                      "plumb_bob", "rational_polynomial")
    if raw_model not in allowed_models:
        return None

    out = {
        "width": raw_w,
        "height": raw_h,
        "K": k,
        "D": d,
        "distortion_model": raw_model,
    }
    if isinstance(calibration.get("source"), str) and calibration["source"]:
        out["source"] = calibration["source"]
    if isinstance(calibration.get("measured_on"), str) and calibration["measured_on"]:
        out["measured_on"] = calibration["measured_on"]
    if _is_finite_number(calibration.get("half_fov_rad")):
        out["half_fov_rad"] = float(calibration["half_fov_rad"])
    return out


def _rescale_k(k: list[float], src_size: tuple[int, int], dst_size: tuple[int, int]) -> list[float]:
    sx = float(dst_size[0]) / float(src_size[0])
    sy = float(dst_size[1]) / float(src_size[1])
    return [
        k[0] * sx, k[1] * sx, k[2] * sx,
        k[3] * sy, k[4] * sy, k[5] * sy,
        k[6], k[7], k[8],
    ]


def _pinhole_half_fov(k: list[float], width: int, height: int) -> tuple[float, float]:
    fx, cx, fy, cy = k[0], k[2], k[4], k[5]
    if 0.0 < cx < width:
        hfov = 0.5 * (math.atan(cx / fx) + math.atan((width - cx) / fx))
    else:
        hfov = math.atan((width / 2.0) / fx)
    if 0.0 < cy < height:
        vfov = 0.5 * (math.atan(cy / fy) + math.atan((height - cy) / fy))
    else:
        vfov = math.atan((height / 2.0) / fy)
    return hfov, vfov


def declare(key: str, topic: str, observed: tuple | None = None,
            source_size: tuple | None = None, pipeline_extra=(),
            calibration: dict | None = None) -> list:
    """Return the `motus.camera/1` declaration list for one published stream."""
    from common.camera_info import build

    spec = STREAMS[key]
    camera = PHYSICAL[spec["camera"]]
    channel = spec["channel"]
    ident = stream_id(key)
    if channel == "depth":
        observed = DEPTH_CONTRACT
    width, height = observed if observed else (None, None)

    half_fov, half_fov_v, source = None, None, "unknown"
    k_out, d_out, measured_on = None, None, ""
    vendor = {
        "camera": camera["title"],
        "stream": key,
        "robot_topic": spec["robot_topic"],
        "mounting": {"urdf_link": camera["urdf_link"]},
        "source_size": list(source_size) if source_size else None,
    }
    if camera["model"]:
        vendor["model"] = camera["model"]
    if channel == "depth" and source_size and tuple(source_size) != DEPTH_CONTRACT:
        vendor["resized"] = f"{source_size[0]}x{source_size[1]} -> {DEPTH_CONTRACT[0]}x{DEPTH_CONTRACT[1]}"

    cal = _validate_calibration(calibration)
    distortion = "fisheye" if camera["lens"] == "fisheye" else ("pinhole" if channel == "depth" else "unknown")

    if cal is not None:
        cal_model = cal["distortion_model"]
        if cal_model:
            vendor["native_distortion_model"] = cal_model
        if "measured_on" in cal:
            measured_on = cal["measured_on"]
        if cal_model == "equidistant":
            distortion = "equidistant"
        elif camera["lens"] == "fisheye" or cal_model == "fisheye":
            distortion = "fisheye"
        elif not cal["D"] or all(abs(v) == 0.0 for v in cal["D"]):
            distortion = "pinhole"
        else:
            distortion = "unknown"

        if width and height:
            k_out = _rescale_k(cal["K"], (cal["width"], cal["height"]), (width, height))
            d_out = cal["D"]
            source = cal.get("source") or "derived-from-K"
            if distortion in ("fisheye", "equidistant"):
                half_fov = cal.get("half_fov_rad")
            else:
                half_fov, half_fov_v = _pinhole_half_fov(k_out, width, height)
        else:
            vendor["native_calibration_ready"] = True

    if k_out is None:
        datasheet = (camera.get("datasheet") or {}).get(channel)
        if datasheet:
            vendor["datasheet_hfov_deg"] = datasheet["hfov_deg"]
            if source_size and _matches_aspect(source_size, datasheet["aspects"]):
                half_fov = math.radians(datasheet["hfov_deg"] / 2.0)
                source = "vendor-spec"
            else:
                detail = f"native {source_size[0]}x{source_size[1]}" if source_size else "native size not known yet"
                vendor["note"] = f"datasheet FOV skipped ({detail})"
        else:
            vendor["note"] = "fisheye lens without published spec"

    pipeline = [ident, *pipeline_extra]
    if "resized" in vendor:
        pipeline.append(f"{VENDOR_ID}/depth_to_{DEPTH_CONTRACT[0]}x{DEPTH_CONTRACT[1]}")
    return [build(topic=topic, format=spec["format"], id=ident,
                  width=width, height=height, distortion_model=distortion,
                  D=d_out, K=k_out,
                  half_fov_rad=half_fov, half_fov_v_rad=half_fov_v,
                  source=source, measured_on=measured_on,
                  pipeline=pipeline, vendor=vendor)]
