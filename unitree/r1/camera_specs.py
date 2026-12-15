"""R1's four lenses, as data.

Separate from `device.py` for one reason: that module imports `rclpy`, which does
not exist on a laptop, so anything living in it can only be tested on a robot.
These numbers are exactly the kind that must **not** reach a robot unchecked —
the field of view being wrong by a factor of 1.6 is what made the robot refuse
doorways while its depth map reported clear ahead. A skipped test is the silent
failure this format was written against, one level up.

Same shape as `loco_servo.build_descriptor()`: a pure function over constants,
loadable and assertable on its own.
"""
from __future__ import annotations

import json
import math
import os
from pathlib import Path

# **Only `main` has been measured.** The other three report `None` and say
# `unknown`, which is the point of the format: a consumer has to be able to tell
# "nobody told me" from "I was told", so it can fall back conservatively *and
# report that it did*. Filling in a plausible number for the stereo pair because
# it would look tidier is the failure `common/camera_info.py` exists to prevent.
#
# `distortion_model` stays `unknown` even for `main`. The half angle below was
# fitted with a pinhole model against a plane near the centre of the frame, which
# says nothing about how the lens behaves towards the edges — and this is an
# ultra-wide, so it probably does not stay pinhole out there. Declaring `fisheye`
# on that evidence would be the same guess wearing a different field name.
SPECS = {
    "camera_main": {
        "id": "unitree/r1/camera_main",
        "width": 1280, "height": 720,
        "half_fov_rad": 0.888,
        "source": "measured",
        "measured_on": "r1_sz, 2026-09-23",
        "vendor": {"note": "约 102 度全视场（超广角）。用 1.8 m 处一块 1.2 m 宽的"
                           "平板拟合，见 phanthymotus/actucore/tools/measure_fov.py。"
                           "**换镜头必须重量** —— 这个数错了不会报错，只会让机器人"
                           "过不了门"},
    },
    "camera_left":  {"id": "unitree/r1/camera_left",  "width": 544, "height": 448},
    "camera_right": {"id": "unitree/r1/camera_right", "width": 544, "height": 448},
    "camera_depth": {"id": "unitree/r1/camera_depth", "width": 544, "height": 448},
}

_CANONICAL_MODELS = ("pinhole", "fisheye", "equidistant", "unknown")
_ROS_DISTORTION_MODELS = ("plumb_bob", "rational_polynomial")
_OVERRIDE_WARNINGS: set[str] = set()


def _is_finite_number(value) -> bool:
    return (
        not isinstance(value, bool)
        and isinstance(value, (int, float))
        and math.isfinite(float(value))
    )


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


def _warn_override_once(key: str, message: str) -> None:
    if key not in _OVERRIDE_WARNINGS:
        _OVERRIDE_WARNINGS.add(key)
        print(f"[r1/camera_specs] ignoring calibration override ({message})", flush=True)


def _normalize_override(tool_name: str, entry: dict, spec: dict) -> dict | None:
    if not isinstance(entry, dict):
        return None
    exp_w, exp_h = spec.get("width"), spec.get("height")
    for dim_key, expected in (("width", exp_w), ("height", exp_h)):
        if dim_key in entry and entry[dim_key] is not None:
            val = entry[dim_key]
            if isinstance(val, bool) or not isinstance(val, int) or val <= 0 or val != expected:
                _warn_override_once(
                    f"{tool_name}:{dim_key}",
                    f"{tool_name} {dim_key}={val!r} != expected {expected}",
                )
                return None

    k_raw = entry.get("K")
    if (not isinstance(k_raw, (list, tuple)) or len(k_raw) != 9
            or not all(_is_finite_number(v) for v in k_raw)):
        return None
    k = [float(v) for v in k_raw]
    if k[0] <= 0.0 or k[4] <= 0.0:
        return None
    if abs(k[6]) > 1e-12 or abs(k[7]) > 1e-12 or abs(k[8] - 1.0) > 1e-6:
        return None
    if exp_w and not (0.0 <= k[2] < exp_w):
        return None
    if exp_h and not (0.0 <= k[5] < exp_h):
        return None

    d = None
    if "D" in entry and entry["D"] is not None:
        d_raw = entry["D"]
        if not isinstance(d_raw, (list, tuple)) or not all(_is_finite_number(v) for v in d_raw):
            return None
        d = [float(v) for v in d_raw]

    raw_model = entry.get("distortion_model", "unknown")
    if raw_model in _CANONICAL_MODELS:
        model = raw_model
        native_model = None
    elif raw_model in _ROS_DISTORTION_MODELS:
        has_nonzero_d = bool(d and any(abs(v) > 0.0 for v in d))
        model = "unknown" if has_nonzero_d else "pinhole"
        native_model = raw_model
    else:
        return None

    source = entry.get("source")
    if not isinstance(source, str) or not source or source == "unknown":
        source = "derived-from-K"

    out = {
        "K": k,
        "D": d,
        "distortion_model": model,
        "source": source,
    }
    if native_model:
        out["native_distortion_model"] = native_model
    if isinstance(entry.get("measured_on"), str) and entry["measured_on"]:
        out["measured_on"] = entry["measured_on"]
    for fov_key in ("half_fov_rad", "half_fov_v_rad"):
        if _is_finite_number(entry.get(fov_key)):
            out[fov_key] = float(entry[fov_key])
    return out


def _load_calibration_overrides(path=None) -> dict:
    raw_path = path if path is not None else os.environ.get("R1_CAMERA_CALIBRATION_PATH")
    if not raw_path:
        return {}
    file_path = Path(raw_path)
    if not file_path.is_file():
        return {}
    try:
        payload = json.loads(file_path.read_text(encoding="utf-8"))
    except (OSError, UnicodeError, json.JSONDecodeError) as exc:
        _warn_override_once(str(file_path), f"{file_path}: {exc}")
        return {}
    if not isinstance(payload, dict):
        _warn_override_once(str(file_path), f"{file_path}: root must be an object")
        return {}

    if isinstance(payload.get("cameras"), dict):
        entries = payload["cameras"]
    elif isinstance(payload.get("camera"), str) and payload["camera"] in SPECS:
        entries = {payload["camera"]: payload}
    else:
        entries = payload

    overrides = {}
    for tool_name, spec in SPECS.items():
        if tool_name in entries:
            normalized = _normalize_override(tool_name, entries[tool_name], spec)
            if normalized is not None:
                overrides[tool_name] = normalized
    return overrides


def declare(tool_name: str, topic: str, fmt: str) -> list:
    """This port's optics, for the camera tool's `info()`.

    A declaration, not runtime state — answerable whether or not the camera is
    streaming, which is what lets a consumer refuse or degrade at start instead
    of discovering the problem one frame at a time.
    """
    from common.camera_info import build

    base = SPECS.get(tool_name)
    if not base:
        return []
    spec = {**base, "vendor": dict(base.get("vendor") or {})}
    override = _load_calibration_overrides().get(tool_name)
    if override:
        if "half_fov_rad" not in override:
            spec.pop("half_fov_rad", None)
        if "half_fov_v_rad" not in override:
            spec.pop("half_fov_v_rad", None)
        spec.update({k: v for k, v in override.items() if k != "native_distortion_model"})
        if "native_distortion_model" in override:
            spec["vendor"]["native_distortion_model"] = override["native_distortion_model"]

    width, height = spec.get("width"), spec.get("height")
    distortion_model = spec.get("distortion_model", "unknown")
    k = spec.get("K")
    d = spec.get("D")
    half_fov = spec.get("half_fov_rad")
    half_fov_v = spec.get("half_fov_v_rad")
    source = spec.get("source", "unknown")

    if k is not None:
        if source == "unknown":
            source = "derived-from-K"
        if width and height and distortion_model not in ("fisheye", "equidistant"):
            derived_h, derived_v = _pinhole_half_fov(k, width, height)
            if half_fov is None:
                half_fov = derived_h
            if half_fov_v is None:
                half_fov_v = derived_v

    return [build(topic=topic, format=fmt,
                  id=spec["id"],
                  width=width, height=height,
                  distortion_model=distortion_model,
                  D=d, K=k,
                  half_fov_rad=half_fov,
                  half_fov_v_rad=half_fov_v,
                  source=source,
                  measured_on=spec.get("measured_on", ""),
                  pipeline=[spec["id"]],
                  vendor=spec["vendor"] or None)]
