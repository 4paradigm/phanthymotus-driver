"""Read-only Omni wiring diagnostics, independent of mode and motion control."""
from __future__ import annotations

import math
import time

from common.control.navi_preview import NaviPreview, ros_subscription


_AXES = {"vx": ("vx_m_s", "m/s"), "vy": ("vy_m_s", "m/s"), "wz": ("wz_rad_s", "rad/s")}


def _number(value):
    try:
        return type(value) in (int, float) and math.isfinite(value)
    except OverflowError:
        return False


def _limits(config):
    # MotionStatus.velocity is in the waist frame. Neither loco.move nor the
    # preview's base_link command envelope is a measured waist-speed limit.
    limits, invalid = {}, []
    if not isinstance(config, dict):
        return limits, ["waist_limits"]
    known = {key for key, _ in _AXES.values()}
    if any(key not in known for key in config):
        invalid.append("unknown_axis")
    for axis, (key, _) in _AXES.items():
        if key not in config:
            continue
        pair = config[key]
        if not (isinstance(pair, list) and len(pair) == 2 and all(map(_number, pair))
                and pair[0] <= 0 <= pair[1]):
            invalid.append(key)
            continue
        limits[axis] = list(pair)
    return limits, invalid


def _sample_state(sample, age, timeout, now_ms):
    if sample is None:
        return "missing"
    if not _number(timeout) or timeout <= 0:
        return "invalid_timeout"
    if not _number(age) or age < 0:
        return "invalid_timestamp"
    received, vendor = sample.get("received_ms"), sample.get("vendor_stamp_ms")
    # The hub timestamps arrivals. A newly received but old, unstamped or
    # clock-inconsistent sample cannot support a present-tense comparison.
    if not (type(vendor) is int and type(received) is int and 0 < vendor <= received <= now_ms):
        return "invalid_timestamp"
    if age > timeout or now_ms - vendor > timeout * 1000:
        return "stale"
    if type(sample.get("error_code")) is not int or sample["error_code"] != 0:
        return "motion_error"
    return "valid"


def _feedback(hub, timeout, limits, invalid):
    topic, sample, age = hub.motion_preview_snapshot()
    now_ms = time.time_ns() // 1_000_000
    state = _sample_state(sample, age, timeout, now_ms)
    sample = sample or {}
    # MotionStatus.msg defines velocity in the waist frame. No captured
    # message establishes the vendor's header naming convention. Preserve a
    # supplied label verbatim, but do not infer a match or a conflict from it.
    frame_id = sample.get("vendor_frame_id")
    frame_status = "unspecified" if frame_id in (None, "") else "unverified"
    axes = {}
    for name, (_, unit) in _AXES.items():
        raw = sample.get(name)
        valid = _number(raw)
        bounds = limits.get(name)
        over = None
        if state == "valid" and frame_status == "unspecified" and valid and bounds is not None:
            over = not bounds[0] <= raw <= bounds[1]
        axes[name] = {
            "value": raw if valid else None, "unit": unit,
            "limits": list(bounds) if bounds is not None else None, "over_limit": over,
            "state": "missing" if raw is None else state if valid else "invalid",
        }
    if state == "valid" and any(item["state"] != "valid" for item in axes.values()):
        state = "partial"
    stamp, received, error = (sample.get(key) for key in ("vendor_stamp_ms", "received_ms", "error_code"))
    return {
        "available": state == "valid", "state": state, "topic": topic,
        "frame": "waist", "frame_source": "MotionStatus.velocity",
        "vendor_frame_id": frame_id, "vendor_frame_status": frame_status,
        "received_ms": received if type(received) is int else None,
        "vendor_stamp_ms": stamp if type(stamp) is int else None,
        "sample_age_s": (now_ms - stamp) / 1000 if type(stamp) is int and 0 < stamp <= now_ms else None,
        "age_s": age if _number(age) and age >= 0 else None,
        "max_age_s": timeout if _number(timeout) else None,
        "error_code": error if type(error) is int else None, "axes": axes, "invalid_limits": list(invalid),
    }


def build_preview(ros2, hub, config, loco_state):
    """Connect only to the Core executor. No motion client or hardware callback."""
    limits, invalid = _limits(config.get("waist_limits", {}))
    from omni_state import LocoStatePlugin
    timeout = loco_state.get("stale_timeout_s", LocoStatePlugin.DEFAULT_STALE_TIMEOUT_S)
    return NaviPreview(
        "天骄 Omni", lateral=True,
        subscribe=ros_subscription(getattr(ros2, "executor_core", None), getattr(ros2, "ctx_core", None)),
        feedback=lambda: _feedback(hub, timeout, limits, invalid),
    )
