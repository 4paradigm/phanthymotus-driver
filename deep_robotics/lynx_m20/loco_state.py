"""Read-only locomotion state projection of the existing MotionInfo stream."""
from __future__ import annotations

import math

FRESHNESS_MS = 1000
MOTION_FIELDS = ("motion_state", "gait_state", "vel_x", "vel_y", "vel_yaw", "height")


def mapping(value):
    return value if isinstance(value, dict) else {}


def number(value):
    return value if isinstance(value, (int, float)) and not isinstance(value, bool) and math.isfinite(value) else None


def integer(value):
    return value if type(value) is int else None


def motion_sample(raw, received_at_ms):
    """Scalar JSON for Canvas; preserve vendor values, not inferred units or states."""
    raw = mapping(raw)
    data = mapping(raw.get("data"))
    header = mapping(raw.get("header"))
    stamp = mapping(header.get("stamp"))
    sec, nano = integer(stamp.get("sec")), integer(stamp.get("nanosec"))
    if nano is not None and not 0 <= nano < 1000000000:
        nano = None
    return {
        "motion_state": integer(mapping(data.get("motion_state")).get("state")),
        "gait_state": integer(mapping(data.get("gait_state")).get("gait")),
        **{field: number(data.get(field)) for field in ("vel_x", "vel_y", "vel_yaw", "height")},
        "source_frame_id": integer(header.get("frame_id")),
        "source_stamp_sec": sec,
        "source_stamp_nanosec": nano,
        "source_stamp_present": sec is not None and nano is not None and (sec != 0 or nano != 0),
        "received_at_ms": received_at_ms,
        "source": "ros2",
    }


def motion_status(raw, received_mono, now_mono):
    if received_mono is None or raw is None:
        return {"data_status": "waiting_for_data", "age_ms": None, "ready": False,
                "complete": False, "sample": None}
    age_ms = max(0, round((now_mono - received_mono) * 1000))
    sample = motion_sample(raw, raw.get("received_at_ms"))
    valid = any(sample[field] is not None for field in MOTION_FIELDS)
    status = "stale" if age_ms > FRESHNESS_MS else "fresh" if valid else "invalid"
    return {"data_status": status, "age_ms": age_ms, "ready": status == "fresh",
            "complete": status == "fresh" and all(sample[field] is not None for field in MOTION_FIELDS),
            "sample": sample if status == "fresh" else None}
