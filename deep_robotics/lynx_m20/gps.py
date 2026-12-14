"""Read-only GNSS projection of the existing drdds/NavSat stream."""
import math
import time

from telemetry_sample import RecentSample, clean


def _numeric(value, low=None, high=None):
    if type(value) not in (int, float) or not math.isfinite(value):
        return None
    if (low is not None and value < low) or (high is not None and value > high):
        return None
    return float(value)


def _count(value):
    return value if type(value) is int and value >= 0 else None


def project_gps(raw, received_at_ms, verified_fix_qualities=()):
    raw = clean(raw) if isinstance(raw, dict) else {}
    data = raw.get("data")
    data = data if isinstance(data, dict) else {}
    quality = _count(data.get("fixquality"))
    used = _count(data.get("numsatellites"))
    visible = _count(data.get("visiblesatellites"))
    latitude = _numeric(data.get("latitude"), -90, 90)
    longitude = _numeric(data.get("longitude"), -180, 180)
    if quality is None or used is None:
        status = "invalid"
    elif quality == 0:
        status = "no_fix"
    elif latitude is None or longitude is None or used == 0:
        status = "invalid"
    elif quality not in verified_fix_qualities:
        status = "unverified_fix"
    else:
        status = "valid"
    valid = status == "valid"
    speed = _numeric(data.get("speed"), 0)
    return {
        "fix_status": status, "fix_valid": valid, "fix_quality_raw": quality,
        "satellites_used": used, "satellites_visible": visible,
        "latitude_deg": latitude if valid else None,
        "longitude_deg": longitude if valid else None,
        "altitude_m": _numeric(data.get("altitude")) if valid else None,
        "speed_m_s": speed / 3.6 if valid and speed is not None else None,
        "course_deg": _numeric(data.get("course"), 0, 360) if valid else None,
        "pdop": _numeric(data.get("pdop"), 0) if valid else None,
        "hdop": _numeric(data.get("hdop"), 0) if valid else None,
        "vdop": _numeric(data.get("vdop"), 0) if valid else None,
        "received_at_ms": received_at_ms, "source": "/GPS",
        "datum_verified": False, "raw": raw,
    }


class GPSStatus(RecentSample):
    def __init__(self, verified_fix_qualities=(), clock=time.monotonic):
        if not isinstance(verified_fix_qualities, (list, tuple)) or any(
                type(code) is not int or code <= 0 for code in verified_fix_qualities):
            raise ValueError("gps_verified_fix_qualities must contain verified positive integer codes")
        codes = tuple(verified_fix_qualities)
        super().__init__(lambda raw, stamp: project_gps(raw, stamp, codes),
                         lambda sample: sample["fix_status"] != "invalid", 3., clock)
