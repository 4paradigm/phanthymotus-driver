"""Authenticated, bounded envelope for Q1's Core-to-vendor velocity bridge."""

import hashlib
import hmac
import json
import math
import time

SCHEMA = "phanthy.q1.velocity/1"
SOURCE = "primebot-q1-loco-servo"
MAX_AGE_MS = 500
MAX_OBSERVATION_AGE_MS = 600
FUTURE_TOLERANCE_MS = 50
MAX_LINEAR = 0.30
MAX_YAW = 0.30


def _canonical(frame):
    return json.dumps(frame, sort_keys=True, separators=(",", ":"), allow_nan=False).encode("utf-8")


def sign_frame(frame, token):
    if not isinstance(token, str) or len(token) < 32:
        raise ValueError("Q1_SERVO_BRIDGE_TOKEN must contain at least 32 characters")
    payload = dict(frame)
    payload.pop("signature", None)
    payload["signature"] = hmac.new(token.encode("utf-8"), _canonical(payload), hashlib.sha256).hexdigest()
    return payload


def validate_frame(frame, token, *, now_ms=None):
    """Return None for an authentic fresh Q1 velocity frame, otherwise a reason."""
    if not isinstance(token, str) or len(token) < 32:
        return "Q1_SERVO_BRIDGE_TOKEN is not configured"
    if not isinstance(frame, dict):
        return "velocity frame must be an object"
    required = {"schema", "source", "seq", "stamp_ms", "obs_stamp_ms", "ttl_ms", "values", "signature"}
    if set(frame) != required:
        return "velocity frame fields do not match the Q1 bridge contract"
    if frame.get("schema") != SCHEMA or frame.get("source") != SOURCE:
        return "velocity frame schema or source is invalid"
    if (type(frame.get("seq")) is not int or frame["seq"] < 1 or
            type(frame.get("stamp_ms")) is not int or
            type(frame.get("obs_stamp_ms")) is not int or
            type(frame.get("ttl_ms")) is not int or not 1 <= frame["ttl_ms"] <= MAX_AGE_MS):
        return "velocity frame sequence or timestamps are invalid"
    values = frame.get("values")
    if not isinstance(values, list) or len(values) != 3:
        return "velocity frame values are invalid"
    try:
        if any(type(value) not in (int, float) or not math.isfinite(float(value))
               for value in values):
            return "velocity frame values are invalid"
    except (OverflowError, ValueError):
        return "velocity frame values are invalid"
    vx, vy, wz = values
    if abs(vx) > MAX_LINEAR or abs(vy) > MAX_LINEAR or abs(wz) > MAX_YAW or math.hypot(vx, vy) > MAX_LINEAR + 1e-9:
        return "velocity exceeds the Q1 envelope"
    signature = frame.get("signature")
    if not isinstance(signature, str) or len(signature) != 64:
        return "velocity frame signature is invalid"
    unsigned = dict(frame)
    unsigned.pop("signature")
    expected = hmac.new(token.encode("utf-8"), _canonical(unsigned), hashlib.sha256).hexdigest()
    if not hmac.compare_digest(signature, expected):
        return "velocity frame signature mismatch"
    now_ms = time.time_ns() // 1_000_000 if now_ms is None else int(now_ms)
    age = now_ms - frame["stamp_ms"]
    observation_age = now_ms - frame["obs_stamp_ms"]
    if age < -FUTURE_TOLERANCE_MS or age > frame["ttl_ms"]:
        return "velocity frame is expired or from the future"
    if observation_age < -FUTURE_TOLERANCE_MS or observation_age > MAX_OBSERVATION_AGE_MS:
        return "velocity observation is expired or from the future"
    return None
