"""BoosterOS 1.1.1 推送缓存。只读，不调用机器人或推断运动许可。"""
from __future__ import annotations

import math
import threading
import time
from numbers import Integral, Real

from common.odom import build_sample, resolve_stamp_ms


# 与 Navi 默认观测有效期一致。仅用于离线诊断，不能作为硬件安全阈值。
MAX_AGE_MS = 500
UNITS = {"vx": "m/s", "vy": "m/s", "wz": "rad/s"}


def _number(value):
    if isinstance(value, bool) or not isinstance(value, Real):
        return None
    try:
        value = float(value)
    except (TypeError, ValueError, OverflowError):
        return None
    return value if math.isfinite(value) else None


def _legacy_number(value):
    # JSON integers (including numpy integer scalars) need not round-trip
    # through float. Booleans are not odometry measurements.
    if isinstance(value, Integral) and not isinstance(value, bool):
        return int(value)
    return _number(value)


def _legacy_vector(raw):
    """Keep the SDK array's length and order even if Navi rejects its shape."""
    if raw is None or isinstance(raw, (str, bytes, dict)):
        return []
    try:
        return [_legacy_number(value) for value in raw]
    except (TypeError, ValueError, OverflowError):
        return []


def _vector(raw, size=3):
    """OdomState uses numpy arrays. Do not test an array for truth."""
    if raw is None:
        return [], ["missing"] * size
    try:
        if isinstance(raw, (str, bytes, dict)) or len(raw) != size:
            return [], ["invalid"] * size
        values = [_number(x) for x in raw]
        statuses = ["missing" if x is None else "invalid" if v is None else "ok"
                    for x, v in zip(raw, values)]
        return values, statuses
    except (TypeError, ValueError, OverflowError):
        return [], ["invalid"] * size


def _frame(value):
    return value if isinstance(value, str) else ""


class K1Feedback:
    def __init__(self, unavailable=None):
        self._lock = threading.Lock()
        self._unavailable = unavailable
        self._odom = None
        self._fall = None
        self._latest_stamp = None
        self._latest_data = None
        self._pending = False

    def odom(self, msg):
        # The twist in ROS Odometry is expressed in child_frame_id. The parent
        # (usually "odom") is the pose reference, not the velocity frame.
        raw_linear = getattr(msg, "linear_velocity", None)
        raw_angular = getattr(msg, "angular_velocity", None)
        raw_stamp = getattr(msg, "timestamp", None)
        parent = _frame(getattr(msg, "frame_id", None))
        child = _frame(getattr(msg, "child_frame_id", None))
        legacy = {
            "position": _legacy_vector(getattr(msg, "position", None)),
            "orientation": _legacy_vector(getattr(msg, "orientation", None)),
            "linear_velocity": _legacy_vector(raw_linear),
            "angular_velocity": _legacy_vector(raw_angular),
            "timestamp": _legacy_number(raw_stamp), "frame_id": parent, "child_frame_id": child,
        }
        # Only the Navi port requires three components per velocity vector.
        linear, lin_status = _vector(raw_linear)
        angular, ang_status = _vector(raw_angular)
        stamp = _number(raw_stamp)
        values = (linear or [None] * 3)[:2] + [(angular or [None] * 3)[2]]
        statuses = lin_status[:2] + [ang_status[2]]
        with self._lock:
            now = time.time()
            received = time.monotonic()
            # Record rejection at receipt. Waiting for the timer must not
            # rehabilitate a future-dated sample or a self-referential frame.
            if stamp is None or stamp < 1_000_000_000 or stamp > now:
                issue = "invalid_stamp"
            elif child and parent.strip().lstrip("/") == child.strip().lstrip("/"):
                issue = "frame_conflict"
            elif self._latest_stamp is not None and stamp < self._latest_stamp:
                issue = "out_of_order"
            elif stamp == self._latest_stamp:
                issue = "duplicate" if (parent, child, values, statuses) == self._latest_data else "conflict"
            else:
                self._latest_stamp = stamp
                self._latest_data = (parent, child, values, statuses)
                issue = None
            if child not in ("base_link", "base_footprint"):
                issue = issue or "unverified_frame"
            self._odom = (stamp, now, received, parent, child, values, statuses, issue)
            self._pending = True
        return legacy

    def take_sample(self):
        """Publish the newest update once, rechecking age at transfer time."""
        with self._lock:
            if not self._pending:
                return None
            self._pending = False
            feedback = self._velocity(time.time(), time.monotonic())
            received_ms = int(self._odom[1] * 1000)
        # Screen stale or invalid samples before resolving provenance.
        # A local arrival time must never make an old robot velocity fresh.
        stamp_ms, provenance = 0, {}
        if feedback["status"] in ("ok", "incomplete"):
            stamp_ms, provenance = resolve_stamp_ms(
                vendor_ms=int(feedback["timestamp"] * 1000), received_ms=received_ms)
            if provenance["stamp_source"] != "robot":
                stamp_ms = 0
                feedback["status"] = "invalid_stamp"
                for axis in UNITS:
                    feedback[axis] = None
                    feedback["axis_status"][axis] = "invalid_stamp"
                provenance.pop("stamp_source")
        return build_sample(
            stamp_ms=stamp_ms,
            twist=[feedback["vx"], feedback["vy"], None, None, None, feedback["wz"]],
            vendor={**provenance, "frame_id": feedback["frame_id"], "child_frame_id": feedback["child_frame_id"],
                    "status": feedback["status"],
                    "axis_status": feedback["axis_status"]},
        )

    def _velocity(self, now, mono):
        reason = self._unavailable or "missing"
        out = {"source": "BoosterOS.subscribe_odom", "status": reason,
               "units": dict(UNITS), "max_age_ms": MAX_AGE_MS,
               "vx": None, "vy": None, "wz": None,
               "sample_age_ms": None, "received_age_ms": None,
               "axis_status": dict.fromkeys(UNITS, reason)}
        if self._odom is None:
            return out
        stamp, wall, received, parent, child, values, statuses, issue = self._odom
        elapsed = mono - received
        out.update(frame_id=parent, child_frame_id=child, timestamp=stamp,
                   received_age_ms=round(elapsed * 1000, 2),
                   raw=dict(zip(UNITS, values)))
        if issue != "invalid_stamp":
            # A wall-clock adjustment must never make an old reading young.
            age = max(wall - stamp + elapsed, now - stamp) * 1000
            out["sample_age_ms"] = round(age, 2)
            if age > MAX_AGE_MS:
                issue = issue or "stale"
        out["status"] = issue or ("ok" if all(x == "ok" for x in statuses) else "incomplete")
        for axis, value, status in zip(UNITS, values, statuses):
            out["axis_status"][axis] = issue or status
            if not issue and status == "ok":
                out[axis] = value
        return out

    def fall(self, msg):
        # FallDownState has .state and .has_fallen, not .fallen. During a
        # transition even has_fallen=False does not imply normal posture.
        state = getattr(msg, "state", None)
        if not isinstance(state, str) or state not in ("normal", "falling", "fallen", "getting_up"):
            state = "unknown"
        data = {"state": state, "fallen": {"normal": False, "fallen": True}.get(state),
                "timestamp": _number(getattr(msg, "timestamp", None))}
        with self._lock:
            self._fall = (data, time.monotonic())
        return data

    def info(self):
        with self._lock:
            mono = time.monotonic()
            out = self._velocity(time.time(), mono)
            # The SDK constructs a Header locally for fall-down events. We
            # can time receipt, but cannot assert a sensor measurement time.
            if self._fall is None:
                fall = {"state": None, "fallen": None, "received_age_ms": None,
                        "status": self._unavailable or "missing"}
            else:
                data, received = self._fall
                age = (mono - received) * 1000
                fall = dict(data, received_age_ms=round(age, 2), status="received")
                if age > MAX_AGE_MS:
                    fall.update(status="stale", last_state=data["state"], state=None, fallen=None)
            out.update(fall_down=fall, emergency_stop=None, control_owner=None)
            return out
