"""A3 Ultra adapter for the read-only Navi preview."""

from __future__ import annotations

import math
import threading
import time

from common.control.navi_preview import NaviPreview

ODOMETRY_TOPIC = "/legged_odometry_node/legged_odometry"
# A3 Ultra AimDK v3.2 §1.2, 174 cm (H) × 52 cm (W) × 30 cm (L).
# This is a static box, not a measured walking/arm-swing envelope.
FOOTPRINT = {"shape": "box", "half_width": 0.26, "half_length": 0.15,
             "height": 1.74, "source": "estimate"}


class LegVelocityFeedback:
    """Read the leg Odometry twist in child_frame_id, separately from turn control."""

    def __init__(self, card_limits, max_age_s):
        self._limits = {"vx": card_limits["forward"], "vy": card_limits["lateral"],
                        "wz": tuple(map(math.radians, card_limits["angular"]))}
        self._max_age_s = max_age_s
        self._lock = threading.Lock()
        self._latest = None
        self._high_water = None

    def update(self, msg, now_ns):
        stamp = msg.header.stamp
        stamp_ns = stamp.sec * 1_000_000_000 + stamp.nanosec
        frames = (msg.header.frame_id, msg.child_frame_id)
        twist = msg.twist.twist
        values = (twist.linear.x, twist.linear.y, twist.angular.z)
        observed = time.monotonic() - (now_ns - stamp_ns) / 1e9
        fault = None
        with self._lock:
            if (not 0 < stamp_ns <= now_ns or not 0 <= stamp.nanosec < 1_000_000_000
                    or not all(frames) or frames[0] == frames[1]):
                fault = "invalid"
            elif self._high_water is not None and stamp_ns <= self._high_water[0]:
                # A duplicate must not make the sample fresher or clear a conflict.
                if (stamp_ns, frames, values) == self._high_water:
                    return
                fault = "conflict"
            else:
                self._high_water = (stamp_ns, frames, values)
            self._latest = (stamp_ns, frames, values, observed, fault)

    def read(self):
        with self._lock:
            sample = self._latest
        stamp, frames, values, observed, state = sample or (
            None, (None, None), (None, None, None), None, "missing")
        age = time.monotonic() - observed if observed is not None else None
        if not state and age > self._max_age_s:
            state = "stale"
        axes = {}
        for (axis, (low, high)), value in zip(self._limits.items(), values):
            if state in ("invalid", "conflict"):
                # Bad timestamps, frames or replays invalidate the entire twist.
                valid, condition = False, state
            else:
                valid = type(value) in (int, float) and math.isfinite(value)
                condition = ("missing" if value is None else "invalid" if not valid else
                             "stale" if state == "stale" else
                             "over_limit" if not low <= value <= high else "in_range")
            axes[axis] = {"value": value if valid else None, "unit": "rad/s" if axis == "wz" else "m/s",
                          "status": condition, "card_limits": [low, high]}
        if not state:
            states = {entry["status"] for entry in axes.values()}
            state = next((s for s in ("invalid", "missing", "over_limit") if s in states), "fresh")
        return {"topic": ODOMETRY_TOPIC, "status": state, "stamp_ns": stamp,
                "age_ms": round(age * 1000, 3) if stamp and age is not None else None,
                "max_age_ms": self._max_age_s * 1000, "parent_frame": frames[0],
                "child_frame": frames[1], "axes": axes, "standstill": None,
                "orientation_checked": False,
                "note": "仅报告腿部里程计原坐标系下的速度，未校验姿态，不能判定可转向。范围来自 loco 卡，未标定停稳阈值。"}


def build_preview(nodes):
    return NaviPreview("智元远征 A3 Ultra", subscribe=nodes.subscribe_core_text, feedback=nodes.leg_velocity.read,
                       lateral=True, footprint=dict(FOOTPRINT))
