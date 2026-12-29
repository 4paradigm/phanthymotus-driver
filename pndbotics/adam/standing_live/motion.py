"""NUC continuous velocity servo. Wire order is pitch, yaw. Angles in radians."""

import math
from dataclasses import dataclass

AXES = ("pitch", "yaw")
# Keep the measured +5 deg sweep envelope as a selectable compatibility profile.
# Peak speed and acceleration of the old 2 s quintic, not a trajectory generator.
SPAN = math.radians(5)
SPEED = math.radians(4.6875)
ACCEL = math.radians(7.21687836487)
MECHANICAL = math.radians(60)
LIMITS = tuple(map(math.radians, (45, 55)))  # same active bounds as head_servo
# Soft angle thresholds account for the real robot's steady-state error:
# per the field request, all protective angle thresholds get +10 deg.
LEAD = math.radians(5 + 10)
TRACKING_ERROR = math.radians(10 + 10)
MAX_SPEED = 0.5
PROFILES = ("legacy", "dual_small", "dual")


@dataclass(frozen=True)
class Profile:
    name: str
    ranges: tuple
    speed: float
    accel: float
    pitch: bool

    def bounds(self, origin):
        bounds = []
        for i, (q, (low, high), limit) in enumerate(zip(origin, self.ranges, LIMITS, strict=True)):
            offset = 0.0 if self.name == "dual" else q
            low, high = max(low + offset, -limit), min(high + offset, limit)
            if not math.isfinite(q) or not low <= q <= high:
                raise ValueError(f"{AXES[i]} origin {math.degrees(q):.2f}° outside active range")
            bounds.append((low, high) if i or self.pitch else (q, q))
        return bounds


def profile(
    name="legacy",
    *,
    enable_pitch=False,
    pitch_range=None,
    yaw_range=None,
    speed_deg_s=None,
    accel_deg_s2=None,
):
    if name not in PROFILES:
        raise ValueError("unknown Standing profile")
    if name != "dual" and (pitch_range is not None or yaw_range is not None):
        raise ValueError("custom absolute ranges require --profile dual")
    if name == "dual":
        ranges = []
        for limits, active in zip((pitch_range, yaw_range), LIMITS):
            lo, hi = (-active, active) if limits is None else map(math.radians, limits)
            if not -active <= lo < hi <= active:
                raise ValueError(f"range must increase within ±{math.degrees(active):g}°")
            ranges.append((lo, hi))
    else:
        ranges = [(-SPAN, SPAN), (0.0 if name == "legacy" else -SPAN, SPAN)]
    speed, accel = (math.radians(12), math.radians(45)) if name == "dual" else (SPEED, ACCEL)
    if speed_deg_s is not None:
        speed = math.radians(speed_deg_s)
    if accel_deg_s2 is not None:
        accel = math.radians(accel_deg_s2)
    if not 0 < speed <= MAX_SPEED or not math.isfinite(accel) or accel <= 0:
        raise ValueError("need 0 < speed <= 0.5 rad/s and positive finite acceleration")
    return Profile(name, tuple(ranges), speed, accel, name != "legacy" or enable_pitch)


class Neck:
    def __init__(self, angles, pitch=False, *, config=None):
        self.config = config or profile(enable_pitch=pitch)
        self.origin = self.target = tuple(angles)
        self.bounds = self.config.bounds(self.origin)
        self.speed = [0.0, 0.0]
        self.limited = ["", ""]

    def settings(self):
        return {
            "profile": self.config.name,
            "pitch_enabled": self.config.pitch,
            "yaw_enabled": True,
            "range_deg": {k: list(map(math.degrees, pair)) for k, pair in zip(AXES, self.bounds)},
            "speed_deg_s": math.degrees(self.config.speed),
            "accel_deg_s2": math.degrees(self.config.accel),
            "lead_deg": math.degrees(LEAD),
            "tracking_error_deg": math.degrees(TRACKING_ERROR),
        }

    def step(self, measured, rates, dt):
        dt = min(max(dt, 0.0), 0.01)
        result = []
        for i, (target, q, rate) in enumerate(zip(self.target, measured, rates, strict=True)):
            if not math.isfinite(q) or abs(q) > MECHANICAL or not math.isfinite(rate):
                raise ValueError(f"invalid {AXES[i]} feedback or rate: {q}, {rate} rad, rad/s")
            if abs(target - q) > TRACKING_ERROR:
                raise ValueError(
                    f"{AXES[i]} tracking error {math.degrees(target - q):.2f}° "
                    f"(|error|={math.degrees(abs(target - q)):.2f}°) "
                    f"exceeds ±{math.degrees(TRACKING_ERROR):g}°"
                )
            self.limited[i] = ""
            if not rate or (i == 0 and not self.config.pitch):
                # Zero/expiry/pause must hold the reference, never coast or jump to q.
                self.speed[i] = 0.0
                if rate:
                    self.limited[i] = "disabled"
                result.append(target)
                continue
            acc = self.config.accel
            v = self.speed[i]
            desired = min(self.config.speed, max(-self.config.speed, rate))
            if desired != rate:
                self.limited[i] = "speed"
            v += max(-acc * dt, min(acc * dt, desired - v))
            lo, hi = self.bounds[i]
            direction = math.copysign(1.0, v)
            room = hi - target if v > 0 else target - lo
            lead_room = LEAD + direction * (q - target)
            # Never back-drive an already held target when the encoder lags.
            # Brake ahead of fixed limits. Store only velocity that was issued.
            cap = math.sqrt(2 * acc * max(0.0, room))
            if abs(v) > cap or abs(v) * dt >= room:
                self.limited[i] = "range"
                v = direction * min(abs(v), cap)
            if abs(v) * dt > lead_room:
                self.limited[i] = "lead"
            distance = max(0.0, min(abs(v) * dt, room, lead_room))
            result.append(target + direction * distance)
            self.speed[i] = direction * distance / dt if dt else 0.0
        self.target = tuple(result)
        return self.target
