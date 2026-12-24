"""Wrist force sampling and per-cycle tare. No platform actions or motion commands."""

from __future__ import annotations

import math
import time
from dataclasses import dataclass, replace
from datetime import datetime, timezone
from statistics import fmean, median

G = 9.80665
SAMPLE_INTERVAL_S = 0.1
WINDOW = 15
# Largest 15-sample span in the two unloaded bench traces was 0.275 N.
MAX_SPAN_N = 0.30
BASELINE_JOINT_TOLERANCE_DEG = 1.0
SIDE = "right"  # Logical single-arm slot used by Tianyi's default requests.


class MeasurementError(Exception):
    def __init__(self, code, message, **details):
        super().__init__(message)
        self.code = code
        self.details = details


def _error(code, message, **details):
    return {"state": "error", "side": SIDE, "experimental": True, "valid": False,
            "code": code, "error": message, **details}


def _finite(value):
    return type(value) is int or (type(value) is float and math.isfinite(value))


def _vector(values, size, name):
    if (not isinstance(values, (list, tuple)) or len(values) != size
            or not all(_finite(v) for v in values)):
        raise MeasurementError("invalid_sample", f"{name} 需要 {size} 个有效数值")
    return tuple(values)


@dataclass(frozen=True)
class Reading:
    force: tuple[float, ...]
    timestamp: float
    force_span_n: float
    z_span_n: float
    force_drift_n: float
    joint_span_deg: float
    measured_at: str
    samples: int
    joints_deg: tuple[float, ...] = ()
    compensated_z_n: float | None = None
    compensated_z_span_n: float | None = None

    def noisy(self, *, empty):
        return (self.force_span_n if empty else self.z_span_n) > MAX_SPAN_N


def _window(samples, timestamp):
    forces, joints = zip(*samples)
    center = tuple(map(median, zip(*forces)))
    spread = max(math.dist(a, b) for i, a in enumerate(forces) for b in forces[i:])
    z = [force[2] for force in forces]
    # The wrist has sample noise. A shift between halves also catches a slow load ramp.
    midpoint = len(forces) // 2
    drift = math.dist(tuple(map(fmean, zip(*forces[:midpoint]))),
                      tuple(map(fmean, zip(*forces[midpoint:]))))
    motion = max(max(axis) - min(axis) for axis in zip(*joints))
    return Reading(center, timestamp, spread, max(z) - min(z), drift, motion,
                   datetime.now(timezone.utc).isoformat(), len(samples), tuple(map(median, zip(*joints))))


class WristScale:
    """Measure force changes at one reproducible arm posture."""

    def __init__(self, client, config, *, clock=time.monotonic):
        self.client = client
        self._clock = clock
        self.zero = None
        self.scale = config.get("scale")
        if self.scale is not None and (not _finite(self.scale) or self.scale <= 0):
            raise ValueError("Invalid wrist scale")

    def _sample_once(self):
        q = _vector(self.client.call("rm_get_joint_degree"), 7, "joint_degree")
        data = self.client.call("rm_get_force_data")
        force = _vector(data.get("force_data") if isinstance(data, dict) else None, 6, "force_data")
        compensated = data.get("zero_force_data")
        external_z = (float(compensated[2]) if isinstance(compensated, (list, tuple)) and len(compensated) == 6
                      and all(_finite(v) for v in compensated) and any(compensated) else None)
        return force[:3], q, external_z

    def check_sensor(self):
        self.client.ensure_trajectory_ready()
        info = self.client.call("rm_get_robot_info")
        if (not isinstance(info, dict) or info.get("arm_dof") != 7
                or info.get("force_type") not in ("6F", "6FB", "6F-V", "6FB-V")):
            raise MeasurementError("unsupported_sensor", "需要七轴六维力机械臂")
        return self._sample_once()

    def sample(self, cancel, *, interval_s=SAMPLE_INTERVAL_S):
        if cancel.is_set():
            raise MeasurementError("cancelled", "已取消采样")
        samples = [self.check_sensor()]
        for _ in range(WINDOW - 1):
            if cancel.wait(interval_s):
                raise MeasurementError("cancelled", "已取消采样")
            samples.append(self._sample_once())
        timestamp = self._clock()
        reading = _window([(force, joints) for force, joints, _ in samples], timestamp)
        external = [z for _, _, z in samples if z is not None]
        if len(external) == len(samples):
            reading = replace(reading, compensated_z_n=median(external),
                              compensated_z_span_n=max(external) - min(external))
        return reading

    @staticmethod
    def stats(reading):
        result = {"experimental": True, "side": SIDE, "samples": reading.samples,
                  "force_n": [round(v, 5) for v in reading.force],
                  "force_span_n": round(reading.force_span_n, 4),
                  "z_span_n": round(reading.z_span_n, 4),
                  "force_drift_n": round(reading.force_drift_n, 4),
                  "joint_span_deg": round(reading.joint_span_deg, 4),
                  "measured_at": reading.measured_at, "joints_deg": list(reading.joints_deg)}
        if reading.compensated_z_n is not None:
            result.update(compensated_z_n=round(reading.compensated_z_n, 5),
                          compensated_z_span_n=round(reading.compensated_z_span_n, 4))
        return result

    def tare(self, reading):
        self.zero = reading

    def measure(self, reading, released=None):
        raw = self._measure(reading, released, compensated=False)
        if not raw["valid"] or released is None:
            return raw
        windows = (self.zero, reading, released)
        if any(window.compensated_z_n is None or window.compensated_z_span_n is None for window in windows):
            return raw
        compensated = self._measure(reading, released, compensated=True)
        if compensated["valid"] and compensated["noise_n"] <= raw["noise_n"]:
            delta = compensated["delta_z_n"]
            raw_delta = raw["delta_z_n"]
            if delta * raw_delta > 0 and abs(delta - raw_delta) <= raw["noise_n"]:
                return {**compensated, "raw_sensor_mass_g": raw["mass_g"]}
        return raw

    def _measure(self, reading, released, *, compensated):
        if self.zero is None:
            raise MeasurementError("not_tared", "本轮称重尚未去皮")
        # The wrist sensor's Z axis is vertical with the installed downward gripper.
        def z(window):
            return window.compensated_z_n if compensated else window.force[2]

        def span(window):
            return window.compensated_z_span_n if compensated else window.z_span_n

        end = released or self.zero
        before = z(reading) - z(self.zero)
        after = z(reading) - z(end)
        diagnostics = dict(delta_before_n=round(before, 5), delta_after_n=round(after, 5),
                           force_source="zero_force_data" if compensated else "force_data")
        candidates = [("tare", self.zero, before)]
        if released is not None:
            candidates.append(("release", released, after))
            if all(item.joints_deg for item in (self.zero, reading, released)):
                matching = []
                errors = {}
                for name, baseline, force in candidates:
                    error = max(abs(a - b) for a, b in zip(baseline.joints_deg, reading.joints_deg))
                    errors[name] = round(error, 4)
                    if error <= BASELINE_JOINT_TOLERANCE_DEG:
                        matching.append((name, baseline, force))
                candidates = matching
                diagnostics["baseline_joint_error_deg"] = errors
                if not candidates:
                    return _error("baseline_pose_mismatch", "空载与持物采样的关节姿态不一致", **diagnostics)

        noise_n = max(span(reading), *(span(baseline) for _, baseline, _ in candidates))
        diagnostics["noise_n"] = round(noise_n, 5)
        if len(candidates) == 1:
            source, _, delta = candidates[0]
            resolved = abs(delta) > noise_n
        else:
            source = "interpolated"
            resolved = before * after > 0 and min(abs(before), abs(after)) > max(noise_n, abs(before - after))
            duration = end.timestamp - self.zero.timestamp
            fraction = (reading.timestamp - self.zero.timestamp) / duration if duration > 0 else 0.5
            delta = before + fraction * (after - before)
        diagnostics["baseline_source"] = source
        if not resolved:
            return _error("below_resolution", "竖直力差无法与波动或零点漂移区分", **diagnostics)
        raw_g = abs(delta) * 1000 / G
        mass_g = raw_g / (self.scale or 1.0)
        return {**self.stats(reading), **diagnostics, "state": "weighed", "valid": True,
                "delta_z_n": round(delta, 5),
                "mass_g": round(mass_g, 1), "mass_kg": round(mass_g / 1000, 4),
                "tare_age_s": round(reading.timestamp - self.zero.timestamp, 2),
                "raw_kg": round(raw_g / 1000, 4), "scale": self.scale or 1.0,
                "calibrated": self.scale is not None, "reasons": [],
                "scale_source": "manual" if self.scale is not None else "default",
                "warnings": [] if self.scale is not None else ["uncalibrated"]}
