"""Bumi physical posture, leg load and fall/tilt alarm evaluator (pure Python, ROS-free)."""

from __future__ import annotations

import math
import time


class PostureEvaluator:
    HIP_PITCH_INDICES = (4, 14)   # l_leg_pitch_joint, r_leg_pitch_joint
    KNEE_INDICES = (7, 17)        # l_knee_pitch_joint, r_knee_pitch_joint

    def __init__(
        self,
        tilt_warn_deg: float = 25.0,
        fall_deg: float = 55.0,
        knee_folded_rad: float = 1.5,
        knee_extended_rad: float = 0.6,
        loaded_tau_nm: float = 4.0,
        debounce_sec: float = 0.25,
        stale_sec: float = 1.0,
    ):
        if not (0.0 < tilt_warn_deg < fall_deg):
            raise ValueError("require 0 < tilt_warn_deg < fall_deg")
        if not (0.0 <= knee_extended_rad < knee_folded_rad):
            raise ValueError("require 0 <= knee_extended_rad < knee_folded_rad")
        if loaded_tau_nm < 0.0 or debounce_sec < 0.0 or stale_sec <= 0.0:
            raise ValueError("invalid threshold or timing parameter")

        self._tilt_warn_deg = float(tilt_warn_deg)
        self._fall_deg = float(fall_deg)
        self._knee_folded_rad = float(knee_folded_rad)
        self._knee_extended_rad = float(knee_extended_rad)
        self._loaded_tau_nm = float(loaded_tau_nm)
        self._debounce_sec = float(debounce_sec)
        self._stale_sec = float(stale_sec)

        self._last_update: float | None = None
        self._status: str = "unknown"
        self._warn_since: float | None = None
        self._fall_since: float | None = None
        self._latest_metrics: dict = {}

    def update(
        self,
        rpy_rad: list[float] | tuple[float, ...],
        hip_pitch_rads: list[float] | tuple[float, ...],
        knee_rads: list[float] | tuple[float, ...],
        knee_taus_nm: list[float] | tuple[float, ...],
        now: float | None = None,
    ) -> dict:
        if now is None:
            now = time.monotonic()

        if len(rpy_rad) < 2 or not hip_pitch_rads or not knee_rads or not knee_taus_nm:
            raise ValueError("incomplete posture sample")

        if self._last_update is not None and (now - self._last_update) > self._stale_sec:
            self._warn_since = None
            self._fall_since = None
            self._status = "unknown"

        roll_deg = math.degrees(float(rpy_rad[0]))
        pitch_deg = math.degrees(float(rpy_rad[1]))
        tilt_deg = max(abs(roll_deg), abs(pitch_deg))

        hip_rad = sum(float(v) for v in hip_pitch_rads) / len(hip_pitch_rads)
        knee_rad = sum(float(v) for v in knee_rads) / len(knee_rads)
        knee_tau_nm = max(abs(float(v)) for v in knee_taus_nm)
        loaded = knee_tau_nm > self._loaded_tau_nm

        if tilt_deg >= self._tilt_warn_deg:
            if self._warn_since is None:
                self._warn_since = now
        else:
            self._warn_since = None

        if tilt_deg >= self._fall_deg:
            if self._fall_since is None:
                self._fall_since = now
        else:
            self._fall_since = None

        if self._fall_since is not None and (now - self._fall_since) >= self._debounce_sec:
            self._status = "fallen"
        elif self._warn_since is not None and (now - self._warn_since) >= self._debounce_sec:
            self._status = "tilted"
        elif self._warn_since is None or self._status == "unknown":
            self._status = "ok"

        if self._status == "fallen":
            posture = "lying"
        elif knee_rad > self._knee_folded_rad:
            posture = "squat"
        elif knee_rad < self._knee_extended_rad:
            posture = "standing"
        else:
            posture = "crouched"

        self._latest_metrics = {
            "posture": posture,
            "loaded": loaded,
            "roll_deg": round(roll_deg, 1),
            "pitch_deg": round(pitch_deg, 1),
            "tilt_deg": round(tilt_deg, 1),
            "knee_rad": round(knee_rad, 3),
            "hip_pitch_rad": round(hip_rad, 3),
            "knee_tau_nm": round(knee_tau_nm, 2),
        }
        self._last_update = now
        return self.snapshot(now=now)

    def snapshot(self, now: float | None = None) -> dict:
        if now is None:
            now = time.monotonic()

        timestamp_ms = int(time.time() * 1000)
        if self._last_update is None:
            return {
                "status": "unknown",
                "posture": "unknown",
                "loaded": False,
                "roll_deg": None,
                "pitch_deg": None,
                "tilt_deg": None,
                "knee_rad": None,
                "hip_pitch_rad": None,
                "knee_tau_nm": None,
                "fresh": False,
                "timestamp_ms": timestamp_ms,
            }

        fresh = (now - self._last_update) <= self._stale_sec
        if not fresh:
            return {
                **self._latest_metrics,
                "status": "unknown",
                "posture": "unknown",
                "fresh": False,
                "timestamp_ms": timestamp_ms,
            }

        return {
            "status": self._status,
            **self._latest_metrics,
            "fresh": True,
            "timestamp_ms": timestamp_ms,
        }
