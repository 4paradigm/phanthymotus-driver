"""Bumi physical posture, leg load and fall/tilt alarm evaluator (pure Python, ROS-free)."""

from __future__ import annotations

import math
import threading
import time


class PostureEvaluator:
    HIP_PITCH_INDICES = (4, 14)   # l_leg_pitch_joint, r_leg_pitch_joint
    KNEE_INDICES = (7, 17)        # l_knee_pitch_joint, r_knee_pitch_joint
    # Primary weight-bearing leg joints on Bumi (hip pitch/roll, knee pitch, ankle pitch).
    # Measured on hardware: Bumi stands nearly straight-legged (knee q ~0.17 rad, knee tau
    # ~1.1 N*m) while hip roll (~12.9 N*m) and ankle pitch (~3.9 N*m) carry static stance load;
    # prone/idle max across these joints is ~3.6 N*m.
    LEG_LOAD_INDICES = (4, 5, 7, 8, 14, 15, 17, 18)

    def __init__(
        self,
        tilt_warn_deg: float = 15.0,      # 3D tilt angle (deg) from vertical to trigger "tilted" warning
        fall_deg: float = 50.0,           # 3D tilt angle (deg) from vertical to classify as "fallen" / "lying"
        knee_folded_rad: float = 1.5,     # Mean knee pitch (rad) above which posture is "squat"
        knee_extended_rad: float = 0.6,   # Mean knee pitch (rad) below which posture is "standing" (else "crouched")
        loaded_tau_nm: float = 6.0,       # Peak support-leg torque (N*m) threshold indicating ground load
        debounce_sec: float = 0.25,       # Symmetric duration (s) tilt must persist to set or clear alarm status
        stale_sec: float = 1.0,           # Maximum age (s) before a snapshot is marked stale ("unknown")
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
        self._lock = threading.Lock()
        self._status: str = "unknown"
        self._warn_since: float | None = None
        self._fall_since: float | None = None
        self._recover_since: float | None = None
        self._latest_metrics: dict = {}

    def update(
        self,
        rpy_rad: list[float] | tuple[float, ...],
        hip_pitch_rads: list[float] | tuple[float, ...],
        knee_rads: list[float] | tuple[float, ...],
        knee_taus_nm: list[float] | tuple[float, ...],
        leg_taus_nm: list[float] | tuple[float, ...] | None = None,
        now: float | None = None,
    ) -> dict:
        if now is None:
            now = time.monotonic()

        if len(rpy_rad) < 2 or not hip_pitch_rads or not knee_rads or not knee_taus_nm:
            raise ValueError("incomplete posture sample")

        with self._lock:
            if self._last_update is not None and (now - self._last_update) > self._stale_sec:
                self._warn_since = None
                self._fall_since = None
                self._recover_since = None
                self._status = "unknown"

            roll_rad = float(rpy_rad[0])
            pitch_rad = float(rpy_rad[1])
            roll_deg = math.degrees(roll_rad)
            pitch_deg = math.degrees(pitch_rad)
            cos_tilt = max(-1.0, min(1.0, math.cos(roll_rad) * math.cos(pitch_rad)))
            tilt_deg = math.degrees(math.acos(cos_tilt))

            hip_rad = sum(float(v) for v in hip_pitch_rads) / len(hip_pitch_rads)
            knee_rad = sum(float(v) for v in knee_rads) / len(knee_rads)
            knee_tau_nm = max(abs(float(v)) for v in knee_taus_nm)
            support_taus = leg_taus_nm if leg_taus_nm else knee_taus_nm
            leg_tau_nm = max(abs(float(v)) for v in support_taus)

            if self._status == "unknown":
                self._status = "ok"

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
                self._recover_since = None
            elif self._status != "fallen" and self._warn_since is not None and (now - self._warn_since) >= self._debounce_sec:
                self._status = "tilted"
                self._recover_since = None
            elif self._status == "fallen":
                if tilt_deg < self._fall_deg:
                    if self._recover_since is None:
                        self._recover_since = now
                    if (now - self._recover_since) >= self._debounce_sec:
                        self._status = "tilted" if tilt_deg >= self._tilt_warn_deg else "ok"
                        self._recover_since = None
                else:
                    self._recover_since = None
            elif self._status == "tilted":
                if tilt_deg < self._tilt_warn_deg:
                    if self._recover_since is None:
                        self._recover_since = now
                    if (now - self._recover_since) >= self._debounce_sec:
                        self._status = "ok"
                        self._recover_since = None
                else:
                    self._recover_since = None

            if self._status == "fallen":
                posture = "lying"
            elif knee_rad > self._knee_folded_rad:
                posture = "squat"
            elif knee_rad < self._knee_extended_rad:
                posture = "standing"
            else:
                posture = "crouched"

            loaded = (self._status != "fallen") and (leg_tau_nm > self._loaded_tau_nm)

            self._latest_metrics = {
                "posture": posture,
                "loaded": loaded,
                "roll_deg": round(roll_deg, 1),
                "pitch_deg": round(pitch_deg, 1),
                "tilt_deg": round(tilt_deg, 1),
                "knee_rad": round(knee_rad, 3),
                "hip_pitch_rad": round(hip_rad, 3),
                "knee_tau_nm": round(knee_tau_nm, 2),
                "leg_tau_nm": round(leg_tau_nm, 2),
            }
            self._last_update = now
            return self._snapshot_unlocked(now)

    def snapshot(self, now: float | None = None) -> dict:
        if now is None:
            now = time.monotonic()
        with self._lock:
            return self._snapshot_unlocked(now)

    def _snapshot_unlocked(self, now: float) -> dict:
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
                "leg_tau_nm": None,
                "fresh": False,
                "timestamp_ms": timestamp_ms,
            }

        fresh = (now - self._last_update) <= self._stale_sec
        if not fresh:
            return {
                **self._latest_metrics,
                "status": "unknown",
                "posture": "unknown",
                "loaded": False,
                "fresh": False,
                "timestamp_ms": timestamp_ms,
            }

        return {
            "status": self._status,
            **self._latest_metrics,
            "fresh": True,
            "timestamp_ms": timestamp_ms,
        }
