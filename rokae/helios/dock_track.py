"""Map-frame dock tracker: fuse many V-block detections into one estimate.

The dock does not move; the base does.  Each validated rear-camera detection
(apex_x, apex_y, bis in the base frame) is transformed into the MAP frame with
the localization pose at the moment the frame was captured.  In the map frame
all detections of the same dock coincide, regardless of how the base was
moving, turning or being pushed, so they can be combined robustly:

  - noise: a median over up to ``max_dets`` frames instead of 5, with no
    motion lag (the 5-frame base-frame median lagged ~2 frames while moving);
  - occlusion: when the block leaves the camera view in the last centimetres,
    or a person blocks it, the estimate is held and re-projected into the
    current base frame with the live pose for up to ``hold_s``;
  - disturbance: a push moves the base pose, not the dock, so the re-projected
    error reflects the push immediately and the controller corrects it;
  - outliers / relocalization jumps: detections far from the estimate are
    rejected; a run of consistent rejections re-initialises the track.

Pure Python (the VMR SDK interpreter has no numpy).
"""

from __future__ import annotations

import math


def _median(vals):
    s = sorted(vals)
    n = len(s)
    if n == 0:
        return None
    return s[n // 2] if n % 2 else 0.5 * (s[n // 2 - 1] + s[n // 2])


def _axial_mean(angles):
    """Robust mean of axial angles (mod pi) via angle doubling."""
    c = sum(math.cos(2 * a) for a in angles)
    s = sum(math.sin(2 * a) for a in angles)
    return 0.5 * math.atan2(s, c)


def _axial_diff(a, b):
    """Signed difference of axial angles (mod pi), in (-pi/2, pi/2]."""
    d = (a - b) % math.pi
    if d > math.pi / 2:
        d -= math.pi
    return d


def base_to_map(pose, ax, ay, bis_deg):
    """Detection in the base frame -> (x, y, phi) in the map frame."""
    px, py, yaw = pose
    c, s = math.cos(yaw), math.sin(yaw)
    return (px + c * ax - s * ay,
            py + s * ax + c * ay,
            (yaw + math.radians(bis_deg)) % math.pi)


def map_to_base(pose, mx, my, phi):
    """Map-frame dock (x, y, phi) -> (apex_x, apex_y, bis_deg) in base frame."""
    px, py, yaw = pose
    dx, dy = mx - px, my - py
    c, s = math.cos(yaw), math.sin(yaw)
    return (c * dx + s * dy, -s * dx + c * dy,
            math.degrees((phi - yaw) % math.pi))


class DockTracker:
    def __init__(self, max_dets=25, window_s=4.0, hold_s=3.0, min_dets=3,
                 gate_m=0.04, gate_deg=4.0, reset_after=5,
                 max_std_m=0.008, max_std_deg=1.2):
        self.max_dets = int(max_dets)
        self.window_s = float(window_s)
        self.hold_s = float(hold_s)
        self.min_dets = int(min_dets)
        self.gate_m = float(gate_m)
        self.gate_rad = math.radians(gate_deg)
        self.reset_after = int(reset_after)
        self.max_std_m = float(max_std_m)
        self.max_std_rad = math.radians(max_std_deg)
        self.dets = []        # (mono, x, y, phi)
        self.rejected = []    # consecutive gated-out detections
        self.last_mono = float("-inf")
        self.resets = 0
        self.accepted = 0

    def reset(self):
        self.dets = []
        self.rejected = []

    def _trim(self, now):
        self.dets = [d for d in self.dets if now - d[0] <= self.window_s]
        if len(self.dets) > self.max_dets:
            self.dets = self.dets[-self.max_dets:]

    def _center(self):
        if not self.dets:
            return None
        return (_median([d[1] for d in self.dets]),
                _median([d[2] for d in self.dets]),
                _axial_mean([d[3] for d in self.dets]))

    def add(self, mono, x, y, phi):
        """Ingest one map-frame detection.  Returns True if accepted."""
        if mono <= self.last_mono:
            return False
        self.last_mono = mono
        self._trim(mono)
        center = self._center() if len(self.dets) >= self.min_dets else None
        if center is not None:
            far = (math.hypot(x - center[0], y - center[1]) > self.gate_m
                   or abs(_axial_diff(phi, center[2])) > self.gate_rad)
            if far:
                self.rejected.append((mono, x, y, phi))
                self.rejected = self.rejected[-self.reset_after:]
                if len(self.rejected) >= self.reset_after:
                    # Consistent "outliers" = the world (or localization)
                    # really moved: restart from them if they agree.
                    xs = [r[1] for r in self.rejected]
                    ys = [r[2] for r in self.rejected]
                    if max(xs) - min(xs) <= self.gate_m and \
                            max(ys) - min(ys) <= self.gate_m:
                        self.dets = list(self.rejected)
                        self.resets += 1
                        self.rejected = []
                return False
        self.rejected = []
        self.dets.append((mono, x, y, phi))
        self.accepted += 1
        self._trim(mono)
        return True

    def estimate(self, now):
        """Fused map-frame dock, or None if not confident.

        Returns dict(x, y, phi, n, std_m, std_deg, age_s).
        """
        # No trimming here: during occlusion no new frames arrive and the
        # last good set is deliberately held (bounded by hold_s below).
        if len(self.dets) < self.min_dets:
            return None
        newest = self.dets[-1][0]
        age = now - newest
        if age > self.hold_s:
            return None
        cx, cy, cphi = self._center()
        # Robust spread: MAD scaled to sigma, then standard error of median.
        n = len(self.dets)
        mad_xy = _median([math.hypot(d[1] - cx, d[2] - cy) for d in self.dets])
        mad_a = _median([abs(_axial_diff(d[3], cphi)) for d in self.dets])
        sigma_xy = 1.4826 * mad_xy
        sigma_a = 1.4826 * mad_a
        if sigma_xy > self.max_std_m * 2.5 or sigma_a > self.max_std_rad * 2.5:
            return None       # detections disagree: do not steer on them
        se = 1.2533 / math.sqrt(n)
        return {"x": cx, "y": cy, "phi": cphi, "n": n,
                "std_m": sigma_xy * se, "std_deg": math.degrees(sigma_a * se),
                "sigma_m": sigma_xy, "age_s": age}
