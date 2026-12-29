"""OmniPicker width curve, feedback clamping and grasp judgement helpers.

Pure functions (no ROS) used by ``eef_grasp``. The opening width follows the
measured right-gripper calibration:

``width_mm = offset + amplitude * cos(phase + rate * position)``

where ``position`` is the vendor's normalized gripper command (0 = open,
1 = closed). Stopping short of a closing command indicates an object between
the fingers; negative feedback near the open stop is an overshoot and reads 0.
"""

from __future__ import annotations

import math

CURVE_FIELDS = ("offset_mm", "amplitude_mm", "phase_rad", "rate_rad", "closed_position")


def _number(value):
    return (not isinstance(value, bool) and isinstance(value, (int, float))
            and math.isfinite(value))


def clamp_negative(value):
    """Return ``(value, clamped)``; negative readings become zero."""
    if _number(value) and value < 0:
        return 0.0, True
    return value, False


class WidthCurve:
    """Opening width in mm for one calibrated gripper."""

    def __init__(self, values):
        if not isinstance(values, dict):
            raise ValueError("gripper width calibration must be a mapping")
        missing = [name for name in CURVE_FIELDS if name not in values]
        if missing:
            raise ValueError("gripper width calibration is missing: " + ", ".join(missing))
        if not all(_number(values[name]) for name in CURVE_FIELDS):
            raise ValueError("gripper width calibration values must be finite numbers")
        self.offset = float(values["offset_mm"])
        self.amplitude = float(values["amplitude_mm"])
        self.phase = float(values["phase_rad"])
        self.rate = float(values["rate_rad"])
        self.closed_position = float(values["closed_position"])
        if self.amplitude <= 0 or self.rate <= 0:
            raise ValueError("gripper width calibration amplitude and rate must be positive")
        if not 0.0 < self.closed_position <= 1.0:
            raise ValueError("gripper width calibration closed_position must be in (0, 1]")
        if self.phase < 0 or self.phase + self.rate * self.closed_position > math.pi:
            raise ValueError("gripper width calibration is not monotonic over [0, closed_position]")
        self.max_width = self.width(0.0)
        self.min_width = self.width(self.closed_position)

    def width(self, position):
        position = min(max(float(position), 0.0), self.closed_position)
        return self.offset + self.amplitude * math.cos(self.phase + self.rate * position)

    def position(self, width_mm):
        """Normalized command for an opening of ``width_mm`` (must be in range)."""
        width = float(width_mm)
        if not math.isfinite(width):
            raise ValueError("width_mm must be finite")
        if not self.min_width - 0.05 <= width <= self.max_width + 0.05:
            raise ValueError(f"width_mm must be in [{max(self.min_width, 0.0):.0f}, {self.max_width:.0f}]")
        ratio = min(max((width - self.offset) / self.amplitude, -1.0), 1.0)
        position = (math.acos(ratio) - self.phase) / self.rate
        return min(max(position, 0.0), self.closed_position)


def judge_holding(commanded, stopped, closed_position, threshold):
    """True if the fingers stopped short of the command, None if unknown."""
    if not _number(stopped) or not -0.1 <= stopped <= 1.1:
        return None
    return min(float(commanded), closed_position) - float(stopped) >= threshold


def settled(samples, tolerance=0.003, count=3):
    """True once the last ``count`` steps between samples are under ``tolerance``."""
    recent = samples[-(count + 1):]
    if len(recent) < count + 1 or not all(_number(value) for value in recent):
        return False
    return all(abs(b - a) < tolerance for a, b in zip(recent, recent[1:]))
