"""Panther OmniPicker feedback clamping, opening width and grasp judgement.

Pure functions, testable without ROS; ``device.PantherDevice`` applies them to
the ``gripper`` card.

Feedback clamping
-----------------
``/<side>_gripper/joint_states`` sometimes reports negative values, often
around -32.7xx, while the fingers are near the open end. The vendor explained
(2026-12-08) that a fast opening overshoots zero at the fully open stop, and
that negative readings should be set to zero. With
``clamp_negative_feedback: true`` the card does that to position and effort
where the feedback arrives.

Opening width
-------------
Commands are a normalized position (0 open, 1 closed) with a fixed internal
force limit and no speed or force setting, so ``close`` keeps squeezing at
that limit (a 60 mm water bottle was crushed on 2026-12-04). The linkage is not
linear. Measured on the right gripper (2026-12-04):

====================  ===========  ===========
object                position     width (mm)
====================  ===========  ===========
fully open            0.0          97 (tape)
7.3 cm rigid          0.316        73
2.7 cm rigid          0.67         27
empty close           0.927        0
empty set 0.5         0.5          ~50 (checked by eye)
====================  ===========  ===========

``width = offset + amplitude * cos(phase + rate * position)`` passes through
the four measured points and agreed with ``set 0.5``. ``closed_position`` is
where the empty gripper stops when commanded fully closed.

Grasp judgement
---------------
Commanded narrower than the object, the fingers stop at its edges, more open
than the command. Stopping at least ``threshold`` (position units) short of the
command means something is between the fingers. Effort cannot tell: it reads
the same 0.5 limit when holding and when closed empty. A soft object squeezed
all the way to the command reads as empty.
"""

from __future__ import annotations

import math

CURVE_FIELDS = ("offset_mm", "amplitude_mm", "phase_rad", "rate_rad", "closed_position")


def _number(value):
    return (not isinstance(value, bool) and isinstance(value, (int, float))
            and math.isfinite(value))


def clamp_negative(value):
    """Return ``(value, clamped)``, a negative reading set to zero."""
    if _number(value) and value < 0:
        return 0.0, True
    return value, False


def clamp_negatives(values):
    """Return ``(list, number clamped)``."""
    out, clamped = [], 0
    for value in values:
        value, fixed = clamp_negative(value)
        out.append(value)
        clamped += fixed
    return out, clamped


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
        # Width must fall monotonically from open to closed.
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
    # A command past the empty closed position cannot be reached even empty.
    return min(float(commanded), closed_position) - float(stopped) >= threshold


def settled(samples, tolerance=0.003, count=3):
    """True once the last ``count`` steps between samples are under ``tolerance``."""
    recent = samples[-(count + 1):]
    if len(recent) < count + 1 or not all(_number(value) for value in recent):
        return False
    return all(abs(b - a) < tolerance for a, b in zip(recent, recent[1:]))
