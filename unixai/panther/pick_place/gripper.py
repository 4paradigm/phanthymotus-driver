"""Opening width of the Panther OmniPicker in millimetres.

The vendor command is a normalized position (0 open, 1 closed) with a fixed
internal force limit and no speed or force setting. ``close`` therefore keeps
squeezing at that limit: a 60 mm water bottle was crushed on 2026-12-04. This
card commands a position a few millimetres narrower than the measured object
instead, which bounds the squeeze.

The linkage is not linear. Measured on the right gripper (2026-12-04):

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
the four measured points; ``set 0.5`` agreed with it. Recalibrate per robot
through the card configuration when a gripper is replaced.
"""

from __future__ import annotations

import math

DEFAULT_CURVE = {"offset_mm": 44.5, "amplitude_mm": 53.8, "phase_rad": 0.22, "rate_rad": 2.51}
# Position the empty gripper settles at when fully closed.
CLOSED_POSITION = 0.927
# Feedback outside this band is not a plausible finger position. The vendor
# node has been seen to report -32.7xx near the open end; such samples are
# ignored here rather than reinterpreted (see the README).
VALID_FEEDBACK = (-0.1, 1.1)


class GripperCurve:
    def __init__(self, curve=None):
        values = dict(DEFAULT_CURVE, **(curve or {}))
        self.offset = float(values["offset_mm"])
        self.amplitude = float(values["amplitude_mm"])
        self.phase = float(values["phase_rad"])
        self.rate = float(values["rate_rad"])
        if not all(math.isfinite(v) for v in (self.offset, self.amplitude, self.phase, self.rate)):
            raise ValueError("gripper curve must be finite")
        if self.amplitude <= 0 or self.rate <= 0:
            raise ValueError("gripper curve amplitude and rate must be positive")
        # Width must fall monotonically over the commanded range.
        if self.phase < 0 or self.phase + self.rate * CLOSED_POSITION > math.pi:
            raise ValueError("gripper curve is not monotonic over [0, closed]")
        self.max_width = self.width(0.0)

    def width(self, position):
        position = min(max(float(position), 0.0), CLOSED_POSITION)
        return self.offset + self.amplitude * math.cos(self.phase + self.rate * position)

    def position(self, width_mm):
        """Normalized command for an opening of ``width_mm``, clamped to [0, closed]."""
        width = float(width_mm)
        if not math.isfinite(width):
            raise ValueError("gripper width must be finite")
        if width >= self.max_width:
            return 0.0
        ratio = (width - self.offset) / self.amplitude
        ratio = min(max(ratio, -1.0), 1.0)
        position = (math.acos(ratio) - self.phase) / self.rate
        return min(max(position, 0.0), CLOSED_POSITION)


# Settled effort that means the fingers press on something. Measured on the right
# gripper on 2026-12-23: 0.05 or less empty at every position up to 0.90, and on
# a soft half-full water bottle 0.06, 0.11 and 0.135 at positions 0.484, 0.498
# and 0.513 while the fingers still reached each command. Beyond that range it
# says nothing: closed on itself the empty gripper reads 0.3 to 0.5.
CONTACT_EFFORT = 0.12
EFFORT_POSITION_LIMIT = 0.90


def _feedback(state, field):
    if not isinstance(state, dict) or not state.get("fresh"):
        return None
    data = state.get("data") or {}
    values = data.get(field) if isinstance(data, dict) else None
    if not isinstance(values, list) or not values:
        return None
    value = values[0]
    if isinstance(value, bool) or not isinstance(value, (int, float)) or not math.isfinite(value):
        return None
    return float(value)


def feedback_position(state):
    """Finger position from ``PantherDevice.gripper_state()[side]``, or None."""
    value = _feedback(state, "position")
    low, high = VALID_FEEDBACK
    return value if value is not None and low <= value <= high else None


def feedback_effort(state):
    """Finger effort from the same state, or None. Negative readings count as none, as for the position."""
    value = _feedback(state, "effort")
    return None if value is None else max(value, 0.0)


def touching(command, stopped, effort):
    """How the settled fingers show that something is between them, or None."""
    # Stopped short of the narrower command. 0.012 is about 1.5 mm of finger
    # travel mid-range: four times the 0.003 settling band, under the smallest
    # squeeze_mm (3 mm).
    if command - stopped >= 0.012:
        return "finger_stop_position"
    # A soft object gives way all the way to the command, but pushes back.
    if effort is not None and effort >= CONTACT_EFFORT and command <= EFFORT_POSITION_LIMIT:
        return "finger_effort"
    return None
