"""Q1 velocity frame transport contract at the vendor process boundary.

Command freshness, arbitration, per-axis limits, slew and radial limits belong
to the shared Core-domain ControlSink. The vendor controller also bounds slew
from its last published velocity because queue admission can precede a refusal.
This module only rejects malformed data
that could not safely be interpreted by the vendor process, plus the constants
used to configure the shared descriptor and the vendor lease.
"""

import math

MAX_ACCEL_STEP = 0.20
MAX_LINEAR_SPEED = 0.30
MAX_YAW_SPEED = 0.30
MAX_AGE_MS = 300
# Provisional observation budget for commissioning. Q1 detector cadence and
# end-to-end image age still require measurement before envelope validation.
MAX_OBSERVATION_AGE_MS = 500
FUTURE_TOLERANCE_MS = 50


def validate_frame(frame):
    """Validate only the serialized frame shape crossing into the vendor link.

    ControlSink admits time and motion-envelope policy. The vendor link preserves
    the remaining command and observation lifetime across its queue and RPCs. A stop frame may
    carry ``obs_stamp_ms=None`` because it is a driver-generated primitive and
    has no sensor observation to timestamp.
    """
    required = {"seq", "stamp_ms", "obs_stamp_ms", "ttl_ms", "values"}
    if not isinstance(frame, dict) or set(frame) != required:
        return "velocity frame fields do not match the Q1 vendor link contract"
    if type(frame["seq"]) is not int or frame["seq"] < 1:
        return "velocity frame sequence is invalid"
    try:
        valid_times = (
            type(frame["stamp_ms"]) in (int, float)
            and math.isfinite(frame["stamp_ms"])
            and type(frame["ttl_ms"]) in (int, float)
            and math.isfinite(frame["ttl_ms"])
            and frame["ttl_ms"] > 0
            and (frame["obs_stamp_ms"] is None
                 or (type(frame["obs_stamp_ms"]) in (int, float)
                     and math.isfinite(frame["obs_stamp_ms"])))
        )
    except OverflowError:
        valid_times = False
    if not valid_times:
        return "velocity frame timestamps or TTL are invalid"
    values = frame["values"]
    if not isinstance(values, list) or len(values) != 3:
        return "velocity frame values are invalid"
    try:
        valid_values = all(type(value) in (int, float) and math.isfinite(value)
                           for value in values)
    except OverflowError:
        valid_values = False
    if not valid_values:
        return "velocity frame values are invalid"
    return None
