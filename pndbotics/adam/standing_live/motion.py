"""NUC reference integration, in head_cmd order (pitch, yaw), radians."""
import math

# The measured +5° sweep used a two-second quintic (peak 1.875 * span / T).
SPAN = math.radians(5)
SPEED = SPAN * 1.875 / 2
ACCEL = SPAN * (10 / math.sqrt(3)) / 4
LIMITS = tuple(map(math.radians, (45, 55)))


def integrate(target, measured, speed, dt, lower, upper, lead):
    """Bound the step even if a measured position moves the lead window."""
    value = target + speed * dt
    if speed > 0:
        return max(target, min(value, upper, measured + lead))
    return min(target, max(value, lower, measured - lead))


class Neck:
    def __init__(self, angles, pitch=False):
        self.origin = self.target = tuple(angles)
        self.pitch = pitch
        self.speed = [0., 0.]
        if any(abs(q) > limit for q, limit in zip(angles, LIMITS)):
            raise ValueError("standing origin outside active pitch/yaw range")

    def step(self, measured, rates, dt):
        dt = min(max(dt, 0.), .01)
        result = []
        for i, (q, rate) in enumerate(zip(measured, rates, strict=True)):
            initial, target = self.origin[i], self.target[i]
            if not math.isfinite(q) or abs(target-q) > 2*SPAN:
                raise ValueError(f"neck axis {i} tracking error {math.degrees(target-q):.2f}° > 10°")
            if not rate or (not i and not self.pitch):
                # Zero, expiry and pause stop integration immediately. Keep the last
                # reference rather than snapping back to a delayed encoder angle.
                self.speed[i] = 0.
            else:
                v = self.speed[i]
                if rate*v < 0:
                    v = 0.  # no coasting in the previous direction on a reversal
                self.speed[i] = max(-SPEED, min(SPEED, max(v-ACCEL*dt, min(v+ACCEL*dt, rate))))
            limit = LIMITS[i]
            # Only the positive yaw sweep and its return have field evidence.
            lower = max(-limit, initial-SPAN) if i == 0 else initial
            result.append(integrate(target, q, self.speed[i], dt,
                                    lower, min(limit, initial+SPAN), SPAN))
        self.target = tuple(result)
        return self.target
