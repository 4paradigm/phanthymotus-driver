"""Y1 point-cloud mask in metres, after the checked transform to base_link."""
import math


class LaserSelfFilter:
    """Per-scan diagnostics for the square mask. Raw scan ports are unaffected."""

    HALF_EXTENT_M = 0.35
    PROFILE = "y1-base-link-box-350mm"

    def __init__(self, enabled):
        self.enabled = enabled
        self.candidates = {"left": 0, "right": 0}
        self.removed = 0
        self.has_remaining_obstacle = False

    def omit(self, forward, left):
        if abs(forward) <= self.HALF_EXTENT_M and abs(left) <= self.HALF_EXTENT_M:
            self.candidates["left" if left >= 0. else "right"] += 1
            if self.enabled:
                self.removed += 1
                return True
        # After masking, far returns alone cannot establish a usable obstacle
        # cloud. Allow for float32 rounding at Navi's 6 m near/far boundary.
        elif (self.enabled and not self.has_remaining_obstacle
              and math.hypot(forward, left) < 6. - 1e-6):
            self.has_remaining_obstacle = True
        return False
