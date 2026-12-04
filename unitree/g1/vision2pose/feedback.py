"""Read-only preview data from the installed G1 Driver's joints card."""

import numpy as np

from pose2control.joints import G1_MOTORS

MAX_FEEDBACK_AGE = 0.30


class JointFeedback:
    def __init__(self):
        self.position = self.velocity = self.received = None

    def observe(self, message, now):
        samples = {joint["idx"]: joint for joint in message["joints"]}
        position, velocity = np.asarray(
            [[samples[index][key] for index in G1_MOTORS] for key in ("q", "dq")],
            dtype=float,
        )
        if not np.isfinite(position).all() or not np.isfinite(velocity).all():
            raise ValueError("G1 关节反馈无效")
        self.position, self.velocity, self.received = position, velocity, now

    def fresh(self, now):
        return self.received is not None and 0 <= now - self.received <= MAX_FEEDBACK_AGE
