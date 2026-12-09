"""Bounded latest-sample cache shared by passive M20 telemetry cards."""
import copy
import math
import threading
import time


def clean(value):
    """Preserve JSON structure; a non-finite measurement is unknown, not zero."""
    if isinstance(value, dict):
        return {key: clean(item) for key, item in value.items()}
    if isinstance(value, (list, tuple)):
        return [clean(item) for item in value]
    if isinstance(value, float) and not math.isfinite(value):
        return None
    return value


class RecentSample:
    def __init__(self, project, valid, max_age_s, clock=time.monotonic):
        self.project, self.valid, self.max_age_s = project, valid, max_age_s
        self.clock = clock
        self.lock = threading.Lock()
        self.sample = None
        self.received = None

    def update(self, raw):
        with self.lock:
            received = self.clock()
            sample = self.project(raw, int(time.time() * 1000))
            self.sample, self.received = sample, received
            return copy.deepcopy(sample)

    def snapshot(self):
        with self.lock:
            age = None if self.received is None else max(0., self.clock() - self.received)
            status = ("waiting" if age is None else "stale" if age > self.max_age_s else
                      "fresh" if self.valid(self.sample) else "invalid")
            return {"data_status": status, "age_s": age,
                    "sample": copy.deepcopy(self.sample) if status == "fresh" else None}
