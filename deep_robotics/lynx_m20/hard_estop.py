"""Passive hard E-stop feedback. No raw code is a verified safety state."""
import threading
import time


class HardEstopStatus:
    def __init__(self, clock=time.monotonic, max_age_s=3.0):
        self.clock = clock
        self.max_age_s = max_age_s
        self.lock = threading.Lock()
        self.value = None
        self.received = None
        self.received_at_ms = None

    def _snapshot_locked(self):
        age = None if self.received is None else max(0.0, self.clock() - self.received)
        status = ("waiting" if age is None else "invalid" if self.value is None else
                  "stale" if age > self.max_age_s else "fresh")
        return {"value": self.value if status == "fresh" else None,
                "sample_status": status, "age_s": age,
                "received_at_ms": self.received_at_ms,
                "estop_engaged": None, "meaning_verified": False,
                "safety_verified": False}

    def update(self, value):
        with self.lock:
            self.value = value if type(value) is int and -(2**31) <= value < 2**31 else None
            self.received = self.clock()
            self.received_at_ms = int(time.time() * 1000)
            return self._snapshot_locked()

    def snapshot(self):
        with self.lock:
            return self._snapshot_locked()
