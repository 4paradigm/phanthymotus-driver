"""Fail-closed velocity lease for a dedicated, watchdog-backed chassis port."""
import math
import threading
import time


class TagVelocity:
    def __init__(self, snapshot, port):
        self.snapshot = snapshot
        self.port = port
        self.lock = threading.Lock()
        self.closed = False
        self.sending = False
        self.timer = None
        self.sequence = 0
        self.last = (0., 0.)
        self.sent = None

    def _halt(self):
        self.closed = True
        if self.timer:
            self.timer.cancel()
        self.port.stop()

    def stop(self):
        with self.lock:
            if not self.closed:
                self._halt()

    def _expire(self, sequence):
        with self.lock:
            if self.sequence == sequence and not self.closed:
                self._halt()

    def twist(self, v, w, ttl):
        with self.lock:
            if self.closed:
                raise RuntimeError("velocity lease closed")
            if self.sending:
                self._halt()
                raise RuntimeError("overlapping velocity commands")
            now = time.monotonic()
            dt = .1 if self.sent is None else now - self.sent
            if not (0 < dt < .2 and 0 < ttl <= .2 and
                    math.isfinite(v) and math.isfinite(w) and 0 <= v <= .18 and abs(w) <= .32):
                self._halt()
                raise ValueError("invalid or late twist")
            if self.sent is not None and now >= self.deadline:
                self._halt()
                raise TimeoutError("expired velocity lease")
            def ramp(old, target, rate):
                change = rate * min(dt, .1)
                return old + max(-change, min(change, target-old))
            linear = min(v, ramp(self.last[0], min(v, .15), .1))
            angular = ramp(self.last[1], max(-.25, min(.25, w)), .5)
            self.sequence += 1
            if self.timer:
                self.timer.cancel()
            self.deadline = now + ttl
            self.timer = threading.Timer(ttl, self._expire, (self.sequence,))
            self.timer.daemon = True
            self.timer.start()
            self.sending = True
            deadline = self.deadline
        # A blocked sender must not hold the expiry lock. The port must
        # independently revoke pending sends on stop and enforce deadlines.
        try:
            if self.port.send_until(linear, angular, deadline) is not True:
                raise RuntimeError("velocity rejected")
            with self.lock:
                if self.closed or time.monotonic() >= deadline:
                    raise TimeoutError("late acknowledgement")
                self.sent, self.last = now, (linear, angular)
                self.sending = False
        except Exception:
            self.stop()
            raise
