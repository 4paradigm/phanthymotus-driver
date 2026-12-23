"""Bounded, per-source intrusion heartbeats. No device I/O or timer threads."""
import math
import threading
import time


def _number(value, name):
    if type(value) in (float, int):
        try:
            if math.isfinite(value) and value >= 0:
                return float(value)
        except OverflowError:
            pass
    raise ValueError(f'{name} must be a finite non-negative number')


class DynamicIntrusionMonitor:
    """Report the nearest live intrusion. Clear reports refresh only their source.

    In fail-closed mode every established sensor must keep reporting. Verification
    probes are transient and never register as required physical sensors.
    """
    MAX_SOURCES = 64

    def __init__(self, fail_closed_on_stale=False, *, clock=None):
        if type(fail_closed_on_stale) is not bool:
            raise ValueError('fail_closed_on_stale must be boolean')
        self._fail_closed = fail_closed_on_stale
        self._clock = time.monotonic if clock is None else clock
        self._lock = threading.Lock()
        self._reports = {}
        self._overflow_until = 0.0

    def _required(self, source):
        return self._fail_closed and not source.startswith('verify_safety_guard:')

    def update(self, intruded, source, min_distance_m, ttl_s=1.5):
        if type(intruded) is not bool:
            raise ValueError('intruded must be boolean')
        if (not isinstance(source, str) or not 1 <= len(source) <= 128
                or source.strip() != source or not source.isprintable()):
            raise ValueError('source must be a nonempty printable identifier of at most 128 characters')
        distance = _number(min_distance_m, 'min_distance_m')
        ttl = _number(ttl_s, 'ttl_s')
        with self._lock:
            now = self._clock()
            expires = now + ttl
            if not math.isfinite(expires) or expires <= now:
                raise ValueError('ttl_s must set a finite future deadline')
            if source not in self._reports and len(self._reports) >= self.MAX_SOURCES:
                for key, (end, _, _) in list(self._reports.items()):
                    if end <= now and not self._required(key):
                        del self._reports[key]
                if len(self._reports) >= self.MAX_SOURCES:
                    # Never evict a live alert to admit another sensor.
                    if intruded:
                        self._overflow_until = max(self._overflow_until, expires)
                    raise ValueError('Intrusion source capacity exceeded')
            self._reports[source] = (expires, intruded, distance)

    def __call__(self):
        with self._lock:
            now = self._clock()
            if now < self._overflow_until:
                return dict(intruded=True, source='source capacity exceeded', min_distance_m=0.0)
            best = None
            for source, (expires, intruded, distance) in self._reports.items():
                if expires <= now:
                    if not self._required(source):
                        continue
                    intruded, distance, source = True, 0.0, 'stale:' + source
                candidate = (not intruded, distance, source)
                if best is None or candidate < best:
                    best = candidate
            clear, distance, source = best or (True, 0.0, 'none')
            return dict(intruded=not clear, source=source, min_distance_m=distance)
