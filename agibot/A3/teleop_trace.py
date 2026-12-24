"""Bounded monotonic timing/event trace. No files, credentials or pose payloads.

One shared recorder spans preview coordinator, IPC thread and reference scheduler.
First-fault capture is called by the scheduler, not by a later MCP query. Sampling
is a diagnostic aid, not a real-time guarantee. No per-frame log writes.
"""
from collections import deque
import copy
import math
import threading
import time


class TimingTrace:
    def __init__(self, *, clock=time.monotonic_ns, event_capacity=192, sample_capacity=256):
        self.clock = clock
        self.events = deque(maxlen=event_capacity)
        self.sample_capacity = sample_capacity
        self.metrics = {}
        self.lock = threading.Lock()
        self.first_fault = None
        self.event_count = 0
        self.freeze_count = 0

    def event(self, kind, **fields):
        # Callers supply scalar IDs/durations only, never input/pose payloads.
        if len(fields) > 20 or any(not isinstance(v, (str, int, float, bool, type(None)))
                                   for v in fields.values()):
            raise ValueError("invalid_trace_event")
        with self.lock:
            self.event_count += 1
            self.events.append({"at_ns": self.clock(), "kind": kind, **fields})

    def observe(self, name, duration_ns):
        if not isinstance(duration_ns, (int, float)) or not math.isfinite(duration_ns) or duration_ns < 0:
            return
        with self.lock:
            if name not in self.metrics:
                if len(self.metrics) >= 64:
                    return
                self.metrics[name] = {"count": 0, "sum_ns": 0., "max_ns": 0.,
                                      "recent": deque(maxlen=self.sample_capacity)}
            item = self.metrics[name]
            item["count"] += 1
            item["sum_ns"] += duration_ns
            item["max_ns"] = max(item["max_ns"], duration_ns)
            item["recent"].append(duration_ns)

    def _summary(self):
        values = {}
        for name, item in self.metrics.items():
            recent = sorted(item["recent"])
            values[name] = {"count": item["count"], "mean_ms": item["sum_ns"]/item["count"]/1e6,
                "max_ms": item["max_ns"]/1e6, "window_samples": len(recent),
                "p50_ms": recent[(len(recent)-1)//2]/1e6,
                "p95_ms": recent[max(0, math.ceil(.95*len(recent))-1)]/1e6}
        return values

    def freeze(self, reason, **fields):
        with self.lock:
            self.freeze_count += 1
            if self.first_fault is None:
                self.first_fault = {"at_ns": self.clock(), "reason": reason,
                    "context": copy.deepcopy(fields), "metrics": self._summary(),
                    "events": list(self.events)}

    def snapshot(self, *, event_limit=48):
        with self.lock:
            return copy.deepcopy({"clock": "host_monotonic_ns", "metrics": self._summary(),
                "event_count": self.event_count, "events": list(self.events)[-event_limit:],
                "freeze_count": self.freeze_count, "first_fault": self.first_fault,
                "event_capacity": self.events.maxlen, "sample_capacity": self.sample_capacity})
