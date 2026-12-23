"""Grip and chord semantics adapted from agibot/A3/teleop_session.py.

Called synchronously for every PICO edge under the card lock. Only the last
pose is consumed by the independent Adam output clock.
"""

from collections import deque

from common.teleop_contract import validate_input
from adam_teleop_motion import heading, SIDES

# Three 50 Hz Adam periods, over four frames at the observed 72 Hz.
MAX_AGE_NS = 60_000_000
TRIGGER_DEADBAND = 0.05


class Operator:
    def __init__(self, clock_id, hands_enabled=False):
        self.hands_enabled = hands_enabled
        self.clock_id = clock_id
        self.last = self.identity = self.align = None
        self.epoch = self.generation = 0
        self.gaps = deque(maxlen=1024)
        self.gap_count = self.over_limit = self.max_gap_ns = self.max_delivery_ns = 0
        self.timeouts = self.stale_frames = 0
        self.end_interval()
        self.reset("waiting_baseline_confirmation")

    def reset(self, reason, *, forget=True):
        self.generation += 1
        self.engaged = self.released = False
        self.chord = None
        self.reason = reason
        if forget:
            self.align = None

    def end_interval(self):
        # Intentional pauses and release ramps do not measure wireless silence.
        self.previous_stamp = None
        self.expired = False

    def timing(self):
        gaps = sorted(self.gaps)

        def percentile(p):
            return round(gaps[(len(gaps) * p - 1) // 100] / 1e6, 3) if gaps else None

        return dict(
            limit_ms=MAX_AGE_NS // 1_000_000,
            intervals=self.gap_count,
            window=len(gaps),
            p95_ms=percentile(95),
            p99_ms=percentile(99),
            max_ms=round(self.max_gap_ns / 1e6, 3) if self.gap_count else None,
            over_limit=self.over_limit,
            timeouts=self.timeouts,
            stale_frames=self.stale_frames,
            max_delivery_ms=round(self.max_delivery_ns / 1e6, 3),
        )

    def expire(self, now):
        if self.previous_stamp is None or self.expired:
            return
        if not 0 <= now - self.previous_stamp <= MAX_AGE_NS:
            self.expired = True
            self.timeouts += 1
            self.reset("input_stale")

    def receive(self, value, now):
        self.expire(now)
        try:
            frame = validate_input(value, now_ns=now, clock_id=self.clock_id, max_age_ns=MAX_AGE_NS)
        except ValueError as exc:
            if str(exc) != "input_stale":
                raise
            self.stale_frames += 1
            self.reset("input_stale")
            return
        identity = tuple(frame[k] for k in ("instance_id", "device_id", "connection_epoch", "space_epoch"))
        stamp = frame["received_monotonic_ns"]
        if self.identity:
            if identity[:2] != self.identity[:2]:
                raise ValueError("source_changed_restart_required")
            if identity[2:] < self.identity[2:]:
                raise ValueError("old_input_epoch")
            if identity == self.identity and frame["sequence"] <= self.last["sequence"]:
                return
            if identity == self.identity and frame["source_monotonic_ns"] <= self.last["source_monotonic_ns"]:
                raise ValueError("source_time_regressed")
            if stamp < self.last["received_monotonic_ns"]:
                raise ValueError("time_regressed")
            if identity != self.identity:
                self.reset("input_epoch_changed")
                self.end_interval()
        # Both timestamps are on the same host. An XR source timestamp is
        # on another clock and must never be subtracted from local arrival.
        if self.previous_stamp is not None:
            gap = stamp - self.previous_stamp
            self.gaps.append(gap)
            self.gap_count += 1
            self.max_gap_ns = max(self.max_gap_ns, gap)
            self.over_limit += int(gap > MAX_AGE_NS)
        self.max_delivery_ns = max(self.max_delivery_ns, now - stamp)
        self.previous_stamp = stamp
        self.expired = False
        self.last, self.identity = frame, identity
        if not all(frame[k]["tracked"] for k in (*SIDES, "head_reference")):
            self.reset("tracking_lost")
            return
        buttons = []
        for side, names in zip(SIDES, ("xy", "ab")):
            for key in names:
                b = frame[side].get("controls", {}).get("buttons", {}).get(key, {})
                if not b.get("available") or type(b.get("pressed")) is not bool:
                    self.reset("buttons_unavailable")
                    return
                if b["pressed"]:
                    buttons.append(key)
        hands = [frame[k] for k in SIDES]
        opened = all(h["grip"] < 0.5 for h in hands)
        held = all(h["grip"] >= 0.5 for h in hands)
        if buttons:
            if self.engaged:
                self.reset("operator_pause", forget=False)
            self.released = False
            key = "".join(buttons)
            if not opened or key not in ("xa", "yb"):
                self.chord = None
            elif self.chord is None or self.chord[0] != key:
                self.chord = (key, stamp)
            elif self.chord[1] is not None and stamp - self.chord[1] >= 1_000_000_000:
                self.reset("operator_finish" if key == "yb" else "waiting_baseline_confirmation")
                if key == "xa":
                    self.align = heading(frame)
                    self.epoch += 1
                    self.reason = "release_buttons_then_regrip"
                self.chord = (key, None)
            return
        self.chord = None
        if self.align is None:
            return
        if self.engaged and not held:
            self.reset("operator_pause", forget=False)
        if opened:
            self.released = True
            self.reason = "regrip_required"
        if held and self.released:
            self.released = False
            if self.hands_enabled and any(h["trigger"] > TRIGGER_DEADBAND for h in hands):
                self.reason = "release_triggers_and_regrip"
                return
            self.generation += 1
            self.engaged = True
            self.reason = "engaged"
