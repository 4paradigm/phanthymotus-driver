"""Grip and chord semantics adapted from agibot/A3/teleop_session.py.

Only admission and button edges run under the writer lock. The ROS callback
parses and validates first. The output clock consumes the latest pose.
"""

from collections import deque

from adam_teleop_motion import heading, SIDES

# Three 50 Hz Adam periods, over four frames at the observed 72 Hz.
MAX_AGE_NS = 60_000_000
TRIGGER_DEADBAND = 0.05


class Operator:
    def __init__(self, clock_id, hands_enabled=False, *, hold_ns=0, grip_timeout_s=0):
        self.grip_timeout_s = grip_timeout_s
        self.hold_since_ns = None
        self.release_age_ns = MAX_AGE_NS + hold_ns
        self.hands_enabled = hands_enabled
        self.clock_id = clock_id
        self.last = self.identity = self.align = None
        self.epoch = self.generation = 0
        self.gaps = deque(maxlen=1024)
        self.gap_count = self.over_limit = self.max_gap_ns = self.max_delivery_ns = 0
        self.timeouts = self.stale_frames = 0
        self.timeout_sites = {}
        self.max_before_callback_ns = self.max_decode_ns = self.max_lock_ns = 0
        self.late_previous = 0
        self.last_timeout = self.stale_age_ns = None
        self.stale_limit_ns = MAX_AGE_NS
        self.end_interval()
        self.reset("waiting_baseline_confirmation")

    def reset(self, reason, *, forget=True):
        self.generation += 1
        self.engaged = self.released = False
        self.chord = None
        self.reason = reason
        if forget:
            self.align = self.hold_since_ns = None

    def hold_remaining(self, now):
        if self.hold_since_ns is None or not self.grip_timeout_s or self.expired:
            return None
        return max(0.0, self.grip_timeout_s - (now - self.hold_since_ns) / 1e9)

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
            release_ms=self.release_age_ns / 1e6,
            intervals=self.gap_count,
            window=len(gaps),
            p95_ms=percentile(95),
            p99_ms=percentile(99),
            max_ms=round(self.max_gap_ns / 1e6, 3) if self.gap_count else None,
            over_limit=self.over_limit,
            timeouts=self.timeouts,
            timeout_sites=dict(self.timeout_sites),
            late_previous=self.late_previous,
            max_before_callback_ms=round(self.max_before_callback_ns / 1e6, 3),
            max_decode_ms=round(self.max_decode_ns / 1e6, 3),
            max_lock_ms=round(self.max_lock_ns / 1e6, 3),
            last_timeout=dict(self.last_timeout) if self.last_timeout else None,
            stale_frames=self.stale_frames,
            max_delivery_ms=round(self.max_delivery_ns / 1e6, 3),
        )

    def expire(self, now, *, site="writer_start", holding=False):
        if self.previous_stamp is None:
            return
        age = now - self.previous_stamp
        if self.expired:
            if holding and self.align is not None and age >= self.release_age_ns:
                self.stale_age_ns = age
                self.stale_limit_ns = self.release_age_ns
                self.reset("input_stale")
            return
        if 0 <= age <= MAX_AGE_NS:
            if holding and self.hold_remaining(now) == 0:
                self.reset("hold_timeout")
        else:
            self.stale_age_ns = age
            self.stale_limit_ns = self.release_age_ns if holding and age >= 0 else MAX_AGE_NS
            self.expired = True
            self.timeouts += 1
            self.timeout_sites[site] = self.timeout_sites.get(site, 0) + 1
            self.last_timeout = dict(
                site=site,
                sequence=self.last["sequence"],
                age_ms=round((now - self.previous_stamp) / 1e6, 3),
                mapped=self.align is not None,
                engaged=self.engaged,
            )
            # Cancel motion now. Allow one delivery window while holding.
            # Neither stale motion nor a held grip can cross this boundary.
            if holding and MAX_AGE_NS < age < self.release_age_ns:
                self.reset("input_gap_regrip", forget=False)
            else:
                self.reset("input_stale", forget=holding or self.engaged)

    def reject_stale(self, *, holding, age_ns):
        self.stale_age_ns = age_ns
        self.stale_limit_ns = MAX_AGE_NS
        self.stale_frames += 1
        self.reset("input_stale", forget=holding or self.engaged)

    def receive(self, frame, now, *, entered_ns, decoded_ns, holding):
        """Admit a wire-validated frame. Recheck its age after lock contention."""
        stamp = frame["received_monotonic_ns"]
        self.max_lock_ns = max(self.max_lock_ns, now - decoded_ns)
        self.max_decode_ns = max(self.max_decode_ns, decoded_ns - entered_ns)
        self.max_before_callback_ns = max(self.max_before_callback_ns, entered_ns - stamp)
        if not 0 <= now - stamp <= MAX_AGE_NS:
            self.reject_stale(holding=holding, age_ns=now - stamp)
            return
        identity = tuple(frame[k] for k in ("instance_id", "device_id", "connection_epoch", "space_epoch"))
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
            # Here compare two producer timestamps. Comparing admission time
            # to the old stamp conflates a gap with delivery of the new frame.
            # The writer independently checks freshness at each use.
            if not self.expired and gap <= MAX_AGE_NS < now - self.previous_stamp:
                self.late_previous += 1
            self.expire(stamp, site="receive", holding=holding)
            # A delayed callback cannot rescue an already expired hold.
            if self.expired:
                self.expire(now, site="receive", holding=holding)
            # Attribute a timeout to the next accepted frame, even if the writer
            # noticed the silence first. A connection change ends the interval.
            if self.expired and self.last_timeout is not None:
                self.last_timeout.update(
                    next_sequence=frame["sequence"],
                    gap_ms=round(gap / 1e6, 3),
                    delivery_ms=round((now - stamp) / 1e6, 3),
                    callback_before_validation_ms=round((now - entered_ns) / 1e6, 3),
                    lock_ms=round((now - decoded_ns) / 1e6, 3),
                )
            self.gaps.append(gap)
            self.gap_count += 1
            self.max_gap_ns = max(self.max_gap_ns, gap)
            self.over_limit += int(gap > MAX_AGE_NS)
        self.max_delivery_ns = max(self.max_delivery_ns, now - stamp)
        self.previous_stamp = stamp
        self.expired = False
        self.last, self.identity = frame, identity
        self.callback_ns, self.decoded_ns, self.admitted_ns = entered_ns, decoded_ns, now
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
        if self.engaged and (not held or buttons):
            self.reset("operator_pause", forget=False)
            if holding and not held:
                self.hold_since_ns = now
        if buttons:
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
                    if holding:
                        self.hold_since_ns = now
                    self.reason = "release_buttons_then_regrip"
                self.chord = (key, None)
            return
        self.chord = None
        if self.align is None:
            return
        if opened:
            self.released = True
            self.reason = "regrip_required"
        if held and self.released:
            self.released = False
            if self.hands_enabled and any(h["trigger"] > TRIGGER_DEADBAND for h in hands):
                self.reason = "release_triggers_and_regrip"
                return
            self.generation += 1
            self.hold_since_ns = None
            self.engaged = True
            self.reason = "engaged"
