"""Offline PICO session admission. No ROS, IK, SDK or hardware output.

This module is deliberately not registered as a card yet. A confirmed baseline
is an offline marker, not robot geometry or permission to move a physical A3.
"""
from __future__ import annotations

import copy
from collections import deque
from dataclasses import dataclass
import secrets
import threading
import time

from common.teleop_contract import MAX_INPUT_AGE_NS, validate_input


# 实时跟踪按反馈接收时间和求解任务创建时间分别计时，不叠加两段时限。
TRACKING_FEEDBACK_AGE_NS = 300_000_000
IK_BUDGET_NS = 300_000_000


@dataclass(frozen=True)
class IntentToken:
    session_epoch: str
    generation: int
    mapping_epoch: int
    identity: tuple
    sequence: int
    received_ns: int


class OfflineBackend:
    """Observable no-output backend; never claims physical hold or handback."""

    def __init__(self):
        self.events = deque(maxlen=128)

    def baseline(self, frame):
        self.events.append(("baseline", frame["sequence"]))

    def cancel(self, reason):
        self.events.append(("cancel", reason))


class TeleopSession:
    HOLD_NS = 1_000_000_000

    def __init__(self, *, clock_id, clock=time.monotonic_ns, baseline_callback=None):
        if not isinstance(clock_id, str) or not clock_id:
            raise ValueError("clock_id_required")
        self.clock_id, self.clock = clock_id, clock
        self.session_epoch = secrets.token_hex(16)
        self.backend = OfflineBackend()
        self.baseline_callback = baseline_callback
        self.lock = threading.RLock()
        self.running = False
        self.state, self.reason = "idle", "stopped"
        self.generation = self.mapping_epoch = 0
        self.latest = self.identity = None
        self._sources = {}
        self.mapped = self.engaged = False
        self._release_seen = self._release_buttons = False
        self._button = self._button_since = None
        self._button_fired = False

    def _cancel(self, reason, *, clear_mapping=False):
        self.generation += 1
        self.engaged = False
        self._release_seen = False
        self.backend.cancel(reason)
        if clear_mapping:
            self.mapped = False
            self._release_buttons = False
        self.state, self.reason = "hold", reason

    def _clear_buttons(self):
        self._button = self._button_since = None
        self._button_fired = False

    def start(self):
        with self.lock:
            if self.running:
                return self.info()
            self.running = True
            self.latest = self.identity = None
            self.mapped = self.engaged = False
            self._release_seen = self._release_buttons = False
            self._clear_buttons()
            self.generation += 1
            self.state, self.reason = "ready", "waiting_baseline_confirmation"
            return self.info()

    def stop(self):
        with self.lock:
            if self.running:
                self._cancel("stopped", clear_mapping=True)
            self.running = False
            self.latest = None
            self._clear_buttons()
            self.state, self.reason = "idle", "stopped"
            return self.info()

    def pause(self, reason):
        with self.lock:
            self._cancel(reason)
            self._clear_buttons()

    def _expire(self):
        if self.latest is None:
            return False
        age = self.clock() - self.latest["received_monotonic_ns"]
        if not 0 <= age <= MAX_INPUT_AGE_NS:
            if self.reason != "input_stale":
                self._cancel("input_stale")
            self._clear_buttons()
            return True
        return False

    @staticmethod
    def _pressed(frame, left, right):
        for side, name in (("left", left), ("right", right)):
            button = frame[side].get("controls", {}).get("buttons", {}).get(name, {})
            if button.get("available") is not True or button.get("pressed") is not True:
                return False
        return True

    def receive(self, value):
        """Process every admitted edge synchronously; never queue motion targets."""
        with self.lock:
            if not self.running:
                return False
            self._expire()
            try:
                frame = validate_input(value, clock_id=self.clock_id, now_ns=self.clock())
                key = (frame["instance_id"], frame["device_id"])
                epoch = (frame["connection_epoch"], frame["space_epoch"])
                identity = (*key, *epoch)
                previous = self._sources.get(key)
                if previous:
                    old_epoch, old_sequence, old_time = previous
                    if epoch < old_epoch:
                        raise ValueError("old_input_generation")
                    if epoch == old_epoch:
                        if frame["sequence"] <= old_sequence:
                            return False
                        if frame["received_monotonic_ns"] < old_time:
                            raise ValueError("input_time_regressed")
                elif len(self._sources) >= 64:
                    raise ValueError("too_many_input_sources")
                if self.identity is not None and identity != self.identity:
                    # A different source cannot take over until an explicit stop/start.
                    if key != self.identity[:2]:
                        raise ValueError("input_source_changed_restart_required")
                    self._cancel("input_generation_changed", clear_mapping=True)
                    self._clear_buttons()
                self._sources[key] = (epoch, frame["sequence"], frame["received_monotonic_ns"])
            except (ValueError, TypeError, RecursionError) as exc:
                self._cancel(str(exc), clear_mapping=(
                    str(exc) == "input_source_changed_restart_required"))
                self._clear_buttons()
                raise ValueError(str(exc)) from exc

            previous_frame = self.latest
            if (previous_frame and identity == self.identity and
                    frame["received_monotonic_ns"] - previous_frame["received_monotonic_ns"] > MAX_INPUT_AGE_NS):
                self._cancel("input_stale")
                self._clear_buttons()
            self.latest, self.identity = frame, identity
            if not all(frame[name]["tracked"] for name in ("head_reference", "left", "right")):
                self._cancel("tracking_lost")
                self._clear_buttons()
                return True

            released = all(frame[side]["grip"] < .5 for side in ("left", "right"))
            held = all(frame[side]["grip"] >= .5 for side in ("left", "right"))
            confirm = self._pressed(frame, "x", "a")
            reset = self._pressed(frame, "y", "b")
            if confirm or reset:
                if self.engaged:
                    self._cancel("operator_pause")
                self._release_seen = False
                button = "confirm" if confirm and not reset else "reset" if reset and not confirm else None
                if not released or button is None:
                    self._clear_buttons()
                    return True
                stamp = frame["received_monotonic_ns"]
                if button != self._button:
                    self._button, self._button_since = button, stamp
                    self._button_fired = False
                if not self._button_fired and stamp - self._button_since >= self.HOLD_NS:
                    self._button_fired = True
                    self._cancel("baseline_replaced" if button == "confirm" else "reset", clear_mapping=True)
                    if button == "confirm":
                        if self.baseline_callback is not None:
                            try:
                                self.baseline_callback(copy.deepcopy(frame))
                            except Exception:
                                self._cancel("baseline_unavailable", clear_mapping=True)
                                raise
                        self.backend.baseline(copy.deepcopy(frame))
                        self.mapping_epoch += 1
                        self.mapped = True
                        self._release_buttons = True
                        self.state, self.reason = "ready", "release_buttons_then_regrip"
                    else:
                        self.state, self.reason = "ready", "waiting_baseline_confirmation"
                return True

            self._clear_buttons()
            if not self.mapped:
                self.state, self.reason = "ready", "waiting_baseline_confirmation"
                return True
            if self._release_buttons:
                # The confirmation chord must be released while both grips are open.
                if released:
                    self._release_buttons = False
                    self._release_seen = True
                    self.state, self.reason = "ready", "regrip_required"
                return True
            if self.engaged and not held:
                self._cancel("operator_pause")
            if released:
                self._release_seen = True
            if held and self._release_seen and not self.engaged:
                self.generation += 1
                self.engaged = True
                self._release_seen = False
                self.state, self.reason = "ready", "offline_engaged"
            elif not self.engaged and self.state != "hold":
                self.state, self.reason = "ready", "regrip_required"
            return True

    def intent(self):
        with self.lock:
            self._expire()
            if not self.running or not self.engaged:
                return None
            frame = self.latest
            token = IntentToken(self.session_epoch, self.generation, self.mapping_epoch, self.identity,
                                frame["sequence"], frame["received_monotonic_ns"])
            return token, copy.deepcopy(frame)

    def accepts_result(self, token):
        """Check a simulated asynchronous result; never publish anything."""
        with self.lock:
            current = self.intent()
            return current is not None and current[0] == token

    def accepts_inflight(self, token):
        """Admit a still-fresh in-flight frame despite newer same-session input.

        Pause edges change generation, so a subsequent regrip cannot revive it.
        This only authorizes offline computation, never physical execution.
        """
        with self.lock:
            current = self.intent()
            if current is None or not isinstance(token, IntentToken):
                return False
            latest = current[0]
            return (token.session_epoch == latest.session_epoch
                    and token.generation == latest.generation
                    and token.mapping_epoch == latest.mapping_epoch
                    and token.identity == latest.identity
                    and token.sequence <= latest.sequence
                    and 0 <= self.clock() - token.received_ns <= MAX_INPUT_AGE_NS)

    def info(self):
        with self.lock:
            self._expire()
            return {"state": self.state, "reason": self.reason, "running": self.running,
                    "offline": True, "output_active": False, "physical_confirmed": False,
                    "authority_released": None, "mapped": self.mapped,
                    "offline_engaged": self.engaged, "generation": self.generation,
                    "mapping_epoch": self.mapping_epoch,
                    "source_sequence": self.latest["sequence"] if self.latest else None}
