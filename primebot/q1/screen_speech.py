"""Observe Q1 native TTS in the screen worker without controlling speech."""
from collections import deque
from queue import Full
import re
from time import monotonic


class NativeSpeech:
    """The vendor node serializes status and timer callbacks in its default group."""

    def __init__(self, node, events, active_since):
        from aimdk_msgs.msg import TtsStatus
        from rclpy.qos import qos_profile_sensor_data
        import tts

        self.tts = tts
        self.events = events
        self.active_since = active_since
        self.session = 0.0
        self.active = {}  # Native trace -> fixed deadline from first observed progress.
        self.finished = deque(maxlen=64)
        self.announced = None  # Last speaking trace delivered to the parent arbiter.
        self.pending = None
        subscription = node.create_subscription(TtsStatus, "/interaction/tts_status", self.observe,
                                                qos_profile_sensor_data)
        try:
            node.create_timer(.25, self.tick)
        except Exception:
            node.destroy_subscription(subscription)
            raise

    def _sync_canvas(self):
        # An unterminated trace from a previous project must never hold the
        # next project's animation open until the 120 s timeout.
        session = self.active_since.value
        if session != self.session:
            self.finished.extend(self.active)
            self.active.clear()
            self.announced = self.pending = None
            self.session = session
        return bool(session)

    def observe(self, msg):
        tts = self.tts
        trace, status = msg.trace_id, msg.tts_status.value
        # Unlike TtsSession we cannot inspect the sender's private playing map.
        # Match only Motus UUIDs, including the board's empty-domain suffix form.
        if not msg.domain:
            match = tts.FIRMWARE_TRACE.fullmatch(trace)
            if not match:
                return
            trace = match[1]
        elif msg.domain != tts.DOMAIN or not re.fullmatch(r"q1-tts-[0-9a-f]{32}", trace):
            return
        if not self._sync_canvas() and trace not in self.finished:
            self.finished.append(trace)
        if trace in self.finished:
            return
        now = monotonic()
        if status in (tts.BEGIN, tts.PLAYING):
            if trace in self.active:
                return  # Late progress from the previous sentence must not reclaim the face.
            if len(self.active) >= tts.MAX_PLAYING:
                self._finish(next(iter(self.active)), now)
            self.active[trace] = now + tts.PLAYBACK_TIMEOUT_S
            self.pending = (now, "on_speaking", trace)
        elif status in (tts.END, tts.STOP, *tts.FAILURE_STATES):
            self._finish(trace, now)
        else:
            return
        self._flush()

    def _finish(self, trace, now):
        # Remember a terminal even when it arrives before BEGIN.
        self.finished.append(trace)
        if self.active.pop(trace, None) is None:
            return
        if self.pending and self.pending[2] == trace:
            self.pending = None
        # Overlapping sentences can finish in either order. Release only the
        # newest announced face, once the entire group is quiet.
        if not self.active and self.announced:
            self.pending = (now, "on_idle", self.announced)

    def tick(self):
        if not self._sync_canvas():
            return
        now = monotonic()
        for trace, deadline in list(self.active.items()):
            if now >= deadline:
                self._finish(trace, now)
        self._flush()

    def _flush(self):
        if self.pending is None:
            return
        try:
            self.events.put_nowait(self.pending)
        except Full:
            # Coalesce to one pending transition, retaining its original time
            # for the parent's canvas start/stop boundary.
            return
        except (OSError, ValueError):
            # A closed queue cannot deliver this transition on a later tick.
            self.pending = None
            return
        self.announced = self.pending[2] if self.pending[1] == "on_speaking" else None
        self.pending = None
