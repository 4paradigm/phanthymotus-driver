"""Q1 sound-direction sensor from the onboard 8-channel microphone array.

Only the two microphone channels already used by the Q1 audio card are read.
The raw audio stays in memory; the card publishes a coarse left/right estimate
from their relative arrival delay. With this pair, front/back and calibrated
degrees cannot be recovered reliably.
"""
from __future__ import annotations

import json
import math
import struct
import time
from threading import Condition, Lock

from pulse_capture import (CHANNELS, SAMPLE_RATE, START_TIMEOUT_S,
                           STALL_TIMEOUT_S, PulseCapture, resolve_endpoint, start_parec)

from common.vendor_runtime import action_schema, tool

CAPTURE_FRAMES = 512
CAPTURE_BYTES = CAPTURE_FRAMES * CHANNELS * 2
WINDOW_SAMPLES = 1_024
WINDOW_HOP = 512
FRAME = struct.Struct("<8h")
DEFAULT_MAX_LAG_SAMPLES = 16
DEFAULT_MIN_RMS = 80.0
DEFAULT_MIN_CONFIDENCE = 0.12
DEFAULT_STALE_AFTER_S = 1.0
DEFAULT_CENTER_LAG_SAMPLES = 1
SIDES = ("left", "right")


def _finite_number(value) -> bool:
    return type(value) in (int, float) and math.isfinite(value)


def estimate_delay(first, second, max_lag_samples=DEFAULT_MAX_LAG_SAMPLES):
    """Return (lag, confidence) using normalized cross-correlation.

    A positive lag means the second channel arrives later than the first.
    Confidence combines peak correlation with its separation from the strongest
    non-adjacent sidelobe. Inputs are short PCM windows, not stored audio.
    """
    if len(first) != len(second) or len(first) < 64:
        return None
    if type(max_lag_samples) is not int or max_lag_samples < 1:
        raise ValueError("max_lag_samples must be a positive integer")

    mean_a = sum(first) / len(first)
    mean_b = sum(second) / len(second)
    a = [sample - mean_a for sample in first]
    b = [sample - mean_b for sample in second]
    energy_a = sum(sample * sample for sample in a)
    energy_b = sum(sample * sample for sample in b)
    if energy_a <= 0 or energy_b <= 0:
        return None

    prefix_a = [0.0]
    prefix_b = [0.0]
    for x in a:
        prefix_a.append(prefix_a[-1] + x * x)
    for x in b:
        prefix_b.append(prefix_b[-1] + x * x)

    def energy(prefix, start, end):
        return prefix[end] - prefix[start]

    scores = {}
    limit = min(max_lag_samples, len(a) // 4)
    for lag in range(-limit, limit + 1):
        if lag > 0:
            pairs = zip(a[:-lag], b[lag:])
        elif lag < 0:
            pairs = zip(a[-lag:], b[:lag])
        else:
            pairs = zip(a, b)
        dot = sum(x * y for x, y in pairs)
        if lag > 0:
            norm = math.sqrt(energy(prefix_a, 0, len(a) - lag) * energy(prefix_b, lag, len(b)))
        elif lag < 0:
            norm = math.sqrt(energy(prefix_a, -lag, len(a)) * energy(prefix_b, 0, len(b) + lag))
        else:
            norm = math.sqrt(energy_a * energy_b)
        scores[lag] = dot / norm if norm else 0.0

    best_lag = max(scores, key=lambda lag: abs(scores[lag]))
    peak = abs(scores[best_lag])
    sidelobe = max((abs(score) for lag, score in scores.items()
                    if abs(lag - best_lag) > 1), default=0.0)
    confidence = peak * max(0.0, (peak - sidelobe) / max(1.0 - sidelobe, 1e-9))
    return best_lag, min(1.0, confidence)


def estimate_window(first, second, *, max_lag_samples=DEFAULT_MAX_LAG_SAMPLES,
                    min_rms=DEFAULT_MIN_RMS, min_confidence=DEFAULT_MIN_CONFIDENCE,
                    positive_lag_side=None, center_lag_samples=DEFAULT_CENTER_LAG_SAMPLES,
                    reader_window_end_us=None):
    """Estimate which side of the Q1 microphone pair a sound came from."""
    if len(first) != WINDOW_SAMPLES or len(second) != WINDOW_SAMPLES:
        raise ValueError(f"sound_direction windows must contain {WINDOW_SAMPLES} samples")
    if type(max_lag_samples) is not int or max_lag_samples < 1:
        raise ValueError("max_lag_samples must be a positive integer")
    if not _finite_number(min_rms) or min_rms < 0:
        raise ValueError("min_rms must be a finite non-negative number")
    if not _finite_number(min_confidence) or not 0 <= min_confidence <= 1:
        raise ValueError("min_confidence must be within [0, 1]")
    if positive_lag_side is not None and positive_lag_side not in SIDES:
        raise ValueError(f"positive_lag_side must be None or one of {SIDES}")
    if type(center_lag_samples) is not int or center_lag_samples < 0:
        raise ValueError("center_lag_samples must be a non-negative integer")

    def rms(samples):
        mean = sum(samples) / len(samples)
        return math.sqrt(sum((sample - mean) ** 2 for sample in samples) / len(samples))

    level = max(rms(first), rms(second))
    if level < min_rms:
        return None
    result = estimate_delay(first, second, max_lag_samples)
    if result is None:
        return None
    lag, confidence = result
    if confidence < min_confidence:
        return None
    if positive_lag_side is None:
        # Until the physical channel orientation is verified, expose only the
        # relative delay; never imply a physical left/right direction.
        side = None
    elif abs(lag) <= center_lag_samples:
        side = "center"
    elif (lag > 0) == (positive_lag_side == "left"):
        side = "left"
    else:
        side = "right"
    end_us = round(time.time_ns() / 1_000) if reader_window_end_us is None else int(reader_window_end_us)
    return {
        "state": "fresh",
        "side": side,
        "angle_deg": None,
        "angle_convention": (
            "relative_delay_only; side_unavailable_until_calibrated"
            if side is None else
            "calibrated_channel_side_mapping; side=left|center|right; front_back_ambiguous"
        ),
        "reader_window_start_us": end_us - round(WINDOW_SAMPLES * 1_000_000 / SAMPLE_RATE),
        "reader_window_end_us": end_us,
        "reader_timestamp_ms": end_us // 1000,
        "delay_samples": lag,
        "delay_us": round(lag * 1_000_000 / SAMPLE_RATE, 1),
        "confidence": round(confidence, 3),
    }


class SoundDirectionCard:
    PREFIX = "sound_direction"

    def __init__(self, namespace, publish, pulse_server, source, config=None,
                 clock=time.monotonic):
        config = config or {}
        self.topic = f"/{namespace}/sound_direction"
        self.topic_out = [{"topic": self.topic, "format": "data/json"}]
        self.publish = publish
        self.pulse_server = pulse_server
        self.source = source
        self.clock = clock
        self.positive_lag_side = config.get("positive_lag_side")
        self.max_lag_samples = config.get("max_lag_samples", DEFAULT_MAX_LAG_SAMPLES)
        self.min_rms = config.get("min_rms", DEFAULT_MIN_RMS)
        self.min_confidence = config.get("min_confidence", DEFAULT_MIN_CONFIDENCE)
        self.stale_after_s = config.get("stale_after_s", DEFAULT_STALE_AFTER_S)
        self.center_lag_samples = config.get("center_lag_samples", DEFAULT_CENTER_LAG_SAMPLES)
        # Validate configuration at registration time, before opening a microphone.
        estimate_window([0] * WINDOW_SAMPLES, [0] * WINDOW_SAMPLES,
                        max_lag_samples=self.max_lag_samples,
                        min_rms=self.min_rms,
                        min_confidence=self.min_confidence,
                        positive_lag_side=self.positive_lag_side,
                        center_lag_samples=self.center_lag_samples)
        if not _finite_number(self.stale_after_s) or self.stale_after_s <= 0:
            raise ValueError("stale_after_s must be a finite number greater than zero")
        self.condition = Condition()
        self.start_lock = Lock()
        self.capture = None
        self.start_error = ""
        self.closed = False
        self.current = {"state": "no_event"}
        self.last_event_at = None
        self.counts = {"events_published": 0, "no_event_windows": 0, "windows_processed": 0}

    @classmethod
    def from_ros(cls, namespace, ros, mic_config, config):
        from rclpy.node import Node
        from rclpy.qos import QoSProfile, ReliabilityPolicy
        from std_msgs.msg import String

        node = Node("primebot_q1_sound_direction", context=ros.ctx_core)
        ros.executor_core.add_node(node)
        publisher = None

        def publish(payload):
            message = String()
            message.data = json.dumps(payload, separators=(",", ":"))
            publisher.publish(message)

        card = cls(namespace, publish,
                   *resolve_endpoint(mic_config), config)
        publisher = node.create_publisher(
            String, card.topic,
            QoSProfile(depth=10, reliability=ReliabilityPolicy.BEST_EFFORT),
        )
        node.create_timer(0.5, card._tick)
        return card

    def get_tool(self):
        schema = action_schema({
            "start": ([], "启动 Q1 双通道声源方向估计。"),
            "stop": ([], "停止采集并释放麦克风连接。"),
            "info": ([], "查看声源方向状态、配置和统计。"),
        }, {})
        return tool(self.PREFIX, "sensor",
                    "估计 Q1 内置麦克风阵列的左右声源方向；仅输出方向估计，不保存音频。",
                    schema, topic_out=self.topic_out)

    def start(self):
        return {"state": "idle"}

    def stop(self):
        with self.condition:
            self.closed = True
        self._stop_capture()
        with self.condition:
            self._set_current({"state": "no_event"})

    def dispatch(self, action, args):
        if action == "start":
            with self.start_lock:
                return self._start_capture()
        if action == "stop":
            self._stop_capture()
            with self.condition:
                self.start_error = ""
                self._set_current({"state": "no_event"})
                return self._info()
        if action == "info":
            with self.condition:
                return self._info()
        return None

    def _start_capture(self):
        with self.condition:
            if self.closed:
                return {"state": "error", "error": "Q1 sound_direction is shutting down"}
            capture = self.capture
            needs_restart = capture is None or bool(self._capture_error())
        if needs_restart:
            self._stop_capture()
            self.start_error = ""
            if not self.pulse_server:
                self.start_error = "Configure Q1_MIC_PULSE_SERVER to point to the Q1 PulseAudio server"
                return self._info()
            try:
                capture = PulseCapture(start_parec(self.pulse_server, self.source), CAPTURE_BYTES,
                                       self._on_chunk, self._on_capture_end,
                                       name="q1-sound-direction", clock=self.clock)
            except (OSError, ValueError) as exc:
                self.start_error = f"Cannot start Q1 PulseAudio capture: {exc}"
                return self._info()
            with self.condition:
                if self.closed:
                    should_stop = True
                else:
                    should_stop = False
                    self.capture = capture
                    self._first_samples = []
                    self._second_samples = []
            if should_stop:
                capture.stop()
                return {"state": "error", "error": "Q1 sound_direction is shutting down"}
            capture.start()

        with self.condition:
            received = self.condition.wait_for(
                lambda: self.capture is not capture or capture.chunks or capture.error,
                timeout=START_TIMEOUT_S,
            )
            active = self.capture is capture
            if active and not received:
                self.start_error = "No audio from Q1 PulseAudio; check the server and microphone source"
        if not active:
            return {"state": "idle"}
        if not received:
            self._stop_capture()
        with self.condition:
            return self._info()

    def _stop_capture(self):
        with self.condition:
            capture, self.capture = self.capture, None
            self.condition.notify_all()
        if capture is not None:
            capture.stop()

    def _on_chunk(self, chunk, reader_received_at_us, capture):
        with self.condition:
            if self.capture is not capture:
                return
            for frame in FRAME.iter_unpack(chunk):
                self._first_samples.append(frame[4])
                self._second_samples.append(frame[5])
            if len(self._first_samples) >= WINDOW_SAMPLES:
                # Keep the 512-sample hop: DSP runs synchronously under this lock.
                # On Orin it takes ~4 ms of the 32 ms audio hop; reducing the hop
                # without decoupling work risks back-pressuring parec and stale audio.
                end_us = reader_received_at_us
                observation = estimate_window(
                    self._first_samples[:WINDOW_SAMPLES], self._second_samples[:WINDOW_SAMPLES],
                    max_lag_samples=self.max_lag_samples, min_rms=self.min_rms,
                    min_confidence=self.min_confidence,
                    positive_lag_side=self.positive_lag_side,
                    center_lag_samples=self.center_lag_samples,
                    reader_window_end_us=end_us)
                del self._first_samples[:WINDOW_HOP]
                del self._second_samples[:WINDOW_HOP]
                self.counts["windows_processed"] += 1
                if observation is None:
                    self.counts["no_event_windows"] += 1
                else:
                    self._set_current(observation)
                    self.counts["events_published"] += 1
            self.condition.notify_all()

    def _on_capture_end(self, error, capture):
        with self.condition:
            if self.capture is capture:
                self.capture.error = error
                self.condition.notify_all()

    def _set_current(self, observation):
        self.current = dict(observation)
        if self.current["state"] == "fresh":
            self.last_event_at = self.clock()
        else:
            self.last_event_at = None
        self.publish(self.current)

    def _tick(self):
        with self.condition:
            capture_error = self._capture_error()
            if capture_error and self.capture is not None:
                self._set_current({"state": "stale", "error": capture_error})
            elif (self.current["state"] == "fresh" and self.last_event_at is not None
                    and self.clock() - self.last_event_at >= self.stale_after_s):
                self._set_current({"state": "no_event"})
            elif self.current["state"] != "fresh":
                self.publish(self.current)

    def _capture_error(self):
        capture = self.capture
        if capture is None:
            return ""
        if capture.error:
            return capture.error
        if capture.last_chunk_at is not None and self.clock() - capture.last_chunk_at > STALL_TIMEOUT_S:
            return "Q1 PulseAudio stopped sending microphone audio"
        return ""

    def _info(self):
        capture = self.capture
        error = self.start_error or self._capture_error()
        state = "error" if error else "idle" if capture is None else "running" if capture.chunks else "starting"
        result = {
            "state": state,
            "sound_direction": dict(self.current),
            "topic_out": self.topic_out,
            "capture_chunks": capture.chunks if capture else 0,
            "windows_processed": self.counts["windows_processed"],
            "events_published": self.counts["events_published"],
            "no_event_windows": self.counts["no_event_windows"],
            "parameters": {
                "positive_lag_side": self.positive_lag_side,
                "max_lag_samples": self.max_lag_samples,
                "min_rms": self.min_rms,
                "min_confidence": self.min_confidence,
                "center_lag_samples": self.center_lag_samples,
                "stale_after_s": self.stale_after_s,
            },
            "limitations": "left/right only; this two-channel pair cannot distinguish front from back or provide calibrated degrees",
        }
        if error:
            result["error"] = error
        return result
