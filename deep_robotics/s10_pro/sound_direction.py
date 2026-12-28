"""Calibrated S10 array DOA. Adapted from noetix/bumi/sound_direction.py.

No geometry assumptions. A signature is the three delays relative to the
first selected microphone, in samples. Both calibration and live capture
use the same channel selection and GCC-PHAT implementation.
"""

import math
from collections import deque

import numpy as np

RATE = 16000
FRAME = 512
FRAME_US = FRAME * 1_000_000 // RATE
WINDOW = 2 * FRAME
MAX_LAG = 24  # +/- 1.5 ms, as on Bumi
CONVENTION = "robot_front_0_left_positive_ccw"
_HANN = np.hanning(WINDOW)[:, None]
_FREQ = np.fft.rfftfreq(2 * WINDOW, 1 / RATE)
_BAND = (_FREQ >= 300) & (_FREQ <= 5500)
_GATE_BAND = _BAND[::2]


def channel_indices(mapping, channels):
    """The field report and calibration use one-based CH numbers."""
    if not (type(channels) is int and 4 <= channels <= 8
            and isinstance(mapping, list) and len(mapping) == 4
            and all(type(ch) is int and 1 <= ch <= channels for ch in mapping)
            and len(set(mapping)) == 4):
        raise ValueError("Select four distinct native microphone channels")
    return [ch - 1 for ch in mapping]


def validate_calibration(data, device, channels):
    if not (isinstance(data, dict) and data.get("device") == device
            and isinstance(device, str) and device.startswith("hw:")
            and data.get("channels") == channels and data.get("sample_rate") == RATE):
        raise ValueError("Calibration does not match capture device, channels or rate")
    indices = channel_indices(data.get("mic_channels"), channels)
    for axis in ("front", "right"):
        values = data.get(axis)
        if not (isinstance(values, list) and len(values) == 3
                and all(type(v) in (int, float) and abs(v) < MAX_LAG for v in values)):
            raise ValueError("Invalid delay signature")
    basis = np.column_stack((data["front"], data["right"])).astype(float)
    if np.min(np.linalg.norm(basis, axis=0)) < 0.5 or np.linalg.cond(basis) > 20:
        raise ValueError("Front and right delays cannot resolve two axes")
    # Channels which are copies in both measurements do not supply a baseline.
    positions = np.vstack(([0, 0], basis))
    if any(np.linalg.norm(a - b) < 0.15 for i, a in enumerate(positions)
           for b in positions[:i]):
        raise ValueError("Indistinguishable microphone pair")
    return indices, basis


def estimate_signature(samples):
    """Estimate sub-sample delays on a single 64 ms, four-channel block."""
    if samples.shape != (WINDOW, 4) or not np.isfinite(samples).all():
        return None
    head = samples - samples.mean(axis=0)
    if (np.min(head.std(axis=0)) < 10 or np.max(np.mean(np.abs(samples.astype(float)) >= 32767, axis=0)) > 0.01
            or any(np.array_equal(head[:, i], head[:, j]) for i in range(4) for j in range(i))):
        return None
    spectrum = np.fft.rfft(head * _HANN, n=2 * WINDOW, axis=0)
    # Ignore fan fundamentals and very weak bins. PHAT would otherwise give
    # those bins the same influence as speech. Reject narrow-band tones.
    spectrum[~_BAND] = 0
    mag = np.abs(spectrum)
    useful = mag > mag.max(axis=0) * 0.01
    cross = spectrum[:, 1:] * spectrum[:, :1].conj()
    phat = cross / np.maximum(np.abs(cross), 1e-12)
    phat *= useful[:, 1:] & useful[:, :1]
    gcc = np.fft.irfft(phat, axis=0)
    nearby = gcc[np.arange(-MAX_LAG, MAX_LAG + 1)]
    delays = []
    for curve in nearby.T:
        peak = int(np.argmax(curve))
        if peak in (0, 2 * MAX_LAG) or curve[peak] < 0.12:
            return None
        # Reject competing peaks outside the main lobe (echo / two sources).
        if np.max(curve[np.abs(np.arange(len(curve)) - peak) > 2]) > 0.8 * curve[peak]:
            return None
        left, mid, right = curve[peak - 1:peak + 2]
        offset = 0.5 * (right - left) / max(2 * mid - left - right, 1e-12)
        delays.append(float(peak + offset - MAX_LAG))
    return np.array(delays)


def estimate_angle(signature, basis):
    """Project a signature onto measured front/right axes, left positive."""
    if signature is None or not np.isfinite(signature).all():
        return None
    length = np.linalg.norm(signature)
    if length < 0.5:
        return None
    weights = np.linalg.lstsq(basis, signature, rcond=None)[0]
    if (not 0.55 <= np.linalg.norm(weights) <= 1.45
            or np.linalg.norm(basis @ weights - signature) > 0.35 * length):
        return None
    return -math.degrees(math.atan2(weights[1], weights[0]))


class ActivityGate:
    """Bumi's rising/burst gate with a rolling non-speech noise floor."""

    def __init__(self, noisy=False):
        self.levels = deque(maxlen=50)
        self.rising = 0
        self.ratio = 3 if noisy else 2

    def accepts(self, samples):
        # Measure energy in the same passband as GCC. A loud fan below
        # 300 Hz must not raise the gate above the useful speech signal.
        spectrum = np.fft.rfft((samples - samples.mean(axis=0)) * _HANN, axis=0)
        power = np.sum(np.abs(spectrum[_GATE_BAND]) ** 2, axis=0)
        level = float(np.median(np.sqrt(2 * power / (WINDOW * np.sum(_HANN ** 2)))))
        if len(self.levels) < 6:
            self.levels.append(level)
            return False
        threshold = max(10, np.percentile(self.levels, 20)) * self.ratio
        if level < threshold:
            self.rising = 0
            self.levels.append(level)
            return False
        self.rising += 1
        return self.rising >= 2 or level >= 2 * threshold


class Estimator:
    """Consume consecutive mono-sized *interleaved* frames without reusing a gap."""

    def __init__(self, calibration, device, channels, noisy=False):
        self.indices, self.basis = validate_calibration(calibration, device, channels)
        self.channels = channels
        self.noisy = noisy
        self.reset()

    def reset(self):
        self.gate = ActivityGate(self.noisy)
        self.first = None
        self.next_us = None
        self.previous = None

    def push(self, raw, start_us, now_us):
        if (not isinstance(raw, bytes) or len(raw) != FRAME * self.channels * 2
                or type(start_us) is not int or start_us < 10**15
                or not -100_000 <= now_us - start_us <= 250_000):
            self.reset()
            return {"state": "unavailable", "reason": "invalid_frame_or_clock"}
        gap = self.next_us is not None and start_us != self.next_us
        if gap:
            self.reset()
        self.next_us = start_us + FRAME_US
        head = np.frombuffer(raw, dtype="<i2").reshape(FRAME, self.channels)[:, self.indices]
        if self.first is None:
            self.first = head
            return {"state": "stale"} if gap else None
        samples = np.vstack((self.first, head))
        self.first = None
        angle = None
        if self.gate.accepts(samples):
            angle = estimate_angle(estimate_signature(samples), self.basis)
        previous, self.previous = self.previous, angle
        if angle is None or previous is None:
            return {"state": "no_event"}
        # Require two consecutive agreeing blocks. Circular mean keeps rear
        # observations near +180 instead of averaging +179 and -179 to zero.
        delta = (angle - previous + 180) % 360 - 180
        if abs(delta) > 30:
            return {"state": "no_event"}
        smoothed = round((previous + delta / 2 + 180) % 360 - 180, 2)
        return {"state": "fresh", "trigger": "sound_activity",
                "angle_deg": 180 if smoothed == -180 else smoothed,
                "angle_convention": CONVENTION, "timestamp_ms": now_us // 1000,
                "audio_window_start_us": start_us - 3 * FRAME_US,
                "audio_window_end_us": self.next_us}
