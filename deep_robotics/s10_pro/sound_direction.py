"""Calibrated S10 array DOA. Adapted from noetix/bumi/sound_direction.py.

A signature contains delays relative to the first selected microphone, in
samples. The optional sector mode tests measured directions independently
when a two-axis fit does not describe the device.
"""

import math
from collections import deque

import numpy as np

RATE = 16000
FRAME = 512
FRAME_US = FRAME * 1_000_000 // RATE
WINDOW = 2 * FRAME
MAX_LAG = 24  # +/- 1.5 ms, as on Bumi
MAX_CLOSURE_ERROR = 0.5  # samples, across the three edges of a microphone triangle
CONVENTION = "robot_front_0_left_positive_ccw"
SECTOR_ANGLES = {"front": 0, "left": 90, "back": 180, "right": -90}
_HANN = np.hanning(WINDOW)[:, None]
_FREQ = np.fft.rfftfreq(2 * WINDOW, 1 / RATE)
_BAND = (_FREQ >= 300) & (_FREQ <= 5500)
_GATE_BAND = _BAND[::2]


def channel_indices(mapping, channels):
    """The field report and calibration use one-based CH numbers."""
    if not (type(channels) is int and 4 <= channels <= 8
            and isinstance(mapping, list) and len(mapping) in (3, 4)
            and all(type(ch) is int and 1 <= ch <= channels for ch in mapping)
            and len(set(mapping)) == len(mapping)):
        raise ValueError("Select three or four distinct native microphone channels")
    return [ch - 1 for ch in mapping]


def _validate_capture(data, device, channels):
    if not (isinstance(data, dict) and data.get("device") == device
            and isinstance(device, str) and device.startswith("hw:")
            and data.get("channels") == channels and data.get("sample_rate") == RATE):
        raise ValueError("Calibration does not match capture device, channels or rate")
    return channel_indices(data.get("mic_channels"), channels)


def validate_sector_calibration(data, device, channels):
    indices = _validate_capture(data, device, channels)
    if data.get("mode") != "four_sectors" or len(indices) != 3:
        raise ValueError("Four-sector mode requires three calibrated inputs")
    if __package__:
        from .sound_direction_sectors import SectorDetector
    else:
        from sound_direction_sectors import SectorDetector
    return indices, SectorDetector(data.get("templates"), spatial=data.get("spatial_whitening", False))


def validate_calibration(data, device, channels):
    indices = _validate_capture(data, device, channels)
    if data.get("mode", "continuous") != "continuous":
        raise ValueError("Expected a continuous calibration")
    for axis in ("front", "right"):
        values = data.get(axis)
        if not (isinstance(values, list) and len(values) == len(indices) - 1
                and all(type(v) in (int, float) and abs(v) < MAX_LAG for v in values)):
            raise ValueError("Invalid delay signature")
    basis = np.column_stack((data["front"], data["right"])).astype(float)
    if np.min(np.linalg.norm(basis, axis=0)) < 0.5 or np.linalg.cond(basis) > 20:
        raise ValueError("Front and right delays cannot resolve two axes")
    if len(indices) == 3 and np.linalg.svd(basis, compute_uv=False)[-1] < 0.5:
        raise ValueError("Insufficient separation along the weaker axis")
    # Channels which are copies in both measurements do not supply a baseline.
    positions = np.vstack(([0, 0], basis))
    if any(np.linalg.norm(a - b) < 0.15 for i, a in enumerate(positions)
           for b in positions[:i]):
        raise ValueError("Indistinguishable microphone pair")
    return indices, basis


def _cross_spectrum(samples):
    """Return masked pair spectra, before phase normalization."""
    if samples.shape not in ((WINDOW, 3), (WINDOW, 4)) or not np.isfinite(samples).all():
        return None
    count = samples.shape[1]
    head = samples - samples.mean(axis=0)
    if (np.min(head.std(axis=0)) < 10
            or np.max(np.mean(np.abs(samples.astype(float)) >= 32767, axis=0)) > 0.01):
        return None
    # Digital copies can differ by a gain, DC offset or polarity. A high
    # correlation alone is expected for real microphones near broadside.
    normalized = head / np.linalg.norm(head, axis=0)
    if np.max(np.abs(np.triu(normalized.T @ normalized, k=1))) >= 0.999999:
        return None
    spectrum = np.fft.rfft(head * _HANN, n=2 * WINDOW, axis=0)
    # Ignore fan fundamentals and very weak bins. PHAT would otherwise give
    # those bins the same influence as speech. Reject narrow-band tones.
    spectrum[~_BAND] = 0
    mag = np.abs(spectrum)
    useful = mag > mag.max(axis=0) * 0.01
    # Two delays alone exactly fit a 2x2 basis. Independently measure the
    # third edge so a bad peak cannot pass on a zero projection residual.
    ref, other = ([0, 0, 1], [1, 2, 2]) if count == 3 else ([0, 0, 0], [1, 2, 3])
    cross = spectrum[:, other] * spectrum[:, ref].conj()
    return cross * (useful[:, other] & useful[:, ref])


def _delays(cross, count):
    phat = cross / np.maximum(np.abs(cross), 1e-12)
    gcc = np.fft.irfft(phat, axis=0)
    nearby = gcc[np.arange(-MAX_LAG, MAX_LAG + 1)]
    delays = []
    polarity = 1
    for curve in nearby.T:
        # An inverted mic changes the GCC sign, not the acoustic delay.
        # For three mics the product of the three pair signs must be +1.
        scores = np.abs(curve) if count == 3 else curve
        peak = int(np.argmax(scores))
        if count == 3 and curve[peak] < 0:
            polarity *= -1
            curve = -curve
        if peak in (0, 2 * MAX_LAG) or curve[peak] < 0.12:
            return None
        # Reject competing peaks outside the main lobe (echo / two sources).
        if np.max(scores[np.abs(np.arange(len(curve)) - peak) > 2]) > 0.8 * curve[peak]:
            return None
        left, mid, right = curve[peak - 1:peak + 2]
        offset = 0.5 * (right - left) / max(2 * mid - left - right, 1e-12)
        delays.append(float(peak + offset - MAX_LAG))
    if count == 3 and (polarity < 0 or abs(delays[0] + delays[2] - delays[1]) > MAX_CLOSURE_ERROR):
        return None
    return np.array(delays[:count - 1])


def estimate_signature(samples):
    """Estimate sub-sample delays on one 64 ms block of selected microphones."""
    cross = _cross_spectrum(samples)
    return None if cross is None else _delays(cross, samples.shape[1])


def pool_signatures(samples):
    """Average three consecutive cross spectra before PHAT for a weak third mic."""
    if samples.shape != (3 * WINDOW, 3):
        return None
    spectra = []
    for block in samples.reshape(3, WINDOW, 3):
        cross = _cross_spectrum(block)
        if cross is None:
            return None
        spectra.append(cross)
    combined = _delays(sum(spectra), 3)
    if combined is None:
        return None
    # Reject a moving/conflicting source. Each contributing pair must
    # support the combined delay in at least two of the three blocks.
    expected = np.r_[combined, combined[1] - combined[0]]
    support = np.zeros(3, dtype=int)
    lags = np.arange(-MAX_LAG, MAX_LAG + 1)
    for cross in spectra:
        gcc = np.fft.irfft(cross / np.maximum(abs(cross), 1e-12), axis=0)[lags]
        indices = abs(gcc).argmax(axis=0)
        peaks = abs(gcc[indices, np.arange(3)])
        same = abs(lags[indices] - expected) <= 1
        if np.any(~same & (peaks >= .12)):
            return None
        support += same & (peaks >= .045)
    return combined if np.all(support >= 2) else None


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
    """Bumi's rising/burst gate plus a broadband rise check for three mics."""

    def __init__(self, noisy=False):
        self.levels = deque(maxlen=50)
        self.bands = deque(maxlen=50)
        self.rising = 0
        self.ratio = 3 if noisy else 2

    def accepts(self, samples):
        # Measure energy in the same passband as GCC. A loud fan below
        # 300 Hz must not raise the gate above the useful speech signal.
        spectrum = np.fft.rfft((samples - samples.mean(axis=0)) * _HANN, axis=0)
        power = np.abs(spectrum[_GATE_BAND]) ** 2 * (2 / (WINDOW * np.sum(_HANN ** 2)))
        level = float(np.median(np.sqrt(power.sum(axis=0))))
        # A loud fan can dominate total RMS while speech still stands out
        # in several quieter bands. Group the 333 bins into 9 equal bands.
        broadband = False
        if samples.shape[1] == 3 and self.ratio == 2:
            bands = np.sqrt(power.reshape(9, -1, 3).sum(axis=1))
            if len(self.bands) >= 12:
                floor = np.maximum(10, np.percentile(self.bands, 20, axis=0))
                # Each rising band must be heard on at least two channels.
                rising = (bands >= 1.25 * floor).sum(axis=1) >= 2
                broadband = np.count_nonzero(rising) >= 4
            self.bands.append(bands)
        if len(self.levels) < 6:
            self.levels.append(level)
            return False
        threshold = max(10, np.percentile(self.levels, 20)) * self.ratio
        # Include sustained rises so a new continuous background eventually
        # becomes part of the baseline instead of triggering indefinitely.
        self.levels.append(level)
        if level < threshold and not broadband:
            self.rising = 0
            return False
        self.rising += 1
        return self.rising >= 2 or level >= 2 * threshold


class Estimator:
    """Consume consecutive mono-sized *interleaved* frames without reusing a gap."""

    def __init__(self, calibration, device, channels, noisy=False):
        self.sectors = None
        if isinstance(calibration, dict) and calibration.get("mode") == "four_sectors":
            self.indices, self.sectors = validate_sector_calibration(calibration, device, channels)
        else:
            self.indices, self.basis = validate_calibration(calibration, device, channels)
        self.channels = channels
        self.noisy = noisy
        self.reset()

    def reset(self):
        if self.sectors is not None:
            self.sectors.reset()
        self.gate = ActivityGate(self.noisy)
        self.first = None
        self.next_us = None
        self.previous = None
        self.recent = deque(maxlen=6)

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
        if self.sectors is not None:
            decision = self.sectors.push(samples)
            if decision is None:
                return {"state": "no_event"}
            label, blocks = decision
            return {"state": "fresh", "trigger": "sound_activity",
                    "angle_deg": SECTOR_ANGLES[label], "angle_convention": CONVENTION,
                    "direction_mode": "four_sectors", "sector": label,
                    "timestamp_ms": now_us // 1000,
                    "audio_window_start_us": self.next_us - blocks * 2 * FRAME_US,
                    "audio_window_end_us": self.next_us}
        angle = None
        active = self.gate.accepts(samples)
        if len(self.indices) == 3:
            self.recent.append((active, samples))
        if active:
            angle = estimate_angle(estimate_signature(samples), self.basis)
        previous, self.previous = self.previous, angle
        span = 4
        if angle is None or previous is None:
            # For a weak third mic, require two independently observed
            # 192 ms groups. Never carry a direction into an inactive block.
            if not active or len(self.recent) < 6:
                return {"state": "no_event"}
            flags, blocks = zip(*self.recent)
            if sum(flags[:3]) < 2 or sum(flags[3:]) < 2:
                return {"state": "no_event"}
            previous = estimate_angle(pool_signatures(np.vstack(blocks[:3])), self.basis)
            angle = estimate_angle(pool_signatures(np.vstack(blocks[3:])), self.basis)
            if previous is None or angle is None:
                return {"state": "no_event"}
            span = 12
        # Require two consecutive agreeing blocks. Circular mean keeps rear
        # observations near +180 instead of averaging +179 and -179 to zero.
        delta = (angle - previous + 180) % 360 - 180
        if abs(delta) > 30:
            return {"state": "no_event"}
        smoothed = round((previous + delta / 2 + 180) % 360 - 180, 2)
        return {"state": "fresh", "trigger": "sound_activity",
                "angle_deg": 180 if smoothed == -180 else smoothed,
                "angle_convention": CONVENTION, "timestamp_ms": now_us // 1000,
                "audio_window_start_us": self.next_us - span * FRAME_US,
                "audio_window_end_us": self.next_us}
