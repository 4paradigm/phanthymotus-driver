"""A3 Ultra 4-microphone array delay estimation and two-position direction calibration.

Ported from `noetix/bumi/sound_direction.py`.  The Bumi estimator is already
array-agnostic right up to its reshape: it demands eight channels and then uses
only ch0..ch3.  The A3's ES7210 is a true **four**-channel ADC, so this port
changes the channel count (8 -> 4) and nothing else that matters --
`estimate_angle` is structurally identical, and the gate/estimator differ only
where `8` used to be hard-coded.  Keeping the two files textually close is
deliberate: a reviewer can diff them and see that the DOA maths was not
re-derived for A3.

Microphone geometry is not used.  Like Bumi, this estimates the three
inter-channel delays (ch1/ch2/ch3 against ch0, in samples) and projects them
onto a measured `front`/`right` basis.  That matters here because AgiBot
publishes no A3 URDF download and the one in `resource/a3_ultra.urdf` carries
joints only (no microphone links), so a geometry-based estimator has no ground
truth to stand on.
"""

import math
from collections import deque

import numpy as np

CHANNELS = 4
SAMPLE_RATE = 16000
MAX_BASIS_CONDITION = 20
# Delays are measured in samples; calibration must meet the estimator's
# existing half-sample minimum for a meaningful direction signature.
MIN_BASIS_NORM = 0.5
# The estimator only searches +/- this many samples, so a calibration value
# outside it could never be produced by the estimator above.  24 samples at
# 16 kHz is 1.5 ms -- the same bound Bumi uses.
MAX_LAG_SAMPLES = round(SAMPLE_RATE * 0.0015)


class SoundActivityGate:
    """Accept sounds clearly louder than the recent microphone background."""

    def __init__(self, onset_level=10.0, onset_ratio=2.0,
                 burst_level=15.0, burst_ratio=4.0, channels=CHANNELS):
        self._levels = deque(maxlen=50)
        self._rising_frames = 0
        self._hold_samples = 0
        self._onset_level = onset_level
        self._onset_ratio = onset_ratio
        self._burst_level = burst_level
        self._burst_ratio = burst_ratio
        self._channels = channels

    def accepts(self, audio) -> bool:
        samples = np.asarray(audio, dtype=np.float32)
        if samples.size == 0 or samples.size % self._channels:
            return False
        head = samples.reshape(-1, self._channels)
        head = head - head.mean(axis=0)
        level = float(np.median(np.sqrt(np.mean(head * head, axis=0))))
        background = (float(np.percentile(self._levels, 20))
                      if len(self._levels) >= 6 else None)
        if background is None:
            self._levels.append(level)
            return False
        # 去直流后用连续两帧识别较轻的说话声；短暂停顿只保留状态，不输出底噪角度。
        rising = level >= max(self._onset_level, background * self._onset_ratio)
        self._rising_frames = self._rising_frames + 1 if rising else 0
        if self._rising_frames >= 2 or level >= max(
                self._burst_level, background * self._burst_ratio):
            self._hold_samples = 9600  # 允许约 0.6 秒语音停顿。
            return True
        if self._hold_samples > 0 and level >= max(10.0, background * 1.5):
            self._hold_samples = 9600
            return False  # 只维持语音状态，停顿时的风扇声不能刷新角度。
        if not rising:
            # 只把非发声帧计入背景：持续背景噪声仍会更新底噪，
            # 但持续说话不能把自己抬成背景，否则同电平发声会永远过不了门。
            self._levels.append(level)
        self._hold_samples = max(0, self._hold_samples - len(head))
        return False


def estimate_signature(audio, channels=CHANNELS, sample_rate=SAMPLE_RATE):
    """Return channels 1-3 delays against channel 0, in samples."""
    samples = np.asarray(audio, dtype=np.float64)
    if channels != CHANNELS or sample_rate != SAMPLE_RATE:
        return None
    if samples.size < channels * 1024:
        return None
    if samples.size % channels:
        return None
    head = samples.reshape(-1, channels)
    head = head - head.mean(axis=0)
    if np.min(np.sqrt(np.mean(head * head, axis=0))) < 10:
        return None

    window = np.hanning(len(head))[:, None]
    spectrum = np.fft.rfft(head * window, n=2 * len(head), axis=0)
    max_lag = min(round(sample_rate * 0.0015), len(head) - 1)
    delays = []
    for index in range(1, channels):
        cross = spectrum[:, index] * spectrum[:, 0].conj()
        correlation = np.fft.irfft(cross / np.maximum(np.abs(cross), 1e-12), n=2 * len(head))
        nearby = np.concatenate((correlation[-max_lag:], correlation[:max_lag + 1]))
        if np.max(nearby) < 0.12:
            return None
        peak = int(np.argmax(nearby))
        offset = 0.0
        if 0 < peak < len(nearby) - 1:
            left, middle, right = nearby[peak - 1:peak + 2]
            curvature = left - 2 * middle + right
            if abs(curvature) > 1e-12:
                offset = 0.5 * (left - right) / curvature
        delays.append(float(peak + offset - max_lag))
    return tuple(delays)


def estimate_angle(signature, front, right):
    """Counter-clockwise degrees from robot front (REP-103: left positive, same sign as vyaw).

    0 = front, 90 = left, 270 (=-90) = right; return None for ambiguous signatures.
    """
    basis = np.column_stack((front, right)).astype(np.float64)
    measured = np.asarray(signature, dtype=np.float64)
    expected = CHANNELS - 1
    if basis.shape != (expected, 2) or measured.shape != (expected,):
        return None
    if not np.all(np.isfinite(basis)) or not np.all(np.isfinite(measured)):
        return None
    if (np.min(np.linalg.norm(basis, axis=0)) < MIN_BASIS_NORM
            or np.linalg.cond(basis) > MAX_BASIS_CONDITION
            or np.linalg.norm(measured) < 0.5):
        return None
    weights, *_ = np.linalg.lstsq(basis, measured, rcond=None)
    if np.linalg.norm(basis @ weights - measured) > 0.35 * np.linalg.norm(measured):
        return None
    # atan2(right, front) 是顺时针角；取反得 REP-103 的逆时针（左正）角。
    return round(-math.degrees(math.atan2(weights[1], weights[0]))) % 360


def signed_angle(angle):
    """Map estimate_angle's [0, 360) onto the published (-180, 180] range."""
    return float(angle if angle <= 180 else angle - 360)
