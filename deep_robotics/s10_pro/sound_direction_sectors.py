"""Streaming direction estimates from three calibrated microphone channels.

Input is contiguous 16 kHz PCM in the order used for calibration. The caller
owns timestamps and must reset on capture gaps. No audio is retained here.
"""

from collections import deque

import numpy as np

_LABELS = ("front", "right", "back", "left")
_RATE = 16000
_FRAME = 512  # Two 32 ms FFT frames per push.
_WARM = 12  # 768 ms of background
_SPAN = 6  # 384 ms per independent vote
_MAX_GAP = 3 * _SPAN  # measured between the ends of the votes
_MAX_LAG = 24
_I, _J = [0, 0, 1], [1, 2, 2]
_HANN = np.hanning(_FRAME)
_MIN_POWER = 100 * (_HANN @ _HANN)
_FREQ = np.fft.rfftfreq(_FRAME, 1 / _RATE)
_BAND = (_FREQ >= 500) & (_FREQ < 5500)
_OMEGA = 2 * np.pi * _FREQ[_BAND] / _RATE
_LAGS = np.arange(-_MAX_LAG, _MAX_LAG + .25, .25)
_SEARCH = np.exp(1j * np.outer(_LAGS, _OMEGA))


def _centers(templates):
    """Expand delays relative to mic 1 into all three pair delays in samples."""
    if not isinstance(templates, dict) or set(templates) != set(_LABELS):
        raise ValueError("Expected front, right, back and left delay templates")
    rows = []
    for label in _LABELS:
        point = templates[label]
        if not (isinstance(point, (tuple, list)) and len(point) == 2
                and all(type(v) in (int, float) and abs(v) < _MAX_LAG for v in point)):
            raise ValueError(f"Invalid {label} delay template")
        a, b = point
        if abs(b - a) >= _MAX_LAG:
            raise ValueError(f"Out-of-range third pair in {label} delay template")
        rows.append((a, b, b - a))
    centers = np.array([*rows, (0, 0, 0)], dtype=float)  # common-mode veto
    gaps = abs(centers[:, None] - centers[None, :]).max(axis=2)
    if gaps[np.triu_indices(len(centers), 1)].min() < 1.4:
        raise ValueError("Insufficient separation between directions or common mode")
    return centers


def _features(samples):
    """Reject clipping, dead channels and digital copies before learning or voting."""
    x = samples.reshape(2, _FRAME, 3).astype(float)
    if (abs(x) >= 32767).mean(axis=1).max() > .01:
        return None
    x -= x.mean(axis=1, keepdims=True)
    norm = np.linalg.norm(x, axis=1)
    if norm.min() < 10 * np.sqrt(_FRAME):
        return None
    unit = x / norm[:, None, :]
    if abs(np.triu(unit.transpose(0, 2, 1) @ unit, 1)).max() >= .999999:
        return None
    f = np.fft.rfft(x * _HANN[None, :, None], axis=1)[:, _BAND]
    pair = f[:, :, _J] * f[:, :, _I].conj()
    return abs(f) ** 2, pair / np.maximum(abs(pair), 1e-9)


class SectorDetector:
    """Confirm two non-overlapping votes for the same calibrated sector."""

    def __init__(self, templates):
        self._centers = _centers(templates)
        self._steering = np.exp(1j * self._centers[:, None, :] * _OMEGA[None, :, None])
        self.reset()

    def reset(self):
        """Discard all evidence and require a new, contiguous background."""
        self._base = self._reliability = self._pending = None
        self._background = deque(maxlen=_WARM)
        self._recent = deque(maxlen=_SPAN)
        self._ticks = self._floor_age = 0

    def _learn(self):
        powers, phases = zip(*self._background)
        base = np.sort(np.concatenate(powers), axis=0)[2:-2].mean(axis=0)
        pad = np.pad(base, ((1, 1), (0, 0)), mode="edge")
        base = np.maximum(base, .25 * (pad[:-2] + pad[2:]))
        base = np.maximum(_MIN_POWER, base)
        # Bins with a steady phase (e.g. a motor) are poor direction cues.
        coherent = abs(np.concatenate(phases).mean(axis=0)) ** 2
        reliability = np.clip(1 - coherent, .05, 1) ** 2
        if self._base is not None:
            # Adapt slowly even if a transient slips through the quiet check.
            base = .8 * self._base + .2 * np.minimum(base, 2 * self._base)
            reliability = .8 * self._reliability + .2 * reliability
        self._base, self._reliability = base, reliability
        self._floor_age = 0
        self._background.clear()
        self._recent.clear()  # Never combine weights from different floors.

    def _vote(self):
        weights, weighted = zip(*self._recent)
        weight = np.concatenate(weights)
        total = weight.sum(axis=(0, 1))
        if total.min() < 48:
            return None
        # Require evidence distributed across time and at least three 500 Hz bands.
        mass = weight.mean(axis=2)
        if (mass.sum(axis=1) >= .05 * mass.sum()).sum() < 3:
            return None
        bands = mass.sum(axis=0).reshape(10, -1).sum(axis=1)
        if (bands > .045 * bands.sum()).sum() < 3 or bands[3:].sum() < .1 * bands.sum():
            return None
        evidence = np.concatenate(weighted).sum(axis=0) / total
        scores = (self._steering * evidence).real.sum(axis=1)
        mean = scores.mean(axis=1)
        k, runner = np.argsort(-mean)[:2]
        if (k == len(_LABELS) or mean[k] < .30 or scores[k].min() < .16
                or mean[k] - mean[runner] < .09):
            return None
        # Use the small fixed grid without dispatching a threaded BLAS product.
        curves = np.einsum("lf,fp->lp", _SEARCH, evidence).real
        peaks = _LAGS[curves.argmax(axis=0)]
        if (abs(peaks - self._centers[k]).max() > .65
                or np.any(curves.max(axis=0) - scores[k] > .08)):
            return None
        return _LABELS[k]

    def push(self, samples):
        """Consume (1024, 3) samples. Return None or (label, span in 64 ms blocks)."""
        if (not isinstance(samples, np.ndarray) or samples.shape != (2 * _FRAME, 3)
                or samples.dtype.kind not in "iuf" or not np.isfinite(samples).all()):
            self.reset()
            raise ValueError("Expected a finite three-channel PCM block")
        self._ticks += 1
        features = _features(samples)
        if features is None:
            self._pending = None
            self._recent.clear()
            self._background.clear()
            return None
        if self._base is None:
            self._background.append(features)
            if len(self._background) == _WARM:
                self._learn()
            return None

        self._floor_age += 1
        if self._pending and self._ticks - self._pending[1] > _MAX_GAP:
            self._pending = None
        power, phat = features
        ratio = power / self._base
        common = np.median(ratio, axis=2, keepdims=True)
        strength = np.minimum(ratio[:, :, _I], ratio[:, :, _J])
        weight = np.clip(np.log2(np.maximum(1, common) / 1.9), 0, 3) ** 2
        weight = weight * np.minimum(strength / 2, 1) * self._reliability
        self._recent.append((weight, weight * phat))
        label = self._vote() if len(self._recent) == _SPAN else None
        if label is None:
            # Keep the baseline fixed for at least 8 s. Only refresh on 768 ms
            # of low evidence (at most twice the per-block vote threshold).
            if (self._floor_age >= 125 and not self._pending
                    and weight.sum(axis=(0, 1)).max() <= 2 * 48 / _SPAN):
                self._background.append(features)
                if len(self._background) == _WARM:
                    self._learn()
            else:
                self._background.clear()
            return None

        self._background.clear()
        self._recent.clear()  # The next vote cannot reuse this one's samples.
        if self._pending and self._pending[0] == label:
            span = self._ticks - self._pending[1] + _SPAN
            self._pending = None
            return label, span
        self._pending = (label, self._ticks)
        return None
