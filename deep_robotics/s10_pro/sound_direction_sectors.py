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
_MIN_EXCESS = 96  # Mean excess of 1/16 over 12 frames x 128 bins.
_SCALES = (1., .75, .5)
_BEAMS = len(_LABELS) * len(_SCALES) + 1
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


def _features(samples, spatial=False):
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
    if spatial:
        return f[:, :128]  # 500 to just below 4500 Hz
    pair = f[:, :, _J] * f[:, :, _I].conj()
    return abs(f) ** 2, pair / np.maximum(abs(pair), 1e-9)


class SectorDetector:
    """Confirm two non-overlapping votes for the same calibrated sector."""

    def __init__(self, templates, *, spatial=False):
        if type(spatial) is not bool:
            raise ValueError("spatial_whitening must be a boolean")
        self._centers = _centers(templates)
        self._spatial = spatial
        self._steering = np.exp(1j * self._centers[:, None, :] * _OMEGA[None, :, None])
        self.reset()

    def reset(self):
        """Discard all evidence and require a new, contiguous background."""
        self._filter = None
        self._history = deque(maxlen=3 * _SPAN + 1)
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
        features = _features(samples, self._spatial)
        if features is None:
            if self._spatial:
                self.reset()
                return None
            self._pending = None
            self._recent.clear()
            self._background.clear()
            return None
        if self._spatial:
            return self._push_spatial(features)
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

        return self._confirm(label)

    def _confirm(self, label):
        self._background.clear()
        if not self._spatial:
            self._recent.clear()
        if self._pending and self._pending[0] == label:
            span = self._ticks - self._pending[1] + _SPAN
            self._pending = None
            return label, span
        self._pending = (label, self._ticks)
        return None

    def _push_spatial(self, spectrum):
        if self._filter is None:
            self._background.append(spectrum)
            if len(self._background) == _WARM:
                self._filter = _SpatialFilter(np.concatenate(self._background), self._centers)
                self._background.clear()
            return None
        self._floor_age += 1
        if self._pending and self._ticks - self._pending[1] > _MAX_GAP:
            self._pending = None
        mass, scores = self._filter.project(spectrum)
        self._recent.append((mass, scores, self._filter.inverted))
        if len(self._recent) == _SPAN:
            observation = self._filter.observe(self._recent)
            self._history.append(observation)
            decision = None
            # Keep sliding observations for the fallback, but never let two
            # standard votes share even a single 64 ms audio block.
            if not self._pending or self._ticks - self._pending[1] >= _SPAN:
                label = self._filter.vote(observation)
                if label == "zero":
                    self._pending = None
                    self._history.clear()
                elif label:
                    decision = self._confirm(label)
            if decision is None and len(self._history) == self._history.maxlen:
                label = self._filter.consensus(list(self._history)[::_SPAN])
                if label and (not self._pending or self._pending[0] == label):
                    decision = label, 4 * _SPAN
            if decision is not None:
                self._pending = None
                self._history.clear()
                self._recent.clear()
                self._background.clear()
                return decision
        # Only refresh on a contiguous stretch of low excess energy.
        if self._floor_age >= 125 and not self._pending and mass.sum() < _MIN_EXCESS / _SPAN:
            self._background.append(spectrum)
            if len(self._background) == _WARM:
                self._filter = _SpatialFilter(np.concatenate(self._background), self._centers)
                self._background.clear()
                self._recent.clear()
                self._history.clear()
                self._floor_age = 0
        else:
            self._background.clear()
        return None


class _SpatialFilter:
    """Compare whitened microphone spectra to four bearings and zero delay."""

    def __init__(self, background, centers):
        # Regularize noisy 3x3 covariance estimates. A shared component
        # attenuates common-mode signals while retaining a zero-delay veto.
        cov = np.einsum("tfi,tfj->fij", background, background.conj()) / len(background)
        scale = np.maximum(1, np.trace(cov, axis1=1, axis2=2).real / 3)
        cov += scale[:, None, None] * (.18 * np.eye(3) + .32)
        values, basis = np.linalg.eigh(cov)
        self.white = basis.conj().transpose(0, 2, 1) / np.sqrt(values[:, :, None])
        # A source above the plane can produce shorter inter-mic delays.
        # Scale all edges together. A near-vertical arrival has no useful
        # azimuth and must still compete against a separate zero-delay model.
        scaled = np.vstack([centers[:-1, :2] * s for s in _SCALES] + [centers[-1:, :2]])
        delays = np.column_stack((np.zeros(len(scaled)), scaled))
        vectors = np.exp(-1j * _OMEGA[None, :128, None] * delays[:, None, :])
        # Synchronous copies may also have a reversed channel. They can
        # masquerade as a directional signal in some frequency bands.
        signs = np.array([[1., -1., 1.], [1., 1., -1.], [1., -1., -1.]])
        vectors = np.concatenate((vectors, np.broadcast_to(signs[:, None, :], (3, 128, 3))))
        a = np.einsum("fij,kfj->kfi", self.white, vectors)
        self.steer = (a / np.linalg.norm(a, axis=2, keepdims=True)).conj()
        power, proj = self._energy(background)
        self.floor = np.maximum(power.mean(axis=0), .2)
        self.bias = proj.mean(axis=0) / self.floor[:, None]

    def _energy(self, spectrum):
        y = np.einsum("fij,tfj->tfi", self.white, spectrum)
        return (abs(y)**2).sum(axis=2), abs(np.einsum("kfi,tfi->tfk", self.steer, y))**2

    def project(self, spectrum):
        power, proj = self._energy(spectrum)
        focus = proj / np.maximum(power[:, :, None], 1e-9) - self.bias
        weight = np.clip(power / self.floor - 2.4, 0, 6)
        # Reduce each block to 8 bands of 500 Hz. Keep no microphone samples.
        mass = weight.reshape(-1, 8, 16).sum(axis=(0, 2))
        weighted = focus * weight[:, :, None]
        self.inverted = weighted[:, :, _BEAMS:].sum(axis=(0, 1))
        scores = weighted[:, :, :_BEAMS].reshape(-1, 8, 16, _BEAMS).sum(axis=(0, 2))
        return mass, scores

    @staticmethod
    def observe(recent):
        masses, scores, inverted = zip(*recent)
        mass = np.sum(masses, axis=0)
        total = mass.sum()
        strong = mass > .045 * total
        broad = strong.sum() >= 3 and strong[3:].any()
        bands = np.sum(scores, axis=0)
        # Pick one delay scale per bearing for the entire window. Other
        # scales of the same bearing do not count as competing directions.
        raw = np.concatenate((bands.sum(axis=0), np.sum(inverted, axis=0)))
        strengths = raw[:_BEAMS-1].reshape(len(_SCALES), len(_LABELS))
        chosen = strengths.argmax(axis=0) * len(_LABELS) + np.arange(len(_LABELS))
        bands = bands[:, np.r_[chosen, -1]]
        mean = bands.sum(axis=0) / max(total, 1e-9)
        k, runner = np.argsort(-mean)[:2]
        agree = strong & (bands.argmax(axis=1) == k)
        return k, total, mean[k], mean[k] - mean[runner], agree.sum(), broad, raw

    @staticmethod
    def vote(observation):
        k, total, score, gap, n, broad, raw = observation
        if total < _MIN_EXCESS or not broad or score < .15 or gap < .07 or n < 3:
            return None
        if score - raw[_BEAMS:].max() / total < .07:
            return "zero"
        return "zero" if k == len(_LABELS) else _LABELS[k]

    @staticmethod
    def consensus(rows):
        """Three independent, consistent rises within four disjoint windows."""
        active = [row for row in rows if row[1] >= _MIN_EXCESS and row[2] >= .15]
        if len(active) < 3 or len({r[0] for r in active}) != 1:
            return None
        k = active[0][0]
        if k == len(_LABELS):
            return None
        hits = [r for r in active if r[3] >= .01 and r[4] >= 2]
        if len(hits) < 3 or max(r[4] for r in hits) < 3 or sum(r[5] for r in active) < 3:
            return None
        mass = [r[1] for r in rows]
        if max(mass) < 1.8 * min(mass) or sum(r[3] for r in hits) < .1 * sum(r[2] for r in hits):
            return None
        opposite = (k + 2) % len(_LABELS)
        if any(r[0] in (opposite, len(_LABELS)) and r[1] >= _MIN_EXCESS and r[2] >= .10 for r in rows):
            return None
        values = np.sum([r[6] for r in rows], axis=0) / sum(mass)
        best = values[:_BEAMS-1].reshape(len(_SCALES), len(_LABELS)).max(axis=0)
        if best.argmax() != k or best[k] - max(best[opposite], values[_BEAMS-1:].max()) < .07:
            return None
        return _LABELS[k]
