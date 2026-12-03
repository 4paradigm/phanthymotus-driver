"""Online RGB-D stabilization using OpenCV; no frame buffering.

Algorithm references (independent implementation, no vendored source):
VidGear's online Kalman stabilizer: https://github.com/abhiTronix/vidgear/tree/master/vidgear/gears/stabilizer
OpenCV's crop constraint: https://docs.opencv.org/4.x/d4/d2c/group__videostab__motion.html
"""
from __future__ import annotations

import math

import cv2
import numpy as np


class CameraStabilizer:
    """Smooth image motion, applying one bounded warp to RGB and aligned depth."""

    _ZOOM = 1.0 / 0.76  # Twelve-percent crop per edge, reserved for walking sway.
    _BANDWIDTH = 1.2  # rad/s; gait-frequency motion is rejected, pans are tracked.

    def __init__(self):
        self._previous = None
        self._stamp = None
        self._shape = None
        self._window = None
        self._clahe = cv2.createCLAHE(clipLimit=2.0, tileGridSize=(8, 8))
        self._reset()

    def _reset(self, correction=None):
        self._path = np.eye(3)
        self._angle = 0.0
        self._still_time = 0.0
        self._state = np.zeros((2, 3))  # Smoothed position and velocity, per axis.
        # Steady continuous-time covariance for the constant-velocity
        # filter. This avoids a weakly smoothed startup and tracks deliberate pans.
        rate = self._BANDWIDTH
        self._covariance = np.array([[math.sqrt(2) * rate, rate ** 2],
                                     [rate ** 2, math.sqrt(2) * rate ** 3]])
        self._correction = np.zeros(3) if correction is None else correction.copy()
        self._state[0] = self._correction

    def _features(self):
        # Balance feature counts across the image, rather than letting one
        # textured moving person consume the entire tracking budget.
        h, w = self._previous.shape
        points = []
        for row in range(3):
            for col in range(4):
                x, y = col * w // 4, row * h // 3
                tile = self._previous[y:(row + 1) * h // 3, x:(col + 1) * w // 4]
                found = cv2.goodFeaturesToTrack(
                    tile, maxCorners=20, qualityLevel=0.01, minDistance=6)
                if found is not None:
                    points.append(found + np.float32([x, y]))
        return np.concatenate(points) if points else None

    def _motion(self, gray, ratio):
        points = self._features()
        if points is None or len(points) < 10:
            return None
        current, valid, _ = cv2.calcOpticalFlowPyrLK(
            self._previous, gray, points, None, winSize=(21, 21), maxLevel=3)
        if current is None or valid is None:
            return None
        backward, back_valid, _ = cv2.calcOpticalFlowPyrLK(
            gray, self._previous, current, None, winSize=(21, 21), maxLevel=3)
        if backward is None or back_valid is None:
            return None
        good = ((valid.ravel() != 0) & (back_valid.ravel() != 0)
                & (np.linalg.norm(backward - points, axis=2).ravel() < 1.5)
                & np.isfinite(current).all(axis=(1, 2)))
        old, new = points[good, 0], current[good, 0]
        if len(old) < 10:
            return None
        affine, inliers = cv2.estimateAffinePartial2D(
            old, new, method=cv2.RANSAC, ransacReprojThreshold=1.5)
        if affine is None or inliers is None or not np.isfinite(affine).all():
            return None
        accepted = inliers.ravel() != 0
        if accepted.sum() < max(10, 0.4 * len(old)):
            return None
        # A small moving foreground patch is not enough evidence of camera motion.
        h, w = gray.shape
        if np.any(np.ptp(old[accepted], axis=0) < np.array([w, h]) * 0.35):
            return None
        scale = math.hypot(affine[0, 0], affine[1, 0])
        angle = math.atan2(affine[1, 0], affine[0, 0])
        center = np.array([(w - 1) / 2, (h - 1) / 2])
        shift = affine[:, :2] @ center + affine[:, 2] - center
        if (not 0.95 <= scale <= 1.05 or abs(angle) > math.radians(10)
                or np.linalg.norm(shift) > min(w, h) * 0.2):
            return None
        return np.array([shift[0] / ratio, shift[1] / ratio, angle])

    def _translation(self, gray, ratio):
        # Phase correlation can still recover an XY step when motion blur or
        # weak corners defeat LK. Reject ambiguous or implausibly large peaks.
        if min(self._previous.std(), gray.std()) < 5:
            return None
        if self._window is None or self._window.shape != gray.shape:
            self._window = cv2.createHanningWindow(gray.shape[::-1], cv2.CV_32F)
        previous, current = self._previous.astype(np.float32), gray.astype(np.float32)
        shift, response = cv2.phaseCorrelate(previous.copy(), current.copy(), self._window)
        if (response < 0.35 or not np.isfinite(shift).all()
                or np.linalg.norm(shift) > min(gray.shape) * 0.2):
            return None
        # A moving foreground can produce a strong FFT peak. Require the shift
        # to improve alignment in at least three textured background corners.
        h, w = gray.shape
        mx, my = math.ceil(abs(shift[0])) + 2, math.ceil(abs(shift[1])) + 2
        if mx >= w // 3 or my >= h // 3:
            return None
        aligned = cv2.warpAffine(previous, np.float32([[1, 0, shift[0]], [0, 1, shift[1]]]), (w, h))
        supported = 0
        for ys in (slice(my, h // 3), slice(2 * h // 3, h - my)):
            for xs in (slice(mx, w // 3), slice(2 * w // 3, w - mx)):
                before, after, target = previous[ys, xs], aligned[ys, xs], current[ys, xs]
                if (min(before.std(), target.std()) > 5
                        and np.abs(after - target).mean() <= 0.8 * np.abs(before - target).mean() + 2):
                    supported += 1
        if supported < 3:
            return None
        return np.array([shift[0] / ratio, shift[1] / ratio, 0.0])

    def _filter(self, motion, dt):
        still = (np.linalg.norm(motion[:2]) < 0.02 * min(self._shape) * dt
                 and abs(motion[2]) < math.radians(0.8) * dt)
        self._still_time = self._still_time + dt if still else 0.0
        if self._still_time >= 0.1:
            # Stop predicting a pan once several observations say the camera
            # stopped; otherwise the velocity state makes the view coast past it.
            self._state[1] *= math.exp(-dt / 0.08)
        step = np.eye(3)
        step[:2, :2] = cv2.getRotationMatrix2D((0, 0), -math.degrees(motion[2]), 1)[:, :2]
        step[:2, 2] = motion[:2]
        # Compose rigid transforms: adding XY increments is wrong once camera
        # rotation changes the axes. Angles remain unwrapped for continuous turns.
        self._path = step @ self._path
        self._angle += motion[2]
        observed = np.array([*self._path[:2, 2], self._angle])
        transition = np.array([[1, dt], [0, 1]])
        covariance = transition @ self._covariance @ transition.T
        covariance += self._BANDWIDTH ** 4 * np.array(
            [[dt ** 3 / 3, dt ** 2 / 2], [dt ** 2 / 2, dt]])
        self._state = transition @ self._state
        # Scale observation noise with time, so 15/20/30 fps have the same
        # smoothing bandwidth. No future frames are needed.
        gain = covariance[:, 0] / (covariance[0, 0] + 1 / dt)
        self._state += gain[:, None] * (observed - self._state[0])
        self._covariance = covariance - np.outer(gain, covariance[0])
        desired = np.eye(3)
        desired[:2] = cv2.getRotationMatrix2D((0, 0), -math.degrees(self._state[0, 2]), 1)
        desired[:2, 2] = self._state[0, :2]
        correction = desired @ np.linalg.inv(self._path)
        return np.array([*correction[:2, 2], math.atan2(correction[1, 0], correction[0, 0])])

    @classmethod
    def _transform(cls, shape, correction):
        h, w = shape[:2]
        center = np.array([(w - 1) / 2, (h - 1) / 2])
        zoom = cls._ZOOM
        angle = float(np.clip(correction[2], -math.radians(5), math.radians(5)))
        matrix = cv2.getRotationMatrix2D(tuple(center), -math.degrees(angle), zoom)
        rotation = matrix[:, :2] / zoom
        # Bound the inverse-warped corners to actual source pixels. Combined
        # roll and translation must share the available crop margin.
        margin = np.maximum(0, center - np.abs(rotation.T) @ (center / zoom) - 1)
        shift = np.clip(rotation.T @ correction[:2], -margin, margin)
        matrix[:, 2] += zoom * (rotation @ shift)
        return matrix

    def _constrain(self, shape, correction):
        matrix = self._transform(shape, correction)
        center = (np.array(shape[:2][::-1]) - 1) / 2
        realized = np.eye(3)
        realized[:2, :2] = matrix[:, :2] / self._ZOOM
        realized[:2, 2] = (matrix[:, :2] @ center + matrix[:, 2] - center) / self._ZOOM
        angle = math.atan2(realized[1, 0], realized[0, 0])
        self._correction = np.array([*realized[:2, 2], angle])
        # Feed the realizable crop back into the filter. Otherwise a fast pan
        # winds up a large hidden correction and snaps back at the crop boundary.
        target = realized @ self._path
        self._state[0] = [*target[:2, 2], self._angle + angle]
        return matrix

    def process(self, color, depth, stamp):
        """Return new arrays; RealSense's original buffers remain untouched."""
        h, w = color.shape[:2]
        ratio = min(1.0, 320.0 / w)
        gray = cv2.cvtColor(color, cv2.COLOR_BGR2GRAY)
        gray = cv2.resize(gray, (round(w * ratio), round(h * ratio)),
                          interpolation=cv2.INTER_AREA)
        gray = self._clahe.apply(gray)
        dt = stamp - self._stamp if self._stamp is not None else 0
        motion = None
        continuous = self._previous is not None and self._shape == (h, w) and 0 < dt <= 0.5
        if continuous:
            try:
                motion = self._motion(gray, ratio)
                if motion is None:
                    motion = self._translation(gray, ratio)
            except cv2.error:
                pass  # Treat failed optical flow like an untrackable frame.
        if not continuous:
            self._reset()
            correction = self._correction
        elif motion is None:
            # A short loss of corners should not instantly remove all previous
            # compensation. Rebase the path and release the warp gently.
            self._reset(self._correction * math.exp(-dt / 0.4))
            correction = self._correction
        else:
            correction = self._filter(motion, dt)
        self._previous, self._stamp, self._shape = gray, stamp, (h, w)
        matrix = self._constrain(color.shape, correction)
        color_out = cv2.warpAffine(color, matrix, (w, h), flags=cv2.INTER_LINEAR,
                                   borderMode=cv2.BORDER_CONSTANT, borderValue=0)
        # Interpolating Z16 invents ranges at object boundaries; keep samples.
        depth_out = (cv2.warpAffine(depth, matrix, (w, h), flags=cv2.INTER_NEAREST,
                                    borderMode=cv2.BORDER_CONSTANT, borderValue=0)
                     if depth is not None else None)
        return color_out, depth_out
