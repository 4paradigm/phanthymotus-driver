"""Causal RGB-D electronic stabilization; uses the bundle's existing OpenCV."""
from __future__ import annotations

import math

import cv2
import numpy as np


class CameraStabilizer:
    """Smooth image motion, applying one bounded warp to RGB and aligned depth."""

    def __init__(self):
        self._previous = None
        self._stamp = None
        self._path = np.zeros(3)
        self._smooth = np.zeros(3)

    def _motion(self, gray, ratio):
        points = cv2.goodFeaturesToTrack(
            self._previous, maxCorners=150, qualityLevel=0.01, minDistance=10)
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
                & (np.linalg.norm(backward - points, axis=2).ravel() < 1.0)
                & np.isfinite(current).all(axis=(1, 2)))
        old, new = points[good, 0], current[good, 0]
        if len(old) < 10:
            return None
        affine, inliers = cv2.estimateAffinePartial2D(
            old, new, method=cv2.RANSAC, ransacReprojThreshold=1.5)
        if affine is None or inliers is None or not np.isfinite(affine).all():
            return None
        accepted = inliers.ravel() != 0
        if accepted.sum() < max(10, 0.6 * len(old)):
            return None
        # A small moving foreground patch is not enough evidence of camera motion.
        h, w = gray.shape
        if np.any(np.ptp(old[accepted], axis=0) < np.array([w, h]) * 0.25):
            return None
        scale = math.hypot(affine[0, 0], affine[1, 0])
        angle = math.atan2(affine[1, 0], affine[0, 0])
        center = np.array([(w - 1) / 2, (h - 1) / 2])
        shift = affine[:, :2] @ center + affine[:, 2] - center
        if (not 0.95 <= scale <= 1.05 or abs(angle) > math.radians(10)
                or np.linalg.norm(shift) > min(w, h) * 0.2):
            return None
        return np.array([shift[0] / ratio, shift[1] / ratio, angle])

    @staticmethod
    def _transform(shape, correction):
        h, w = shape[:2]
        center = np.array([(w - 1) / 2, (h - 1) / 2])
        zoom = 1.0 / 0.88  # Fixed six-percent crop on each edge.
        angle = float(np.clip(correction[2], -math.radians(3), math.radians(3)))
        matrix = cv2.getRotationMatrix2D(tuple(center), -math.degrees(angle), zoom)
        rotation = matrix[:, :2] / zoom
        # Bound the inverse-warped corners to actual source pixels. Combined
        # roll and translation must share the available crop margin.
        margin = np.maximum(0, center - np.abs(rotation.T) @ (center / zoom) - 1)
        shift = np.clip(rotation.T @ correction[:2], -margin, margin)
        matrix[:, 2] += zoom * (rotation @ shift)
        return matrix

    def process(self, color, depth, stamp):
        """Return new arrays; RealSense's original buffers remain untouched."""
        h, w = color.shape[:2]
        ratio = min(1.0, 320.0 / w)
        gray = cv2.cvtColor(color, cv2.COLOR_BGR2GRAY)
        gray = cv2.resize(gray, (round(w * ratio), round(h * ratio)),
                          interpolation=cv2.INTER_AREA)
        dt = stamp - self._stamp if self._stamp is not None else 0
        motion = None
        if (self._previous is not None and gray.shape == self._previous.shape
                and 0 < dt <= 0.5):
            try:
                motion = self._motion(gray, ratio)
            except cv2.error:
                pass  # Treat failed optical flow like an untrackable frame.
        if motion is None:
            self._path[:] = 0
            self._smooth[:] = 0
        else:
            self._path += motion
            self._smooth += (1 - math.exp(-dt / 0.15)) * (self._path - self._smooth)
        self._previous, self._stamp = gray, stamp
        matrix = self._transform(color.shape, self._smooth - self._path)
        color_out = cv2.warpAffine(color, matrix, (w, h), flags=cv2.INTER_LINEAR,
                                   borderMode=cv2.BORDER_CONSTANT, borderValue=0)
        # Interpolating Z16 invents ranges at object boundaries; keep samples.
        depth_out = (cv2.warpAffine(depth, matrix, (w, h), flags=cv2.INTER_NEAREST,
                                    borderMode=cv2.BORDER_CONSTANT, borderValue=0)
                     if depth is not None else None)
        return color_out, depth_out
