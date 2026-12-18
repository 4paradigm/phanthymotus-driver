"""Read-only RGB-D point localization for Panther."""

from __future__ import annotations

import numpy as np


def pixel_to_3d(
    u: int,
    v: int,
    depth_mm: np.ndarray,
    K: np.ndarray,
    radius: int = 2,
) -> dict:
    """Estimate a visible surface point in the optical frame."""

    depth_mm = np.asarray(depth_mm)
    K = np.asarray(K, dtype=float)

    if depth_mm.ndim != 2:
        raise ValueError("Expected a 2D depth image")

    if K.shape != (3, 3) or not np.isfinite(K).all():
        raise ValueError("Invalid camera intrinsics")

    height, width = depth_mm.shape

    if not (0 <= u < width and 0 <= v < height):
        raise ValueError("Pixel outside image")

    if not 0 <= radius <= 10:
        raise ValueError("Invalid sampling radius")

    fx, fy = K[0, 0], K[1, 1]
    cx, cy = K[0, 2], K[1, 2]

    if fx <= 0 or fy <= 0:
        raise ValueError("Invalid focal length")

    # Extract a small neighborhood around the pixel.
    patch = depth_mm[
        max(0, v - radius):min(height, v + radius + 1),
        max(0, u - radius):min(width, u + radius + 1),
    ]

    # Reject missing or non-finite depth measurements.
    valid = patch[np.isfinite(patch) & (patch > 0)]

    if valid.size == 0:
        raise ValueError("No valid depth near target pixel")

    valid_ratio = valid.size / patch.size

    if valid_ratio < 0.5:
        raise ValueError("Insufficient valid depth samples")

    # Millimetres -> metres.
    z = float(np.median(valid)) / 1000.0

    x = (u - cx) * z / fx
    y = (v - cy) * z / fy

    return {
        "pixel": [u, v],
        "point_camera_m": [
            float(x),
            float(y),
            float(z),
        ],
        "valid_ratio": float(valid_ratio),
        "depth_samples": int(valid.size),
        "depth_mad_mm": float(
            np.median(np.abs(valid - np.median(valid)))
        ),
    }