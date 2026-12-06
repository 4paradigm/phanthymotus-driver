"""pose2d hand slice -> five 0..1 finger curls (geometry identical to perception)."""
from __future__ import annotations
import math
import numpy as np
FINGERS = {"thumb": (1, 2, 3, 4), "index": (5, 6, 7, 8), "middle": (9, 10, 11, 12),
           "ring": (13, 14, 15, 16), "pinky": (17, 18, 19, 20)}
FINGER_ORDER = tuple(FINGERS)
HAND_SLICES = {"left": (17, 38), "right": (38, 59)}
class JointMappingError(ValueError): pass
def _bend(a, b, c) -> float:
    u, v = a - b, c - b; norm = float(np.linalg.norm(u) * np.linalg.norm(v))
    if norm < 1e-8: raise ValueError("degenerate hand keypoints")
    cosine = float(np.clip(np.dot(u, v) / norm, -1.0, 1.0))
    return (math.pi - math.acos(cosine)) / math.pi
def _extension_curl(points, a, b, d, *, open_ratio, fist_ratio) -> float:
    proximal = float(np.linalg.norm(points[b, :2] - points[a, :2]))
    full = float(np.linalg.norm(points[d, :2] - points[a, :2]))
    if proximal < 1e-6: raise ValueError("degenerate hand keypoints")
    ratio = full / proximal
    return float(np.clip((open_ratio - ratio) / max(open_ratio - fist_ratio, 1e-6), 0.0, 1.0))
def _thumb_opposition_curl(points, *, open_reach=2.2, fist_reach=1.0) -> float:
    scale = float(np.linalg.norm(points[9, :2] - points[0, :2]))
    if scale < 1e-6: raise ValueError("degenerate hand keypoints")
    reach = float(np.linalg.norm(points[4, :2] - points[17, :2])) / scale
    return float(np.clip((open_reach - reach) / max(open_reach - fist_reach, 1e-6), 0.0, 1.0))
def flexions(landmarks, *, min_visibility=0.0, open_ratio=2.2, fist_ratio=0.5,
             thumb_open_ratio=1.8, thumb_fist_ratio=0.75) -> dict:
    points = np.asarray(landmarks, dtype=np.float32)
    if points.shape != (21, 3) or not np.isfinite(points).all():
        raise ValueError("expected 21 finite (x, y, z) landmarks")
    if min_visibility > 0 and points.shape[1] >= 3:
        if float(np.mean(points[:, 2])) < -min_visibility: raise ValueError("hand landmarks are not visible")
    result = {}
    for name, (a, b, c, d) in FINGERS.items():
        proximal = _bend(points[a], points[b], points[c]); _bend(points[b], points[c], points[d])  # Distal validates degeneracy; its angle is unused in baseline output.
        if name == "thumb":
            opp = _thumb_opposition_curl(points)
            ext = _extension_curl(points, a, b, d, open_ratio=thumb_open_ratio, fist_ratio=thumb_fist_ratio)
            result[name] = float(np.clip(0.7 * opp + 0.3 * ext, 0.0, 1.0))
        else:
            ext = _extension_curl(points, a, b, d, open_ratio=open_ratio, fist_ratio=fist_ratio)
            result[name] = float(np.clip(0.6 * proximal + 0.4 * ext, 0.0, 1.0))
    return result
def pose2d_flexions(keypoints, side, *, min_visibility=0.5) -> dict:
    lo, hi = HAND_SLICES[str(side).lower()]; pts = list(keypoints or [])
    if len(pts) < hi: return {}
    hand = pts[lo:hi]
    xyz = [[float(p[0]), float(p[1]), 0.0] for p in hand
           if len(p) >= 2 and np.isfinite(p[0]) and np.isfinite(p[1])]
    if len(xyz) != 21: return {}
    if min_visibility > 0:
        vis = [float(p[2]) for p in hand if len(p) >= 3]
        if len(vis) == 21 and float(np.mean(vis)) < min_visibility: return {}
    try: return flexions(xyz, min_visibility=0.0)
    except (ValueError, ZeroDivisionError, FloatingPointError): return {}
