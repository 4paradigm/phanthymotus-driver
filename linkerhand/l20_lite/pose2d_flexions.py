"""Hand geometry -> five finger flexions, copied verbatim from perception.

Only the geometry-to-curl math is mirrored here (FINGERS, _bend,
_extension_curl, _thumb_opposition_curl, flexions) so the L20 Lite servo card
can consume pose2d keypoints without depending on a perception-layer module.
The mapping constants are IDENTICAL to perception/hand_landmarks/retarget.py;
do not tune one without the other. `pose2d_flexions()` is the only new code:
it selects the correct 21-point hand slice from a 59-point pose2d person.
"""

from __future__ import annotations

import math

import numpy as np

FINGERS = {
    "thumb": (1, 2, 3, 4),
    "index": (5, 6, 7, 8),
    "middle": (9, 10, 11, 12),
    "ring": (13, 14, 15, 16),
    "pinky": (17, 18, 19, 20),
}
FINGER_ORDER = tuple(FINGERS)


class JointMappingError(ValueError):
    """The descriptor does not give us a safe way to address five fingers."""


def _bend(a: np.ndarray, b: np.ndarray, c: np.ndarray) -> float:
    """Normalized curl at ``b``: 0 when straight, 1 when fully folded.

    The geometric interior angle between ``a-b`` and ``c-b`` is pi for a
    straight chain and approaches 0 for a folded one, so the curl is
    ``(pi - angle) / pi`` -- the opposite convention from an angle reading.
    """
    u, v = a - b, c - b
    norm = float(np.linalg.norm(u) * np.linalg.norm(v))
    if norm < 1e-8:
        raise ValueError("degenerate hand keypoints")
    cosine = float(np.clip(np.dot(u, v) / norm, -1.0, 1.0))
    return (math.pi - math.acos(cosine)) / math.pi


def _extension_curl(points: np.ndarray, a: int, b: int, d: int, *,
                    open_ratio: float, fist_ratio: float) -> float:
    """Finger extension ratio -> 0 (open) .. 1 (fist).

    Point-to-point mapping in the survey: compare MCP->tip length to the
    MCP->PIP segment of the SAME finger. This is scale-invariant, ignores the
    wrist/palm centre, and is robust when the whole palm faces the camera --
    the case where fingertip-to-palm distance made an open hand look curled.
    """
    proximal = float(np.linalg.norm(points[b, :2] - points[a, :2]))
    full = float(np.linalg.norm(points[d, :2] - points[a, :2]))
    if proximal < 1e-6:
        raise ValueError("degenerate hand keypoints")
    ratio = full / proximal
    curl = (open_ratio - ratio) / max(open_ratio - fist_ratio, 1e-6)
    return float(np.clip(curl, 0.0, 1.0))


def _thumb_opposition_curl(points: np.ndarray, *,
                           open_reach: float = 2.2,
                           fist_reach: float = 1.0) -> float:
    """Thumb opposition (tip moving toward the little-finger MCP).

    The thumb does not just flex -- it sweeps across the palm. Its tip-to-
    pinky-MCP distance collapses during opposition (measured ~2.4 open to
    ~1.0 closed, normalized by palm width), a much stronger and more robust
    signal than the CMC->tip extension ratio when the thumb is partly hidden
    behind the palm in a side view.
    """
    scale = float(np.linalg.norm(points[9, :2] - points[0, :2]))
    if scale < 1e-6:
        raise ValueError("degenerate hand keypoints")
    reach = float(np.linalg.norm(points[4, :2] - points[17, :2])) / scale
    curl = (open_reach - reach) / max(open_reach - fist_reach, 1e-6)
    return float(np.clip(curl, 0.0, 1.0))


def flexions(landmarks, *, min_visibility: float = 0.0,
             open_ratio: float = 2.2, fist_ratio: float = 0.5,
             thumb_open_ratio: float = 1.8,
             thumb_fist_ratio: float = 0.75) -> dict:
    """Return ``{thumb, index, middle, ring, pinky}`` in 0..1 grasp curl.

    Per-finger extension (point-to-point mapping, Li et al. TCSVT 2022) is the
    primary cue; the proximal bend is a secondary cue for partial curls.
    """
    points = np.asarray(landmarks, dtype=np.float32)
    if points.shape != (21, 3) or not np.isfinite(points).all():
        raise ValueError("expected 21 finite (x, y, z) landmarks")
    if min_visibility > 0 and points.shape[1] >= 3:
        if float(np.mean(points[:, 2])) < -min_visibility:
            raise ValueError("hand landmarks are not visible")

    result = {}
    for name, (a, b, c, d) in FINGERS.items():
        proximal_angle = _bend(points[a], points[b], points[c])
        distal_angle = _bend(points[b], points[c], points[d])
        angle_curl = 0.8 * proximal_angle + 0.2 * distal_angle
        # The thumb has only two phalanges and moves largely across the palm;
        # its MCP->tip / MCP->PIP ratio is much smaller than a finger's.
        # Using the finger thresholds made it look permanently half-open and
        # unresponsive. Separate, lower thresholds restore thumb travel.
        if name == "thumb":
            # Opposition dominates; extension ratio is a secondary cue.
            opp = _thumb_opposition_curl(points)
            ext = _extension_curl(points, a, b, d,
                                  open_ratio=thumb_open_ratio,
                                  fist_ratio=thumb_fist_ratio)
            result[name] = float(np.clip(0.7 * opp + 0.3 * ext,
                                         0.0, 1.0))
        else:
            # Static fists fold the fingertips behind the palm, so their
            # position is often mis-detected until the hand is shaken. The
            # PIP joint (b) stays visible outside the palm and is the reliable
            # signal: measured bend 0.845 at fist vs DIP's diluted 0.25.
            # Lead on PIP angle; keep fingertip reach as a secondary cue for
            # the position-oriented target. DIP is dropped entirely -- it is
            # coupled to PIP (theta_DIP ~= 2/3 theta_PIP) and only dilutes.
            ext = _extension_curl(points, a, b, d,
                                  open_ratio=open_ratio, fist_ratio=fist_ratio)
            result[name] = float(np.clip(
                0.6 * proximal_angle + 0.4 * ext, 0.0, 1.0))
    return result


# pose2d (pose card, hands:true) keypoint layout:
#   0..16   COCO body
#   17..37  left hand (21 points, wrist first)
#   38..58  right hand (21 points, wrist first)
# The hand slices share the same joint order as FINGERS above, so the copied
# flexions() works on them after dropping the third coordinate (visibility).
HAND_SLICES = {"left": (17, 38), "right": (38, 59)}


def pose2d_flexions(keypoints, side, *, min_visibility: float = 0.5) -> dict:
    """Compute five 0..1 curls from one person's pose2d keypoints.

    `side` is the operator-configured bound_side; it selects which 21-point
    hand slice to read. Returns {} when that hand is absent or not visible,
    so the caller can leave the hand as-is rather than driving the wrong one.
    """
    lo, hi = HAND_SLICES[str(side).lower()]
    pts = list(keypoints or [])
    if len(pts) < hi:
        return {}
    hand = pts[lo:hi]
    # pose2d third coordinate is visibility, not depth. Drop it and put a
    # finite z placeholder so flexions()' (21,3) contract is satisfied;
    # all geometry uses [:2] anyway.
    xyz = [[float(p[0]), float(p[1]), 0.0] for p in hand
           if len(p) >= 2 and np.isfinite(p[0]) and np.isfinite(p[1])]
    if len(xyz) != 21:
        return {}
    if min_visibility > 0:
        vis = [float(p[2]) for p in hand if len(p) >= 3]
        # pose2d v=0 means the joint was inferred, not observed. A whole hand
        # of v=0 is "hand not in frame": do not drive from it.
        if len(vis) == 21 and float(np.mean(vis)) < min_visibility:
            return {}
    try:
        return flexions(xyz, min_visibility=0.0)
    except (ValueError, ZeroDivisionError, FloatingPointError):
        return {}
