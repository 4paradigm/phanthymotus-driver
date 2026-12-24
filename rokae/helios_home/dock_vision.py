"""Standalone rear-dock perception process.

This process subscribes to the VMR rear depth-camera point cloud (location -2)
in its OWN process, so the high-rate C++ callback never competes for the GIL
with the main worker's RPC/socket threads (that contention made every snapshot
time out when the subscription lived in the worker).

It fits the charger's V-shaped guide block from the point cloud following the
literature method (Zhu 2021 IEEE Access: split-merge + least-squares line fit +
angle bisector; arXiv:2611.24191: RANSAC + orthogonal least squares; patent
CN115480256A: cluster -> RANSAC two lines -> intersection).  Unlike a global
PCA axis (which drifts with point distribution and caused violent yaw), the
two guide faces are fitted separately and their intersection + bisector give a
geometric, distribution-independent pose reference.

Features written atomically to a JSON file for the worker:

  apex_x, apex_y - V guide-block vertex in base frame (m).  apex_y tracks
                   lateral offset; aligned reference ~ -0.046 m.  apex_x is a
                   measured range to the block (used as a distance governor).
  bis            - angle-bisector direction (deg, [0,180)).  aligned ~92.8 deg
                   (deviation from 90 deg = relative heading error).
  inc            - acute angle between the two face lines (deg), ~40 deg.
  stable         - True only when >=3 of the last 5 frames passed the V
                   geometry checks AND agree (apex_y / bis spread small).  The
                   worker never steers on non-stable output.

Recognition is gated, not best-effort: sequential RANSAC extracts several
lines (faces, wall behind the dock, clutter) and only a pair forming a
plausible V is accepted -- included angle near INC_REF, both faces reaching
the vertex, minimum face length, low residual, V axis along travel.

On-robot 12-frame validation: apex_y jitter <1.6 cm, bis <1.8 deg, fit RMS
~6 mm.  Deliberately numpy-free: the SDK python has NO numpy.
"""

from __future__ import annotations

import json
import math
import os
import random
import sys
import time


# ROI for the vertical V guide faces (metres, base frame).  z>0.12 excludes the
# floor / floor guide line that polluted earlier fits.  The window covers a
# dock moved by hand up to ~0.35 m sideways / 0.3 m along the axis / 10 deg
# from where the base stops (seated apex ~0.74 m behind the base origin, the
# block is 0.55 m wide): the old -0.40..0.30 m lateral window clipped one face
# at 0.2 m and lost the block entirely at 0.3 m.  Walls and clutter in the
# wider window are rejected by the V-geometry checks, not by the ROI
# (replayed on the 183 recorded frames: same fits, no detections with the
# block cut out).  Override per robot with
# HELIOS_DOCK_ROI="x_lo,x_hi,y_lo,y_hi,z_lo,z_hi".
VX_LO, VX_HI = -1.65, -0.40
VZ_LO, VZ_HI = 0.12, 0.50
VY_LO, VY_HI = -0.75, 0.70
MAX_SAMPLE = 12000  # bound per-frame point scan (plain Python); ROI cut comes next
MAX_ROI = 900      # bound RANSAC cost after ROI filtering
RANSAC_ITERS = 120
RANSAC_THR = 0.012   # 12 mm inlier threshold
RANSAC_MIN = 12
MAX_LINES = 4        # sequential RANSAC: V faces + wall/clutter candidates

# V-geometry acceptance.  ``inc`` is the ACUTE angle between the two face
# lines (on-robot ~40 deg; the physical opening is its 140 deg supplement).
INC_REF = 40.0
INC_TOL = 12.0
MAX_APEX_GAP = 0.08    # a face must reach within 8 cm of the fitted vertex
MIN_FACE_SPAN = 0.06   # each face must be at least 6 cm long
MAX_FACE_LEN = 0.40    # measured face is 0.292 m; ignore line points farther out
MAX_FACE_RMS = 0.010   # orthogonal fit residual per face (m)
MIN_OPENING_X = 0.5    # V must open toward the base (+x), cos of max tilt

# Temporal acceptance: a feature is "stable" (usable for control) only when
# enough recent frames are valid and they agree with each other.
WIN_LEN = 5
MIN_VALID_IN_WIN = 3
# Agreement is judged by the median absolute deviation, NOT max-min: while the
# base strafes/turns the true apex moves 1-3 cm across a 5-frame window, and a
# max-min gate (first on-robot run: 15 mm) rejected every frame during motion,
# so the dock fell back to a blind straight reverse.  MAD tolerates that drift
# and single outliers but still rejects windows that genuinely disagree.
MAX_APEX_Y_MAD = 0.008
MAX_BIS_MAD = 1.0

# On-robot aligned references (seated, 25-frame medians, 2026-12-23).
APEX_Y_REF = -0.0388
BISECTOR_REF = 92.1

# SDK delivery backlog.  The VMR SDK converts every cloud of all four depth
# cameras (~19k points each, 15 Hz) into Python objects BEFORE the callback
# runs and delivers only ~18 clouds/s in total (~4.5/s for the rear camera,
# measured on the robot with an empty callback), so a per-process queue grows
# ~0.55 s per second no matter what the callback does.  A fresh subscription
# starts with an empty queue, so the process exits (code RESTART_EXIT) once the
# queue delay passes RESTART_LAG_S and the client respawns it at once.  Old
# frames are still correct for the dock (static in the map frame): the worker
# pairs each detection with the localization pose of its SDK capture stamp.
RESTART_LAG_S = 2.0
RESTART_MIN_AGE_S = 3.0
RESTART_EXIT = 75
STALL_RESTART_S = 4.0


class FrameClock:
    """Map SDK capture stamps to this host's monotonic clock.

    The SDK stamps frames with the VMR host clock, which is offset from the
    container clock by an unknown constant (~17 s on the robot), so the lag
    cannot be read off ``time.time() - stamp``.  The smallest observed
    ``arrival_mono - stamp`` over a sliding window is the transport latency
    plus that offset; a frame's backlog is how far it exceeds that floor.
    The window lets the floor follow a clock step instead of sticking to a
    stale minimum forever.
    """

    def __init__(self, window=150):
        self.window = int(window)
        self.offsets = []
        self.floor = None

    def lag(self, stamp_ns, arrival_mono):
        """Seconds this frame waited in the SDK queue (>= 0), or None."""
        if not stamp_ns:
            return None
        off = arrival_mono - stamp_ns / 1e9
        self.offsets.append(off)
        if len(self.offsets) > self.window:
            self.offsets.pop(0)
            self.floor = min(self.offsets)
        elif self.floor is None or off < self.floor:
            self.floor = off
        return max(0.0, off - self.floor)

# Where the worker reads the latest features.
DEFAULT_STATE_PATH = "/tmp/helios-dock-vision.json"


def _eig_main(pts):
    """Principal direction of a 2D point set via the 2x2 covariance."""
    n = len(pts)
    if n < 6:
        return None
    mx = sum(a for a, b in pts) / n
    my = sum(b for a, b in pts) / n
    sxx = sum((a - mx) ** 2 for a, b in pts) / n
    syy = sum((b - my) ** 2 for a, b in pts) / n
    sxy = sum((a - mx) * (b - my) for a, b in pts) / n
    tr = sxx + syy
    disc = math.sqrt(max(0.0, (sxx - syy) ** 2 + 4.0 * sxy * sxy))
    lam = 0.5 * (tr + disc)
    if abs(sxy) > 1e-12:
        dx, dy = lam - syy, sxy
    elif sxx >= syy:
        dx, dy = 1.0, 0.0
    else:
        dx, dy = 0.0, 1.0
    nn = math.hypot(dx, dy)
    if nn < 1e-12:
        return None
    dx, dy = dx / nn, dy / nn
    nx, ny = -dy, dx
    rms = math.sqrt(sum(((a - mx) * nx + (b - my) * ny) ** 2
                        for a, b in pts) / n)
    return {"c": (mx, my), "d": (dx, dy), "n": (nx, ny),
            "rms": rms, "cnt": n}


def _fit_from(inliers):
    r = _eig_main(inliers)
    if r is not None:
        r["pts"] = inliers
    return r


def _ransac_line(pts, iters=RANSAC_ITERS, thr=RANSAC_THR, seed=3):
    """RANSAC (2-point hypotheses) + orthogonal least-squares refinement.

    Returns the refined line with its inlier list under ``pts``.
    """
    rng = random.Random(seed)
    n = len(pts)
    if n < RANSAC_MIN:
        return None
    best_inl = None
    for _ in range(iters):
        i, j = rng.sample(range(n), 2)
        (x1, y1), (x2, y2) = pts[i], pts[j]
        dx, dy = x2 - x1, y2 - y1
        ln = math.hypot(dx, dy)
        if ln < 0.02:          # too close: direction is noise
            continue
        nx, ny = -dy / ln, dx / ln
        inl = [p for p in pts if abs((p[0] - x1) * nx + (p[1] - y1) * ny) < thr]
        if len(inl) >= RANSAC_MIN and (best_inl is None or len(inl) > len(best_inl)):
            best_inl = inl
    if best_inl is None:
        return None
    # One refit + re-collect pass so the inlier set matches the LS line.
    r = _eig_main(best_inl)
    if r is None:
        return None
    cx, cy = r["c"]
    nx, ny = r["n"]
    inl = [p for p in pts if abs((p[0] - cx) * nx + (p[1] - cy) * ny) < thr]
    if len(inl) < RANSAC_MIN:
        return None
    return _fit_from(inl)


def _find_lines(pts, max_lines=MAX_LINES):
    """Sequential RANSAC: peel off up to ``max_lines`` dominant lines."""
    lines = []
    rest = list(pts)
    for k in range(max_lines):
        if len(rest) < RANSAC_MIN:
            break
        line = _ransac_line(rest, seed=3 + k)
        if line is None:
            break
        lines.append(line)
        used = set(line["pts"])
        rest = [p for p in rest if p not in used]
    return lines


def _intersect(a, b):
    ux, uy = a["d"]
    lx, ly = b["d"]
    det = ux * (-ly) - (-lx) * uy
    if abs(det) < 1e-6:
        return None
    cxp, cyp = a["c"]
    cxl, cyl = b["c"]
    dx, dy = cxl - cxp, cyl - cyp
    t = (dx * (-ly) - (-lx) * dy) / det
    return cxp + t * ux, cyp + t * uy


def _ray(line, apex):
    """Face as a ray from the apex: unit direction into its points.

    Returns (direction, near, far, behind) where near/far are robust (5th /
    95th percentile) distances of the face points from the apex along the ray
    and ``behind`` is the fraction of points on the far side of the apex
    (stray clutter on the line's extension, or a crossing X/T junction).
    """
    dx, dy = line["d"]
    ax, ay = apex
    ts = [(p[0] - ax) * dx + (p[1] - ay) * dy for p in line["pts"]]
    if sum(ts) < 0:
        dx, dy = -dx, -dy
        ts = [-t for t in ts]
    ts.sort()
    n = len(ts)
    behind = sum(1 for t in ts if t < -MAX_APEX_GAP) / float(n)
    front = [t for t in ts if t >= -MAX_APEX_GAP] or ts
    m = len(front)
    return (dx, dy), front[int(0.05 * (m - 1))], front[int(0.95 * (m - 1))], behind


def _clip_face(line, apex):
    """Keep only the part of ``line`` that can be a guide face from ``apex``.

    A guide face runs from the vertex TOWARD the base (+x in the base frame;
    the V opens toward the robot) for at most ``MAX_FACE_LEN``.  Sequential
    RANSAC lines are unbounded, so a face whose extension happens to be
    colinear with a panel or wall elsewhere in the (wide) ROI collects those
    far points too and used to be rejected as an X/T junction.  Points beyond
    the face length on either side are dropped and the face is refitted; a
    genuine crossing at the vertex still shows up as points just behind it.
    """
    dx, dy = line["d"]
    if dx < 0:
        dx, dy = -dx, -dy
    ax, ay = apex
    near = [p for p in line["pts"]
            if -MAX_FACE_LEN <= (p[0] - ax) * dx + (p[1] - ay) * dy <= MAX_FACE_LEN]
    if len(near) == len(line["pts"]):
        return line
    if len(near) < RANSAC_MIN:
        return None
    return _fit_from(near)


def _evaluate_pair(a, b, inc_ref=INC_REF, inc_tol=INC_TOL):
    """Score a line pair as the V guide block; None if geometry is implausible."""
    apex = _intersect(a, b)
    if apex is None:
        return None
    a, b = _clip_face(a, apex), _clip_face(b, apex)
    if a is None or b is None:
        return None
    apex = _intersect(a, b)
    if apex is None:
        return None
    ux, uy = a["d"]
    lx, ly = b["d"]
    aU = math.degrees(math.atan2(uy, ux)) % 180.0
    aL = math.degrees(math.atan2(ly, lx)) % 180.0
    inc = abs(aU - aL)
    inc = min(inc, 180.0 - inc)
    if abs(inc - inc_ref) > inc_tol:
        return None
    if a["rms"] > MAX_FACE_RMS or b["rms"] > MAX_FACE_RMS:
        return None
    (rax, ray), amin, amax, aback = _ray(a, apex)
    (rbx, rby), bmin, bmax, bback = _ray(b, apex)
    # Each face must actually reach the vertex (not an extrapolated crossing
    # of two unrelated lines) and be long enough to be a guide face.
    if amin > MAX_APEX_GAP or bmin > MAX_APEX_GAP:
        return None
    if aback > 0.2 or bback > 0.2:
        return None   # line continues through the apex: X/T junction, not a V
    if amax - max(amin, 0.0) < MIN_FACE_SPAN or bmax - max(bmin, 0.0) < MIN_FACE_SPAN:
        return None
    # The V axis must lie roughly along the travel (x) axis, either way round.
    ox, oy = rax + rbx, ray + rby
    ol = math.hypot(ox, oy)
    if ol < 1e-6 or abs(ox) / ol < MIN_OPENING_X:
        return None
    # Bisector in the historical convention (lines aligned to the same sign),
    # so the on-robot reference bis ~92.8 deg keeps its meaning.
    if ux * lx + uy * ly < 0:
        lx, ly = -lx, -ly
    bx, by = ux + lx, uy + ly
    if math.hypot(bx, by) < 1e-6:
        return None
    bis = math.degrees(math.atan2(by, bx)) % 180.0
    return {"apex": apex, "bis": bis, "inc": inc,
            "score": a["cnt"] + b["cnt"],
            "rms": max(a["rms"], b["rms"]),
            "n": (a["cnt"], b["cnt"])}


def _refine_pair(a, b, pts, apex, iters=2, apex_clear=0.025, thr=RANSAC_THR):
    """Re-split points between the two faces and refit both.

    Sequential RANSAC lets the first line swallow the other face's points near
    the vertex (they are within the inlier band there), which biases the
    vertex by several mm.  Assign each point to the nearer line, ignore the
    ambiguous zone around the vertex, refit, and repeat.
    """
    for _ in range(iters):
        sa, sb = [], []
        (acx, acy), (anx, any_) = a["c"], a["n"]
        (bcx, bcy), (bnx, bny) = b["c"], b["n"]
        ax0, ay0 = apex
        for p in pts:
            if math.hypot(p[0] - ax0, p[1] - ay0) < apex_clear:
                continue
            da = abs((p[0] - acx) * anx + (p[1] - acy) * any_)
            db = abs((p[0] - bcx) * bnx + (p[1] - bcy) * bny)
            if da < thr and da <= db:
                sa.append(p)
            elif db < thr and db < da:
                sb.append(p)
        if len(sa) < RANSAC_MIN or len(sb) < RANSAC_MIN:
            return a, b
        na, nb = _fit_from(sa), _fit_from(sb)
        if na is None or nb is None:
            return a, b
        a, b = na, nb
        new_apex = _intersect(a, b)
        if new_apex is None:
            return a, b
        apex = new_apex
    return a, b


def _empty(count, reason):
    return {"apex_x": None, "apex_y": None, "bis": None, "inc": None,
            "count": count, "valid": False, "reject": reason}


def compute_features(points):
    """Fit the V guide block; return vertex, bisector and included angle.

    points: iterable of objects/float-triples with .x/.y/.z (SDK PointXYZ).

    Robust to walls/clutter in the ROI: several lines are extracted with
    sequential RANSAC and only a pair that forms a plausible V (included
    angle, faces meeting at the vertex, enough length, low residual, axis
    along travel) is accepted.  Otherwise ``valid`` is False with a reason.
    """
    total = len(points) if hasattr(points, "__len__") else 0
    step = 1
    if total > MAX_SAMPLE:
        step = total // MAX_SAMPLE + 1

    roi = []
    idx = 0
    for p in points:
        if idx % step:
            idx += 1
            continue
        idx += 1
        try:
            x, y, z = float(p.x), float(p.y), float(p.z)
        except (AttributeError, TypeError, ValueError):
            try:
                x, y, z = float(p[0]), float(p[1]), float(p[2])
            except Exception:
                continue
        if not (math.isfinite(x) and math.isfinite(y) and math.isfinite(z)):
            continue
        if VX_LO <= x < VX_HI and VZ_LO <= z < VZ_HI and VY_LO < y < VY_HI:
            roi.append((x, y))

    if len(roi) < 40:
        return _empty(len(roi), "too_few_points")
    if len(roi) > MAX_ROI:
        stride = len(roi) // MAX_ROI + 1
        roi = roi[::stride]
    # Identical (x, y) duplicates would make the set-based peel ambiguous.
    roi = list(dict.fromkeys(roi))

    lines = _find_lines(roi)
    if len(lines) < 2:
        return _empty(len(roi), "no_line_pair")
    best = None
    for i in range(len(lines)):
        for j in range(i + 1, len(lines)):
            cand = _evaluate_pair(lines[i], lines[j])
            if cand is not None and (best is None or cand["score"] > best["score"]):
                best = cand
                best["pair"] = (lines[i], lines[j])
    if best is not None:
        a, b = _refine_pair(best["pair"][0], best["pair"][1], roi, best["apex"])
        refined = _evaluate_pair(a, b)
        if refined is not None:
            best = refined
    if best is None:
        return _empty(len(roi), "no_v_shape")
    ax, ay = best["apex"]
    if not (VX_LO - 0.1 <= ax <= VX_HI + 0.1 and VY_LO - 0.1 <= ay <= VY_HI + 0.1):
        return _empty(len(roi), "apex_out_of_roi")
    return {"apex_x": round(ax, 4), "apex_y": round(ay, 4),
            "bis": round(best["bis"], 2), "inc": round(best["inc"], 1),
            "rms": round(best["rms"], 4), "faces": list(best["n"]),
            "count": len(roi), "valid": True}


def _median(vals):
    good = sorted(v for v in vals if v is not None)
    if not good:
        return None
    n = len(good)
    return good[n // 2] if n % 2 else (good[n // 2 - 1] + good[n // 2]) / 2.0


class FeatureFilter:
    """Sliding-window median with an explicit stability verdict.

    Only frames that passed the geometric checks enter the window.  The
    output is ``stable`` when at least ``min_valid`` of the last ``win_len``
    frames were valid and their apex_y / bisector spread is small, i.e. the
    detections agree.  The controller acts only on stable output.
    """

    def __init__(self, win_len=WIN_LEN, min_valid=MIN_VALID_IN_WIN,
                 max_y_mad=MAX_APEX_Y_MAD, max_bis_mad=MAX_BIS_MAD):
        self.win_len = int(win_len)
        self.min_valid = int(min_valid)
        self.max_y_mad = float(max_y_mad)
        self.max_bis_mad = float(max_bis_mad)
        self.win = []   # (valid, apex_x, apex_y, bis)

    def update(self, feats):
        valid = bool(feats.get("valid", feats.get("apex_y") is not None))
        if valid:
            self.win.append((True, feats["apex_x"], feats["apex_y"], feats["bis"]))
        else:
            self.win.append((False, None, None, None))
        if len(self.win) > self.win_len:
            self.win.pop(0)
        good = [w for w in self.win if w[0]]
        if not good:
            return {"apex_x": None, "apex_y": None, "bis": None,
                    "valid_frames": 0, "stable": False,
                    "reject": feats.get("reject")}
        ys = [w[2] for w in good]
        bs = [w[3] for w in good]
        my, mb = _median(ys), _median(bs)
        y_mad = _median([abs(v - my) for v in ys])
        b_mad = _median([abs(v - mb) for v in bs])
        stable = (len(good) >= self.min_valid
                  and y_mad <= self.max_y_mad
                  and b_mad <= self.max_bis_mad)
        return {"apex_x": _median([w[1] for w in good]),
                "apex_y": my,
                "bis": mb,
                "valid_frames": len(good),
                "y_spread": round(max(ys) - min(ys), 4),
                "bis_spread": round(max(bs) - min(bs), 2),
                "y_mad": round(y_mad, 4),
                "bis_mad": round(b_mad, 2),
                "stable": bool(stable),
                "reject": None if valid else feats.get("reject")}


def _apply_roi_env():
    """Per-robot ROI override: HELIOS_DOCK_ROI=x_lo,x_hi,y_lo,y_hi,z_lo,z_hi."""
    global VX_LO, VX_HI, VY_LO, VY_HI, VZ_LO, VZ_HI
    raw = os.environ.get("HELIOS_DOCK_ROI", "").strip()
    if not raw:
        return
    try:
        vals = [float(v) for v in raw.split(",")]
    except ValueError:
        return
    if len(vals) == 6 and vals[0] < vals[1] and vals[2] < vals[3] and vals[4] < vals[5]:
        VX_LO, VX_HI, VY_LO, VY_HI, VZ_LO, VZ_HI = vals


def _atomic_write(path, payload):
    tmp = path + ".tmp"
    with open(tmp, "w") as fh:
        json.dump(payload, fh)
        fh.flush()
        os.fsync(fh.fileno())
    os.replace(tmp, path)


def main():
    # Install the atomic, control-char-safe line writer before importing the
    # vendor SDK: stderr is inherited by the container, so SDK diagnostics /
    # tracebacks must not interleave torn records with the main process.
    from common import logsafe
    logsafe.install()

    state_path = sys.argv[1] if len(sys.argv) > 1 else DEFAULT_STATE_PATH
    _apply_roi_env()
    host = os.environ.get("VMR_HOST", "192.168.0.100")
    port = int(os.environ.get("VMR_PORT", "9003"))

    import py_client_common as rpc
    cfg = rpc.ClientConfig()
    cfg.ip = host
    cfg.port = port
    cfg.connect_timeout_ms = 3000
    cfg.call_timeout_ms = 3000
    # The driver can start before the VMR device streams are ready (seen on
    # real robot right after container restart).  Retry init until it works;
    # never give up on a transient failure.
    def _client_ready():
        try:
            return bool(rpc.init_client(cfg))
        except Exception:
            return False

    while not _client_ready():
        _atomic_write(state_path, {"error": "VMR client init failed, retrying",
                                   "ts": time.time()})
        time.sleep(1.0)

    import point_cloud

    def _device_ready():
        try:
            return bool(getattr(point_cloud, "has_point_cloud_dev", lambda: True)())
        except Exception:
            # SDK can raise IndexError("timeout or deferred") when the stream
            # is in flux; treat as not-ready rather than crashing the process.
            return False

    # Likewise wait for the point-cloud device to come up.
    while not _device_ready():
        _atomic_write(state_path, {"error": "no point cloud device, retrying",
                                   "ts": time.time()})
        time.sleep(1.0)

    latest = {"apex_x": None, "apex_y": None, "bis": None, "inc": None,
              "count": 0, "ts": 0.0, "frame_ts_ns": None, "stable": False}
    stale_after = 0.6
    prev_write = 0.0
    # Geometry-validated frames only, 5-frame median + agreement check.
    # Single-frame apex_y jitter was ~5.6mm std / 17mm p2p; the median cuts it
    # to ~3mm std, and the spread check refuses to steer on disagreeing frames.
    filt = FeatureFilter()
    # Raw per-frame validated detections with capture time (CLOCK_MONOTONIC,
    # shared by all processes on the host).  The worker fuses them in the map
    # frame with the localization pose of the same instant (dock_track).
    dets = []
    clock = FrameClock()
    stats = {"fitted": 0, "lag_s": None, "restart": False}
    started = time.monotonic()

    def on_cloud(cloud):
        nonlocal latest
        if getattr(cloud, "location", None) != -2:
            return
        # Stamp the frame BEFORE fitting (plain-Python fit takes tens of ms;
        # stamping after it would misplace a moving base by ~1 cm).
        entry_mono = time.monotonic()
        frame_ts_ns = _jsonable_ns(getattr(cloud, "timestamp_ns", None))
        lag = clock.lag(frame_ts_ns, entry_mono)
        captured = entry_mono - (lag or 0.0)
        stats["lag_s"] = None if lag is None else round(lag, 3)
        if lag is not None and lag > RESTART_LAG_S and \
                entry_mono - started >= RESTART_MIN_AGE_S:
            stats["restart"] = True
        try:
            feats = compute_features(getattr(cloud, "points", ()) or ())
        except Exception:
            return
        stats["fitted"] += 1
        if feats.get("valid"):
            det = {"t": round(captured, 4), "rx": round(entry_mono, 4),
                   "ax": feats["apex_x"],
                   "ay": feats["apex_y"], "bis": feats["bis"],
                   "rms": feats.get("rms")}
            if frame_ts_ns:
                # SDK capture stamp: the worker interpolates the localization
                # pose on the SAME clock (pose stamps), immune to queue lag.
                det["ns"] = frame_ts_ns
            dets.append(det)
            if len(dets) > 12:
                dets.pop(0)
        out = filt.update(feats)
        out.update({
            "inc": feats.get("inc"),
            "rms": feats.get("rms"),
            "frame_valid": bool(feats.get("valid")),
            "count": feats.get("count", 0),
            "ts": time.monotonic(),
            "frame_ts_ns": frame_ts_ns,
            "lag_s": stats["lag_s"],
            "fitted": stats["fitted"],
            "dets": list(dets),
        })
        latest = out

    point_cloud.point_cloud_pub(on_cloud)

    # Emit at ~20 Hz regardless of callback rate; mark stale if no frames.
    # Exit for a fresh subscription when the SDK queue delay grows too long.
    # If the stream silently stops, ``stale`` tells the worker to fall back to
    # straight reverse.  We do NOT re-subscribe here: repeated pub() calls can
    # stack callbacks, and the SDK callback itself is what delivers frames.
    while True:
        now = time.monotonic()
        out = dict(latest)
        if latest["ts"] and (now - latest["ts"]) > stale_after:
            out["stale"] = True
        else:
            out["stale"] = not bool(latest["ts"])
        if latest["ts"] and now - latest["ts"] > STALL_RESTART_S:
            # The SDK stopped delivering clouds to this subscription (seen on
            # the robot: state frozen for 35 s while another SDK client ran);
            # a fresh process re-subscribes.
            stats["restart"] = True
        if stats["restart"]:
            # Queue delay too long: hand the last detections over and exit;
            # the client respawns a fresh subscription with an empty queue.
            out["stale"] = True
            out["restarting"] = True
            _atomic_write(state_path, out)
            os._exit(RESTART_EXIT)
        if now - prev_write >= 0.05:
            _atomic_write(state_path, out)
            prev_write = now
        time.sleep(0.02)


def _jsonable_ns(value):
    try:
        return int(value)
    except (TypeError, ValueError):
        return None


if __name__ == "__main__":
    sys.exit(main())
