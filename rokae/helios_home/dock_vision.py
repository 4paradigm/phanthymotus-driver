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
                   lateral offset; aligned reference ~ -0.046 m.
  bis            - angle-bisector direction (deg, [0,180)).  aligned ~92.8 deg
                   (deviation from 90 deg = relative heading error).
  inc            - included angle of the two faces (deg), sanity check ~40 deg.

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
# floor / floor guide line that polluted earlier fits; x in rear-near field.
VX_LO, VX_HI = -0.82, -0.44
VZ_LO, VZ_HI = 0.12, 0.50
VY_LO, VY_HI = -0.40, 0.30
MAX_SAMPLE = 3000  # bound work per frame (plain Python)
RANSAC_ITERS = 150
RANSAC_THR = 0.012   # 12 mm inlier threshold
RANSAC_MIN = 12

# On-robot aligned references (12-frame medians).
APEX_Y_REF = -0.046
BISECTOR_REF = 92.8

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


def _ransac_line(pts, iters=RANSAC_ITERS, thr=RANSAC_THR, seed=3):
    """RANSAC + orthogonal least-squares refinement of one guide face."""
    rng = random.Random(seed)
    n = len(pts)
    if n < 8:
        return None
    best = None
    for _ in range(iters):
        idx = rng.sample(range(n), 8)
        m = _eig_main([pts[i] for i in idx])
        if m is None:
            continue
        cx, cy = m["c"]
        nx, ny = m["n"]
        inliers = [p for p in pts
                   if abs((p[0] - cx) * nx + (p[1] - cy) * ny) < thr]
        if len(inliers) < RANSAC_MIN:
            continue
        r = _eig_main(inliers)
        if r is not None and (best is None or r["cnt"] > best["cnt"]):
            best = r
    return best


def compute_features(points):
    """Fit the V guide block; return vertex, bisector and included angle.

    points: iterable of objects/float-triples with .x/.y/.z (SDK PointXYZ).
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
        if VX_LO <= x < VX_HI and VZ_LO <= z < VZ_HI and VY_LO < y < VY_HI:
            roi.append((x, y))

    if len(roi) < 40:
        return {"apex_x": None, "apex_y": None, "bis": None,
                "inc": None, "count": len(roi)}

    ys = sorted(p[1] for p in roi)
    ymid = ys[len(ys) // 2]
    upper = [p for p in roi if p[1] >= ymid]   # +y face
    lower = [p for p in roi if p[1] < ymid]    # -y face
    U = _ransac_line(upper)
    L = _ransac_line(lower)
    if U is None or L is None:
        return {"apex_x": None, "apex_y": None, "bis": None,
                "inc": None, "count": len(roi)}

    ux, uy = U["d"]
    lx, ly = L["d"]
    det = ux * (-ly) - (-lx) * uy
    if abs(det) < 1e-6:
        return {"apex_x": None, "apex_y": None, "bis": None,
                "inc": None, "count": len(roi)}
    cxp, cyp = U["c"]
    cxl, cyl = L["c"]
    dx, dy = cxl - cxp, cyl - cyp
    t = (dx * (-ly) - (-lx) * dy) / det
    ax, ay = cxp + t * ux, cyp + t * uy

    # Bisector direction: sum of the two unit directions (aligned to same sign).
    if ux * lx + uy * ly < 0:
        lx, ly = -lx, -ly
    bx, by = ux + lx, uy + ly
    bl = math.hypot(bx, by)
    bis = math.degrees(math.atan2(by, bx)) % 180.0 if bl > 1e-6 else None
    aU = math.degrees(math.atan2(uy, ux)) % 180.0
    aL = math.degrees(math.atan2(ly, lx)) % 180.0
    inc = abs(aU - aL)
    inc = min(inc, 180.0 - inc)

    return {"apex_x": round(ax, 4), "apex_y": round(ay, 4),
            "bis": round(bis, 2) if bis is not None else None,
            "inc": round(inc, 1), "count": len(roi)}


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
              "count": 0, "ts": 0.0, "frame_ts_ns": None}
    stale_after = 0.6
    prev_write = 0.0
    # 5-frame sliding median: single-frame apex_y jitter is ~5.6mm std / 17mm
    # peak-to-peak, too noisy for the 1cm tolerance. Median cuts it to ~3mm
    # std / 8.5mm p2p and bis to ~0.33deg std, enough for tight tolerances.
    win = []
    win_len = 5

    def _median_or_none(vals):
        good = [v for v in vals if v is not None]
        if not good:
            return None
        s = sorted(good)
        n = len(s)
        return s[n // 2] if n % 2 else (s[n // 2 - 1] + s[n // 2]) / 2.0

    def on_cloud(cloud):
        nonlocal latest
        if getattr(cloud, "location", None) != -2:
            return
        try:
            feats = compute_features(getattr(cloud, "points", ()) or ())
        except Exception:
            return
        frame_ts_ns = _jsonable_ns(getattr(cloud, "timestamp_ns", None))
        win.append((feats.get("apex_x"), feats.get("apex_y"), feats.get("bis")))
        if len(win) > win_len:
            win.pop(0)
        if feats.get("apex_y") is not None:
            latest = {
                "apex_x": _median_or_none([w[0] for w in win]),
                "apex_y": _median_or_none([w[1] for w in win]),
                "bis": _median_or_none([w[2] for w in win]),
                "inc": feats.get("inc"),
                "count": feats.get("count", 0),
                "ts": time.monotonic(),
                "frame_ts_ns": frame_ts_ns,
            }

    point_cloud.point_cloud_pub(on_cloud)

    # Emit at ~20 Hz regardless of callback rate; mark stale if no frames.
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
