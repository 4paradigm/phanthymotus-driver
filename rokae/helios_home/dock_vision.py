"""Standalone rear-dock perception process.

This process subscribes to the VMR rear depth-camera point cloud (location -2)
in its OWN process, so the high-rate C++ callback never competes for the GIL
with the main worker's RPC/socket threads (that contention made every snapshot
time out when the subscription lived in the worker).

It computes two cheap, on-robot-validated features of the charger/V-block and
writes them atomically to a JSON file that the worker reads on demand:

  y_median   - median lateral coordinate of the low rear-corridor points.
               Aligned reference ~ -0.068 m (sensor mount offset).
  main_angle - principal axis angle (deg) of those points in the base XY plane.
               Aligned reference ~ 90.3 deg (charger face parallel to tail).

Both features were verified frame-stable (<1 cm / <0.5 deg) and responsive:
moving the post 4 cm left shifted y_median by +4.1 cm; turning the base shifted
main_angle by +13 deg.

Deliberately dependency-light: the SDK python has NO numpy, so everything is
plain Python over a bounded sample of the frame.
"""

from __future__ import annotations

import json
import math
import os
import sys
import time


# Two calibrated windows (metres, base frame). On-robot data showed:
#   - a NARROW window gives a y-median that tracks LATERAL translation
#     (post moved 4.2 cm left -> y_median -0.071 -> -0.029), but barely
#     responds to rotation.
#   - a WIDE window gives a principal-axis angle that tracks ROTATION
#     (base turned right -> angle 90.2 -> 102.1 deg), robust to translation.
# The two features are thus complementary.
NARROW = (-0.9, -0.5, -0.1, 0.5, 1.6)   # x_lo, x_hi, z_lo, z_hi, |y|_max
WIDE = (-1.2, -0.5, 0.0, 0.6, 0.8)
MAX_SAMPLE = 3000  # bound work per frame (plain Python)

# On-robot aligned references.
Y_REF = -0.071
ANGLE_REF = 90.2

# Where the worker reads the latest features.
DEFAULT_STATE_PATH = "/tmp/helios-dock-vision.json"


def _median(values):
    if not values:
        return None
    s = sorted(values)
    n = len(s)
    mid = n // 2
    return float(s[mid] if n % 2 else (s[mid - 1] + s[mid]) / 2.0)


def _principal_angle(xy):
    """Principal-axis angle (deg, [0,180)) of (x,y) points."""
    n = len(xy)
    if n < 8:
        return None
    mx = sum(a for a, _ in xy) / n
    my = sum(b for _, b in xy) / n
    sxx = sum((a - mx) ** 2 for a, _ in xy) / n
    syy = sum((b - my) ** 2 for _, b in xy) / n
    sxy = sum((a - mx) * (b - my) for a, b in xy) / n
    # Eigenvector for the LARGEST eigenvalue of the 2x2 covariance.
    tr = sxx + syy
    disc = math.sqrt(max(0.0, (sxx - syy) ** 2 + 4.0 * sxy * sxy))
    lam_max = 0.5 * (tr + disc)
    if abs(sxy) > 1e-12:
        vx, vy = lam_max - syy, sxy
    elif sxx >= syy:
        vx, vy = 1.0, 0.0
    else:
        vx, vy = 0.0, 1.0
    angle = math.degrees(math.atan2(vy, vx)) % 180.0
    return angle


def compute_features(points):
    """Return {'y_median', 'main_angle', 'count'} from a rear point cloud.

    points: iterable of objects/float-triples with .x/.y/.z (SDK PointXYZ).
    Uses a bounded stride sample to stay cheap in plain Python.

    y_median  comes from the NARROW window (tracks lateral translation).
    main_angle comes from the WIDE window (tracks rotation).
    """
    step = 1
    total = len(points) if hasattr(points, "__len__") else 0
    if total > MAX_SAMPLE:
        step = total // MAX_SAMPLE + 1

    narrow_ys = []
    wide_xy = []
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

        nx0, nx1, nz0, nz1, ny = NARROW
        if nx0 <= x < nx1 and nz0 <= z < nz1 and abs(y) <= ny:
            narrow_ys.append(y)

        wx0, wx1, wz0, wz1, wy = WIDE
        if wx0 <= x < wx1 and wz0 <= z < wz1 and abs(y) <= wy:
            wide_xy.append((x, y))

    return {
        "y_median": _median(narrow_ys),
        "main_angle": _principal_angle(wide_xy),
        "count": len(wide_xy),
    }


def _atomic_write(path, payload):
    tmp = path + ".tmp"
    with open(tmp, "w") as fh:
        json.dump(payload, fh)
        fh.flush()
        os.fsync(fh.fileno())
    os.replace(tmp, path)


def main():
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

    latest = {"y_median": None, "main_angle": None, "count": 0,
              "ts": 0.0, "frame_ts_ns": None}
    stale_after = 0.6
    prev_write = 0.0

    def on_cloud(cloud):
        nonlocal latest
        if getattr(cloud, "location", None) != -2:
            return
        try:
            feats = compute_features(getattr(cloud, "points", ()) or ())
        except Exception:
            return
        feats["ts"] = time.monotonic()
        feats["frame_ts_ns"] = _jsonable_ns(getattr(cloud, "timestamp_ns", None))
        latest = feats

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
