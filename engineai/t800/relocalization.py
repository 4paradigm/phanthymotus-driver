"""Gravity-aligned Odin2 clouds: global planar map <- odom registration."""

import math
import multiprocessing
import threading
import time

import numpy as np


# Count occupied height bins, not returns: a densely sampled floor and
# ceiling still only support two thin layers in the same XY column.
_MIN_HEIGHT_BINS = 18


def read_pcd(path, *, cancelled=None, deadline=math.inf, max_points=None):
    """Validate all XYZ rows, retaining only a strided sample for the viewer."""
    _check_budget(cancelled, deadline)
    with open(path, "rb") as f:
        header = {}
        for _ in range(64):
            parts = f.readline(4096).decode("ascii").split()
            if parts:
                header[parts[0]] = parts[1:]
                if parts[0] == "DATA":
                    break
        if (header.get("FIELDS") != ["x", "y", "z"] or
                header.get("SIZE") != ["4"] * 3 or header.get("TYPE") != ["F"] * 3 or
                header.get("COUNT", ["1"] * 3) != ["1"] * 3):
            raise ValueError("expected T800 float32 XYZ PCD")
        count = int(header["POINTS"][0])
        if not 0 < count <= 5_000_000:
            raise ValueError("invalid PCD point count")
        encoding = header.get("DATA")
        if encoding not in (["ascii"], ["binary"]):
            raise ValueError("unsupported PCD encoding")
        step = max(1, math.ceil(count / max_points)) if max_points else 1
        points = np.empty((math.ceil(count / step), 3), dtype=np.float32)
        # Bound temporary storage and check for cancellation between reads.
        batch = 65536
        for start in range(0, count, batch):
            _check_budget(cancelled, deadline)
            size = min(count - start, batch)
            if encoding == ["ascii"]:
                rows = np.loadtxt(f, dtype=np.float32, ndmin=2, max_rows=size)
            else:
                rows = np.fromfile(f, dtype="<f4", count=size * 3).reshape(-1, 3)
            if rows.shape != (size, 3) or not np.isfinite(rows).all():
                raise ValueError("incomplete or non-finite PCD")
            offset = (-start) % step
            selected = rows[offset::step]
            index = (start + offset) // step
            points[index:index + len(selected)] = selected
        if encoding == ["ascii"] and any(line.split(b"#", 1)[0].strip() for line in f):
            raise ValueError("extra PCD rows")
        _check_budget(cancelled, deadline)
    return points


def map_pose(pose, transform):
    """Compose the planar correction with the full odometry orientation."""
    x, y, angle = transform
    c, s = math.cos(angle), math.sin(angle)
    a, b = math.cos(angle / 2), math.sin(angle / 2)
    yaw = pose["yaw"] + angle
    return dict(pose, x=x + c * pose["x"] - s * pose["y"],
                y=y + s * pose["x"] + c * pose["y"],
                yaw=math.atan2(math.sin(yaw), math.cos(yaw)),
                qx=a * pose["qx"] - b * pose["qy"], qy=b * pose["qx"] + a * pose["qy"],
                qz=a * pose["qz"] + b * pose["qw"], qw=a * pose["qw"] - b * pose["qz"])


def _has_structure(xy):
    return len(xy) >= 50 and np.linalg.eigvalsh(np.cov(xy.T))[0] >= .04


def _wall_features(points):
    """Project columns with sustained vertical support, weighting each height once."""
    if len(points) < 50 or not np.isfinite(points).all():
        raise ValueError("insufficient valid points")
    if np.ptp(points[:, :2], axis=0).max() > 150:
        raise ValueError("map extent exceeds 150 m")
    if len(points) < 50 * _MIN_HEIGHT_BINS:
        return None

    # Pack one axis at a time to avoid two full XYZ copies on the robot.
    key = np.zeros(len(points), dtype=np.int64)
    for axis, step in enumerate((.08, .08, .10)):
        bins = np.floor(points[:, axis].astype(float) / step)
        bins -= bins.min()
        if bins.max() > 2000:
            return None
        levels = int(bins.max()) + 1
        key *= levels
        key += bins.astype(np.int64)
    del bins
    voxels, indices = np.unique(key, return_index=True)
    _, starts, counts = np.unique(voxels // levels, return_index=True, return_counts=True)
    keep = counts >= _MIN_HEIGHT_BINS
    if keep.sum() < 50:
        return None
    sums = np.add.reduceat(points[indices, :2], starts, axis=0, dtype=float)
    xy = sums[keep] / counts[keep, None]
    return xy if _has_structure(xy) else None


def _registration_inputs(points, scan, verification, cancelled, deadline):
    # Select one representation for all three clouds BEFORE the global search.
    # Never retry an ambiguous fit with weaker acceptance criteria.
    _check_budget(cancelled, deadline)
    clouds = (points, scan, verification)
    walls = []
    for cloud in reversed(clouds):
        xy = _wall_features(cloud)
        _check_budget(cancelled, deadline)
        if xy is None:
            features = []
            for p in clouds:
                features.append(_features(p))
                _check_budget(cancelled, deadline)
            return features
        walls.append(xy)
    return walls[::-1]


def _features(points):
    # Suppress dominant horizontal surfaces before projecting walls into XY.
    if len(points) < 50 or not np.isfinite(points).all():
        raise ValueError("insufficient valid points")
    z_span = float(np.ptp(points[:, 2]))
    if z_span > 0.4:
        bins = np.round(points[:, 2] / .1).astype(np.int64)
        heights, counts = np.unique(bins, return_counts=True)
        count_map = dict(zip(heights.tolist(), counts.tolist()))
        # Use a 3-bin (0.3 m) sliding window so slabs split across 0.1 m bin edges are still
        # detected; scale the threshold up for short vertical spans to avoid removing walls.
        thresh = max(.12, .45 / z_span)
        limit = len(points) * thresh
        filtered = points
        for h in heights.tolist():
            window = count_map.get(h - 1, 0) + count_map[h] + count_map.get(h + 1, 0)
            if window > limit:
                filtered = filtered[np.abs(filtered[:, 2] - h * .1) > .12]
        if len(filtered) >= 50:
            points = filtered
    xy = points[:, :2]
    if len(xy) < 50 or np.ptp(xy, axis=0).max() > 150:
        raise ValueError("insufficient structure or map extent exceeds 150 m")
    # Integer keys keep the cost of deduplicating a multi-million point PCD bounded.
    cells = np.rint((xy - xy.min(axis=0)) / .08).astype(np.int32)
    keys = cells[:, 0] * (cells[:, 1].max() + 1) + cells[:, 1]
    _, indices = np.unique(keys, return_index=True)
    xy = xy[indices].astype(float)
    if not _has_structure(xy):
        raise ValueError("insufficient non-collinear geometry")
    return xy


def _rotation(angle):
    c, s = math.cos(angle), math.sin(angle)
    return np.array([[c, s], [-s, c]])  # row vectors


def _peaks(target, scan, check):
    """Linear correlation over every translation, every 5 degrees. Never wrap edges."""
    from scipy import fft, ndimage

    cell = .20
    origin = target.min(axis=0)
    cells = np.rint((target - origin) / cell).astype(int)
    shape = cells.max(axis=0) + 1
    radius = int(np.ceil(np.linalg.norm(scan, axis=1).max() / cell))
    size = tuple(fft.next_fast_len(n + 2 * radius) for n in shape)
    grid = np.zeros(shape, np.float32)
    grid[tuple(cells.T)] = 1
    # Allow for coarse yaw/grid quantization. Only the later metric fit can accept a pose.
    field = np.exp(-.5 * ndimage.distance_transform_edt(grid == 0) ** 2)
    spectrum = fft.rfft2(field.astype(np.float32), size)
    kernel = np.zeros((2 * radius + 1,) * 2, np.float32)
    peaks = []
    for angle in np.arange(72) * math.tau / 72:
        check()
        kernel.fill(0)
        offsets = np.rint(scan @ _rotation(angle) / cell).astype(int)
        # Reflect the kernel so convolution scores a scan centred at each candidate.
        kernel[tuple((radius - offsets).T)] = 1
        scores = fft.irfft2(spectrum * fft.rfft2(kernel, size), size)
        scores = scores[:shape[0] + 2 * radius, :shape[1] + 2 * radius]
        scale = kernel.sum()
        for _ in range(4):
            i, j = np.unravel_index(scores.argmax(), scores.shape)
            centre = origin + (np.array([i, j]) - radius) * cell
            peaks.append((scores[i, j] / scale, angle, centre))
            scores[max(0, i-2):i+3, max(0, j-2):j+3] = 0
    return sorted(peaks, key=lambda p: -p[0])[:24]


def _refine(tree, scan, angle, centre):
    """Gated 2-D ICP with a closed-form rotation update."""
    for limit in (.45, .20):
        for _ in range(15):
            moved = scan @ _rotation(angle) + centre
            distances, indices = tree.query(moved, distance_upper_bound=limit)
            valid = distances < limit
            if valid.sum() < len(scan) * .45:
                return None
            p, q = moved[valid], tree.data[indices[valid]]
            p0, q0 = p.mean(axis=0), q.mean(axis=0)
            h = (p - p0).T @ (q - q0)
            delta = math.atan2(h[0, 1] - h[1, 0], h.trace())
            centre = (centre - p0) @ _rotation(delta) + q0
            angle += delta
            if abs(delta) < .0002 and np.linalg.norm(q0 - p0) < .001:
                break
    return angle, centre


def register(points, scan, verification, cancelled, deadline):
    """Return map <- odom (metres, radians) only for one distinct, repeatable match."""
    features = _registration_inputs(points, scan, verification, cancelled, deadline)
    return _register_features(*features, cancelled, deadline)


def _check_budget(cancelled, deadline):
    if cancelled is not None and cancelled.is_set():
        raise ValueError("relocalization cancelled (robot moved or stopped)")
    if time.monotonic() >= deadline:
        raise ValueError("relocalization timed out")


def _register_features(target, first, second, cancelled, deadline):
    """Inputs are deduplicated XY features, never re-project them as XYZ."""
    from scipy.spatial import cKDTree

    def check():
        _check_budget(cancelled, deadline)

    check()
    tree = cKDTree(target)
    pivot = first.mean(axis=0)
    first = first[::math.ceil(len(first) / 1500)] - pivot
    second = second[::math.ceil(len(second) / 1500)] - pivot
    results = []
    for _, angle, centre in _peaks(target, first, check):
        check()
        fit = _refine(tree, first, angle, centre)
        if fit is None:
            continue
        angle, centre = fit
        rotation = _rotation(angle)
        distances = [tree.query(p @ rotation + centre)[0] for p in (first, second)]
        overlap = min(float(np.mean(d <= .15)) for d in distances)
        score = min(float(np.maximum(0, 1 - d / .20).mean()) for d in distances)
        results.append((score, overlap, angle, centre))
    check()
    if not results:
        raise ValueError("no matching geometry")
    # Thresholds are provisional indoor defaults, not calibrated probabilities.
    score, overlap, angle, centre = max(results, key=lambda r: r[0])
    if overlap < .70 or score < .55:
        raise ValueError("insufficient map overlap or inconsistent scans")
    for other, _, yaw, xy in results:
        if score - other < .06 and (np.linalg.norm(xy - centre) > .30 or
                                    abs(math.remainder(yaw - angle, math.tau)) > .15):
            raise ValueError("ambiguous map match")
    x, y = centre - pivot @ _rotation(angle)
    return (float(x), float(y), math.remainder(angle, math.tau)), score, overlap


def _register_worker(conn, points, scan, verification, timeout_s):
    """Run global registration in a fresh process to avoid GIL contention with ROS callbacks."""
    from common import logsafe
    logsafe.install(check_fd=False)
    try:
        result = _register_features(
            points,
            scan,
            verification,
            threading.Event(),
            time.monotonic() + max(0.0, float(timeout_s)),
        )
        conn.send(("ok", result))
    except Exception as exc:
        conn.send(("err", type(exc).__name__, str(exc)))
    finally:
        conn.close()


_WORKER_ERRORS = {
    "ValueError": ValueError,
    "KeyError": KeyError,
    "IndexError": IndexError,
    "OSError": OSError,
    "RuntimeError": RuntimeError,
}


def _compact_worker_cloud(xy, max_points):
    """Keep the deterministic feature grid while bounding spawn IPC memory."""
    step = max(1, math.ceil(len(xy) / max_points))
    return np.ascontiguousarray(xy[::step])


def register_isolated(
    points, scan, verification, cancelled, deadline, *, subprocess_min_points=5_000
):
    """Run register() in a spawn subprocess for large clouds so ROS callbacks cannot starve it."""
    if len(points) < subprocess_min_points:
        return register(points, scan, verification, cancelled, deadline)

    # Bound IPC without re-running height filtering or grid selection in the child.
    points, scan, verification = _registration_inputs(
        points, scan, verification, cancelled, deadline
    )
    worker_points = _compact_worker_cloud(points, 100_000)
    _check_budget(cancelled, deadline)
    worker_scan = _compact_worker_cloud(scan, 3_000)
    worker_verification = _compact_worker_cloud(verification, 3_000)

    _check_budget(cancelled, deadline)
    ctx = multiprocessing.get_context("spawn")
    parent_conn, child_conn = ctx.Pipe(duplex=False)
    timeout_s = max(0.0, deadline - time.monotonic())
    proc = ctx.Process(
        target=_register_worker,
        args=(child_conn, worker_points, worker_scan, worker_verification, timeout_s),
        daemon=True,
    )
    reply = None
    try:
        proc.start()
        child_conn.close()
        while True:
            if parent_conn.poll(0.05):
                reply = parent_conn.recv()
                break
            _check_budget(cancelled, deadline)
            if not proc.is_alive():
                if parent_conn.poll(0.05):
                    reply = parent_conn.recv()
                    break
                raise RuntimeError(
                    f"relocalization worker exited unexpectedly (code={proc.exitcode})"
                )
    except EOFError as exc:
        raise RuntimeError("relocalization worker exited without a result") from exc
    finally:
        try:
            child_conn.close()
        except Exception:
            pass
        try:
            parent_conn.close()
        except Exception:
            pass
        if proc.pid is not None:
            if proc.is_alive():
                proc.terminate()
                proc.join(timeout=1.0)
            if proc.is_alive():
                proc.kill()
                proc.join(timeout=1.0)
            else:
                proc.join(timeout=1.0)

    _check_budget(cancelled, deadline)
    if reply is None:
        raise RuntimeError("relocalization worker returned no result")
    if reply[0] == "ok":
        return reply[1]
    _, exc_name, message = reply
    raise _WORKER_ERRORS.get(exc_name, RuntimeError)(message)
