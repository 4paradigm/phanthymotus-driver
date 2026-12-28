"""Pro dual LiDAR compensation. All times are seconds on one ROS clock."""
import numpy as np
from scipy.spatial.transform import Rotation, Slerp


def stamp(msg):
    t = msg.header.stamp
    return t.sec + t.nanosec * 1e-9


def rotation(q):
    q = np.asarray(q, dtype=float)
    if q.shape[-1] != 4 or not np.allclose(np.linalg.norm(q, axis=-1), 1, atol=.01):
        raise ValueError("invalid orientation")
    return Rotation.from_quat(q)


def decode(msg, cfg):
    if not cfg["frame"] or msg.header.frame_id != cfg["frame"]:
        raise ValueError("unexpected lidar frame")
    w, h, step, row = msg.width, msg.height, msg.point_step, msg.row_step
    if not 1 <= w*h <= 500000 or row < w*step or len(msg.data) < row*h:
        raise ValueError("invalid cloud layout")
    fields = {f.name: f for f in msg.fields}
    used = set()

    def column(name):
        f = fields.get(name)
        if not f or f.count != 1 or f.datatype not in (5, 6, 7, 8):
            raise ValueError(f"missing or unsupported field: {name}")
        dtype = np.dtype((">" if msg.is_bigendian else "<") +
                         {5: "i4", 6: "u4", 7: "f4", 8: "f8"}[f.datatype])
        span = set(range(f.offset, f.offset + dtype.itemsize))
        if min(span) < 0 or max(span) >= step or used.intersection(span):
            raise ValueError("invalid field offset")
        used.update(span)
        return np.ndarray((h, w), dtype, msg.data, f.offset, (row, step)).ravel()

    xyz = np.column_stack([column(k) for k in "xyz"]).astype(float)
    valid = np.isfinite(xyz).all(axis=1) & xyz.any(axis=1)
    times = column(cfg["field"])[valid].astype(float)
    times *= {"s": 1., "ms": .001, "us": 1e-6, "ns": 1e-9}[cfg["unit"]]
    times += {"absolute": 0., "relative": stamp(msg)}[cfg["mode"]]
    if (not times.size or not np.isfinite(times).all() or not 0 < np.ptp(times) <= .15
            or np.any(np.diff(times) < -.025) or np.max(abs(times-stamp(msg))) > .2):
        raise ValueError("invalid point times or combined scan")
    offset = np.asarray(cfg["xyz"], dtype=float)
    if offset.shape != (3,) or not np.isfinite(offset).all():
        raise ValueError("invalid translation")
    return rotation(cfg["xyzw"]).apply(xyz[valid]) + offset, times, w*h


def _window(samples, start, end):
    samples = list(samples)
    ts = np.array([s[0] for s in samples], dtype=float)
    i = ts.searchsorted(start, side="right") - 1
    j = ts.searchsorted(end)
    if i < 0 or j >= len(ts):
        raise ValueError("pose coverage incomplete")
    gaps = np.diff(ts[i:j+1])
    values = np.array([s[1] for s in samples[i:j+1]], dtype=float)
    if (gaps <= 0).any() or (gaps > .100001).any() or not np.isfinite(values).all():
        raise ValueError("invalid pose or pose gap")
    return ts[i:j+1], values


def correct(scans, odom, imu):
    """Apply inv(T_world_body(end)) T_world_body(t) to body-frame returns."""
    if len(scans) != 2 or abs(scans[0][1].max()-scans[1][1].max()) > .05:
        raise ValueError("unpaired scans")
    xyz = np.concatenate([s[0] for s in scans])
    times = np.concatenate([s[1] for s in scans])
    start, end = times.min(), times.max()
    ot, position = _window(odom, start, end)
    it, attitude = _window(imu, start, end)
    unique, index = np.unique(times, return_inverse=True)
    rotations = Slerp(it, rotation(attitude))(unique)
    path = np.column_stack([np.interp(unique, ot, axis) for axis in position.T])
    world = np.einsum("nij,nj->ni", rotations.as_matrix()[index], xyz)
    result = rotations[-1].inv().apply(world + (path-path[-1])[index])
    if not (np.abs(result) <= np.finfo(np.float32).max).all():
        raise ValueError("invalid transformed coordinates")
    return result, float(end), len(result)/sum(s[2] for s in scans)
