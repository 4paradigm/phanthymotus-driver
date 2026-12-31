"""Resolve canvas wires to the two existing PiPER publishers in this driver."""

import time
import zlib

import cv2
import numpy as np


def resolve_topics(args):
    topics = args.get("input_topics") or ([args["input_topic"]] if args.get("input_topic") else [])
    if (
        not isinstance(topics, list)
        or len(topics) != 2
        or not all(isinstance(t, str) and t.startswith("/") for t in topics)
    ):
        raise ValueError("CONNECT_RGB_AND_DEPTH")
    rgb = [t for t in topics if t.endswith(("/rgb", "/camera/live"))]
    depth = [t for t in topics if t.endswith("/depth")]
    if len(rgb) != 1 or len(depth) != 1:
        raise ValueError("CONNECT_RGB_AND_DEPTH")
    return rgb[0], depth[0]


def ports(topics):
    return [
        {"format": fmt, "desc": desc, **({"topic": topics[i]} if topics else {})}
        for i, (fmt, desc) in enumerate(
            [("image/jpeg", "RGB image"), ("image/depth-zlib", "Depth image")]
        )
    ]


def live_samples(live):
    (rgb_gen, colors), (depth_gen, depths) = [sensor.preview_frames() for sensor in live]
    now = time.time()
    pairs = [
        (c, d)
        for c in colors
        for d in depths
        if 0 <= now - c[0] <= 0.6 and 0 <= now - d[0] <= 0.6 and abs(c[0] - d[0]) <= 0.05
    ]
    if not pairs:
        raise ValueError("NO_FRESH_SYNCED_PAIR")
    color, depth = max(
        pairs, key=lambda pair: (min(pair[0][0], pair[1][0]), -abs(pair[0][0] - pair[1][0]))
    )
    return color, depth, (rgb_gen, depth_gen)


def _intrinsic(matrix):
    k = np.asarray(matrix, float)
    if (
        k.shape != (3, 3)
        or not np.isfinite(k).all()
        or min(k[0, 0], k[1, 1]) <= 0
        or not np.allclose(k[2], [0, 0, 1])
        or k[0, 1]
        or k[1, 0]
    ):
        raise ValueError("INVALID_INTRINSICS")
    return k


def register_depth(depth, depth_k, color_k, transform, shape):
    """Project depth pixels into the color optical frame. Keep the nearest Z and leave holes unknown."""
    t = np.asarray(transform, float)
    r = t[:3, :3] if t.shape == (4, 4) else None
    if (
        r is None
        or not np.isfinite(t).all()
        or not np.allclose(t[3], [0, 0, 0, 1])
        or not np.allclose(r.T @ r, np.eye(3), atol=1e-5)
        or not np.isclose(np.linalg.det(r), 1)
    ):
        raise ValueError("INVALID_COLOR_FROM_DEPTH")
    h, w = shape
    y, x = np.nonzero(depth)
    rays = np.column_stack((x, y, np.ones(len(x)))) @ np.linalg.inv(depth_k).T
    xyz = (rays * depth[y, x, None]) @ r.T + t[:3, 3]
    uvz = xyz[(xyz[:, 2] >= 1) & (xyz[:, 2] <= 65535)] @ color_k.T
    u, v = np.rint(uvz[:, :2] / uvz[:, 2:]).astype(int).T
    keep = (u >= 0) & (v >= 0) & (u < w) & (v < h)
    out = np.full((h, w), np.inf)
    np.minimum.at(out, (v[keep], u[keep]), uvz[keep, 2])
    out[~np.isfinite(out)] = 0
    return np.rint(out).astype(np.uint16)


def live_pair(live, cfg):
    if (
        live[0].settings["device"] != cfg["live_rgb_device"]
        or live[1].settings["serial"] != cfg["serial"]
    ):
        raise ValueError("CAMERA_SOURCE_MISMATCH")
    color, depth, generation = live_samples(live)
    meta = depth[3] or {}
    if not meta.get("K") or any(meta.get("D", [])):
        raise ValueError("PINHOLE_DEPTH_REQUIRED")
    kd = _intrinsic(np.asarray(meta["K"]).reshape(3, 3))
    k = _intrinsic(cfg["live_rgb_K"])
    rgb = cv2.imdecode(np.frombuffer(color[2], np.uint8), cv2.IMREAD_COLOR)
    if rgb is None or list(rgb.shape[1::-1]) != cfg["live_rgb_size"]:
        raise ValueError("COLOR_PROFILE_MISMATCH")
    size = 640 * 480 * 2
    decoder = zlib.decompressobj()
    raw = decoder.decompress(depth[2], size + 1)
    if len(raw) != size or not decoder.eof or decoder.unused_data:
        raise ValueError("INVALID_DEPTH_PAYLOAD")
    mm = np.frombuffer(raw, "<u2").reshape(480, 640)
    registered = register_depth(mm, kd, k, cfg["color_from_depth"], rgb.shape[:2])
    return {
        "rgb": cv2.cvtColor(rgb, cv2.COLOR_BGR2RGB),
        "K": k,
        "depth_mm": registered,
        "stream": ("live", tuple(kd.flat)),
        "generation": generation,
        "frames": (color[1], depth[1]),
        "received": time.monotonic() - (time.time() - min(color[0], depth[0])),
        "stamp_ns": int(color[0]) * 10**9 + int((color[0] % 1) * 1e9),
        "skew_ms": abs(color[0] - depth[0]) * 1000,
    }
