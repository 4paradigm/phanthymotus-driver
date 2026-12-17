"""Odin2 FishPoly projection and RGB lookup, independent of the vendor depth node."""

import os
import socket
import struct
import subprocess
import sys
import time
from pathlib import Path

# The subprocess starts a fresh interpreter without the driver's log wrappers.
if __name__ == "__main__":
    try:
        from common import logsafe
    except ImportError as exc:  # Standalone runs outside the driver image.
        sys.stderr.write(f"[camera_pointcloud] logsafe unavailable ({exc})\n")
    else:
        logsafe.install()

import numpy as np
import yaml


def calibration(text, width, height):
    # Some Odin2 files repeat cam_0 for each resolution. A normal dict loses the first.
    loader = yaml.SafeLoader(text)
    try:
        root = loader.get_single_node()
        if not isinstance(root, yaml.MappingNode):
            raise ValueError("Expected an Odin2 calibration mapping")
        blocks = [(key.value, loader.construct_object(value, deep=True))
                  for key, value in root.value if key.value in ("cam_0", "Tcl_0")]
    finally:
        loader.dispose()
    cameras = [c for key, c in blocks if key == "cam_0" and
               (c["image_width"], c["image_height"]) == (width, height)]
    if len(cameras) != 1 or cameras[0]["cam_model"] != "FishPoly":
        raise ValueError(f"Expected one FishPoly cam_0 for {width}x{height}")
    transforms = [v for key, v in blocks if key == "Tcl_0"]
    if len(transforms) != 1:
        raise ValueError("Missing or duplicate Tcl_0")
    transform = np.asarray(transforms[0], dtype=float).reshape(4, 4)
    if not np.isfinite(transform).all() or not np.allclose(transform[3], [0, 0, 0, 1]):
        raise ValueError("Invalid Tcl_0")
    return cameras[0], transform


class Fusion:
    def __init__(self, text, width, height, interval=3):
        c, transform = calibration(text, width, height)
        fx, fy, skew, cx, cy = [float(c[k]) for k in ("A11", "A22", "A12", "u0", "v0")]
        coeffs = [float(c[f"k{i}"]) for i in range(2, 8)]
        if min(fx, fy) <= 0 or not np.isfinite([fx, fy, skew, cx, cy, *coeffs]).all():
            raise ValueError("Invalid camera intrinsics")
        self.size = width, height
        self.interval = interval
        # Match Odin2's coarse depth grid, then resize to the actual calibrated image.
        scale = 7
        self.cols, self.rows = width // scale, height // scale
        if not self.cols or not self.rows or interval < 1:
            raise ValueError("Invalid grid or sampling interval")
        intrinsic = np.array([[fx / scale, 0, cx / scale],
                              [0, fy / scale, cy / scale], [0, 0, 1]])
        self.projection = (intrinsic @ transform[:3]).astype(np.float32)
        self.inverse = np.linalg.inv(transform)[:3].astype(np.float32)
        self.row_index = np.arange(height) * self.rows // height
        self.col_index = np.arange(width) * self.cols // width

        v, u = np.mgrid[:height:interval, :width:interval]
        y = (v - cy) / fy
        x = (u - cx - skew * y) / fx
        self.rays = np.stack([x, y, np.ones_like(x)], -1).astype(np.float32)
        radius = np.hypot(x, y)
        theta = np.arctan(radius)
        distorted = theta + sum(k * theta**i for i, k in enumerate(coeffs, 2))
        ratio = np.divide(distorted, radius, out=np.ones_like(radius), where=radius > 0)
        # Cache bilinear taps in the distorted image at OpenCV's 1/32 pixel precision.
        px = np.rint(((fx * x + skew * y) * ratio + cx) * 32) / 32
        py = np.rint((fy * y * ratio + cy) * 32) / 32
        self.lookup = []
        for j in (0, 1):
            for i in (0, 1):
                ix = np.floor(px).astype(int) + i
                iy = np.floor(py).astype(int) + j
                valid = (ix >= 0) & (ix < width) & (iy >= 0) & (iy < height)
                weight = (1 - abs(ix - px)) * (1 - abs(iy - py)) * valid
                self.lookup.append((iy.clip(0, height - 1), ix.clip(0, width - 1),
                                    weight.astype(np.float32)))

    def _depth(self, xyz):
        p = xyz @ self.projection[:, :3].T + self.projection[:, 3]
        p = p[np.isfinite(p).all(1) & (p[:, 2] > 0)]
        uv = p[:, :2] / p[:, 2, None]
        ok = ((uv > -0.5) & (uv < [self.cols - 0.5, self.rows - 0.5])).all(1)
        u, v = np.floor(uv[ok] + 0.5).astype(int).T
        z = p[ok, 2]
        # Last direct hit wins. Only holes use the first neighbouring hit.
        grid = np.full((self.rows + 2, self.cols + 2), len(z), int)
        idx = np.arange(len(z))
        for j in range(3):
            for i in range(3):
                np.minimum.at(grid, (v + j, u + i), idx)
        direct = np.full((self.rows, self.cols), -1, int)
        np.maximum.at(direct, (v, u), idx)
        chosen = np.where(direct >= 0, direct, grid[1:-1, 1:-1])
        depth = np.append(z, np.float32(0))[chosen]
        return depth[self.row_index[:, None], self.col_index]

    def run(self, xyz, bgr):
        step = self.interval
        padded = np.pad(self._depth(xyz), 1, mode="reflect")

        def sobel(a):
            diff = a[:, 2:] - a[:, :-2]
            return (diff[:-2] + 2 * diff[1:-1] + diff[2:])[::step, ::step]

        depth = padded[1:-1:step, 1:-1:step]
        edges = sobel(padded)**2 + sobel(padded.T).T**2
        keep = (depth > 0.1) & (depth < 100) & (edges <= 0.75**2)
        if not keep.any():
            raise ValueError("No valid projected points")
        cam = self.rays[keep] * depth[keep, None]
        output = np.zeros((len(cam), 4), "<f4")
        output[:, :3] = cam @ self.inverse[:, :3].T + self.inverse[:, 3]
        colors = sum(bgr[y, x] * weight[..., None] for y, x, weight in self.lookup)
        output.view("u1")[:, 12:15] = np.floor(colors[keep] + 0.5).clip(0, 255)
        return output


def xyz_data(msg):
    fields = {f.name: f for f in msg.fields}
    if msg.row_step < msg.width * msg.point_step or not msg.width or not msg.height:
        raise ValueError("Invalid cloud dimensions")
    columns = []
    for key in "xyz":
        f = fields[key]
        if f.datatype != 7 or f.count != 1 or not 0 <= f.offset <= msg.point_step - 4:
            raise ValueError("Expected XYZ float32")
        columns.append(np.ndarray(
            (msg.height, msg.width), dtype=">f4" if msg.is_bigendian else "<f4",
            buffer=msg.data, offset=f.offset, strides=(msg.row_step, msg.point_step)
        ).ravel())
    return np.column_stack(columns)


def image_data(msg):
    encoding = msg.encoding.lower()
    if encoding not in ("rgb8", "bgr8", "rgba8", "bgra8"):
        raise ValueError(f"Unsupported camera0 encoding: {encoding}")
    channels = 4 if "a" in encoding else 3
    if msg.step < msg.width * channels:
        raise ValueError("Invalid image stride")
    image = np.ndarray((msg.height, msg.width, 3), "u1", buffer=msg.data,
                       strides=(msg.step, channels, 1))
    return image[:, :, ::-1] if encoding.startswith("r") else image


# Private socket pair, one request in flight. Only numeric arrays cross the
# process boundary. The parent retains the ROS header and generation token.
_REQUEST = struct.Struct("<III")  # rows, columns, XYZ count
_REPLY = struct.Struct("<id")  # point count (negative error byte length), compute ms


def _read(sock, size):
    data = bytearray(size)
    remaining = memoryview(data)
    while remaining:
        n = sock.recv_into(remaining)
        if not n:
            raise EOFError("Fusion peer disconnected")
        remaining = remaining[n:]
    return data


def _serve(sock, calibration_path, interval):
    model = None
    while True:
        height, width, count = _REQUEST.unpack(_read(sock, _REQUEST.size))
        xyz = np.frombuffer(_read(sock, count * 12), "<f4").reshape(count, 3)
        bgr = np.frombuffer(_read(sock, height * width * 3), "u1").reshape(height, width, 3)
        try:
            started = time.monotonic()
            if model is None or model.size != (width, height):
                model = Fusion(calibration_path.read_text(), width, height, interval)
            points = model.run(xyz, bgr)
            elapsed = (time.monotonic() - started) * 1000
        except Exception as exc:
            error = (str(exc) or type(exc).__name__).encode()[:4096]
            sock.sendall(_REPLY.pack(-len(error), 0) + error)
            continue
        sock.sendall(_REPLY.pack(len(points), elapsed))
        sock.sendall(points)


class FusionProcess:
    """One persistent, ROS-free interpreter per active fusion generation."""

    def __init__(self, calibration_path, interval):
        self.path = calibration_path
        self.interval = interval
        self.process = self.sock = None
        self.retry_after = 0.0
        self.cancelled = False

    def cancel(self):
        # stop() may interrupt a blocked send/receive. Only the worker closes
        # descriptors and reaps the child, avoiding cross-thread fd reuse.
        self.cancelled = True
        sock = self.sock
        if sock is not None:
            try:
                sock.shutdown(socket.SHUT_RDWR)
            except OSError:
                pass

    def _launch(self):
        if time.monotonic() < self.retry_after:
            raise RuntimeError("Fusion child restart pending")
        parent, child = socket.socketpair()
        with child:
            try:
                parent.settimeout(5)
                self.process = subprocess.Popen(
                    [sys.executable, "-B", __file__, str(child.fileno()), str(self.path),
                     str(self.interval)], pass_fds=(child.fileno(),), stdin=subprocess.DEVNULL,
                    env=dict(os.environ, OPENBLAS_NUM_THREADS="1", OMP_NUM_THREADS="1"),
                )
            except Exception:
                parent.close()
                raise
        self.sock = parent

    def run(self, xyz, bgr):
        xyz = np.ascontiguousarray(xyz, dtype="<f4")
        bgr = np.ascontiguousarray(bgr, dtype="u1")
        height, width, channels = bgr.shape
        if channels != 3 or xyz.shape != (len(xyz), 3) or not len(xyz):
            raise ValueError("Expected XYZ and BGR triplets")
        try:
            if self.cancelled:
                raise InterruptedError("Fusion stopped")
            if self.process is None:
                self._launch()
            if self.cancelled:
                raise InterruptedError("Fusion stopped")
            self.sock.sendall(_REQUEST.pack(height, width, len(xyz)))
            self.sock.sendall(xyz)
            self.sock.sendall(bgr)
            count, compute_ms = _REPLY.unpack(_read(self.sock, _REPLY.size))
            if count < 0:
                raise ValueError(_read(self.sock, -count).decode(errors="replace"))
            payload = _read(self.sock, count * 16)
            return np.frombuffer(payload, "<f4").reshape(count, 4), compute_ms
        except (OSError, EOFError):
            self.close()
            self.retry_after = time.monotonic() + 1
            raise

    def close(self):
        if self.sock is not None:
            self.sock.close()
            self.sock = None
        if self.process is not None:
            try:
                self.process.wait(timeout=0.3)
            except subprocess.TimeoutExpired:
                self.process.kill()
                self.process.wait()
            self.process = None


if __name__ == "__main__":
    with socket.socket(fileno=int(sys.argv[1])) as channel:
        try:
            _serve(channel, Path(sys.argv[2]), int(sys.argv[3]))
        except (EOFError, BrokenPipeError, ConnectionResetError):
            pass
