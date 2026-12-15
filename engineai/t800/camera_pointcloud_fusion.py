"""Odin2 FishPoly projection and RGB lookup, independent of the vendor depth node."""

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
