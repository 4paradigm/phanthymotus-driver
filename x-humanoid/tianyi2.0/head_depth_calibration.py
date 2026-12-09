"""Geometry for the Tianyi head depth stream."""
from dataclasses import dataclass, replace
import math


@dataclass(frozen=True)
class Intrinsics:
    frame_id: str
    width: int
    height: int
    k: tuple
    d: tuple

    @classmethod
    def from_camera_info(cls, msg):
        k, d = tuple(msg.k), tuple(msg.d)
        roi = msg.roi
        if (not msg.header.frame_id or msg.width <= 0 or msg.height <= 0
                or msg.binning_x > 1 or msg.binning_y > 1
                or any((roi.x_offset, roi.y_offset, roi.width, roi.height))
                or msg.distortion_model not in ("plumb_bob", "rational_polynomial")
                or len(k) != 9 or len(d) not in (0, 4, 5, 8, 12, 14)
                or not all(math.isfinite(value) for value in (*k, *d))
                or k[0] <= 0. or k[4] <= 0.
                or not (0. <= k[2] < msg.width and 0. <= k[5] < msg.height)
                or (k[1], k[3], *k[6:]) != (0., 0., 0., 0., 1.)):
            return None
        return cls(msg.header.frame_id, msg.width, msg.height, k, d)

    def cropped(self, crop, width, height):
        left, top, crop_width, crop_height = crop
        sx, sy = width / crop_width, height / crop_height
        fx, cx, fy, cy = self.k[0], self.k[2], self.k[4], self.k[5]
        k = (fx * sx, 0., (cx - left + .5) * sx - .5,
             0., fy * sy, (cy - top + .5) * sy - .5, 0., 0., 1.)
        return replace(self, width=width, height=height, k=k)


def color_to_depth_map(depth, color, cv2, np):
    """Map each RGB pixel to the nearest measured depth ray in the same optical frame."""
    rows, cols = np.indices((color.height, color.width), dtype=np.float32)
    pixels = np.stack((cols, rows), axis=-1).reshape(-1, 1, 2)
    rays = cv2.undistortPoints(pixels, np.asarray(color.k).reshape(3, 3), np.asarray(color.d))
    if not any(depth.d):
        depth_pixels = rays * np.array([depth.k[0], depth.k[4]], dtype=np.float32)
        depth_pixels += np.array([depth.k[2], depth.k[5]], dtype=np.float32)
    else:
        xyz = np.column_stack((rays.reshape(-1, 2), np.ones(len(rays), dtype=np.float32)))
        depth_pixels, _ = cv2.projectPoints(xyz, np.zeros(3), np.zeros(3),
                                            np.asarray(depth.k).reshape(3, 3), np.asarray(depth.d))
    return depth_pixels.reshape(color.height, color.width, 2)


def center_crop(width, height):
    crop_width = height * 4 // 3 if width * 3 > height * 4 else width
    crop_height = width * 3 // 4 if width * 3 < height * 4 else height
    return (width - crop_width) // 2, (height - crop_height) // 2, crop_width, crop_height


# Orthonormalized nominal standing-walk body_from_camera rigid transform observed
# on Tianyi 2.0 (t = [0.0742, 0.0075, 1.4921] m above ground-projected base_link,
# optical z pitched down ~7.03 deg, yaw -0.27 deg).
TIANYI_NOMINAL_BODY_FROM_CAMERA = (
    (-0.005142984761087, -0.122350695283126, 0.992473605226599, 0.074186267539436),
    (-0.999978683791337, 0.004621725320300, -0.004612116434833, 0.007519384397914),
    (-0.004022644738477, -0.992476169496678, -0.122371856693067, 1.492072074195778),
    (0.0, 0.0, 0.0, 1.0),
)


def _validate_rigid_matrix(matrix):
    try:
        rows = [[float(v) for v in row] for row in matrix]
    except (TypeError, ValueError):
        return None
    if len(rows) != 4 or any(len(r) != 4 for r in rows):
        return None
    if any(not math.isfinite(v) for r in rows for v in r):
        return None
    if any(abs(a - b) > 1e-6 for a, b in zip(rows[3], (0.0, 0.0, 0.0, 1.0))):
        return None
    for i in range(3):
        for j in range(3):
            dot = sum(rows[k][i] * rows[k][j] for k in range(3))
            if abs(dot - (1.0 if i == j else 0.0)) > 1e-5:
                return None
    det = (rows[0][0] * (rows[1][1] * rows[2][2] - rows[1][2] * rows[2][1])
           - rows[0][1] * (rows[1][0] * rows[2][2] - rows[1][2] * rows[2][0])
           + rows[0][2] * (rows[1][0] * rows[2][1] - rows[1][1] * rows[2][0]))
    if abs(det - 1.0) > 1e-5:
        return None
    return rows


def build_static_body_mount(
    namespace,
    child_frame,
    *,
    body_frame="base_link",
    epoch="tianyi_nominal_mount_v1",
    matrix=TIANYI_NOMINAL_BODY_FROM_CAMERA,
):
    """Build a static `motus.camera_mount/1` declaration for Navi 3D projection."""
    ns = (namespace or "").strip("/")
    if not ns or not child_frame:
        return None
    validated = _validate_rigid_matrix(matrix)
    if validated is None:
        return None
    mount = {
        "schema": "motus.camera_mount/1",
        "topic": f"/{ns}/camera/head/depth/body_mount",
        "parent_frame": body_frame,
        "child_frame": child_frame,
        "mode": "static",
        "length_unit": "m",
        "transform_direction": "body_from_camera",
        "source": "nominal_mount",
        "version": "tianyi_nominal_mount_v1",
        "epoch": epoch,
        "status": "available",
        "reason": None,
        "accuracy_validated": False,
        "matrix": validated,
    }
    if body_frame == "base_link":
        mount["origin"] = "ground_projected"
    return mount

