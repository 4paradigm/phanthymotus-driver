"""Optical and mounting geometry for Unitree G1's RealSense D435i camera.

Kept free of `rclpy` and `pyrealsense2` so every declaration, K-matrix scaling
step, and rigid body-from-camera transform can be tested offline on a laptop
against `common/camera_info.py` and Navi's `motus.camera_mount/1` contract.

Reference:
  * `phanthymotus-driver/README_dev.md` § "Camera Parameters"
  * `x-humanoid/tianyi2.0/head_depth_calibration.py` & `head_body_mount.py` (PR #780)
  * `robotera/q5_bundle/camera_specs.py` (PR #829)
"""
from __future__ import annotations

from dataclasses import dataclass
import math
from typing import Iterable

CAMERA_ID = "unitree/g1/realsense_d435i"
COLOR_W, COLOR_H = 1920, 1080
DEPTH_W, DEPTH_H = 640, 480

COLOR_OPTICAL_FRAME = "camera_color_optical_frame"
DEPTH_OPTICAL_FRAME = "camera_depth_optical_frame"
CLOCK_ID = "host_realtime"
CLOCK_DOMAIN_ID = "g1_orin"
MOUNT_SCHEMA = "motus.camera_mount/1"
MOUNT_EPOCH = "1"
MOUNT_VERSION = "1"

# Default static head-mounted D435i extrinsics in G1's ground-projected base_link
# frame (+X forward, +Y left, +Z up; positive pitch tilts the optical axis downward).
# Note: G1's bundled g1_model.urdf lists a 47.6 deg downward pitch (0.8308 rad)
# from an older downward-facing head bracket, whereas this G1 unit's head D435i
# tilted fully back sits ~1.30 m above ground, ~0.03 m behind torso center, at
# ~8 deg downward pitch. Keep `accuracy_validated: False` until floor-plane +
# tape-measure verification is completed on the target robot.
DEFAULT_BODY_MOUNT = {
    "x": -0.03,
    "y": 0.0,
    "z": 1.285,
    "pitch_deg": 8.0,
    "roll_deg": -1.0,
    "yaw_deg": 0.0,
    "parent_frame": "base_link",
    "origin": "ground_projected",
    "source": "calibrated_floor_fit",
    "accuracy_validated": False,
}


@dataclass(frozen=True)
class Intrinsics:
    width: int
    height: int
    fx: float
    fy: float
    cx: float
    cy: float
    coeffs: tuple[float, ...] = (0.0, 0.0, 0.0, 0.0, 0.0)
    distortion_model: str = "pinhole"
    frame_id: str = COLOR_OPTICAL_FRAME
    serial: str = ""

    def __post_init__(self) -> None:
        if self.width <= 0 or self.height <= 0:
            raise ValueError(f"invalid image size: {self.width}x{self.height}")
        for name, val in (("fx", self.fx), ("fy", self.fy), ("cx", self.cx), ("cy", self.cy)):
            if not math.isfinite(val):
                raise ValueError(f"non-finite {name}: {val}")
        if self.fx <= 0.0 or self.fy <= 0.0:
            raise ValueError(f"non-positive focal length: fx={self.fx}, fy={self.fy}")
        if not (0.0 <= self.cx < self.width and 0.0 <= self.cy < self.height):
            raise ValueError(f"principal point ({self.cx}, {self.cy}) outside {self.width}x{self.height}")

    @classmethod
    def from_realsense(cls, rs_intrinsics, *, frame_id: str = COLOR_OPTICAL_FRAME,
                       serial: str = "") -> "Intrinsics":
        """Build from a `pyrealsense2.intrinsics` object."""
        coeffs = tuple(float(c) for c in (getattr(rs_intrinsics, "coeffs", None) or (0.0,) * 5))
        return cls(
            width=int(rs_intrinsics.width),
            height=int(rs_intrinsics.height),
            fx=float(rs_intrinsics.fx),
            fy=float(rs_intrinsics.fy),
            cx=float(rs_intrinsics.ppx),
            cy=float(rs_intrinsics.ppy),
            coeffs=coeffs,
            distortion_model="pinhole",
            frame_id=frame_id,
            serial=serial,
        )

    @classmethod
    def from_dict(cls, data: dict) -> "Intrinsics":
        return cls(
            width=int(data["width"]),
            height=int(data["height"]),
            fx=float(data["fx"]),
            fy=float(data["fy"]),
            cx=float(data["cx"]),
            cy=float(data["cy"]),
            coeffs=tuple(float(c) for c in data.get("coeffs", (0.0,) * 5)),
            distortion_model=str(data.get("distortion_model", "pinhole")),
            frame_id=str(data.get("frame_id", COLOR_OPTICAL_FRAME)),
            serial=str(data.get("serial", "")),
        )

    def to_dict(self) -> dict:
        return {
            "width": self.width,
            "height": self.height,
            "fx": self.fx,
            "fy": self.fy,
            "cx": self.cx,
            "cy": self.cy,
            "coeffs": list(self.coeffs),
            "distortion_model": self.distortion_model,
            "frame_id": self.frame_id,
            "serial": self.serial,
        }

    def scaled(self, target_w: int, target_h: int) -> "Intrinsics":
        """Exact K-matrix rescaling for direct resize (supports non-square pixels)."""
        if target_w <= 0 or target_h <= 0:
            raise ValueError(f"invalid target size: {target_w}x{target_h}")
        sx = target_w / float(self.width)
        sy = target_h / float(self.height)
        return Intrinsics(
            width=int(target_w),
            height=int(target_h),
            fx=self.fx * sx,
            fy=self.fy * sy,
            cx=self.cx * sx,
            cy=self.cy * sy,
            coeffs=self.coeffs,
            distortion_model=self.distortion_model,
            frame_id=self.frame_id,
            serial=self.serial,
        )

    @property
    def K(self) -> list[float]:
        return [
            self.fx, 0.0, self.cx,
            0.0, self.fy, self.cy,
            0.0, 0.0, 1.0,
        ]

    @property
    def half_fov_rad(self) -> float:
        return math.atan((self.width / 2.0) / self.fx)

    @property
    def half_fov_v_rad(self) -> float:
        return math.atan((self.height / 2.0) / self.fy)


def _matmul3(a, b):
    return [
        [sum(a[i][k] * b[k][j] for k in range(3)) for j in range(3)]
        for i in range(3)
    ]


def body_from_optical_matrix(x_m: float, y_m: float, z_m: float,
                             pitch_rad: float, roll_rad: float = 0.0,
                             yaw_rad: float = 0.0) -> list[list[float]]:
    """4x4 rigid transform `T_body_from_optical` in ground-projected body frame.

    Optical frame: +X right, +Y down, +Z forward.
    Body frame:    +X forward, +Y left, +Z up.
    Positive pitch tilts the optical axis downward toward the floor.
    """
    cr, sr = math.cos(roll_rad), math.sin(roll_rad)
    cp, sp = math.cos(pitch_rad), math.sin(pitch_rad)
    cy, sy = math.cos(yaw_rad), math.sin(yaw_rad)

    rx = [[1.0, 0.0, 0.0], [0.0, cr, -sr], [0.0, sr, cr]]
    ry = [[cp, 0.0, sp], [0.0, 1.0, 0.0], [-sp, 0.0, cp]]
    rz = [[cy, -sy, 0.0], [sy, cy, 0.0], [0.0, 0.0, 1.0]]
    # Optical (+X right, +Y down, +Z fwd) -> body (+X fwd, +Y left, +Z up)
    r_opt = [
        [0.0, 0.0, 1.0],
        [-1.0, 0.0, 0.0],
        [0.0, -1.0, 0.0],
    ]
    rot = _matmul3(_matmul3(_matmul3(rz, ry), rx), r_opt)
    return [
        [rot[0][0], rot[0][1], rot[0][2], float(x_m)],
        [rot[1][0], rot[1][1], rot[1][2], float(y_m)],
        [rot[2][0], rot[2][1], rot[2][2], float(z_m)],
        [0.0, 0.0, 0.0, 1.0],
    ]


def build_static_body_mount(*, topic: str, child_frame: str = COLOR_OPTICAL_FRAME,
                            mount_cfg: dict | None = None,
                            clock_id: str = CLOCK_ID) -> dict:
    """Build a `motus.camera_mount/1` static ground-projected mount declaration & sample."""
    cfg = {**DEFAULT_BODY_MOUNT, **(mount_cfg or {})}
    pitch_rad = math.radians(float(cfg["pitch_deg"]))
    roll_rad = math.radians(float(cfg.get("roll_deg", 0.0)))
    yaw_rad = math.radians(float(cfg.get("yaw_deg", 0.0)))
    mat = body_from_optical_matrix(
        float(cfg["x"]), float(cfg["y"]), float(cfg["z"]),
        pitch_rad=pitch_rad, roll_rad=roll_rad, yaw_rad=yaw_rad,
    )
    mount = {
        "schema": MOUNT_SCHEMA,
        "mode": "static",
        "status": "available",
        "length_unit": "m",
        "transform_direction": "body_from_camera",
        "parent_frame": str(cfg.get("parent_frame", "base_link")),
        "child_frame": child_frame,
        "topic": topic,
        "epoch": MOUNT_EPOCH,
        "version": MOUNT_VERSION,
        "clock_id": clock_id,
        "stamp_ns": 0,
        "source": str(cfg.get("source", "calibrated_floor_fit")),
        "accuracy_validated": bool(cfg.get("accuracy_validated", False)),
        "matrix": mat,
    }
    if cfg.get("origin"):
        mount["origin"] = str(cfg["origin"])
    return mount


def declare_color(topic: str, intrinsics: Intrinsics | None = None,
                  *, measured_on: str = "") -> list[dict]:
    """`motus.camera/1` declaration for G1's `camera_rgb` port."""
    from common.camera_info import build

    if intrinsics is None:
        return [build(
            topic=topic,
            id=CAMERA_ID,
            format="image/jpeg",
            width=COLOR_W,
            height=COLOR_H,
            source="unknown",
            pipeline=[CAMERA_ID],
            vendor={"frame_id": COLOR_OPTICAL_FRAME},
        )]

    return [build(
        topic=topic,
        id=CAMERA_ID,
        format="image/jpeg",
        width=intrinsics.width,
        height=intrinsics.height,
        distortion_model=intrinsics.distortion_model,
        D=intrinsics.coeffs,
        K=intrinsics.K,
        half_fov_rad=intrinsics.half_fov_rad,
        half_fov_v_rad=intrinsics.half_fov_v_rad,
        source="derived-from-K",
        measured_on=measured_on,
        pipeline=[CAMERA_ID],
        vendor={
            "frame_id": intrinsics.frame_id,
            "serial": intrinsics.serial,
        },
    )]


def declare_depth(topic: str, *, body_mount_topic: str,
                  intrinsics: Intrinsics | None = None,
                  registered_to_color: bool = True,
                  mount_cfg: dict | None = None,
                  measured_on: str = "") -> list[dict]:
    """`motus.camera/1` declaration for G1's `camera_depth` port (640x480 zlib mm)."""
    from common.camera_info import build

    child_frame = COLOR_OPTICAL_FRAME if registered_to_color else DEPTH_OPTICAL_FRAME
    mount = build_static_body_mount(
        topic=body_mount_topic,
        child_frame=child_frame,
        mount_cfg=mount_cfg,
    )
    vendor = {
        "frame_id": child_frame,
        "registration_to_color": "registered" if registered_to_color else "unknown",
        "clock_id": CLOCK_ID,
        "clock_reference": {
            "domain_id": CLOCK_DOMAIN_ID,
            "clock_id": CLOCK_ID,
            "timestamp_basis": CLOCK_ID,
        },
        "timestamp_semantics": "source_capture_mapped",
        "timestamp_source": "driver_receive",
        "body_mount": mount,
        "body_mount_required": False,
    }

    if intrinsics is None:
        return [build(
            topic=topic,
            id=CAMERA_ID,
            format="image/depth-zlib",
            width=DEPTH_W,
            height=DEPTH_H,
            source="unknown",
            pipeline=[CAMERA_ID],
            vendor=vendor,
        )]

    scaled = intrinsics.scaled(DEPTH_W, DEPTH_H)
    vendor["serial"] = intrinsics.serial
    return [build(
        topic=topic,
        id=CAMERA_ID,
        format="image/depth-zlib",
        width=scaled.width,
        height=scaled.height,
        distortion_model=scaled.distortion_model,
        D=scaled.coeffs,
        K=scaled.K,
        half_fov_rad=scaled.half_fov_rad,
        half_fov_v_rad=scaled.half_fov_v_rad,
        source="derived-from-K",
        measured_on=measured_on,
        pipeline=[CAMERA_ID, "align_to_color" if registered_to_color else "native_depth"],
        vendor=vendor,
    )]


def fit_floor_plane(depth_mm, intrinsics: Intrinsics,
                    row_start: int | None = None,
                    col_margin_frac: float = 0.2,
                    min_m: float = 0.5, max_m: float = 6.0,
                    inlier_thresh_m: float = 0.03,
                    ransac_iters: int = 300) -> dict | None:
    """Estimate camera height (z_m) and downward pitch/roll from a flat floor depth frame.

    **Calibration-time helper — nothing in the running driver calls this.** It
    is what produced the `body_mount` numbers in `config.yaml` (z=1.285 m,
    pitch=+8.0 deg, roll=-1.0 deg) from a corridor depth frame, and it is kept
    beside them so the next recalibration measures the same way rather than
    inventing a second method. The driver only ever publishes the result.

    Uses RANSAC (constrained to roughly horizontal floor normals with `normal[1] >= 0.70`)
    followed by least-squares refinement on all inliers, so corridor walls and furniture in
    the lower band cannot bias the fit.
    """
    import numpy as np

    h, w = depth_mm.shape[:2]
    r0 = int(h * 0.62) if row_start is None else int(row_start)
    c0 = int(w * col_margin_frac)
    c1 = int(w * (1.0 - col_margin_frac))
    roi = depth_mm[r0:h, c0:c1]
    ys, xs = np.nonzero((roi >= int(min_m * 1000)) & (roi <= int(max_m * 1000)))
    if len(xs) < 200:
        return None
    u = (xs + c0).astype(np.float64)
    v = (ys + r0).astype(np.float64)
    z = roi[ys, xs].astype(np.float64) / 1000.0
    x = (u - intrinsics.cx) * z / intrinsics.fx
    y = (v - intrinsics.cy) * z / intrinsics.fy
    pts = np.stack([x, y, z], axis=1)

    rng = np.random.default_rng(42)
    best_mask = None
    best_count = 0
    n_pts = len(pts)
    # Subsample for fast hypothesis scoring on large ROIs, refine on full pts
    score_pts = pts[::4] if n_pts > 8000 else pts
    for _ in range(ransac_iters):
        idx = rng.choice(n_pts, 3, replace=False)
        p0, p1, p2 = pts[idx]
        n = np.cross(p1 - p0, p2 - p0)
        nn = float(np.linalg.norm(n))
        if nn < 1e-6:
            continue
        n = n / nn
        if n[1] < 0.0:
            n = -n
        if n[1] < 0.70:  # reject walls / vertical surfaces
            continue
        d = float(np.dot(n, p0))
        if not (0.4 < d < 2.5):
            continue
        cnt = int(np.count_nonzero(np.abs(score_pts @ n - d) < inlier_thresh_m))
        if cnt > best_count:
            best_count = cnt
            best_mask = (n, d)

    if best_mask is None:
        return None
    n_init, d_init = best_mask
    mask = np.abs(pts @ n_init - d_init) < inlier_thresh_m
    if int(np.count_nonzero(mask)) < 200:
        return None

    sub = pts[mask]
    abc, _, _, _ = np.linalg.lstsq(sub, np.ones(len(sub)), rcond=None)
    norm = float(np.linalg.norm(abc))
    if norm <= 1e-8:
        return None
    normal = abc / norm  # points from camera toward floor (+Y/+Z in optical frame)
    if normal[1] < 0.0:
        normal = -normal
    height = 1.0 / norm
    residuals = np.abs(pts @ normal - height)
    mask = residuals < inlier_thresh_m
    if int(np.count_nonzero(mask)) < 200:
        return None
    # For yaw=0: z_body row of R_body_from_opt is [-cos(p)*sin(r), -cos(p)*cos(r), -sin(p)],
    # so downward unit vector -z_body in optical frame is [+cos(p)*sin(r), +cos(p)*cos(r), +sin(p)].
    pitch_rad = math.asin(max(-1.0, min(1.0, float(normal[2]))))
    roll_rad = math.atan2(float(normal[0]), float(normal[1]))
    inlier_std = float(np.std(residuals[mask]))
    return {
        "z_m": round(float(height), 4),
        "pitch_deg": round(math.degrees(pitch_rad), 2),
        "roll_deg": round(math.degrees(roll_rad), 2),
        "inliers": int(np.count_nonzero(mask)),
        "total": int(len(pts)),
        "residual_std_m": round(inlier_std, 4),
    }
