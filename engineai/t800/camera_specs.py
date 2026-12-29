"""Optical and mounting geometry for EngineAI T800's Odin2 LiDAR-camera.

Kept free of `rclpy` so every `motus.camera/1` declaration, K-matrix scaling
step, Odin2 calibration YAML parser, and rigid `motus.camera_mount/1` transform
can be tested offline on a laptop.
"""
from __future__ import annotations

from dataclasses import dataclass
import math
from pathlib import Path
import re
import sys

for _parent in Path(__file__).resolve().parents:
    if (_parent / "common").is_dir():
        if str(_parent) not in sys.path:
            sys.path.append(str(_parent))
        break

CAMERA_ID_LEFT = "engineai/t800/odin2_left"
CAMERA_ID_RIGHT = "engineai/t800/odin2_right"
# pcd2depth_ros2_node projects LiDAR points into cam_0 (odin2_left), so depth
# shares the exact same camera identity as camera_left (required by Navi).
CAMERA_ID_DEPTH = CAMERA_ID_LEFT

DEPTH_W, DEPTH_H = 640, 480

LEFT_OPTICAL_FRAME = "odin2_camera0_optical_frame"
RIGHT_OPTICAL_FRAME = "odin2_camera1_optical_frame"
DEPTH_OPTICAL_FRAME = LEFT_OPTICAL_FRAME

CLOCK_ID = "host_realtime"
CLOCK_DOMAIN_ID = "t800_orin"
MOUNT_SCHEMA = "motus.camera_mount/1"
MOUNT_EPOCH = "1"
MOUNT_VERSION = "1"

# Static mount for T800's Odin2 LiDAR-camera in ground-projected base_link
# (+X forward, +Y left, +Z up; positive pitch tilts the optical axis downward).
# Measured on standing T800 (2026-12-29):
#   - x = 0.10 m, y = 0.0 m: operator-checked lens offset from body centerline
#   - z = 1.62 m: tape-measured eye/Odin2 lens center height above floor
#   - pitch = 12.7 deg, roll = 1.3 deg: RANSAC floor-plane fit in camera0
#     optical frame (7,861 floor inliers, RMS 10.7 mm, flat within +-1 cm
#     across 0.8..5.5 m). Keep accuracy_validated=False until cross-validated
#     against known-distance obstacles in live Navi view.
DEFAULT_BODY_MOUNT = {
    "x": 0.10,
    "y": 0.0,
    "z": 1.62,
    "pitch_deg": 12.7,
    "roll_deg": 1.3,
    "yaw_deg": 0.0,
    "parent_frame": "base_link",
    "origin": "ground_projected",
    "source": "measured_and_floor_fit",
    "accuracy_validated": False,
}

DEFAULT_CALIB_PATHS = (
    "/home/ubuntu/odin-depth-ws/calib.yaml",
)


def depth_crop(width: int, height: int) -> tuple[int, int, int, int]:
    """Pixel window (left, top, width, height) before the 640x480 resize."""
    w = min(width, max(1, height * DEPTH_W // DEPTH_H))
    h = min(height, max(1, width * DEPTH_H // DEPTH_W))
    return (width - w) // 2, (height - h) // 2, w, h


@dataclass(frozen=True)
class Intrinsics:
    width: int
    height: int
    fx: float
    fy: float
    cx: float
    cy: float
    coeffs: tuple[float, ...] = (0.0, 0.0, 0.0, 0.0)
    distortion_model: str = "pinhole"
    frame_id: str = LEFT_OPTICAL_FRAME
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
            raise ValueError(
                f"principal point ({self.cx}, {self.cy}) outside {self.width}x{self.height}"
            )

    @classmethod
    def from_dict(cls, data: dict, *, default_frame_id: str = LEFT_OPTICAL_FRAME) -> "Intrinsics":
        return cls(
            width=int(data["width"]),
            height=int(data["height"]),
            fx=float(data["fx"]),
            fy=float(data["fy"]),
            cx=float(data["cx"]),
            cy=float(data["cy"]),
            coeffs=tuple(float(c) for c in data.get("coeffs", data.get("D", (0.0, 0.0, 0.0, 0.0)))),
            distortion_model=str(data.get("distortion_model", "pinhole")),
            frame_id=str(data.get("frame_id", default_frame_id)),
            serial=str(data.get("serial", "")),
        )

    def for_depth(self) -> "Intrinsics":
        """Apply the same center crop and resize as VisionPlugin._on_depth."""
        left, top, w, h = depth_crop(self.width, self.height)
        sx, sy = DEPTH_W / w, DEPTH_H / h
        return Intrinsics(
            width=DEPTH_W,
            height=DEPTH_H,
            fx=self.fx * sx,
            fy=self.fy * sy,
            cx=(self.cx - left) * sx,
            cy=(self.cy - top) * sy,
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


def _normalize_distortion_model(raw: str | None) -> str:
    lowered = str(raw or "").strip().lower()
    if "fish" in lowered or "kannala" in lowered:
        return "fisheye"
    if "equidistant" in lowered:
        return "equidistant"
    if lowered in ("pinhole", "plumb_bob", "radtan", "rational_polynomial", ""):
        return "pinhole"
    return "unknown"


def _parse_odin2_cam_block(block: dict, *, frame_id: str) -> Intrinsics | None:
    if not isinstance(block, dict):
        return None
    width = block.get("image_width") or block.get("width")
    height = block.get("image_height") or block.get("height")
    if width is None or height is None:
        res = block.get("resolution")
        if isinstance(res, (list, tuple)) and len(res) >= 2:
            width, height = res[0], res[1]

    fx = block.get("fx") if block.get("fx") is not None else block.get("A11")
    fy = block.get("fy") if block.get("fy") is not None else block.get("A22")
    cx = block.get("cx") if block.get("cx") is not None else block.get("u0")
    cy = block.get("cy") if block.get("cy") is not None else block.get("v0")
    if None in (fx, fy, cx, cy):
        intr = block.get("intrinsics")
        if isinstance(intr, (list, tuple)) and len(intr) >= 4:
            fx, fy, cx, cy = intr[0], intr[1], intr[2], intr[3]
        elif isinstance(block.get("K"), (list, tuple)) and len(block["K"]) == 9:
            k = block["K"]
            fx, fy, cx, cy = k[0], k[4], k[2], k[5]

    if None in (width, height, fx, fy, cx, cy):
        return None

    raw_coeffs = block.get("distortion_coeffs") or block.get("D") or block.get("coeffs")
    if raw_coeffs is not None:
        coeffs = tuple(float(c) for c in raw_coeffs)
    elif any(k in block for k in ("k2", "k3", "k4", "k5")):
        coeffs = tuple(
            float(block[k]) for k in ("k2", "k3", "k4", "k5", "k6", "k7") if k in block
        )
    else:
        coeffs = (0.0, 0.0, 0.0, 0.0)
    model = _normalize_distortion_model(
        block.get("distortion_model") or block.get("camera_model") or block.get("cam_model")
    )
    return Intrinsics(
        width=int(width),
        height=int(height),
        fx=float(fx),
        fy=float(fy),
        cx=float(cx),
        cy=float(cy),
        coeffs=coeffs,
        distortion_model=model,
        frame_id=frame_id,
    )


def _parse_calib_sections(text: str) -> tuple[dict, list[tuple[str, dict]]]:
    """Parse Odin2 calib.yaml preserving duplicate section keys (e.g. two `cam_0:` blocks)."""
    import ast
    top_level: dict = {}
    sections: list[tuple[str, dict]] = []
    current: dict | None = None
    for raw_line in text.splitlines():
        line = raw_line.split("#", 1)[0].rstrip()
        if not line.strip() or line.strip().startswith("%"):
            continue
        indent = len(line) - len(line.lstrip(" "))
        stripped = line.strip()
        if ":" not in stripped:
            continue
        key, val = stripped.split(":", 1)
        key, val = key.strip(), val.strip()
        if indent == 0:
            if not val:
                current = {}
                sections.append((key, current))
            else:
                current = None
                try:
                    top_level[key] = ast.literal_eval(val)
                except Exception:
                    top_level[key] = val.strip("'\"")
        elif current is not None and val:
            try:
                current[key] = ast.literal_eval(val)
            except Exception:
                current[key] = val.strip("'\"")
    return top_level, sections


def load_odin2_calibration(calib_path: str | Path | None = None) -> tuple[Intrinsics | None, Intrinsics | None]:
    """Load (left, right) Odin2 intrinsics from calib.yaml, matching cam_width x cam_height."""
    candidates: list[Path] = []
    if calib_path:
        candidates.append(Path(calib_path))
    else:
        candidates.extend(Path(p) for p in DEFAULT_CALIB_PATHS)

    target: Path | None = None
    for path in candidates:
        if path.is_file():
            target = path
            break
    if target is None:
        return None, None

    text = target.read_text(encoding="utf-8")
    top_level, sections = _parse_calib_sections(text)
    target_w = top_level.get("cam_width")
    target_h = top_level.get("cam_height")

    def _find_cam(index: int, frame_id: str) -> Intrinsics | None:
        pattern = re.compile(rf"^cam_{index}(?:_\d+_\d+)?$")
        parsed_list: list[Intrinsics] = []
        for key, block in sections:
            if pattern.match(key):
                parsed = _parse_odin2_cam_block(block, frame_id=frame_id)
                if parsed is not None:
                    parsed_list.append(parsed)
        if not parsed_list:
            return None
        if isinstance(target_w, int) and isinstance(target_h, int):
            for item in parsed_list:
                if item.width == target_w and item.height == target_h:
                    return item
        return parsed_list[0]

    return _find_cam(0, LEFT_OPTICAL_FRAME), _find_cam(1, RIGHT_OPTICAL_FRAME)


def _matmul3(a, b):
    return [
        [sum(a[i][k] * b[k][j] for k in range(3)) for j in range(3)]
        for i in range(3)
    ]


def body_from_optical_matrix(
    x_m: float,
    y_m: float,
    z_m: float,
    pitch_rad: float,
    roll_rad: float = 0.0,
    yaw_rad: float = 0.0,
) -> list[list[float]]:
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


def build_static_body_mount(
    *,
    topic: str,
    child_frame: str = DEPTH_OPTICAL_FRAME,
    mount_cfg: dict | None = None,
    clock_id: str = CLOCK_ID,
) -> dict:
    """Build a `motus.camera_mount/1` static ground-projected mount declaration."""
    cfg = {**DEFAULT_BODY_MOUNT, **(mount_cfg or {})}
    pitch_rad = math.radians(float(cfg["pitch_deg"]))
    roll_rad = math.radians(float(cfg.get("roll_deg", 0.0)))
    yaw_rad = math.radians(float(cfg.get("yaw_deg", 0.0)))
    mat = body_from_optical_matrix(
        float(cfg["x"]),
        float(cfg["y"]),
        float(cfg["z"]),
        pitch_rad=pitch_rad,
        roll_rad=roll_rad,
        yaw_rad=yaw_rad,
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
        "source": str(cfg.get("source", "estimated")),
        "accuracy_validated": bool(cfg.get("accuracy_validated", False)),
        "matrix": mat,
    }
    if cfg.get("origin"):
        mount["origin"] = str(cfg["origin"])
    return mount


def _declare_image_port(
    topic: str,
    camera_id: str,
    intrinsics: Intrinsics | None,
    *,
    default_frame_id: str,
    measured_on: str = "",
) -> dict:
    from common.camera_info import build

    if intrinsics is None:
        return build(
            topic=topic,
            id=camera_id,
            format="image/jpeg",
            source="unknown",
            pipeline=[camera_id],
            vendor={"frame_id": default_frame_id},
        )
    return build(
        topic=topic,
        id=camera_id,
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
        pipeline=[camera_id],
        vendor={"frame_id": intrinsics.frame_id, "serial": intrinsics.serial},
    )


def declare_camera(
    left_topic: str,
    right_topic: str,
    *,
    left_intrinsics: Intrinsics | None = None,
    right_intrinsics: Intrinsics | None = None,
    measured_on: str = "",
) -> list[dict]:
    """`motus.camera/1` declarations for T800 Odin2 stereo `camera` ports."""
    return [
        _declare_image_port(
            left_topic,
            CAMERA_ID_LEFT,
            left_intrinsics,
            default_frame_id=LEFT_OPTICAL_FRAME,
            measured_on=measured_on,
        ),
        _declare_image_port(
            right_topic,
            CAMERA_ID_RIGHT,
            right_intrinsics,
            default_frame_id=RIGHT_OPTICAL_FRAME,
            measured_on=measured_on,
        ),
    ]


def declare_depth(
    topic: str,
    *,
    body_mount_topic: str,
    intrinsics: Intrinsics | None = None,
    mount_cfg: dict | None = None,
    measured_on: str = "",
) -> list[dict]:
    """`motus.camera/1` declaration for T800 Odin2 `depth` port (640x480 zlib mm)."""
    from common.camera_info import build

    mount = build_static_body_mount(
        topic=body_mount_topic,
        child_frame=DEPTH_OPTICAL_FRAME,
        mount_cfg=mount_cfg,
    )
    vendor = {
        "frame_id": DEPTH_OPTICAL_FRAME,
        "registration_to_color": "registered",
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
            id=CAMERA_ID_DEPTH,
            format="image/depth-zlib",
            width=DEPTH_W,
            height=DEPTH_H,
            source="unknown",
            pipeline=[CAMERA_ID_LEFT, "pcd2depth_ros2_node", CAMERA_ID_DEPTH],
            vendor=vendor,
        )]
    scaled = intrinsics.for_depth()
    return [build(
        topic=topic,
        id=CAMERA_ID_DEPTH,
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
        pipeline=[CAMERA_ID_LEFT, "pcd2depth_ros2_node", CAMERA_ID_DEPTH],
        vendor=vendor,
    )]
