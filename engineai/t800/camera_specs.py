"""Optical geometry for EngineAI T800's Odin2 LiDAR-camera.

Kept free of `rclpy` so every `motus.camera/1` declaration, K-matrix scaling
step, and Odin2 calibration YAML parser can be tested offline on a laptop.
"""
from __future__ import annotations

from dataclasses import dataclass
import math
from pathlib import Path
import re

CAMERA_ID_LEFT = "engineai/t800/odin2_left"
CAMERA_ID_RIGHT = "engineai/t800/odin2_right"
# pcd2depth_ros2_node projects LiDAR points into cam_0 (odin2_left), so depth
# shares the exact same camera identity as camera_left (required by Navi).
CAMERA_ID_DEPTH = CAMERA_ID_LEFT

DEPTH_W, DEPTH_H = 640, 480

LEFT_OPTICAL_FRAME = "odin2_camera0_optical_frame"
RIGHT_OPTICAL_FRAME = "odin2_camera1_optical_frame"
DEPTH_OPTICAL_FRAME = LEFT_OPTICAL_FRAME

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

    def for_depth(
        self,
        *,
        source_width: int | None = None,
        source_height: int | None = None,
    ) -> "Intrinsics":
        """Apply the same center crop and resize as VisionPlugin._on_depth.

        When the observed depth topic arrives at a different resolution than
        the calibration image (e.g. T800 Odin2 publishes 1600x1296 depth while
        calib.yaml records 640x544 cam_0), rescale K into the observed depth
        frame first so the center-crop and resize match `_on_depth` exactly.
        """
        src_w = int(source_width) if source_width is not None else self.width
        src_h = int(source_height) if source_height is not None else self.height
        if src_w <= 0 or src_h <= 0:
            raise ValueError(f"non-positive depth source size: {src_w}x{src_h}")
        pre_sx = src_w / self.width
        pre_sy = src_h / self.height
        fx_src = self.fx * pre_sx
        fy_src = self.fy * pre_sy
        cx_src = self.cx * pre_sx
        cy_src = self.cy * pre_sy
        left, top, w, h = depth_crop(src_w, src_h)
        sx, sy = DEPTH_W / w, DEPTH_H / h
        return Intrinsics(
            width=DEPTH_W,
            height=DEPTH_H,
            fx=fx_src * sx,
            fy=fy_src * sy,
            cx=(cx_src - left) * sx,
            cy=(cy_src - top) * sy,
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
    """Parse Odin2 calib.yaml with PyYAML while preserving duplicate keys (e.g. two `cam_0:` blocks)."""
    import yaml

    # Strip OpenCV-style `%YAML:1.0` directives that PyYAML rejects.
    cleaned = "\n".join(
        line for line in text.splitlines() if not line.lstrip().startswith("%")
    )
    root = yaml.compose(cleaned, Loader=yaml.SafeLoader)
    if not isinstance(root, yaml.MappingNode):
        return {}, []
    loader = yaml.SafeLoader("")
    try:
        top_level: dict = {}
        sections: list[tuple[str, dict]] = []
        for key_node, val_node in root.value:
            key = str(loader.construct_object(key_node, deep=True))
            val = loader.construct_object(val_node, deep=True)
            if isinstance(val, dict):
                sections.append((key, val))
            else:
                top_level[key] = val
        return top_level, sections
    finally:
        loader.dispose()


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
        if path.exists():
            print(
                f"[vision] calib_path exists but is not a regular file "
                f"(missing host bind-mount?): {path}",
                flush=True,
            )
    if target is None:
        return None, None

    try:
        text = target.read_text(encoding="utf-8")
        top_level, sections = _parse_calib_sections(text)
    except Exception as exc:
        print(f"[vision] failed to parse calib_path {target}: {exc}", flush=True)
        return None, None
    target_w = top_level.get("cam_width")
    target_h = top_level.get("cam_height")

    def _find_cam(index: int, frame_id: str) -> Intrinsics | None:
        pattern = re.compile(rf"^cam_{index}(?:_\d+_\d+)?$")
        parsed_list: list[Intrinsics] = []
        for key, block in sections:
            if pattern.match(key):
                try:
                    parsed = _parse_odin2_cam_block(block, frame_id=frame_id)
                except (ValueError, TypeError) as exc:
                    print(
                        f"[vision] ignoring invalid calibration block {key!r} in {target}: {exc}",
                        flush=True,
                    )
                    continue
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
            vendor={
                "frame_id": default_frame_id,
                "timestamp_source": "driver_receive",
            },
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
        vendor={
            "frame_id": intrinsics.frame_id,
            "serial": intrinsics.serial,
            "timestamp_source": "driver_receive",
        },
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
    intrinsics: Intrinsics | None = None,
    source_dims: tuple[int, int] | None = None,
    measured_on: str = "",
) -> list[dict]:
    """`motus.camera/1` declaration for T800 Odin2 `depth` port (640x480 zlib mm).

    Odin2 uses a wide-angle FishPoly fisheye lens, whereas Navi's 3D
    `body_mount` projection currently assumes a pinhole unprojection model
    (projecting flat floor at ~0.85 m into a false obstacle wall). Omit
    `body_mount` here so Navi uses 2D depth-band avoidance with the real
    fisheye `K`/`D`/`half_fov_rad` until fisheye 3D unprojection is supported.
    """
    from common.camera_info import build

    vendor = {
        "frame_id": DEPTH_OPTICAL_FRAME,
        "registration_to_color": "registered",
        "timestamp_source": "driver_receive",
    }
    if source_dims is not None:
        vendor["depth_source_resolution"] = [int(source_dims[0]), int(source_dims[1])]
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
    try:
        scaled = intrinsics.for_depth(
            source_width=source_dims[0] if source_dims is not None else None,
            source_height=source_dims[1] if source_dims is not None else None,
        )
    except ValueError as exc:
        return [build(
            topic=topic,
            id=CAMERA_ID_DEPTH,
            format="image/depth-zlib",
            width=DEPTH_W,
            height=DEPTH_H,
            source="unknown",
            pipeline=[CAMERA_ID_LEFT, "pcd2depth_ros2_node", CAMERA_ID_DEPTH],
            vendor={**vendor, "degrade_reason": str(exc)},
        )]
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
