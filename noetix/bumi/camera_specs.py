"""Bumi's camera outputs, as data — `motus.camera/1`.

Separate from `device.py` for one reason: that module imports `rclpy`, which
does not exist on a laptop, so anything living in it can only be tested on a
robot. These numbers are exactly the kind that must **not** reach a robot
unchecked — a field of view wrong by a factor of 1.6 is what made r1_sz refuse
doorways while its depth map reported clear ahead. A skipped test is the silent
failure this format was written against, one level up.

Same shape as `loco_servo.build_descriptor()`: pure functions over constants,
loadable and assertable on their own.

── why the datasheet is the fallback and not the answer ─────────────────────

Bumi's camera is an Intel RealSense D435i, which knows its own intrinsics and
will hand them over on request. `SPECS` below is only what to say before the
pipeline has started — and it is *not* simply the manual's numbers for the
colour port, because the manual's numbers do not describe what this driver
publishes.

The D435i's RGB sensor is 16:9 and `_camera_subprocess` opens it at 640x480,
which is 4:3. That mode keeps the vertical field and **crops horizontally**, so
the real horizontal angle is narrower than the 69.4 deg on the datasheet. Using
the datasheet value would understate nothing and overstate the width of the
world by about a third — an authoritative-looking wrong number, which is the
precise failure `common/camera_info.py` exists to prevent. So the colour
fallback is derived from the datasheet by the aspect ratio the driver actually
opens, and says `source: "manual"` rather than `"vendor-spec"`, because it is an
arithmetic step past anything Intel published.

The published depth port is not the raw depth lens. `_camera_subprocess` runs
`rs.align(rs.stream.color)`, so every depth sample is registered onto the RGB
pixel grid. Its output geometry and stable camera identity must consequently be
the RGB port's; the raw depth-lens intrinsics remain diagnostic data only.
"""
from __future__ import annotations

import math

# Intel's published fields of view for the D435i, full angle, in degrees.
# RGB 69.4 x 42.5. The raw depth lens is 87 x 58, but its image is never
# published: depth is registered to the RGB optical plane first.
_RGB_FULL_H_DEG = 69.4
_RGB_FULL_V_DEG = 42.5

# What `_camera_subprocess` opens. Both streams, same resolution — but only one
# of them is native to its sensor's aspect ratio.
_WIDTH = 640
_HEIGHT = 480


def _half(full_deg: float) -> float:
    return math.radians(full_deg) / 2.0


def _cropped_half_h(full_h_deg: float, full_v_deg: float) -> float:
    """The horizontal half angle left after a 16:9 sensor is opened at 4:3.

    The mode preserves the vertical field, so the *sensor* half-width in
    normalised image plane units shrinks by the ratio of the two aspect ratios.
    Done in tangent space because that is where a pinhole projection is linear —
    halving an angle is not the same as halving the width it subtends, and this
    is a wide enough lens for the difference to matter.
    """
    tan_v = math.tan(_half(full_v_deg))
    tan_h_native = math.tan(_half(full_h_deg))
    # The native sensor's aspect, recovered from its own two angles rather than
    # assumed to be exactly 16:9 — Intel's published pair is not exactly that.
    native_aspect = tan_h_native / tan_v
    target_aspect = _WIDTH / _HEIGHT
    return math.atan(tan_v * min(native_aspect, target_aspect))


# **Fallbacks only.** `declare()` prefers the intrinsics the RealSense reports at
# runtime; these are what the card can answer before the camera has started, so
# that a consumer can refuse or degrade at `start` rather than discovering the
# problem one frame at a time.
#
# `distortion_model` stays `unknown` in both. The angles here come from a
# datasheet and an aspect-ratio argument, neither of which says anything about
# how either lens behaves towards the edges of the frame; declaring `pinhole` on
# that evidence would be a guess wearing a different field name.
SPECS = {
    "camera": {
        "id": "noetix/bumi/camera_color",
        "pipeline": ["noetix/bumi/camera_color"],
        "width": _WIDTH, "height": _HEIGHT,
        "half_fov_rad": _cropped_half_h(_RGB_FULL_H_DEG, _RGB_FULL_V_DEG),
        "half_fov_v_rad": _half(_RGB_FULL_V_DEG),
        "source": "manual",
        "vendor": {"note": "Intel D435i 手册标称 RGB 69.4x42.5 度，但那是 16:9 传感器的"
                           "全幅；驱动开的是 640x480（4:3），保垂直裁水平，所以水平角比"
                           "手册窄。这里是按宽高比换算出来的，不是量出来的 —— 相机一起来"
                           "就会被运行时内参顶掉。"},
    },
    "depth": {
        # This is intentionally the same identity as the color output. `id`
        # names the optical coordinate system a consumer joins through; after
        # RealSense registration both outputs use the RGB pixel rays.
        "id": "noetix/bumi/camera_color",
        "pipeline": ["noetix/bumi/camera_depth_sensor",
                     "realsense/align-to-color",
                     "noetix/bumi/camera_color"],
        "width": _WIDTH, "height": _HEIGHT,
        "half_fov_rad": _cropped_half_h(_RGB_FULL_H_DEG, _RGB_FULL_V_DEG),
        "half_fov_v_rad": _half(_RGB_FULL_V_DEG),
        "source": "manual",
        "vendor": {"note": "原始深度流来自 D435i 的深度镜头，但驱动在发布前用 "
                           "rs.align(rs.stream.color) 把它重投影到 RGB 像素网格。"
                           "因此这个输出声明 RGB 的几何；相机起来后会被 RGB "
                           "运行时内参顶掉。",
                   "depth_aligned_to": "color"},
    },
    "camera_preview": {
        # Keep this identity and unknown geometry even while stabilization is
        # off: consumers may cache declarations across a runtime toggle.
        "id": "noetix/bumi/camera_color/stabilized",
        "pipeline": ["noetix/bumi/camera_color",
                     "noetix/bumi/preview-stabilization",
                     "noetix/bumi/camera_color/stabilized"],
        "width": _WIDTH, "height": _HEIGHT,
        "source": "unknown",
        "vendor": {"note": "仅供观看的 RGB 预览，防抖可能逐帧改变像素映射与裁剪。"
                           "静态几何未知，不能复用原始 RGB 内参，也没有配对的防抖深度流。"
                           "防抖关闭时仍保留独立 ID 和 unknown 声明。"},
    },
}

# `_camera_subprocess` prints one line with this prefix once the pipeline is up.
# The parent's existing stdout-forwarding thread recognises it. A marker rather
# than a new pipe or a file: the channel already exists, and anything written to
# it also stays in `docker logs`, which is where somebody debugging a wrong
# field of view will look first.
INTRINSICS_MARKER = "[camera_subprocess] INTRINSICS "
STABILIZATION_MARKER = "[camera_subprocess] STABILIZATION "

# Tool → RealSense stream whose static geometry it preserves. The preview
# deliberately has no entry: raw intrinsics do not describe its dynamic warp.
_STREAM_OF_TOOL = {"camera": "color", "depth": "depth"}


def parse_camera_line(line: str, marker: str) -> dict:
    """A camera payload from a forwarded log line, or `{}`.

    Returns `{}` for anything unparseable rather than raising: this runs on the
    thread that forwards the camera's stdout, and a malformed line must not take
    that thread down and with it every subsequent camera log.
    """
    import json

    if not isinstance(line, str):
        return {}
    index = line.find(marker)
    if index < 0:
        return {}
    try:
        payload = json.loads(line[index + len(marker):])
    except Exception:                                         # noqa: BLE001
        return {}
    return payload if isinstance(payload, dict) else {}


def parse_intrinsics_line(line: str) -> dict:
    return parse_camera_line(line, INTRINSICS_MARKER)


def intrinsic_matrix(intrinsics):
    """Return row-major RGB intrinsics for both declaration and preview projection."""
    fx, fy, cx, cy = (intrinsics.get(k) for k in ('fx', 'fy', 'ppx', 'ppy'))
    if (all(isinstance(v, (int, float)) and not isinstance(v, bool) and math.isfinite(v)
            for v in (fx, fy, cx, cy)) and fx > 0 and fy > 0):
        return [float(fx), 0., float(cx), 0., float(fy), float(cy), 0., 0., 1.]


def _from_intrinsics(spec: dict, intrinsics: dict) -> dict:
    """A `build()` keyword set from one RealSense `rs.intrinsics`.

    `K` rather than an angle, because `resolve_half_fov` prefers it and should:
    a calibration matrix is solved from many observations, an angle beside it is
    usually a tape measure and some trigonometry. The angle is not computed here
    at all — deriving it and shipping both would create two numbers that can
    disagree, which is the thing `resolve_half_fov`'s precedence rule exists to
    settle rather than something to reproduce on the producing side.
    """
    width = intrinsics.get("width")
    height = intrinsics.get("height")
    matrix = intrinsic_matrix(intrinsics)
    if matrix is None or not all(isinstance(v, (int, float)) and not isinstance(v, bool)
                                 and v > 0 for v in (width, height)):
        return {}

    coeffs = intrinsics.get("coeffs") or []
    try:
        coeffs = [float(c) for c in coeffs]
    except (TypeError, ValueError):
        coeffs = []
    model_name = str(intrinsics.get("model") or "")
    # RealSense's own model names (`brown_conrady`, `inverse_brown_conrady`,
    # `modified_brown_conrady`, `none`, ...) are not the enum this format
    # accepts, and mapping them by guesswork would put a claim in a field that
    # consumers act on. All-zero coefficients mean the stream is already
    # rectified, which *is* the pinhole case and is the one worth stating;
    # anything else stays `unknown` with the vendor's own name recorded beside
    # it, so the next person can decide with the name in front of them.
    rectified = bool(coeffs) and all(abs(c) < 1e-9 for c in coeffs)
    if rectified or model_name in ("none", ""):
        model = "pinhole"
    else:
        model = "unknown"

    vendor = dict(spec.get("vendor") or {})
    vendor["realsense_distortion_model"] = model_name or "unspecified"
    return {
        "width": int(width),
        "height": int(height),
        "distortion_model": model,
        "D": coeffs or None,
        "K": matrix,
        "half_fov_rad": None,
        "half_fov_v_rad": None,
        "source": "derived-from-K",
        "measured_on": "RealSense D435i, 运行时内参",
        "vendor": vendor,
    }


# Measured camera-to-body transform (10 deg downward pitch, 0.9 m height above
# the ground-projected base_link origin), translation in metres and rotation in
# xyzw. Optical +Z maps to [cos(10 deg), 0, -sin(10 deg)].
DEFAULT_CAMERA_TO_BODY = {
    "translation": [0.0, 0.0, 0.9],
    "quaternion": [-0.54167522, 0.54167522, -0.454519478, 0.454519478],
}


def frame_time(frame):
    """SDK milliseconds and clock domain, before any host-time mapping."""
    return float(frame.get_timestamp()), str(frame.get_frame_timestamp_domain()).rsplit(".", 1)[-1]


def _convert_frame(frame, clock_map, received_ns: int) -> int:
    """Map a RealSense frame's source timestamp (ms) into `host_realtime` ns."""
    source_ms, domain = frame_time(frame)
    return clock_map.convert(source_ms, domain, received_ns)


def map_frame_stamp_ns(frame, clock_map, received_ns: int) -> int | None:
    """Map a RealSense frame's source timestamp (ms) into `host_realtime` ns.

    Reuses `visual_odometry_contract.ClockMap` so the public `camera`/`depth`
    topics honestly satisfy `timestamp_semantics: "source_capture_mapped"`.
    Returns `None` if the frame's source timestamp or domain is invalid,
    duplicated, out of order, or drifted (never resets the offset to relabel
    an offending frame with arrival time).

    A loop publishing frames wants `CaptureClock` instead: a bare `ClockMap`
    never recovers from a fault that invalidates the mapping itself.
    """
    try:
        return _convert_frame(frame, clock_map, received_ns)
    except Exception:
        return None


class CaptureClock:
    """One stream's `ClockMap`, with the recovery and accounting a loop needs.

    `ClockMap` keeps its domain and offset after a failed conversion, which is
    right for one bad frame and wrong for a fault that invalidates the mapping:
    a timestamp domain that changes (librealsense falls back to `system_time`
    when frame metadata is unavailable, and a USB re-enumeration restarts the
    device clock) or a hardware-clock offset that has drifted past the
    transport window makes **every later frame** fail the same way. Dropping
    those frames silently left the public `camera`/`depth` topics dead for good
    while the capture loop still counted frames at full rate and `info()` still
    said `running` -- no publisher, no error, nothing in any log.

    `visual_inputs.py` already handles this for the odometry branch by building
    a fresh `ClockMap` and rotating its epoch. This does the same for the public
    streams, but only after `_MAX_CONSECUTIVE_DROPS` frames in a row, so a
    single late frame is dropped (and not used to re-estimate the offset, which
    would bake its transport delay into every stamp afterwards).
    """

    #: Faults that invalidate the mapping, not just the frame that hit them.
    _MAPPING_FAULTS = ("domain changed", "clock reset", "drift", "transport delay")
    #: ~1/3 s at 30 Hz: long enough that one jittered frame never re-anchors.
    _MAX_CONSECUTIVE_DROPS = 10

    def __init__(self, name: str):
        from visual_odometry_contract import ClockMap

        self._new_map = ClockMap
        self.name = name
        self._map = ClockMap()
        self.dropped = 0
        self.consecutive = 0
        self.re_anchors = 0
        self.last_reason: str | None = None

    @property
    def offset(self):
        return self._map.offset

    def adopt_offset(self, other: "CaptureClock") -> None:
        """Anchor this stream on another's offset, as `visual_inputs` does.

        Both streams come out of one frameset, so anchoring each on its own
        first frame would erase their real relative skew and replace it with a
        constant bias between the two published topics.
        """
        if self._map.offset is None and other.offset is not None:
            self._map.offset = other.offset

    def map(self, frame, received_ns: int):
        """Return `(stamp_ns, None)`, or `(None, reason)` for a dropped frame."""
        try:
            stamp_ns = _convert_frame(frame, self._map, received_ns)
        except Exception as exc:                              # noqa: BLE001
            reason = " ".join(str(exc).split())[:200]
            self.dropped += 1
            self.consecutive += 1
            self.last_reason = reason
            if (self.consecutive >= self._MAX_CONSECUTIVE_DROPS
                    and any(fault in reason for fault in self._MAPPING_FAULTS)):
                self._map = self._new_map()
                self.re_anchors += 1
                self.consecutive = 0
            return None, reason
        self.consecutive = 0
        return stamp_ns, None


def _rigid_matrix_from_pose(pose: dict) -> list[list[float]] | None:
    """Convert {translation: [x,y,z], quaternion: [x,y,z,w]} into a rigid 4x4."""
    if not isinstance(pose, dict):
        return None
    t = pose.get("translation")
    q = pose.get("quaternion")
    if (not isinstance(t, (list, tuple)) or len(t) != 3
            or not isinstance(q, (list, tuple)) or len(q) != 4):
        return None
    try:
        tx, ty, tz = (float(v) for v in t)
        qx, qy, qz, qw = (float(v) for v in q)
    except (TypeError, ValueError):
        return None
    if not all(math.isfinite(v) for v in (tx, ty, tz, qx, qy, qz, qw)):
        return None
    norm = math.sqrt(qx * qx + qy * qy + qz * qz + qw * qw)
    if not math.isclose(norm, 1.0, rel_tol=0.0, abs_tol=1e-4):
        return None
    x, y, z, w = qx / norm, qy / norm, qz / norm, qw / norm
    return [
        [1.0 - 2.0 * (y * y + z * z), 2.0 * (x * y - z * w), 2.0 * (x * z + y * w), tx],
        [2.0 * (x * y + z * w), 1.0 - 2.0 * (x * x + z * z), 2.0 * (y * z - x * w), ty],
        [2.0 * (x * z - y * w), 2.0 * (y * z + x * w), 1.0 - 2.0 * (x * x + y * y), tz],
        [0.0, 0.0, 0.0, 1.0],
    ]


def build_static_body_mount(
    namespace: str,
    mount_config: dict | None = None,
    *,
    body_frame: str = "base_link",
    epoch: str = "configured_mount_v1",
) -> dict | None:
    """Build a static `motus.camera_mount/1` declaration for Navi 3D projection."""
    ns = (namespace or "").strip("/")
    if not ns:
        return None
    pose = DEFAULT_CAMERA_TO_BODY if mount_config is None else mount_config
    matrix = _rigid_matrix_from_pose(pose)
    if matrix is None:
        return None
    mount = {
        "schema": "motus.camera_mount/1",
        "topic": f"/{ns}/camera/body_mount",
        "parent_frame": body_frame,
        "child_frame": f"{ns}_rgb_optical",
        "mode": "static",
        "length_unit": "m",
        "transform_direction": "body_from_camera",
        "source": "configured_mount",
        "version": "configured_mount_v1",
        "epoch": epoch,
        "status": "available",
        "reason": None,
        "accuracy_validated": False,
        "matrix": matrix,
    }
    if body_frame == "base_link":
        mount["origin"] = "ground_projected"
    return mount


def declare(
    tool_name: str,
    topic: str,
    fmt: str,
    intrinsics: dict = None,
    *,
    namespace: str | None = None,
    mount_config: dict | None = None,
    body_frame: str = "base_link",
    epoch: str | None = None,
) -> list:
    """This port's optics, for the camera tool's `info()`.

    A declaration, not runtime state — answerable whether or not the camera is
    streaming, which is what lets a consumer refuse or degrade at start instead
    of discovering the problem one frame at a time. `intrinsics` is the payload
    `parse_intrinsics_line` recovered, keyed by RealSense stream name; when the
    stream this port publishes is in there, it wins over the constants above.
    """
    from common.camera_info import build

    spec = SPECS.get(tool_name)
    if not spec:
        return []

    fields = {
        "width": spec.get("width"),
        "height": spec.get("height"),
        "half_fov_rad": spec.get("half_fov_rad"),
        "half_fov_v_rad": spec.get("half_fov_v_rad"),
        "source": spec.get("source", "unknown"),
        "measured_on": spec.get("measured_on", ""),
        "vendor": dict(spec.get("vendor") or {}),
    }
    stream_name = _STREAM_OF_TOOL.get(tool_name)
    stream = (intrinsics or {}).get(stream_name) if stream_name else None
    if isinstance(stream, dict):
        runtime = _from_intrinsics(spec, stream)
        if runtime:
            fields.update(runtime)

    ns = (namespace or "").strip("/")
    if ns:
        vendor = dict(fields.get("vendor") or {})
        vendor.update(
            clock_id="host_realtime",
            timestamp_semantics="source_capture_mapped",
            clock_reference={
                "domain_id": ns,
                "clock_id": "host_realtime",
                "timestamp_basis": "host_realtime",
            },
        )
        # Preview shares the color timestamp, but its warp can change both
        # frame_id and geometry at runtime. Only RGB-D has a static mount.
        if stream_name:
            vendor["frame_id"] = f"{ns}_rgb_optical"
            mount = build_static_body_mount(
                ns, mount_config, body_frame=body_frame,
                epoch=epoch or "configured_mount_v1",
            )
            if mount is not None:
                vendor["body_mount"] = mount
        fields["vendor"] = vendor

    return [build(topic=topic, format=fmt, id=spec["id"],
                  pipeline=spec.get("pipeline") or [spec["id"]], **fields)]
