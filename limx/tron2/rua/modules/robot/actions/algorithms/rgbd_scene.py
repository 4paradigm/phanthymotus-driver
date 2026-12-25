"""Short-lived RGB-D observations. Camera optical axes in mm, base_Link in mm.

Each station supplies its own rigid head registration via `<robot_data_dir>/station.json`.
The monocular DLT stored by the pixel tools has a different purpose and is never used for depth.
"""

from __future__ import annotations

import asyncio
from dataclasses import dataclass
from io import BytesIO
import time
from typing import Optional
import zlib

import numpy as np
from PIL import Image, ImageDraw

from ..base import ToolError
from .station import STATION_MISSING_MSG, StationConfig, load_station


def require(ok: bool, message: str) -> None:
    if not ok:
        raise ToolError(message, code="rgbd_unavailable", http_status=409)


def check_view(state: dict, station: Optional[StationConfig]) -> None:
    require(station is not None, STATION_MISSING_MSG)
    assert station is not None
    head = state.get("head") or {}
    tol = float(station.head_pose_tol_deg)
    require(
        bool(state.get("connected"))
        and state.get("serial") == station.robot_serial
        and not (state.get("motion") or {}).get("busy")
        and all(
            not isinstance(head.get(k), bool)
            and isinstance(head.get(k), (float, int))
            and abs(head[k] - v) <= tol
            for k, v in zip(("pitch_deg", "yaw_deg"), station.head_pose_deg)
        ),
        "需要已标定工位、静止双臂和已配准的默认头部视角",
    )


def depth_array(payload: bytes) -> np.ndarray:
    size = 480 * 640 * 2
    decoder = zlib.decompressobj()
    raw = decoder.decompress(payload, size + 1)
    require(decoder.eof and len(raw) == size, "深度尺寸错误")
    return np.frombuffer(raw, dtype="<u2").reshape(480, 640)


def project(points: np.ndarray, intrinsics: dict) -> np.ndarray:
    k = np.asarray(intrinsics["K"]).reshape(3, 3)
    k1, k2, p1, p2, k3 = intrinsics["D"][:5]
    x, y = (points[:, :2] / points[:, 2:]).T
    r = x * x + y * y
    scale = 1 + r * (k1 + r * (k2 + r * k3))
    u = x * scale + 2 * p1 * x * y + p2 * (r + 2 * x * x)
    v = y * scale + 2 * p2 * x * y + p1 * (r + 2 * y * y)
    return np.column_stack((u * k[0, 0] + k[0, 2], v * k[1, 1] + k[1, 2]))


def cloud(depth: np.ndarray, meta: dict) -> np.ndarray:
    d, ex = meta["depth_intrinsics"], meta["depth_to_color"]
    require(
        meta.get("depth_scale_m") == 0.001
        and not meta.get("depth_aligned_to_rgb")
        and not any(d["D"])
        and d["native_height"] == 480
        and d["resize_interpolation"] in ("none", "INTER_NEAREST")
        and meta["rgb_intrinsics"]["distortion_model"] == "plumb_bob",
        "未知的深度量纲、畸变或采样方式",
    )
    v, u = np.nonzero((depth > 90) & (depth < 1800))
    z = depth[v, u].astype(np.float32)
    k = np.asarray(d["native_K"]).reshape(3, 3)
    # Wrist stream is nearest-neighbour downsampled from 848 to 640.
    x = (u * d["native_width"] // 640 - k[0, 2]) / k[0, 0]
    y = (v - k[1, 2]) / k[1, 1]
    rays = np.column_stack((x * z, y * z, z))
    # ROS RealSense stores a column-major rotation. Multiplying row
    # vectors on the right uses the received row grouping as-is.
    return rays @ np.asarray(ex["rotation"]) + np.asarray(ex["translation"]) * 1000


@dataclass
class Scene:
    camera: str
    stamp: int
    jpeg: bytes
    intrinsics: dict
    xyz: np.ndarray
    optical: np.ndarray
    head_r: Optional[np.ndarray] = None
    head_t: Optional[np.ndarray] = None
    station: Optional[StationConfig] = None
    _rgb_cache: Optional[np.ndarray] = None
    _uv_cache: Optional[np.ndarray] = None

    def __post_init__(self) -> None:
        if self.station is not None:
            if self.head_r is None:
                self.head_r = self.station.head_r
            if self.head_t is None:
                self.head_t = self.station.head_t
        if self.head_r is not None:
            self.head_r = np.asarray(self.head_r, dtype=float)
        if self.head_t is not None:
            self.head_t = np.asarray(self.head_t, dtype=float)

    def rgb_array(self) -> Optional[np.ndarray]:
        if self._rgb_cache is None and self.jpeg:
            self._rgb_cache = np.asarray(Image.open(BytesIO(self.jpeg)).convert("RGB"))
        return self._rgb_cache

    def point_uv(self) -> Optional[np.ndarray]:
        if self._uv_cache is None and self.optical is not None and self.intrinsics:
            self._uv_cache = project(self.optical, self.intrinsics)
        return self._uv_cache

    @classmethod
    def decode(
        cls,
        camera: str,
        pairs,
        meta: dict,
        *,
        station: Optional[StationConfig] = None,
        head_r: Optional[np.ndarray] = None,
        head_t: Optional[np.ndarray] = None,
    ) -> "Scene":
        (stamp, w, h, jpeg, _), _ = pairs[-1]
        k = meta["rgb_intrinsics"]
        require((k["width"], k["height"]) == (w, h), "彩色图尺寸与内参不符")
        eff_r: Optional[np.ndarray] = None
        eff_t: Optional[np.ndarray] = None
        if camera == "head":
            if station is not None:
                require(
                    meta.get("serial_number") == station.camera_serial
                    and (w, h) == (640, 480)
                    and meta["depth_intrinsics"]["native_width"] == 640,
                    "头部设备或采样方式已改变",
                )
                eff_r = station.head_r
                eff_t = station.head_t
            elif head_r is not None and head_t is not None:
                require(
                    (w, h) == (640, 480) and meta["depth_intrinsics"]["native_width"] == 640,
                    "头部设备或采样方式已改变",
                )
                eff_r = np.asarray(head_r, dtype=float)
                eff_t = np.asarray(head_t, dtype=float)
            else:
                raise ToolError(STATION_MISSING_MSG, code="rgbd_unavailable", http_status=409)
        stack = np.stack([depth_array(d[1]) for _, d in pairs])
        require(len(stack) == 3, "需要三帧独立深度")
        stack.sort(axis=0)
        # Two agreeing returns suffice. Exclude 0, 65535 and unstable edges.
        lo, mid, hi = stack.astype(np.int32)
        ok = ((lo > 90) & (mid - lo <= 9)) | ((hi < 1800) & (hi - mid <= 9))
        optical = cloud(np.where(ok, mid, 0), meta)
        xyz = optical @ eff_r.T + eff_t if camera == "head" and eff_r is not None and eff_t is not None else optical
        return cls(camera, stamp, jpeg, k, xyz, optical, head_r=eff_r, head_t=eff_t, station=station)

    def pixel(self, xyz) -> np.ndarray:
        points = np.atleast_2d(xyz)
        if self.camera == "head":
            require(self.head_r is not None and self.head_t is not None, STATION_MISSING_MSG)
            points = (points - self.head_t) @ self.head_r
        return project(points, self.intrinsics)[0]

    def query(self, u: float, v: float) -> dict:
        target = np.array([u * (self.intrinsics["width"] - 1), v * (self.intrinsics["height"] - 1)])
        uv = project(self.optical, self.intrinsics)
        mask = np.sum((uv - target) ** 2, axis=1) <= 4**2
        pts = self.xyz[mask]
        depths = self.optical[mask, 2]
        result = dict(samples=len(pts), rgb_px=target.round(1).tolist(), xyz_mm=None)
        if len(pts) >= 8:
            spread = np.diff(np.percentile(depths, [10, 90]))[0]
            result["depth_spread_mm"] = round(float(spread), 1)
            if spread < 20:
                result["xyz_mm"] = np.median(pts, axis=0).round(1).tolist()
        if result["xyz_mm"] is None:
            result["warning"] = "局部深度不足或跨表面，不给出落点"
        return result

    def overlay(self, marks, lines=None) -> dict:
        image = Image.open(BytesIO(self.jpeg)).convert("RGB")
        draw = ImageDraw.Draw(image)
        for pts, color, width in lines or ():
            coords = [(int(px), int(py)) for px, py in pts]
            if len(coords) >= 2:
                draw.line(coords, fill=color, width=width)
        for text, (x, y), color in marks:
            x, y = int(x), int(y)
            draw.ellipse((x - 11, y - 11, x + 11, y + 11), outline=color, width=2)
            draw.line((x - 4, y, x + 4, y), fill=color)
            draw.line((x, y - 4, x, y + 4), fill=color)
            draw.text(
                (max(1, min(x - 14, image.width - 150)), max(0, y - 28)),
                text,
                fill=color,
                stroke_width=2,
                stroke_fill="black",
            )
        output = BytesIO()
        image.save(output, format="JPEG", quality=92)
        return dict(
            key="rgbd",
            label="RGBD · " + self.camera + " · mm",
            jpeg_bytes=output.getvalue(),
            width=image.width,
            height=image.height,
        )


async def observe(ctx, camera: str = "head") -> Scene:
    bridge = ctx.bridge
    require(bridge is not None, "RGBD 桥未配置")
    station: Optional[StationConfig] = None
    if camera == "head":
        station = load_station(getattr(ctx, "station_path", None))
        check_view(await ctx.robot.get_state(fresh=True), station)
    bridge.touch_monitor_lease(12)
    start = time.monotonic()
    pairs = []
    while time.monotonic() - start < 3.0:
        pair = bridge.latest_pair(camera, max_age=0.25)
        if pair:
            (ts, _, _, _, received), (ds, _, _) = pair
            if (
                received > start
                and abs(ts - ds) <= 25_000_000
                and (not pairs or (received > pairs[-1][0][4] and ts != pairs[-1][0][0] and ds != pairs[-1][1][0]))
            ):
                pairs.append(pair)
                if len(pairs) > 3:
                    pairs.pop(0)
                if len(pairs) == 3 and pairs[-1][0][4] - pairs[0][0][4] < 0.65:
                    break
        await asyncio.sleep(0.025)
    require(
        len(pairs) == 3 and pairs[-1][0][4] - pairs[0][0][4] < 0.65,
        "未收到三组连续、新鲜且同步的 RGBD 帧",
    )
    meta = ((bridge.get_metadata() or {}).get("cameras") or {}).get(camera)
    require(meta, "RGBD 相机参数缺失")
    try:
        scene = await asyncio.to_thread(Scene.decode, camera, pairs, meta, station=station)
        # Use monotonic reception nanoseconds so librealsense global_time slope jitter
        # never causes false non-monotonic timestamp rejections between observations.
        scene.stamp = max(int(pairs[-1][0][4] * 1e9), 1)
    except ToolError:
        raise
    except (KeyError, TypeError, ValueError, zlib.error) as exc:
        raise ToolError("RGBD 数据或标定无效", code="rgbd_invalid") from exc
    if camera == "head":
        check_view(await ctx.robot.get_state(fresh=True), station)
    require(time.monotonic() - pairs[-1][0][4] < 0.8, "RGBD 观测过期")
    return scene
