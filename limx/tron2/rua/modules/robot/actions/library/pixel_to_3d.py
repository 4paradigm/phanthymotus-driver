"""Perception Tool: pixel_to_3d — head-camera normalized (u, v) -> base_Link 3D [x, y, z] (mm)."""

from __future__ import annotations

from typing import Any, Dict

from ...constants import MOVE_P_BOUNDS_M
from ..algorithms.camera_geometry import pixel_to_3d_on_plane
from ..algorithms.visual_overlays import draw_point_marker
from ..base import ToolContext, ToolError, ToolModule
from ._common import projection_height


def _in_arm_bounds(arm: str, x_mm: float, y_mm: float, z_mm: float) -> bool:
    bx, by, bz = MOVE_P_BOUNDS_M[arm]
    x, y, z = x_mm / 1000.0, y_mm / 1000.0, z_mm / 1000.0
    return (bx[0] <= x <= bx[1]) and (by[0] <= y <= by[1]) and (bz[0] <= z <= bz[1])


class PixelTo3DTool(ToolModule):
    name = "pixel_to_3d"
    title = "头图像素转 3D 坐标"
    description = (
        "只读。将归一化头图像素 [u,v] 投影到给定水平面，估算 base_Link 三维坐标。"
        "需头部标定。未指定高度时使用标定文件中保存的高度，调用前核对其与目标平面一致。"
        "单平面标定只适用于原平面。实时深度请用 inspect_tabletop。"
    )
    kind = "perception"
    category = "vision"
    order = 52
    target_subsystem = "robot_control"
    unit_notes = "只读工具（零运动） · 输入 u/v ∈ [0,1] · 输出 base_Link 毫米 (mm)"
    pipeline = "读取头部标定投影矩阵 P → 射线与水平面 z=surface_z 求交 → 输出 base_Link [x,y,z] mm + 头图标注回执"
    dependencies = [
        "algorithms.camera_geometry.pixel_to_3d_on_plane",
        "algorithms.visual_overlays.draw_point_marker",
        "robot_control.cameras.capture_one",
    ]
    modifies_robot_state = False
    requires_calibration = True
    input_schema = {
        "type": "object",
        "properties": {
            "u": {
                "type": "number",
                "minimum": 0.0,
                "maximum": 1.0,
                "description": "头部相机画面中的水平归一化坐标（0.0=最左，1.0=最右）。",
            },
            "v": {
                "type": "number",
                "minimum": 0.0,
                "maximum": 1.0,
                "description": "头部相机画面中的垂直归一化坐标（0.0=最上，1.0=最下）。",
            },
            "surface_z_mm": {
                "type": "number",
                "minimum": -480,
                "maximum": 0,
                "description": "目标点所在平面高度（base_Link Z，mm）。省略则使用已保存的标定高度。",
            },
            "mark_on_image": {
                "type": "boolean",
                "default": True,
                "description": "是否在头图上画十字红圈标出该点并返回确认图（默认 true）。",
            },
        },
        "required": ["u", "v"],
        "additionalProperties": False,
    }

    async def execute(self, args: Dict[str, Any], ctx: ToolContext) -> Dict[str, Any]:
        calib = ctx.calibration.load() if ctx.calibration is not None else None
        if not calib:
            raise ToolError(
                "头部相机尚未完成标定，无法执行 2D→3D 反投影。请先在「工具」Tab 点击「头部相机标定」采集 6 组 TCP 对应点并求解。",
                code="calibration_required",
                http_status=400,
            )

        u = float(args["u"])
        v = float(args["v"])
        surface_z = projection_height(args, calib)
        mark = bool(args.get("mark_on_image", True))

        try:
            x_mm, y_mm, z_mm = pixel_to_3d_on_plane(calib, u, v, z_plane_mm=surface_z)
        except ValueError as exc:
            raise ToolError(str(exc), code="projection_error", http_status=400) from exc

        recommended_arm = "left" if y_mm >= 0.0 else "right"
        out: Dict[str, Any] = {
            "status": "completed",
            "input_uv": [round(u, 4), round(v, 4)],
            "base_xyz_mm": [x_mm, y_mm, z_mm],
            "calibration_model": calib.get("model_type"),
            "calibration_rmse_px": calib.get("rmse_px"),
            "left_reachable": _in_arm_bounds("left", x_mm, y_mm, z_mm),
            "right_reachable": _in_arm_bounds("right", x_mm, y_mm, z_mm),
            "recommended_arm": recommended_arm,
            "motion_sent": False,
            "height_source": "explicit" if "surface_z_mm" in args else "calibration",
            "message": f"头图 ({u:.3f}, {v:.3f}) 投影至指定平面的估计坐标 [{x_mm:.1f}, {y_mm:.1f}, {z_mm:.1f}] mm（参考 {recommended_arm} 臂，范围判断未检查逆解与碰撞）",
        }

        if mark:
            _meta, raw_bytes = await ctx.cameras.capture_one("head", scale="full")
            marked_bytes, (w, h) = draw_point_marker(
                raw_bytes,
                u,
                v,
                label=f"[{x_mm:.0f}, {y_mm:.0f}, {z_mm:.0f}]mm",
            )
            out["_tool_images"] = [
                {
                    "key": "pixel3d_head",
                    "label": f"头图定位 ({u:.2f},{v:.2f})→[{x_mm:.0f},{y_mm:.0f}]mm",
                    "jpeg_bytes": marked_bytes,
                    "width": w,
                    "height": h,
                }
            ]
        return out


def create_tool() -> ToolModule:
    return PixelTo3DTool()
