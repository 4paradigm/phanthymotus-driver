"""Math/Planning Tool: move_arm_above_pixel — 2D head-image pointing -> 3D hover directly over target."""

from __future__ import annotations

from typing import Any, Dict

from ..algorithms.camera_geometry import pixel_to_3d_on_plane
from ..base import ToolContext, ToolError, ToolModule
from ._common import execute_move_arm_to_pose, projection_height


class MoveArmAbovePixelTool(ToolModule):
    name = "move_arm_above_pixel"
    title = "指点悬停目标正上方"
    description = (
        "依赖头部标定。用归一化头图像素和所在平面高度估算 XY，移动 TCP 至上方。"
        "单平面标定只适用于原平面。该工具不测量实时深度，也不检查障碍物。"
        "默认垂直俯抓姿态，指尖比 TCP 低约 55 mm。须为指尖和持物留出净空。"
    )
    kind = "math_planning"
    category = "eef"
    order = 53
    target_subsystem = "robot_control"
    unit_notes = "输入头图归一化 u/v ∈ [0,1] · 悬停余量 mm · 夹口角 deg"
    pipeline = "头图 (u,v) → camera_geometry 3D反投影 → 分段过渡 + 180°后向俯抓航点 → 原厂 MoveP"
    dependencies = [
        "algorithms.camera_geometry.pixel_to_3d_on_plane",
        "algorithms.orientation.build_semantic_orientation",
        "algorithms.orientation.plan_orientation_waypoints",
        "robot_control.move_eef_pose",
    ]
    requires_calibration = True
    input_schema = {
        "type": "object",
        "properties": {
            "arm": {
                "type": "string",
                "enum": ["left", "right"],
                "description": "要移动的手臂：left（左臂，桌面左侧物体）或 right（右臂，桌面右侧物体）。",
            },
            "u": {
                "type": "number",
                "minimum": 0.0,
                "maximum": 1.0,
                "description": "目标物体在头部相机画面中的水平归一化坐标（0.0=最左，1.0=最右）。",
            },
            "v": {
                "type": "number",
                "minimum": 0.0,
                "maximum": 1.0,
                "description": "目标物体在头部相机画面中的垂直归一化坐标（0.0=最上，1.0=最下）。",
            },
            "surface_z_mm": {
                "type": "number",
                "minimum": -480,
                "maximum": 0,
                "description": "目标所在平面高度（base_Link Z，mm）。省略则使用已保存的标定高度，请核对与现场一致。",
            },
            "hover_clearance_mm": {
                "type": "number",
                "minimum": 30,
                "maximum": 260,
                "default": 120,
                "description": "TCP 距目标平面的高度（mm，默认 120，目标 TCP 的 Z 至多 80 mm）。垂直俯抓时需扣除约 55 mm 指尖伸出量。",
            },
            "orientation_mode": {
                "type": "string",
                "enum": ["top_down", "keep", "angled"],
                "default": "top_down",
                "description": "到达目标上方时的末端姿态模式（默认 'top_down' 垂直水平俯抓）。",
            },
            "jaw_yaw_deg": {
                "type": "number",
                "minimum": -180,
                "maximum": 180,
                "description": "可选，orientation_mode='top_down' 时的桌面两指开合角（0°=头图左右 base ±Y；90°=头图前后 base ±X；留空且已在俯抓姿态时保持当前角度）。",
            },
            "safe_transit": {
                "type": "boolean",
                "default": True,
                "description": "是否在长距离低位横移时加入抬升过渡段（默认 true）。",
            },
        },
        "required": ["arm", "u", "v"],
        "additionalProperties": False,
    }

    async def execute(self, args: Dict[str, Any], ctx: ToolContext) -> Dict[str, Any]:
        calib = ctx.calibration.load() if ctx.calibration is not None else None
        if not calib:
            raise ToolError(
                "头部相机尚未完成标定，无法执行指点移动。请先在「工具」Tab 完成头部相机标定。",
                code="calibration_required",
                http_status=400,
            )

        arm = str(args["arm"])
        u = float(args["u"])
        v = float(args["v"])
        surface_z = projection_height(args, calib)
        clearance_mm = float(args.get("hover_clearance_mm", 120.0))
        ori_mode = str(args.get("orientation_mode", "top_down"))
        jaw_yaw_deg = float(args["jaw_yaw_deg"]) if "jaw_yaw_deg" in args else None
        safe_transit = bool(args.get("safe_transit", True))

        try:
            x_mm, y_mm, z_surf_mm = pixel_to_3d_on_plane(calib, u, v, z_plane_mm=surface_z)
        except ValueError as exc:
            raise ToolError(str(exc), code="projection_error", http_status=400) from exc

        hover_z_mm = min(80.0, z_surf_mm + clearance_mm)
        res = await execute_move_arm_to_pose(
            ctx.robot,
            arm=arm,
            x_mm=x_mm,
            y_mm=y_mm,
            z_mm=hover_z_mm,
            orientation_mode=ori_mode,
            jaw_yaw_deg=jaw_yaw_deg,
            safe_transit=safe_transit,
        )
        res["queried_uv"] = [round(u, 4), round(v, 4)]
        res["projected_surface_xyz_mm"] = [x_mm, y_mm, z_surf_mm]
        res["hover_clearance_mm"] = clearance_mm
        res["planned_tcp_clearance_mm"] = round(hover_z_mm - z_surf_mm, 2)
        res["height_source"] = "explicit" if "surface_z_mm" in args else "calibration"
        return res


def create_tool() -> ToolModule:
    return MoveArmAbovePixelTool()
