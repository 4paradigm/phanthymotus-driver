"""Math/Planning Tool: rehearse_move — World Action Rehearsal visual motion preview without moving robot."""

from __future__ import annotations

import math
from typing import Any, Dict, Optional, Tuple

from ... import rotation
from ...constants import MOVE_P_BOUNDS_M
from ..algorithms.camera_geometry import project_3d_to_pixel
from ..algorithms.orientation import (
    build_semantic_orientation,
    compute_eef_delta_goal,
    describe_orientation_axes,
)
from ..algorithms.visual_overlays import draw_rehearsal_overlay
from ..base import ToolContext, ToolError, ToolModule


class RehearseMoveTool(ToolModule):
    name = "rehearse_move"
    title = "动作落点视觉预演"
    description = (
        "只读动作预演工具（不驱动机械臂，依赖头部相机标定，灵感源自 World Action Agent 2026）："
        "在真正下发移动前，预测本次增量（mode='delta'）或绝对目标（mode='absolute'）移动后的新 TCP 位置与两指开合方向，"
        "检查是否越过工作空间边界，并把当前 TCP（蓝圈）→ 预测目标落点与两指张开线（绿线）投影画到最新头图上供核验。"
        "确认落点对准目标且不碰撞篮壁后，再执行真正的移动指令。"
    )
    kind = "math_planning"
    category = "vision"
    order = 54
    target_subsystem = "robot_control"
    unit_notes = "只读预演（零物理运动） · 平移 mm · 旋转 deg"
    pipeline = "计算预测目标 TCP 与两指端点 → camera_geometry 3D→2D 投影至头图 → visual_overlays 绘制预演箭头与夹口线"
    dependencies = [
        "algorithms.orientation.compute_eef_delta_goal",
        "algorithms.orientation.build_semantic_orientation",
        "algorithms.camera_geometry.project_3d_to_pixel",
        "algorithms.visual_overlays.draw_rehearsal_overlay",
        "robot_control.cameras.capture_one",
    ]
    modifies_robot_state = False
    requires_calibration = True
    input_schema = {
        "type": "object",
        "properties": {
            "arm": {
                "type": "string",
                "enum": ["left", "right"],
                "description": "预演的手臂：left 或 right。",
            },
            "mode": {
                "type": "string",
                "enum": ["delta", "absolute"],
                "default": "delta",
                "description": "预演类型：'delta'（相对增量，配合 frame/dx_mm..rz_deg）或 'absolute'（绝对坐标，配合 x_mm/y_mm/z_mm）。",
            },
            "frame": {
                "type": "string",
                "enum": ["base", "tool"],
                "default": "base",
                "description": "仅 mode='delta' 生效：参考坐标系（base 或 tool）。",
            },
            "dx_mm": {"type": "number", "minimum": -300, "maximum": 300, "default": 0, "description": "仅 mode='delta'：X 平移增量 (mm)。"},
            "dy_mm": {"type": "number", "minimum": -300, "maximum": 300, "default": 0, "description": "仅 mode='delta'：Y 平移增量 (mm)。"},
            "dz_mm": {"type": "number", "minimum": -300, "maximum": 300, "default": 0, "description": "仅 mode='delta'：Z 平移增量 (mm)。"},
            "rx_deg": {"type": "number", "minimum": -90, "maximum": 90, "default": 0, "description": "仅 mode='delta'：绕 X 旋转增量 (deg)。"},
            "ry_deg": {"type": "number", "minimum": -90, "maximum": 90, "default": 0, "description": "仅 mode='delta'：绕 Y 旋转增量 (deg)。"},
            "rz_deg": {"type": "number", "minimum": -90, "maximum": 90, "default": 0, "description": "仅 mode='delta'：绕 Z 旋转增量 (deg)。"},
            "x_mm": {"type": "number", "minimum": 100, "maximum": 680, "default": 420, "description": "仅 mode='absolute'：目标 X (mm)。"},
            "y_mm": {"type": "number", "minimum": -650, "maximum": 650, "default": 200, "description": "仅 mode='absolute'：目标 Y (mm)。"},
            "z_mm": {"type": "number", "minimum": -480, "maximum": 120, "default": -260, "description": "仅 mode='absolute'：目标 Z (mm)。"},
            "orientation_mode": {
                "type": "string",
                "enum": ["keep", "top_down", "angled", "horizontal"],
                "default": "keep",
                "description": "仅 mode='absolute'：目标语义姿态（默认 keep）。",
            },
            "jaw_yaw_deg": {
                "type": "number",
                "minimum": -180,
                "maximum": 180,
                "default": 0,
                "description": "仅 mode='absolute' 且 orientation_mode='top_down'：桌面两指开合角 (deg)。",
            },
        },
        "required": ["arm"],
        "additionalProperties": False,
    }

    async def execute(self, args: Dict[str, Any], ctx: ToolContext) -> Dict[str, Any]:
        calib = ctx.calibration.load() if ctx.calibration is not None else None
        if not calib:
            raise ToolError(
                "头部相机尚未完成标定，无法执行动作落点视觉预演。请先在「工具」Tab 完成头部相机标定。",
                code="calibration_required",
                http_status=400,
            )

        arm = str(args["arm"])
        mode = str(args.get("mode", "delta"))
        poses = await ctx.robot.transport.get_move_pose()
        cur = poses[arm]
        cur_xyz_mm = [round(cur[0] * 1000.0, 1), round(cur[1] * 1000.0, 1), round(cur[2] * 1000.0, 1)]
        cur_q = rotation.canonical(cur[3:7])

        if mode == "delta":
            frame = str(args.get("frame", "base"))
            goal_xyz_m, goal_q = compute_eef_delta_goal(
                cur,
                frame=frame,
                dx_m=float(args.get("dx_mm", 0.0)) / 1000.0,
                dy_m=float(args.get("dy_mm", 0.0)) / 1000.0,
                dz_m=float(args.get("dz_mm", 0.0)) / 1000.0,
                rx_rad=math.radians(float(args.get("rx_deg", 0.0))),
                ry_rad=math.radians(float(args.get("ry_deg", 0.0))),
                rz_rad=math.radians(float(args.get("rz_deg", 0.0))),
            )
            tgt_xyz_mm = [round(v * 1000.0, 1) for v in goal_xyz_m]
        else:
            tgt_xyz_mm = [
                round(float(args.get("x_mm", cur_xyz_mm[0])), 1),
                round(float(args.get("y_mm", cur_xyz_mm[1])), 1),
                round(float(args.get("z_mm", cur_xyz_mm[2])), 1),
            ]
            ori_mode = str(args.get("orientation_mode", "keep"))
            if ori_mode == "keep":
                goal_q = cur_q
            else:
                goal_q, _ = build_semantic_orientation(
                    arm=arm,
                    mode=ori_mode,
                    jaw_yaw_deg=float(args.get("jaw_yaw_deg", 0.0)),
                )

        bx, by, bz = MOVE_P_BOUNDS_M[arm]
        in_bounds = (
            bx[0] <= tgt_xyz_mm[0] / 1000.0 <= bx[1]
            and by[0] <= tgt_xyz_mm[1] / 1000.0 <= by[1]
            and bz[0] <= tgt_xyz_mm[2] / 1000.0 <= bz[1]
        )
        desc = describe_orientation_axes(goal_q)

        cap_meta, head_jpeg = await ctx.cameras.capture_one("head", scale="full")
        img_w, img_h = int(cap_meta["width"]), int(cap_meta["height"])
        cur_proj = project_3d_to_pixel(calib, cur_xyz_mm, image_width=img_w, image_height=img_h)
        tgt_proj = project_3d_to_pixel(calib, tgt_xyz_mm, image_width=img_w, image_height=img_h)

        jaw_axis = desc["jaw_open_axis_in_base"]
        half_span_mm = 40.0
        f1_mm = [tgt_xyz_mm[i] + half_span_mm * jaw_axis[i] for i in range(3)]
        f2_mm = [tgt_xyz_mm[i] - half_span_mm * jaw_axis[i] for i in range(3)]
        jaw_bar_px: Optional[Tuple[Tuple[float, float], Tuple[float, float]]] = None
        try:
            p1 = project_3d_to_pixel(calib, f1_mm, image_width=img_w, image_height=img_h)
            p2 = project_3d_to_pixel(calib, f2_mm, image_width=img_w, image_height=img_h)
            jaw_bar_px = ((p1["px"], p1["py"]), (p2["px"], p2["py"]))
        except ValueError:
            jaw_bar_px = None

        overlay_bytes, (ow, oh) = draw_rehearsal_overlay(
            head_jpeg,
            cur_px=(cur_proj["px"], cur_proj["py"]),
            tgt_px=(tgt_proj["px"], tgt_proj["py"]),
            cur_label=f"{arm[0].upper()} NOW",
            tgt_label=f"{arm[0].upper()} TGT z={tgt_xyz_mm[2]:.0f}",
            jaw_bar_px=jaw_bar_px,
        )

        return {
            "status": "completed",
            "arm": arm,
            "mode": mode,
            "motion_sent": False,
            "current_tcp_mm": cur_xyz_mm,
            "predicted_tcp_mm": tgt_xyz_mm,
            "within_workspace_bounds": in_bounds,
            "predicted_pointing_down_deg": desc["pointing_down_deg"],
            "predicted_jaw_tilt_deg": desc["jaw_tilt_deg"],
            "predicted_jaw_open_axis": desc["jaw_open_axis_in_base"],
            "current_pixel_uv": [cur_proj["u"], cur_proj["v"]],
            "predicted_pixel_uv": [tgt_proj["u"], tgt_proj["v"]],
            "target_in_head_frame": tgt_proj["in_frame"],
            "message": (
                f"预演完成（未发送物理运动）：预测目标 [{tgt_xyz_mm[0]}, {tgt_xyz_mm[1]}, {tgt_xyz_mm[2]}] mm，"
                f"工作空间{'合法' if in_bounds else '超界'}，下倾 {desc['pointing_down_deg']}°，两指歪斜 {desc['jaw_tilt_deg']}°；"
                "请查看头图预演绿圈与两指线确认落点。"
            ),
            "_tool_images": [
                {
                    "key": f"rehearse_{arm}",
                    "label": f"预演落点 ({arm} z={tgt_xyz_mm[2]:.0f}mm)",
                    "jpeg_bytes": overlay_bytes,
                    "width": ow,
                    "height": oh,
                }
            ],
        }


def create_tool() -> ToolModule:
    return RehearseMoveTool()
