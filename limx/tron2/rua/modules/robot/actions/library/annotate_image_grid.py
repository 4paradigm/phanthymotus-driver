"""Perception Tool: annotate_image_grid — overlays normalized (u, v) coordinate grid for VLM pointing."""

from __future__ import annotations

from typing import Any, Dict

from ..algorithms.visual_overlays import draw_coordinate_grid
from ..base import ToolContext, ToolModule


class AnnotateImageGridTool(ToolModule):
    name = "annotate_image_grid"
    title = "坐标网格视觉标注"
    description = (
        "只读感知工具（不移动机械臂）：在指定相机最新高清画面上叠加 0.1~0.9 归一化 (u, v) 坐标网格"
        "（u 从左到右 0→1，v 从上到下 0→1）并返回标注图。"
        "在调用 pixel_to_3d、move_arm_above_pixel 或 zoom_camera_roi(preset='custom') 前调用本工具，"
        "可直观读出目标物体的精确 [u, v] 坐标，避免凭空估计像素位置漂移。"
    )
    kind = "perception"
    category = "vision"
    order = 51
    target_subsystem = "robot_control"
    unit_notes = "只读工具（零运动） · 归一化坐标 u/v ∈ [0.0, 1.0]"
    pipeline = "robot_control.cameras 抓取原生高清帧 → visual_overlays 叠加归一化坐标网格 → 返回标注图"
    dependencies = ["robot_control.cameras.capture_one", "algorithms.visual_overlays.draw_coordinate_grid"]
    modifies_robot_state = False
    input_schema = {
        "type": "object",
        "properties": {
            "camera": {
                "type": "string",
                "enum": ["head", "left_wrist", "right_wrist"],
                "default": "head",
                "description": "要叠加网格的相机（默认 'head' 头部全景图）。",
            },
            "step": {
                "type": "number",
                "minimum": 0.05,
                "maximum": 0.25,
                "default": 0.1,
                "description": "网格步长（默认 0.1 即 10×10 网格；精细定位可用 0.05）。",
            },
        },
        "required": [],
        "additionalProperties": False,
    }

    async def execute(self, args: Dict[str, Any], ctx: ToolContext) -> Dict[str, Any]:
        camera = str(args.get("camera", "head"))
        step = float(args.get("step", 0.1))
        _meta, raw_bytes = await ctx.cameras.capture_one(camera, scale="full")
        out_bytes, (w, h) = draw_coordinate_grid(raw_bytes, step=step, show_center_crosshair=False)
        cam_zh = {"left_wrist": "左腕", "head": "头部", "right_wrist": "右腕"}.get(camera, camera)
        return {
            "status": "completed",
            "camera": camera,
            "grid_step": step,
            "image_size": [w, h],
            "motion_sent": False,
            "message": f"已在{cam_zh}相机画面叠加 {step} 步长归一化 (u,v) 网格（u 向右 0→1，v 向下 0→1）",
            "_tool_images": [
                {
                    "key": f"grid_{camera}",
                    "label": f"{cam_zh}坐标网格 (step={step})",
                    "jpeg_bytes": out_bytes,
                    "width": w,
                    "height": h,
                }
            ],
        }


def create_tool() -> ToolModule:
    return AnnotateImageGridTool()
