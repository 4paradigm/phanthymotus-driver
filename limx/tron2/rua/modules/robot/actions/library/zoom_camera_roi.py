"""Perception Tool: zoom_camera_roi — native-pixel close-up contact view (WAA Contact View)."""

from __future__ import annotations

from typing import Any, Dict, Tuple

from ..algorithms.visual_overlays import draw_roi_overlay
from ..base import ToolContext, ToolError, ToolModule

_WRIST_PRESETS: Dict[str, Tuple[float, float, float, float]] = {
    "finger_center": (0.20, 0.45, 0.80, 1.00),
    "center": (0.25, 0.25, 0.75, 0.75),
    "table_left": (0.05, 0.35, 0.55, 0.95),
    "table_center": (0.25, 0.35, 0.75, 0.95),
    "table_right": (0.45, 0.35, 0.95, 0.95),
}

_HEAD_PRESETS: Dict[str, Tuple[float, float, float, float]] = {
    "finger_center": (0.22, 0.40, 0.78, 0.95),
    "center": (0.25, 0.25, 0.75, 0.75),
    "table_left": (0.05, 0.45, 0.50, 0.96),
    "table_center": (0.28, 0.45, 0.72, 0.96),
    "table_right": (0.50, 0.45, 0.95, 0.96),
}


class ZoomCameraRoiTool(ToolModule):
    name = "zoom_camera_roi"
    title = "接触区高清放大"
    description = (
        "只读感知工具（不移动机械臂）：从指定相机（left_wrist / head / right_wrist）原生画面裁剪并高清放大目标局部区域（小图自动清晰放大至 ≥480px）。"
        "不含虚假中心准星（注意：腕图真实抓取位在两指黑色指垫内侧之间，而非画面几何中心）；若开启 annotate_grid=true，网格刻度直接标注原图全局 (u, v) 坐标。"
        "仅在原图看不清细节时按需调用，勿连续多次重复调用。"
    )
    kind = "perception"
    category = "vision"
    order = 50
    target_subsystem = "robot_control"
    unit_notes = "只读工具（零运动） · 归一化裁剪坐标 0.0 ~ 1.0"
    pipeline = "robot_control.cameras 原生像素 bbox 裁剪 → visual_overlays 十字/网格叠加 → 返回特写图像"
    dependencies = ["robot_control.cameras.capture_one", "algorithms.visual_overlays.draw_roi_overlay"]
    modifies_robot_state = False
    input_schema = {
        "type": "object",
        "properties": {
            "camera": {
                "type": "string",
                "enum": ["left_wrist", "head", "right_wrist"],
                "description": "要局部放大的相机名称：left_wrist（左腕）、head（头部）或 right_wrist（右腕）。",
            },
            "preset": {
                "type": "string",
                "enum": ["finger_center", "center", "table_left", "table_center", "table_right", "custom"],
                "default": "finger_center",
                "description": (
                    "快捷裁剪区域：'finger_center'（腕图两指接触区特写，默认）、'center'（画面中心）、"
                    "'table_left'/'table_center'/'table_right'（头图左/中/右桌面）、'custom'（按 x1,y1,x2,y2 自定义）。"
                ),
            },
            "x1": {
                "type": "number",
                "minimum": 0.0,
                "maximum": 0.96,
                "default": 0.25,
                "description": "仅 preset='custom' 时生效：左边界归一化坐标（0=最左，1=最右）。",
            },
            "y1": {
                "type": "number",
                "minimum": 0.0,
                "maximum": 0.96,
                "default": 0.25,
                "description": "仅 preset='custom' 时生效：上边界归一化坐标（0=最上，1=最下）。",
            },
            "x2": {
                "type": "number",
                "minimum": 0.04,
                "maximum": 1.0,
                "default": 0.75,
                "description": "仅 preset='custom' 时生效：右边界归一化坐标（必须大于 x1 + 0.04）。",
            },
            "y2": {
                "type": "number",
                "minimum": 0.04,
                "maximum": 1.0,
                "default": 0.75,
                "description": "仅 preset='custom' 时生效：下边界归一化坐标（必须大于 y1 + 0.04）。",
            },
            "annotate_grid": {
                "type": "boolean",
                "default": False,
                "description": "是否在放大图上叠加原图全局归一化 (u, v) 坐标网格（默认 false，输出无遮挡纯净放大图）。",
            },
        },
        "required": ["camera"],
        "additionalProperties": False,
    }

    async def execute(self, args: Dict[str, Any], ctx: ToolContext) -> Dict[str, Any]:
        camera = str(args["camera"])
        preset = str(args.get("preset", "finger_center"))
        annotate_grid = bool(args.get("annotate_grid", False))

        if preset == "custom":
            x1 = float(args.get("x1", 0.25))
            y1 = float(args.get("y1", 0.25))
            x2 = float(args.get("x2", 0.75))
            y2 = float(args.get("y2", 0.75))
            if x2 - x1 < 0.04 or y2 - y1 < 0.04:
                raise ToolError("custom 裁剪区宽高必须至少为 0.04（x2 > x1 + 0.04 且 y2 > y1 + 0.04）", code="invalid_bbox")
            bbox = (x1, y1, x2, y2)
        else:
            table = _HEAD_PRESETS if camera == "head" else _WRIST_PRESETS
            bbox = table.get(preset, (0.25, 0.25, 0.75, 0.75))

        meta, raw_bytes = await ctx.cameras.capture_one(camera, bbox=bbox, scale="full")
        orig_crop_size = [int(meta.get("width", 0)), int(meta.get("height", 0))]
        out_bytes, (w, h) = draw_roi_overlay(raw_bytes, annotate_grid=annotate_grid, bbox_norm=bbox)

        cam_zh = {"left_wrist": "左腕", "head": "头部", "right_wrist": "右腕"}.get(camera, camera)
        return {
            "status": "completed",
            "camera": camera,
            "preset": preset,
            "bbox_norm": [round(v, 3) for v in bbox],
            "original_crop_size": orig_crop_size,
            "crop_size": [w, h],
            "motion_sent": False,
            "message": f"已抓取{cam_zh}相机局部放大特写（{preset}，原裁剪 {orig_crop_size[0]}×{orig_crop_size[1]} → 输出 {w}×{h}）",
            "_tool_images": [
                {
                    "key": f"roi_{camera}",
                    "label": f"{cam_zh}特写 ({preset} {w}×{h})",
                    "jpeg_bytes": out_bytes,
                    "width": w,
                    "height": h,
                }
            ],
        }


def create_tool() -> ToolModule:
    return ZoomCameraRoiTool()
