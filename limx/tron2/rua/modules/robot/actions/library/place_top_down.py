"""Composite Tool: place_top_down — deterministic atomic tabletop/basket vertical placement primitive."""

from __future__ import annotations

import math
from typing import Any, Dict, List

from ..base import ToolContext, ToolModule

MAX_DESCEND_CHUNK_MM = 55.0


class PlaceTopDownTool(ToolModule):
    name = "place_top_down"
    title = "桌面垂直放置原语"
    description = (
        "夹持物体并在落点上方时，按指定距离分段下降、张爪释放、垂直撤离。"
        "请按当前支撑面、持物最低点和 TCP 姿态计算下降距离。工具不测量接触力或自动寻找支撑面。"
        "垂直俯抓时指尖比 TCP 低约 55 mm，释放后需查看最新图像核验落位。"
    )
    kind = "composite"
    category = "grasp"
    order = 61
    target_subsystem = "robot_control"
    unit_notes = "下降/释放宽度/撤离高度：毫米 (mm)"
    pipeline = "分段下降（每段至多 55 mm）→ 张爪释放 → 垂直撤离"
    dependencies = ["robot_control.move_eef_pose", "robot_control.set_gripper"]
    input_schema = {
        "type": "object",
        "properties": {
            "arm": {
                "type": "string",
                "enum": ["left", "right"],
                "description": "执行放置的手臂：left（左臂）或 right（右臂）。",
            },
            "descend_mm": {
                "type": "number",
                "minimum": 0,
                "maximum": 240,
                "default": 60,
                "description": "释放前 TCP 下降距离（mm）。请显式按实测高度填写，已在目标高度填 0。兼容旧调用，省略仍下降 60 mm。",
            },
            "release_width_mm": {
                "type": "number",
                "minimum": 30,
                "maximum": 85,
                "default": 78,
                "description": "释放物体时夹爪张开目标宽度（mm，默认 78）。",
            },
            "retreat_mm": {
                "type": "number",
                "minimum": 20,
                "maximum": 180,
                "default": 80,
                "description": "松爪后垂直上抬撤离的距离（mm，默认 80）。",
            },
        },
        "required": ["arm"],
        "additionalProperties": False,
    }

    async def execute(self, args: Dict[str, Any], ctx: ToolContext) -> Dict[str, Any]:
        controller = ctx.robot
        arm = str(args["arm"])
        descend_mm = float(args.get("descend_mm", 60.0))
        release_width_mm = float(args.get("release_width_mm", 78.0))
        retreat_mm = float(args.get("retreat_mm", 80.0))

        controller.transport.ensure_motion_ready()
        start_pose = (await controller.transport.get_move_pose())[arm]
        start_xyz = list(start_pose[:3])
        hold_q = tuple(start_pose[3:7])
        steps: List[Dict[str, Any]] = []

        contact_stopped = False
        if descend_mm > 0.5:
            n_chunks = max(1, math.ceil(descend_mm / MAX_DESCEND_CHUNK_MM))
            for c_idx in range(1, n_chunks + 1):
                frac = c_idx / n_chunks
                tgt_z = start_xyz[2] - (descend_mm / 1000.0) * frac
                dres = await controller.move_eef_pose(
                    arm=arm,
                    position_m=[start_xyz[0], start_xyz[1], tgt_z],
                    quaternion_xyzw=hold_q,
                    clip_to_workspace=True,
                    stabilize_after=(c_idx == n_chunks),
                )
                steps.append(
                    {
                        "step": f"descend_{c_idx}/{n_chunks}",
                        "status": dres.get("status"),
                        "pos_err_mm": dres.get("position_error_mm"),
                    }
                )
                if dres.get("status") == "cancelled":
                    return {"status": "cancelled", "arm": arm, "aborted_at": "descend", "steps": steps, "settled": False, "message": "放置在下探阶段取消"}
                if dres.get("status") != "completed" or dres.get("failure_reason") or dres.get("clipped"):
                    return {**dres, "status": "interrupted", "aborted_at": "descend", "steps": steps}

        release_pose = (await controller.transport.get_move_pose())[arm]
        actual_descend_mm = round((start_xyz[2] - release_pose[2]) * 1000.0, 1)

        gres = await controller.set_gripper(side=arm, opening_mm=release_width_mm)
        measured_g = ((gres.get("grippers") or {}).get(arm) or {}).get("opening_mm")
        steps.append({"step": "release_gripper", "status": gres.get("status"), "measured_opening_mm": measured_g})
        if gres.get("status") != "completed":
            return {"status": "cancelled", "arm": arm, "aborted_at": "release_gripper", "steps": steps, "settled": False, "message": "放置在张爪阶段取消"}

        rres = await controller.move_eef_pose(
            arm=arm,
            position_m=[release_pose[0], release_pose[1], release_pose[2] + retreat_mm / 1000.0],
            quaternion_xyzw=hold_q,
            clip_to_workspace=True,
            stabilize_after=True,
        )
        steps.append({"step": "retreat", "status": rres.get("status"), "pos_err_mm": rres.get("position_error_mm")})
        final_pose = (await controller.transport.get_move_pose())[arm]
        actual_retreat_mm = round((final_pose[2] - release_pose[2]) * 1000.0, 1)

        return {
            "status": rres.get("status"),
            "arm": arm,
            "actual_descend_mm": actual_descend_mm,
            "descend_contact_stopped": contact_stopped,
            "measured_opening_mm": measured_g,
            "actual_retreat_mm": actual_retreat_mm,
            "final_tcp_mm": [round(v * 1000.0, 1) for v in final_pose[:3]],
            "settled": rres.get("settled", False),
            "motion_sent": True,
            "steps": steps,
            "message": (
                f"{'左臂' if arm == 'left' else '右臂'}垂直放置回执（下降 {actual_descend_mm}mm，"
                f"释放开口 {measured_g}mm，上抬撤离 {actual_retreat_mm}mm；请结合最新图像核验物体已放稳）"
            ),
        }


def create_tool() -> ToolModule:
    return PlaceTopDownTool()
