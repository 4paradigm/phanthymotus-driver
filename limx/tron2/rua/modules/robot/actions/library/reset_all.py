"""Composite Tool: reset_all — orchestrates vendor MoveJ -> Gripper default resets (no head motion)."""

from __future__ import annotations

from typing import Any, Dict

from ..base import ToolContext, ToolModule


class ResetAllTool(ToolModule):
    name = "reset_all"
    title = "双臂与夹爪复位"
    description = (
        "将双臂与夹爪全部复位到默认安全观测姿态：依次将双臂关节复位至默认姿态"
        "（左臂 [-40,+60,-60,-60,+30,-30,-30]°，右臂 [-40,-60,+60,-60,-30,-30,+30]°）、"
        "双夹爪完全闭合（0 mm）。无需任何参数。"
    )
    kind = "composite"
    category = "reset"
    order = 10
    target_subsystem = "robot_control"
    unit_notes = "无参数"
    pipeline = "顺序编排原厂原语：MoveJ 双臂默认关节 → Gripper 双爪闭合(0mm) → 刷新终态"
    dependencies = [
        "robot_control.reset_joints_default",
        "robot_control.reset_grippers_default",
        "robot_control.get_state",
    ]
    input_schema = {
        "type": "object",
        "properties": {},
        "required": [],
        "additionalProperties": False,
    }

    async def execute(self, _args: Dict[str, Any], ctx: ToolContext) -> Dict[str, Any]:
        controller = ctx.robot
        steps: Dict[str, Any] = {}

        joints_res = await controller.reset_joints_default("both")
        steps["joints"] = {
            "status": joints_res.get("status"),
            "settled": joints_res.get("settled", True),
            "message": joints_res.get("message", ""),
        }
        if joints_res.get("status") == "cancelled":
            state = await controller.get_state(fresh=True)
            return {
                "status": "cancelled",
                "settled": False,
                "steps": steps,
                "post_state": {"eef": state.get("eef"), "grippers": state.get("grippers")},
                "message": "双臂复位在关节阶段被取消",
            }

        grip_res = await controller.reset_grippers_default("both")
        steps["grippers"] = {
            "status": grip_res.get("status"),
            "settled": grip_res.get("settled", True),
            "message": grip_res.get("message", ""),
        }

        state = await controller.get_state(fresh=True)
        overall = "completed"
        if any(s.get("status") != "completed" for s in steps.values()):
            overall = "completed_with_warning"
        all_settled = all(bool(s.get("settled", True)) for s in steps.values())
        return {
            "status": overall,
            "settled": all_settled,
            "steps": steps,
            "post_state": {
                "eef": state.get("eef"),
                "grippers": state.get("grippers"),
            },
            "message": "已完成双臂与夹爪回默认（双臂默认关节、双夹爪闭合）",
        }


def create_tool() -> ToolModule:
    return ResetAllTool()
