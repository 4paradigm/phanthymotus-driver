"""Composite Tool: pick_top_down — deterministic atomic tabletop vertical grasp primitive."""

from __future__ import annotations

import math
from typing import Any, Dict, List

from ..algorithms.orientation import (
    build_semantic_orientation,
    describe_orientation_axes,
    plan_orientation_waypoints,
)
from ..base import ToolContext, ToolError, ToolModule

MAX_DESCEND_CHUNK_MM = 55.0


class PickTopDownTool(ToolModule):
    name = "pick_top_down"
    title = "桌面垂直俯抓原语"
    description = (
        "已对准物体上方时执行垂直俯抓。必须指定 target_z_mm 或 descend_mm。"
        "目标为 TCP 高度，垂直俯抓时指尖比 TCP 低约 55 mm，须依据当前支撑面与物体尺寸留出余量。"
        "调整姿态、预张开、分段下探、按 0 mm 闭合、尝试采集腕图并上抬。"
        "contact_likely 仅由开口推断，需核验物体是否随爪移动。"
    )
    kind = "composite"
    category = "grasp"
    order = 60
    target_subsystem = "robot_control"
    unit_notes = "TCP 高度、下探、抬起与开口用 mm，夹口角度用 deg"
    pipeline = "调整俯抓姿态 → 张爪 → 分段下探 → 0 mm 闭合 → 采集腕图 → 上抬"
    dependencies = [
        "algorithms.orientation.build_semantic_orientation",
        "algorithms.orientation.plan_orientation_waypoints",
        "robot_control.move_eef_pose",
        "robot_control.set_gripper",
        "robot_control.cameras.capture_one",
    ]
    input_schema = {
        "type": "object",
        "properties": {
            "arm": {
                "type": "string",
                "enum": ["left", "right"],
                "description": "执行抓取的手臂：left（左臂）或 right（右臂）。",
            },
            "target_z_mm": {
                "type": "number",
                "minimum": -430,
                "maximum": -240,
                "description": (
                    "目标 TCP 绝对高度（base_Link Z，mm），优先于 descend_mm。"
                    "垂直俯抓时按指尖约在 TCP 下方 55 mm 估算指尖高度，勿直接填桌面 Z。"
                ),
            },
            "descend_mm": {
                "type": "number",
                "minimum": 5,
                "maximum": 240,
                "description": "未传 target_z_mm 时必填。从转姿后的 TCP 向下移动的距离（mm），需核对指尖至支撑面的余量。",
            },
            "jaw_yaw_deg": {
                "type": "number",
                "minimum": -180,
                "maximum": 180,
                "description": (
                    "可选：期望桌面两指开合角（度；0°=头图左右 base ±Y，90°=头图前后 base ±X）。"
                    "若当前夹爪已处于垂直水平俯抓且角度已对齐，可不传以保持当前夹口角度。"
                ),
            },
            "open_width_mm": {
                "type": "number",
                "minimum": 25,
                "maximum": 85,
                "default": 80,
                "description": "下探前的预张开宽度（mm，默认 80）。",
            },
            "grasp_width_mm": {
                "type": "number",
                "minimum": 0,
                "maximum": 50,
                "default": 0,
                "description": "旧版兼容参数，可省略。即使提供其他值，抓取仍统一以 0 mm 闭合。",
            },
            "lift_mm": {
                "type": "number",
                "minimum": 0,
                "maximum": 180,
                "default": 70,
                "description": "试抬高度（mm，默认 70）。缺少夹持迹象时最多回抬 35 mm。",
            },
        },
        "required": ["arm"],
        "additionalProperties": False,
    }

    @classmethod
    def _descent(cls, args, start_z_mm):
        key = "target_z_mm" if "target_z_mm" in args else "descend_mm"
        value = args.get(key)
        limits = cls.input_schema["properties"][key]
        if (
            isinstance(value, bool)
            or not isinstance(value, (int, float))
            or not limits["minimum"] <= value <= limits["maximum"]
        ):
            raise ToolError("请根据最新观测提供有效 target_z_mm 或 descend_mm", code="invalid_arguments")
        goal = value if key == "target_z_mm" else start_z_mm - value
        if not math.isfinite(start_z_mm) or goal > start_z_mm or goal < cls.input_schema["properties"]["target_z_mm"]["minimum"]:
            raise ToolError("目标高度超过当前 TCP 或低于俯抓范围，请核对指尖和支撑面", code="invalid_arguments")
        return goal, start_z_mm - goal

    async def execute(self, args: Dict[str, Any], ctx: ToolContext) -> Dict[str, Any]:
        if "target_z_mm" not in args and "descend_mm" not in args:
            raise ToolError("俯抓需指定 target_z_mm 或 descend_mm，未下发动作", code="invalid_arguments")
        controller = ctx.robot
        arm = str(args["arm"])
        open_width_mm = float(args.get("open_width_mm", 80.0))
        grasp_width_mm = 0.0  # Legacy grasp_width_mm inputs never override a full close.
        lift_mm = float(args.get("lift_mm", 70.0))
        has_explicit_yaw = "jaw_yaw_deg" in args

        controller.transport.ensure_motion_ready()
        steps: List[Dict[str, Any]] = []

        # Step 1: Ensure vertical top-down level orientation before descending.
        cur_poses = await controller.transport.get_move_pose()
        cur_arm = cur_poses[arm]
        goal_z_mm, descend_mm = self._descent(args, cur_arm[2] * 1000.0)
        cur_desc = describe_orientation_axes(cur_arm[3:7])
        already_top_down = cur_desc["pointing_down_deg"] >= 80.0 and cur_desc["jaw_tilt_deg"] <= 10.0

        if has_explicit_yaw or not already_top_down:
            yaw = float(args["jaw_yaw_deg"]) if has_explicit_yaw else 0.0
            try:
                target_q, meta = build_semantic_orientation(arm, "top_down", jaw_yaw_deg=yaw)
            except ValueError as exc:
                raise ToolError(str(exc), code="invalid_orientation") from exc
            wps = plan_orientation_waypoints(
                arm, cur_arm[3:7], target_q, use_rear_branch=True, target_cam_yaw_deg=meta["cam_yaw_deg"]
            )
            anchor_xyz = list(cur_arm[:3])
            for idx_w, wp_q in enumerate(wps):
                is_last_w = idx_w == len(wps) - 1
                ores = await controller.move_eef_pose(
                    arm=arm,
                    position_m=anchor_xyz,
                    quaternion_xyzw=wp_q,
                    clip_to_workspace=False,
                    stabilize_after=is_last_w,
                )
                steps.append({"step": f"orient_{idx_w + 1}", "status": ores.get("status"), "ang_err_deg": ores.get("angle_error_deg")})
                if ores.get("status") != "completed":
                    return {
                        "status": ores.get("status", "completed_with_warning"),
                        "arm": arm,
                        "aborted_at": "orient",
                        "steps": steps,
                        "settled": bool(ores.get("settled", True)),
                        "failure_reason": ores.get("failure_reason"),
                        "recovery_hint": "请先核对实测姿态、工作空间和周围障碍，重新选择转姿位置。",
                        "message": f"俯抓前转姿未完全到位：{ores.get('message', '')}",
                    }
            cur_poses = await controller.transport.get_move_pose()
            cur_arm = cur_poses[arm]
            goal_z_mm, descend_mm = self._descent(args, cur_arm[2] * 1000.0)

        # Step 2: Ensure gripper is opened to pre-grasp width.
        state_now = await controller.get_state(fresh=True)
        cur_open = ((state_now.get("grippers") or {}).get(arm) or {}).get("opening_mm")
        if cur_open is None or float(cur_open) < open_width_mm - 3.0:
            gres_open = await controller.set_gripper(side=arm, opening_mm=open_width_mm)
            steps.append({"step": "open_gripper", "status": gres_open.get("status"), "target_mm": open_width_mm})
            if gres_open.get("status") != "completed":
                return {"status": "cancelled", "arm": arm, "aborted_at": "open_gripper", "steps": steps, "settled": False, "message": "抓取在张爪阶段取消"}

        # Step 3: Segmented descent from the measured, post-orientation TCP.
        start_xyz = list(cur_arm[:3])
        hold_q = tuple(cur_arm[3:7])
        contact_stopped = False
        if descend_mm > 1.0:
            n_chunks = max(1, math.ceil(descend_mm / MAX_DESCEND_CHUNK_MM))
            for c_idx in range(1, n_chunks + 1):
                frac = c_idx / n_chunks
                tgt_z = start_xyz[2] - (descend_mm / 1000.0) * frac
                is_last_c = c_idx == n_chunks
                dres = await controller.move_eef_pose(
                    arm=arm,
                    position_m=[start_xyz[0], start_xyz[1], tgt_z],
                    quaternion_xyzw=hold_q,
                    clip_to_workspace=False,
                    stabilize_after=is_last_c,
                )
                steps.append(
                    {
                        "step": f"descend_{c_idx}/{n_chunks}",
                        "status": dres.get("status"),
                        "pos_err_mm": dres.get("position_error_mm"),
                        "failure_reason": dres.get("failure_reason"),
                    }
                )
                if dres.get("status") == "cancelled":
                    return {"status": "cancelled", "arm": arm, "aborted_at": "descend", "steps": steps, "settled": False, "message": "抓取在下探阶段取消"}
                if (
                    dres.get("status") != "completed"
                    or dres.get("failure_reason")
                    or dres.get("clipped")
                    or not dres.get("target_reached")
                    or not dres.get("settled")
                ):
                    return {**dres, "status": "interrupted", "aborted_at": "descend", "steps": steps}

        lowest_pose = (await controller.transport.get_move_pose())[arm]
        lowest_z_mm = round(lowest_pose[2] * 1000.0, 1)
        actual_descend_mm = round((start_xyz[2] - lowest_pose[2]) * 1000.0, 1)

        # Step 4: Close gripper & read contact feedback.
        gres_close = await controller.set_gripper(side=arm, opening_mm=grasp_width_mm)
        measured_g = ((gres_close.get("grippers") or {}).get(arm) or {}).get("opening_mm")
        contact_likely = bool((gres_close.get("contact_likely") or {}).get(arm, False))
        steps.append(
            {
                "step": "close_gripper",
                "status": gres_close.get("status"),
                "target_mm": grasp_width_mm,
                "measured_opening_mm": measured_g,
                "contact_likely": contact_likely,
            }
        )
        if gres_close.get("status") != "completed":
            return {"status": "cancelled", "arm": arm, "aborted_at": "close_gripper", "steps": steps, "settled": False, "message": "抓取在闭爪阶段取消"}

        # Capture diagnostic wrist close-up right at lowest closed position BEFORE lifting.
        bottom_images: List[Dict[str, Any]] = []
        wrist_cam = f"{arm}_wrist"
        arm_zh = "左臂" if arm == "left" else "右臂"
        try:
            wmeta, wbytes = await ctx.cameras.capture_one(wrist_cam, scale="full")
            bottom_images.append(
                {
                    "key": f"pick_bottom_{arm}",
                    "label": f"{arm_zh}闭爪最低点腕图 (z={lowest_z_mm}mm, 爪={measured_g}mm)",
                    "jpeg_bytes": wbytes,
                    "width": wmeta.get("width"),
                    "height": wmeta.get("height"),
                }
            )
        except Exception:
            pass

        # Step 5: Limit retreat if the opening does not suggest a hold.
        obvious_empty = (not contact_likely) and (measured_g is not None) and (float(measured_g) <= grasp_width_mm + 2.5)
        effective_lift_mm = lift_mm if contact_likely and measured_g is not None else min(lift_mm, 35.0)
        lifted_pose = lowest_pose
        lres = gres_close
        if effective_lift_mm > 0.5:
            lres = await controller.move_eef_pose(
                arm=arm,
                position_m=[lowest_pose[0], lowest_pose[1], lowest_pose[2] + effective_lift_mm / 1000.0],
                quaternion_xyzw=hold_q,
                clip_to_workspace=True,
                stabilize_after=True,
            )
            steps.append({"step": "lift", "status": lres.get("status"), "pos_err_mm": lres.get("position_error_mm")})
            lifted_pose = (await controller.transport.get_move_pose())[arm]

        actual_lift_mm = round((lifted_pose[2] - lowest_pose[2]) * 1000.0, 1)
        diagnosis = None
        if obvious_empty:
            diagnosis = "疑似空闭。请核对闭爪腕图、指尖高度和当前物体位置，再决定是否重试。"

        out: Dict[str, Any] = {
            "status": "empty_grasp" if obvious_empty and lres.get("status") == "completed" else lres.get("status"),
            "arm": arm,
            "requested_target_z_mm": round(goal_z_mm, 1),
            "lowest_tcp_z_mm": lowest_z_mm,
            "actual_descend_mm": actual_descend_mm,
            "descend_contact_stopped": contact_stopped,
            "target_grasp_width_mm": grasp_width_mm,
            "measured_opening_mm": measured_g,
            "contact_likely": contact_likely,
            "actual_lift_mm": actual_lift_mm,
            "final_tcp_mm": [round(v * 1000.0, 1) for v in lifted_pose[:3]],
            "settled": lres.get("settled", False),
            "motion_sent": True,
            "steps": steps,
            "message": (
                f"{arm_zh}俯抓回执（最低到达 z={lowest_z_mm}mm，下探 {actual_descend_mm}mm，"
                f"闭合目标 0 mm，实测 {measured_g}mm，contact_likely={contact_likely}，抬起 {actual_lift_mm}mm）"
                + (f"。{diagnosis}" if diagnosis else "；请结合最新图像核验物体已随夹爪离桌。")
            ),
        }
        if args.get("grasp_width_mm", 0):
            out["ignored_grasp_width_mm"] = args["grasp_width_mm"]
        if diagnosis:
            out["diagnosis"] = diagnosis
        if bottom_images:
            out["_tool_images"] = bottom_images
        return out


def create_tool() -> ToolModule:
    return PickTopDownTool()
