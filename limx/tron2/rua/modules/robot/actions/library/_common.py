"""Shared reusable base classes for symmetric left/right arm & gripper tool modules."""

from __future__ import annotations

import math
from typing import Any, Dict, List, Optional

from ... import rotation
from ...constants import GRIPPER_MAX_OPENING_MM
from ...controller import POSE_TOL_ANG_RAD
from ..algorithms.orientation import (
    build_semantic_orientation,
    compute_eef_delta_goal,
    describe_orientation_axes,
    plan_orientation_waypoints,
)
from ..base import ToolContext, ToolError, ToolModule

MAX_EEF_STEP_MM = 300.0
MAX_EEF_ROT_DEG = 90.0


def _merge_motion_sent(previous: Optional[bool], current: Optional[bool]) -> Optional[bool]:
    """Only report no motion if every stage explicitly reported no send."""
    if previous is True or current is True:
        return True
    if previous is False and current is False:
        return False
    return None


def projection_height(args, calib):
    """Use an explicit plane or the recorded calibration, never a guessed height."""
    height = args.get("surface_z_mm")
    if height is None:
        height = calib.get("default_table_z_mm")
        if height is None and calib.get("model_type") == "planar_homography":
            height = calib.get("plane_z_mm")
    if isinstance(height, bool) or not isinstance(height, (int, float)) or not math.isfinite(height):
        raise ToolError("缺少有效投影平面高度，请提供 surface_z_mm", code="invalid_arguments")
    return float(height)


class GripperControlToolBase(ToolModule):
    """Direct gripper control, keeping arbitrary openings for release and setup."""

    side: str = "left"
    kind = "primitive"
    category = "gripper"
    target_subsystem = "robot_control"
    unit_notes = "开口宽度：毫米 (mm)，范围 0 ~ 85 mm"

    def __init__(self, *, enabled: bool = True) -> None:
        side_zh = "左臂" if self.side == "left" else "右臂"
        self.name = f"control_{self.side}_gripper"
        self.title = f"{side_zh}夹爪控制"
        self.description = (
            f"控制{side_zh}二指夹爪。所有抓取统一用 opening_mm=0 闭合到最窄。"
            "预张开、释放或手动调试可指定 0 至 85 mm。"
            "contact_likely 仅根据闭合时的开口偏差推断，需复核物体是否随夹爪移动。"
        )
        self.pipeline = f"opening_mm (0~85) → 线性映射原厂行程 → robot_control.set_gripper({self.side}) 停稳闭环"
        self.dependencies = ["robot_control.set_gripper"]
        self.input_schema = {
            "type": "object",
            "properties": {
                "opening_mm": {
                    "type": "number",
                    "minimum": 0,
                    "maximum": GRIPPER_MAX_OPENING_MM,
                    "description": f"{side_zh}夹爪开口（mm）。抓取固定传 0，张开最大 85，释放、调试可指定中间值。",
                }
            },
            "required": ["opening_mm"],
            "additionalProperties": False,
        }
        super().__init__(enabled=enabled)

    async def execute(self, args: Dict[str, Any], ctx: ToolContext) -> Dict[str, Any]:
        opening_mm = float(args["opening_mm"])
        res = await ctx.robot.set_gripper(side=self.side, opening_mm=opening_mm)
        measured = (res.get("grippers") or {}).get(self.side) or {}
        return {
            "status": res.get("status", "completed"),
            "side": self.side,
            "target_opening_mm": res.get("target_opening_mm", opening_mm),
            "measured_opening_mm": measured.get("opening_mm"),
            "target_reached": res.get("target_reached"),
            "settled": res.get("settled", True),
            "contact_likely": (res.get("contact_likely") or {}).get(self.side, False),
            "motion_sent": res.get("motion_sent", True),
            "elapsed_s": res.get("elapsed_s"),
            "message": res.get("message", ""),
        }


class MoveEefDeltaToolBase(ToolModule):
    """Transforms LLM-friendly `base`/`tool` relative deltas (mm/deg) into vendor MoveP target poses."""

    arm: str = "left"
    kind = "math_planning"
    category = "eef"
    target_subsystem = "robot_control"
    unit_notes = "平移：毫米 (mm, -300~300) · 旋转：度 (deg, -90~90, 右手定则轴角)"

    def __init__(self, *, enabled: bool = True) -> None:
        arm_zh = "左臂" if self.arm == "left" else "右臂"
        tcp_frame = f"MoveP_{self.arm}_TCP"
        self.name = f"move_{self.arm}_eef"
        self.title = f"{arm_zh}末端增量移动"
        self.description = (
            f"按相对增量控制{arm_zh}末端执行器（{tcp_frame}）的平移与微调旋转（以当前 TCP 为中心）。"
            "平移单位为毫米（mm），旋转单位为度（deg，遵循右手定则的轴角旋转增量，并非直接加减欧拉角 rpy_deg）；不移动或旋转的轴必须填 0。"
            f"切换垂直俯抓、斜俯抓或水平侧抓时可用 set_{self.arm}_eef_orientation。"
            "base 系 +X 前、+Y 左、+Z 上。tool 系 -Z 指尖朝向，±Y 两指开合方向，指尖在 TCP 前约 55 mm。"
            "回执中核对 target_reached、settled 与 clipped，结合新图检查实际结果。"
        )
        self.pipeline = (
            f"相对增量(frame/mm/deg) → algorithms.orientation 坐标与四元数变换 → "
            f"robot_control.move_eef_pose({self.arm}, clip) 原厂 MoveP 闭环"
        )
        self.dependencies = ["algorithms.orientation.compute_eef_delta_goal", "robot_control.move_eef_pose"]
        self.input_schema = {
            "type": "object",
            "properties": {
                "frame": {
                    "type": "string",
                    "enum": ["base", "tool"],
                    "description": (
                        "参考坐标系：'base'（基座固定系：+X 前/+Y 左/+Z 上，平移推荐用 base）或 "
                        f"'tool'（{arm_zh}当前夹爪局部系：-Z 指尖前、+Y 腕图左/两指开合轴、+X 腕图上，旋转强烈推荐用 tool）。"
                    ),
                },
                "dx_mm": {
                    "type": "number",
                    "minimum": -MAX_EEF_STEP_MM,
                    "maximum": MAX_EEF_STEP_MM,
                    "description": "沿 X 轴相对平移增量（mm，不移动填 0；base 系 +X 向前；tool 系 +X 向腕图上方/相机侧）。",
                },
                "dy_mm": {
                    "type": "number",
                    "minimum": -MAX_EEF_STEP_MM,
                    "maximum": MAX_EEF_STEP_MM,
                    "description": "沿 Y 轴相对平移增量（mm，不移动填 0；base 系 +Y 向左；tool 系 +Y 向腕图左侧/两指开合轴方向）。",
                },
                "dz_mm": {
                    "type": "number",
                    "minimum": -MAX_EEF_STEP_MM,
                    "maximum": MAX_EEF_STEP_MM,
                    "description": "沿 Z 轴相对平移增量（mm，不移动填 0；base 系 +Z 向上/-Z 向下；tool 系 -Z 沿指尖前插/+Z 沿手腕后退）。",
                },
                "rx_deg": {
                    "type": "number",
                    "minimum": -MAX_EEF_ROT_DEG,
                    "maximum": MAX_EEF_ROT_DEG,
                    "description": (
                        "绕 X 轴相对旋转增量（度，右手定则轴角，不旋转填 0）。"
                        "tool 系：+ 指尖向腕图左侧偏摆，- 向右侧偏摆；"
                        "base 系：从机器人身后往前看 + 顺时针侧倾（右侧下压），- 逆时针侧倾。"
                    ),
                },
                "ry_deg": {
                    "type": "number",
                    "minimum": -MAX_EEF_ROT_DEG,
                    "maximum": MAX_EEF_ROT_DEG,
                    "description": (
                        "绕 Y 轴相对旋转增量（度，右手定则轴角，不旋转填 0）。"
                        "tool 系（俯抓常用）：+ 指尖向腕图下方低头下倾（增大 pointing_down_deg，更垂直向下），- 向腕图上方抬头；"
                        "base 系：指尖朝前时 + 向下低头、- 向上抬头。"
                    ),
                },
                "rz_deg": {
                    "type": "number",
                    "minimum": -MAX_EEF_ROT_DEG,
                    "maximum": MAX_EEF_ROT_DEG,
                    "description": (
                        "绕 Z 轴相对旋转增量（度，右手定则轴角，不旋转填 0）。"
                        "tool 系（对齐夹口常用）：指尖朝向不变，绕自身轴自转两指开合方向（+ 从手腕看逆时针转 / 摆正腕图与对齐物体短边，- 顺时针转）；"
                        "base 系：从头图正上方俯视 + 逆时针向左水平偏航，- 顺时针向右偏航。"
                    ),
                },
            },
            "required": ["frame", "dx_mm", "dy_mm", "dz_mm", "rx_deg", "ry_deg", "rz_deg"],
            "additionalProperties": False,
        }
        super().__init__(enabled=enabled)

    async def execute(self, args: Dict[str, Any], ctx: ToolContext) -> Dict[str, Any]:
        controller = ctx.robot
        controller.transport.ensure_motion_ready()

        frame = str(args["frame"])
        dx_mm = float(args["dx_mm"])
        dy_mm = float(args["dy_mm"])
        dz_mm = float(args["dz_mm"])
        rx_deg = float(args["rx_deg"])
        ry_deg = float(args["ry_deg"])
        rz_deg = float(args["rz_deg"])

        cur_poses = await controller.transport.get_move_pose()
        goal_xyz, goal_q = compute_eef_delta_goal(
            cur_poses[self.arm],
            frame=frame,
            dx_m=dx_mm / 1000.0,
            dy_m=dy_mm / 1000.0,
            dz_m=dz_mm / 1000.0,
            rx_rad=math.radians(rx_deg),
            ry_rad=math.radians(ry_deg),
            rz_rad=math.radians(rz_deg),
        )
        res = await controller.move_eef_pose(
            arm=self.arm,
            position_m=goal_xyz,
            quaternion_xyzw=goal_q,
            clip_to_workspace=True,
            stabilize_after=True,
        )
        out: Dict[str, Any] = {
            "status": res.get("status", "completed"),
            "arm": self.arm,
            "frame": frame,
            "requested_delta": {
                "dx_mm": dx_mm,
                "dy_mm": dy_mm,
                "dz_mm": dz_mm,
                "rx_deg": rx_deg,
                "ry_deg": ry_deg,
                "rz_deg": rz_deg,
            },
            "measured_translation_mm": res.get("measured_translation_mm"),
            "position_error_mm": res.get("position_error_mm"),
            "angle_error_deg": res.get("angle_error_deg"),
            "clipped": res.get("clipped", False),
            "target_reached": res.get("target_reached"),
            "settled": res.get("settled", True),
            "motion_sent": res.get("motion_sent", True),
            "actual_eef": res.get("actual"),
            "elapsed_s": res.get("elapsed_s"),
            "message": res.get("message", ""),
        }
        if res.get("failure_reason"):
            out["failure_reason"] = res["failure_reason"]
        if res.get("recovery_hint"):
            out["recovery_hint"] = res["recovery_hint"]
        return out


class SetEefOrientationToolBase(ToolModule):
    """Semantic grasp orientation math + TRON2 180° rear-branch symmetry + waypoint routing -> MoveP."""

    arm: str = "left"
    kind = "math_planning"
    category = "orientation"
    target_subsystem = "robot_control"
    unit_notes = "语义模式：top_down / angled / horizontal · 角度：度 (deg)"

    def __init__(self, *, enabled: bool = True) -> None:
        arm_zh = "左臂" if self.arm == "left" else "右臂"
        self.name = f"set_{self.arm}_eef_orientation"
        self.title = f"{arm_zh}末端语义姿态设定"
        self.description = (
            f"在当前 TCP 位置调整{arm_zh}末端姿态。"
            "top_down 垂直俯抓，jaw_yaw_deg 指定两指开合方向。angled 斜俯抓，horizontal 水平侧抓。"
            "转动前确认夹爪和腕部周围有空间，指尖沿工具 -Z 方向伸出 TCP 约 55 mm。"
            "姿态规划考虑了腕关节限位，请根据实测位姿和回执确认是否到位。"
        )
        self.pipeline = (
            "语义模式(mode/jaw_yaw) → algorithms.orientation 180°后向对称与避限位航点规划 → "
            f"顺序调用 robot_control.move_eef_pose({self.arm}) 原厂 MoveP"
        )
        self.dependencies = [
            "algorithms.orientation.build_semantic_orientation",
            "algorithms.orientation.plan_orientation_waypoints",
            "robot_control.move_eef_pose",
        ]
        self.input_schema = {
            "type": "object",
            "properties": {
                "mode": {
                    "type": "string",
                    "enum": ["top_down", "angled", "horizontal"],
                    "description": (
                        "目标抓取姿态模式：'top_down'（垂直正向下俯抓，pointing_down_deg=90° 且两指水平，桌面/篮内抓取首选）、"
                        "'angled'（斜向下俯抓，默认 60° 且两指水平）、'horizontal'（水平侧抓，0°）。"
                    ),
                },
                "jaw_yaw_deg": {
                    "type": "number",
                    "minimum": -180,
                    "maximum": 180,
                    "default": 0,
                    "description": (
                        "仅 mode='top_down' 时生效：两指在桌面水平面内的开合方向角（度，默认 0）。"
                        "0°=两指沿头图左右(base ±Y)开合（夹竖放物体）；"
                        "90°或-90°=两指沿头图前后(base ±X)开合（夹左右横放物体）；"
                        "+45°=头图左下↔右上对角开合；-45°=头图左上↔右下对角开合。"
                    ),
                },
                "pitch_down_deg": {
                    "type": "number",
                    "minimum": 15,
                    "maximum": 89,
                    "default": 60,
                    "description": "仅 mode='angled' 时生效：指尖相对水平面的下倾角（度，默认 60，范围 15~89）。",
                },
                "heading_yaw_deg": {
                    "type": "number",
                    "minimum": -120,
                    "maximum": 120,
                    "default": 0,
                    "description": "仅 mode='angled' 或 'horizontal' 时生效：指尖在水平面内的指向偏航角（度，默认 0=正前 base +X，+ 向左，- 向右）。",
                },
                "jaw_roll_deg": {
                    "type": "number",
                    "minimum": -180,
                    "maximum": 180,
                    "default": 0,
                    "description": "仅 mode='angled' 或 'horizontal' 时生效：绕指尖轴的自转角（度，默认 0=两指水平平齐桌面，90=两指竖直上下开合）。",
                },
            },
            "required": ["mode"],
            "additionalProperties": False,
        }
        super().__init__(enabled=enabled)

    async def execute(self, args: Dict[str, Any], ctx: ToolContext) -> Dict[str, Any]:
        controller = ctx.robot
        mode = str(args["mode"])
        jaw_yaw_deg = float(args.get("jaw_yaw_deg", 0.0))
        pitch_down_deg: Optional[float] = float(args["pitch_down_deg"]) if "pitch_down_deg" in args else None
        heading_yaw_deg = float(args.get("heading_yaw_deg", 0.0))
        jaw_roll_deg = float(args.get("jaw_roll_deg", 0.0))

        try:
            target_q, meta = build_semantic_orientation(
                arm=self.arm,
                mode=mode,
                jaw_yaw_deg=jaw_yaw_deg,
                pitch_down_deg=pitch_down_deg,
                heading_yaw_deg=heading_yaw_deg,
                jaw_roll_deg=jaw_roll_deg,
            )
        except ValueError as exc:
            raise ToolError(str(exc), code="invalid_orientation", http_status=400) from exc

        controller.transport.ensure_motion_ready()
        start_poses = await controller.transport.get_move_pose()
        start_arm = start_poses[self.arm]
        anchor_xyz = list(start_arm[:3])

        waypoints = plan_orientation_waypoints(
            self.arm,
            start_arm[3:],
            target_q,
            use_rear_branch=bool(meta.get("use_rear_branch")),
            target_cam_yaw_deg=meta.get("cam_yaw_deg"),
        )

        last_res: Optional[Dict[str, Any]] = None
        any_motion: Optional[bool] = False
        waypoints_done = 0
        total_elapsed = 0.0

        for idx, wp_q in enumerate(waypoints):
            is_last = idx == len(waypoints) - 1
            res = await controller.move_eef_pose(
                arm=self.arm,
                position_m=anchor_xyz,
                quaternion_xyzw=wp_q,
                clip_to_workspace=False,
                stabilize_after=is_last,
            )
            last_res = res
            any_motion = _merge_motion_sent(any_motion, res.get("motion_sent"))
            total_elapsed += float(res.get("elapsed_s") or 0.0)
            waypoints_done += 1
            if res.get("status") != "completed":
                break

        assert last_res is not None
        latest_poses = await controller.transport.get_move_pose()
        final_pose = latest_poses[self.arm]
        pos_err_mm = round(math.dist(final_pose[:3], anchor_xyz) * 1000.0, 2)
        ang_err_deg = round(math.degrees(rotation.angle_between(final_pose[3:], target_q)), 2)
        desc = describe_orientation_axes(final_pose[3:])

        hint = last_res.get("recovery_hint")
        if last_res.get("status") in ("rejected", "completed_with_warning") and last_res.get("failure_reason") in (
            "ik_or_workspace_limit",
            "stalled_or_contact",
            "residual_error",
        ):
            hint = (
                "转姿未到位，请检查关节余量、实际姿态和周围障碍。"
                f"确认有足够空间后再用 set_{self.arm}_eef_orientation 调整。"
            )

        out: Dict[str, Any] = {
            "status": last_res.get("status", "completed"),
            "arm": self.arm,
            "mode": meta["mode"],
            "requested_orientation": meta,
            "waypoints_planned": len(waypoints),
            "waypoints_executed": waypoints_done,
            "position_error_mm": pos_err_mm,
            "angle_error_deg": ang_err_deg,
            "actual_pointing_down_deg": desc["pointing_down_deg"],
            "actual_jaw_tilt_deg": desc["jaw_tilt_deg"],
            "actual_jaw_open_axis": desc["jaw_open_axis_in_base"],
            "target_reached": bool(last_res.get("target_reached")) and ang_err_deg <= math.degrees(POSE_TOL_ANG_RAD),
            "settled": bool(last_res.get("settled", True)),
            "motion_sent": any_motion,
            "actual_eef": last_res.get("actual"),
            "elapsed_s": round(total_elapsed, 3),
            "message": (
                f"末端姿态已调整至 {meta['mode']}（下倾 {desc['pointing_down_deg']}°，两指歪斜 {desc['jaw_tilt_deg']}°，"
                f"姿态偏差 {ang_err_deg:.1f}°）"
                if last_res.get("status") == "completed"
                else last_res.get("message", "")
            ),
        }
        if last_res.get("failure_reason"):
            out["failure_reason"] = last_res["failure_reason"]
        if hint:
            out["recovery_hint"] = hint
        return out


SAFE_TRANSIT_Z_MM = -240.0


async def execute_move_arm_to_pose(
    controller,
    *,
    arm: str,
    x_mm: float,
    y_mm: float,
    z_mm: float,
    orientation_mode: str = "keep",
    jaw_yaw_deg: Optional[float] = None,
    pitch_down_deg: Optional[float] = None,
    heading_yaw_deg: float = 0.0,
    jaw_roll_deg: float = 0.0,
    safe_transit: bool = True,
) -> Dict[str, Any]:
    """Shared execution core for absolute TCP move + optional safe transit corridor + semantic orientation."""
    controller.transport.ensure_motion_ready()
    start_poses = await controller.transport.get_move_pose()
    cur = start_poses[arm]
    cur_xyz_m = [float(cur[0]), float(cur[1]), float(cur[2])]
    cur_q = rotation.canonical(cur[3:7])

    goal_xyz_m = [float(x_mm) / 1000.0, float(y_mm) / 1000.0, float(z_mm) / 1000.0]

    ori_meta: Optional[Dict[str, Any]] = None
    if orientation_mode == "keep":
        target_q = cur_q
        use_rear = False
        cam_yaw = None
    elif orientation_mode == "top_down" and jaw_yaw_deg is None:
        cur_desc = describe_orientation_axes(cur_q)
        if cur_desc["pointing_down_deg"] >= 80.0 and cur_desc["jaw_tilt_deg"] <= 10.0:
            target_q = cur_q
            use_rear = False
            cam_yaw = None
        else:
            try:
                target_q, ori_meta = build_semantic_orientation(arm=arm, mode="top_down", jaw_yaw_deg=0.0)
            except ValueError as exc:
                raise ToolError(str(exc), code="invalid_orientation", http_status=400) from exc
            use_rear = bool(ori_meta.get("use_rear_branch"))
            cam_yaw = ori_meta.get("cam_yaw_deg")
    else:
        try:
            target_q, ori_meta = build_semantic_orientation(
                arm=arm,
                mode=orientation_mode,
                jaw_yaw_deg=0.0 if jaw_yaw_deg is None else float(jaw_yaw_deg),
                pitch_down_deg=pitch_down_deg,
                heading_yaw_deg=heading_yaw_deg,
                jaw_roll_deg=jaw_roll_deg,
            )
        except ValueError as exc:
            raise ToolError(str(exc), code="invalid_orientation", http_status=400) from exc
        use_rear = bool(ori_meta.get("use_rear_branch"))
        cam_yaw = ori_meta.get("cam_yaw_deg")

    horiz_dist_mm = math.hypot((goal_xyz_m[0] - cur_xyz_m[0]) * 1000.0, (goal_xyz_m[1] - cur_xyz_m[1]) * 1000.0)
    cur_z_mm = cur_xyz_m[2] * 1000.0
    need_safe_corridor = bool(
        safe_transit and horiz_dist_mm > 80.0 and (cur_z_mm < SAFE_TRANSIT_Z_MM - 15.0 or z_mm < SAFE_TRANSIT_Z_MM - 15.0)
    )

    stages: List[Dict[str, Any]] = []
    working_xyz = list(cur_xyz_m)
    working_q = cur_q

    if need_safe_corridor:
        transit_z_m = max(cur_xyz_m[2], goal_xyz_m[2], SAFE_TRANSIT_Z_MM / 1000.0)
        if transit_z_m - working_xyz[2] > 0.015:
            working_xyz = [working_xyz[0], working_xyz[1], transit_z_m]
            stages.append({"name": "lift_transit", "xyz": list(working_xyz), "q": working_q})
        if math.hypot(goal_xyz_m[0] - working_xyz[0], goal_xyz_m[1] - working_xyz[1]) > 0.005:
            working_xyz = [goal_xyz_m[0], goal_xyz_m[1], transit_z_m]
            stages.append({"name": "move_xy_transit", "xyz": list(working_xyz), "q": working_q})

    if orientation_mode != "keep" and rotation.angle_between(working_q, target_q) > math.radians(3.0):
        if not need_safe_corridor and horiz_dist_mm > 50.0:
            hover_z_m = max(working_xyz[2], goal_xyz_m[2])
            working_xyz = [goal_xyz_m[0], goal_xyz_m[1], hover_z_m]
            stages.append({"name": "approach_xy", "xyz": list(working_xyz), "q": working_q})
        ori_wps = plan_orientation_waypoints(
            arm, working_q, target_q, use_rear_branch=use_rear, target_cam_yaw_deg=cam_yaw
        )
        for i_wp, wp_q in enumerate(ori_wps):
            working_q = wp_q
            stages.append({"name": f"orient_{i_wp + 1}", "xyz": list(working_xyz), "q": working_q})

    if (
        not stages
        or math.dist(working_xyz, goal_xyz_m) > 0.002
        or rotation.angle_between(working_q, target_q) > math.radians(1.5)
    ):
        stages.append({"name": "final_pose", "xyz": list(goal_xyz_m), "q": target_q})

    stage_logs: List[Dict[str, Any]] = []
    last_res: Optional[Dict[str, Any]] = None
    any_motion: Optional[bool] = False
    any_clipped = False
    total_elapsed = 0.0

    for idx, st in enumerate(stages):
        is_last = idx == len(stages) - 1
        res = await controller.move_eef_pose(
            arm=arm,
            position_m=st["xyz"],
            quaternion_xyzw=st["q"],
            clip_to_workspace=True,
            stabilize_after=is_last,
        )
        last_res = res
        any_motion = _merge_motion_sent(any_motion, res.get("motion_sent"))
        any_clipped = any_clipped or bool(res.get("clipped"))
        total_elapsed += float(res.get("elapsed_s") or 0.0)
        stage_logs.append(
            {
                "stage": st["name"],
                "status": res.get("status"),
                "pos_err_mm": res.get("position_error_mm"),
                "ang_err_deg": res.get("angle_error_deg"),
            }
        )
        if res.get("status") != "completed":
            break

    assert last_res is not None
    latest = (await controller.transport.get_move_pose())[arm]
    pos_err_mm = round(math.dist(latest[:3], goal_xyz_m) * 1000.0, 2)
    ang_err_deg = round(math.degrees(rotation.angle_between(latest[3:], target_q)), 2)
    desc = describe_orientation_axes(latest[3:])

    out: Dict[str, Any] = {
        "status": last_res.get("status", "completed"),
        "arm": arm,
        "target_mm": [round(float(x_mm), 1), round(float(y_mm), 1), round(float(z_mm), 1)],
        "orientation_mode": orientation_mode,
        "safe_transit_used": need_safe_corridor,
        "stages": stage_logs,
        "clipped": any_clipped,
        "position_error_mm": pos_err_mm,
        "angle_error_deg": ang_err_deg,
        "actual_pointing_down_deg": desc["pointing_down_deg"],
        "actual_jaw_tilt_deg": desc["jaw_tilt_deg"],
        "target_reached": bool(last_res.get("target_reached")) and pos_err_mm <= 16.0 and ang_err_deg <= 4.0,
        "settled": bool(last_res.get("settled", True)),
        "motion_sent": any_motion,
        "actual_eef": last_res.get("actual"),
        "elapsed_s": round(total_elapsed, 3),
        "message": (
            f"{'左臂' if arm == 'left' else '右臂'}已到达目标位姿 "
            f"[{round(latest[0] * 1000, 1)}, {round(latest[1] * 1000, 1)}, {round(latest[2] * 1000, 1)}] mm"
            f"（下倾 {desc['pointing_down_deg']}°，两指歪斜 {desc['jaw_tilt_deg']}°）"
            if last_res.get("status") == "completed"
            else last_res.get("message", "")
        ),
    }
    if last_res.get("failure_reason"):
        out["failure_reason"] = last_res["failure_reason"]
    if last_res.get("recovery_hint"):
        out["recovery_hint"] = last_res["recovery_hint"]
    return out


class MoveEefToPoseToolBase(ToolModule):
    """Absolute base-frame target pose + optional safe transit lift + semantic orientation -> MoveP."""

    arm: str = "left"
    kind = "math_planning"
    category = "eef"
    target_subsystem = "robot_control"
    unit_notes = "绝对 TCP 坐标用 mm (base_Link)，可选姿态与分段过渡"

    def __init__(self, *, enabled: bool = True) -> None:
        arm_zh = "左臂" if self.arm == "left" else "右臂"
        y_min, y_max = (-100, 650) if self.arm == "left" else (-650, 100)
        self.name = f"move_{self.arm}_eef_to_pose"
        self.title = f"{arm_zh}绝对位姿移动"
        self.description = (
            f"移动{arm_zh} TCP 至 base_Link 绝对坐标 [x_mm, y_mm, z_mm]，可同时设定姿态。"
            "默认 safe_transit 在长距离低位横移时加入抬升和下降段。"
            "没有障碍物或负载几何检测。请先核对通道高度、指尖位置和持物最低点。"
        )
        self.pipeline = (
            "目标绝对坐标(base mm) + 可选语义姿态 → 分段过渡规划 + 180°避限位航点 → "
            f"顺序调用 robot_control.move_eef_pose({self.arm}) 原厂 MoveP"
        )
        self.dependencies = [
            "algorithms.orientation.build_semantic_orientation",
            "algorithms.orientation.plan_orientation_waypoints",
            "robot_control.move_eef_pose",
        ]
        self.input_schema = {
            "type": "object",
            "properties": {
                "x_mm": {
                    "type": "number",
                    "minimum": 100,
                    "maximum": 680,
                    "description": "目标 X 坐标（base_Link 向前为正，mm，桌面常见 320 ~ 550）。",
                },
                "y_mm": {
                    "type": "number",
                    "minimum": y_min,
                    "maximum": y_max,
                    "description": f"目标 Y 坐标（base_Link 向左为正，mm，{arm_zh}范围 {y_min} ~ {y_max}）。",
                },
                "z_mm": {
                    "type": "number",
                    "minimum": -480,
                    "maximum": 120,
                    "description": "TCP 的 Z 坐标（base_Link 向上为正，mm）。垂直俯抓时指尖比 TCP 低约 55 mm。",
                },
                "orientation_mode": {
                    "type": "string",
                    "enum": ["keep", "top_down", "angled", "horizontal"],
                    "default": "keep",
                    "description": "目标姿态模式：'keep'（保持当前姿态不变，默认）、'top_down'（垂直俯抓，两指水平）、'angled'（斜俯抓）、'horizontal'（水平侧抓）。",
                },
                "jaw_yaw_deg": {
                    "type": "number",
                    "minimum": -180,
                    "maximum": 180,
                    "description": "可选，仅 orientation_mode='top_down' 时生效：桌面两指开合角（0°=头图左右 base ±Y；90°=头图前后 base ±X；留空且当前已在俯抓姿态时保持现有夹口角不变）。",
                },
                "pitch_down_deg": {
                    "type": "number",
                    "minimum": 15,
                    "maximum": 89,
                    "default": 60,
                    "description": "仅 orientation_mode='angled' 时生效：指尖下倾角（度，默认 60）。",
                },
                "heading_yaw_deg": {
                    "type": "number",
                    "minimum": -120,
                    "maximum": 120,
                    "default": 0,
                    "description": "仅 orientation_mode='angled'/'horizontal' 时生效：水平指向偏航角（度，默认 0=+X）。",
                },
                "jaw_roll_deg": {
                    "type": "number",
                    "minimum": -180,
                    "maximum": 180,
                    "default": 0,
                    "description": "仅 orientation_mode='angled'/'horizontal' 时生效：绕指尖自转角（度，默认 0=两指水平）。",
                },
                "safe_transit": {
                    "type": "boolean",
                    "default": True,
                    "description": "是否在长距离低位横移时加入过渡段（默认 true）。不进行碰撞检测。",
                },
            },
            "required": ["x_mm", "y_mm", "z_mm"],
            "additionalProperties": False,
        }
        super().__init__(enabled=enabled)

    async def execute(self, args: Dict[str, Any], ctx: ToolContext) -> Dict[str, Any]:
        return await execute_move_arm_to_pose(
            ctx.robot,
            arm=self.arm,
            x_mm=float(args["x_mm"]),
            y_mm=float(args["y_mm"]),
            z_mm=float(args["z_mm"]),
            orientation_mode=str(args.get("orientation_mode", "keep")),
            jaw_yaw_deg=float(args["jaw_yaw_deg"]) if "jaw_yaw_deg" in args else None,
            pitch_down_deg=float(args["pitch_down_deg"]) if "pitch_down_deg" in args else None,
            heading_yaw_deg=float(args.get("heading_yaw_deg", 0.0)),
            jaw_roll_deg=float(args.get("jaw_roll_deg", 0.0)),
            safe_transit=bool(args.get("safe_transit", True)),
        )
