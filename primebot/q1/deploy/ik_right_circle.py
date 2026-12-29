"""Install the Q1 right-wrist circle action into an ActuCore PR #544 image."""

from copy import copy
import math
from pathlib import Path
import sys


ACTION = "q1_right_circle"
ARM = "arm_r"
RADIUS_M = 0.008
SPEED_SCALE = 0.25
DESCRIPTION = (
    "右手画圆或右臂画圆时调用一次。用 Q1 右腕当前位置起笔，在骨盆坐标系的"
    " XY 平面朝右侧画一个半径 8 毫米的圆。无需传入坐标、关节或姿态。"
    "关节伺服由现场操作员单独启用。"
)


def register(tools):
    schema = tools[0]["inputSchema"]
    schema["properties"]["action"]["enum"].append(ACTION)
    schema["x-action-params"][ACTION] = {"params": [], "description": DESCRIPTION}
    schema["x-completion"]["actions"].append(ACTION)
    return tools


def draw(plugin):
    from .trajectory import solve_sequence

    if not plugin._running or plugin._descriptor.get("urdf_topic") != "/primebot_q1/robot_description":
        return plugin._error("右腕画圆需要已接入 Q1 的 IK 卡")
    if not plugin._has_live_joint_state() or plugin._collision_checker is None:
        return plugin._error("右腕画圆需要实时关节状态和自碰撞模型")
    if plugin._info()["queue_remaining"]:
        return plugin._error("IK 正在执行轨迹")
    arm, solver, arm_slice, error = plugin._select_arm({"arm": ARM})
    if error or solver is None or solver.dof != 4 or solver.tip_link != "right_wrist_yaw_link":
        return plugin._error(error or "右腕画圆需要 Q1 四轴右臂")
    seed, error = plugin._current_arm_seed(solver, None, arm_slice, arm_name=arm)
    if error or seed is None:
        return plugin._error(error or "无法读取右臂实时角度")

    measured = plugin._build_joint_map(arm, seed, solver=solver)
    extras = {joint.name: measured[joint.name] for joint in solver._chain
              if joint.name not in solver.joint_names and joint.name in measured}
    x, y, z = solver.forward(seed, extra_joints=extras)[:3]
    center = [x, y - RADIUS_M, z]
    phases = [math.tau * index / 48 for index in range(49)]
    points = [(x + RADIUS_M * math.sin(phase), y - RADIUS_M * (1 - math.cos(phase)), z)
              for phase in phases]
    local_solver = copy(solver)
    # For this position-only preset, posture bias can stall the 4-DOF arm.
    # Keep the same joint limits and run the full collision check on the result.
    local_solver._nullspace_gain = 0.0
    local_solver._pos_tol = min(local_solver._pos_tol, 0.0015)
    plan = solve_sequence(
        local_solver, points, seed, connect_from_current=False,
        rate_hz=plugin._rate_hz, max_velocity=plugin._scaled_velocity(arm_slice, solver.dof, SPEED_SCALE),
        max_joint_jump=0.08, min_duration_s=4.0, smooth_passes=0, extra_joints=extras,
    )
    if not plan.ok:
        return plugin._error(plan.reason)
    if not plan.trajectory:
        return plugin._error("右腕画圆没有生成轨迹")
    if any(max(abs(a - b) for a, b in zip(seed, q)) > 0.25 for q in plan.trajectory):
        return plugin._error("右腕画圆的关节位移超出微动范围")
    clear, _, reason = plugin._check_trajectory_collision(arm, plan.trajectory, solver=solver, extra_joints=extras)
    if not clear:
        return plugin._error(reason)
    if not plugin._has_live_joint_state() or plugin._info()["queue_remaining"]:
        return plugin._error("规划完成时关节反馈失效或 IK 正在执行其他轨迹")
    current, error = plugin._current_arm_seed(solver, None, arm_slice, arm_name=arm)
    if error or current is None or max(abs(a - b) for a, b in zip(seed, current)) > 0.02:
        return plugin._error(error or "画圆起点已变化，请重试")
    return {
        "ok": True, "accepted": True, "arm": arm, "motion_mode": ACTION,
        "radius_m": RADIUS_M, "plane": "xy", "center_m": center,
        "steps": len(plan.trajectory), "duration_s": len(plan.trajectory) / plugin._rate_hz,
        "max_position_error_m": plan.max_position_error_m,
        **plugin._enqueue(arm, plan.trajectory),
    }


def install(plugin_dir):
    """Build-time integration. Refuse unexpected upstream source layouts."""
    root = Path(plugin_dir)
    path = root / "plugin.py"
    source = path.read_text(encoding="utf-8")
    start = "        return build_ik_tools(\n"
    end = "            acp_timeout_s=_ACP_TIMEOUT_S,\n        )"
    dispatch = "            if action == \"move_arc\":\n"
    if any(source.count(anchor) != 1 for anchor in (start, end, dispatch)):
        raise RuntimeError("Unexpected ActuCore IK plugin layout")
    patched = source.replace(start, "        from .q1_right_circle import register\n\n"
                             "        return register(build_ik_tools(\n")
    patched = patched.replace(end, end + ")")
    patched = patched.replace(dispatch, "            from .q1_right_circle import ACTION, draw\n"
                              "            if action == ACTION:\n"
                              "                return draw(self)\n" + dispatch)
    compile(patched, str(path), "exec")
    (root / "q1_right_circle.py").write_bytes(Path(__file__).read_bytes())
    path.write_text(patched, encoding="utf-8")


if __name__ == "__main__":
    install(sys.argv[1])
