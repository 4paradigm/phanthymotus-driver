"""TRON2-aware end-effector coordinate transforms, semantic orientation math, and waypoint planning."""

from __future__ import annotations

import math
from typing import Any, Dict, List, Optional, Sequence, Tuple

from ... import rotation
from ...rotation import Quat, Vec3


def _rz_matrix(yaw_deg: float) -> Tuple[Vec3, Vec3, Vec3]:
    rad = math.radians(yaw_deg)
    c, s = math.cos(rad), math.sin(rad)
    return (
        (c, -s, 0.0),
        (s, c, 0.0),
        (0.0, 0.0, 1.0),
    )


def describe_orientation_axes(quaternion: Sequence[float]) -> Dict[str, Any]:
    """Extract LLM-friendly semantic orientation descriptors in base frame.

    TRON2 tool-frame convention (`MoveP_left_TCP` / `MoveP_right_TCP`):
    - `-Z_tool` = finger pointing / wrist camera optical forward (`pointing_dir_in_base`)
    - `+Y_tool` = parallel jaw opening axis (`jaw_open_axis_in_base`)
    - `+X_tool` = wrist camera mount / image up (`camera_up_in_base`)
    """
    axes = rotation.axes_in_reference(quaternion)
    fwd = [round(-float(v), 3) for v in axes["z"]]
    jaw = [round(float(v), 3) for v in axes["y"]]
    cam_up = [round(float(v), 3) for v in axes["x"]]
    pointing_down_deg = round(math.degrees(math.asin(max(-1.0, min(1.0, -fwd[2])))), 1)
    jaw_tilt_deg = round(math.degrees(math.asin(max(-1.0, min(1.0, abs(jaw[2]))))), 1)
    return {
        "pointing_dir_in_base": fwd,
        "pointing_down_deg": pointing_down_deg,
        "jaw_open_axis_in_base": jaw,
        "jaw_tilt_deg": jaw_tilt_deg,
        "camera_up_in_base": cam_up,
    }


def compute_eef_delta_goal(
    current_pose: Sequence[float],
    *,
    frame: str,
    dx_m: float = 0.0,
    dy_m: float = 0.0,
    dz_m: float = 0.0,
    rx_rad: float = 0.0,
    ry_rad: float = 0.0,
    rz_rad: float = 0.0,
) -> Tuple[List[float], Quat]:
    """Transform a `base` or `tool` relative delta into an absolute target `(xyz_m, quat_xyzw)`."""
    if frame not in ("base", "tool"):
        raise ValueError("frame 必须为 base 或 tool")
    cur_xyz = [float(current_pose[0]), float(current_pose[1]), float(current_pose[2])]
    cur_q = tuple(float(v) for v in current_pose[3:7])
    delta_xyz = (float(dx_m), float(dy_m), float(dz_m))
    rotvec = (float(rx_rad), float(ry_rad), float(rz_rad))

    if frame == "tool":
        base_delta = rotation.rotate_vector(cur_q, delta_xyz)
        goal_q = rotation.rotate_right(cur_q, rotvec) if any(rotvec) else rotation.canonical(cur_q)
    else:
        base_delta = delta_xyz
        goal_q = rotation.rotate_left(cur_q, rotvec) if any(rotvec) else rotation.canonical(cur_q)

    goal_xyz = [cur_xyz[i] + base_delta[i] for i in range(3)]
    return goal_xyz, goal_q


def top_down_cam_yaw(arm: str, jaw_yaw_deg: float) -> float:
    """Resolve 180°-symmetric parallel-jaw tabletop yaw to TRON2's wrist-friendly rear branch."""
    a = ((float(jaw_yaw_deg) + 90.0) % 180.0) - 90.0
    if abs(a) >= 89.999:
        return -90.0 if arm == "left" else 90.0
    if abs(a) < 1e-6:
        return -180.0 if arm == "left" else 180.0
    return a - 180.0 if a > 0.0 else a + 180.0


def build_semantic_orientation(
    arm: str,
    mode: str,
    *,
    jaw_yaw_deg: float = 0.0,
    pitch_down_deg: Optional[float] = None,
    heading_yaw_deg: float = 0.0,
    jaw_roll_deg: float = 0.0,
) -> Tuple[Quat, Dict[str, Any]]:
    """Build a canonical xyzw TCP orientation from LLM-friendly grasp semantics."""
    if arm not in ("left", "right"):
        raise ValueError("arm 必须为 left 或 right")
    if mode not in ("top_down", "angled", "horizontal"):
        raise ValueError("mode 仅支持 top_down、angled 或 horizontal")

    if mode == "top_down":
        cam_yaw = top_down_cam_yaw(arm, jaw_yaw_deg)
        target_q = rotation.matrix_to_quat(_rz_matrix(cam_yaw))
        return target_q, {
            "mode": "top_down",
            "jaw_yaw_deg": round(float(jaw_yaw_deg), 1),
            "cam_yaw_deg": round(cam_yaw, 1),
            "pitch_down_deg": 90.0,
            "use_rear_branch": True,
        }

    pd = 0.0 if mode == "horizontal" else (60.0 if pitch_down_deg is None else float(pitch_down_deg))
    if mode == "angled" and not (15.0 <= pd <= 89.0):
        raise ValueError("angled 模式下 pitch_down_deg 必须在 15 ~ 89 度之间")
    hy = float(heading_yaw_deg)
    jr = float(jaw_roll_deg)

    pdr = math.radians(pd)
    hyr = math.radians(hy)
    fwd = (math.cos(pdr) * math.cos(hyr), math.cos(pdr) * math.sin(hyr), -math.sin(pdr))
    z_tool = (-fwd[0], -fwd[1], -fwd[2])
    y_tool = (-math.sin(hyr), math.cos(hyr), 0.0)
    x_tool = (
        y_tool[1] * z_tool[2] - y_tool[2] * z_tool[1],
        y_tool[2] * z_tool[0] - y_tool[0] * z_tool[2],
        y_tool[0] * z_tool[1] - y_tool[1] * z_tool[0],
    )
    mat = (
        (x_tool[0], y_tool[0], z_tool[0]),
        (x_tool[1], y_tool[1], z_tool[1]),
        (x_tool[2], y_tool[2], z_tool[2]),
    )
    base_q = rotation.matrix_to_quat(mat)

    use_rear_branch = mode == "angled" and pd >= 65.0 and abs(jr) < 45.0
    effective_roll = jr + 180.0 if use_rear_branch else jr
    target_q = (
        rotation.rotate_right(base_q, (0.0, 0.0, math.radians(effective_roll)))
        if abs(effective_roll) > 1e-6
        else base_q
    )
    return target_q, {
        "mode": mode,
        "pitch_down_deg": round(pd, 1),
        "heading_yaw_deg": round(hy, 1),
        "jaw_roll_deg": round(jr, 1),
        "use_rear_branch": use_rear_branch,
        "cam_yaw_deg": None,
    }


def plan_orientation_waypoints(
    arm: str,
    current_q: Sequence[float],
    target_q: Sequence[float],
    *,
    use_rear_branch: bool,
    target_cam_yaw_deg: Optional[float] = None,
) -> List[Quat]:
    """Plan joint-limit-safe orientation waypoints avoiding TRON2's front J6=+45° barrier."""
    cur_q = rotation.canonical(current_q)
    tgt_q = rotation.canonical(target_q)
    if not use_rear_branch or rotation.angle_between(cur_q, tgt_q) <= math.radians(5.0):
        return [tgt_q]

    cur_desc = describe_orientation_axes(cur_q)
    cur_down = float(cur_desc["pointing_down_deg"])
    cur_cam_x = float(cur_desc["camera_up_in_base"][0])

    mid_ang = 0.5 * rotation.angle_between(cur_q, tgt_q)
    mid_q, _ = rotation.slerp_limit(cur_q, tgt_q, mid_ang)
    mid_cam_x = float(describe_orientation_axes(mid_q)["camera_up_in_base"][0])

    hub_yaw = -120.0 if arm == "left" else 120.0
    hub_q = rotation.matrix_to_quat(_rz_matrix(hub_yaw))
    rear180_q = rotation.matrix_to_quat(_rz_matrix(180.0))

    raw_wps: List[Quat] = []
    in_rear_basin = cur_down >= 65.0 and cur_cam_x <= 0.15

    if not in_rear_basin:
        if target_cam_yaw_deg is None:
            tx, ty = describe_orientation_axes(tgt_q)["camera_up_in_base"][:2]
            t_yaw = math.degrees(math.atan2(ty, tx))
        else:
            t_yaw = float(target_cam_yaw_deg)

        natural_side = (-160.0 <= t_yaw <= -85.0) if arm == "left" else (85.0 <= t_yaw <= 160.0)
        if natural_side and mid_cam_x <= 0.25:
            raw_wps = [tgt_q]
        else:
            raw_wps.append(hub_q)
            opposite_rear = (0.0 < t_yaw < 175.0) if arm == "left" else (-175.0 < t_yaw < 0.0)
            if opposite_rear:
                raw_wps.append(rear180_q)
            raw_wps.append(tgt_q)
    else:
        if mid_cam_x > 0.25:
            raw_wps = [rear180_q, tgt_q]
        else:
            raw_wps = [tgt_q]

    cleaned: List[Quat] = []
    prev = cur_q
    for wp in raw_wps[:-1]:
        if rotation.angle_between(prev, wp) > math.radians(4.0) and rotation.angle_between(wp, tgt_q) > math.radians(4.0):
            cleaned.append(wp)
            prev = wp
    cleaned.append(tgt_q)
    return cleaned
