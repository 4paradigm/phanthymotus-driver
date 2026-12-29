"""Robot state formatting and fresh RGB camera observation capture for the Agent runtime."""

from __future__ import annotations

import asyncio
import math
from typing import Any, Dict, List, Optional, Tuple
import uuid


def format_robot_state_for_llm(
    raw_state: Dict[str, Any],
    *,
    include_tcp: bool = True,
    include_gripper: bool = True,
    include_head: bool = False,
) -> Optional[Dict[str, Any]]:
    """Convert raw robot snapshot into an mm/deg LLM-aligned dict for selected state fields."""
    if not (include_tcp or include_gripper or include_head):
        return None
    if not raw_state or not raw_state.get("connected"):
        return {
            "connected": False,
            "ready": False,
            "note": "机器人当前离线，无法执行硬件控制动作",
        }

    readiness = raw_state.get("motion_readiness") or {}
    eef = raw_state.get("eef") or {}
    grippers = raw_state.get("grippers") or {}
    head = raw_state.get("head") or {}

    out: Dict[str, Any] = {
        "connected": True,
        "serial": raw_state.get("serial"),
        "ready": bool(readiness.get("ready", False)),
    }
    if not out["ready"] and readiness.get("reason"):
        out["not_ready_reason"] = readiness["reason"]

    if include_head and head:
        out["head"] = {
            "pitch_deg": head.get("pitch_deg"),
            "yaw_deg": head.get("yaw_deg"),
        }

    if include_tcp or include_gripper:
        for side in ("left", "right"):
            arm_eef = eef.get(side)
            arm_grip = grippers.get(side)
            arm_summary: Dict[str, Any] = {}
            if include_tcp and isinstance(arm_eef, dict):
                arm_summary["tcp_mm"] = arm_eef.get("position_mm")
                axes = arm_eef.get("axes_in_reference")
                if isinstance(axes, dict) and all(k in axes for k in ("x", "y", "z")):
                    fwd = [round(-float(v), 3) for v in axes["z"]]
                    jaw = [round(float(v), 3) for v in axes["y"]]
                    down_deg = round(math.degrees(math.asin(max(-1.0, min(1.0, -fwd[2])))), 1)
                    jaw_tilt_deg = round(math.degrees(math.asin(max(-1.0, min(1.0, abs(jaw[2]))))), 1)
                    arm_summary["pointing_dir_in_base"] = fwd
                    arm_summary["pointing_down_deg"] = down_deg
                    arm_summary["jaw_open_axis_in_base"] = jaw
                    arm_summary["jaw_tilt_deg"] = jaw_tilt_deg
                    arm_summary["camera_up_in_base"] = [round(float(v), 3) for v in axes["x"]]
                arm_summary["rpy_deg"] = arm_eef.get("euler_deg")
            if include_gripper and isinstance(arm_grip, dict):
                arm_summary["gripper_mm"] = arm_grip.get("opening_mm")
            if arm_summary:
                out[f"{side}_arm"] = arm_summary

    return out


class Observer:
    """Mixin providing fresh robot-state and multi-camera observation capture."""

    robot: Any
    store: Any

    async def _capture_observation(
        self,
        conv_id: str,
        settings: Dict[str, Any],
    ) -> Tuple[Optional[Dict[str, Any]], List[Dict[str, Any]], List[str]]:
        """Capture fresh robot state and configured RGB camera views for the current round."""
        controller = self.robot
        if controller is None:
            return None, [], ["robot_control 子系统不可用"]

        warnings: List[str] = []
        include_tcp = bool(settings.get("inject_tcp_state", True))
        include_gripper = bool(settings.get("inject_gripper_state", True))
        include_head = bool(settings.get("inject_head_state", False))
        cams = list(dict.fromkeys(settings.get("inject_cameras") or []))
        scale = str(settings.get("camera_scale") or "full")
        obs_id = f"obs_{uuid.uuid4().hex[:12]}"

        async def read_state():
            if not (include_tcp or include_gripper or include_head):
                return None
            try:
                raw_state = await asyncio.wait_for(controller.get_state(fresh=True), timeout=4.0)
                return format_robot_state_for_llm(
                    raw_state,
                    include_tcp=include_tcp,
                    include_gripper=include_gripper,
                    include_head=include_head,
                )
            except Exception as exc:
                warnings.append(f"读取机械臂状态失败: {exc}")
                return {"connected": False, "ready": False, "error": str(exc)}

        async def read_view(camera: str):
            try:
                cap = await asyncio.wait_for(
                    controller.capture_cameras([camera], scale=scale, as_base64=False),
                    timeout=6.0,
                )
                meta = next((m for m in cap.get("images", []) if m.get("camera") == camera), None)
                raw = (cap.get("raw_bytes") or {}).get(camera)
                if not meta or not raw:
                    raise ValueError("未返回该相机画面")
                return self.store.save_observation_image(
                    conv_id, obs_id, camera, raw, width=meta.get("width"), height=meta.get("height")
                )
            except Exception as exc:
                warnings.append(f"采集 {camera} 失败，本次缺少该视角: {exc}")
                return None

        # Keep good views if another camera is offline. All reads start after the action returns.
        state, *views = await asyncio.gather(read_state(), *(read_view(cam) for cam in cams))
        return state, [view for view in views if view is not None], warnings
