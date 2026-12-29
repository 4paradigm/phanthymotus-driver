"""FastAPI HTTP & MJPEG/WebSocket streaming routes for the robot control module."""

from __future__ import annotations

import asyncio
import json
import math
import time
from typing import Any, Dict, List, Literal, Optional

from fastapi import APIRouter, HTTPException, Query, WebSocket, WebSocketDisconnect
from fastapi.responses import Response, StreamingResponse
from pydantic import BaseModel, Field

from .cameras import (
    encode_ws_camera_frame,
    normalize_camera_name,
    normalize_scale,
)
from .constants import CAMERA_ORDER, DEFAULT_GRIPPER_FORCE, DEFAULT_GRIPPER_SPEED
from .controller import RobotController
from .transport import RobotControlError


class Payload(BaseModel, extra="forbid", allow_inf_nan=False):
    pass


class JointsMoveRequest(Payload):
    left_deg: Optional[List[float]] = Field(default=None, min_length=7, max_length=7)
    right_deg: Optional[List[float]] = Field(default=None, min_length=7, max_length=7)
    duration_s: Optional[float] = Field(default=None, ge=0.1, le=60.0)
    wait: bool = True


class JointNudgeRequest(Payload):
    arm: Literal["left", "right"]
    joint_index: int = Field(ge=1, le=7)
    delta_deg: float = Field(ge=-90.0, le=90.0)
    duration_s: Optional[float] = Field(default=None, ge=0.1, le=60.0)


class JointsDefaultRequest(Payload):
    arm: Literal["both", "left", "right"] = "both"
    duration_s: Optional[float] = Field(default=None, ge=0.1, le=60.0)


class EefDeltaRequest(Payload):
    arm: Literal["left", "right"]
    frame: Literal["base", "tool"] = "base"
    dx_mm: Optional[float] = None
    dy_mm: Optional[float] = None
    dz_mm: Optional[float] = None
    dx_m: Optional[float] = None
    dy_m: Optional[float] = None
    dz_m: Optional[float] = None
    rx_deg: Optional[float] = None
    ry_deg: Optional[float] = None
    rz_deg: Optional[float] = None
    rx_rad: Optional[float] = None
    ry_rad: Optional[float] = None
    rz_rad: Optional[float] = None


class EefPoseRequest(Payload):
    arm: Literal["left", "right"]
    position_m: List[float] = Field(min_length=3, max_length=3)
    quaternion_xyzw: Optional[List[float]] = Field(default=None, min_length=4, max_length=4)
    euler_deg: Optional[List[float]] = Field(default=None, min_length=3, max_length=3)


class GripperSetRequest(Payload):
    side: Literal["left", "right", "both"]
    opening_mm: float = Field(ge=0.0, le=85.0)
    speed: int = Field(default=DEFAULT_GRIPPER_SPEED, ge=1, le=100)
    force: int = Field(default=DEFAULT_GRIPPER_FORCE, ge=0, le=100)
    wait: bool = True


class GripperDefaultRequest(Payload):
    side: Literal["both", "left", "right"] = "both"
    speed: int = Field(default=DEFAULT_GRIPPER_SPEED, ge=1, le=100)
    force: int = Field(default=DEFAULT_GRIPPER_FORCE, ge=0, le=100)


class HeadMoveRequest(Payload):
    pitch_deg: float = Field(ge=-60.0, le=45.0)
    yaw_deg: float = Field(ge=-88.0, le=88.0)
    duration_s: Optional[float] = Field(default=None, ge=0.1, le=60.0)
    wait: bool = True


class HeadDefaultRequest(Payload):
    duration_s: Optional[float] = Field(default=None, ge=0.1, le=60.0)


class CameraCaptureRequest(Payload):
    cameras: Optional[List[str]] = None
    bbox: Optional[List[float]] = Field(default=None, min_length=4, max_length=4)
    scale: Literal["full", "half"] = "full"


def _parse_fps_param(fps: str) -> Optional[float]:
    raw = fps.strip().lower()
    if raw in ("native", "raw", "max", "0", "0.0"):
        return None
    try:
        val = float(raw)
    except ValueError as exc:
        raise RobotControlError(f"无效的 fps 参数 {fps!r}，请填正数或 native", code="invalid_fps") from exc
    if not math.isfinite(val) or val < 1.0 or val > 60.0:
        raise RobotControlError("fps 必须在 1 ~ 60 之间，或填写 native 表示原生帧率", code="invalid_fps")
    return val


def _parse_cameras_list(raw: Any) -> List[str]:
    if raw is None:
        return list(CAMERA_ORDER)
    if isinstance(raw, str):
        parts = [p.strip() for p in raw.split(",") if p.strip()]
    elif isinstance(raw, list):
        parts = [str(p).strip() for p in raw if str(p).strip()]
    else:
        raise RobotControlError("cameras 必须为字符串列表或逗号分隔字符串", code="invalid_camera")
    out: List[str] = []
    for item in parts:
        norm = normalize_camera_name(item)
        if norm not in out:
            out.append(norm)
    return out


def _raise_http(exc: RobotControlError) -> None:
    raise HTTPException(
        status_code=exc.http_status,
        detail={
            "message": str(exc),
            "code": exc.code,
            "motion_sent": exc.motion_sent,
        },
    )


def build_router(controller: RobotController) -> APIRouter:
    router = APIRouter()

    @router.get("/state")
    async def get_state(fresh: bool = Query(default=False)) -> Dict[str, Any]:
        try:
            return {**await controller.get_state(fresh=fresh), "can_control": True}
        except RobotControlError as exc:
            _raise_http(exc)

    @router.get("/defaults")
    async def get_defaults() -> Dict[str, Any]:
        return controller.get_defaults()

    @router.get("/history")
    async def get_history(limit: int = Query(default=50, ge=1, le=100)) -> Dict[str, Any]:
        return {"items": controller.get_action_history(limit=limit)}

    @router.get("/cameras")
    async def list_cameras() -> Dict[str, Any]:
        return {"cameras": controller.cameras.list_info()}

    @router.websocket("/cameras/ws")
    async def camera_ws_multiplex(
        websocket: WebSocket,
        fps: str = Query(default="5"),
        scale: str = Query(default="full"),
        cameras: str = Query(default="left_wrist,head,right_wrist"),
    ) -> None:
        """Multiplex all 3 camera streams over a single WebSocket (zero HTTP/1.1 pool consumption)."""
        try:
            max_fps = _parse_fps_param(fps)
            norm_scale = normalize_scale(scale)
            active_cams = _parse_cameras_list(cameras)
        except RobotControlError as exc:
            await websocket.close(code=1008, reason=str(exc)[:120])
            return

        await websocket.accept()
        send_lock = asyncio.Lock()
        wake_sender = asyncio.Event()
        subscribed: Dict[str, asyncio.Event] = {}
        last_sent_seq: Dict[str, int] = {}
        last_sent_at: Dict[str, float] = {}
        state: Dict[str, Any] = {
            "max_fps": max_fps,
            "fps_label": "native" if max_fps is None else (str(int(max_fps)) if float(max_fps).is_integer() else str(max_fps)),
            "scale": norm_scale,
            "cameras": list(active_cams),
        }

        def _sync_subscriptions(next_cams: List[str], *, reset_all: bool = False) -> None:
            next_set = set(next_cams)
            for name in list(subscribed.keys()):
                if name not in next_set:
                    ev = subscribed.pop(name)
                    controller.cameras.get_relay(name).remove_viewer(ev)
                    last_sent_seq.pop(name, None)
                    last_sent_at.pop(name, None)
            for name in next_cams:
                if name not in subscribed:
                    relay = controller.cameras.get_relay(name)
                    subscribed[name] = relay.add_viewer(wake_sender)
                    last_sent_seq[name] = -1
                    last_sent_at[name] = 0.0
                elif reset_all:
                    last_sent_seq[name] = -1
                    last_sent_at[name] = 0.0
            state["cameras"] = list(next_cams)
            wake_sender.set()

        async def _send_json_safe(payload: Dict[str, Any]) -> None:
            async with send_lock:
                await asyncio.wait_for(websocket.send_json(payload), timeout=5.0)

        async def _send_bytes_safe(payload: bytes) -> None:
            async with send_lock:
                await asyncio.wait_for(websocket.send_bytes(payload), timeout=5.0)

        _sync_subscriptions(active_cams)

        try:
            await _send_json_safe(
                {
                    "type": "hello",
                    "order": list(CAMERA_ORDER),
                    "cameras": state["cameras"],
                    "fps": state["fps_label"],
                    "scale": state["scale"],
                }
            )

            async def _receiver_loop() -> None:
                while True:
                    raw_text = await websocket.receive_text()
                    try:
                        msg = json.loads(raw_text)
                    except ValueError:
                        continue
                    if not isinstance(msg, dict):
                        continue
                    mtype = msg.get("type")
                    if mtype == "ping":
                        await _send_json_safe({"type": "pong", "ts": time.time()})
                    elif mtype == "config":
                        try:
                            reset_all = False
                            if "fps" in msg and msg["fps"] is not None:
                                parsed_fps = _parse_fps_param(str(msg["fps"]))
                                state["max_fps"] = parsed_fps
                                state["fps_label"] = (
                                    "native"
                                    if parsed_fps is None
                                    else (str(int(parsed_fps)) if float(parsed_fps).is_integer() else str(parsed_fps))
                                )
                            if "scale" in msg and msg["scale"] is not None:
                                new_scale = normalize_scale(str(msg["scale"]))
                                if new_scale != state["scale"]:
                                    state["scale"] = new_scale
                                    reset_all = True
                            next_cams = (
                                _parse_cameras_list(msg["cameras"])
                                if "cameras" in msg
                                else list(state["cameras"])
                            )
                            _sync_subscriptions(next_cams, reset_all=reset_all)
                            await _send_json_safe(
                                {
                                    "type": "config_ack",
                                    "cameras": state["cameras"],
                                    "fps": state["fps_label"],
                                    "scale": state["scale"],
                                }
                            )
                        except RobotControlError as exc:
                            await _send_json_safe({"type": "error", "code": exc.code, "message": str(exc)})

            async def _sender_loop() -> None:
                while True:
                    wake_sender.clear()
                    cams_snapshot = list(state["cameras"])
                    cur_scale = str(state["scale"])
                    cur_max_fps = state["max_fps"]
                    min_interval = (1.0 / cur_max_fps) if (cur_max_fps is not None and cur_max_fps > 0) else 0.0
                    sent_any = False
                    min_wait = 2.0

                    for name in cams_snapshot:
                        if name not in subscribed:
                            continue
                        relay = controller.cameras.get_relay(name)
                        seq = relay.frame_seq
                        prev_seq = last_sent_seq.get(name, -1)
                        if seq <= prev_seq or relay.last_frame is None:
                            continue
                        if prev_seq < 0 and (
                            relay.last_frame_at is None or (time.monotonic() - relay.last_frame_at) > 3.0
                        ):
                            continue
                        now = time.monotonic()
                        if min_interval > 0.0:
                            due_in = min_interval - (now - last_sent_at.get(name, 0.0))
                            if due_in > 0.002:
                                min_wait = min(min_wait, due_in)
                                continue
                        latest = await relay.get_latest_scaled_frame(cur_scale)
                        if latest is None or name not in subscribed:
                            continue
                        actual_seq, jpeg_bytes, (w, h) = latest
                        if actual_seq <= last_sent_seq.get(name, -1):
                            continue
                        packet = encode_ws_camera_frame(name, cur_scale, w, h, actual_seq, jpeg_bytes)
                        await _send_bytes_safe(packet)
                        if name in subscribed:
                            last_sent_seq[name] = actual_seq
                            last_sent_at[name] = time.monotonic()
                        sent_any = True

                    if sent_any:
                        continue
                    try:
                        await asyncio.wait_for(wake_sender.wait(), timeout=max(0.01, min_wait))
                    except asyncio.TimeoutError:
                        continue

            recv_task = asyncio.create_task(_receiver_loop(), name="cam_ws_recv")
            send_task = asyncio.create_task(_sender_loop(), name="cam_ws_send")
            try:
                done, pending = await asyncio.wait(
                    {recv_task, send_task},
                    return_when=asyncio.FIRST_COMPLETED,
                )
                for task in pending:
                    task.cancel()
                await asyncio.gather(*pending, return_exceptions=True)
                for task in done:
                    if not task.cancelled():
                        exc = task.exception()
                        if exc is not None and not isinstance(exc, (WebSocketDisconnect, ConnectionResetError)):
                            pass
            finally:
                for task in (recv_task, send_task):
                    if not task.done():
                        task.cancel()
                        await asyncio.gather(task, return_exceptions=True)
        except (WebSocketDisconnect, ConnectionResetError, asyncio.CancelledError):
            pass
        finally:
            _sync_subscriptions([])

    @router.get("/cameras/{camera}/snapshot")
    async def camera_snapshot(
        camera: str,
        scale: Literal["full", "half"] = Query(default="full"),
    ) -> Response:
        try:
            meta, jpeg = await controller.cameras.capture_one(camera, scale=scale)
            return Response(
                content=jpeg,
                media_type="image/jpeg",
                headers={
                    "Cache-Control": "no-store, no-cache, must-revalidate",
                    "X-Camera-Width": str(meta["width"]),
                    "X-Camera-Height": str(meta["height"]),
                    "X-Camera-Scale": meta["scale"],
                },
            )
        except RobotControlError as exc:
            _raise_http(exc)

    @router.get("/cameras/{camera}/stream")
    async def camera_stream(
        camera: str,
        fps: str = Query(default="5", description="1~60 或 native（原生帧率），默认 5 FPS"),
        scale: Literal["full", "half"] = Query(default="full", description="full 全分辨率 / half 半分辨率（宽高各一半）"),
    ) -> StreamingResponse:
        try:
            max_fps = _parse_fps_param(fps)
            relay = controller.cameras.get_relay(camera)
        except RobotControlError as exc:
            _raise_http(exc)
        return StreamingResponse(
            relay.iter_mjpeg(max_fps=max_fps, scale=scale),
            media_type="multipart/x-mixed-replace; boundary=frame",
            headers={
                "Cache-Control": "no-store, no-cache, must-revalidate",
                "Pragma": "no-cache",
            },
        )

    @router.post("/cameras/capture")
    async def capture_cameras(req: CameraCaptureRequest) -> Dict[str, Any]:
        try:
            return await controller.capture_cameras(req.cameras, bbox=req.bbox, scale=req.scale, as_base64=True)
        except RobotControlError as exc:
            _raise_http(exc)

    @router.post("/joints/move")
    async def move_joints(req: JointsMoveRequest) -> Dict[str, Any]:
        try:
            return await controller.move_joints(
                left_deg=req.left_deg,
                right_deg=req.right_deg,
                duration_s=req.duration_s,
                wait=req.wait,
            )
        except RobotControlError as exc:
            _raise_http(exc)

    @router.post("/joints/nudge")
    async def nudge_joint(req: JointNudgeRequest) -> Dict[str, Any]:
        try:
            return await controller.nudge_joint(
                arm=req.arm,
                joint_index=req.joint_index,
                delta_deg=req.delta_deg,
                duration_s=req.duration_s,
            )
        except RobotControlError as exc:
            _raise_http(exc)

    @router.post("/joints/default")
    async def reset_joints_default(req: JointsDefaultRequest) -> Dict[str, Any]:
        try:
            return await controller.reset_joints_default(arm=req.arm, duration_s=req.duration_s)
        except RobotControlError as exc:
            _raise_http(exc)

    @router.post("/eef/delta")
    async def move_eef_delta(req: EefDeltaRequest) -> Dict[str, Any]:
        for axis in "xyz":
            for key, units in (("d", ("m", "mm")), ("r", ("rad", "deg"))):
                if all(getattr(req, f"{key}{axis}_{unit}") is not None for unit in units):
                    raise HTTPException(422, "同一轴只能指定一种单位")
        try:
            dx_m = req.dx_m if req.dx_m is not None else (req.dx_mm / 1000.0 if req.dx_mm is not None else 0.0)
            dy_m = req.dy_m if req.dy_m is not None else (req.dy_mm / 1000.0 if req.dy_mm is not None else 0.0)
            dz_m = req.dz_m if req.dz_m is not None else (req.dz_mm / 1000.0 if req.dz_mm is not None else 0.0)
            rx_rad = req.rx_rad if req.rx_rad is not None else (math.radians(req.rx_deg) if req.rx_deg is not None else 0.0)
            ry_rad = req.ry_rad if req.ry_rad is not None else (math.radians(req.ry_deg) if req.ry_deg is not None else 0.0)
            rz_rad = req.rz_rad if req.rz_rad is not None else (math.radians(req.rz_deg) if req.rz_deg is not None else 0.0)
            return await controller.move_eef_delta(
                arm=req.arm,
                dx_m=dx_m,
                dy_m=dy_m,
                dz_m=dz_m,
                rx_rad=rx_rad,
                ry_rad=ry_rad,
                rz_rad=rz_rad,
                frame=req.frame,
            )
        except RobotControlError as exc:
            _raise_http(exc)

    @router.post("/eef/pose")
    async def move_eef_pose(req: EefPoseRequest) -> Dict[str, Any]:
        if req.euler_deg is not None and req.quaternion_xyzw is not None:
            raise HTTPException(422, "请只选一种姿态表示")
        try:
            return await controller.move_eef_pose(
                arm=req.arm,
                position_m=req.position_m,
                quaternion_xyzw=req.quaternion_xyzw,
                euler_deg=req.euler_deg,
            )
        except RobotControlError as exc:
            _raise_http(exc)

    @router.post("/gripper/set")
    async def set_gripper(req: GripperSetRequest) -> Dict[str, Any]:
        try:
            return await controller.set_gripper(
                side=req.side,
                opening_mm=req.opening_mm,
                speed=req.speed,
                force=req.force,
                wait=req.wait,
            )
        except RobotControlError as exc:
            _raise_http(exc)

    @router.post("/gripper/default")
    async def reset_grippers_default(req: GripperDefaultRequest) -> Dict[str, Any]:
        try:
            return await controller.reset_grippers_default(
                side=req.side,
                speed=req.speed,
                force=req.force,
            )
        except RobotControlError as exc:
            _raise_http(exc)

    @router.post("/head/move")
    async def move_head(req: HeadMoveRequest) -> Dict[str, Any]:
        try:
            return await controller.move_head(
                pitch_deg=req.pitch_deg,
                yaw_deg=req.yaw_deg,
                duration_s=req.duration_s,
                wait=req.wait,
            )
        except RobotControlError as exc:
            _raise_http(exc)

    @router.post("/head/default")
    async def reset_head_default(req: HeadDefaultRequest) -> Dict[str, Any]:
        try:
            return await controller.reset_head_default(duration_s=req.duration_s)
        except RobotControlError as exc:
            _raise_http(exc)

    @router.post("/reset-all")
    async def reset_all() -> Dict[str, Any]:
        try:
            return await controller.reset_all_defaults()
        except RobotControlError as exc:
            _raise_http(exc)

    @router.post("/cancel")
    async def cancel_motion() -> Dict[str, Any]:
        return await controller.cancel_motion()

    return router
