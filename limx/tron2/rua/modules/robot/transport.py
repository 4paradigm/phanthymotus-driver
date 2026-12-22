"""Direct WebSocket & HTTP transport to LimX TRON2 hardware (independent of PhanthyMotus/ROS2)."""

from __future__ import annotations

import asyncio
from contextlib import contextmanager
from contextvars import ContextVar
import json
import logging
import math
import re
import time
from typing import Any, Dict, Iterator, List, Optional, Sequence, Tuple
import uuid

import aiohttp

from ...core import active_trace
from . import rotation
from .config import AppConfig
from .constants import (
    ARM_LOWER_RAD,
    ARM_UPPER_RAD,
    BASE_FRAME,
    GRIPPER_MAX_OPENING_MM,
    GRIPPER_MAX_RAW,
    HEAD_COORDINATE_CONVENTION,
    HEAD_PITCH_DEG_LIMITS,
    HEAD_VENDOR_RAD_LIMITS,
    HEAD_YAW_DEG_LIMITS,
    MOVE_P_BOUNDS_M,
    STATUS_FIELDS,
    TCP_FRAMES,
    gripper_mm_to_raw,
    gripper_raw_to_mm,
    head_user_deg_to_vendor_rad,
    head_vendor_rad_to_user_deg,
)

LOG = logging.getLogger("rua.robot.transport")


class MotionCancelledBeforeSend(Exception):
    """Cooperative stop observed before writing a motion request."""


_motion_stops: ContextVar[Tuple[asyncio.Event, ...]] = ContextVar("motion_stops", default=())


@contextmanager
def motion_cancel_scope(*events: Optional[asyncio.Event]) -> Iterator[None]:
    """Carry the controller's stop signals into the socket writer for this action only."""
    token = _motion_stops.set(tuple(event for event in events if event is not None))
    try:
        yield
    finally:
        _motion_stops.reset(token)


def check_motion_cancelled() -> None:
    if any(event.is_set() for event in _motion_stops.get()):
        raise MotionCancelledBeforeSend()


class RobotControlError(ValueError):
    """Structured hardware or validation error."""

    def __init__(
        self,
        message: str,
        *,
        code: str = "robot_error",
        motion_sent: Optional[bool] = False,
        http_status: int = 400,
    ) -> None:
        super().__init__(message)
        self.code = code
        self.motion_sent = motion_sent
        self.http_status = http_status


def _reject_constant(value: str) -> None:
    raise ValueError(f"Non-finite JSON number: {value}")


def _is_finite(value: Any) -> bool:
    try:
        return not isinstance(value, bool) and isinstance(value, (int, float)) and math.isfinite(value)
    except OverflowError:
        return False


def moveh_uses_yaw_first(sw_version: Optional[str]) -> bool:
    """TRON2 firmware >= 2.7.16 expects request_moveh.data.joint in [yaw, pitch] order."""
    if not isinstance(sw_version, str):
        return False
    match = re.search(r"(\d+)\.(\d+)\.(\d+)", sw_version)
    if not match:
        return False
    return tuple(int(part) for part in match.groups()) >= (2, 7, 16)


def check_motion_readiness(info: Optional[Dict[str, Any]]) -> Dict[str, Any]:
    """Validate LimX upper-level developer mode readiness."""
    if not isinstance(info, dict):
        return {"ready": False, "reason": "未收到机器人状态信息"}
    if info.get("working_mode") != "developer_mode":
        return {"ready": False, "reason": f"机器人当前模式为 {info.get('working_mode')!r}，需要 developer_mode"}
    for key in ("working_mode_valid", "collision_enable_valid", "compliant_enable_valid"):
        if info.get(key) is not True:
            return {"ready": False, "reason": f"机器人状态字段 {key} 无效"}
    if info.get("collision_enable") is not True:
        return {"ready": False, "reason": "碰撞保护未开启 (collision_enable != true)"}
    if info.get("compliant_enable") is not False:
        return {"ready": False, "reason": "柔顺/拖动模式已开启，请关闭后再运动"}
    motor = info.get("motor")
    if motor is not None and motor != "OK":
        return {"ready": False, "reason": f"电机状态异常: {motor}"}
    return {"ready": True, "reason": None}


def validate_arm_joints_rad(joint_rad: Sequence[float], duration_s: float) -> Tuple[List[float], float]:
    if not isinstance(joint_rad, (list, tuple)) or len(joint_rad) != 14:
        raise RobotControlError("MoveJ 需要 14 个手臂关节弧度值（左臂7 + 右臂7）", code="invalid_joints")
    result: List[float] = []
    for idx, val in enumerate(joint_rad):
        if not _is_finite(val):
            raise RobotControlError(f"关节索引 {idx} 不是有限数值", code="invalid_joints")
        lo, hi = ARM_LOWER_RAD[idx], ARM_UPPER_RAD[idx]
        if not lo <= float(val) <= hi:
            arm_label = f"左臂 J{idx + 1}" if idx < 7 else f"右臂 J{idx - 6}"
            raise RobotControlError(
                f"{arm_label} 目标 {math.degrees(val):.2f}° 超出限位 "
                f"[{math.degrees(lo):.1f}°, {math.degrees(hi):.1f}°]",
                code="joint_out_of_range",
            )
        result.append(float(val))
    if not _is_finite(duration_s) or not 0.1 <= float(duration_s) <= 60.0:
        raise RobotControlError("运动时间必须在 0.1 ~ 60.0 秒之间", code="invalid_duration")
    return result, float(duration_s)


def validate_head_deg(pitch_deg: float, yaw_deg: float, duration_s: float) -> Tuple[float, float, float]:
    if not _is_finite(pitch_deg) or not _is_finite(yaw_deg):
        raise RobotControlError("头部俯仰和偏航角度必须是有效数字", code="invalid_head")
    p, y = float(pitch_deg), float(yaw_deg)
    if not HEAD_PITCH_DEG_LIMITS[0] <= p <= HEAD_PITCH_DEG_LIMITS[1]:
        raise RobotControlError(
            f"头部俯仰 {p:.2f}° 超出范围 [{HEAD_PITCH_DEG_LIMITS[0]}°, {HEAD_PITCH_DEG_LIMITS[1]}°]",
            code="head_out_of_range",
        )
    if not HEAD_YAW_DEG_LIMITS[0] <= y <= HEAD_YAW_DEG_LIMITS[1]:
        raise RobotControlError(
            f"头部偏航 {y:.2f}° 超出范围 [{HEAD_YAW_DEG_LIMITS[0]}°, {HEAD_YAW_DEG_LIMITS[1]}°]",
            code="head_out_of_range",
        )
    v_pitch, v_yaw = head_user_deg_to_vendor_rad(p, y)
    if not (HEAD_VENDOR_RAD_LIMITS[0][0] <= v_pitch <= HEAD_VENDOR_RAD_LIMITS[0][1]):
        raise RobotControlError("头部俯仰超出厂家弧度限位", code="head_out_of_range")
    if not (HEAD_VENDOR_RAD_LIMITS[1][0] <= v_yaw <= HEAD_VENDOR_RAD_LIMITS[1][1]):
        raise RobotControlError("头部偏航超出厂家弧度限位", code="head_out_of_range")
    if not _is_finite(duration_s) or not 0.1 <= float(duration_s) <= 60.0:
        raise RobotControlError("头部运动时间必须在 0.1 ~ 60.0 秒之间", code="invalid_duration")
    return p, y, float(duration_s)


def validate_movep_pose(side: str, pose_xyzw: Sequence[float]) -> List[float]:
    if side not in ("left", "right"):
        raise RobotControlError("arm 必须为 left 或 right", code="invalid_arm")
    if not isinstance(pose_xyzw, (list, tuple)) or len(pose_xyzw) != 7 or not all(_is_finite(v) for v in pose_xyzw):
        raise RobotControlError(f"{side} 末端位姿必须是 7 个有效数字 [x,y,z,qx,qy,qz,qw]", code="invalid_pose")
    if not rotation.is_unit(pose_xyzw[3:]):
        raise RobotControlError(f"{side} 姿态四元数不是单位四元数", code="invalid_quaternion")
    bounds = MOVE_P_BOUNDS_M[side]
    axis_names = ("X", "Y", "Z")
    for axis, val, (lo, hi) in zip(axis_names, pose_xyzw[:3], bounds):
        if not lo <= float(val) <= hi:
            raise RobotControlError(
                f"{side} 臂末端 {axis}={val:.4f}m 超出工作空间 [{lo:.3f}, {hi:.3f}]m",
                code="pose_out_of_bounds",
            )
    q = rotation.canonical(pose_xyzw[3:])
    return [float(pose_xyzw[0]), float(pose_xyzw[1]), float(pose_xyzw[2]), *q]


def parse_vendor_move_pose(data: Dict[str, Any]) -> Dict[str, List[float]]:
    """Convert TRON2 response_get_move_pose (wxyz) -> canonical public xyzw."""
    if not isinstance(data, dict) or data.get("result") != "success":
        raise RobotControlError("获取末端位姿失败", code="pose_read_failed", http_status=503)
    poses: Dict[str, List[float]] = {}
    for side in ("left", "right"):
        xyz = data.get(f"{side}_position")
        quat = data.get(f"{side}_quat")
        if (
            not isinstance(xyz, (list, tuple))
            or len(xyz) != 3
            or not all(_is_finite(v) for v in xyz)
            or not isinstance(quat, (list, tuple))
            or len(quat) != 4
            or not all(_is_finite(v) for v in quat)
            or not rotation.is_unit(quat)
        ):
            raise RobotControlError(f"厂家返回的 {side} 末端位姿数据格式无效", code="invalid_vendor_pose", http_status=502)
        # Vendor MoveP quaternion is [w, x, y, z]; public RUA convention is [x, y, z, w].
        q = rotation.canonical((quat[1], quat[2], quat[3], quat[0]))
        poses[side] = [float(xyz[0]), float(xyz[1]), float(xyz[2]), *q]
    return poses


def parse_vendor_gripper_state(data: Dict[str, Any]) -> Dict[str, Any]:
    if not isinstance(data, dict) or data.get("result") != "success":
        raise RobotControlError("获取夹爪状态失败", code="gripper_read_failed", http_status=503)
    out: Dict[str, Any] = {"timestamp": data.get("timestamp")}
    for side in ("left", "right"):
        opening_raw = float(data.get(f"{side}_opening", 0.0))
        speed = float(data.get(f"{side}_speed", 0.0))
        force = float(data.get(f"{side}_force", 0.0))
        out[side] = {
            "opening_raw": round(opening_raw, 2),
            "opening_mm": gripper_raw_to_mm(opening_raw),
            "opening_m": round(gripper_raw_to_mm(opening_raw) / 1000.0, 5),
            "opening_pct": round(min(100.0, max(0.0, opening_raw * 100.0 / GRIPPER_MAX_RAW)), 1),
            "speed": round(speed, 2),
            "force": round(force, 2),
        }
    return out


def format_pose_dict(side: str, pose_xyzw: Sequence[float]) -> Dict[str, Any]:
    q = rotation.canonical(pose_xyzw[3:])
    roll, pitch, yaw = rotation.quat_to_euler_xyz(q)
    return {
        "frame": BASE_FRAME,
        "tcp_frame": TCP_FRAMES[side],
        "position_m": [round(float(v), 6) for v in pose_xyzw[:3]],
        "position_mm": [round(float(v) * 1000.0, 2) for v in pose_xyzw[:3]],
        "quaternion_xyzw": [round(float(v), 6) for v in q],
        "euler_deg": [
            round(math.degrees(roll), 2),
            round(math.degrees(pitch), 2),
            round(math.degrees(yaw), 2),
        ],
        "axes_in_reference": rotation.axes_in_reference(q),
    }


def _parse_battery(info: Optional[Dict[str, Any]]) -> Optional[Dict[str, Any]]:
    if not isinstance(info, dict):
        return None
    raw_bat = info.get("battery")
    try:
        soc = float(raw_bat) if raw_bat is not None else None
    except (TypeError, ValueError):
        soc = None
    if soc is not None and not (0.0 <= soc <= 100.0 and math.isfinite(soc)):
        soc = None
    return {
        "soc": round(soc, 1) if soc is not None else None,
        "voltage_mv": info.get("bms_voltage"),
        "current_ma": info.get("bms_current") if info.get("bms_current_valid") else None,
        "cycle": info.get("bms_charging_cycle"),
    }


class Tron2Transport:
    """Persistent async WebSocket client to LimX TRON2 with dedicated RX dispatcher."""

    def __init__(self, config: AppConfig, session: Optional[aiohttp.ClientSession] = None) -> None:
        self.config = config
        self._external_session = session
        self._session: Optional[aiohttp.ClientSession] = session
        self._ws: Optional[aiohttp.ClientWebSocketResponse] = None
        self._send_lock = asyncio.Lock()
        self._pending: Dict[str, Tuple[str, asyncio.Future]] = {}

        self.connected = False
        self.serial: Optional[str] = config.robot_serial or None
        self.info: Optional[Dict[str, Any]] = None
        self.info_at: Optional[float] = None
        self.joints: Optional[Dict[str, Any]] = None
        self.joints_at: Optional[float] = None
        self.poses: Optional[Dict[str, List[float]]] = None
        self.poses_at: Optional[float] = None
        self.grippers: Optional[Dict[str, Any]] = None
        self.grippers_at: Optional[float] = None
        self.last_error: Optional[str] = None
        self.last_rtt_ms: Optional[float] = None

        self._fast_leases: set[object] = set()
        self._poll_wake: Optional[asyncio.Event] = None
        self._stopping = False
        self._run_task: Optional[asyncio.Task] = None

    async def start(self) -> None:
        if self._run_task is not None and not self._run_task.done():
            return
        self._stopping = False
        self._poll_wake = asyncio.Event()
        if self._session is None:
            self._session = aiohttp.ClientSession(
                trust_env=False,
                timeout=aiohttp.ClientTimeout(total=10),
            )
        self._run_task = asyncio.create_task(self._connection_supervisor(), name="tron2_ws_supervisor")

    async def stop(self) -> None:
        self._stopping = True
        if self._poll_wake is not None:
            self._poll_wake.set()
        if self._ws is not None and not self._ws.closed:
            await self._ws.close()
        if self._run_task is not None:
            self._run_task.cancel()
            await asyncio.gather(self._run_task, return_exceptions=True)
            self._run_task = None
        self._fail_all_pending("Transport stopped")
        if self._external_session is None and self._session is not None:
            await self._session.close()
            self._session = None

    @contextmanager
    def fast_poll_lease(self) -> Iterator[None]:
        token = object()
        self._fast_leases.add(token)
        if self._poll_wake is not None:
            self._poll_wake.set()
        try:
            yield
        finally:
            self._fast_leases.discard(token)
            if self._poll_wake is not None:
                self._poll_wake.set()

    def _fail_all_pending(self, reason: str) -> None:
        for guid, (_, fut) in list(self._pending.items()):
            self._pending.pop(guid, None)
            if not fut.done():
                fut.set_exception(
                    RobotControlError(f"机器人连接中断: {reason}", code="disconnected", motion_sent=None, http_status=503)
                )

    def _reset_connection_state(self, reason: Optional[str]) -> None:
        self.connected = False
        self._ws = None
        self.last_error = reason
        self._fail_all_pending(reason or "disconnected")
        if not self.config.robot_serial:
            self.serial = None

    async def _connection_supervisor(self) -> None:
        while not self._stopping:
            rx_task: Optional[asyncio.Task] = None
            poll_task: Optional[asyncio.Task] = None
            try:
                assert self._session is not None
                LOG.info("Connecting to TRON2 WebSocket at %s", self.config.robot_ws_url)
                async with self._session.ws_connect(
                    self.config.robot_ws_url,
                    autoping=True,
                    heartbeat=15.0,
                    max_msg_size=512 * 1024,
                ) as ws:
                    self._ws = ws
                    self.last_error = None
                    rx_task = asyncio.create_task(self._rx_loop(ws), name="tron2_ws_rx")

                    # Wait briefly for initial notify_robot_info carrying accid.
                    deadline = time.monotonic() + self.config.response_timeout_s
                    while not self.connected and time.monotonic() < deadline and not rx_task.done():
                        await asyncio.sleep(0.05)
                    if not self.connected:
                        raise TimeoutError("Timed out waiting for notify_robot_info")

                    LOG.info(
                        "Connected to TRON2 %s (fw=%s, mode=%s)",
                        self.serial,
                        (self.info or {}).get("sw_version"),
                        (self.info or {}).get("working_mode"),
                    )
                    poll_task = asyncio.create_task(self._poll_loop(), name="tron2_ws_poll")
                    done, pending = await asyncio.wait(
                        {rx_task, poll_task},
                        return_when=asyncio.FIRST_COMPLETED,
                    )
                    for task in pending:
                        task.cancel()
                    await asyncio.gather(*pending, return_exceptions=True)
                    for task in done:
                        if not task.cancelled():
                            exc = task.exception()
                            if exc is not None and not self._stopping:
                                raise exc
            except asyncio.CancelledError:
                break
            except Exception as exc:
                msg = f"{type(exc).__name__}: {exc}" if str(exc) else type(exc).__name__
                LOG.warning("TRON2 WebSocket disconnected (%s); retrying in 2s", msg)
                self._reset_connection_state(msg)
            finally:
                for task in (poll_task, rx_task):
                    if task is not None and not task.done():
                        task.cancel()
                        await asyncio.gather(task, return_exceptions=True)
                self._reset_connection_state(self.last_error)

            if not self._stopping:
                await asyncio.sleep(2.0)

    async def _rx_loop(self, ws: aiohttp.ClientWebSocketResponse) -> None:
        async for msg in ws:
            if msg.type in (
                aiohttp.WSMsgType.CLOSE,
                aiohttp.WSMsgType.CLOSED,
                aiohttp.WSMsgType.CLOSING,
                aiohttp.WSMsgType.ERROR,
            ):
                if self._stopping:
                    return
                raise ConnectionError("TRON2 WebSocket closed")
            if msg.type != aiohttp.WSMsgType.TEXT:
                continue
            try:
                body = json.loads(msg.data, parse_constant=_reject_constant)
            except ValueError:
                continue
            if not isinstance(body, dict):
                continue
            self._handle_message(body)
        if self._stopping:
            return
        raise ConnectionError("TRON2 WebSocket stream ended")

    def _handle_message(self, body: Dict[str, Any]) -> None:
        title = body.get("title")
        accid = body.get("accid")
        data = body.get("data")

        if title == "notify_robot_info" and isinstance(data, dict):
            serial = accid or data.get("accid")
            if isinstance(serial, str) and serial:
                if self.config.robot_serial and serial != self.config.robot_serial:
                    LOG.warning("Ignoring robot_info for mismatched serial %s", serial)
                    return
                self.serial = serial
                self.info = dict(data)
                self.info_at = time.monotonic()
                self.connected = True
                self.last_error = None

        guid = body.get("guid")
        if guid and guid in self._pending:
            expected_title, fut = self._pending[guid]
            if not fut.done():
                if title == expected_title:
                    self._pending.pop(guid, None)
                    fut.set_result(data)
                elif title == "notify_invalid_request":
                    self._pending.pop(guid, None)
                    fut.set_result({"result": "fail_invalid_cmd"})

    async def _poll_loop(self) -> None:
        next_pose_at = 0.0
        while not self._stopping and self.connected:
            started = time.monotonic()
            try:
                await self.get_joint_state()
                now = time.monotonic()
                pose_interval = 0.12 if self._fast_leases else self.config.pose_poll_interval_s
                if now >= next_pose_at:
                    await self.get_move_pose()
                    await self.get_gripper_state()
                    next_pose_at = time.monotonic() + pose_interval
            except asyncio.CancelledError:
                raise
            except RobotControlError as exc:
                if exc.code == "disconnected":
                    raise
                LOG.debug("Poll step failed: %s", exc)
            except Exception as exc:
                LOG.debug("Poll step unexpected error: %s", exc)

            interval = 0.08 if self._fast_leases else self.config.poll_interval_s
            delay = max(0.01, interval - (time.monotonic() - started))
            if self._poll_wake is not None:
                self._poll_wake.clear()
                try:
                    await asyncio.wait_for(self._poll_wake.wait(), timeout=delay)
                except asyncio.TimeoutError:
                    pass
            else:
                await asyncio.sleep(delay)

    async def _rpc(
        self,
        title: str,
        data: Dict[str, Any],
        *,
        expected_response: Optional[str] = None,
        timeout_s: Optional[float] = None,
        is_motion: bool = False,
    ) -> Dict[str, Any]:
        if not self.connected or self._ws is None or self._ws.closed or not self.serial:
            raise RobotControlError(
                "机器人未连接，无法执行请求",
                code="disconnected",
                motion_sent=False,
                http_status=503,
            )

        guid = str(uuid.uuid4())
        expected = expected_response or title.replace("request_", "response_", 1)
        loop = asyncio.get_running_loop()
        fut: asyncio.Future = loop.create_future()
        self._pending[guid] = (expected, fut)
        sent = False
        started = time.monotonic()
        payload = {
            "title": title,
            "accid": self.serial,
            "guid": guid,
            "timestamp": int(time.time() * 1000),
            "data": data,
        }

        async def write_request() -> None:
            # MoveH status checks and the send lock can both yield after the
            # controller's last stop check. Poll only motion RPCs here.
            if is_motion:
                check_motion_cancelled()
            if self._ws is None or self._ws.closed:
                raise RobotControlError("机器人连接已断开", code="disconnected", motion_sent=False, http_status=503)
            trace = active_trace.get()
            # A cycle starting at home begins by opening the closed gripper.
            # Use the send time, including this first action, after cancellation checks.
            if trace is not None and is_motion and title in ("request_movep", "request_set_limx_2fclaw_cmd"):
                trace.sent()
            await self._ws.send_json(payload)

        try:
            async with self._send_lock:
                await asyncio.wait_for(write_request(), timeout=3.0)
                sent = True
            reply = await asyncio.wait_for(fut, timeout=timeout_s or self.config.response_timeout_s)
            self.last_rtt_ms = round((time.monotonic() - started) * 1000.0, 2)
            if not isinstance(reply, dict):
                raise RobotControlError(
                    f"机器人返回格式异常 ({title})",
                    code="malformed_reply",
                    motion_sent=True if is_motion else False,
                    http_status=502,
                )
            return reply
        except RobotControlError:
            raise
        except (OSError, aiohttp.ClientError, asyncio.TimeoutError) as exc:
            raise RobotControlError(
                f"请求 {title} 超时或通信失败: {exc}",
                code="rpc_timeout",
                motion_sent=(True if sent else None) if is_motion else False,
                http_status=504,
            ) from exc
        finally:
            self._pending.pop(guid, None)
            if not fut.done():
                fut.cancel()

    def ensure_motion_ready(self) -> Dict[str, Any]:
        if not self.connected or self.info is None:
            raise RobotControlError("机器人未连接", code="disconnected", motion_sent=False, http_status=503)
        if self.info_at is None or time.monotonic() - self.info_at > self.config.stale_after_s:
            raise RobotControlError("机器人状态已过期", code="status_stale", motion_sent=False, http_status=503)
        readiness = check_motion_readiness(self.info)
        if not readiness["ready"]:
            raise RobotControlError(
                str(readiness["reason"]),
                code="robot_not_ready",
                motion_sent=False,
                http_status=409,
            )
        return self.info

    async def get_joint_state(self) -> Dict[str, Any]:
        reply = await self._rpc("request_get_joint_state", {})
        if reply.get("result") != "success":
            raise RobotControlError("读取关节状态失败", code="joint_read_failed", http_status=503)
        q = reply.get("q")
        if not isinstance(q, list) or len(q) < 16 or not all(_is_finite(v) for v in q):
            raise RobotControlError("关节反馈数据长度异常（需要 16 轴）", code="invalid_joint_state", http_status=502)
        q_f = [float(v) for v in q[:16]]
        dq_raw = reply.get("dq") or []
        tau_raw = reply.get("tau") or []
        dq = [float(v) for v in dq_raw[:16]] if len(dq_raw) >= 16 and all(_is_finite(v) for v in dq_raw[:16]) else [0.0] * 16
        tau = [float(v) for v in tau_raw[:16]] if len(tau_raw) >= 16 and all(_is_finite(v) for v in tau_raw[:16]) else [0.0] * 16
        parsed = {
            "q": q_f,
            "q_deg": [round(math.degrees(v), 3) for v in q_f],
            "dq": dq,
            "tau": tau,
            "robot_timestamp": reply.get("timestamp"),
            "received_at": time.time(),
        }
        self.joints = parsed
        self.joints_at = time.monotonic()
        return parsed

    async def get_move_pose(self) -> Dict[str, List[float]]:
        reply = await self._rpc("request_get_move_pose", {})
        poses = parse_vendor_move_pose(reply)
        self.poses = poses
        self.poses_at = time.monotonic()
        return poses

    async def get_gripper_state(self) -> Dict[str, Any]:
        reply = await self._rpc("request_get_limx_2fclaw_state", {})
        parsed = parse_vendor_gripper_state(reply)
        self.grippers = parsed
        self.grippers_at = time.monotonic()
        return parsed

    async def check_head_control_status(self) -> Dict[str, Any]:
        """Query vendor HTTP 8888 /get_robot_info to ensure VR head-follow is disabled."""
        assert self._session is not None
        url = self.config.head_info_url
        try:
            async with self._session.get(
                url,
                allow_redirects=False,
                timeout=aiohttp.ClientTimeout(total=3.0),
            ) as resp:
                if resp.status != 200:
                    raise RobotControlError(
                        f"无法获取头部控制状态 (HTTP {resp.status})",
                        code="head_status_unavailable",
                        http_status=503,
                    )
                raw = await resp.read()
                body = json.loads(raw, parse_constant=_reject_constant)
        except RobotControlError:
            raise
        except Exception as exc:
            raise RobotControlError(
                f"无法连接机器人头部状态接口 ({url}): {exc}",
                code="head_status_unavailable",
                http_status=503,
            ) from exc

        data = body.get("data", body) if isinstance(body, dict) else {}
        if (
            not isinstance(data, dict)
            or data.get("enable_vr_follow_head_valid") is not True
            or not isinstance(data.get("enable_vr_follow_head"), bool)
        ):
            raise RobotControlError("头部 VR 跟随状态字段缺失，已中止发送", code="head_status_invalid", http_status=503)
        if data["enable_vr_follow_head"]:
            raise RobotControlError(
                "机器人 VR 头部跟随已开启，请先关闭后再控制头部",
                code="head_vr_follow_enabled",
                http_status=409,
            )
        if data.get("working_mode") != "developer_mode" or data.get("working_mode_valid") is not True:
            raise RobotControlError("机器人未处于上层开发模式，无法转动头部", code="robot_not_ready", http_status=409)
        return {"vr_head_follow": False, "working_mode": data.get("working_mode")}

    async def send_movej(self, joint_rad_14: Sequence[float], duration_s: float) -> Dict[str, Any]:
        joints, dur = validate_arm_joints_rad(joint_rad_14, duration_s)
        self.ensure_motion_ready()
        reply = await self._rpc("request_movej", {"joint": joints, "time": dur}, is_motion=True)
        if reply.get("result") != "success":
            raise RobotControlError(
                f"机器人拒绝 MoveJ 指令: {reply.get('result')}",
                code="vendor_rejected",
                motion_sent=True,
                http_status=409,
            )
        return reply

    async def send_moveh(self, pitch_deg: float, yaw_deg: float, duration_s: float) -> Dict[str, Any]:
        p, y, dur = validate_head_deg(pitch_deg, yaw_deg, duration_s)
        info = self.ensure_motion_ready()
        await self.check_head_control_status()
        vendor_pitch, vendor_yaw = head_user_deg_to_vendor_rad(p, y)
        wire_joint = [vendor_yaw, vendor_pitch] if moveh_uses_yaw_first(info.get("sw_version")) else [vendor_pitch, vendor_yaw]
        reply = await self._rpc("request_moveh", {"joint": wire_joint, "time": dur}, is_motion=True)
        result = reply.get("result")
        if result not in ("success", "accepted"):
            raise RobotControlError(
                f"机器人拒绝 MoveH 指令: {result}",
                code="vendor_rejected",
                motion_sent=True,
                http_status=409,
            )
        return reply

    async def send_movep(
        self,
        left_pose_xyzw: Sequence[float],
        right_pose_xyzw: Sequence[float],
        duration_s: float,
    ) -> Dict[str, Any]:
        left = validate_movep_pose("left", left_pose_xyzw)
        right = validate_movep_pose("right", right_pose_xyzw)
        if not _is_finite(duration_s) or not 0.1 <= float(duration_s) <= 60.0:
            raise RobotControlError("MoveP 时间必须在 0.1 ~ 60.0 秒之间", code="invalid_duration")
        self.ensure_motion_ready()
        # Vendor MoveP wire order: [lx, ly, lz, lw, lqx, lqy, lqz, rx, ry, rz, rw, rqx, rqy, rqz].
        pos = [
            *left[:3], left[6], *left[3:6],
            *right[:3], right[6], *right[3:6],
        ]
        reply = await self._rpc("request_movep", {"time": float(duration_s), "pos": pos}, is_motion=True)
        result = reply.get("result")
        if result != "success":
            code = "movep_remote_rejected" if result == "fail_remote" else "vendor_rejected"
            # Explicit firmware refusal (fail_*) means this MoveP segment was rejected before execution.
            rejected_cleanly = isinstance(result, str) and result.startswith("fail")
            raise RobotControlError(
                f"机器人拒绝 MoveP 指令: {result}",
                code=code,
                motion_sent=False if rejected_cleanly else True,
                http_status=409,
            )
        return reply

    async def send_gripper(
        self,
        *,
        left: Optional[Tuple[float, int, int]] = None,
        right: Optional[Tuple[float, int, int]] = None,
    ) -> Dict[str, Any]:
        """Send gripper command for left, right, or both. Tuple is (opening_mm, speed, force)."""
        if left is None and right is None:
            raise RobotControlError("至少需要指定左爪或右爪目标", code="invalid_gripper")
        self.ensure_motion_ready()
        payload: Dict[str, Any] = {}
        for side, spec in (("left", left), ("right", right)):
            if spec is None:
                continue
            opening_mm, speed, force = spec
            if not _is_finite(opening_mm) or not 0.0 <= float(opening_mm) <= GRIPPER_MAX_OPENING_MM:
                raise RobotControlError(
                    f"{side} 夹爪开口必须在 0 ~ {GRIPPER_MAX_OPENING_MM} mm 之间",
                    code="invalid_gripper",
                )
            if not _is_finite(speed) or not 1 <= float(speed) <= 100:
                raise RobotControlError("夹爪速度必须在 1 ~ 100 之间", code="invalid_gripper")
            if not _is_finite(force) or not 0 <= float(force) <= 100:
                raise RobotControlError("夹爪力度必须在 0 ~ 100 之间", code="invalid_gripper")
            payload[f"{side}_opening"] = gripper_mm_to_raw(float(opening_mm))
            payload[f"{side}_speed"] = int(round(float(speed)))
            payload[f"{side}_force"] = int(round(float(force)))

        reply = await self._rpc("request_set_limx_2fclaw_cmd", payload, is_motion=True)
        if reply.get("result") != "success":
            raise RobotControlError(
                f"机器人拒绝夹爪指令: {reply.get('result')}",
                code="vendor_rejected",
                motion_sent=True,
                http_status=409,
            )
        return reply

    def snapshot(self) -> Dict[str, Any]:
        now = time.monotonic()
        info_age = None if self.info_at is None else round(max(0.0, now - self.info_at), 3)
        joints_age = None if self.joints_at is None else round(max(0.0, now - self.joints_at), 3)
        poses_age = None if self.poses_at is None else round(max(0.0, now - self.poses_at), 3)
        grippers_age = None if self.grippers_at is None else round(max(0.0, now - self.grippers_at), 3)

        status_data = {k: self.info.get(k) for k in STATUS_FIELDS} if isinstance(self.info, dict) else None
        readiness = check_motion_readiness(self.info) if self.connected else {"ready": False, "reason": "机器人未连接"}

        head_state = None
        arms_joints = None
        if self.joints is not None:
            q = self.joints["q"]
            q_deg = self.joints["q_deg"]
            pitch_deg, yaw_deg = head_vendor_rad_to_user_deg(q[14], q[15])
            head_state = {
                "pitch_deg": round(pitch_deg, 2),
                "yaw_deg": round(yaw_deg, 2),
                "vendor_rad": [round(q[14], 5), round(q[15], 5)],
                "dq": [round(self.joints["dq"][14], 4), round(self.joints["dq"][15], 4)],
                "convention": HEAD_COORDINATE_CONVENTION,
            }
            arms_joints = {
                "left_deg": [round(v, 2) for v in q_deg[:7]],
                "right_deg": [round(v, 2) for v in q_deg[7:14]],
                "left_rad": [round(v, 5) for v in q[:7]],
                "right_rad": [round(v, 5) for v in q[7:14]],
                "dq": [round(v, 4) for v in self.joints["dq"][:14]],
                "tau": [round(v, 3) for v in self.joints["tau"][:14]],
            }

        eef_state = None
        if self.poses is not None:
            eef_state = {
                "left": format_pose_dict("left", self.poses["left"]),
                "right": format_pose_dict("right", self.poses["right"]),
            }

        return {
            "connected": self.connected,
            "serial": self.serial,
            "ws_url": self.config.robot_ws_url,
            "last_error": self.last_error,
            "rtt_ms": self.last_rtt_ms,
            "robot_status": status_data,
            "motion_readiness": readiness,
            "battery": _parse_battery(self.info),
            "joints": arms_joints,
            "head": head_state,
            "eef": eef_state,
            "grippers": self.grippers,
            "ages_s": {
                "info": info_age,
                "joints": joints_age,
                "poses": poses_age,
                "grippers": grippers_age,
            },
            "server_time": time.time(),
        }
