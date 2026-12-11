"""Elite Robots CS arm sensor, resource, power, motion and teach plugins."""

from __future__ import annotations

import json
import math
import os
import re
import threading
import time
from dataclasses import dataclass, field
from pathlib import Path
from typing import Any, Callable
from uuid import uuid4

from common.vendor_runtime import action_schema, tool

if __package__:
    from .arm_client import ArmClient
    from .completion import AcpNotifier
    from .model import JOINT_LIMITS_DEG, JOINT_NAMES, SUPPORTED_MODELS, model_resource
    from .ownership import ArmBusyError, ArmOwnership
else:
    from arm_client import ArmClient
    from completion import AcpNotifier
    from model import JOINT_LIMITS_DEG, JOINT_NAMES, SUPPORTED_MODELS, model_resource
    from ownership import ArmBusyError, ArmOwnership

_TRAJ_NAME_RE = re.compile(r"^[A-Za-z0-9][A-Za-z0-9_-]{0,63}$")


@dataclass
class _ActiveMotion:
    cancel: threading.Event
    thread: threading.Thread
    done: threading.Event
    owner: str


@dataclass
class _FreedriveSession:
    name: str
    cancel: threading.Event
    lease: object
    thread: threading.Thread | None = None
    points: list[list[float]] = field(default_factory=list)


class ArmPlugin:
    """Provides model, joints, robot_state, estop, motor_power, arm_control and teach cards."""

    PREFIX = "arm"

    def __init__(
        self,
        config: dict[str, Any],
        namespace: str = "elite_armcafe",
        ros2: Any = None,
        *,
        client: ArmClient | None = None,
        ownership: ArmOwnership | None = None,
        coffee_busy_check: Callable[[], tuple[bool, str]] | None = None,
        notify: Callable[[str, str, dict[str, Any]], None] | None = None,
    ):
        self.config = config or {}
        cfg = self.config.get("arm", {})
        self.client = client if client is not None else ArmClient(self.config)
        self.ownership = ownership if ownership is not None else ArmOwnership()
        self._coffee_busy_check = coffee_busy_check
        self._ros2 = ros2
        self._namespace = namespace.strip("/") or "elite_armcafe"

        self._publish_hz = max(1.0, min(125.0, float(cfg.get("publish_hz", 20.0) or 20.0)))
        self._motion_timeout_s = max(5.0, float(cfg.get("motion_timeout_s", 120.0) or 120.0))
        self._freedrive_sample_hz = max(1.0, min(50.0, float(cfg.get("freedrive_sample_hz", 20.0) or 20.0)))
        self._max_recording_s = max(5.0, float(cfg.get("max_recording_s", 300.0) or 300.0))

        teach_dir = os.environ.get("ELITE_TEACH_DATA_DIR") or str(cfg.get("teach_data_dir", "data/elite-armcafe-teach"))
        self._teach_dir = Path(teach_dir)

        self.arm_notifier = AcpNotifier("arm_control", notify=notify)
        self.teach_notifier = AcpNotifier("teach", notify=notify)

        self._lock = threading.RLock()
        self._started = False
        self._active_tools: set[str] = set()
        self._stop_event = threading.Event()
        self._poll_thread: threading.Thread | None = None
        self._node = None
        self._publishers: dict[str, Any] = {}
        self._msg_type = None

        self._active_motion: _ActiveMotion | None = None
        self._task_lease: object | None = None
        self._freedrive: _FreedriveSession | None = None

        self._topics = {
            "joints": [
                {"topic": f"/{self._namespace}/state/joints", "format": "sensor/skeleton"},
                {"topic": f"/{self._namespace}/state/joint_angles", "format": "data/json"},
            ],
            "robot_state": [
                {"topic": f"/{self._namespace}/state/robot_state", "format": "data/json"},
            ],
            "estop": [
                {"topic": f"/{self._namespace}/state/estop", "format": "data/json"},
            ],
        }

    @property
    def _active_motion_thread(self) -> threading.Thread | None:
        with self._lock:
            return self._active_motion.thread if self._active_motion is not None else None

    @property
    def _freedrive_active(self) -> bool:
        with self._lock:
            return self._freedrive is not None

    def _check_coffee_not_busy(self) -> None:
        if self._coffee_busy_check is None:
            return
        busy, reason = self._coffee_busy_check()
        if busy:
            raise ArmBusyError(f"arm motion blocked while coffee machine is busy ({reason})")

    def get_tools(self) -> list[dict[str, Any]]:
        joints_tool = tool(
            "joints",
            "sensor",
            "艾利特 CS 六轴机械臂实时骨架（弧度）与关节详细遥测 JSON（角度/速度/力矩/电流/温度）",
            topic_out=self._topics["joints"],
        )
        joints_tool["configSchema"] = {
            "type": "object",
            "properties": {
                "controller_ip": {
                    "type": "string",
                    "description": "艾利特 CS 控制柜 IPv4 地址（留空时仅运行咖啡机通道）",
                    "scope": "shared",
                    "x-sensitive": True,
                },
                "local_ip": {
                    "type": "string",
                    "description": "本机网卡 IPv4 地址（外部控制脚本回连用，留空自动选择）",
                    "scope": "shared",
                    "x-sensitive": True,
                },
                "dashboard_port": {
                    "type": "integer",
                    "default": 29999,
                    "minimum": 1,
                    "maximum": 65535,
                    "description": "Dashboard 端口，范围 [1, 65535]（默认 29999）",
                    "scope": "shared",
                },
                "model_name": {
                    "type": "string",
                    "enum": list(SUPPORTED_MODELS),
                    "default": "cs66",
                    "description": "机械臂型号回退值（在线时优先使用 Dashboard robotType() 自动识别）",
                    "scope": "shared",
                },
            },
        }

        robot_state_tool = tool(
            "robot_state",
            "sensor",
            "艾利特 CS 机械臂运行模式、安全状态、速度缩放、TCP 位姿/速度/外力、负载与电源电压电流",
            topic_out=self._topics["robot_state"],
        )
        estop_tool = tool(
            "estop",
            "sensor",
            "艾利特 CS 机械臂只读急停与保护性停止状态",
            topic_out=self._topics["estop"],
        )
        model_tool = tool(
            "model",
            "resource",
            "艾利特 CS/LS 六轴机械臂 3D 骨架 URDF 资源（支持 10 款机型并自动识别 robotType）",
        )

        # motor_power actuator
        power_schema = action_schema(
            {
                "info": ([], "查看机械臂上电与抱闸控制卡说明"),
                "start": ([], "就绪检查，不改变机械臂上电状态"),
                "stop": ([], "标记卡片空闲，不自动下电"),
                "status": ([], "查询当前机械臂 robot_mode 与 safety_status"),
                "enable": (["confirm"], "一键上电并释放抱闸（powerOn + brakeRelease），使能至 RUNNING 状态"),
                "power_on": (["confirm"], "仅给机械臂控制器上电（不释放抱闸）"),
                "brake_release": (["confirm"], "释放机械臂各轴抱闸（需先完成 power_on）"),
                "power_off": (["confirm"], "给机械臂下电并锁紧抱闸"),
            },
            {
                "confirm": {
                    "type": "boolean",
                    "description": "危险操作确认开关，执行上电/释放抱闸/下电时必须为 true",
                },
            },
        )
        power_schema["x-resource"] = "arm"
        power_schema["x-is-dangerous"] = True
        motor_power_tool = tool(
            "motor_power",
            "actuator",
            "艾利特 CS 机械臂上电、释放抱闸、一键使能与下电控制",
            schema=power_schema,
        )

        # arm_control actuator
        joint_props = {
            f"j{i}_deg": {
                "type": "number",
                "minimum": lo,
                "maximum": hi,
                "description": f"J{i} ({name}) 绝对目标角度（度），限位范围 [{lo:g}, {hi:g}]，留空保持当前角度",
            }
            for i, (name, (lo, hi)) in enumerate(zip(JOINT_NAMES, JOINT_LIMITS_DEG), 1)
        }
        offset_props = {
            f"j{i}_offset_deg": {
                "type": "number",
                "minimum": lo - hi,
                "maximum": hi - lo,
                "description": f"J{i} ({name}) 相对偏移角度（度），叠加当前角度后目标须在 [{lo:g}, {hi:g}] 内，留空按 0",
            }
            for i, (name, (lo, hi)) in enumerate(zip(JOINT_NAMES, JOINT_LIMITS_DEG), 1)
        }
        arm_schema = action_schema(
            {
                "info": ([], "查看机械臂运动控制卡参数限位与能力说明"),
                "start": ([], "准备机械臂连接，不下发运动指令"),
                "stop": ([], "停止卡片并取消当前运动轨迹"),
                "move_j": (
                    [*joint_props.keys(), "move_time_s", "confirm_move"],
                    "绝对关节空间运动（度），要求先通过 motor_power 上电并释放抱闸；异步执行并通过 ACP 回调完成",
                ),
                "rel_move_j": (
                    [*offset_props.keys(), "move_time_s", "confirm_move"],
                    "相对关节空间运动（度），叠加当前关节角后校验各轴限位；异步执行并通过 ACP 回调完成",
                ),
                "move_l": (
                    ["x_m", "y_m", "z_m", "rx_rad", "ry_rad", "rz_rad", "move_time_s", "confirm_move"],
                    "笛卡尔直线运动（米 / 弧度），要求先通过 motor_power 上电并释放抱闸；异步执行并通过 ACP 回调完成",
                ),
                "stop_motion": ([], "立即中止当前机械臂轨迹与运行中的任务程序"),
                "set_speed_scaling": (["speed_scaling", "confirm_move"], "设置控制器全局速度缩放比例（1-100%，要求已通过 motor_power 使能且机械臂空闲）"),
                "unlock_protective_stop": (["confirm_move"], "解除保护性停止并关闭安全弹窗"),
                "task_load": (["task_path"], "加载控制柜内预设任务程序路径"),
                "task_play": (["confirm_move"], "运行已加载的控制柜任务程序（要求已通过 motor_power 使能）"),
                "task_pause": ([], "暂停当前运行中的任务程序"),
                "task_stop": ([], "停止当前运行中的任务程序"),
            },
            {
                **joint_props,
                **offset_props,
                "x_m": {"type": "number", "minimum": -1.8, "maximum": 1.8, "description": "TCP 目标 X 坐标（米），限位范围 [-1.8, 1.8]（具体受机型工作半径约束）"},
                "y_m": {"type": "number", "minimum": -1.8, "maximum": 1.8, "description": "TCP 目标 Y 坐标（米），限位范围 [-1.8, 1.8]（具体受机型工作半径约束）"},
                "z_m": {"type": "number", "minimum": -1.0, "maximum": 2.0, "description": "TCP 目标 Z 坐标（米），限位范围 [-1.0, 2.0]（具体受机型工作半径约束）"},
                "rx_rad": {"type": "number", "minimum": -3.1416, "maximum": 3.1416, "description": "TCP 旋转向量 Rx（弧度），限位范围 [-3.1416, 3.1416]"},
                "ry_rad": {"type": "number", "minimum": -3.1416, "maximum": 3.1416, "description": "TCP 旋转向量 Ry（弧度），限位范围 [-3.1416, 3.1416]"},
                "rz_rad": {"type": "number", "minimum": -3.1416, "maximum": 3.1416, "description": "TCP 旋转向量 Rz（弧度），限位范围 [-3.1416, 3.1416]"},
                "move_time_s": {"type": "number", "minimum": 0.1, "maximum": 120.0, "description": "单段运动期望耗时（秒），限位范围 [0.1, 120.0]（默认 3.0）"},
                "speed_scaling": {"type": "number", "minimum": 1.0, "maximum": 100.0, "description": "全局速度缩放百分比，限位范围 [1, 100]"},
                "task_path": {"type": "string", "description": "控制柜任务程序文件路径（非空字符串，如 /task/demo.task）"},
                "confirm_move": {"type": "boolean", "description": "运动安全确认开关，执行运动/调速/解保护停/运行任务时必须为 true"},
            },
        )
        arm_schema["x-resource"] = "arm"
        arm_schema["x-is-dangerous"] = True
        arm_schema["x-completion"] = {
            "actions": ["move_j", "rel_move_j", "move_l"],
            "timeout": int(self._motion_timeout_s + 30),
        }
        arm_control_tool = tool(
            "arm_control",
            "actuator",
            "艾利特 CS 机械臂关节/直线运动、速度缩放、保护停解锁与任务程序控制",
            schema=arm_schema,
        )

        # teach actuator
        teach_schema = action_schema(
            {
                "info": ([], "查看拖拽示教与轨迹回放卡说明"),
                "start": ([], "初始化示教存储目录，不进入拖拽模式"),
                "stop": ([], "退出拖拽示教并停止当前回放"),
                "start_freedrive": (["trajectory_name", "confirm_move"], "进入自由拖拽模式并持续采样记录关节轨迹（需已通过 motor_power 使能）"),
                "stop_freedrive": (["trajectory_name"], "退出自由拖拽模式并保存录制轨迹到磁盘"),
                "list_trajectories": ([], "列出已保存的示教轨迹文件"),
                "replay": (["trajectory_name", "point_time_s", "blend_radius", "confirm_move"], "回放已保存的示教轨迹（需已通过 motor_power 使能，ACP 回调完成）"),
                "delete_trajectory": (["trajectory_name"], "删除指定的示教轨迹文件"),
                "stop_motion": ([], "立即停止正在执行的轨迹回放或退出拖拽"),
            },
            {
                "trajectory_name": {
                    "type": "string",
                    "description": "轨迹名称，仅允许 1-64 位字母/数字/下划线/短横线（正则 ^[A-Za-z0-9][A-Za-z0-9_-]{0,63}$）",
                },
                "point_time_s": {
                    "type": "number",
                    "minimum": 0.05,
                    "maximum": 10.0,
                    "description": "回放时相邻路点间隔时间（秒），限位范围 [0.05, 10.0]（默认 0.2）",
                },
                "blend_radius": {
                    "type": "number",
                    "minimum": 0.0,
                    "maximum": 0.1,
                    "description": "回放路点平滑交融半径（米），限位范围 [0.0, 0.1]（默认 0.0）",
                },
                "confirm_move": {
                    "type": "boolean",
                    "description": "安全确认开关，进入拖拽或回放轨迹时必须为 true",
                },
            },
        )
        teach_schema["x-resource"] = "arm"
        teach_schema["x-is-dangerous"] = True
        teach_schema["x-completion"] = {
            "actions": ["replay"],
            "timeout": int(self._motion_timeout_s + 60),
        }
        teach_tool = tool(
            "teach",
            "actuator",
            "艾利特 CS 机械臂自由拖拽示教录制与轨迹回放",
            schema=teach_schema,
        )

        return [
            model_tool,
            joints_tool,
            robot_state_tool,
            estop_tool,
            motor_power_tool,
            arm_control_tool,
            teach_tool,
        ]

    _SENSOR_TOOLS = ("joints", "robot_state", "estop")
    _ACTUATOR_TOOLS = ("motor_power", "arm_control", "teach")
    _LIFECYCLE_TOOLS = _SENSOR_TOOLS + _ACTUATOR_TOOLS
    _PUBLISHER_TOOL_MAP = {
        "joints_skeleton": "joints",
        "joint_angles": "joints",
        "robot_state": "robot_state",
        "estop": "estop",
    }

    def _ensure_telemetry_started(self) -> None:
        with self._lock:
            if self._started:
                return
            self._started = True
            self._stop_event.clear()
            if self._ros2 is not None and self._node is None:
                try:
                    from rclpy.node import Node
                    from std_msgs.msg import String

                    ctx = getattr(self._ros2, "ctx_core", None) or self._ros2.ctx_robot
                    executor = getattr(self._ros2, "executor_core", None) or self._ros2.executor_robot
                    self._node = Node("elite_armcafe_arm", context=ctx)
                    self._msg_type = String
                    self._publishers = {
                        "joints_skeleton": self._node.create_publisher(String, self._topics["joints"][0]["topic"], 10),
                        "joint_angles": self._node.create_publisher(String, self._topics["joints"][1]["topic"], 10),
                        "robot_state": self._node.create_publisher(String, self._topics["robot_state"][0]["topic"], 10),
                        "estop": self._node.create_publisher(String, self._topics["estop"][0]["topic"], 10),
                    }
                    executor.add_node(self._node)
                except Exception as exc:
                    print(f"[arm_plugin] ROS2 publisher init skipped: {exc}", flush=True)
            self._poll_thread = threading.Thread(
                target=self._publish_loop,
                daemon=True,
                name="elite_arm_telemetry",
            )
            self._poll_thread.start()

    def _stop_telemetry_thread(self) -> None:
        with self._lock:
            self._started = False
            self._stop_event.set()
            thread = self._poll_thread
            self._poll_thread = None
        if thread is not None and thread.is_alive() and thread is not threading.current_thread():
            thread.join(timeout=2.0)

    def _cancel_and_wait_active_motion(self, *, owner: str | None = None, timeout_s: float = 5.0) -> bool:
        with self._lock:
            motion = self._active_motion
            if motion is None:
                return False
            if owner is not None and motion.owner != owner:
                return False
            motion.cancel.set()
        if motion.thread is not threading.current_thread():
            if not motion.done.wait(timeout=timeout_s):
                raise RuntimeError(
                    f"timed out after {timeout_s:.1f}s waiting for active arm motion cancellation"
                )
        return True

    def start(self) -> None:
        with self._lock:
            self._active_tools.update(self._LIFECYCLE_TOOLS)
        self._ensure_telemetry_started()

    def _release_task_lease(self) -> None:
        with self._lock:
            lease = self._task_lease
            self._task_lease = None
        if lease is not None:
            self.ownership.release(lease)

    def stop(self) -> None:
        with self._lock:
            self._active_tools.clear()
            has_freedrive = self._freedrive is not None
        shutdown_error: Exception | None = None
        try:
            self._cancel_and_wait_active_motion()
        except Exception as exc:
            shutdown_error = exc
            print(f"[elite_arm] failed to cancel active motion during shutdown: {exc}", flush=True)
            try:
                self.client.stop_motion()
            except Exception:
                pass
        if has_freedrive:
            try:
                self._stop_freedrive({})
            except Exception as exc:
                if shutdown_error is None:
                    shutdown_error = exc
                print(f"[elite_arm] failed to stop freedrive during shutdown: {exc}", flush=True)
        self._stop_telemetry_thread()
        with self._lock:
            has_task_lease = self._task_lease is not None
        if has_task_lease:
            try:
                self.client.stop_task()
            except Exception as exc:
                if shutdown_error is None:
                    shutdown_error = exc
                print(f"[elite_arm] failed to stop active controller task during shutdown: {exc}", flush=True)
            else:
                self._release_task_lease()
        self.client.disconnect()
        if shutdown_error is not None:
            raise shutdown_error

    def response_sent(self, action_id: Any) -> None:
        self.arm_notifier.response_sent(action_id)
        self.teach_notifier.response_sent(action_id)

    def _publish_loop(self) -> None:
        period = 1.0 / self._publish_hz
        while not self._stop_event.is_set():
            if self.client.configured:
                try:
                    snap = self.client.read_snapshot()
                    if snap.get("runtime_state") in ("STOPPED", "IDLE", "DISCONNECTED"):
                        self._release_task_lease()
                    self._publish_snapshot(snap)
                except Exception:
                    pass
            self._stop_event.wait(period)

    def _publish_snapshot(self, snap: dict[str, Any]) -> None:
        if not self._publishers or self._msg_type is None:
            return
        payloads = {
            "joints_skeleton": self._skeleton_payload(snap),
            "joint_angles": self._joint_angles_payload(snap),
            "robot_state": self._robot_state_payload(snap),
            "estop": self._estop_payload(snap),
        }
        with self._lock:
            active_tools = set(self._active_tools)
        for key, body in payloads.items():
            if self._PUBLISHER_TOOL_MAP.get(key) not in active_tools:
                continue
            pub = self._publishers.get(key)
            if pub is not None:
                try:
                    msg = self._msg_type()
                    msg.data = json.dumps(body, ensure_ascii=False)
                    pub.publish(msg)
                except Exception:
                    pass

    @staticmethod
    def _skeleton_payload(snap: dict[str, Any]) -> dict[str, Any]:
        return {
            "timestamp": snap["timestamp"],
            "connected": snap["connected"],
            "joints": [
                {"name": name, "q": float(q)}
                for name, q in zip(JOINT_NAMES, snap["q_actual_rad"])
            ],
        }

    @staticmethod
    def _joint_angles_payload(snap: dict[str, Any]) -> dict[str, Any]:
        return {
            "timestamp": snap["timestamp"],
            "connected": snap["connected"],
            "joint_names": list(JOINT_NAMES),
            "q_actual_deg": snap["q_actual_deg"],
            "q_actual_rad": snap["q_actual_rad"],
            "qd_actual_rad_s": snap["qd_actual_rad_s"],
            "torque_actual": snap["torque_actual"],
            "current_actual": snap["current_actual"],
            "temperature_c": snap["temperature_c"],
        }

    @staticmethod
    def _robot_state_payload(snap: dict[str, Any]) -> dict[str, Any]:
        return {
            "timestamp": snap["timestamp"],
            "configured": snap["configured"],
            "connected": snap["connected"],
            "robot_mode": snap["robot_mode"],
            "safety_status": snap["safety_status"],
            "runtime_state": snap["runtime_state"],
            "speed_scaling": snap["speed_scaling"],
            "tcp_pose": snap["tcp_pose"],
            "tcp_speed": snap["tcp_speed"],
            "tcp_force": snap["tcp_force"],
            "payload_mass": snap["payload_mass"],
            "robot_voltage": snap["robot_voltage"],
            "robot_current": snap["robot_current"],
            "detected_robot_type": snap["detected_robot_type"],
        }

    @staticmethod
    def _estop_payload(snap: dict[str, Any]) -> dict[str, Any]:
        return {
            "timestamp": snap["timestamp"],
            "connected": snap["connected"],
            "estop_active": snap["estop_active"],
            "protective_stop": snap["protective_stop"],
            "safety_status": snap["safety_status"],
        }

    def _sensor_payload(self, tool_name: str, snap: dict[str, Any]) -> dict[str, Any]:
        if tool_name == "joints":
            return self._joint_angles_payload(snap)
        if tool_name == "robot_state":
            return self._robot_state_payload(snap)
        return self._estop_payload(snap)

    # -- unified safety gate & async trajectory execution -----------------------

    def _acquire_arm_gate(
        self,
        owner: str,
        reason: str,
        *,
        confirm: Any,
        confirm_msg: str,
        require_power: bool = True,
        allow_existing_task_lease: bool = False,
    ) -> tuple[object, dict[str, Any] | None, bool]:
        if confirm is not True:
            raise ValueError(confirm_msg)
        self._check_coffee_not_busy()
        with self._lock:
            if self._active_motion is not None:
                raise ArmBusyError(f"{self._active_motion.owner} already has an active motion")
            if self._task_lease is not None and not allow_existing_task_lease:
                raise ArmBusyError("arm_control has an active controller task; call task_stop first")
            existing_lease = self._task_lease if allow_existing_task_lease else None
        acquired_new = existing_lease is None
        lease = self.ownership.acquire(owner, reason=reason) if acquired_new else existing_lease
        try:
            # Re-check coffee busy after acquiring lease to close race window.
            self._check_coffee_not_busy()
            snap = self.client.require_powered_and_released() if require_power else None
        except Exception:
            if acquired_new:
                self.ownership.release(lease)
            raise
        return lease, snap, acquired_new

    def _launch_trajectory_action(
        self,
        *,
        owner: str,
        thread_name: str,
        action_id_prefix: str,
        notifier: AcpNotifier,
        lease: object,
        points: list[list[float]],
        point_time_s: float,
        blend_radius: float = 0.0,
        is_cartesian: bool = False,
        result_base: dict[str, Any],
        response_extra: dict[str, Any],
    ) -> dict[str, Any]:
        cancel_ev = threading.Event()
        done_ev = threading.Event()
        action_id = f"{action_id_prefix}_{uuid4().hex}"
        admitted = notifier.admit(action_id)

        def _worker() -> None:
            status = "error"
            result: dict[str, Any] = {}
            try:
                res = self.client.execute_trajectory(
                    points,
                    point_time_s,
                    blend_radius=blend_radius,
                    is_cartesian=is_cartesian,
                    cancel_event=cancel_ev,
                )
                if res.get("ok"):
                    status = "completed"
                    result = {"ok": True, "state": "completed", **result_base, "detail": res}
                elif res.get("cancelled"):
                    status = "cancelled"
                    result = {"ok": False, "state": "cancelled", **result_base, "detail": res}
                else:
                    status = "error"
                    result = {"ok": False, "state": "error", **result_base, "detail": res}
            except Exception as exc:
                status = "error"
                result = {"ok": False, "state": "error", **result_base, "message": str(exc)}
            finally:
                self.ownership.release(lease)
                with self._lock:
                    if self._active_motion is not None and self._active_motion.cancel is cancel_ev:
                        self._active_motion = None
                done_ev.set()
                notifier.emit(action_id, status, result)

        worker_thread = threading.Thread(target=_worker, daemon=True, name=thread_name)
        with self._lock:
            self._active_motion = _ActiveMotion(
                cancel=cancel_ev,
                thread=worker_thread,
                done=done_ev,
                owner=owner,
            )
        worker_thread.start()
        return {"state": "running", "action_id": admitted, **response_extra}

    def _validate_move_time(self, args: dict[str, Any]) -> float:
        move_time = float(args.get("move_time_s", 3.0))
        if not (0.1 <= move_time <= 120.0):
            raise ValueError("move_time_s must be within [0.1, 120.0]")
        return move_time

    def _start_arm_motion(self, action: str, args: dict[str, Any]) -> dict[str, Any]:
        if action not in ("move_j", "rel_move_j", "move_l"):
            raise ValueError(f"unsupported motion action: {action}")
        if args.get("confirm_move") is not True:
            raise ValueError("confirm_move=true is required for arm motion")
        move_time = self._validate_move_time(args)

        lease, snap, _ = self._acquire_arm_gate(
            "arm_control",
            action,
            confirm=True,
            confirm_msg="confirm_move=true is required for arm motion",
            require_power=True,
        )
        assert snap is not None
        try:
            is_cartesian = False
            if action == "move_j":
                current_deg = list(snap["q_actual_deg"])
                target_deg: list[float] = []
                any_specified = False
                for i, (lo, hi) in enumerate(JOINT_LIMITS_DEG, 1):
                    key = f"j{i}_deg"
                    if key in args and args[key] is not None:
                        val = float(args[key])
                        any_specified = True
                    else:
                        val = float(current_deg[i - 1])
                    if not (lo <= val <= hi):
                        raise ValueError(f"{key}={val} out of joint limit [{lo:g}, {hi:g}]")
                    target_deg.append(val)
                if not any_specified:
                    raise ValueError("move_j requires at least one of j1_deg..j6_deg")
                point = [math.radians(v) for v in target_deg]
            elif action == "rel_move_j":
                current_deg = list(snap["q_actual_deg"])
                target_deg = []
                any_specified = False
                for i, (lo, hi) in enumerate(JOINT_LIMITS_DEG, 1):
                    key = f"j{i}_offset_deg"
                    offset = float(args[key]) if (key in args and args[key] is not None) else 0.0
                    if key in args and args[key] is not None:
                        any_specified = True
                    val = float(current_deg[i - 1]) + offset
                    if not (lo <= val <= hi):
                        raise ValueError(f"j{i} target {val:.2f} deg out of joint limit [{lo:g}, {hi:g}]")
                    target_deg.append(val)
                if not any_specified:
                    raise ValueError("rel_move_j requires at least one of j1_offset_deg..j6_offset_deg")
                point = [math.radians(v) for v in target_deg]
            else:
                is_cartesian = True
                cur_tcp = list(snap["tcp_pose"])
                bounds = [
                    ("x_m", -1.8, 1.8),
                    ("y_m", -1.8, 1.8),
                    ("z_m", -1.0, 2.0),
                    ("rx_rad", -3.1416, 3.1416),
                    ("ry_rad", -3.1416, 3.1416),
                    ("rz_rad", -3.1416, 3.1416),
                ]
                point = []
                any_specified = False
                for idx, (key, lo, hi) in enumerate(bounds):
                    if key in args and args[key] is not None:
                        val = float(args[key])
                        any_specified = True
                    else:
                        val = float(cur_tcp[idx])
                    if not (lo <= val <= hi):
                        raise ValueError(f"{key}={val} out of limit [{lo}, {hi}]")
                    point.append(val)
                if not any_specified:
                    raise ValueError("move_l requires at least one TCP coordinate parameter")
        except Exception:
            self.ownership.release(lease)
            raise

        return self._launch_trajectory_action(
            owner="arm_control",
            thread_name=f"arm_{action}",
            action_id_prefix=f"armcafe_{action}",
            notifier=self.arm_notifier,
            lease=lease,
            points=[point],
            point_time_s=move_time,
            is_cartesian=is_cartesian,
            result_base={"action": action},
            response_extra={"action": action},
        )

    # -- teach operations -------------------------------------------------------

    @staticmethod
    def _validate_traj_name(name: Any) -> str:
        text = str(name or "").strip()
        if not _TRAJ_NAME_RE.fullmatch(text):
            raise ValueError("trajectory_name must match ^[A-Za-z0-9][A-Za-z0-9_-]{0,63}$")
        return text

    def _start_freedrive(self, args: dict[str, Any]) -> dict[str, Any]:
        if args.get("confirm_move") is not True:
            raise ValueError("confirm_move=true is required to start freedrive")
        name = self._validate_traj_name(args.get("trajectory_name") or f"traj_{int(time.time())}")
        lease, _, _ = self._acquire_arm_gate(
            "teach",
            "freedrive",
            confirm=True,
            confirm_msg="confirm_move=true is required to start freedrive",
            require_power=True,
        )
        try:
            self.client.start_freedrive()
            cancel_ev = threading.Event()
            session = _FreedriveSession(name=name, cancel=cancel_ev, lease=lease)

            def _sample_loop() -> None:
                period = 1.0 / self._freedrive_sample_hz
                deadline = time.time() + self._max_recording_s
                while not cancel_ev.is_set() and time.time() < deadline:
                    try:
                        self.client.keepalive_freedrive()
                        snap = self.client.read_snapshot()
                        with self._lock:
                            session.points.append(list(snap["q_actual_rad"]))
                    except Exception:
                        break
                    cancel_ev.wait(period)

            thread = threading.Thread(target=_sample_loop, daemon=True, name="elite_freedrive")
            session.thread = thread
            with self._lock:
                self._freedrive = session
            thread.start()
            return {"state": "recording", "trajectory_name": name}
        except Exception:
            self.ownership.release(lease)
            raise

    def _stop_freedrive(self, args: dict[str, Any]) -> dict[str, Any]:
        with self._lock:
            session = self._freedrive
        if session is not None:
            session.cancel.set()
            if session.thread is not None and session.thread.is_alive() and session.thread is not threading.current_thread():
                session.thread.join(timeout=2.0)
        # Keep active state and ownership lease intact until controller confirms freedrive ended.
        self.client.stop_freedrive()
        with self._lock:
            if self._freedrive is session:
                self._freedrive = None
        if session is not None:
            self.ownership.release(session.lease)
        else:
            return {"state": "idle", "saved": False}
        name = self._validate_traj_name(args.get("trajectory_name") or session.name)
        with self._lock:
            points = list(session.points)
            session.points.clear()
        self._teach_dir.mkdir(parents=True, exist_ok=True)
        path = self._teach_dir / f"{name}.json"
        path.write_text(
            json.dumps(
                {
                    "name": name,
                    "joint_names": list(JOINT_NAMES),
                    "sample_hz": self._freedrive_sample_hz,
                    "points_rad": points,
                    "saved_at": time.time(),
                },
                ensure_ascii=False,
                indent=2,
            ),
            encoding="utf-8",
        )
        return {"state": "idle", "saved": True, "trajectory_name": name, "point_count": len(points)}

    def _start_replay(self, args: dict[str, Any]) -> dict[str, Any]:
        if args.get("confirm_move") is not True:
            raise ValueError("confirm_move=true is required to replay trajectory")
        name = self._validate_traj_name(args.get("trajectory_name"))
        point_time_s = float(args.get("point_time_s", 0.2))
        blend_radius = float(args.get("blend_radius", 0.0))
        if not (0.05 <= point_time_s <= 10.0):
            raise ValueError("point_time_s must be within [0.05, 10.0]")
        if not (0.0 <= blend_radius <= 0.1):
            raise ValueError("blend_radius must be within [0.0, 0.1]")

        path = self._teach_dir / f"{name}.json"
        if not path.is_file():
            raise ValueError(f"trajectory not found: {name}")
        data = json.loads(path.read_text(encoding="utf-8"))
        points = data.get("points_rad") or []
        if not points:
            raise ValueError(f"trajectory {name} has no recorded points")

        lease, _, _ = self._acquire_arm_gate(
            "teach",
            f"replay:{name}",
            confirm=True,
            confirm_msg="confirm_move=true is required to replay trajectory",
            require_power=True,
        )
        return self._launch_trajectory_action(
            owner="teach",
            thread_name="arm_replay",
            action_id_prefix="armcafe_replay",
            notifier=self.teach_notifier,
            lease=lease,
            points=points,
            point_time_s=point_time_s,
            blend_radius=blend_radius,
            is_cartesian=False,
            result_base={"trajectory_name": name, "point_count": len(points)},
            response_extra={"trajectory_name": name, "point_count": len(points)},
        )

    # -- main dispatch ----------------------------------------------------------

    def dispatch(self, action: str, args: dict[str, Any]) -> dict[str, Any] | None:
        tool_name = args.get("_tool_name", action)
        if tool_name not in ("model", "joints", "robot_state", "estop", "motor_power", "arm_control", "teach"):
            return None

        if tool_name == "model":
            return model_resource(
                detected_type=self.client.detected_robot_type,
                configured_name=self.client.model_name,
            )

        if action in ("config", "start") and any(
            k in args for k in ("controller_ip", "local_ip", "dashboard_port", "model_name", "headless_mode")
        ):
            summary = self.client.reconfigure(
                controller_ip=args.get("controller_ip"),
                local_ip=args.get("local_ip"),
                dashboard_port=args.get("dashboard_port"),
                model_name=args.get("model_name"),
                headless_mode=args.get("headless_mode"),
            )
            if action == "config":
                return {"state": "configured", "arm": summary}

        is_sensor = tool_name in self._SENSOR_TOOLS

        if action == "info":
            active_state = "running" if is_sensor else "ready"
            with self._lock:
                is_active = tool_name in self._active_tools
            return {
                "state": active_state if is_active else "idle",
                "tool": tool_name,
                "arm": self.client.config_summary(),
                "ownership": self.ownership.snapshot(),
            }

        if action == "start":
            with self._lock:
                self._active_tools.add(tool_name)
            if is_sensor:
                self._ensure_telemetry_started()
                snap = self.client.read_snapshot()
                payload = self._sensor_payload(tool_name, snap)
                return {"state": "running", "topic_out": self._topics[tool_name], **payload}
            return {"state": "ready", "arm": self.client.config_summary()}

        if action == "stop":
            if tool_name == "teach" and self._freedrive_active:
                self._stop_freedrive({})
            cancel_err: Exception | None = None
            if tool_name in ("arm_control", "teach"):
                try:
                    self._cancel_and_wait_active_motion(owner=tool_name)
                except Exception as exc:
                    cancel_err = exc
                    try:
                        self.client.stop_motion()
                    except Exception:
                        pass
            if tool_name == "arm_control":
                with self._lock:
                    has_task_lease = self._task_lease is not None
                if has_task_lease:
                    self.client.stop_task()
                    self._release_task_lease()
            if cancel_err is not None:
                raise cancel_err
            with self._lock:
                self._active_tools.discard(tool_name)
                stop_poller = not (self._active_tools & set(self._SENSOR_TOOLS)) and self._task_lease is None
            if stop_poller:
                self._stop_telemetry_thread()
            return {"state": "idle"}

        # Sensors
        if tool_name in self._SENSOR_TOOLS:
            if action == tool_name:
                snap = self.client.read_snapshot()
                payload = self._sensor_payload(tool_name, snap)
                with self._lock:
                    is_active = tool_name in self._active_tools
                return {"state": "running" if is_active else "idle", **payload}
            raise ValueError(f"unsupported {tool_name} action: {action}")

        # motor_power
        if tool_name == "motor_power":
            if action == "status":
                snap = self.client.read_snapshot()
                return {
                    "state": "ok",
                    "robot_mode": snap["robot_mode"],
                    "safety_status": snap["safety_status"],
                    "connected": snap["connected"],
                }
            if action in ("enable", "power_on", "brake_release", "power_off"):
                if args.get("confirm") is not True:
                    raise ValueError(f"confirm=true is required for motor_power {action}")
                if action != "power_off":
                    self._check_coffee_not_busy()
                lease = self.ownership.acquire("motor_power", reason=action)
                try:
                    fn = getattr(self.client, action)
                    res = fn()
                    return {"state": "ok", "action": action, **res}
                finally:
                    self.ownership.release(lease)
            raise ValueError(f"unsupported motor_power action: {action}")

        # arm_control
        if tool_name == "arm_control":
            if action in ("move_j", "rel_move_j", "move_l"):
                return self._start_arm_motion(action, args)
            if action == "stop_motion":
                cancel_err: Exception | None = None
                try:
                    self._cancel_and_wait_active_motion()
                except Exception as exc:
                    cancel_err = exc
                with self._lock:
                    has_task_lease = self._task_lease is not None
                self.client.stop_motion(require_task_stop=has_task_lease)
                if has_task_lease:
                    self._release_task_lease()
                if cancel_err is not None:
                    raise cancel_err
                return {"state": "idle", "stopped": True}
            if action == "set_speed_scaling":
                lease, _, _ = self._acquire_arm_gate(
                    "arm_control",
                    "set_speed_scaling",
                    confirm=args.get("confirm_move"),
                    confirm_msg="confirm_move=true is required for set_speed_scaling",
                    require_power=True,
                )
                try:
                    return {"state": "ok", **self.client.set_speed_scaling(args.get("speed_scaling"))}  # type: ignore[arg-type]
                finally:
                    self.ownership.release(lease)
            if action == "unlock_protective_stop":
                if args.get("confirm_move") is not True:
                    raise ValueError("confirm_move=true is required to unlock protective stop")
                return {"state": "ok", **self.client.unlock_protective_stop()}
            if action == "task_load":
                task_path = str(args.get("task_path", "")).strip()
                if not task_path:
                    raise ValueError("task_path is required")
                return {"state": "ok", **self.client.load_task(task_path)}
            if action == "task_play":
                lease, _, acquired_new = self._acquire_arm_gate(
                    "arm_control",
                    "task_play",
                    confirm=args.get("confirm_move"),
                    confirm_msg="confirm_move=true is required for task_play",
                    require_power=False,
                    allow_existing_task_lease=True,
                )
                try:
                    res = self.client.play_task()
                except Exception:
                    if acquired_new:
                        self.ownership.release(lease)
                    raise
                with self._lock:
                    self._task_lease = lease
                return {"state": "running", **res}
            if action == "task_pause":
                return {"state": "paused", **self.client.pause_task()}
            if action == "task_stop":
                res = self.client.stop_task()
                self._release_task_lease()
                return {"state": "idle", **res}
            raise ValueError(f"unsupported arm_control action: {action}")

        # teach
        if tool_name == "teach":
            if action == "start_freedrive":
                return self._start_freedrive(args)
            if action == "stop_freedrive":
                return self._stop_freedrive(args)
            if action == "list_trajectories":
                if not self._teach_dir.exists():
                    return {"state": "ok", "trajectories": []}
                names = sorted(p.stem for p in self._teach_dir.glob("*.json"))
                return {"state": "ok", "trajectories": names}
            if action == "replay":
                return self._start_replay(args)
            if action == "delete_trajectory":
                name = self._validate_traj_name(args.get("trajectory_name"))
                path = self._teach_dir / f"{name}.json"
                if not path.is_file():
                    raise ValueError(f"trajectory not found: {name}")
                path.unlink()
                return {"state": "ok", "deleted": name}
            if action == "stop_motion":
                if self._freedrive_active:
                    return self._stop_freedrive(args)
                cancel_err: Exception | None = None
                try:
                    self._cancel_and_wait_active_motion(owner="teach")
                except Exception as exc:
                    cancel_err = exc
                self.client.stop_motion()
                if cancel_err is not None:
                    raise cancel_err
                return {"state": "idle", "stopped": True}
            raise ValueError(f"unsupported teach action: {action}")

        return None
