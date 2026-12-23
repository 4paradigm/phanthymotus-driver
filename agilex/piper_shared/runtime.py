"""Own a physical arm connection and serialize operations across its cards."""

from contextlib import contextmanager
from copy import deepcopy
import fcntl
import math
import os
from pathlib import Path
import threading
import time

from .connection import PiperConnection
from .control import Previews
from .monitor import fresh_gripper


def limits(value, count, label):
    if (not isinstance(value, (list,tuple)) or len(value) != count
            or any(not isinstance(pair,(list,tuple)) or len(pair) != 2
                   or any(isinstance(v,bool) or not isinstance(v,(int,float)) or not math.isfinite(v) for v in pair)
                   or pair[0] >= pair[1] for pair in value)):
        raise ValueError(f"{label} 必须是 {count} 组有限的 [下限, 上限]")
    return value


class ArmRuntime:
    driver_class = PiperConnection

    def __init__(self, config, namespace="piper", ros2=None, driver_factory=None):
        self.config = config
        if config.get("joint_limits_deg") is not None:
            limits(config["joint_limits_deg"], 6, "joint_limits_deg")
        limits([config.get("gripper_limits_mm", [0.,70.])], 1, "gripper_limits_mm")
        if type(config.get("async_actions",True)) is not bool:
            raise ValueError("async_actions must be a boolean")
        verified = config.get("mode",{}).get("verified_teaching_firmwares",[])
        if not isinstance(verified,list) or any(not isinstance(v,str) or len(v)!=8 or not v.startswith("S-V") for v in verified):
            raise ValueError("verified_teaching_firmwares 必须是 SDK 返回的完整固件字符串列表")
        self.factory = self.driver_class if driver_factory is None else driver_factory
        self.driver = None
        self.ros2 = ros2
        self.topic = f"/{namespace}/piper/rgb"
        self.data_dir = Path(config.get("data_dir", "/opt/phanthy-motus/data/piper"))
        self.gate = threading.Lock()
        self.lifecycle = threading.Lock()
        self.connection_lock = threading.RLock()
        self.owner_file = None
        self.cancel = threading.Event()
        self.closed = False
        self.stopped_cards = set()
        self.active_card = None
        self.active_object = None
        self.previews = Previews()
        self.last_signature = None
        self.firmware_version = None
        self.worker_context = threading.local()
        self.last_actions = {}
        self.node = None
        self.publisher = None
        self.last_image = None
        self.motion_enabled = os.environ.get("PIPER_MOTION_ENABLED", "0") == "1"
        self.manual_motion_permission = False
        self.camera_enabled = os.environ.get("PIPER_CAMERA_ENABLED", "0") == "1"

    def start(self, name=None):
        with self.lifecycle:
            if self.gate.locked() and (name is None or name == self.active_card):
                raise RuntimeError("An operation is still stopping; retry start after it completes")
            self.closed = False
            if name is None:
                self.stopped_cards.clear()
            else:
                self.stopped_cards.discard(name)

    def request_stop(self, name=None):
        with self.lifecycle:
            if name is None:
                self.closed = True
            else:
                self.stopped_cards.add(name)
            if name is None or name in {"arm_control", "piper_arm", "piper_joint", "piper_permission"}:
                self.revoke_manual_permission()
            if name not in {"piper_photo", "piper_status"}:
                self.previews.invalidate()
            affected = self.gate.locked() and (name is None or name == self.active_card)
            if affected:
                self._interrupt_locked()
        return {"state": "idle", "operation_stopping": affected,
                "motor_torque_released": False,
                "note": "Best-effort hold only; not an emergency stop. CAN loss can prevent holding."}

    def _interrupt_locked(self):
        self.cancel.set()
        self.previews.invalidate()
        if self.driver is not None and self.active_card != "piper_photo":
            self.driver.cancel_motion()

    def stop(self):
        self.request_stop()
        # Do not close the bus until the action's error/hold path is finished.
        if self.gate.acquire(timeout=2):
            try:
                self.disconnect()
                if self.node is not None:
                    self.ros2.executor_core.remove_node(self.node)
                    self.node.destroy_node()
                    self.node = self.publisher = self.last_image = None
            finally:
                self.gate.release()

    @contextmanager
    def operation(self, name="piper_arm", action=None):
        public_call = getattr(self.worker_context, "public_call", None)
        if public_call is not None:
            name, action = public_call
        if (getattr(self.worker_context, "reserved", None) == (name, action)
                or getattr(self.worker_context, "owned", None) == (name, action)):
            if self.cancel.is_set():
                raise RuntimeError("Operation cancelled")
            yield
            return
        with self.lifecycle:
            if self.closed or name in self.stopped_cards:
                raise RuntimeError("卡片已停止；请先启动卡片再操作")
            if not self.gate.acquire(blocking=False):
                raise RuntimeError("机械臂或相机正在执行操作；请等待完成或使用「停止动作」，不会排队执行")
            self.cancel.clear()
            self.active_card, self.active_action = name, action
            self.active_object = getattr(self.worker_context, "operation_object", None)
            self.worker_context.owned = (name, action) if public_call is not None else None
            if self.driver is not None:
                self.driver.cancelled.clear()
        try:
            yield
        finally:
            with self.lifecycle:
                self.active_card = self.active_action = self.active_object = None
                self.worker_context.owned = None
                self.gate.release()

    def connected(self, *, cancel_event=None):
        with self.connection_lock:
            if self.driver is None:
                if cancel_event is not None and cancel_event.is_set():
                    raise RuntimeError("Connection cancelled")
                self.data_dir.mkdir(parents=True, exist_ok=True)
                owner = (self.data_dir / "can-owner.lock").open("a+")
                try:
                    fcntl.flock(owner, fcntl.LOCK_EX | fcntl.LOCK_NB)
                    candidate = self.factory(self.config.get("can_interface", "can0"))
                    candidate.can_transport = self.config.get("can_transport", "socketcan")
                    candidate.usb_index = self.config.get("usb_index", 0)
                    candidate.joint_limits_deg = self.config.get("joint_limits_deg")
                    candidate.gripper_limits_mm = tuple(self.config.get("gripper_limits_mm", (0.,70.)))
                    candidate.connect()
                    if (self.closed or self.cancel.is_set()
                            or cancel_event is not None and cancel_event.is_set()):
                        candidate.close()
                        raise RuntimeError("Connection cancelled")
                    self.driver, self.owner_file = candidate, owner
                except BaseException:
                    owner.close()
                    raise
            return self.driver

    def disconnect(self):
        with self.connection_lock:
            self.revoke_manual_permission()
            self.previews.invalidate()
            self.last_signature = self.firmware_version = None
            if self.driver is not None:
                self.driver.close()
                self.driver = None
            if self.owner_file is not None:
                self.owner_file.close()
                self.owner_file = None

    def read_monitor_snapshot(self):
        """Passive shared-connection snapshot. Never connects or sends commands.

        No operation-gate acquisition and no waiting behind connection changes.
        Missing/stale values remain None with a field-specific reason.
        """
        return self._read_passive_feedback({
            "device_name": self.config.get("name", self.config.get("can_interface", "PiPER")),
            "can_interface": self.config.get("can_interface", "can0"),
            "connected": self.driver is not None and not self.closed,
            "feedback_time": None, "fresh": False, "joints_deg": None,
            "joint_limits_deg": None, "control_mode": None, "enabled": None,
            "gripper": None, "faults": None, "motion_enabled": self.motion_enabled,
            "busy": self.gate.locked(), "active_card": self.active_card,
            "active_object": self.active_object, "active_action": getattr(self, "active_action", None),
            "last_actions": deepcopy(dict(self.last_actions)),
            "reasons": {},
        }, include_arm=True)

    def read_gripper_snapshot(self):
        return self._read_passive_feedback({"gripper": None, "reasons": {}}, include_arm=False)

    def _read_passive_feedback(self, result, *, include_arm):
        if not self.connection_lock.acquire(blocking=False):
            result["reasons"]["connection"] = "连接正在变更，本次监控读取不等待"
            return result
        try:
            if self.driver is None or self.closed:
                result["reasons"]["connection"] = "驱动已停止" if self.closed else "尚未连接；监控不会另开 CAN"
                return result
            try:
                result["gripper"] = fresh_gripper(self.driver.get_gripper())
            except Exception as exc:
                result["reasons"]["gripper"] = str(exc)
            if not include_arm:
                return result
            try:
                state = self.driver.get_state()
                stamp = state.feedback_time
                if math.isfinite(stamp):
                    result["feedback_time"] = stamp
                if (not math.isfinite(stamp) or abs(time.time() - stamp) > .5
                        or len(state.joints_deg) != 6
                        or not all(math.isfinite(value) for value in state.joints_deg)):
                    raise RuntimeError("六轴反馈无效或超过 0.5 秒未更新")
                result.update(fresh=True, joints_deg=list(state.joints_deg), enabled=list(state.enabled),
                              control_mode=state.control_mode,
                              faults={"arm_status": state.arm_status, "teach_status": state.teach_status,
                                      "error_code": state.error_code, "motor_faults": list(state.motor_faults)})
            except Exception as exc:
                result["reasons"]["feedback"] = str(exc)
            try:
                result["joint_limits_deg"] = [list(pair) for pair in self.driver.joint_bounds_deg()]
            except Exception as exc:
                result["reasons"]["joint_limits_deg"] = str(exc)
            return result
        finally:
            self.connection_lock.release()

    def require_motion_permission(self):
        if not self.motion_enabled:
            raise RuntimeError("运动许可关闭：请到「操作许可」开启本次控制；Mac USB-CAN 仍需主机授权")

    def revoke_manual_permission(self):
        if self.manual_motion_permission:
            self.motion_enabled = False
            self.manual_motion_permission = False
            self.previews.invalidate()
