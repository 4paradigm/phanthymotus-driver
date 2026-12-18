"""Q1 vendor-side upper-body teleop backend (`BIPED_CUSTOM_UPPER` + `McCustomJointCommand`).

Runs inside the isolated `vendor_link.py` child process (robot domain 0, wired
Fast DDS profile). Manages:
  * Mode admission and transition into `BIPED_CUSTOM_UPPER` (1014)
  * `SetMcInputSource` registration with a bounded firmware timeout (500 ms)
  * 100 Hz streaming of 10 upper-body joints (2 waist held + 2x4 arm targets)
    on `/aima/mc/custom/joint/command`
  * Clean release back to `BIPED_WALK_RUN` (1002) when the operator holds Y+B,
    switches to shadow mode, or stops the teleop card
"""
from __future__ import annotations

import math
import time
from threading import Lock

from teleop_kinematics import DUAL_ARM_JOINTS, UPPER_BODY_JOINTS, WAIST_JOINTS

TELEOP_SOURCE = "phanthymotus_q1_teleop"
CUSTOM_UPPER_MODE = "BIPED_CUSTOM_UPPER"
CUSTOM_UPPER_CODE = 1014
RELEASE_MODE = "BIPED_WALK_RUN"
RELEASE_CODE = 1002
ALLOWED_ENTRY_MODES = frozenset({
    "BIPED_WALK_RUN",
    "BIPED_WHOLE_BODY_CTRL",
    "BIPED_CUSTOM_UPPER",
    "BIPED_STAND_DEFAULT",
    "BIPED_WALK_RUN_DEFAULT",
})
DEFAULT_STIFFNESS = 20.0
DEFAULT_DAMPING = 3.0
DEFAULT_SOURCE_TIMEOUT_MS = 500


class UpperBodyTeleopBackend:
    """Vendor-domain controller for Q1 `BIPED_CUSTOM_UPPER` joint streaming."""

    def __init__(self, node, executor, sample_getter):
        from aimdk_msgs.msg import McCustomJointCommand
        from aimdk_msgs.srv import GetMcAction, SetMcAction, SetMcInputSource
        from rclpy.qos import qos_profile_sensor_data

        self._node = node
        self._executor = executor
        self._sample_getter = sample_getter
        self._lock = Lock()
        self._set_mode = node.create_client(SetMcAction, "/aimdk_5Fmsgs/srv/SetMcAction")
        self._get_mode = node.create_client(GetMcAction, "/aimdk_5Fmsgs/srv/GetMcAction")
        self._set_source = node.create_client(SetMcInputSource, "/aimdk_5Fmsgs/srv/SetMcInputSource")
        self._pub = node.create_publisher(
            McCustomJointCommand, "/aima/mc/custom/joint/command", qos_profile_sensor_data
        )
        self._authority = False
        self._mode_entered = False
        self._source_registered = False

    @property
    def active(self) -> bool:
        with self._lock:
            return self._authority or self._mode_entered or self._source_registered

    def _call(self, client, request, timeout_s: float = 2.0):
        from aimdk_msgs.srv import SetMcAction

        if not client.wait_for_service(timeout_sec=1.0):
            raise RuntimeError(f"服务不可用：{client.srv_name}")
        header = request.header if isinstance(request, SetMcAction.Request) else request.request.header
        header.stamp = self._node.get_clock().now().to_msg()
        future = client.call_async(request)
        self._executor.spin_until_future_complete(future, timeout_sec=timeout_s)
        if not future.done():
            client.remove_pending_request(future)
            raise RuntimeError(f"服务超时：{client.srv_name}")
        return future.result()

    def _check_standing(self, *, require_custom_upper: bool = False):
        from aimdk_msgs.msg import McActionStatus, McFormState

        sample = self._sample_getter()
        if sample is None or time.monotonic() - sample[0] > 1.0:
            raise ValueError("未收到新鲜的 Q1 运控状态（/aima/mc/common/state）")
        msg = sample[1]
        info = msg.action_info
        mode = info.action_desc
        if require_custom_upper:
            if mode != CUSTOM_UPPER_MODE:
                raise ValueError(f"Q1 已退出 {CUSTOM_UPPER_MODE}（当前 {mode or '未知'}）")
        elif mode not in ALLOWED_ENTRY_MODES:
            raise ValueError(f"当前模式 {mode or '未知'} 不支持进入双臂遥操")
        if msg.lift_state.is_lifted or msg.is_fallen or msg.form_state.current_form != McFormState.BIPEDAL:
            raise ValueError("Q1 处于跌倒、悬空或非双足形态，禁止双臂遥操")
        roll, pitch = msg.posture.roll, msg.posture.pitch
        if not (math.isfinite(roll) and math.isfinite(pitch) and math.cos(roll) * math.cos(pitch) > 0.85):
            raise ValueError("Q1 机身未直立，禁止双臂遥操")
        if msg.motion_status.player_state.value != 0:
            raise ValueError("Q1 正在执行预设动作，禁止双臂遥操")
        if info.status.value != McActionStatus.RUNNING:
            raise ValueError("Q1 运控未处于 RUNNING 状态")
        return info

    def _input_source(self, action_value: int, *, missing_ok: bool = False,
                      timeout_ms: int = DEFAULT_SOURCE_TIMEOUT_MS):
        from aimdk_msgs.msg import CommonState, McInputAction
        from aimdk_msgs.srv import SetMcInputSource

        req = SetMcInputSource.Request()
        req.action.value = action_value
        req.input_source.name = TELEOP_SOURCE
        if action_value == McInputAction.INPUTACTION_ADD:
            req.input_source.priority = 60
            req.input_source.timeout = int(timeout_ms)
        resp = self._call(self._set_source, req).response
        if not missing_ok and (
            resp.header.code or resp.state.value not in (CommonState.UNKNOWN, CommonState.SUCCESS)
        ):
            raise RuntimeError(
                f"SetMcInputSource({action_value}) 失败：code={resp.header.code}, state={resp.state.value}"
            )

    def _switch_mode(self, mode_desc: str, mode_code: int, timeout_s: float = 8.0):
        from aimdk_msgs.msg import CommonState, McActionStatus
        from aimdk_msgs.srv import GetMcAction, SetMcAction

        req = SetMcAction.Request()
        req.source = TELEOP_SOURCE
        req.command.action_desc = mode_desc
        req.command.action.value = int(mode_code)
        resp = self._call(self._set_mode, req).response
        if resp.header.code or resp.state.value != CommonState.SUCCESS:
            raise RuntimeError(
                f"切换 {mode_desc} 被拒绝（code={resp.header.code}, "
                f"state={resp.state.value}, reason={resp.state.reason}）"
            )
        deadline = time.monotonic() + timeout_s
        while time.monotonic() < deadline:
            cur = self._call(self._get_mode, GetMcAction.Request())
            if cur.header.code == 0 and cur.info.action_desc == mode_desc and cur.info.status.value == McActionStatus.RUNNING:
                return
            time.sleep(0.1)
        raise RuntimeError(f"等待 {mode_desc} 就绪超时")

    def acquire(self, *, timeout_ms: int = DEFAULT_SOURCE_TIMEOUT_MS, deadline: float = math.inf) -> dict:
        with self._lock:
            return self._acquire_unlocked(int(timeout_ms), deadline)

    def command(self, payload: dict) -> dict:
        from aimdk_msgs.msg import JointCommand, McCustomJointCommand

        with self._lock:
            try:
                if not self._authority:
                    return {"ok": False, "error": "遥操控制权已释放，请重新确认基准"}
                self._check_standing(require_custom_upper=True)
                waist_pos = payload["waist_position"]
                arm_pos = payload["arm_position"]
                arm_vel = payload["arm_velocity"]
                stiffness = payload.get("stiffness", [DEFAULT_STIFFNESS] * len(UPPER_BODY_JOINTS))
                damping = payload.get("damping", [DEFAULT_DAMPING] * len(UPPER_BODY_JOINTS))

                msg = McCustomJointCommand()
                msg.header.stamp = self._node.get_clock().now().to_msg()
                joints = []
                all_pos = list(waist_pos) + list(arm_pos)
                all_vel = [0.0] * len(WAIST_JOINTS) + list(arm_vel)
                for idx, name in enumerate(UPPER_BODY_JOINTS):
                    jc = JointCommand()
                    jc.name = name
                    jc.position = float(all_pos[idx])
                    jc.velocity = float(all_vel[idx])
                    jc.effort = 0.0
                    jc.stiffness = float(stiffness[idx])
                    jc.damping = float(damping[idx])
                    joints.append(jc)
                msg.joints = joints
                self._pub.publish(msg)
                return {"ok": True}
            except Exception as exc:
                return {"ok": False, "error": str(exc)}

    def _current_mode_desc(self) -> str:
        """Read the robot's real current mode from fresh telemetry or GetMcAction."""
        sample = self._sample_getter()
        if sample is not None and time.monotonic() - sample[0] <= 1.0:
            desc = getattr(sample[1].action_info, "action_desc", None)
            if desc:
                return str(desc)
        from aimdk_msgs.srv import GetMcAction

        cur = self._call(self._get_mode, GetMcAction.Request(), timeout_s=2.0)
        if cur.header.code != 0 or not cur.info.action_desc:
            raise RuntimeError(f"GetMcAction 查询失败（code={cur.header.code}）")
        return str(cur.info.action_desc)

    def _acquire_unlocked(self, timeout_ms: int, deadline: float) -> dict:
        from aimdk_msgs.msg import McInputAction

        def check_deadline():
            if time.monotonic() >= deadline:
                raise TimeoutError("遥操接管请求已超时")

        try:
            check_deadline()
            info = self._check_standing(require_custom_upper=False)
            if info.action_desc != CUSTOM_UPPER_MODE:
                # Mark mode transition in flight BEFORE issuing SetMcAction so even a
                # subsequent GetMcAction timeout triggers compensation/rollback.
                self._mode_entered = True
                self._switch_mode(CUSTOM_UPPER_MODE, CUSTOM_UPPER_CODE)
            else:
                self._mode_entered = True
            check_deadline()
            if not self._source_registered:
                self._input_source(McInputAction.INPUTACTION_DELETE, missing_ok=True)
                check_deadline()
                self._source_registered = True
                self._input_source(McInputAction.INPUTACTION_ADD, timeout_ms=timeout_ms)
            check_deadline()
            self._authority = True
            return {"ok": True, "mode": CUSTOM_UPPER_MODE}
        except Exception as exc:
            err = str(exc)
            if self._mode_entered or self._source_registered:
                rollback = self._release_unlocked(restore_walk=True)
                if not rollback.get("ok"):
                    err = f"{err}; rollback failed: {rollback.get('error')}"
            return {"ok": False, "error": err}

    def release(self, *, restore_walk: bool = True) -> dict:
        with self._lock:
            return self._release_unlocked(restore_walk=restore_walk)

    def _release_unlocked(self, *, restore_walk: bool = True) -> dict:
        from aimdk_msgs.msg import McInputAction

        errors = []
        if self._source_registered:
            try:
                self._input_source(McInputAction.INPUTACTION_DELETE, missing_ok=True)
                self._source_registered = False
            except Exception as exc:
                errors.append(str(exc))
        was_auth = self._authority
        was_mode = self._mode_entered
        self._authority = False
        if (was_auth or was_mode) and restore_walk:
            try:
                current_mode = self._current_mode_desc()
                # Only switch back to BIPED_WALK_RUN if the robot is STILL in the
                # BIPED_CUSTOM_UPPER mode we acquired; never overwrite external or
                # safety-protection mode transitions (e.g. DAMPING / STAND_DEFAULT).
                if current_mode == CUSTOM_UPPER_MODE:
                    self._switch_mode(RELEASE_MODE, RELEASE_CODE, timeout_s=5.0)
                self._mode_entered = False
            except Exception as exc:
                errors.append(str(exc))
        elif not restore_walk:
            self._mode_entered = False
        if errors:
            return {"ok": False, "error": "; ".join(errors)}
        return {"ok": True}
