"""Q1 vendor-side upper-body teleop backend (`BIPED_CUSTOM_UPPER` + `McCustomJointCommand`).

Runs inside the isolated `vendor_link.py` child process (robot domain 0, wired
Fast DDS profile). Manages:
  * Mode admission and transition into `BIPED_CUSTOM_UPPER` (1014)
  * `SetMcInputSource` registration with a bounded firmware timeout (500 ms)
  * 50 Hz target streaming of 10 upper-body joints (2 waist held + 2x4 arm targets)
    on `/aima/mc/custom/joint/command`
  * Clean release back to `BIPED_WALK_RUN` (1002) when the operator holds Y+B,
    switches to shadow mode, or stops the teleop card
"""
from __future__ import annotations

import math
import time
from threading import Event, Lock

import waist
from teleop_kinematics import UPPER_BODY_JOINTS, WAIST_JOINTS

TELEOP_SOURCE = "phanthymotus_q1_teleop"
CUSTOM_UPPER_MODE, CUSTOM_UPPER_CODE = waist.CUSTOM_UPPER
RELEASE_MODE, RELEASE_CODE = waist.WALK
ALLOWED_ENTRY_MODES = waist.TELEOP_ENTRY_MODES
DEFAULT_SOURCE_TIMEOUT_MS = 500


class UpperBodyTeleopBackend:
    """Vendor-domain controller for Q1 `BIPED_CUSTOM_UPPER` joint streaming."""

    def __init__(self, motion, wait_for_state):
        from aimdk_msgs.msg import McCustomJointCommand
        from rclpy.qos import qos_profile_sensor_data

        self._motion = motion
        self._wait_for_state = wait_for_state
        self._node = motion.node
        self._lock = Lock()
        self._pub = self._node.create_publisher(
            McCustomJointCommand, "/aima/mc/custom/joint/command", qos_profile_sensor_data
        )
        self._authority = False
        self._restore_mode = None
        self._mode_transition_pending = False
        self._source_registered = False
        self._lease_deadline = 0.0
        self._lease_seconds = DEFAULT_SOURCE_TIMEOUT_MS / 1000.0

    @property
    def publisher(self):
        """The shared vendor process must have only one custom upper command writer."""
        return self._pub

    @property
    def active(self) -> bool:
        with self._lock:
            return self._authority or self._restore_mode is not None or self._source_registered

    @property
    def cleanup_pending(self):
        with self._lock:
            return not self._authority and (self._restore_mode is not None or self._source_registered)

    def _check_standing(self, *, require_custom_upper=False):
        if require_custom_upper:
            info = self._motion.teleop_stream_mode()
        else:
            info = self._motion.confirmed_mode(CUSTOM_UPPER_MODE)
            if info.action_desc not in ALLOWED_ENTRY_MODES:
                raise ValueError("当前模式不支持进入双臂遥操")
        return info

    def _input_source(self, action, *, missing_ok=False, timeout_ms=DEFAULT_SOURCE_TIMEOUT_MS):
        self._motion.input_source(action, missing_ok, source=TELEOP_SOURCE, timeout_ms=timeout_ms)

    def _switch_mode(self, mode_desc: str, mode_code: int, timeout_s: float = 8.0, *, check_cancel=None):
        """The waist's transition: one request, then telemetry and GetMcAction must both confirm it.

        Entry leaves from any teleop entry mode; every other target leaves BIPED_CUSTOM_UPPER.
        Teleop never consults the loco worker's cancel event, which a finished stop leaves set.
        """
        origins = tuple(ALLOWED_ENTRY_MODES) if mode_desc == CUSTOM_UPPER_MODE else (CUSTOM_UPPER_MODE,)
        pending = Event() if mode_desc == CUSTOM_UPPER_MODE else None
        try:
            self._motion.switch_mode(mode_desc, mode_code, origins, keep=check_cancel, timeout=timeout_s,
                                     source=TELEOP_SOURCE, cancel=Event(), wait_for_state=self._wait_for_state,
                                     request_pending=pending)
        except Exception:
            # A sent request may still take effect after cancellation or timeout.
            # A pre-dispatch failure or explicit rejection needs no rollback.
            if pending is not None and not pending.is_set():
                self._mode_transition_pending = False
                self._restore_mode = None
            raise

    def acquire(self, *, timeout_ms: int = DEFAULT_SOURCE_TIMEOUT_MS, deadline: float = math.inf, cancelled=None) -> dict:
        with self._lock:
            if self._source_registered or self._restore_mode is not None or self._authority:
                return {"ok": False, "error": "请先释放上次遥操控制权"}
            return self._acquire_unlocked(int(timeout_ms), deadline, cancelled)

    def command(self, payload: dict) -> dict:
        from aimdk_msgs.msg import JointCommand, McCustomJointCommand

        with self._lock:
            try:
                if not self._authority:
                    return {"ok": False, "error": "遥操控制权已释放，请重新确认基准"}
                if time.monotonic() >= self._lease_deadline:
                    return {"ok": False, "error": "teleop_source_expired"}
                self._check_standing(require_custom_upper=True)
                waist_pos = payload["waist_position"]
                arm_pos = payload["arm_position"]
                arm_vel = payload["arm_velocity"]
                stiffness = payload["stiffness"]
                damping = payload["damping"]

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
                sent_at = time.monotonic()
                if sent_at >= self._lease_deadline:
                    return {"ok": False, "error": "teleop_source_expired"}
                self._pub.publish(msg)
                self._lease_deadline = sent_at + self._lease_seconds
                return {"ok": True}
            except Exception as exc:
                return {"ok": False, "error": str(exc)}

    def _current_mode_desc(self) -> str:
        """Query MC directly because telemetry can lag a mode transition."""
        mode = self._motion.read_mode().action_desc
        if not mode:
            raise RuntimeError("GetMcAction 返回空模式")
        return mode

    def _acquire_unlocked(self, timeout_ms: int, deadline: float, cancelled=None) -> dict:
        from aimdk_msgs.msg import McInputAction

        def check_deadline():
            if cancelled is not None and cancelled.is_set():
                raise RuntimeError("遥操接管已取消")
            if time.monotonic() >= deadline:
                raise TimeoutError("遥操接管请求已超时")

        try:
            check_deadline()
            info = self._check_standing(require_custom_upper=False)
            check_deadline()
            if info.action_desc != CUSTOM_UPPER_MODE:
                # Preserve the original mode until the entry result is known.
                self._restore_mode = (info.action_desc, int(info.current_action.value))
                self._mode_transition_pending = True
                if cancelled is None:
                    self._switch_mode(CUSTOM_UPPER_MODE, CUSTOM_UPPER_CODE)
                else:
                    self._switch_mode(CUSTOM_UPPER_MODE, CUSTOM_UPPER_CODE, check_cancel=check_deadline)
                self._mode_transition_pending = False
            check_deadline()
            if not self._source_registered:
                self._input_source(McInputAction.INPUTACTION_DELETE, missing_ok=True)
                check_deadline()
                self._lease_seconds = timeout_ms / 1000.0
                self._lease_deadline = time.monotonic() + self._lease_seconds
                self._source_registered = True
                self._input_source(McInputAction.INPUTACTION_ADD, timeout_ms=timeout_ms)
            check_deadline()
            if time.monotonic() >= self._lease_deadline:
                raise TimeoutError("teleop_source_expired")
            # Only a completed takeover adopts the normal return-to-walk policy.
            if self._restore_mode is not None:
                self._restore_mode = (RELEASE_MODE, RELEASE_CODE)
            self._authority = True
            return {"ok": True, "mode": CUSTOM_UPPER_MODE}
        except Exception as exc:
            err = str(exc)
            if self._restore_mode is not None or self._source_registered:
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
                self._input_source(McInputAction.INPUTACTION_DELETE)
                self._source_registered = False
            except Exception as exc:
                errors.append(str(exc))
        self._authority = False
        # A competing motion can defer the switch. Keep the target until
        # cleanup confirms the current mode or completes the restoration.
        if self._restore_mode is not None and restore_walk:
            try:
                current_mode = self._current_mode_desc()
                # Preserve external mode changes and retain the target if recovery fails.
                if current_mode == CUSTOM_UPPER_MODE:
                    self._switch_mode(*self._restore_mode, timeout_s=5.0)
                    self._mode_transition_pending = False
                elif self._mode_transition_pending:
                    raise RuntimeError("遥操模式切换结果尚未确认，保留回退目标")
                self._restore_mode = None
            except Exception as exc:
                errors.append(str(exc))
        elif not restore_walk and self._mode_transition_pending:
            errors.append("遥操模式切换结果尚未确认，保留回退目标")
        if errors:
            return {"ok": False, "error": "; ".join(errors)}
        return {"ok": True}
