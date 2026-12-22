"""Robot-side telemetry hub and sensor/resource plugins for X-humanoid Omni.

Subscribes on domain 0 (Omni host stack):
  - /body/status        (xhumanoid_msgs/msg/BodyStatus)
  - /power/status       (xhumanoid_msgs/msg/PowerStatus)
  - /sbus_data/event    (bodyctrl_msgs/msg/SbusData)
  - /hric/motion/status (hric_msgs/msg/MotionStatus)
  - /lidar_points       (sensor_msgs/msg/PointCloud2, optional Livox Mid-360s)

Publishes to Agent Core on domain 42:
  - /{ns}/state/joints      (sensor/skeleton — 21-DOF exact URDF joint names)
  - /{ns}/state/imu         (data/json)
  - /{ns}/state/posture     (data/json)
  - /{ns}/state/battery     (data/json)
  - /{ns}/state/motors      (data/json)
  - /{ns}/state/power_board (data/json)
  - /{ns}/state/remote      (data/json)
  - /{ns}/loco/state        (data/json)
  - /{ns}/state/odom        (state/odom — motus.odom/1)
  - /{ns}/lidar/cloud       (sensor/pointcloud)
"""
from __future__ import annotations

import array as _array
import json
import math
import queue
import struct
import threading
import time
from pathlib import Path
from typing import Any

from common.odom import build_interface, build_sample, mean_twist, resolve_stamp_ms
from joints_spec import (
    FIXED_POSE_TARGET_BY_MOTOR_ID,
    FSM_FIXED_POSE,
    FSM_LOCO_MODE,
    FSM_PASSIVE,
    FSM_RUN_MODE,
    FSM_TRANSITIONAL,
    FSM_UNKNOWN,
    LOCO_BALANCED_MODES,
    MOTOR_ID_TO_SPEC,
    OMNI_JOINTS,
    PASSIVE_MODES,
    SbusKeyEvent,
    TRANSITIONAL_MODES,
    WalkMode,
    walk_mode_description,
    walk_mode_name,
)


def _qos_reliable(depth: int = 10):
    from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
    return QoSProfile(
        reliability=ReliabilityPolicy.RELIABLE,
        history=HistoryPolicy.KEEP_LAST,
        depth=depth,
        durability=DurabilityPolicy.VOLATILE,
    )


def _qos_best_effort(depth: int = 10):
    from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
    return QoSProfile(
        reliability=ReliabilityPolicy.BEST_EFFORT,
        history=HistoryPolicy.KEEP_LAST,
        depth=depth,
        durability=DurabilityPolicy.VOLATILE,
    )


def _ros_stamp_ms(header: Any) -> int | None:
    try:
        stamp = header.stamp
        sec = int(stamp.sec)
        nsec = int(stamp.nanosec)
        if sec <= 0 and nsec <= 0:
            return None
        return sec * 1000 + nsec // 1_000_000
    except Exception:
        return None


def compute_tilt_deg(quat_wxyz: tuple[float, float, float, float]) -> float | None:
    """Return angle (degrees) between body +Z axis and world +Z axis from unit quaternion."""
    w, x, y, z = quat_wxyz
    norm = math.sqrt(w * w + x * x + y * y + z * z)
    if not math.isfinite(norm) or norm < 1e-6:
        return None
    w, x, y, z = w / norm, x / norm, y / norm, z / norm
    # R[2][2] = 1 - 2*(x^2 + y^2) = cos(tilt)
    cos_tilt = max(-1.0, min(1.0, 1.0 - 2.0 * (x * x + y * y)))
    return math.degrees(math.acos(cos_tilt))


_RC_KEY_NAMES: dict[int, str] = {
    0: "NONE",
    1: "A_UP", 2: "A_DOWN",
    3: "B_UP", 4: "B_DOWN",
    5: "C_UP", 6: "C_DOWN",
    7: "D_UP", 8: "D_DOWN",
    9: "E_UP", 10: "E_MID", 11: "E_DOWN",
    12: "F_UP", 13: "F_MID", 14: "F_DOWN",
    15: "G_LEFT", 16: "G_MID", 17: "G_RIGHT",
    18: "H_LEFT", 19: "H_MID", 20: "H_RIGHT",
}


# Empirical 13S (48V nominal, 54.6V full) voltage-to-SOC table calibrated directly
# from 34 historical rosbags recorded on omni-87 (46 BMS SOC levels 30%..99% at
# resting discharge -1.9..-2.8 A; max observed 54.40V @ 97-99% SOC; charger TA300
# Robot 13S-16S). Lower knee <30% follows standard 13S LiPo/NCM cutoff (3.20 V/cell).
_OMNI_13S_OCV_TABLE: tuple[tuple[float, float], ...] = (
    (41.60, 0.0),    # 3.20 V/cell cutoff
    (42.90, 5.0),    # 3.30 V/cell
    (43.80, 10.0),   # 3.37 V/cell
    (44.85, 20.0),   # 3.45 V/cell
    (45.80, 30.0),   # omni-87 BMS median @ -2.1A
    (47.40, 42.0),   # 3.65 V/cell
    (49.40, 55.0),   # omni-87 BMS median @ -2.7A
    (50.30, 63.0),   # omni-87 BMS median @ -2.3A
    (51.80, 75.0),   # omni-87 BMS median @ -1.9A
    (52.60, 80.0),   # omni-87 BMS median @ -2.3A
    (52.90, 90.0),   # omni-87 BMS median @ -2.7A
    (53.20, 95.0),   # omni-87 BMS median @ -2.3A
    (53.90, 99.0),   # omni-87 BMS median @ -1.9A
    (54.60, 100.0),  # 4.20 V/cell full charge
)


def estimate_13s_soc_pct(voltage_v: float | None) -> float | None:
    """Piecewise-linear 13S battery SOC estimate (%) from pack/bus voltage."""
    if voltage_v is None:
        return None
    v = float(voltage_v)
    if not math.isfinite(v) or v < 20.0:
        return None
    if v <= _OMNI_13S_OCV_TABLE[0][0]:
        return 0.0
    if v >= _OMNI_13S_OCV_TABLE[-1][0]:
        return 100.0
    for (v0, s0), (v1, s1) in zip(_OMNI_13S_OCV_TABLE, _OMNI_13S_OCV_TABLE[1:]):
        if v0 <= v <= v1:
            t = (v - v0) / (v1 - v0)
            return round(s0 + t * (s1 - s0), 1)
    return None


def _short_joint_key(joint_name: str) -> str:
    return joint_name[:-6] if joint_name.endswith("_joint") else joint_name


def classify_posture(
    quat_wxyz: tuple[float, float, float, float] | None,
    tilt_warn_deg: float = 20.0,
    fallen_deg: float = 45.0,
) -> dict:
    """Derive honest upright / tilted / fallen classification from IMU orientation."""
    if quat_wxyz is None:
        return {
            "posture": "unknown",
            "tilt_deg": None,
            "upright": False,
            "tilt_warn_deg": tilt_warn_deg,
            "fallen_deg": fallen_deg,
            "reason": "no_imu_data",
        }
    tilt = compute_tilt_deg(quat_wxyz)
    if tilt is None:
        return {
            "posture": "unknown",
            "tilt_deg": None,
            "upright": False,
            "tilt_warn_deg": tilt_warn_deg,
            "fallen_deg": fallen_deg,
            "reason": "invalid_imu_quaternion",
        }
    if tilt >= fallen_deg:
        label = "fallen"
    elif tilt >= tilt_warn_deg:
        label = "tilted"
    else:
        label = "upright"
    return {
        "posture": label,
        "tilt_deg": round(tilt, 2),
        "upright": label == "upright",
        "tilt_warn_deg": tilt_warn_deg,
        "fallen_deg": fallen_deg,
    }


# ── Shared Telemetry Hub (domain 0) ──────────────────────────────────────────

class OmniTelemetryHub:
    """Single domain-0 subscriber cache shared by state, loco, switch_mode, and loco_servo."""

    def __init__(
        self,
        ros2: Any = None,
        *,
        status_topic: str = "/hric/motion/status",
        tilt_warn_deg: float = 20.0,
        fallen_deg: float = 45.0,
    ):
        self._ros2 = ros2
        self._status_topic = status_topic
        self._tilt_warn_deg = float(tilt_warn_deg)
        self._fallen_deg = float(fallen_deg)

        self._lock = threading.RLock()
        self._node = None
        self._subs: list[Any] = []
        self._started = False

        # Latest cached snapshots + monotonic timestamps
        self._body: dict | None = None
        self._body_mono: float = 0.0
        self._body_count: int = 0

        self._power: dict | None = None
        self._power_mono: float = 0.0
        self._power_count: int = 0

        self._sbus: dict | None = None
        self._sbus_mono: float = 0.0
        self._sbus_count: int = 0

        self._motion: dict | None = None
        self._motion_mono: float = 0.0
        self._motion_count: int = 0

        # /body/cmd_ctrl snapshot + tracked FSM state (needed because omni-87's
        # vendor libcommunication.so leaves MotionStatus.walk_mode=0 for all 4
        # policies since "fixed_pose"/"loco_mode" miss kStateToWalkMode).
        self._cmd_ctrl: dict[int, float] | None = None
        self._cmd_ctrl_prev: dict[int, float] | None = None
        self._cmd_ctrl_kp: dict[int, float] | None = None
        self._cmd_ctrl_mono: float = 0.0
        self._cmd_ctrl_count: int = 0
        self._cmd_ctrl_last_sample: float = 0.0
        self._tracked_fsm_state: str | None = None
        self._env_stopped_latched: bool = False

        # Listeners for event-driven consumers (e.g. LocoStatePlugin 10Hz mean_twist window)
        self._motion_listeners: list[Any] = []
        self._remote_listeners: list[Any] = []

    def add_motion_listener(self, cb) -> None:
        with self._lock:
            self._motion_listeners.append(cb)

    def add_remote_listener(self, cb) -> None:
        with self._lock:
            self._remote_listeners.append(cb)

    def start(self) -> None:
        with self._lock:
            if self._started or self._ros2 is None:
                return
            self._started = True

        from rclpy.callback_groups import ReentrantCallbackGroup
        from rclpy.node import Node

        self._node = Node("omni_telemetry_hub", context=self._ros2.ctx_robot)
        cb_group = ReentrantCallbackGroup()
        self._ros2.executor_robot.add_node(self._node)

        try:
            from xhumanoid_msgs.msg import BodyCtrl, BodyStatus, PowerStatus
            self._subs.append(
                self._node.create_subscription(
                    BodyStatus, "/body/status", self._on_body_status, _qos_reliable(5), callback_group=cb_group
                )
            )
            self._subs.append(
                self._node.create_subscription(
                    PowerStatus, "/power/status", self._on_power_status, _qos_reliable(5), callback_group=cb_group
                )
            )
            self._subs.append(
                self._node.create_subscription(
                    BodyCtrl, "/body/cmd_ctrl", self._on_body_cmd_ctrl, _qos_reliable(5), callback_group=cb_group
                )
            )
            print("[telemetry] subscribed /body/status, /power/status, /body/cmd_ctrl (domain 0)", flush=True)
        except Exception as exc:
            print(f"[telemetry] WARNING: xhumanoid_msgs unavailable: {exc}", flush=True)

        try:
            from bodyctrl_msgs.msg import SbusData
            self._subs.append(
                self._node.create_subscription(
                    SbusData, "/sbus_data/event", self._on_sbus_event, _qos_reliable(5), callback_group=cb_group
                )
            )
            print("[telemetry] subscribed /sbus_data/event (domain 0)", flush=True)
        except Exception as exc:
            print(f"[telemetry] WARNING: bodyctrl_msgs unavailable: {exc}", flush=True)

        try:
            from hric_msgs.msg import MotionStatus
            self._subs.append(
                self._node.create_subscription(
                    MotionStatus, self._status_topic, self._on_motion_status, _qos_reliable(5), callback_group=cb_group
                )
            )
            print(f"[telemetry] subscribed {self._status_topic} (domain 0)", flush=True)
        except Exception as exc:
            print(f"[telemetry] WARNING: hric_msgs unavailable: {exc}", flush=True)

    def stop(self) -> None:
        with self._lock:
            self._started = False
            node = self._node
            self._node = None
            self._subs.clear()
        if node is not None and self._ros2 is not None:
            try:
                self._ros2.executor_robot.remove_node(node)
            except Exception:
                pass
            try:
                node.destroy_node()
            except Exception:
                pass

    # ── Ingestion helpers (also directly callable from unit tests) ───────────

    def ingest_body_dict(self, data: dict, now_mono: float | None = None) -> None:
        ts = time.monotonic() if now_mono is None else float(now_mono)
        with self._lock:
            self._body = data
            self._body_mono = ts
            self._body_count += 1
            # On real Omni, /sbus_data/event carries live RC buttons (-1/1) while
            # BodyStatus.remote_control is an unpopulated all-zero placeholder.
            # Never emit dummy /body/status RC updates once /sbus_data/event is live.
            emit_rc = self._sbus is None
            listeners = list(self._remote_listeners) if emit_rc else []
        rc = data.get("remote_control") if emit_rc else None
        if rc is not None:
            for cb in listeners:
                try:
                    cb(rc)
                except Exception:
                    pass

    def ingest_power_dict(self, data: dict, now_mono: float | None = None) -> None:
        ts = time.monotonic() if now_mono is None else float(now_mono)
        with self._lock:
            self._power = data
            self._power_mono = ts
            self._power_count += 1

    def ingest_motion_dict(self, data: dict, now_mono: float | None = None) -> None:
        ts = time.monotonic() if now_mono is None else float(now_mono)
        with self._lock:
            prev_wm = int(self._motion["walk_mode"]) if self._motion is not None else None
            self._motion = data
            self._motion_mono = ts
            self._motion_count += 1
            new_wm = int(data.get("walk_mode", 0))
            # If the firmware reports real non-zero walk_mode and drops back to 0 (STOP),
            # clear any stale tracked fallback so resolve_fsm_state() never masks PASSIVE.
            if prev_wm not in (None, WalkMode.STOP) and new_wm == WalkMode.STOP:
                self._tracked_fsm_state = None
            listeners = list(self._motion_listeners)
        for cb in listeners:
            try:
                cb(data)
            except Exception:
                pass

    def ingest_sbus_dict(self, data: dict, now_mono: float | None = None) -> None:
        ts = time.monotonic() if now_mono is None else float(now_mono)
        with self._lock:
            self._sbus = data
            self._sbus_mono = ts
            self._sbus_count += 1
            self._update_tracked_fsm_from_sbus_locked(data)
            listeners = list(self._remote_listeners)
        for cb in listeners:
            try:
                cb(data)
            except Exception:
                pass

    def ingest_cmd_ctrl_dict(
        self,
        targets_by_id: dict[int, float],
        kp_by_id: dict[int, float] | None = None,
        now_mono: float | None = None,
    ) -> None:
        ts = time.monotonic() if now_mono is None else float(now_mono)
        with self._lock:
            self._cmd_ctrl_prev = self._cmd_ctrl
            self._cmd_ctrl = dict(targets_by_id)
            self._cmd_ctrl_kp = dict(kp_by_id) if kp_by_id is not None else None
            self._cmd_ctrl_mono = ts
            self._cmd_ctrl_count += 1

    def set_tracked_fsm_state(self, state: str | None) -> None:
        with self._lock:
            self._tracked_fsm_state = state

    def set_env_stopped_latched(self, latched: bool) -> None:
        with self._lock:
            self._env_stopped_latched = bool(latched)

    def is_env_stopped_latched(self) -> bool:
        with self._lock:
            return self._env_stopped_latched

    def _update_tracked_fsm_from_sbus_locked(self, data: dict) -> None:
        """Observe RC/SBUS transition edges to maintain state when walk_mode==0."""
        btns = data.get("buttons") or {}
        ev = int(data.get("key_event_new", 0))
        a = int(btns.get("a", -1))
        c = int(btns.get("c", -1))
        d = int(btns.get("d", -1))
        e = int(btns.get("e", 0))
        f = int(btns.get("f", 0))
        g = int(btns.get("g", 0))
        h = int(btns.get("h", 0))
        # C key ALWAYS returns to PASSIVE (highest priority in rl_control SwitchFSM)
        if c == 1 or ev == SbusKeyEvent.KEY_C_DOWN:
            self._tracked_fsm_state = FSM_PASSIVE
            return
        # E+F+A is CTRL_TOGGLE (authority flip only, not FSM policy change)
        if e == 1 and f == 1:
            return
        # In rl_control main.py:332, non-C RC transitions only apply in MANUAL mode
        is_auto = bool((self._motion or {}).get("is_console_control", False))
        if is_auto:
            return
        if e == 0 and f == 0 and g == 0 and h == 0:
            if d == 1 or ev == SbusKeyEvent.KEY_D_DOWN:
                if self._tracked_fsm_state in (None, FSM_PASSIVE):
                    self._tracked_fsm_state = FSM_FIXED_POSE
            elif a == 1 or ev == SbusKeyEvent.KEY_A_DOWN:
                if self._tracked_fsm_state in (FSM_FIXED_POSE, FSM_RUN_MODE):
                    self._tracked_fsm_state = FSM_LOCO_MODE
        elif e == 1 and f == 0 and g == 0 and h == 0:
            if a == 1 or ev == SbusKeyEvent.KEY_A_DOWN:
                if self._tracked_fsm_state in (FSM_FIXED_POSE, FSM_LOCO_MODE):
                    self._tracked_fsm_state = FSM_RUN_MODE

    def _on_body_cmd_ctrl(self, msg: Any) -> None:
        now = time.monotonic()
        # Sample at ~10Hz (400Hz publisher -> keep CPU minimal)
        if now - self._cmd_ctrl_last_sample < 0.08:
            return
        self._cmd_ctrl_last_sample = now
        targets: dict[int, float] = {}
        kp_by_id: dict[int, float] = {}
        for mc in getattr(msg, "motor_cmds", ()):
            mid = int(mc.name)
            if mid != 0:
                targets[mid] = float(mc.pos)
                kp_by_id[mid] = float(mc.kp)
        if targets:
            self.ingest_cmd_ctrl_dict(targets, kp_by_id=kp_by_id, now_mono=now)

    # ── ROS 2 callbacks ──────────────────────────────────────────────────────

    def _on_body_status(self, msg: Any) -> None:
        motors_by_id: dict[int, dict] = {}
        for ms in msg.motor_status:
            mid = int(ms.name)
            if mid == 0:
                continue
            spec = MOTOR_ID_TO_SPEC.get(mid)
            motors_by_id[mid] = {
                "motor_id": mid,
                "idx": spec.idx if spec else -1,
                "name": spec.name if spec else f"motor_{mid}",
                "group": spec.group if spec else "unknown",
                "q": float(ms.pos),
                "dq": float(ms.speed),
                "tau": float(ms.tor),
                "current": float(ms.current),
                "temperature": float(ms.temperature),
                "voltage": float(ms.vol),
                "error": int(ms.error),
            }

        imu = msg.imu_status
        quat = [
            float(imu.orientation.w),
            float(imu.orientation.x),
            float(imu.orientation.y),
            float(imu.orientation.z),
        ]
        imu_dict = {
            "quaternion": quat,
            "euler": {
                "roll": float(imu.euler.roll),
                "pitch": float(imu.euler.pitch),
                "yaw": float(imu.euler.yaw),
            },
            "angular_velocity": [
                float(imu.angular_velocity.x),
                float(imu.angular_velocity.y),
                float(imu.angular_velocity.z),
            ],
            "linear_acceleration": [
                float(imu.linear_acceleration.x),
                float(imu.linear_acceleration.y),
                float(imu.linear_acceleration.z),
            ],
            "error": int(imu.error),
        }

        rc = msg.remote_control
        rc_dict = {
            "source": "/body/status",
            "key_event_new": int(rc.key_event_new),
            "key_event_old": int(rc.key_event_old),
            "buttons": {
                "a": int(rc.button_a),
                "b": int(rc.button_b),
                "c": int(rc.button_c),
                "d": int(rc.button_d),
                "e": int(rc.button_e),
                "f": int(rc.button_f),
                "g": int(rc.button_g),
                "h": int(rc.button_h),
            },
            "sticks": {
                "x1": round(float(rc.x1), 4),
                "y1": round(float(rc.y1), 4),
                "x2": round(float(rc.x2), 4),
                "y2": round(float(rc.y2), 4),
            },
        }

        self.ingest_body_dict({
            "stamp_ms": _ros_stamp_ms(msg.header),
            "received_ms": int(time.time() * 1000),
            "motors_by_id": motors_by_id,
            "imu": imu_dict,
            "remote_control": rc_dict,
        })

    def _on_power_status(self, msg: Any) -> None:
        is_estop = bool(msg.is_estop.data)
        is_remote_estop = bool(msg.is_remote_estop.data)
        is_power_on = bool(msg.is_power_on.data)
        # Observed on live omni-87 when e-stop is released (normal power-on):
        #   is_estop=False, is_remote_estop=False, is_power_on=True, estop_sta=0
        # Pressed-state polarity of raw pin `estop_sta` will also be captured during the
        # on-robot trial; folding `(estop_sta != 0)` is safe in the released state (0) and
        # conservatively latches if pressed asserts pin high (1) in addition to `is_estop`.
        estop_sta = int(msg.estop_sta)
        estop_active = is_estop or is_remote_estop or (estop_sta != 0)
        self.ingest_power_dict({
            "stamp_ms": _ros_stamp_ms(msg.header),
            "received_ms": int(time.time() * 1000),
            "software_version": int(msg.software_version),
            "hardware_version": int(msg.hardware_version),
            "battery_installed": int(msg.battery_installed),
            "battery_working": int(msg.battery_working),
            "master_battery": {
                "voltage": round(float(msg.master_battery_voltage), 3),
                "current": round(float(msg.master_battery_current), 3),
                "soc_pct": round(float(msg.master_battery_power), 2),
                "soh": int(msg.master_battery_soh),
                "sop": int(msg.master_battery_sop),
                "temperature1": int(msg.master_battery_temperature1),
                "temperature2": int(msg.master_battery_temperature2),
                "warn": int(msg.master_battery_warn),
                "version": int(getattr(msg, "master_battery_version", 0)),
            },
            "little_battery": {
                "voltage": round(float(msg.little_battery_voltage), 3),
                "current": round(float(msg.little_battery_current), 3),
                "soc_pct": round(float(msg.little_battery_power), 2),
            },
            "estop": {
                "active": estop_active,
                "is_estop": is_estop,
                "is_remote_estop": is_remote_estop,
                "estop_sta": estop_sta,
            },
            "is_power_on": is_power_on,
            "work_time_s": int(msg.work_time),
            "bus": {
                "voltage": round(float(msg.bus_volt), 3),
                "current": round(float(msg.bus_current), 3),
                "volt_24v_a": round(float(msg.a_volt_24v), 3),
                "volt_24v_b": round(float(msg.b_volt_24v), 3),
                "volt_12v": round(float(msg.volt_12v), 3),
                "volt_5v": round(float(msg.volt_5v), 3),
            },
            "mos_temperatures_c": {
                "waist": round(float(msg.waist_temp), 2),
                "arm_a": round(float(msg.arm_a_temp), 2),
                "arm_b": round(float(msg.arm_b_temp), 2),
                "leg_a": round(float(msg.leg_a_temp), 2),
                "leg_b": round(float(msg.leg_b_temp), 2),
            },
            "branch_currents_a": {
                "waist": round(float(msg.waist_curr), 3),
                "arm_a": round(float(msg.arm_a_curr), 3),
                "arm_b": round(float(msg.arm_b_curr), 3),
                "leg_a": round(float(msg.leg_a_curr), 3),
                "leg_b": round(float(msg.leg_b_curr), 3),
                "head": round(float(msg.head_curr), 3),
            },
        })

    def _on_sbus_event(self, msg: Any) -> None:
        self.ingest_sbus_dict({
            "source": "/sbus_data/event",
            "stamp_ms": _ros_stamp_ms(msg.header),
            "received_ms": int(time.time() * 1000),
            "key_event_new": int(msg.key_event_new),
            "key_event_old": int(msg.key_event_old),
            "buttons": {
                "a": int(msg.button_a),
                "b": int(msg.button_b),
                "c": int(msg.button_c),
                "d": int(msg.button_d),
                "e": int(msg.button_e),
                "f": int(msg.button_f),
                "g": int(msg.button_g),
                "h": int(msg.button_h),
            },
            "sticks": {
                "x1": round(float(msg.x1), 4),
                "y1": round(float(msg.y1), 4),
                "x2": round(float(msg.x2), 4),
                "y2": round(float(msg.y2), 4),
            },
        })

    def _on_motion_status(self, msg: Any) -> None:
        vel = msg.velocity
        # Verified in vendor libcommunication.so (CommunicationNav::publishMotionStatus @ 0x13a520):
        #   msg.is_console_control = (device_type == CtrlDeviceType::NAV_CTRL (5))
        # i.e. True = AUTO (host/console navigation control), False = MANUAL (handheld RC).
        is_console = bool(msg.is_console_control)
        self.ingest_motion_dict({
            "vendor_stamp_ms": _ros_stamp_ms(msg.header),
            "received_ms": int(time.time() * 1000),
            "walk_mode": int(msg.walk_mode),
            "walk_mode_name": walk_mode_name(int(msg.walk_mode)),
            "is_console_control": is_console,
            "auto_mode": is_console,
            "is_swing_arm": bool(msg.is_swing_arm),
            "error_code": int(msg.error_code),
            "vx": float(vel.linear.x),
            "vy": float(vel.linear.y),
            "vz": float(vel.linear.z),
            "wx": float(vel.angular.x),
            "wy": float(vel.angular.y),
            "wz": float(vel.angular.z),
        })

    # ── Read-only snapshot accessors ─────────────────────────────────────────

    def get_body(self) -> tuple[dict | None, float | None]:
        with self._lock:
            if self._body is None:
                return None, None
            return self._body, max(0.0, time.monotonic() - self._body_mono)

    def get_power(self) -> tuple[dict | None, float | None]:
        with self._lock:
            if self._power is None:
                return None, None
            return self._power, max(0.0, time.monotonic() - self._power_mono)

    def get_motion(self) -> tuple[dict | None, float | None]:
        with self._lock:
            if self._motion is None:
                return None, None
            return self._motion, max(0.0, time.monotonic() - self._motion_mono)

    def get_sbus(self) -> tuple[dict | None, float | None]:
        with self._lock:
            if self._sbus is None:
                return None, None
            return self._sbus, max(0.0, time.monotonic() - self._sbus_mono)

    def get_cmd_ctrl(self) -> tuple[dict[int, float] | None, float | None]:
        with self._lock:
            if self._cmd_ctrl is None:
                return None, None
            return dict(self._cmd_ctrl), max(0.0, time.monotonic() - self._cmd_ctrl_mono)

    def resolve_fsm_state(self, max_age_s: float = 2.0) -> tuple[str, str]:
        """Resolve logical FSM state (`passive`/`fixed_pose`/`loco_mode`/`run_mode`/`transitional`/`unknown`).

        Uses MotionStatus.walk_mode directly whenever it is non-zero. When vendor
        libcommunication.so leaves walk_mode==0 (omni-87 kStateToWalkMode mismatch),
        combines /body/cmd_ctrl target signature with tracked SBUS/service transitions.
        """
        now = time.monotonic()
        with self._lock:
            motion = self._motion
            motion_age = (now - self._motion_mono) if motion is not None else None
            cmd_ctrl = self._cmd_ctrl
            cmd_prev = self._cmd_ctrl_prev
            cmd_kp = self._cmd_ctrl_kp
            cmd_age = (now - self._cmd_ctrl_mono) if cmd_ctrl is not None else None
            body = self._body
            tracked = self._tracked_fsm_state

        if motion is None or motion_age is None or motion_age > max_age_s:
            return FSM_UNKNOWN, "no_motion_status"

        wm = int(motion["walk_mode"])
        if wm == WalkMode.ZERO:
            return FSM_FIXED_POSE, "motion_status"
        if wm in LOCO_BALANCED_MODES:
            return FSM_LOCO_MODE, "motion_status"
        if wm == WalkMode.RUN:
            return FSM_RUN_MODE, "motion_status"
        if wm in TRANSITIONAL_MODES or wm in (WalkMode.STC, WalkMode.CTS):
            return FSM_TRANSITIONAL, "motion_status"
        if wm == WalkMode.START:
            return FSM_PASSIVE, "motion_status"
        if wm not in PASSIVE_MODES:
            return f"vendor_mode_{wm}", "motion_status"

        # wm == WalkMode.STOP (0): on omni-87, libcommunication.so reports 0 for all 4 policies.
        # Classify from live /body/cmd_ctrl (kp + target pos) when available, else tracked state / passive.
        if cmd_ctrl is not None and cmd_age is not None and cmd_age <= max_age_s:
            key_ids = (51, 54, 61, 64, 14, 24)
            present = [mid for mid in key_ids if mid in cmd_ctrl and mid in FIXED_POSE_TARGET_BY_MOTOR_ID]
            if present:
                err_default = max(abs(cmd_ctrl[mid] - FIXED_POSE_TARGET_BY_MOTOR_ID[mid]) for mid in present)
                cmd_delta = (
                    max(abs(cmd_ctrl[mid] - cmd_prev[mid]) for mid in present if cmd_prev and mid in cmd_prev)
                    if cmd_prev else 0.0
                )
                kp_vals = [cmd_kp[mid] for mid in present if cmd_kp and mid in cmd_kp]
                motors_by_id = (body or {}).get("motors_by_id") or {}
                present_actual = [mid for mid in present if mid in motors_by_id]
                err_actual = (
                    max(abs(cmd_ctrl[mid] - float(motors_by_id[mid]["q"])) for mid in present_actual)
                    if present_actual else None
                )
                # 1) Zero stiffness (kp == 0) is always definitively PASSIVE.
                if kp_vals and max(kp_vals) <= 1e-3:
                    return FSM_PASSIVE, "cmd_ctrl_kp_zero"
                # 2) Verified live on omni-87: active omni_rl_sdk PassiveMode keeps real.kp
                #    (200/150/20/50) while mirroring actual joint q (|pos - q| <= 0.00002 rad) so
                #    spring torque kp*(pos-q) == 0. Checked BEFORE tracked/FixedPose loose match so
                #    a passive robot resting near FixedPose (or returning from LOCO via C) is
                #    never misclassified as active FIXEDPOSE/LOCOMODE.
                if err_actual is not None and err_actual <= 0.002 and err_default > 0.005:
                    return FSM_PASSIVE, "cmd_ctrl_passive"
                # 3) Tracked LOCO_MODE / RUN_MODE once policy output diverges from static FixedPose.
                if tracked in (FSM_LOCO_MODE, FSM_RUN_MODE) and (err_default > 0.03 or cmd_delta > 0.005):
                    return tracked, "tracked+cmd_ctrl"
                # 4) Constant command matching all 6 exact FixedPose targets (<= 0.005 rad) -> FIXEDPOSE
                #    (works even after actual q has converged to FIXED_POSE_TARGET_BY_MOTOR_ID).
                if err_default <= 0.005 and cmd_delta <= 0.005:
                    return FSM_FIXED_POSE, "cmd_ctrl_fixed_pose"
                # 5) Fallback passive mirror check with wider tolerance when untracked/passive.
                if err_actual is not None and err_actual <= 0.02 and tracked in (None, FSM_PASSIVE):
                    return FSM_PASSIVE, "cmd_ctrl_passive"
                if tracked in (FSM_LOCO_MODE, FSM_RUN_MODE):
                    return tracked, "tracked+cmd_ctrl"
                if kp_vals:
                    return FSM_TRANSITIONAL, "cmd_ctrl_active_unknown"

        if tracked is not None:
            return tracked, "tracked_event"
        return FSM_PASSIVE, "motion_status"

    def get_posture(self, max_age_s: float = 2.0) -> dict:
        body, age = self.get_body()
        if body is None or age is None or age > max_age_s:
            return {
                "posture": "unknown",
                "tilt_deg": None,
                "upright": False,
                "stale": True,
                "age_s": round(age, 3) if age is not None else None,
            }
        imu = body.get("imu") or {}
        quat = imu.get("quaternion")
        qtuple = tuple(quat[:4]) if isinstance(quat, (list, tuple)) and len(quat) >= 4 else None
        out = classify_posture(qtuple, self._tilt_warn_deg, self._fallen_deg)
        out["stale"] = False
        out["age_s"] = round(age, 3)
        return out

    def is_estop_active(self, max_age_s: float = 3.0) -> tuple[bool | None, dict]:
        power, age = self.get_power()
        if power is None or age is None:
            return None, {"available": False, "reason": "no_power_status"}
        estop = power.get("estop") or {}
        return bool(estop.get("active", False)), {
            "available": True,
            "stale": age > max_age_s,
            "age_s": round(age, 3),
            **estop,
        }

    def stats(self) -> dict:
        now = time.monotonic()
        with self._lock:
            return {
                "body_received": self._body_count,
                "body_age_s": round(now - self._body_mono, 3) if self._body_count else None,
                "power_received": self._power_count,
                "power_age_s": round(now - self._power_mono, 3) if self._power_count else None,
                "motion_received": self._motion_count,
                "motion_age_s": round(now - self._motion_mono, 3) if self._motion_count else None,
                "sbus_received": self._sbus_count,
                "sbus_age_s": round(now - self._sbus_mono, 3) if self._sbus_count else None,
            }


# ── StatePlugin (model, joints, imu, posture, battery, motors, power_board, remote_event) ─

class StatePlugin:
    PREFIX = "state"

    def __init__(self, plugin_config: dict, namespace: str, ros2: Any, hub: OmniTelemetryHub):
        self._cfg = dict(plugin_config or {})
        self._namespace = namespace
        self._ros2 = ros2
        self._hub = hub

        self._topics = {
            "joints":      f"/{namespace}/state/joints",
            "imu":         f"/{namespace}/state/imu",
            "posture":     f"/{namespace}/state/posture",
            "battery":     f"/{namespace}/state/battery",
            "motors":      f"/{namespace}/state/motors",
            "power_board": f"/{namespace}/state/power_board",
            "remote_event": f"/{namespace}/state/remote",
        }
        self._formats = {
            "joints":      "sensor/skeleton",
            "imu":         "data/json",
            "posture":     "data/json",
            "battery":     "data/json",
            "motors":      "data/json",
            "power_board": "data/json",
            "remote_event": "data/json",
        }

        self._urdf_path = Path(__file__).parent / "resource" / "omni_model.urdf"
        self._node = None
        self._pubs: dict[str, Any] = {}
        self._stop_event = threading.Event()
        self._pub_thread: threading.Thread | None = None
        self._last_remote_sig: tuple | None = None

    def get_tools(self) -> list[dict]:
        return [
            {
                "name": "model",
                "type": "resource",
                "description": "X-humanoid Omni (Omni-Ultra 21-DOF) URDF model for 3D skeleton rendering",
                "inputSchema": {"type": "object", "properties": {}},
            },
            {
                "name": "joints",
                "type": "sensor",
                "multiInstance": False,
                "description": f"Omni 21-DOF joint states (legs, waist, arms) + IMU orientation at 10Hz on {self._topics['joints']}",
                "inputSchema": {"type": "object", "properties": {}},
                "topic_out": [{"topic": self._topics["joints"], "format": "sensor/skeleton"}],
            },
            {
                "name": "imu",
                "type": "sensor",
                "multiInstance": False,
                "description": f"Omni torso IMU (quaternion, euler, angular velocity, linear acceleration) at 10Hz on {self._topics['imu']}",
                "inputSchema": {"type": "object", "properties": {}},
                "topic_out": [{"topic": self._topics["imu"], "format": "data/json"}],
            },
            {
                "name": "posture",
                "type": "sensor",
                "multiInstance": False,
                "description": f"Omni body posture classification (upright / tilted / fallen) and tilt angle derived from IMU on {self._topics['posture']}",
                "inputSchema": {"type": "object", "properties": {}},
                "topic_out": [{"topic": self._topics["posture"], "format": "data/json"}],
            },
            {
                "name": "battery",
                "type": "sensor",
                "multiInstance": False,
                "description": (
                    f"Omni main/backup battery voltage, current, BMS SOC (or calibrated 13S voltage SOC fallback "
                    f"for racing packs without BMS), temperature, warnings and estop flag on {self._topics['battery']}"
                ),
                "inputSchema": {"type": "object", "properties": {}},
                "topic_out": [{"topic": self._topics["battery"], "format": "data/json"}],
            },
            {
                "name": "motors",
                "type": "sensor",
                "multiInstance": False,
                "description": f"Omni 21-motor diagnostics (temperature, current, voltage, error codes, max temperature) on {self._topics['motors']}",
                "inputSchema": {"type": "object", "properties": {}},
                "topic_out": [{"topic": self._topics["motors"], "format": "data/json"}],
            },
            {
                "name": "power_board",
                "type": "sensor",
                "multiInstance": False,
                "description": f"Omni power board status: physical/remote estop, bus voltage/current, MOS temperatures and uptime on {self._topics['power_board']}",
                "inputSchema": {"type": "object", "properties": {}},
                "topic_out": [{"topic": self._topics["power_board"], "format": "data/json"}],
            },
            {
                "name": "remote_event",
                "type": "sensor",
                "multiInstance": False,
                "description": f"Omni RC transmitter button/switch/stick events (including AUTO/MANUAL E+F+A and C estop) on {self._topics['remote_event']}",
                "inputSchema": {"type": "object", "properties": {}},
                "topic_out": [{"topic": self._topics["remote_event"], "format": "data/json"}],
            },
        ]

    def start(self) -> None:
        if self._ros2 is not None and self._node is None:
            from rclpy.node import Node
            from std_msgs.msg import String

            self._node = Node("omni_state_pub", context=self._ros2.ctx_core)
            self._ros2.executor_core.add_node(self._node)
            for key, topic in self._topics.items():
                self._pubs[key] = self._node.create_publisher(String, topic, _qos_best_effort(10))

        self._hub.add_remote_listener(self._on_remote_update)

        if self._pub_thread is None or not self._pub_thread.is_alive():
            self._stop_event.clear()
            self._pub_thread = threading.Thread(
                target=self._publish_loop, daemon=True, name="omni_state_pub_loop"
            )
            self._pub_thread.start()

    def stop(self) -> None:
        self._stop_event.set()
        if self._pub_thread is not None:
            self._pub_thread.join(timeout=2.0)
            self._pub_thread = None
        if self._node is not None and self._ros2 is not None:
            try:
                self._ros2.executor_core.remove_node(self._node)
            except Exception:
                pass
            try:
                self._node.destroy_node()
            except Exception:
                pass
            self._node = None
            self._pubs.clear()

    def _publish_json(self, key: str, payload: dict) -> None:
        pub = self._pubs.get(key)
        if pub is None:
            return
        from std_msgs.msg import String
        msg = String()
        msg.data = json.dumps(payload, ensure_ascii=False)
        pub.publish(msg)

    @staticmethod
    def _clean_stick(val: Any) -> float:
        f = round(float(val or 0.0), 4)
        return 0.0 if abs(f) < 1e-4 else f

    def _flatten_remote(self, rc: dict, age: float | None = None) -> dict:
        btns = rc.get("buttons") or {}
        sticks = rc.get("sticks") or {}
        key_new = int(rc.get("key_event_new", 0))
        key_old = int(rc.get("key_event_old", 0))
        return {
            "source": str(rc.get("source") or "/body/status"),
            "key_event_new": key_new,
            "key_event_new_name": _RC_KEY_NAMES.get(key_new, f"KEY_{key_new}"),
            "key_event_old": key_old,
            "btn_a": int(btns.get("a", 0)),
            "btn_b": int(btns.get("b", 0)),
            "btn_c": int(btns.get("c", 0)),
            "btn_d": int(btns.get("d", 0)),
            "btn_e": int(btns.get("e", 0)),
            "btn_f": int(btns.get("f", 0)),
            "btn_g": int(btns.get("g", 0)),
            "btn_h": int(btns.get("h", 0)),
            "stick_x1": self._clean_stick(sticks.get("x1", 0.0)),
            "stick_y1": self._clean_stick(sticks.get("y1", 0.0)),
            "stick_x2": self._clean_stick(sticks.get("x2", 0.0)),
            "stick_y2": self._clean_stick(sticks.get("y2", 0.0)),
            "age_s": round(age, 3) if age is not None else 0.0,
        }

    def _on_remote_update(self, rc: dict) -> None:
        btns = rc.get("buttons") or {}
        sticks = rc.get("sticks") or {}
        sig = (
            rc.get("key_event_new"),
            btns.get("a"), btns.get("b"), btns.get("c"), btns.get("d"),
            btns.get("e"), btns.get("f"), btns.get("g"), btns.get("h"),
            round(self._clean_stick(sticks.get("x1", 0.0)), 2),
            round(self._clean_stick(sticks.get("y1", 0.0)), 2),
            round(self._clean_stick(sticks.get("x2", 0.0)), 2),
            round(self._clean_stick(sticks.get("y2", 0.0)), 2),
        )
        if sig == self._last_remote_sig:
            return
        self._last_remote_sig = sig
        self._publish_json("remote_event", self._flatten_remote(rc, age=0.0))

    def build_remote_payload(self) -> dict | None:
        sbus, sbus_age = self._hub.get_sbus()
        if sbus is not None and (sbus_age is None or sbus_age < 5.0):
            return self._flatten_remote(sbus, age=sbus_age)
        body, body_age = self._hub.get_body()
        if body is not None and body.get("remote_control"):
            return self._flatten_remote(body["remote_control"], age=body_age)
        return None

    def build_imu_payload(self) -> dict | None:
        body, age = self._hub.get_body()
        if body is None or not body.get("imu"):
            return None
        imu = body["imu"]
        quat = imu.get("quaternion") or [1.0, 0.0, 0.0, 0.0]
        euler = imu.get("euler") or {}
        gyro = imu.get("angular_velocity") or [0.0, 0.0, 0.0]
        acc = imu.get("linear_acceleration") or [0.0, 0.0, 0.0]
        return {
            "roll": round(float(euler.get("roll", 0.0)), 4),
            "pitch": round(float(euler.get("pitch", 0.0)), 4),
            "yaw": round(float(euler.get("yaw", 0.0)), 4),
            "quat_w": round(float(quat[0]), 5),
            "quat_x": round(float(quat[1]), 5),
            "quat_y": round(float(quat[2]), 5),
            "quat_z": round(float(quat[3]), 5),
            "gyro_x": round(float(gyro[0]), 4),
            "gyro_y": round(float(gyro[1]), 4),
            "gyro_z": round(float(gyro[2]), 4),
            "acc_x": round(float(acc[0]), 4),
            "acc_y": round(float(acc[1]), 4),
            "acc_z": round(float(acc[2]), 4),
            "error": int(imu.get("error", 0)),
            "age_s": round(age, 3) if age is not None else None,
        }

    def build_joints_payload(self) -> dict | None:
        body, age = self._hub.get_body()
        if body is None:
            return None
        motors = body.get("motors_by_id") or {}
        joints = []
        for spec in OMNI_JOINTS:
            m = motors.get(spec.motor_id)
            if m is not None:
                joints.append({
                    "idx": spec.idx,
                    "motor_id": spec.motor_id,
                    "name": spec.name,
                    "q": round(float(m["q"]), 5),
                    "dq": round(float(m["dq"]), 5),
                    "tau": round(float(m["tau"]), 4),
                })
        imu = body.get("imu") or {}
        return {
            "joints": joints,
            "imu_quat": imu.get("quaternion", [1.0, 0.0, 0.0, 0.0]),
            "timestamp_ms": body.get("stamp_ms") or body.get("received_ms"),
            "age_s": round(age, 3) if age is not None else None,
        }

    def build_motors_payload(self) -> dict | None:
        body, age = self._hub.get_body()
        if body is None:
            return None
        motors_by_id = body.get("motors_by_id") or {}
        count = 0
        max_temp: float | None = None
        max_temp_joint = "none"
        min_temp: float | None = None
        max_curr: float | None = None
        max_curr_joint = "none"
        min_volt: float | None = None
        max_volt: float | None = None
        fault_parts: list[str] = []
        group_max_temp: dict[str, float] = {}
        group_max_curr: dict[str, float] = {}
        per_motor_temps: dict[str, float] = {}
        per_motor_errs: dict[str, int] = {}

        for spec in OMNI_JOINTS:
            m = motors_by_id.get(spec.motor_id)
            if m is None:
                continue
            count += 1
            temp = float(m["temperature"])
            curr = float(m["current"])
            volt = float(m["voltage"])
            err = int(m["error"])
            short = _short_joint_key(spec.name)

            if max_temp is None or temp > max_temp:
                max_temp = temp
                max_temp_joint = short
            if min_temp is None or temp < min_temp:
                min_temp = temp
            if max_curr is None or abs(curr) > abs(max_curr):
                max_curr = curr
                max_curr_joint = short
            if min_volt is None or volt < min_volt:
                min_volt = volt
            if max_volt is None or volt > max_volt:
                max_volt = volt

            prev_gt = group_max_temp.get(spec.group)
            if prev_gt is None or temp > prev_gt:
                group_max_temp[spec.group] = temp
            prev_gc = group_max_curr.get(spec.group)
            if prev_gc is None or abs(curr) > abs(prev_gc):
                group_max_curr[spec.group] = curr

            per_motor_temps[f"temp_{short}_c"] = round(temp, 1)
            if err != 0:
                fault_parts.append(f"{short}(err={err})")
                per_motor_errs[f"err_{short}"] = err

        out: dict[str, Any] = {
            "count": count,
            "expected_count": len(OMNI_JOINTS),
            "max_temp_c": round(max_temp, 1) if max_temp is not None else None,
            "max_temp_joint": max_temp_joint,
            "min_temp_c": round(min_temp, 1) if min_temp is not None else None,
            "max_current_a": round(max_curr, 3) if max_curr is not None else None,
            "max_current_joint": max_curr_joint,
            "min_voltage_v": round(min_volt, 2) if min_volt is not None else None,
            "max_voltage_v": round(max_volt, 2) if max_volt is not None else None,
            "fault_count": len(fault_parts),
            "fault_summary": ", ".join(fault_parts) if fault_parts else "none",
            "age_s": round(age, 3) if age is not None else None,
        }
        for grp in ("left_leg", "right_leg", "waist", "left_arm", "right_arm"):
            if grp in group_max_temp:
                out[f"{grp}_max_temp_c"] = round(group_max_temp[grp], 1)
            if grp in group_max_curr:
                out[f"{grp}_max_curr_a"] = round(group_max_curr[grp], 3)
        out.update(per_motor_temps)
        out.update(per_motor_errs)
        return out

    def build_battery_payload(self) -> dict | None:
        power, age = self._hub.get_power()
        if power is None:
            return None
        master = power.get("master_battery") or {}
        little = power.get("little_battery") or {}
        estop = power.get("estop") or {}
        bus = power.get("bus") or {}

        voltage_v = master.get("voltage")
        if (voltage_v is None or float(voltage_v) <= 0.0) and bus.get("voltage"):
            voltage_v = bus.get("voltage")
        bms_soc = float(master.get("soc_pct") or 0.0)
        bms_ver = int(master.get("version") or 0)
        soh = int(master.get("soh") or 0)
        bms_active = (bms_soc > 0.0) or (bms_ver > 0) or (soh > 0)

        soc_est = estimate_13s_soc_pct(voltage_v)
        if bms_active:
            soc_pct = round(bms_soc, 1)
            soc_source = "bms"
        elif soc_est is not None:
            soc_pct = soc_est
            soc_source = "voltage_est_13s"
        else:
            soc_pct = 0.0
            soc_source = "unavailable"

        return {
            "battery_installed": power.get("battery_installed"),
            "battery_working": power.get("battery_working"),
            "voltage_v": voltage_v,
            "current_a": master.get("current"),
            "soc_pct": soc_pct,
            "soc_source": soc_source,
            "soc_bms_raw_pct": round(bms_soc, 1),
            "soc_est_pct": soc_est,
            "soh": master.get("soh"),
            "sop": master.get("sop"),
            "temperature1_c": master.get("temperature1"),
            "temperature2_c": master.get("temperature2"),
            "warn": master.get("warn"),
            "little_voltage_v": little.get("voltage"),
            "little_current_a": little.get("current"),
            "little_soc_pct": little.get("soc_pct"),
            "estop_active": bool(estop.get("active", False)),
            "is_power_on": bool(power.get("is_power_on", False)),
            "age_s": round(age, 3) if age is not None else None,
        }

    def build_power_board_payload(self) -> dict | None:
        power, age = self._hub.get_power()
        if power is None:
            return None
        estop = power.get("estop") or {}
        bus = power.get("bus") or {}
        mos = power.get("mos_temperatures_c") or {}
        curr = power.get("branch_currents_a") or {}
        mos_vals = [float(v) for v in mos.values() if v is not None]
        return {
            "is_power_on": bool(power.get("is_power_on", False)),
            "estop_active": bool(estop.get("active", False)),
            "is_estop": bool(estop.get("is_estop", False)),
            "is_remote_estop": bool(estop.get("is_remote_estop", False)),
            "estop_sta": int(estop.get("estop_sta", 0)),
            "bus_voltage_v": bus.get("voltage"),
            "bus_current_a": bus.get("current"),
            "volt_24v_a": bus.get("volt_24v_a"),
            "volt_24v_b": bus.get("volt_24v_b"),
            "volt_12v": bus.get("volt_12v"),
            "volt_5v": bus.get("volt_5v"),
            "mos_temp_max_c": round(max(mos_vals), 2) if mos_vals else None,
            "mos_temp_waist_c": mos.get("waist"),
            "mos_temp_arm_a_c": mos.get("arm_a"),
            "mos_temp_arm_b_c": mos.get("arm_b"),
            "mos_temp_leg_a_c": mos.get("leg_a"),
            "mos_temp_leg_b_c": mos.get("leg_b"),
            "curr_waist_a": curr.get("waist"),
            "curr_arm_a_a": curr.get("arm_a"),
            "curr_arm_b_a": curr.get("arm_b"),
            "curr_leg_a_a": curr.get("leg_a"),
            "curr_leg_b_a": curr.get("leg_b"),
            "curr_head_a": curr.get("head"),
            "work_time_s": power.get("work_time_s"),
            "software_version": power.get("software_version"),
            "hardware_version": power.get("hardware_version"),
            "age_s": round(age, 3) if age is not None else None,
        }

    def _publish_loop(self) -> None:
        intervals = {
            "joints":       1.0 / max(1.0, float(self._cfg.get("joints_hz", 10.0))),
            "imu":          1.0 / max(1.0, float(self._cfg.get("imu_hz", 10.0))),
            "posture":      1.0 / max(0.5, float(self._cfg.get("posture_hz", 5.0))),
            "battery":      1.0 / max(0.2, float(self._cfg.get("battery_hz", 2.0))),
            "motors":       1.0 / max(0.2, float(self._cfg.get("motors_hz", 2.0))),
            "power_board":  1.0 / max(0.2, float(self._cfg.get("power_board_hz", 2.0))),
            "remote_event": 1.0 / max(0.2, float(self._cfg.get("remote_hz", 2.0))),
        }
        last_sent = {k: 0.0 for k in intervals}

        while not self._stop_event.is_set():
            now = time.monotonic()
            if now - last_sent["joints"] >= intervals["joints"]:
                payload = self.build_joints_payload()
                if payload is not None:
                    self._publish_json("joints", payload)
                    last_sent["joints"] = now

            if now - last_sent["imu"] >= intervals["imu"]:
                imu_payload = self.build_imu_payload()
                if imu_payload is not None:
                    self._publish_json("imu", imu_payload)
                    last_sent["imu"] = now

            if now - last_sent["posture"] >= intervals["posture"]:
                posture = self._hub.get_posture()
                if not posture.get("stale"):
                    self._publish_json("posture", posture)
                    last_sent["posture"] = now

            if now - last_sent["battery"] >= intervals["battery"]:
                bat = self.build_battery_payload()
                if bat is not None:
                    self._publish_json("battery", bat)
                    last_sent["battery"] = now

            if now - last_sent["motors"] >= intervals["motors"]:
                mot = self.build_motors_payload()
                if mot is not None:
                    self._publish_json("motors", mot)
                    last_sent["motors"] = now

            if now - last_sent["power_board"] >= intervals["power_board"]:
                pb = self.build_power_board_payload()
                if pb is not None:
                    self._publish_json("power_board", pb)
                    last_sent["power_board"] = now

            if now - last_sent["remote_event"] >= intervals["remote_event"]:
                rc_payload = self.build_remote_payload()
                if rc_payload is not None:
                    self._publish_json("remote_event", rc_payload)
                    last_sent["remote_event"] = now

            self._stop_event.wait(0.02)

    def dispatch(self, action: str, args: dict) -> dict | None:
        tool_name = args.get("_tool_name", action)

        if tool_name == "model" or action == "model":
            if not self._urdf_path.is_file():
                return {"error": f"URDF file missing: {self._urdf_path}"}
            return {"urdf": self._urdf_path.read_text(encoding="utf-8")}

        if action == "start":
            return {"state": "running"}
        if action == "stop":
            return {"state": "idle"}
        if action == "info":
            if tool_name not in self._topics:
                return {"error": f"Unknown state topic: {tool_name}"}
            out: dict[str, Any] = {
                "state": "running",
                "topic_out": [{
                    "topic": self._topics[tool_name],
                    "format": self._formats[tool_name],
                }],
                "link": self._hub.stats(),
            }
            if tool_name == "posture":
                out["latest"] = self._hub.get_posture()
            elif tool_name == "imu":
                out["latest"] = self.build_imu_payload()
            elif tool_name == "battery":
                out["latest"] = self.build_battery_payload()
            elif tool_name == "motors":
                mot = self.build_motors_payload()
                if mot is not None:
                    out["latest"] = {
                        "count": mot["count"],
                        "max_temp_c": mot["max_temp_c"],
                        "max_temp_joint": mot["max_temp_joint"],
                        "fault_count": mot["fault_count"],
                        "fault_summary": mot["fault_summary"],
                    }
            elif tool_name == "power_board":
                out["latest"] = self.build_power_board_payload()
            elif tool_name == "remote_event":
                out["latest"] = self.build_remote_payload()
            return out
        return None


# ── LocoStatePlugin (loco_state + motus.odom/1 state/odom) ───────────────────

class LocoStatePlugin:
    PREFIX = "loco_state"

    def __init__(self, plugin_config: dict, namespace: str, ros2: Any, hub: OmniTelemetryHub):
        self._cfg = dict(plugin_config or {})
        self._namespace = namespace
        self._ros2 = ros2
        self._hub = hub
        self._hz = max(1.0, min(50.0, float(self._cfg.get("hz", 10.0))))
        self._interval = 1.0 / self._hz
        self._stale_timeout_s = float(self._cfg.get("stale_timeout_s", 1.5))

        self._state_topic = f"/{namespace}/loco/state"
        self._odom_topic = f"/{namespace}/state/odom"

        # Validated motus.odom/1 interface declaration:
        # /hric/motion/status carries body-frame waist velocity (vx, vy, wz).
        # vz, wx, wy are NOT measured as odometry axes -> strictly None in samples.
        self._odom_interface = build_interface(
            provides=["vx", "vy", "wz"],
            rate_hz=self._hz,
            pose_drift="unbounded",
            frame="body",
            timing={"stamp_source": "received"},
        )

        self._lock = threading.Lock()
        self._burst: list[list[float | None]] = []
        self._last_pub_mono: float = 0.0
        self._published_count: int = 0
        self._latest_state: dict | None = None

        self._node = None
        self._state_pub = None
        self._odom_pub = None

    def get_tool(self) -> dict:
        return {
            "name": "loco_state",
            "type": "sensor",
            "multiInstance": False,
            "description": (
                "Omni locomotion state (walk_mode, AUTO/MANUAL authority, velocity) "
                f"on {self._state_topic} and standard motus.odom/1 on {self._odom_topic}"
            ),
            "inputSchema": {"type": "object", "properties": {}},
            "topic_out": [
                {"topic": self._state_topic, "format": "data/json"},
                {"topic": self._odom_topic, "format": "state/odom"},
            ],
        }

    def start(self) -> None:
        if self._ros2 is not None and self._node is None:
            from rclpy.node import Node
            from std_msgs.msg import String

            self._node = Node("omni_loco_state_pub", context=self._ros2.ctx_core)
            self._ros2.executor_core.add_node(self._node)
            self._state_pub = self._node.create_publisher(String, self._state_topic, _qos_best_effort(10))
            self._odom_pub = self._node.create_publisher(String, self._odom_topic, _qos_best_effort(10))

        self._hub.add_motion_listener(self._on_motion_sample)

    def stop(self) -> None:
        if self._node is not None and self._ros2 is not None:
            try:
                self._ros2.executor_core.remove_node(self._node)
            except Exception:
                pass
            try:
                self._node.destroy_node()
            except Exception:
                pass
            self._node = None
            self._state_pub = None
            self._odom_pub = None

    def _on_motion_sample(self, sample: dict) -> None:
        """Accumulate high-rate MotionStatus readings and publish 10Hz window means."""
        now = time.monotonic()
        vx = float(sample["vx"]) if math.isfinite(float(sample.get("vx", 0.0))) else None
        vy = float(sample["vy"]) if math.isfinite(float(sample.get("vy", 0.0))) else None
        wz = float(sample["wz"]) if math.isfinite(float(sample.get("wz", 0.0))) else None
        row: list[float | None] = [vx, vy, None, None, None, wz]

        with self._lock:
            self._burst.append(row)
            if self._last_pub_mono > 0.0 and (now - self._last_pub_mono) < self._interval:
                return
            self._last_pub_mono = now
            burst, self._burst = self._burst, []

        avg_twist = mean_twist(burst)
        # Use arrival time (vendor_ms=None) so emitted samples strictly match
        # odom_interface.timing.stamp_source == "received"; preserve raw header
        # timestamp under vendor metadata for diagnostics.
        stamp_ms, provenance = resolve_stamp_ms(
            vendor_ms=None,
            received_ms=int(sample.get("received_ms") or time.time() * 1000),
        )
        walk_mode = int(sample["walk_mode"])
        # Verified in libcommunication.so: is_console_control == (device_type == NAV_CTRL)
        is_console = bool(sample["is_console_control"])
        fsm_state, fsm_source = self._hub.resolve_fsm_state(max_age_s=self._stale_timeout_s)
        balanced = (fsm_state == FSM_LOCO_MODE) or (walk_mode in LOCO_BALANCED_MODES)

        odom_msg = build_sample(
            stamp_ms=stamp_ms,
            twist=avg_twist,
            frame="body",
            pose=None,
            vendor={
                **provenance,
                "vendor_stamp_ms": sample.get("vendor_stamp_ms"),
                "samples": len(burst),
                "walk_mode": walk_mode,
                "walk_mode_name": walk_mode_name(walk_mode),
                "fsm_state": fsm_state,
                "fsm_state_source": fsm_source,
                "is_console_control": is_console,
                "auto_mode": is_console,
                "balanced": balanced,
                "error_code": int(sample.get("error_code", 0)),
            },
        )
        wz_val = avg_twist[5]
        state_msg = {
            "stamp_ms": stamp_ms,
            "walk_mode": walk_mode,
            "walk_mode_name": walk_mode_name(walk_mode),
            "fsm_state": fsm_state,
            "fsm_state_source": fsm_source,
            "description": walk_mode_description(walk_mode),
            "is_console_control": is_console,
            "authority": "AUTO" if is_console else "MANUAL",
            "balanced": balanced,
            "error_code": int(sample.get("error_code", 0)),
            "vx_ms": round(float(avg_twist[0]), 4) if avg_twist[0] is not None else None,
            "vy_ms": round(float(avg_twist[1]), 4) if avg_twist[1] is not None else None,
            "vyaw_degs": round(math.degrees(float(wz_val)), 2) if wz_val is not None else None,
            "vyaw_rads": round(float(wz_val), 4) if wz_val is not None else None,
        }

        with self._lock:
            self._latest_state = state_msg
            self._published_count += 1

        self._publish_string(self._state_pub, state_msg)
        self._publish_string(self._odom_pub, odom_msg)

    @staticmethod
    def _publish_string(pub: Any, payload: dict) -> None:
        if pub is None:
            return
        from std_msgs.msg import String
        msg = String()
        msg.data = json.dumps(payload, ensure_ascii=False)
        pub.publish(msg)

    def dispatch(self, action: str, args: dict) -> dict | None:
        if action == "start":
            return {"state": "running"}
        if action == "stop":
            return {"state": "idle"}
        if action == "info":
            motion, age = self._hub.get_motion()
            fresh = motion is not None and age is not None and age <= self._stale_timeout_s
            with self._lock:
                latest = self._latest_state
                pub_count = self._published_count
            return {
                "state": "running",
                "topic_out": [
                    {"topic": self._state_topic, "format": "data/json"},
                    {"topic": self._odom_topic, "format": "state/odom"},
                ],
                "odom_interface": self._odom_interface,
                "available": fresh,
                "age_s": round(age, 3) if age is not None else None,
                "published": pub_count,
                "latest": latest,
            }
        return None


# ── LidarPlugin (Livox Mid-360s PointCloud2 compact xyz bridge) ──────────────

def _pack_pointcloud_xyz(
    point_step: int, total_points: int, raw: bytes, max_points: int = 40000
) -> tuple[int, int, bytes]:
    """Repack PointCloud2 (little-endian float32 x,y,z at offsets 0,4,8) into
    compact 12-byte xyz records, dropping (0,0,0) padding and non-finite points.

    Livox Mid-360s emits ~20k points x 26B = ~519 KB/frame (~64% zero padding),
    which exceeds the 128 KB loopback UDP rmem_default under dds-local.xml and
    causes heavy BEST_EFFORT frame drops. Compact 12B xyz shrinks frames ~6x to
    ~85 KB while remaining natively compatible with PointCloudRenderer.
    """
    if point_step < 12 or total_points <= 0 or len(raw) < 12:
        return 12, 0, b""
    n = min(total_points, len(raw) // point_step)
    if n <= 0:
        return 12, 0, b""
    try:
        import numpy as np
        arr = np.frombuffer(raw, dtype=np.uint8, count=n * point_step).reshape(n, point_step)
        xyz = np.ascontiguousarray(arr[:, :12]).view("<f4").reshape(n, 3)
        mask = (
            np.isfinite(xyz).all(axis=1)
            & ((xyz[:, 0] != 0.0) | (xyz[:, 1] != 0.0) | (xyz[:, 2] != 0.0))
        )
        valid = xyz[mask]
        if valid.shape[0] > max_points:
            valid = valid[:max_points]
        return 12, int(valid.shape[0]), valid.tobytes()
    except Exception:
        return point_step, n, raw[: n * point_step]


class LidarPlugin:
    PREFIX = "lidar"

    def __init__(self, plugin_config: dict, namespace: str, ros2: Any):
        self._cfg = dict(plugin_config or {})
        self._namespace = namespace
        self._ros2 = ros2
        self._input_topics = list(self._cfg.get("input_topics") or ["/lidar_points", "/livox/lidar"])
        self._interval = 1.0 / max(1.0, min(20.0, float(self._cfg.get("hz", 10.0))))
        self._cloud_topic = f"/{namespace}/lidar/cloud"

        self._sub_node = None
        self._pub_node = None
        self._pub = None
        self._subs: list[Any] = []
        self._queue: queue.Queue = queue.Queue(maxsize=2)
        self._stop_event = threading.Event()
        self._worker: threading.Thread | None = None

        self._last_rx_mono: float = 0.0
        self._last_pub_mono: float = 0.0
        self._rx_count: int = 0
        self._pub_count: int = 0
        self._drop_count: int = 0
        self._active_source: str | None = None

    def get_tool(self) -> dict:
        return {
            "name": "lidar_cloud",
            "type": "sensor",
            "multiInstance": False,
            "description": (
                "Livox Mid-360s 3D point cloud at 10Hz "
                "(compact binary [uint32 point_step=12][uint32 total_points][float32 x,y,z x N]) "
                f"on {self._cloud_topic}"
            ),
            "inputSchema": {"type": "object", "properties": {}},
            "topic_out": [{"topic": self._cloud_topic, "format": "sensor/pointcloud"}],
        }

    def start(self) -> None:
        if self._ros2 is None or self._pub_node is not None:
            return
        from rclpy.node import Node
        from sensor_msgs.msg import PointCloud2
        from std_msgs.msg import UInt8MultiArray

        self._pub_node = Node("omni_lidar_pub", context=self._ros2.ctx_core)
        self._ros2.executor_core.add_node(self._pub_node)
        self._pub = self._pub_node.create_publisher(UInt8MultiArray, self._cloud_topic, _qos_best_effort(5))

        self._sub_node = Node("omni_lidar_sub", context=self._ros2.ctx_robot)
        self._ros2.executor_robot.add_node(self._sub_node)
        for topic in self._input_topics:
            self._subs.append(
                self._sub_node.create_subscription(
                    PointCloud2,
                    topic,
                    lambda msg, t=topic: self._on_cloud(msg, t),
                    _qos_best_effort(5),
                )
            )
        self._stop_event.clear()
        self._worker = threading.Thread(target=self._worker_loop, daemon=True, name="omni_lidar_worker")
        self._worker.start()

    def stop(self) -> None:
        self._stop_event.set()
        try:
            self._queue.put_nowait(None)
        except queue.Full:
            pass
        if self._worker is not None:
            self._worker.join(timeout=2.0)
            self._worker = None
        if self._sub_node is not None and self._ros2 is not None:
            try:
                self._ros2.executor_robot.remove_node(self._sub_node)
                self._sub_node.destroy_node()
            except Exception:
                pass
            self._sub_node = None
            self._subs.clear()
        if self._pub_node is not None and self._ros2 is not None:
            try:
                self._ros2.executor_core.remove_node(self._pub_node)
                self._pub_node.destroy_node()
            except Exception:
                pass
            self._pub_node = None
            self._pub = None

    def _on_cloud(self, msg: Any, source_topic: str) -> None:
        now = time.monotonic()
        self._rx_count += 1
        self._last_rx_mono = now
        self._active_source = source_topic
        if now - self._last_pub_mono < self._interval:
            return
        self._last_pub_mono = now
        point_step = int(msg.point_step)
        total_points = int(msg.width) * int(msg.height)
        raw = bytes(msg.data)
        try:
            self._queue.put_nowait((point_step, total_points, raw))
        except queue.Full:
            self._drop_count += 1

    def _worker_loop(self) -> None:
        from std_msgs.msg import UInt8MultiArray
        while not self._stop_event.is_set():
            try:
                item = self._queue.get(timeout=0.5)
            except queue.Empty:
                continue
            if item is None:
                break
            point_step, total_points, raw = item
            out_step, out_points, payload = _pack_pointcloud_xyz(point_step, total_points, raw)
            header = struct.pack("<II", out_step, out_points)
            buf = bytearray(8 + len(payload))
            buf[:8] = header
            buf[8:] = payload
            ros_msg = UInt8MultiArray()
            ros_msg.data = _array.array("B", buf)
            if self._pub is not None:
                self._pub.publish(ros_msg)
                self._pub_count += 1

    def dispatch(self, action: str, args: dict) -> dict | None:
        if action == "start":
            return {"state": "running"}
        if action == "stop":
            return {"state": "idle"}
        if action == "info":
            now = time.monotonic()
            age = round(now - self._last_rx_mono, 3) if self._rx_count else None
            return {
                "state": "running",
                "topic_out": [{"topic": self._cloud_topic, "format": "sensor/pointcloud"}],
                "input_topics": self._input_topics,
                "active_source": self._active_source,
                "received": self._rx_count,
                "published": self._pub_count,
                "dropped": self._drop_count,
                "age_s": age,
                "available": age is not None and age < 2.0,
            }
        return None
