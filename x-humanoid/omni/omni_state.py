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
import struct
import threading
import time
from pathlib import Path
from typing import Any

from common.odom import build_interface, build_sample, mean_twist, resolve_stamp_ms
from joints_spec import (
    FIXED_POSE_KEY_MOTOR_IDS,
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
    PRIMARY_LEG_MOTOR_IDS,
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
    """Single domain-0 subscriber cache shared by state, loco, and switch_mode."""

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
        self._host_services_result: dict | None = None

        # Listeners for event-driven consumers (e.g. LocoStatePlugin 10Hz mean_twist window)
        self._motion_listeners: list[Any] = []
        self._remote_listeners: list[Any] = []

    def add_motion_listener(self, cb) -> None:
        with self._lock:
            if cb not in self._motion_listeners:
                self._motion_listeners.append(cb)

    def remove_motion_listener(self, cb) -> None:
        with self._lock:
            self._motion_listeners = [x for x in self._motion_listeners if x != cb]

    def add_remote_listener(self, cb) -> None:
        with self._lock:
            if cb not in self._remote_listeners:
                self._remote_listeners.append(cb)

    def remove_remote_listener(self, cb) -> None:
        with self._lock:
            self._remote_listeners = [x for x in self._remote_listeners if x != cb]

    def get_tools(self) -> list[dict]:
        return []  # bundle member with no card of its own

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
        # Verified directly against omni-87's live power_board binary
        # (`/home/nvidia/ros2ws/install/power_board/lib/libpower_board.so`, launched by
        # `body.launch.py` with `enable_key_status_competitive="1"`, `msg_kind="xhumanoid_msgs"`):
        #   * `update_key_status_competitive` (0xc4f2d4..0xc4f348):
        #       is_estop.data        (+1292) = ((frame[5] & 0x01) == 0x01)
        #       is_remote_estop.data (+1293) = ((frame[5] & 0x02) == 0x02)
        #       is_power_on.data     (+1294) = ((frame[30] & 0x01) == 0x01)
        #   * Cross-checked with `update_power_board_key_status` (0xc50f30..0xc51020):
        #       frame[5] == 1 logs "power board: estop is    on: 1 !!!" -> True = active.
        #   * `update_battery_pin_status_competitive` (0xc50aa8..0xc50ac8):
        #       estop_sta (+1274) = (int8_t)(frame[42] & 0x01) (separate raw pin level bit).
        #   * Scanned 270,295 `/power/status` frames across 34 historical rosbags on omni-87:
        #     all released powered frames report (False, False, estop_sta=0, is_power_on=True).
        # Gate strictly on the firmware-decoded booleans `is_estop` / `is_remote_estop`
        # (raw `estop_sta` is still surfaced in `estop` / `power_board` telemetry).
        estop_sta = int(msg.estop_sta)
        estop_active = is_estop or is_remote_estop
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
            "vendor_frame_id": getattr(msg.header, "frame_id", ""),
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

    def set_host_services_result(self, result: dict) -> None:
        with self._lock:
            self._host_services_result = dict(result)

    def get_host_services_result(self) -> dict | None:
        with self._lock:
            return dict(self._host_services_result) if self._host_services_result is not None else None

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

    def motion_preview_snapshot(self) -> tuple[str, dict | None, float | None]:
        """Expose the original receive age, including clock errors, without refreshing it."""
        with self._lock:
            age = time.monotonic() - self._motion_mono if self._motion is not None else None
            return self._status_topic, self._motion, age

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

    def get_cmd_ctrl_kp(self) -> tuple[dict[int, float] | None, float | None]:
        with self._lock:
            if self._cmd_ctrl_kp is None:
                return None, None
            return dict(self._cmd_ctrl_kp), max(0.0, time.monotonic() - self._cmd_ctrl_mono)

    def resolve_fsm_state(
        self,
        max_age_s: float = 0.5,
        cmd_ctrl_max_age_s: float | None = None,
    ) -> tuple[str, str]:
        """Resolve logical FSM state (`passive`/`fixed_pose`/`loco_mode`/`run_mode`/`transitional`/`unknown`).

        Uses MotionStatus.walk_mode directly whenever it is non-zero. When vendor
        libcommunication.so leaves walk_mode==0 (omni-87 kStateToWalkMode mismatch),
        combines /body/cmd_ctrl target signature with tracked SBUS/service transitions.
        `cmd_ctrl_max_age_s` allows tightening `/body/cmd_ctrl` freshness (e.g. 0.2 s
        on the motion path, matching `leg_telemetry_stale_s`) independently of
        `/hric/motion/status` `max_age_s`.
        """
        effective_cmd_age_s = max_age_s if cmd_ctrl_max_age_s is None else cmd_ctrl_max_age_s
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
        if wm in TRANSITIONAL_MODES or wm in (WalkMode.START, WalkMode.STC, WalkMode.CTS):
            return FSM_TRANSITIONAL, "motion_status"
        if wm not in PASSIVE_MODES:
            return f"vendor_mode_{wm}", "motion_status"

        # wm == WalkMode.STOP (0): on omni-87, libcommunication.so reports 0 for all 4 policies.
        # Classify from live /body/cmd_ctrl (kp + target pos) when available, else tracked state / passive.
        if cmd_ctrl is not None and cmd_age is not None and cmd_age <= effective_cmd_age_s:
            key_ids = FIXED_POSE_KEY_MOTOR_IDS
            present = [mid for mid in key_ids if mid in cmd_ctrl and mid in FIXED_POSE_TARGET_BY_MOTOR_ID]
            if present:
                err_default = max(abs(cmd_ctrl[mid] - FIXED_POSE_TARGET_BY_MOTOR_ID[mid]) for mid in present)
                cmd_delta = (
                    max(abs(cmd_ctrl[mid] - cmd_prev[mid]) for mid in present if cmd_prev and mid in cmd_prev)
                    if cmd_prev else 0.0
                )
                kp_vals = [cmd_kp[mid] for mid in present if cmd_kp and mid in cmd_kp]
                leg_ids = PRIMARY_LEG_MOTOR_IDS
                leg_kp_vals = [cmd_kp[mid] for mid in leg_ids if cmd_kp and mid in cmd_kp]
                has_leg_stiffness = len(leg_kp_vals) == len(leg_ids) and min(leg_kp_vals) > 1e-3
                motors_by_id = (body or {}).get("motors_by_id") or {}
                present_actual = [mid for mid in present if mid in motors_by_id]
                err_actual = (
                    max(abs(cmd_ctrl[mid] - float(motors_by_id[mid]["q"])) for mid in present_actual)
                    if present_actual else None
                )
                # 1) Zero stiffness (kp == 0 on all joints or any primary leg joint) is definitively PASSIVE.
                if (kp_vals and max(kp_vals) <= 1e-3) or (leg_kp_vals and min(leg_kp_vals) <= 1e-3):
                    return FSM_PASSIVE, "cmd_ctrl_kp_zero"
                # 2) Verified live on omni-87: active omni_rl_sdk PassiveMode keeps real.kp
                #    (200/150/20/50) while mirroring actual joint q (|pos - q| <= 0.0004 rad) so
                #    spring torque kp*(pos-q) == 0. Measured across 1,956 quiet-standing LOCOMODE
                #    samples on omni-87 (20:14:00..20:17:15): key |pos - q| stayed in [0.0203, 0.0947] rad
                #    (>= 10x above 0.002 rad), so balanced LOCOMODE never false-triggers PASSIVE.
                if err_actual is not None and err_actual <= 0.002 and err_default > 0.005:
                    return FSM_PASSIVE, "cmd_ctrl_passive"
                # 3) Tracked LOCO_MODE / RUN_MODE once policy output diverges from static FixedPose.
                #    Measured on omni-87 (1,956 quiet-standing LOCOMODE samples): key |cmd - default|
                #    stayed in [0.0283, 0.1046] rad (vs 0.0000 rad in FixedPose); 0.015 rad cleanly
                #    separates FixedPose (<= 0.005) from balanced LOCOMODE (>= 0.0283).
                if tracked in (FSM_LOCO_MODE, FSM_RUN_MODE) and (err_default > 0.015 or cmd_delta > 0.005):
                    return tracked, "tracked+cmd_ctrl"
                # 4) Constant command matching all 6 exact FixedPose targets (<= 0.005 rad) WITH
                #    positive leg stiffness (kp > 0 on all 4 primary leg joints) -> FIXEDPOSE.
                #    Refuses to classify a zero-stiffness or kp-missing robot as FIXEDPOSE even if
                #    suspended legs happen to sit at the FixedPose angles.
                if err_default <= 0.005 and cmd_delta <= 0.005 and has_leg_stiffness:
                    return FSM_FIXED_POSE, "cmd_ctrl_fixed_pose"
                # 5) Keep tracked LOCO_MODE / RUN_MODE while cmd_ctrl stays active; untracked
                #    restarts fall through to FSM_TRANSITIONAL (fail-closed) rather than loosening
                #    PASSIVE tolerance into the measured LOCOMODE band ([0.0203, 0.0947] rad).
                if tracked in (FSM_LOCO_MODE, FSM_RUN_MODE):
                    return tracked, "tracked+cmd_ctrl"
                if kp_vals:
                    return FSM_TRANSITIONAL, "cmd_ctrl_active_unknown"

        # Fail closed whenever walk_mode==0 and /body/cmd_ctrl is missing, stale, or incomplete:
        # On omni-87, libcommunication.so leaves walk_mode==0 across all 4 policies, so without
        # fresh /body/cmd_ctrl corroboration we can neither trust an in-memory `tracked` active
        # state nor assume PASSIVE (which could let enter_fixed_pose pulse D at a balancing robot).
        if cmd_ctrl is None or cmd_age is None:
            return FSM_UNKNOWN, "cmd_ctrl_missing"
        if cmd_age > effective_cmd_age_s:
            return FSM_UNKNOWN, "cmd_ctrl_stale"
        return FSM_UNKNOWN, "cmd_ctrl_incomplete"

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

    def is_estop_active(self, max_age_s: float = 0.5) -> tuple[bool | None, dict]:
        # Default 0.5 s matches config.yaml status_stale_s (vendor cmd_vel_timeout=0.5 s;
        # ~9.6x measured live /power/status max dt=52.15 ms on omni-87).
        power, age = self.get_power()
        if power is None or age is None:
            return None, {"available": False, "reason": "no_power_status"}
        estop = power.get("estop")
        if not isinstance(estop, dict) or not isinstance(estop.get("active"), bool):
            return None, {
                "available": False,
                "stale": age > max_age_s,
                "age_s": round(age, 3),
                "reason": "estop_field_missing",
            }
        return estop["active"], {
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
        self._active_lock = threading.Lock()
        self._active_topics: set[str] = set(self._topics.keys())

    _SENSOR_SPECS: tuple[tuple[str, str, str, float, float], ...] = (
        ("joints",       "Omni 21-DOF joint states (legs, waist, arms) + IMU orientation at 10Hz on {topic}", "joints_hz", 10.0, 1.0),
        ("imu",          "Omni torso IMU (quaternion, euler, angular velocity, linear acceleration) at 10Hz on {topic}", "imu_hz", 10.0, 1.0),
        ("posture",      "Omni body posture classification (upright / tilted / fallen) and tilt angle derived from IMU on {topic}", "posture_hz", 5.0, 0.5),
        ("battery",      "Omni main/backup battery voltage, current, BMS SOC (or calibrated 13S voltage SOC fallback for racing packs without BMS), temperature, warnings and estop flag on {topic}", "battery_hz", 2.0, 0.2),
        ("motors",       "Omni 21-motor diagnostics (temperature, current, voltage, error codes, max temperature) on {topic}", "motors_hz", 2.0, 0.2),
        ("power_board",  "Omni power board status: physical/remote estop, bus voltage/current, MOS temperatures and uptime on {topic}", "power_board_hz", 2.0, 0.2),
        ("remote_event", "Omni RC transmitter button/switch/stick events (including AUTO/MANUAL E+F+A and C estop) on {topic}", "remote_hz", 2.0, 0.2),
    )

    def get_tools(self) -> list[dict]:
        tools: list[dict] = [{
            "name": "model",
            "type": "resource",
            "description": "X-humanoid Omni (Omni-Ultra 21-DOF) URDF model for 3D skeleton rendering",
            "inputSchema": {"type": "object", "properties": {}},
        }]
        for name, desc_tpl, _hz_key, _def_hz, _min_hz in self._SENSOR_SPECS:
            topic = self._topics[name]
            tools.append({
                "name": name,
                "type": "sensor",
                "multiInstance": False,
                "description": desc_tpl.format(topic=topic),
                "inputSchema": {"type": "object", "properties": {}},
                "topic_out": [{"topic": topic, "format": self._formats[name]}],
            })
        return tools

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
        self._hub.remove_remote_listener(self._on_remote_update)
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

    def _flatten_remote(self, rc: dict, age: float | None = None, *, stale: bool = False) -> dict:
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
            "stale": bool(stale),
        }

    def _on_remote_update(self, rc: dict) -> None:
        with self._active_lock:
            if "remote_event" not in self._active_topics:
                return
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
        self._publish_json("remote_event", self._flatten_remote(rc, age=0.0, stale=False))

    def build_remote_payload(self) -> dict | None:
        sbus, sbus_age = self._hub.get_sbus()
        if sbus is not None:
            # Once /sbus_data/event has ever been seen, NEVER fall back to /body/status's
            # unpopulated all-zero placeholder when /sbus_data/event goes quiet; keep the
            # real source and report honest age_s + stale=True instead.
            stale = sbus_age is not None and sbus_age >= 5.0
            return self._flatten_remote(sbus, age=sbus_age, stale=stale)
        body, body_age = self._hub.get_body()
        if body is not None and body.get("remote_control"):
            stale = body_age is not None and body_age >= 5.0
            return self._flatten_remote(body["remote_control"], age=body_age, stale=stale)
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
        bms_active = (bms_soc > 0.0) or (bms_ver > 0)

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
            "bus_current_a": bus.get("current"),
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
            "estop_active": estop["active"] if isinstance(estop.get("active"), bool) else None,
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
            "estop_active": estop["active"] if isinstance(estop.get("active"), bool) else None,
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

    def _build_posture_payload(self) -> dict | None:
        posture = self._hub.get_posture()
        return None if posture.get("stale") else posture

    def _builders(self) -> dict[str, Any]:
        return {
            "joints": self.build_joints_payload,
            "imu": self.build_imu_payload,
            "posture": self._build_posture_payload,
            "battery": self.build_battery_payload,
            "motors": self.build_motors_payload,
            "power_board": self.build_power_board_payload,
            "remote_event": self.build_remote_payload,
        }

    def _publish_loop(self) -> None:
        builders = self._builders()
        schedule = [
            (name, 1.0 / max(min_hz, float(self._cfg.get(hz_key, def_hz))), builders[name])
            for name, _desc, hz_key, def_hz, min_hz in self._SENSOR_SPECS
        ]
        last_sent = {name: 0.0 for name, _, _ in schedule}

        while not self._stop_event.is_set():
            now = time.monotonic()
            with self._active_lock:
                active = set(self._active_topics)
            for name, interval, builder in schedule:
                if name not in active:
                    continue
                if now - last_sent[name] >= interval:
                    payload = builder()
                    if payload is not None:
                        self._publish_json(name, payload)
                        last_sent[name] = now
            self._stop_event.wait(0.02)

    def dispatch(self, action: str, args: dict) -> dict | None:
        raw_tool = args.get("_tool_name")
        tool_name = raw_tool or action

        if tool_name == "model" or action == "model":
            if not self._urdf_path.is_file():
                return {"error": f"URDF file missing: {self._urdf_path}"}
            return {"urdf": self._urdf_path.read_text(encoding="utf-8")}

        if action == "start":
            with self._active_lock:
                if raw_tool in self._topics:
                    self._active_topics.add(raw_tool)
                else:
                    self._active_topics.update(self._topics.keys())
            if self._pub_thread is None or not self._pub_thread.is_alive():
                self.start()
            return {"state": "running"}
        if action == "stop":
            with self._active_lock:
                if raw_tool in self._topics:
                    self._active_topics.discard(raw_tool)
                else:
                    self._active_topics.clear()
            return {"state": "idle"}
        if action == "info":
            if not raw_tool or raw_tool not in self._topics:
                return {
                    "error": f"Missing or unknown state topic: {raw_tool!r}",
                    "available_topics": sorted(self._topics.keys()),
                }
            with self._active_lock:
                is_active = raw_tool in self._active_topics
            out: dict[str, Any] = {
                "state": "running" if is_active else "idle",
                "topic_out": [{
                    "topic": self._topics[raw_tool],
                    "format": self._formats[raw_tool],
                }],
                "link": self._hub.stats(),
            }
            if raw_tool == "posture":
                out["latest"] = self._hub.get_posture()
            elif raw_tool == "motors":
                mot = self.build_motors_payload()
                if mot is not None:
                    out["latest"] = {
                        k: mot[k] for k in ("count", "max_temp_c", "max_temp_joint", "fault_count", "fault_summary")
                    }
            elif raw_tool in ("imu", "battery", "power_board", "remote_event"):
                out["latest"] = self._builders()[raw_tool]()
            return out
        return {"error": f"Unknown state action: {action!r}"}


# ── LocoStatePlugin (loco_state + motus.odom/1 state/odom) ───────────────────

class LocoStatePlugin:
    PREFIX = "loco_state"
    DEFAULT_STALE_TIMEOUT_S = 0.5

    def __init__(self, plugin_config: dict, namespace: str, ros2: Any, hub: OmniTelemetryHub):
        self._cfg = dict(plugin_config or {})
        self._namespace = namespace
        self._ros2 = ros2
        self._hub = hub
        self._hz = max(1.0, min(50.0, float(self._cfg.get("hz", 10.0))))
        self._interval = 1.0 / self._hz
        self._stale_timeout_s = float(self._cfg.get("stale_timeout_s", self.DEFAULT_STALE_TIMEOUT_S))
        self._leg_telemetry_stale_s = float(self._cfg.get("leg_telemetry_stale_s", 0.2))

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
        self._active: bool = True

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
        self._active = True
        if self._ros2 is not None and self._node is None:
            from rclpy.node import Node
            from std_msgs.msg import String

            self._node = Node("omni_loco_state_pub", context=self._ros2.ctx_core)
            self._ros2.executor_core.add_node(self._node)
            self._state_pub = self._node.create_publisher(String, self._state_topic, _qos_best_effort(10))
            self._odom_pub = self._node.create_publisher(String, self._odom_topic, _qos_best_effort(10))

        self._hub.add_motion_listener(self._on_motion_sample)

    def stop(self) -> None:
        self._active = False
        self._hub.remove_motion_listener(self._on_motion_sample)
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
        if not self._active:
            return
        now = time.monotonic()
        vx = float(sample["vx"]) if math.isfinite(float(sample.get("vx", 0.0))) else None
        vy = float(sample["vy"]) if math.isfinite(float(sample.get("vy", 0.0))) else None
        wz = float(sample["wz"]) if math.isfinite(float(sample.get("wz", 0.0))) else None
        row: list[float | None] = [vx, vy, None, None, None, wz]

        with self._lock:
            self._burst.append(row)
            # First sample after startup or a telemetry gap publishes immediately and resets _last_pub_mono.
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
        fsm_state, fsm_source = self._hub.resolve_fsm_state(
            max_age_s=self._stale_timeout_s,
            cmd_ctrl_max_age_s=self._leg_telemetry_stale_s,
        )
        balanced = fsm_state == FSM_LOCO_MODE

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
            self._active = True
            return {"state": "running"}
        if action == "stop":
            with self._lock:
                self._active = False
                self._burst.clear()
            return {"state": "idle"}
        if action == "info":
            motion, age = self._hub.get_motion()
            fresh = motion is not None and age is not None and age <= self._stale_timeout_s
            with self._lock:
                active = self._active
                latest = self._latest_state
                pub_count = self._published_count
            return {
                "state": "running" if active else "idle",
                "topic_out": [
                    {"topic": self._state_topic, "format": "data/json"},
                    {"topic": self._odom_topic, "format": "state/odom"},
                ],
                "odom_interface": self._odom_interface,
                "available": active and fresh,
                "age_s": round(age, 3) if age is not None else None,
                "published": pub_count,
                "latest": latest,
            }
        return {"error": f"Unknown loco_state action: {action!r}"}


# ── LidarPlugin (Livox Mid-360s PointCloud2 compact xyz bridge) ──────────────

_POINTFIELD_FLOAT32 = 7  # sensor_msgs/msg/PointField.FLOAT32

# Official Omni Mid-360s mounting extrinsic from omni-87:
#   /home/nvidia/ros2ws/install/humanoid_lidar_slam/share/humanoid_lidar_slam/
#     config/slam_omini_mid360/humanoid_slam.yaml:21-28
# Yaw=180 deg, pitch=+22.5 deg (cos=0.923880, sin=0.382683), upright +Z dome;
# cross-verified against live /livox/imu vs /body/status IMU on omni-87.
# Maps livox_frame -> base_link (REP-103: +x forward, +y left, +z up), det=+1.
_OMNI_LIDAR_TO_BASE_R = (
    (-0.923880, 0.0, -0.382683),
    (0.0, -1.0, 0.0),
    (-0.382683, 0.0, 0.923880),
)

# Agent Core's sensor/pointcloud renderer (`agent-core/web/js/renderers/pointcloud.js:122-126`)
# maps wire (wx, wy, wz) -> Three.js (X_right=+wy, Y_up=-wz, Z_back=-wx) by default
# (legacy inverted G1 Mid-360). Pre-applying diag(1, -1, -1) to base_link yields
# wire = (+x_base, -y_base, -z_base) -> Three.js (-y_base, +z_base, -x_base):
# upright (+Y up), level (0 deg pitch), forward into scene (-Z), left on screen left (-X),
# right-handed (det=+1, zero left-right mirroring).
# Stored as row-vector transpose T = (diag(1, -1, -1) @ _OMNI_LIDAR_TO_BASE_R)^T for `xyz @ T`.
_OMNI_LIDAR_TO_RENDERER_WIRE_T = (
    (-0.923880, 0.0, 0.382683),
    (0.0, 1.0, 0.0),
    (-0.382683, 0.0, -0.923880),
)


def _resolve_xyz_offsets(
    fields: Any,
    point_step: int,
    is_bigendian: bool = False,
) -> tuple[tuple[int, int, int] | None, str | None]:
    """Validate PointCloud2 endianness and extract little-endian float32 x/y/z byte offsets.

    Returns `((ox, oy, oz), None)` when valid, or `(None, reason)` when unsupported.
    When `fields is None`, defaults to `(0, 4, 8)` if `point_step >= 12` (legacy direct callers).
    """
    if is_bigendian:
        return None, "big_endian_unsupported"
    if point_step < 12:
        return None, f"point_step_too_small({point_step})"
    if fields is None:
        return (0, 4, 8), None

    offsets: dict[str, int] = {}
    try:
        for f in fields:
            name = f["name"] if isinstance(f, dict) else getattr(f, "name", "")
            if name not in ("x", "y", "z"):
                continue
            datatype = int(f["datatype"] if isinstance(f, dict) else getattr(f, "datatype", 0))
            count = int(f["count"] if isinstance(f, dict) else getattr(f, "count", 1))
            offset = int(f["offset"] if isinstance(f, dict) else getattr(f, "offset", -1))
            if datatype != _POINTFIELD_FLOAT32:
                return None, f"field_{name}_datatype_{datatype}_not_float32"
            if count < 1:
                return None, f"field_{name}_invalid_count({count})"
            if offset < 0 or offset + 4 > point_step:
                return None, f"field_{name}_offset_{offset}_out_of_bounds(step={point_step})"
            offsets[name] = offset
    except Exception as exc:
        return None, f"invalid_fields({exc})"

    missing = [axis for axis in ("x", "y", "z") if axis not in offsets]
    if missing:
        return None, f"missing_xyz_fields({','.join(missing)})"
    return (offsets["x"], offsets["y"], offsets["z"]), None


def _pack_pointcloud_xyz(
    point_step: int,
    total_points: int,
    raw: Any,
    max_points: int = 3000,
    *,
    fields: Any = None,
    is_bigendian: bool = False,
    transform_T: Any = None,
) -> tuple[int, int, bytes]:
    """Repack little-endian PointCloud2 float32 x/y/z records into compact 12-byte xyz
    records, dropping (0,0,0) padding and non-finite points, uniformly subsampling to
    `max_points`, and optionally applying a 3x3 row-vector rotation `transform_T`.

    Validates `is_bigendian` and `fields` (`x`/`y`/`z` FLOAT32 offsets) rather than blindly
    assuming offsets 0/4/8. Unsupported layouts drop cleanly as `(12, 0, b"")`.

    Livox Mid-360s emits ~20k points x 26B = ~519 KB/frame (~7.6k non-zero points,
    ~91 KB as 12B xyz, exceeding a single 64 KB UDP datagram). Uniform subsampling to
    `max_points=3000` keeps every frame <= 36 KB (single loopback UDP datagram, zero IP
    fragmentation, zero WebSocket backlog) while preserving full 360-deg scan coverage and
    matching `phanthymotus/agent-core/web/js/renderers/pointcloud.js:5,163-167`.
    """
    xyz_offsets, err = _resolve_xyz_offsets(fields, point_step, is_bigendian=is_bigendian)
    if xyz_offsets is None or err is not None:
        return 12, 0, b""
    if total_points <= 0 or len(raw) < point_step:
        return 12, 0, b""
    n = min(total_points, len(raw) // point_step)
    if n <= 0:
        return 12, 0, b""
    try:
        import numpy as np
        arr = np.frombuffer(raw, dtype=np.uint8, count=n * point_step).reshape(n, point_step)
        ox, oy, oz = xyz_offsets
        if (ox, oy, oz) == (0, 4, 8):
            xyz = np.ascontiguousarray(arr[:, :12]).view("<f4").reshape(n, 3)
        else:
            x = np.ascontiguousarray(arr[:, ox:ox + 4]).view("<f4").reshape(n)
            y = np.ascontiguousarray(arr[:, oy:oy + 4]).view("<f4").reshape(n)
            z = np.ascontiguousarray(arr[:, oz:oz + 4]).view("<f4").reshape(n)
            xyz = np.column_stack((x, y, z))
        mask = (
            np.isfinite(xyz).all(axis=1)
            & ((xyz[:, 0] != 0.0) | (xyz[:, 1] != 0.0) | (xyz[:, 2] != 0.0))
        )
        valid = xyz[mask]
        if max_points > 0 and valid.shape[0] > max_points:
            idx = np.linspace(0, valid.shape[0] - 1, max_points, dtype=np.intp)
            valid = valid[idx]
        if transform_T is not None and valid.shape[0] > 0:
            t_mat = np.asarray(transform_T, dtype=np.float32)
            valid = np.ascontiguousarray(valid @ t_mat, dtype="<f4")
        else:
            valid = np.ascontiguousarray(valid, dtype="<f4")
        return 12, int(valid.shape[0]), valid.tobytes()
    except Exception:
        # Drop malformed frame rather than emitting a non-12B layout that violates sensor/pointcloud.
        return 12, 0, b""


class LidarPlugin:
    """Livox Mid-360 bridge publishing `sensor/pointcloud` (`[u32 point_step=12][u32 N][f32 x,y,z * N]`,
    matching `agent-core/web/js/renderers/pointcloud.js:5,163-167`)."""

    PREFIX = "lidar"

    def __init__(self, plugin_config: dict, namespace: str, ros2: Any):
        self._cfg = dict(plugin_config or {})
        self._namespace = namespace
        self._ros2 = ros2
        self._input_topics = list(self._cfg.get("input_topics") or ["/lidar_points", "/livox/lidar"])
        self._hz = max(1.0, min(20.0, float(self._cfg.get("hz", 10.0))))
        # Livox Mid-360s emits at ~10 Hz (observed 89-101 ms inter-frame jitter on omni-87);
        # apply a 0.85x jitter margin so slightly early frames (~90-99.9 ms) are never
        # dropped while still capping frame rate when hz is configured below sensor rate.
        self._min_interval = (0.85 / self._hz) if self._hz < 20.0 else 0.0
        self._max_points = max(256, min(40000, int(self._cfg.get("max_points", 3000))))
        self._normalize_orientation = bool(self._cfg.get("normalize_orientation", True))
        self._transform_T = _OMNI_LIDAR_TO_RENDERER_WIRE_T if self._normalize_orientation else None
        self._cloud_topic = f"/{namespace}/lidar/cloud"

        self._sub_node = None
        self._pub_node = None
        self._pub = None
        self._subs: list[Any] = []
        # Single-slot latest-only latch (0-1 frame max backlog; newer cloud overwrites unread one)
        self._slot_cond = threading.Condition()
        self._pending_item: tuple | None = None
        self._stop_event = threading.Event()
        self._worker: threading.Thread | None = None

        self._last_rx_mono: float = 0.0
        self._last_pub_mono: float = 0.0
        self._rx_count: int = 0
        self._pub_count: int = 0
        self._drop_count: int = 0
        self._active_source: str | None = None
        self._active: bool = True
        self._last_layout_warn: str | None = None

    def get_tool(self) -> dict:
        return {
            "name": "lidar_cloud",
            "type": "sensor",
            "multiInstance": False,
            "description": (
                f"Livox Mid-360s 3D point cloud at up to {self._hz:g}Hz "
                "(upright/level base-aligned for sensor/pointcloud renderer, "
                f"uniformly capped at {self._max_points} pts, compact "
                "[uint32 point_step=12][uint32 total_points][float32 x,y,z x N]) "
                f"on {self._cloud_topic}"
            ),
            "inputSchema": {"type": "object", "properties": {}},
            "topic_out": [{"topic": self._cloud_topic, "format": "sensor/pointcloud"}],
        }

    def start(self) -> None:
        self._active = True
        if self._ros2 is None or self._pub_node is not None:
            return
        from rclpy.node import Node
        from sensor_msgs.msg import PointCloud2
        from std_msgs.msg import UInt8MultiArray

        # depth=1 BEST_EFFORT on both sides prevents stale DDS backlog (matches unitree/as2w/lidar.py)
        self._pub_node = Node("omni_lidar_pub", context=self._ros2.ctx_core)
        self._ros2.executor_core.add_node(self._pub_node)
        self._pub = self._pub_node.create_publisher(UInt8MultiArray, self._cloud_topic, _qos_best_effort(1))

        self._sub_node = Node("omni_lidar_sub", context=self._ros2.ctx_robot)
        self._ros2.executor_robot.add_node(self._sub_node)
        for topic in self._input_topics:
            self._subs.append(
                self._sub_node.create_subscription(
                    PointCloud2,
                    topic,
                    lambda msg, t=topic: self._on_cloud(msg, t),
                    _qos_best_effort(1),
                )
            )
        self._stop_event.clear()
        self._worker = threading.Thread(target=self._worker_loop, daemon=True, name="omni_lidar_worker")
        self._worker.start()

    def stop(self) -> None:
        self._active = False
        self._stop_event.set()
        with self._slot_cond:
            self._pending_item = None
            self._slot_cond.notify_all()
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
        if not self._active:
            return
        if self._min_interval > 0.0 and (now - self._last_pub_mono) < self._min_interval:
            return
        self._last_pub_mono = now
        point_step = int(msg.point_step)
        total_points = int(msg.width) * int(msg.height)
        is_bigendian = bool(getattr(msg, "is_bigendian", False))
        raw_fields = getattr(msg, "fields", None)
        fields_spec = (
            tuple(
                {
                    "name": getattr(f, "name", f.get("name", "") if isinstance(f, dict) else ""),
                    "offset": int(getattr(f, "offset", f.get("offset", -1) if isinstance(f, dict) else -1)),
                    "datatype": int(getattr(f, "datatype", f.get("datatype", 0) if isinstance(f, dict) else 0)),
                    "count": int(getattr(f, "count", f.get("count", 1) if isinstance(f, dict) else 1)),
                }
                for f in raw_fields
            )
            if raw_fields is not None
            else None
        )
        xyz_offsets, layout_err = _resolve_xyz_offsets(fields_spec, point_step, is_bigendian=is_bigendian)
        if xyz_offsets is None or layout_err is not None:
            self._drop_count += 1
            warn_key = f"{source_topic}:{layout_err}"
            if warn_key != self._last_layout_warn:
                print(
                    f"[lidar] dropping unsupported PointCloud2 layout from {source_topic}: {layout_err}",
                    flush=True,
                )
                self._last_layout_warn = warn_key
            return
        if self._last_layout_warn is not None:
            print(f"[lidar] PointCloud2 layout recovered on {source_topic}", flush=True)
            self._last_layout_warn = None
        # Pass rclpy's array('B') / bytes buffer directly to avoid a 520 KB copy on the DDS callback thread.
        data = msg.data
        raw = data if isinstance(data, (bytes, bytearray, memoryview, _array.array)) else bytes(data)
        item = (point_step, total_points, raw, fields_spec, is_bigendian)
        with self._slot_cond:
            if self._pending_item is not None:
                self._drop_count += 1
            self._pending_item = item
            self._slot_cond.notify()

    def _worker_loop(self) -> None:
        from std_msgs.msg import UInt8MultiArray
        last_err: str | None = None
        while not self._stop_event.is_set():
            with self._slot_cond:
                while self._pending_item is None and not self._stop_event.is_set():
                    self._slot_cond.wait(timeout=0.5)
                if self._stop_event.is_set():
                    break
                item = self._pending_item
                self._pending_item = None
            if item is None or not self._active:
                continue
            try:
                point_step, total_points, raw, fields_spec, is_bigendian = item
                out_step, out_points, payload = _pack_pointcloud_xyz(
                    point_step,
                    total_points,
                    raw,
                    max_points=self._max_points,
                    fields=fields_spec,
                    is_bigendian=is_bigendian,
                    transform_T=self._transform_T,
                )
                arr = _array.array("B", struct.pack("<II", out_step, out_points))
                arr.frombytes(payload)
                ros_msg = UInt8MultiArray()
                ros_msg.data = arr
                pub = self._pub
                if pub is not None:
                    pub.publish(ros_msg)
                    self._pub_count += 1
                    if last_err is not None:
                        print("[lidar] publish recovered", flush=True)
                        last_err = None
            except Exception as exc:
                if not self._stop_event.is_set():
                    err_str = str(exc)
                    if err_str != last_err:
                        print(f"[lidar] publish error: {err_str}", flush=True)
                        last_err = err_str

    def dispatch(self, action: str, args: dict) -> dict | None:
        if action == "start":
            self._active = True
            return {"state": "running"}
        if action == "stop":
            self._active = False
            with self._slot_cond:
                self._pending_item = None
            return {"state": "idle"}
        if action == "info":
            now = time.monotonic()
            age = round(now - self._last_rx_mono, 3) if self._rx_count else None
            return {
                "state": "running" if self._active else "idle",
                "topic_out": [{"topic": self._cloud_topic, "format": "sensor/pointcloud"}],
                "input_topics": self._input_topics,
                "active_source": self._active_source,
                "hz": self._hz,
                "max_points": self._max_points,
                "normalize_orientation": self._normalize_orientation,
                "received": self._rx_count,
                "published": self._pub_count,
                "dropped": self._drop_count,
                "age_s": age,
                "available": self._active and age is not None and age < 2.0,
            }
        return {"error": f"Unknown lidar_cloud action: {action!r}"}
