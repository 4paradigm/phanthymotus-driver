#!/usr/bin/env python3
"""
drivers/noetix/bumi/device.py — Noetix Bumi-EDU 设备插件实现。

插件列表：
  - StatePlugin: joints (21-DOF skeleton), imu, battery, model (URDF resource)
  - VisionCapturePlugin: persistent RGB photos and videos
  - LocoPlugin: locomotion, stand-up/prone storage, semantic actions and action recording
  - MicPlugin: 8ch mic capture → mono PCM 16kHz
  - SpeakerPlugin: audio playback via MediaController
  - CameraPlugin: Realsense D435i color + depth
  - MotionStatePlugin: combined whole-body motion state
"""

from __future__ import annotations

import json
import math
import os
import struct
import shutil
import ssl
import urllib.request
import subprocess
import threading
import time
import uuid
from pathlib import Path
from datetime import datetime
from typing import Any

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy, DurabilityPolicy
from std_msgs.msg import String
from audio_msgs.msg import AudioChunk
from sensor_msgs.msg import CompressedImage, Image as SensorImage


_LOW_LAT_QOS = QoSProfile(
    reliability=ReliabilityPolicy.BEST_EFFORT,
    history=HistoryPolicy.KEEP_LAST,
    depth=200,
    durability=DurabilityPolicy.VOLATILE,
)

# The ROS audio contract is a mono, little-endian PCM16 stream at 16 kHz.
# ``pcm_16k_16bit_mono`` is kept as a compatibility alias because the Bumi
# mic subprocess used that value before the common driver contract was
# standardized on ``audio/pcm-16k``.
_AUDIO_PCM_FORMATS = frozenset(("audio/pcm-16k", "pcm_16k_16bit_mono"))
_AUDIO_SAMPLE_RATE = 16000
_AUDIO_S16_LE_FORMAT = 2
_AUDIO_PLAYBACK_CHANNELS = 2
_AUDIO_CONFIG_INTERVAL_S = 0.5
# The Bumi audio agent publishes EXIT/CMD_RESET for roughly 10–11 seconds
# after MediaController.restart() on the tested hardware.  Keep the wait
# longer than that transition and poll the same MediaController instance;
# creating another SDK instance is neither necessary nor safe for a live card.
_AUDIO_AGENT_RESET_TIMEOUT_S = 20.0
_AUDIO_AGENT_POLL_INTERVAL_S = 0.1
# Playback works in any of these states — verified on hardware: a full TTS
# utterance played while the vendor voice agent sat at SLEEPED/CMD_SLEEPED.
# Only ERROR_SLEEPED means the audio agent itself is down.
_AUDIO_RESET_RECOVERED_STATUSES = frozenset(("READY", "SLEEPED"))

# ── Joint Mapping ─────────────────────────────────────────────────────────────
# SDK motor_id order → URDF joint names (must match URDF exactly for skeleton renderer)

_BUMI_JOINT_NAMES = [
    # 0-3: left arm
    'l_arm_pitch_joint', 'l_arm_roll_joint', 'l_arm_yaw_joint', 'l_elbow_pitch_joint',
    # 4-9: left leg
    'l_leg_pitch_joint', 'l_leg_roll_joint', 'l_leg_yaw_joint',
    'l_knee_pitch_joint', 'l_ankle_pitch_joint', 'l_ankle_roll_joint',
    # 10-13: right arm
    'r_arm_pitch_joint', 'r_arm_roll_joint', 'r_arm_yaw_joint', 'r_elbow_pitch_joint',
    # 14-19: right leg
    'r_leg_pitch_joint', 'r_leg_roll_joint', 'r_leg_yaw_joint',
    'r_knee_pitch_joint', 'r_ankle_pitch_joint', 'r_ankle_roll_joint',
    # 20: waist
    'waist_yaw_joint',
]

# ── ControlCmd Mapping ────────────────────────────────────────────────────────
# Lazy-loaded from highcontrol_py.ControlCmd enum at runtime

_POSTURE_ACTIONS = {
    "stand_up": ("FALLTOSTAND", {27}),
    "lie_prone": ("STANDTOFALL", {28, 30}),
}

_PRESET_ACTIONS = {
    "wave": ("SWING", {8}),
    "handshake": ("SHAKE", {9}),
    "cheer": ("CHEER", {10}),
    "dance_1": ("DANCE", {5}),
    "dance_2": ("DANCE1", {31}),
    "dance_3": ("DANCE2", {32}),
    "wipe_tears": ("TEAR", {33}),
    "reset": ("WALK", {2}),
}

_TEACHING_ACTIONS = {
    "start_recording": ("STARTTEACH", {11}),
    # ENDTEACH is deprecated. SAVETEACH finishes the recording and saves it.
    "finish_and_save_recording": ("SAVETEACH", {12, 14, 29}),
    "play_recording": ("PLAYTEACH", {23}),
    "stop_playback": ("WALK", {2}),
}

_SEMANTIC_ACTION_WORKMODES = {5, 8, 9, 10, 31, 32, 33}

_ControlCmd = None  # Lazy-loaded enum module


def _get_control_cmd(name: str):
    """Get ControlCmd enum value by name."""
    global _ControlCmd
    if _ControlCmd is None:
        from highcontrol_py import ControlCmd
        _ControlCmd = ControlCmd
    return getattr(_ControlCmd, name)


def _get_default_cmd():
    """Get DEFAULT command."""
    return _get_control_cmd("DEFAULT")


# Gait selected by loco.walking_mode: (SDK edge command, resulting workmode).
# The same two commands the vendor App sends ("walk" / "run").
_WALKING_MODELS = {"lower_body": ("WALK", 2), "whole_body": ("RUN", 3)}
_WALKING_WORKMODES = {2, 3}
# A gait switch waits for the legs to settle after the last move: every joint
# below this speed for this long, or the switch is refused without an edge.
_GAIT_SWITCH_STILL_RAD_S = 0.5
_GAIT_SWITCH_STILL_S = 0.3
_GAIT_SWITCH_SETTLE_TIMEOUT_S = 3.0


def _velocity_cmd(workmode):
    """Command field for a velocity frame in the given walking workmode.

    Whole-body walking takes its velocity on RUN frames, lower-body on DEFAULT.
    RUN is also the edge that enters whole-body walking, so callers pass a
    workmode they have just read as 3, and zero/brake frames stay on DEFAULT.
    """
    return _get_control_cmd("RUN") if workmode == 3 else _get_default_cmd()


_WORKMODE_NAMES = {
    0: "enabled", 1: "ready", 2: "walking", 3: "whole_body_walking", 5: "dance",
    8: "greet", 9: "shake", 10: "cheer", 11: "start_teach",
    12: "end_teach", 14: "save_teach_1", 23: "play_teach",
    26: "protection", 27: "fall_to_stand", 28: "stand_to_fall",
    29: "save_teach_2", 30: "disabled", 31: "dance1", 32: "dance2", 33: "tear",
}

# ── loco_relative_move: angle math and rotate control law ──────────────────────

_ROTATE_TOL_DEG = 2.0
_ROTATE_WZ_STILL_RAD_S = 0.1
_ROTATE_SETTLE_TICKS = 8
_ROTATE_VYAW_FULL = 0.8                # cruise 满速（|err| > _ROTATE_CRUISE_EXIT_DEG）
_ROTATE_CRUISE_EXIT_DEG = 20.0
_ROTATE_PULSE_VYAW = 0.50              # creep 点动幅值（高于 0.4 stiction 死区）
_ROTATE_PULSE_THRESHOLD_DEG = 2.0     # must equal the ±2 tolerance or a 2.0-2.2 dead zone times out
_ROTATE_FINE_ENTRY_DEG = 3.0           # below this, creep pulses take over
_ROTATE_VYAW_FINE_MIN = 0.45           # fine-band floor, above the ~0.4 deadband
_ROTATE_FINE_KP_PER_DEG = 0.04         # fine-band |err|*kp, capped at full speed
_ROTATE_PULSE_S_PER_DEG = 0.025
_ROTATE_PULSE_MIN_S = 0.12
_ROTATE_PULSE_MAX_S = 0.30
_ROTATE_STARTUP_TIMEOUT_S = 0.50
_ROTATE_OBSERVE_S = 0.30
_ROTATE_OBSERVE_SPREAD_DEG = 0.5
_ROTATE_MIN_PROGRESS_DEG = 0.1
_ROTATE_NO_PROGRESS_LIMIT = 3
_ROTATE_CRUISE_PROGRESS_DEG = 1.0
_ROTATE_CRUISE_PROGRESS_TIMEOUT_S = 2.0
_ROTATE_VYAW_SIGN = 1.0
_ROTATE_ANGLE_LIMIT_DEG = 360.0


def _wrap180(deg: float) -> float:
    """Normalize an angle in degrees to [-180, 180)."""
    return ((deg + 180) % 360) - 180


def _yaw_deg_from_quat(ori) -> float:
    """Yaw in degrees from an SDK-order [x, y, z, w] quaternion, in (-180, 180]."""
    x, y, z, w = ori
    norm = math.hypot(x, y, z, w)
    if not math.isfinite(norm) or norm == 0:
        raise ValueError("IMU quaternion must be finite and nonzero")
    x, y, z, w = x / norm, y / norm, z / norm, w / norm
    return math.degrees(math.atan2(2.0 * (w * z + x * y),
                                   1.0 - 2.0 * (y * y + z * z)))


def _pulse_duration_s(err_deg: float, measured_rate: float | None = None) -> float:
    """Use the last settled pulse response, with margin against overshoot."""
    duration = (0.7 * abs(err_deg) / measured_rate if measured_rate is not None
                else _ROTATE_PULSE_S_PER_DEG * abs(err_deg))
    return min(_ROTATE_PULSE_MAX_S, max(_ROTATE_PULSE_MIN_S, duration))


def _fine_vyaw(err_deg: float) -> float:
    """Closed-loop deceleration band speed: |err|*kp, floored above stiction.

    Runs continuously between cruise exit and the creep band so the robot
    decelerates smoothly instead of stick-slip crawling the whole final
    stretch — the crawl's stop-start pulses are what reads as end-phase
    jitter on the robot.
    """
    speed = max(_ROTATE_VYAW_FINE_MIN, abs(err_deg) * _ROTATE_FINE_KP_PER_DEG)
    return math.copysign(min(_ROTATE_VYAW_FULL, speed), err_deg)


def _rotate_timeout_s(angle_deg: float) -> float:
    """Whole-request rotate budget: 10 s + 1 s per 5°, capped at 75 s."""
    return min(75.0, 10.0 + abs(angle_deg) / 5.0)


# ── StatePlugin (sensor, multi-tool) ─────────────────────────────────────────

class _BumiStateNode(Node):
    """Polls Noetix SDK HighController for state data and republishes to ROS2."""

    _JOINTS_INTERVAL = 0.1     # 10 Hz
    _IMU_INTERVAL    = 0.05    # 20 Hz
    _BMS_INTERVAL    = 1.0     # 1 Hz

    def __init__(self, namespace: str, high_ctrl):
        super().__init__("bumi_state")
        self._high_ctrl = high_ctrl
        self._imu_topic     = f"/{namespace}/state/imu"
        self._battery_topic = f"/{namespace}/state/battery"
        self._joints_topic  = f"/{namespace}/state/joints"

        self._imu_pub     = self.create_publisher(String, self._imu_topic,     _LOW_LAT_QOS)
        self._battery_pub = self.create_publisher(String, self._battery_topic, _LOW_LAT_QOS)
        self._joints_pub  = self.create_publisher(String, self._joints_topic,  _LOW_LAT_QOS)

        self._running = False
        self._thread: threading.Thread | None = None

    def start_polling(self):
        self._running = True
        self._thread = threading.Thread(target=self._poll_loop, daemon=True, name="bumi_state_poll")
        self._thread.start()

    def stop_polling(self):
        self._running = False

    def _poll_loop(self):
        last_joints_time = 0.0
        last_imu_time = 0.0
        last_bms_time = 0.0

        while self._running:
            try:
                now = time.monotonic()

                # IMU: 20 Hz
                if now - last_imu_time >= self._IMU_INTERVAL:
                    last_imu_time = now
                    imu = self._high_ctrl.get_imu_data()
                    # Timestamp the reading, not the consumer callback: the
                    # visual card uses this to reject delayed/replayed samples.
                    imu_data = {
                        "stamp_ns":     int(self.get_clock().now().nanoseconds),
                        # The SDK exposes no hardware capture timestamp; this
                        # is read-completion time, treated conservatively by
                        # the visual card's 500 ms freshness window.
                        "timestamp_source": "read_completion",
                        "quaternion":    [imu.ori[i] for i in range(4)],
                        "angular_vel":   [imu.angular_vel[i] for i in range(3)],
                        "linear_acc":    [imu.linear_acc[i] for i in range(3)],
                    }
                    msg = String()
                    msg.data = json.dumps(imu_data)
                    self._imu_pub.publish(msg)

                # Joints: 10 Hz
                if now - last_joints_time >= self._JOINTS_INTERVAL:
                    last_joints_time = now
                    joint_state = self._high_ctrl.get_joint_state()
                    joints = []
                    for i in range(21):
                        js = joint_state[i]
                        joints.append({
                            "idx": i,
                            "name": _BUMI_JOINT_NAMES[i],
                            "q": round(float(js.pos), 4),
                            "dq": round(float(js.vel), 4),
                            "tau": round(float(js.tau), 3),
                            "temp": int(js.temperature),
                        })
                    imu = self._high_ctrl.get_imu_data()
                    workmode = self._high_ctrl.get_mode()
                    joints_data = {
                        "joints": joints,
                        "imu_quat": [float(imu.ori[3]), float(imu.ori[0]), float(imu.ori[1]), float(imu.ori[2])],  # SDK [x,y,z,w] → renderer [w,x,y,z]
                        "workmode": workmode,
                    }
                    joints_out = String()
                    joints_out.data = json.dumps(joints_data)
                    self._joints_pub.publish(joints_out)

                # Battery: 1 Hz
                if now - last_bms_time >= self._BMS_INTERVAL:
                    last_bms_time = now
                    bms = self._high_ctrl.get_robot_bms_data()
                    bms_data = {
                        "soc": int(bms.battery_soc),
                        "soh": int(bms.battery_soh),
                        "temperature": int(bms.battery_temp),
                        "alarm": int(bms.battery_alarm),
                    }
                    msg = String()
                    msg.data = json.dumps(bms_data)
                    self._battery_pub.publish(msg)

                time.sleep(0.02)  # 50 Hz poll loop
            except Exception as e:
                self.get_logger().warn(f"State poll error: {e}")
                time.sleep(0.5)



class StatePlugin:
    PREFIX = "state"

    def __init__(self, plugin_config: dict, namespace: str, executor, high_ctrl):
        self._namespace = namespace
        self._high_ctrl = high_ctrl
        self._node = _BumiStateNode(namespace, high_ctrl)
        executor.add_node(self._node)

    def get_tools(self) -> list:
        ns = self._namespace
        return [
            {
                "name": "imu",
                "type": "sensor",
                "multiInstance": False,
                "description": f"Bumi IMU — quaternion, angular velocity, linear acceleration. Publishes at 20Hz to /{ns}/state/imu",
                "inputSchema": {"type": "object", "properties": {}},
                "topic_out": [{"topic": f"/{ns}/state/imu", "format": "data/json"}],
            },
            {
                "name": "battery",
                "type": "sensor",
                "multiInstance": False,
                "description": f"Bumi battery — SOC%, SOH%, temperature, alarm. Publishes at 1Hz to /{ns}/state/battery",
                "inputSchema": {"type": "object", "properties": {}},
                "topic_out": [{"topic": f"/{ns}/state/battery", "format": "data/json"}],
            },
            {
                "name": "joints",
                "type": "sensor",
                "multiInstance": False,
                "description": f"Bumi joint states — 21 DOF with position(q rad), velocity(dq), torque(tau), temperature. Publishes at 10Hz to /{ns}/state/joints",
                "inputSchema": {"type": "object", "properties": {}},
                "topic_out": [{"topic": f"/{ns}/state/joints", "format": "sensor/skeleton"}],
            },
            {
                "name": "model",
                "type": "resource",
                "multiInstance": False,
                "description": "Bumi URDF model for 3D skeleton visualization — 21-DOF kinematic chain",
                "inputSchema": {"type": "object", "properties": {}},
            },
        ]

    def start(self) -> None:
        self._node.start_polling()

    def stop(self) -> None:
        self._node.stop_polling()

    def dispatch(self, action: str, args: dict) -> dict | None:
        if action == "start":
            return {"state": "running"}
        if action == "stop":
            return {"state": "idle"}
        if action == "info":
            return {"state": "running"}
        if action == "model":
            urdf_path = Path(__file__).parent / "resource" / "bumi_model.urdf"
            if urdf_path.exists():
                return {"urdf": urdf_path.read_text()}
            return {"error": "URDF model file not found"}
        return None


# ── LocoPlugin (actuator, multi-tool) ────────────────────────────────────────

class LocoPlugin:
    PREFIX = "loco"

    def __init__(self, plugin_config: dict, namespace: str, executor, high_ctrl):
        self._high_ctrl = high_ctrl
        self._namespace = namespace
        self._lock = threading.Lock()
        self._last_cmd_time: float = 0.0
        self._move_thread: threading.Thread | None = None
        self._move_stop_event = threading.Event()
        # loco_relative_move rotate bookkeeping, read by _rotate_status.
        self._rotate_lock = threading.Lock()
        self._rotate_stop_event = threading.Event()
        self._rotate_state: dict = {"state": "idle", "last_result": None}
        self._body_action: str | None = None
        # ACP async completion for rotate: worker thread + the single active
        # action whose terminal callback fires exactly once.
        self._rotate_worker: threading.Thread | None = None
        self._active_action_id: str | None = None
        self._destination_action = "rotate"
        # Card configuration, like the other cards: the slip factors are
        # operator-settable through the config action (configSchema below) and
        # apply to every following move until changed again.
        from leg_odometry import LEG_SLIP_SCALE
        self._slip_scales = dict(LEG_SLIP_SCALE)
        for direction in self._slip_scales:
            raw = plugin_config.get(f'slip_{direction}')
            if raw is not None:
                try:
                    self._slip_scales[direction] = float(raw)
                except (TypeError, ValueError):
                    pass

        # Set by LocoServoPlugin at construction. `loco` is built first, so the
        # link cannot be a constructor argument in this direction.
        self._servo = None

    def attach_servo(self, servo) -> None:
        """Let the streaming chassis card be paused before we drive it ourselves."""
        self._servo = servo

    def _distance_full_scale(self):
        """Measured normalised-command-to-m/s calibration from the servo card.

        The pure-IMU distance worker uses it for an independent travel bound;
        without the servo card it falls back to the module's documented values.
        """
        getter = getattr(self._servo, 'distance_full_scale', None)
        return getter() if getter is not None else None

    def is_moving(self) -> bool:
        """Whether a move thread or reserved destination turn owns the chassis.

        A fact only this plugin knows, and `loco_servo` has to ask it before it
        starts writing to the same `HighController` — two threads publishing at
        different rates into one SDK reads on the robot as a stutter and in the
        logs as nothing at all.
        """
        thread = self._move_thread
        return bool((thread is not None and thread.is_alive())
                    or self._rotate_state["state"] == "running" or self._body_action)

    def publish_velocity(self, x: float, y: float, z: float) -> None:
        """One normalised velocity command, through this plugin's rate limiter.

        `loco_servo` routes through here rather than holding `high_ctrl` itself
        so that both cards share one lock and one >=2 ms spacing. Two writers
        with separate limiters can interleave inside a single publish, and the
        SDK has no way to tell us that happened.
        """
        self._publish_cmd(x, y, z, _get_default_cmd(), 0)

    def _preempt_servo(self, reason: str) -> bool:
        """An explicit action outranks a streaming policy.

        This direction is not negotiable: a person or the LLM saying "stop" or
        "dance" must win over a policy that is mid-plan, and the reverse would
        mean a policy could override a human instruction 100 ms after it was
        given.

        Called from **every** action on this plugin that moves the robot, not
        just `loco.move`. The posture, preset and teaching actions all change
        `workmode` out from under a running stream, and a stream that keeps
        publishing velocities into a robot that is being told to lie down is the
        one combination none of the individual cards can see.
        """
        if self._servo is None:
            return False
        return bool(self._servo.pause_for_explicit_command(reason))

    def _set_servo_velocity_owner(self, owned: bool) -> None:
        """Transfer the shared velocity publisher after/before loco.move."""
        if self._servo is not None:
            self._servo.set_explicit_velocity_owner(owned)

    def get_tools(self) -> list:
        return [
            self._loco_tool(),
            self._loco_relative_move_tool(),
            self._stand_up_lie_prone_tool(),
            self._semantic_action_tool(),
            self._action_recording_tool(),
        ]

    def _loco_tool(self) -> dict:
        return {
            "name": "loco",
            "type": "actuator",
            "multiInstance": False,
            "description": "Bumi locomotion — move with velocity commands or stop.",
            "inputSchema": {
                "type": "object",
                "properties": {
                    "action": {
                        "type": "string",
                        "enum": ["move", "stop_move", "walking_mode"],
                    },
                    "walking_model": {
                        "type": "string", "enum": list(_WALKING_MODELS),
                        "description": "lower_body=仅腿部行走（workmode 2）；whole_body=全身行走（workmode 3）",
                    },
                    "vx": {
                        "type": "number",
                        "description": "Forward velocity [-1, 1] (>0 forward). "
                                       "Single-axis start reference is 0.45 in lower_body "
                                       "and 0.9 in whole_body (0.8 starts intermittently).",
                        "minimum": -1, "maximum": 1,
                    },
                    "vy": {
                        "type": "number",
                        "description": "Lateral velocity [-1, 1] (>0 left). "
                                       "Single-axis start reference is 0.6 in lower_body "
                                       "and 0.6 in whole_body (1 s whole_body trial).",
                        "minimum": -1, "maximum": 1,
                    },
                    "vyaw": {
                        "type": "number",
                        "description": "Turning velocity [-1, 1] (>0 left turn)",
                        "minimum": -1, "maximum": 1,
                    },
                    "duration": {
                        "type": "number",
                        "description": "Duration in seconds (0 = continuous until stop_move)",
                        "minimum": 0,
                    },
                },
                "required": ["action"],
                "x-action-params": {
                    "move": {
                        "params": ["vx", "vy", "vyaw", "duration"],
                        "description": "Move with specified velocities in either walking mode. Whole-body walking needs vx >= 0.9 to start stepping.",
                    },
                    "walking_mode": {
                        "params": ["walking_model"],
                        "description": "切换仅腿部/全身行走。只在两种行走模式之间切换；会先停止移动并等腿部静止（3 秒内不静止则不切换），确认周围无人无障碍。",
                    },
                    "stop_move": {
                        "params": [],
                        "description": "Stop all movement immediately.",
                    },
                },
            },
            "topic_out": [],
        }

    def _loco_relative_move_tool(self) -> dict:
        return {
            "name": "loco_relative_move", "type": "actuator", "multiInstance": False,
            "description": "Bumi 目标运动：按 x/y 目标点前进+转弯走过去，或按 IMU 航向原地旋转指定角度。目标移动前须保持机器人静止以标定；位置估计存在打滑与漂移，实际精度未经验证。旋转容差 ±2°。须已处于行走模式，地面平坦防滑，运动区域无人无障碍。",
            "inputSchema": {
                "type": "object",
                "properties": {
                    "action": {"type": "string", "enum": ["rotate", "move", "stop_move", "status"]},
                    "x_m": {"type": "number", "minimum": -3, "maximum": 3,
                            "description": "move 动作：目标点在启动时机身系的前后坐标（米，正=前）。"},
                    "y_m": {"type": "number", "minimum": -3, "maximum": 3,
                            "description": "move 动作：目标点在启动时机身系的左右坐标（米，正=左）。"},
                    "angle_deg": {"type": "number", "minimum": -360, "maximum": 360,
                                  "description": "原地转角（度）。正=左转（逆时针），负=右转。"},
                },
                "required": ["action"],
                "x-action-params": {
                    "rotate": {"params": ["angle_deg"], "description": "原地转过 angle_deg 度后自动刹停（闭环）。"},
                    "move": {"params": ["x_m", "y_m"],
                               "description": "走到启动机身系下的目标点 (x,y)：朝向目标先转/边走边转，只前进不横移；到达位置容差后停车。距离 0.1–3 m。"},
                    "stop_move": {"params": [], "description": "立即停止当前目标移动或旋转并刹停。"},
                    "status": {"params": [], "description": "查询当前目标动作、距离反馈来源及估计位移或转角结果。"},
                },
                "x-hooks": {"on_interrupt_motion": {"action": "stop_move"}},
                # Both actions retain the existing asynchronous ACP contract.
                "x-completion": {"actions": ["rotate", "move"], "timeout": 120},
            },
            "configSchema": {
                "type": "object",
                "properties": {
                    "slip_forward": {"type": "number", "default": 1.7, "minimum": 1.0,
                                     "maximum": 10.0,
                                     "description": "target 走段的实测打滑系数（默认 1.7）。改后对之后所有 target 移动生效。"},
                },
            },
            "topic_out": [],
        }

    def _stand_up_lie_prone_tool(self) -> dict:
        return {
            "name": "stand_up_lie_prone",
            "type": "actuator",
            "multiInstance": False,
            "description": "让 Bumi 从仰面平躺自主起身，或从正常站立姿态趴下收纳。卡片会自动完成内部使能/准备/行走模式切换；SDK 无法确认真实姿态，用户必须按 action 描述摆放机器人。错误姿态可能触发保护模式。",
            "inputSchema": {
                "type": "object",
                "properties": {
                    "action": {
                        "type": "string",
                        "enum": list(_POSTURE_ACTIONS),
                        "description": "stand_up=自主起身：仅限机器人面朝上平躺、四肢自然放置、双腿伸直、脚底无异物，并在平坦防滑地面留出至少 3m×3m 无人无障碍空间；lie_prone=趴下收纳：仅限机器人已稳定站立，并在平坦防滑地面留出至少 3m×3m 无人无障碍空间。",
                    },
                },
                "required": ["action"],
                "x-action-params": {
                    "stand_up": {
                        "params": [],
                        "description": "仅从 disabled/enabled 状态自主起身。调用前必须由用户确认机器人仰面平躺且周围 3m×3m 安全；站立、准备、行走或动作状态下会拒绝执行。",
                    },
                    "lie_prone": {
                        "params": [],
                        "description": "仅从 walking 状态趴下收纳。调用前必须由用户确认机器人稳定站立且周围 3m×3m 安全；其他工作模式不会发送动作命令。",
                    },
                },
            },
            "topic_out": [],
        }

    def _semantic_action_tool(self) -> dict:
        return {
            "name": "semantic_action", "type": "actuator", "multiInstance": False,
            "description": "执行 Bumi 出厂预设的挥手、握手、欢呼、三种舞蹈和擦眼泪动作。卡片会自动进入动作所需的行走模式。执行前必须确认机器人已正常站立、双脚着地，地面平坦防滑且周围无人和障碍物；舞蹈建议至少留出 3m×3m 空间。",
            "inputSchema": {
                "type": "object",
                "properties": {
                    "action": {
                        "type": "string", "enum": list(_PRESET_ACTIONS),
                        "description": "wave=挥手；handshake=握手；cheer=欢呼；dance_1/dance_2/dance_3=三种出厂舞蹈；wipe_tears=擦眼泪；reset=终止/退出当前语义动作并返回 walking 模式。",
                    },
                },
                "required": ["action"],
                "x-action-params": {
                    name: {"params": [], "description": description}
                    for name, description in {
                        "wave": "挥手。确认机器人稳定站立，手臂摆动范围内无人和障碍物。",
                        "handshake": "握手。确认机器人稳定站立，人员不要拉扯机器人手臂。",
                        "cheer": "欢呼。确认机器人稳定站立，肢体活动范围内无人和障碍物。",
                        "dance_1": "执行舞蹈 1。机器人属于盲舞，至少留出 3m×3m 平坦防滑空间。",
                        "dance_2": "执行舞蹈 2。机器人属于盲舞，至少留出 3m×3m 平坦防滑空间。",
                        "dance_3": "执行舞蹈 3。机器人属于盲舞，至少留出 3m×3m 平坦防滑空间。",
                        "wipe_tears": "执行擦眼泪动作。确认机器人稳定站立且手臂周围无障碍物。",
                        "reset": "结束当前语义动作并返回 workmode=2（walking），用于动作后复位。",
                    }.items()
                },
            },
            "topic_out": [],
        }

    def _action_recording_tool(self) -> dict:
        return {
            "name": "action_recording", "type": "actuator", "multiInstance": False,
            "description": "录制、结束并保存、播放或停止播放 Bumi 示教动作。start_recording 和 play_recording 会自动进入所需行走模式；finish_and_save_recording 只能在已开始录制后使用；stop_playback 用于在确认动作结束或需要中断时返回 walking。",
            "inputSchema": {
                "type": "object",
                "properties": {
                    "action": {
                        "type": "string", "enum": list(_TEACHING_ACTIONS),
                        "description": "start_recording=开始录制示教；finish_and_save_recording=结束当前录制并保存；play_recording=播放已保存动作；stop_playback=停止播放并返回 walking。",
                    },
                    "recording_id": {
                        "type": "integer", "minimum": 0, "maximum": 65535,
                        "description": "动作记录编号，范围 0～65535。结束并保存、播放时必须填写；开始录制时无需填写。保存与播放同一动作时使用相同编号。",
                    },
                },
                "required": ["action"],
                "x-action-params": {
                    "start_recording": {"params": [], "description": "自动准备模式后开始示教录制。确认机器人稳定站立；缓慢引导关节，禁止强推至机械限位。"},
                    "finish_and_save_recording": {"params": ["recording_id"], "description": "结束当前示教并保存到 recording_id。若尚未开始录制，则不会发送命令。"},
                    "play_recording": {"params": ["recording_id"], "description": "自动准备模式并播放 recording_id。确认该编号存在，机器人稳定站立，周围无人和障碍物。"},
                    "stop_playback": {"params": [], "description": "仅在 workmode=23（play_teach）时发送 WALK，停止/退出播放并确认返回 walking；不会从失能、使能或准备状态自动补链。"},
                },
            },
            "topic_out": [],
        }

    def start(self) -> None:
        pass  # The standalone distance worker reads the SDK IMU and joint states directly.

    def stop(self) -> None:
        # BumiDeviceBundle.stop_all calls this during SIGTERM/redeploy. The
        # stop event ends the running rotate as "stopped", and the worker's
        # own completion fires the ACP "cancelled" callback — joining here
        # completes the ACP action before Agent Core is left holding a
        # pending action (mirrors VisionCapturePlugin.stop).
        self._stop_move()
        self._wait_for_rotate_idle()

    def _wait_for_rotate_idle(self, timeout_s: float = 6.0) -> bool:
        # Cover the dispatch-acceptance window: stop may land after the
        # reservation (state=running) but before the worker thread exists
        # (mid-preflight, or between assigning _rotate_worker and start()).
        # Loop until the worker shows up, then join it; if the reservation
        # resolves to a sync refusal (state flips idle, no worker), no ACP
        # action was ever opened and there is nothing to join.
        deadline = time.monotonic() + timeout_s
        while time.monotonic() < deadline:
            with self._rotate_lock:
                state_running = self._rotate_state["state"] == "running"
                worker = self._rotate_worker
            if not state_running:
                return True
            if worker is not None and worker.is_alive():
                worker.join(timeout=min(0.05, max(0.0, deadline - time.monotonic())))
            else:
                time.sleep(0.01)   # accepted but worker not yet started
        return False

    def dispatch(self, action: str, args: dict) -> dict | None:
        if action == "config" and args.get('_tool_name') == 'loco_relative_move':
            return self._apply_distance_config(args)
        if action == "start":
            return {"state": "ready"}
        if action == "stop":
            # The streaming card goes first. Stopping the chassis and leaving a
            # policy publishing into it means the next command restarts the
            # robot somebody just stopped, within 100 ms and with nothing in the
            # log connecting the two.
            self._preempt_servo("loco.stop")
            self._stop_move()
            return {"state": "idle"}

        tool_name = args.pop('_tool_name', '')

        handler = None
        if tool_name == "loco" and action == "move":
            for field in ("vx", "vy", "vyaw", "duration"):
                minimum, maximum = (0, math.inf) if field == "duration" else (-1, 1)
                try:
                    value = _finite_number(args.get(field, 0), field)
                except (ValueError, OverflowError):
                    return {"state": "error", "command_sent": False, "error": f"{field} must be a finite number"}
                if not minimum <= value <= maximum:
                    limit = "non-negative" if field == "duration" else "in [-1, 1]"
                    return {"state": "error", "command_sent": False,
                            "error": f"{field} must be {limit}, got {value!r}"}
            handler = lambda: self._do_move(args)
        elif tool_name == "loco_relative_move" and action == "rotate":
            return self._do_rotate(args)
        elif tool_name == "loco_relative_move" and action == "move":
            return self._do_destination(args, "move")
        elif tool_name == "loco_relative_move" and action == "status":
            return self._rotate_status()
        elif tool_name == "loco_relative_move" and action == "stop_move":
            handler = self._stop_move
        elif tool_name == "loco" and action == "stop_move":
            handler = self._stop_move
        elif tool_name == "loco" and action == "walking_mode":
            handler = lambda: self._do_walking_mode(args)
        elif tool_name == "stand_up_lie_prone" and action in _POSTURE_ACTIONS:
            handler = lambda: self._do_posture_action(action, args)
        elif tool_name == "semantic_action" and action in _PRESET_ACTIONS:
            handler = lambda: self._do_preset_action(action)
        elif tool_name == "action_recording" and action in _TEACHING_ACTIONS:
            handler = lambda: self._do_teaching_action(action, args)
        if handler is None:
            return None

        # Before touching the robot, not after: otherwise this command and the
        # policy's next one race, and which one the robot ends up obeying
        # depends on timing nobody controls. Every action reachable from here
        # moves the body, so every one of them preempts.
        body_action = (tool_name in ("stand_up_lie_prone", "semantic_action", "action_recording")
                       or action == "walking_mode")
        if body_action:
            with self._rotate_lock:
                if self._body_action:
                    return {"state": "error", "command_sent": False,
                            "error": f"chassis reserved by {self._body_action}"}
                self._body_action = f"{tool_name}.{action}"
                self._rotate_stop_event.set()
        try:
            preempted = self._preempt_servo(f"{tool_name}.{action}")
            if body_action and not self._wait_for_rotate_idle():
                return {"state": "error", "command_sent": False,
                        "error": "rotation has not stopped; competing action was not sent"}
            result = handler()
            if preempted and isinstance(result, dict):
                result["preempted_loco_servo"] = True
            return result
        finally:
            if body_action:
                with self._rotate_lock:
                    self._body_action = None

    def _publish_cmd(self, x: float, y: float, z: float, action_cmd, index: int = 0,
                     *, cancel_event: threading.Event | None = None):
        """Send command with rate limiting (≥2ms between calls). action_cmd is ControlCmd enum."""
        with self._lock:
            now = time.monotonic()
            elapsed = now - self._last_cmd_time
            if elapsed < 0.002:
                time.sleep(0.002 - elapsed)
            # Recheck after taking the brake's publish lock, including any
            # rate-limit wait: a cancelled rotation must not restart motion.
            if cancel_event is not None and cancel_event.is_set():
                return
            self._high_ctrl.publish_cmd(x, y, z, action_cmd, index)
            self._last_cmd_time = time.monotonic()

    def _do_move(self, args: dict) -> dict:
        # Reserve move startup until its worker exists, so rotate cannot
        # enter between the busy check and launching the move thread.
        with self._rotate_lock:
            if self._body_action:
                return {"state": "error", "error": f"chassis reserved by {self._body_action}"}
            if self._rotate_state["state"] == "running":
                return {
                    "state": "error",
                    "error": (
                        "loco_relative_move rotate or distance move in progress; "
                        "wait for it to finish or call stop_move first"
                    ),
                }
            return self._do_move_impl(args)

    def _do_move_impl(self, args: dict) -> dict:
        mode = int(self._high_ctrl.get_mode())
        mode_error = self._rotate_mode_error(mode)
        if mode_error is not None:
            return mode_error

        vx = float(args.get("vx", 0))
        vy = float(args.get("vy", 0))
        vyaw = float(args.get("vyaw", 0))
        duration = float(args.get("duration", 0))

        # Stop any existing move thread
        self._move_stop_event.set()
        if self._move_thread and self._move_thread.is_alive():
            self._move_thread.join(timeout=1)

        self._move_stop_event.clear()
        default_cmd = _get_default_cmd()
        move_cmd = _velocity_cmd(mode)

        def _publish_move():
            # A gait change mid-move ends it: RUN frames into lower-body
            # walking would switch the robot back.
            if int(self._high_ctrl.get_mode()) != mode:
                return False
            self._publish_cmd(vx, vy, vyaw, move_cmd, 0)
            return True

        # The servo keeps refreshing zero until this point.  From here until
        # this move's final zero, this loop is the sole velocity publisher.
        self._set_servo_velocity_owner(True)

        if duration > 0:
            # Timed move
            def _move_timed():
                try:
                    end_time = time.monotonic() + duration
                    while (not self._move_stop_event.is_set() and time.monotonic() < end_time
                           and _publish_move()):
                        time.sleep(0.02)  # 50 Hz
                finally:
                    # Stop before returning zero refresh to the paused servo,
                    # including if the SDK publisher itself raises.
                    try:
                        self._publish_cmd(0, 0, 0, default_cmd, 0)
                    finally:
                        self._set_servo_velocity_owner(False)

            self._move_thread = threading.Thread(target=_move_timed, daemon=True, name="bumi_move")
            self._move_thread.start()
            return {"state": "moving", "vx": vx, "vy": vy, "vyaw": vyaw, "duration": duration}
        else:
            # Continuous move with 5s watchdog
            def _move_continuous():
                try:
                    watchdog_end = time.monotonic() + 5.0
                    while (not self._move_stop_event.is_set() and time.monotonic() < watchdog_end
                           and _publish_move()):
                        time.sleep(0.02)
                finally:
                    try:
                        self._publish_cmd(0, 0, 0, default_cmd, 0)
                    finally:
                        self._set_servo_velocity_owner(False)

            self._move_thread = threading.Thread(target=_move_continuous, daemon=True, name="bumi_move")
            self._move_thread.start()
            return {"state": "moving", "vx": vx, "vy": vy, "vyaw": vyaw, "duration": "continuous (5s watchdog)"}

    def _stop_move(self) -> dict:
        self._rotate_stop_event.set()
        self._move_stop_event.set()
        if self._move_thread and self._move_thread.is_alive():
            self._move_thread.join(timeout=1)
        if self._high_ctrl is not None:
            self._publish_cmd(0, 0, 0, _get_default_cmd(), 0)
        self._set_servo_velocity_owner(False)
        return {"state": "stopped"}

    def _do_rotate(self, args: dict) -> dict:
        return self._do_destination(args, "rotate")

    def _do_destination(self, args: dict, action: str) -> dict:
        # Sync entry: reserve one rotation atomically (busy-guard + clear
        # cancellation) before exposing running status, then run the
        # pre-flight checks. Validation/mode refusals complete here, before
        # any motion starts, so they return synchronously WITHOUT an
        # action_id (never ACP-wrapped). Anything that will move is handed
        # to the bumi_rotate daemon thread, which records idle + the full
        # result and fires the ACP terminal exactly once.
        with self._rotate_lock:
            if self._body_action:
                return {"state": "error", "error": f"chassis reserved by {self._body_action}"}
            if self._rotate_state["state"] == "running":
                return {
                    "state": "error",
                    "error": (
                        "loco_relative_move rotate or target move in progress; wait for it to "
                        "finish or call stop_move first"
                    ),
                }
            self._rotate_stop_event.clear()
            self._rotate_state["state"] = "running"
            self._destination_action = action
        try:
            value, terminal = (self._rotate_preflight(args) if action == "rotate"
                               else self._target_preflight(args))
            if terminal is None:
                if action == "rotate":
                    expected_duration_s = _rotate_timeout_s(value)
                else:
                    expected_duration_s = min(60.0, 12.0+20.0*value)
                action_id = f"bumi_loco_relative_move_{uuid.uuid4().hex}"
                worker = threading.Thread(target=self._do_rotate_worker,
                                          args=(args, action_id, action),
                                          daemon=True, name=f"bumi_{action}")
                with self._rotate_lock:
                    self._active_action_id = action_id
                    self._rotate_worker = worker
                worker.start()
                return {"state": "running", "action_id": action_id,
                        "expected_duration_s": expected_duration_s,
                        ("requested_angle_deg" if action == "rotate" else "requested_distance_m"): value,
                        **({"requested_target_x_m": float(args.get('x_m')),
                            "requested_target_y_m": float(args.get('y_m'))}
                           if action == "move" else {}),
                        **({'feedback_source': 'leg_odometry_experimental',
                            'accuracy_validated': False} if action == 'move' else {})}
        except Exception as exc:
            terminal = {"state": "error",
                        "error": f"{type(exc).__name__}: {exc}",
                        **({'feedback_source': 'leg_odometry_experimental',
                            'estimated_quality': 'unavailable', 'accuracy_validated': False} if action == 'move' else {})}
        # No worker accepted the action: release its reservation so a
        # transient SDK or thread-start failure does not leave the card busy.
        with self._rotate_lock:
            self._active_action_id = None
            self._rotate_worker = None
            self._rotate_state["state"] = "idle"
            self._rotate_state["last_result"] = terminal
        return terminal

    def _do_rotate_worker(self, args: dict, action_id: str, action: str = "rotate") -> dict | None:
        # bumi_rotate thread body: run the impl, then publish exactly one
        # ACP terminal. The active action is claimed (cleared) under the
        # lock BEFORE notifying — a duplicate completion is structurally
        # impossible — and idle becomes visible only after the notify
        # returns, so wait_rotate observing idle implies the callback fired.
        result = None
        owns_velocity = False
        try:
            if action == "move" or abs(float(args["angle_deg"])) >= 0.05:
                # Rotation is already reserved, so servo start/resume sees
                # a busy chassis before this publisher takes ownership.
                self._preempt_servo(f"loco_relative_move.{action}")
                owns_velocity = True
            result = self._do_rotate_impl(args) if action == "rotate" else self._do_target_impl(args)
            result["action"] = action
            if action == 'move':
                result.setdefault('feedback_source', 'leg_odometry_experimental')
                result.setdefault('estimated_quality', 'unavailable')
                result.setdefault('accuracy_validated', False)
            return result
        except Exception as exc:
            result = {"state": "error",
                      "error": f"{type(exc).__name__}: {exc}"}
            return result
        finally:
            if owns_velocity:
                self._set_servo_velocity_owner(False)
            with self._rotate_lock:
                claimed = self._active_action_id == action_id
                if claimed:
                    self._active_action_id = None
            if claimed:
                status = {"done": "completed", "stopped": "cancelled",
                          "timeout": "error"}.get(
                              result.get("state") if result else None,
                              "error")
                _acp_notify(action_id, status, result, "loco_relative_move")
            with self._rotate_lock:
                self._rotate_state["state"] = "idle"
                if result is not None:
                    self._rotate_state["last_result"] = result

    def _rotate_preflight(self, args: dict) -> tuple[float | None, dict | None]:
        # Synchronous pre-motion checks (Task 2 impl steps 1–2), shared by
        # the dispatch path and the worker. Returns (angle_deg, None) when
        # rotation may start, else (None, terminal) — a done/error dict the
        # caller records and returns as-is. Zero-turn skips the workmode
        # check: it is a deliberate no-op that succeeds in any mode.
        raw_angle = args.get("angle_deg")
        try:
            angle_deg = float(raw_angle)
        except (TypeError, ValueError):
            return None, {"state": "error",
                          "error": f"angle_deg must be a number, got {raw_angle!r}"}
        if not math.isfinite(angle_deg) or abs(angle_deg) > _ROTATE_ANGLE_LIMIT_DEG:
            return None, {"state": "error",
                          "error": (f"angle_deg must be a finite number within "
                                    f"±{_ROTATE_ANGLE_LIMIT_DEG:g} degrees, got {angle_deg}")}
        if abs(angle_deg) < 0.05:
            return angle_deg, None
        return angle_deg, self._rotate_mode_error()

    def _rotate_mode_error(self, workmode: int | None = None) -> dict | None:
        """Refuse motion outside the walking modes, or outside `workmode`.

        A running move passes the mode it started in: its commands and
        calibration belong to that gait, so a switch mid-move is an error.
        """
        mode = int(self._high_ctrl.get_mode())
        if mode == 26:
            return {"state": "error", "error": "Robot in protection mode, cannot move"}
        if workmode is not None and mode in _WALKING_WORKMODES and mode != workmode:
            return {"state": "error", "error": (
                f"walking mode changed from {workmode} to {mode} during the move")}
        if mode not in _WALKING_WORKMODES:
            return {
                "state": "error",
                "error": (
                    f"movement requires workmode=2 (walking) or 3 (whole_body_walking); "
                    f"current mode is {mode} ({_WORKMODE_NAMES.get(mode, 'unknown')}). "
                    "Stand the robot up with stand_up_lie_prone first."
                ),
            }
        return None

    def _read_distance_imu(self):
        return self._high_ctrl.get_imu_data()

    def _read_distance_joints(self):
        """The 21 SDK joint positions used by the leg-odometry distance estimate."""
        return self._high_ctrl.get_joint_state()

    def _distance_publish(self, vx, vyaw=0, *, vy=0, workmode=None):
        moving = bool(vx or vy or vyaw)
        self._publish_cmd(vx, vy, vyaw,
                          _velocity_cmd(workmode) if moving else _get_default_cmd(), 0,
                          cancel_event=self._rotate_stop_event if moving else None)

    _SLIP_CONFIG_FIELDS = {'slip_forward': 'forward'}

    def _apply_distance_config(self, args: dict) -> dict:
        """Card config: change the per-direction slip factors for later moves."""
        changes = {}
        for field, direction in self._SLIP_CONFIG_FIELDS.items():
            if field not in args:
                continue
            raw = args[field]
            try:
                value = float(raw)
            except (TypeError, ValueError):
                value = float('nan')
            if isinstance(raw, bool) or not math.isfinite(value) or not 1.0 <= value <= 10.0:
                return {"state": "error",
                        "error": f"{field} must be a finite number from 1.0 to 10.0"}
            changes[direction] = value
        self._slip_scales.update(changes)
        return {"state": "configured", "slip_scales": dict(self._slip_scales)}

    def _target_preflight(self, args):
        raw_x, raw_y = args.get('x_m'), args.get('y_m')
        # float(True) is 1.0; booleans are not metre coordinates and must not
        # silently start a physical move.
        if isinstance(raw_x, bool) or isinstance(raw_y, bool):
            return None, {"state": "error",
                          "error": "x_m and y_m must be numbers, not booleans"}
        try:
            x = float(raw_x)
            y = float(raw_y)
        except (TypeError, ValueError):
            return None, {"state": "error", "error": "x_m and y_m must be numbers"}
        if (not math.isfinite(x) or not math.isfinite(y)
                or not 0.1 <= math.hypot(x, y) <= 3.0):
            return None, {"state": "error",
                          "error": "x_m/y_m must give a finite target 0.1-3 m from the start"}
        problem = self._rotate_mode_error()
        if problem is not None:
            return None, problem
        from imu_distance_control import decode_imu
        decode_imu(self._read_distance_imu())
        return math.hypot(x, y), None

    def _target_gait(self, workmode):
        """The target-walk profile for `workmode`, with this card's settings.

        `slip_forward` and the servo's `full_scale_vx_mps` were measured on
        lower-body walking; whole-body walking keeps its own table values.
        """
        from imu_distance_control import TARGET_GAITS
        gait = dict(TARGET_GAITS[workmode])
        if workmode == 2:
            gait['slip'] = self._slip_scales['forward']
            full_scale = self._distance_full_scale()
            if full_scale is not None:
                gait['full_scale'] = full_scale['forward']
        return gait

    def _do_target_impl(self, args):
        from imu_distance_control import run_target
        self._move_stop_event.set()
        if self._move_thread and self._move_thread.is_alive():
            self._move_thread.join(timeout=1)
            if self._move_thread.is_alive():
                return {"state": "error", "error": "previous move has not stopped"}
        self._set_servo_velocity_owner(True)
        result = run_target(self, float(args['x_m']), float(args['y_m']),
                            self._target_gait(int(self._high_ctrl.get_mode())))
        result['estimated_quality'] = 'experimental_unvalidated'
        return result

    def _read_rotate_imu(self) -> tuple[float, float]:
        imu = self._high_ctrl.get_imu_data()
        yaw = _yaw_deg_from_quat(imu.ori)
        wz = float(imu.angular_vel[2])
        if not math.isfinite(wz):
            raise ValueError("IMU yaw rate must be finite")
        return yaw, wz


    def _do_rotate_impl(self, args: dict) -> dict:
        # 1. Pre-flight (validation + workmode) — shared with the sync
        # dispatch path so refusals there return before any action_id exists.
        angle_deg, terminal = self._rotate_preflight(args)
        if terminal is not None:
            return terminal
        # 0° is a deliberate no-op: it succeeds in any workmode and returns
        # before the mutex preamble, so it never cancels a running move.
        if abs(angle_deg) < 0.05:  # zero-turn: instant done, no motion commanded
            yaw, _ = self._read_rotate_imu()
            return {"state": "done", "requested_angle_deg": angle_deg,
                    "start_yaw_deg": yaw, "end_yaw_deg": yaw, "turned_deg": 0.0,
                    "final_error_deg": 0.0, "elapsed_s": 0.0,
                    "tolerance_deg": _ROTATE_TOL_DEG}

        # (Mode checks live in _rotate_preflight, shared with the sync
        # dispatch path so refusals return before any action_id exists.)

        # 3. Stop any existing move thread (mutex preamble as in _do_move).
        self._move_stop_event.set()
        if self._move_thread and self._move_thread.is_alive():
            self._move_thread.join(timeout=1)
            if self._move_thread.is_alive():
                return {"state": "error", "error": "previous move has not stopped"}
        self._move_stop_event.clear()

        # Take ownership after the previous move's finalizer has returned it;
        # otherwise that finalizer can re-enable servo zero refresh mid-turn.
        self._set_servo_velocity_owner(True)
        default_cmd = _get_default_cmd()
        workmode = int(self._high_ctrl.get_mode())
        move_cmd = _velocity_cmd(workmode)
        start_yaw, _ = self._read_rotate_imu()
        start_time = time.monotonic()
        # Timeout budget covers the whole request, every segment included.
        deadline = start_time + _rotate_timeout_s(angle_deg)
        prev_yaw = start_yaw
        turned_deg = 0.0
        end_yaw = start_yaw
        result_state = "timeout"
        # Angle-as-motion: |angle| > 150 is split into chained ≤150° sub-rotations
        # so the wrapped error can never shortcut the requested direction
        # (a single ±360 request would otherwise wrap to err=0 and never move).
        segments = []
        remaining = angle_deg
        while abs(remaining) > 150.0:
            step = math.copysign(150.0, remaining)
            segments.append(step)
            remaining -= step
        if abs(remaining) > 1e-9:
            segments.append(remaining)
        try:
            # 4. 50 Hz three-phase closed loop (cruise → brake → creep) over
            # chained ≤150° absolute sub-targets: cruise chains sub-targets with
            # no intermediate brake/creep (advance at |err_sub| ≤ cruise band);
            # the settle judgement runs once, on the final target.
            cumulative_angle = 0.0
            seg_i = 0
            cumulative_angle += segments[seg_i]
            # Absolute sub-target: segment k aims at start_yaw + cumulative
            # angle (the final one == the whole-request target), so each
            # segment corrects prior shortfall and final_error_deg for the
            # whole request stays within ±2°.
            seg_target = start_yaw + cumulative_angle
            stage = "cruise"            # cruise → brake → creep, per segment
            brake_started = 0.0
            pulse_phase = None          # None | "pulse" | "coast"
            pulse_end = 0.0
            coast_end = 0.0
            pulse_cmd = 0.0             # latched sign * PULSE_VYAW for a pulse
            err_at_pulse = 0.0
            turned_at_pulse = 0.0
            pulse_started = 0.0
            pulse_duration = 0.0
            pulse_motion_started = False
            motion_started_at = 0.0     # first measurable same-direction progress
            turned_at_motion = 0.0      # turned_deg latched at that moment
            measured_rate = None
            no_progress = 0
            observed_errors = []
            still = 0
            cruise_last_progress = None
            cruise_progress_deg = 0.0
            while True:
                if self._rotate_stop_event.is_set():
                    result_state = "stopped"
                    break
                mode_error = self._rotate_mode_error(workmode)
                if mode_error is not None:
                    return mode_error
                cur_yaw, wz = self._read_rotate_imu()
                turned_deg += _wrap180(cur_yaw - prev_yaw)
                prev_yaw = cur_yaw
                end_yaw = cur_yaw
                err = _wrap180(seg_target - cur_yaw)
                # Sub-target advance: inside the cruise-exit band (≤20°) jumps
                # straight to the next sub-target, so non-final segments never
                # brake or creep — one continuous cruise, one creep at the end.
                # Wrap safety: non-final segments are exactly 150° and we
                # advance within 20° of one, so err to the next stays in
                # [130, 170] < 180 — wrap180 cannot shortcut the direction.
                if seg_i + 1 < len(segments) and abs(err) <= _ROTATE_CRUISE_EXIT_DEG:
                    seg_i += 1
                    cumulative_angle += segments[seg_i]
                    seg_target = start_yaw + cumulative_angle
                    stage = "cruise"
                    pulse_phase = None
                    still = 0
                    continue
                if time.monotonic() >= deadline:
                    result_state = "timeout"
                    break
                if abs(err) <= _ROTATE_TOL_DEG and abs(wz) <= _ROTATE_WZ_STILL_RAD_S:
                    still += 1
                else:
                    still = 0
                if stage == "cruise" and abs(err) > _ROTATE_FINE_ENTRY_DEG:
                    now = time.monotonic()
                    progress = math.copysign(1.0, angle_deg) * turned_deg
                    if (cruise_last_progress is None
                            or progress - cruise_progress_deg >= _ROTATE_CRUISE_PROGRESS_DEG):
                        cruise_last_progress, cruise_progress_deg = now, progress
                    elif now - cruise_last_progress >= _ROTATE_CRUISE_PROGRESS_TIMEOUT_S:
                        return {"state": "error", "error":
                                "no yaw progress during cruise; feedback lost or chassis stalled",
                                "requested_angle_deg": angle_deg, "turned_deg": turned_deg,
                                "final_error_deg": angle_deg - turned_deg,
                                "elapsed_s": now - start_time,
                                "tolerance_deg": _ROTATE_TOL_DEG}
                    # Cruise full speed above the exit angle, then a continuous
                    # proportional fine band down to the creep entry — the
                    # alternative (point-crawling the whole final stretch) is
                    # the stick-slip end-phase jitter seen on hardware.
                    # _fine_vyaw caps at full speed above the exit angle and
                    # signs with err; _ROTATE_VYAW_SIGN is the axis calibration.
                    self._publish_cmd(0.0, 0.0,
                                      _ROTATE_VYAW_SIGN * _fine_vyaw(err),
                                      move_cmd, 0,
                                      cancel_event=self._rotate_stop_event)
                else:
                    if stage == "cruise":
                        stage = "brake"
                        brake_started = time.monotonic()
                        pulse_phase = None
                    if stage == "brake":
                        # Brake: zero cmd until truly still (0.5 s cap) so
                        # inertia is shed before creeping, without stalling.
                        self._publish_cmd(0.0, 0.0, 0.0, default_cmd, 0)
                        if (abs(wz) <= _ROTATE_WZ_STILL_RAD_S
                                or time.monotonic() - brake_started >= 0.5):
                            stage = "creep"
                            pulse_phase = "coast"
                            coast_end = time.monotonic() + _ROTATE_OBSERVE_S
                    elif pulse_phase == "pulse":
                        now = time.monotonic()
                        progress = math.copysign(1.0, err_at_pulse) * (turned_deg - turned_at_pulse)
                        if not pulse_motion_started and progress >= _ROTATE_MIN_PROGRESS_DEG:
                            pulse_motion_started = True
                            motion_started_at = now
                            turned_at_motion = turned_deg
                            pulse_end = now + _pulse_duration_s(err, measured_rate)
                        if (not pulse_motion_started
                                and now - pulse_started >= _ROTATE_STARTUP_TIMEOUT_S
                                and abs(err) > _ROTATE_TOL_DEG):
                            return {"state": "error", "error": "no yaw progress during correction startup",
                                    "requested_angle_deg": angle_deg, "turned_deg": turned_deg,
                                    "final_error_deg": angle_deg - turned_deg,
                                    "tolerance_deg": _ROTATE_TOL_DEG}
                        if ((not pulse_motion_started or now < pulse_end)
                                and abs(err) > _ROTATE_TOL_DEG
                                and err * err_at_pulse > 0):
                            self._publish_cmd(0.0, 0.0, pulse_cmd, move_cmd, 0,
                                              cancel_event=self._rotate_stop_event)
                        else:
                            # Reaching the band brakes early, but never skips
                            # observation when a subsequent sample drifts out.
                            # Rate calibration uses only the effective motion
                            # window — startup dead time would dilute it and
                            # bias every subsequent pulse width long.
                            pulse_duration = (time.monotonic() - motion_started_at
                                              if pulse_motion_started else 0.0)
                            coast_end = time.monotonic() + _ROTATE_OBSERVE_S
                            pulse_phase = "coast"
                            observed_errors.clear()
                            self._publish_cmd(0.0, 0.0, 0.0, default_cmd, 0)
                    else:  # coast
                        self._publish_cmd(0.0, 0.0, 0.0, default_cmd, 0)
                        if abs(wz) > _ROTATE_WZ_STILL_RAD_S:
                            observed_errors.clear()
                        else:
                            observed_errors.append(err)
                            observed_errors = observed_errors[-_ROTATE_SETTLE_TICKS:]
                        stable = (len(observed_errors) == _ROTATE_SETTLE_TICKS
                                  and max(observed_errors) - min(observed_errors)
                                  <= _ROTATE_OBSERVE_SPREAD_DEG)
                        if time.monotonic() >= coast_end and stable:
                            # Success still needs raw feedback within ±2° for
                            # every settle frame; filtering never widens it.
                            if still >= _ROTATE_SETTLE_TICKS:
                                result_state = "done"
                                break
                            if pulse_duration > 0:
                                response = math.copysign(1.0, err_at_pulse) * (
                                    turned_deg - turned_at_motion)
                                if response >= _ROTATE_MIN_PROGRESS_DEG:
                                    measured_rate = response / pulse_duration
                                improved = abs(err_at_pulse) - abs(err)
                                no_progress = (no_progress + 1 if improved
                                               < _ROTATE_MIN_PROGRESS_DEG else 0)
                                pulse_duration = 0.0
                                if no_progress >= _ROTATE_NO_PROGRESS_LIMIT:
                                    return {"state": "error", "error":
                                            "rotation made no progress after 3 corrections",
                                            "requested_angle_deg": angle_deg,
                                            "turned_deg": turned_deg,
                                            "final_error_deg": angle_deg - turned_deg,
                                            "tolerance_deg": _ROTATE_TOL_DEG}
                            # Hysteresis: only a persistent deviation well
                            # outside the acceptance band earns a pulse, so a
                            # sample just past +-2 deg does not start a
                            # back-and-forth correction cycle.
                            if (min(observed_errors) > _ROTATE_PULSE_THRESHOLD_DEG
                                    or max(observed_errors) < -_ROTATE_PULSE_THRESHOLD_DEG):
                                err_at_pulse = sum(observed_errors) / len(observed_errors)
                                turned_at_pulse = turned_deg
                                pulse_started = time.monotonic()
                                pulse_motion_started = False
                                # A correction that did not move the robot means
                                # 0.50/0.12-0.30 s was too gentle at this
                                # residual: grow the next pulse instead of
                                # giving up after the third one.
                                duration = _pulse_duration_s(
                                    err_at_pulse, measured_rate) * (1.0 + 0.6*no_progress)
                                pulse_end = pulse_started + min(_ROTATE_PULSE_MAX_S*2.0,
                                                                duration)
                                amplitude = min(0.60, _ROTATE_PULSE_VYAW + 0.05*no_progress)
                                pulse_cmd = (_ROTATE_VYAW_SIGN * math.copysign(
                                    amplitude, err_at_pulse))
                                pulse_phase = "pulse"
                                self._publish_cmd(0.0, 0.0, pulse_cmd, move_cmd, 0,
                                                  cancel_event=self._rotate_stop_event)
                time.sleep(0.02)  # 50 Hz
        finally:
            # Every exit path — including exceptions — brakes to zero velocity.
            self._publish_cmd(0, 0, 0, default_cmd, 0)

        # 5. Report actual motion: per-frame yaw deltas, plus the unwrapped
        # shortfall/overshoot of the REQUEST (angle_deg - turned_deg): positive
        # = less turned than asked, negative = overshot. A wrap180 residual
        # would fold a 360° shortfall to 0 and multi-wrap residuals to the
        # wrong sign, so early exits (timeout/stopped) must not use it.
        return {
            "state": result_state,
            "requested_angle_deg": angle_deg,
            "start_yaw_deg": start_yaw,
            "end_yaw_deg": end_yaw,
            "turned_deg": turned_deg,
            "final_error_deg": angle_deg - turned_deg,
            "elapsed_s": time.monotonic() - start_time,
            "tolerance_deg": _ROTATE_TOL_DEG,
        }

    def _rotate_status(self) -> dict:
        with self._rotate_lock:
            return {"state": self._rotate_state["state"],
                    "last_result": self._rotate_state["last_result"],
                    **({"action": self._destination_action} if self._rotate_state["state"] == "running" else {})}

    def _do_posture_action(self, action: str, args: dict) -> dict:
        safety = self._safety_requirements(action)
        current_mode = int(self._high_ctrl.get_mode())
        if current_mode == 26:
            return self._protection_error(action, [], current_mode, safety)
        allowed_modes = {0, 30} if action == "stand_up" else {2}
        if current_mode not in allowed_modes:
            return {
                "state": "error", "command_sent": False,
                "requested_action": action,
                "current_workmode": current_mode,
                "current_workmode_name": _WORKMODE_NAMES.get(current_mode, "unknown"),
                "allowed_workmodes": [
                    {"code": mode, "name": _WORKMODE_NAMES.get(mode, "unknown")}
                    for mode in sorted(allowed_modes)
                ],
                "error": (
                    "stand_up is allowed only from disabled or enabled mode after the robot has been placed face-up. It is blocked from ready, walking, and action modes to prevent a standing robot from collapsing."
                    if action == "stand_up" else
                    "lie_prone is allowed only from walking mode after stable standing has been confirmed."
                ),
                "safety_requirements": safety,
            }
        target_mode = 1 if action == "stand_up" else 2
        prepared = self._prepare_workmode(target_mode, action)
        if prepared["state"] == "error":
            prepared["safety_requirements"] = safety
            return prepared
        command_name, expected_modes = _POSTURE_ACTIONS[action]
        return self._trigger_user_action(
            action, command_name, expected_modes, prepared["steps"], safety)

    def _do_preset_action(self, action: str) -> dict:
        safety = self._safety_requirements(action)
        if action == "reset":
            return self._do_semantic_reset(safety)
        prepared = self._prepare_workmode(2, action)
        if prepared["state"] == "error":
            prepared["safety_requirements"] = safety
            return prepared
        command_name, expected_modes = _PRESET_ACTIONS[action]
        return self._trigger_user_action(
            action, command_name, expected_modes, prepared["steps"], safety)

    def _do_teaching_action(self, action: str, args: dict) -> dict:
        safety = self._safety_requirements(action)
        if action == "stop_playback":
            return self._do_stop_playback(safety)
        recording_id = None
        if action in ("finish_and_save_recording", "play_recording"):
            if "recording_id" not in args:
                return {
                    "state": "error", "command_sent": False,
                    "error": f"{action} requires recording_id in the range 0 to 65535",
                    "safety_requirements": safety,
                }
            try:
                recording_id = int(args["recording_id"])
            except (TypeError, ValueError):
                return {"state": "error", "command_sent": False,
                        "error": "recording_id must be an integer", "safety_requirements": safety}
            if not 0 <= recording_id <= 65535:
                return {"state": "error", "command_sent": False,
                        "error": "recording_id must be in the range 0 to 65535", "safety_requirements": safety}

        if action == "finish_and_save_recording":
            mode = int(self._high_ctrl.get_mode())
            if mode == 26:
                return self._protection_error(action, [], mode, safety)
            if mode != 11:
                return {
                    "state": "error", "command_sent": False,
                    "requested_action": action,
                    "current_workmode": mode,
                    "current_workmode_name": _WORKMODE_NAMES.get(mode, "unknown"),
                    "error": "No action recording is currently active. Call start_recording first, guide the action, and then finish and save it.",
                    "safety_requirements": safety,
                }
            steps = []
        else:
            prepared = self._prepare_workmode(2, action)
            if prepared["state"] == "error":
                prepared["safety_requirements"] = safety
                return prepared
            steps = prepared["steps"]

        command_name, expected_modes = _TEACHING_ACTIONS[action]
        return self._trigger_user_action(
            action, command_name, expected_modes, steps, safety,
            index=recording_id or 0, recording_id=recording_id)

    def _do_walking_mode(self, args: dict) -> dict:
        model = args.get("walking_model")
        if model not in _WALKING_MODELS:
            return {"state": "error", "command_sent": False,
                    "error": f"walking_model must be one of {list(_WALKING_MODELS)}"}
        command_name, target = _WALKING_MODELS[model]
        self._stop_move()
        mode = int(self._high_ctrl.get_mode())
        if mode == 26:
            return self._protection_error("walking_mode", [], mode)
        result = {"requested_walking_model": model, "workmode": mode,
                  "workmode_name": _WORKMODE_NAMES.get(mode, "unknown")}
        if mode == target:
            return {"state": "completed", "command_sent": False, **result}
        if mode not in _WALKING_WORKMODES:
            return {"state": "error", "command_sent": False, **result,
                    "error": "walking_mode only switches between the two walking modes; "
                             "stand the robot up first."}
        if not self._wait_until_still():
            return {"state": "error", "command_sent": False, **result,
                    "error": "the legs did not settle within "
                             f"{_GAIT_SWITCH_SETTLE_TIMEOUT_S:g} s after stopping; "
                             "walking mode was not switched."}
        observed = self._send_edge_and_wait(
            _get_control_cmd(command_name), {target, 26}, timeout_s=3.0)
        if observed == 26:
            return self._protection_error("walking_mode", [], observed, command_sent=True)
        return {"state": "completed" if observed == target else "error", "command_sent": True,
                **result, "workmode": observed,
                "workmode_name": _WORKMODE_NAMES.get(observed, "unknown"),
                **({} if observed == target else {
                    "error": f"{command_name} was sent but workmode {target} was not observed within 3 s"})}

    def _wait_until_still(self) -> bool:
        """True once every joint has stayed below the still speed for a while.

        `_stop_move` only ends this driver's velocity frames; the legs can
        still be finishing a step, and that is no moment to change gait.
        """
        deadline = time.monotonic() + _GAIT_SWITCH_SETTLE_TIMEOUT_S
        still_since = None
        while True:
            now = time.monotonic()
            joints = self._high_ctrl.get_joint_state()
            if joints and max(abs(float(j.vel)) for j in joints) <= _GAIT_SWITCH_STILL_RAD_S:
                still_since = now if still_since is None else still_since
                if now - still_since >= _GAIT_SWITCH_STILL_S:
                    return True
            else:
                still_since = None
            if now >= deadline:
                return False
            time.sleep(0.05)

    def _do_semantic_reset(self, safety: str) -> dict:
        self._move_stop_event.set()
        if self._move_thread and self._move_thread.is_alive():
            self._move_thread.join(timeout=1)
        current_mode = int(self._high_ctrl.get_mode())
        if current_mode == 26:
            return self._protection_error("reset", [], current_mode, safety)

        if current_mode == 2:
            return {
                "state": "completed",
                "command_sent": False,
                "requested_action": "reset",
                "confirmed": True,
                "workmode": 2,
                "workmode_name": "walking",
                "preparation_steps": [],
                "safety_requirements": safety,
                "message": "The robot is already in walking mode; no command was sent.",
            }

        if current_mode == 23:
            return {
                "state": "error", "command_sent": False,
                "requested_action": "reset",
                "current_workmode": current_mode,
                "current_workmode_name": "play_teach",
                "error": "semantic_action.reset does not control action recording playback. Use action_recording.stop_playback instead.",
                "safety_requirements": safety,
            }

        if current_mode not in _SEMANTIC_ACTION_WORKMODES:
            return {
                "state": "error", "command_sent": False,
                "requested_action": "reset",
                "current_workmode": current_mode,
                "current_workmode_name": _WORKMODE_NAMES.get(current_mode, "unknown"),
                "allowed_workmodes": sorted(_SEMANTIC_ACTION_WORKMODES),
                "error": "reset is allowed only while a semantic action is active. It will not enable the robot or enter ready/walking mode from disabled, enabled, ready, prone, or unknown physical states.",
                "safety_requirements": safety,
            }

        return self._send_walk_exit("reset", safety)

    def _do_stop_playback(self, safety: str) -> dict:
        current_mode = int(self._high_ctrl.get_mode())
        if current_mode == 26:
            return self._protection_error("stop_playback", [], current_mode, safety)
        if current_mode == 2:
            return {
                "state": "completed", "command_sent": False,
                "requested_action": "stop_playback",
                "confirmed": True,
                "workmode": 2,
                "workmode_name": "walking",
                "safety_requirements": safety,
                "message": "Playback has already exited to walking mode; no command was sent.",
            }
        if current_mode != 23:
            return {
                "state": "error", "command_sent": False,
                "requested_action": "stop_playback",
                "current_workmode": current_mode,
                "current_workmode_name": _WORKMODE_NAMES.get(current_mode, "unknown"),
                "error": "stop_playback is allowed only from play_teach mode. It will not enter walking mode from another physical or workmode state.",
                "safety_requirements": safety,
            }
        return self._send_walk_exit("stop_playback", safety)

    def _send_walk_exit(self, requested_action: str, safety: str) -> dict:
        observed = self._send_edge_and_wait(
            _get_control_cmd("WALK"), {2, 26}, timeout_s=3.0)
        if observed == 26:
            return self._protection_error(
                requested_action, [], observed, safety, command_sent=True)
        confirmed = observed == 2
        return {
            "state": "completed" if confirmed else "accepted",
            "command_sent": True,
            "requested_action": requested_action,
            "confirmed": confirmed,
            "workmode": observed,
            "workmode_name": _WORKMODE_NAMES.get(observed, "unknown"),
            "preparation_steps": [],
            "safety_requirements": safety,
            "message": (
                "The active action was exited and walking mode was confirmed."
                if confirmed else
                "The WALK exit command was sent, but walking mode was not observed within 3 seconds."
            ),
        }

    def _prepare_workmode(self, target_mode: int, requested_action: str) -> dict:
        """Automatically reach ready(1) or walking(2) through documented steps."""
        # Public dispatch owns the chassis until its action handler returns.
        # Also wait through a rotation's acceptance window before mode edges.
        with self._rotate_lock:
            self._rotate_stop_event.set()
        if not self._wait_for_rotate_idle():
            return {"state": "error", "command_sent": False,
                    "error": "rotation has not stopped; workmode was not changed"}

        self._move_stop_event.set()
        if self._move_thread and self._move_thread.is_alive():
            self._move_thread.join(timeout=1)

        steps = []
        mode = int(self._high_ctrl.get_mode())
        if mode == 26:
            return self._protection_error(requested_action, steps, mode)

        stable_modes = {0, 1, 2, 3, 30}
        if mode not in stable_modes:
            mode = self._wait_for_workmode(stable_modes, timeout_s=15.0)
            steps.append({
                "step": "wait_for_current_action",
                "result_workmode": mode,
                "result_workmode_name": _WORKMODE_NAMES.get(mode, "unknown"),
            })
            if mode == 26:
                return self._protection_error(requested_action, steps, mode)
            if mode not in stable_modes:
                return self._preparation_error(
                    requested_action, steps, mode,
                    "The current robot action has not finished. No further mode transition was sent; wait for the action to finish and try again.")

        if mode == 30:
            mode = self._run_preparation_step("enable", "START", {0}, steps)
            if mode == 26:
                return self._protection_error(requested_action, steps, mode)
            if mode != 0:
                return self._preparation_error(requested_action, steps, mode, "The robot did not enter enabled mode.")

        if target_mode == 1 and mode == 2:
            mode = self._run_preparation_step("prepare", "SWITCH", {1}, steps)
        elif mode == 0:
            mode = self._run_preparation_step("prepare", "SWITCH", {1}, steps)

        if mode == 26:
            return self._protection_error(requested_action, steps, mode)
        if target_mode == 1:
            if mode != 1:
                return self._preparation_error(requested_action, steps, mode, "The robot did not enter the ready mode required for standing up.")
            return {"state": "completed", "steps": steps, "workmode": mode}

        if mode in (1, 3):
            mode = self._run_preparation_step("enter_walking", "WALK", {2}, steps)
        if mode == 26:
            return self._protection_error(requested_action, steps, mode)
        if mode != 2:
            return self._preparation_error(requested_action, steps, mode, "The robot did not enter the walking mode required for this action.")
        return {"state": "completed", "steps": steps, "workmode": mode}

    def _run_preparation_step(self, step: str, command_name: str,
                              expected_modes: set[int], steps: list[dict]) -> int:
        observed = self._send_edge_and_wait(
            _get_control_cmd(command_name), expected_modes | {26}, timeout_s=3.0)
        steps.append({
            "step": step,
            "command": command_name,
            "expected_workmodes": sorted(expected_modes),
            "observed_workmode": observed,
            "observed_workmode_name": _WORKMODE_NAMES.get(observed, "unknown"),
            "confirmed": observed in expected_modes,
        })
        return observed

    def _trigger_user_action(self, requested_action: str, command_name: str,
                             expected_modes: set[int], preparation_steps: list[dict],
                             safety_requirements: str, index: int = 0,
                             recording_id: int | None = None) -> dict:
        observed = self._send_edge_and_wait(
            _get_control_cmd(command_name), expected_modes | {26}, index=index, timeout_s=3.0)
        if observed == 26:
            return self._protection_error(
                requested_action, preparation_steps, observed, safety_requirements,
                command_sent=True)
        confirmed = observed in expected_modes
        result = {
            "state": "running" if confirmed else "accepted",
            "command_sent": True,
            "requested_action": requested_action,
            "confirmed_started": confirmed,
            "workmode": observed,
            "workmode_name": _WORKMODE_NAMES.get(observed, "unknown"),
            "preparation_steps": preparation_steps,
            "safety_requirements": safety_requirements,
            "pose_verification": "The SDK exposes only workmode and cannot verify the robot's physical pose. The user must check the pose and surrounding area.",
            "message": (
                "The target action mode was observed and the action is running. This response does not mean the physical action has completed."
                if confirmed else
                "The command was sent, but the target action mode was not observed within 3 seconds. Check the robot and motion_state."
            ),
        }
        if recording_id is not None:
            result["recording_id"] = recording_id
        if requested_action == "play_recording":
            result["completion_note"] = (
                "The SDK reports that playback entered play_teach mode but provides no documented physical-completion event. The card does not send WALK automatically because that could interrupt a recording that is still playing."
            )
            result["next_action"] = (
                "After the motion has visibly finished, or if playback must be interrupted, call action_recording.stop_playback to return to walking mode."
            )
        return result

    @staticmethod
    def _preparation_error(requested_action: str, steps: list[dict],
                           mode: int, message: str) -> dict:
        return {
            "state": "error", "command_sent": bool(steps),
            "requested_action": requested_action,
            "current_workmode": mode,
            "current_workmode_name": _WORKMODE_NAMES.get(mode, "unknown"),
            "preparation_steps": steps,
            "error": message,
            "message": "The requested action was not sent. Check the robot pose, floor, and surrounding clearance before trying again.",
        }

    @staticmethod
    def _protection_error(requested_action: str, steps: list[dict], mode: int,
                          safety_requirements: str | None = None,
                          command_sent: bool = False) -> dict:
        result = {
            "state": "error",
            "command_sent": command_sent or bool(steps),
            "requested_action": requested_action,
            "current_workmode": mode,
            "current_workmode_name": "protection",
            "protection": True,
            "preparation_steps": steps,
            "error": "The robot has entered protection mode and the action cannot continue.",
            "recovery": "Stop operating and restart the robot. Before restarting, place it face-up on a flat, non-slip floor with its limbs naturally positioned and no objects under its feet. Clear at least a 3 m x 3 m area, then run stand_up.",
        }
        if safety_requirements:
            result["safety_requirements"] = safety_requirements
        return result

    @staticmethod
    def _safety_requirements(action: str) -> str:
        if action == "stand_up":
            return "Use only when the robot is lying face-up with its limbs naturally positioned, legs straight, no objects under its feet, on a flat non-slip floor, with at least a clear 3 m x 3 m area."
        if action == "lie_prone":
            return "Use only when the robot is standing normally and steadily on a flat non-slip floor, with at least a clear 3 m x 3 m area."
        if action in {"dance_1", "dance_2", "dance_3", "play_recording"}:
            return "Use only when the robot is standing normally and steadily with both feet on a flat non-slip floor, with at least a clear 3 m x 3 m area."
        if action == "start_recording":
            return "Make sure the robot is standing steadily on a flat non-slip floor under supervision. Guide joints slowly; never force, twist quickly, or exceed mechanical limits."
        if action == "finish_and_save_recording":
            return "Use only after start_recording has been called and action guidance is finished. Do not move the robot while the recording is being saved."
        if action == "stop_playback":
            return "Use after the recorded motion has visibly finished, or when playback must be interrupted. Keep the robot supported on a flat non-slip floor with a clear movement area."
        if action == "reset":
            return "Keep the robot standing with both feet on a flat non-slip floor and keep people and obstacles outside its movement range while returning to walking mode."
        return "Use only when the robot is standing normally and steadily with both feet on a flat non-slip floor, with no people or obstacles in its movement range."

    def _wait_for_workmode(self, expected_modes: set[int], timeout_s: float) -> int:
        deadline = time.monotonic() + timeout_s
        observed = int(self._high_ctrl.get_mode())
        while observed not in expected_modes and observed != 26 and time.monotonic() < deadline:
            time.sleep(0.05)
            observed = int(self._high_ctrl.get_mode())
        return observed

    def _send_edge_and_wait(self, cmd_enum, expected_modes: set[int],
                            index: int = 0, timeout_s: float = 2.0) -> int:
        """Send one event command, release with DEFAULT, then observe feedback."""
        self._publish_cmd(0, 0, 0, cmd_enum, index)
        # The vendor demo runs a 10 ms command loop. This also exceeds the
        # documented minimum 2 ms interval without repeatedly firing the event.
        time.sleep(0.01)
        self._publish_cmd(0, 0, 0, _get_default_cmd(), 0)
        deadline = time.monotonic() + timeout_s
        observed = int(self._high_ctrl.get_mode())
        while observed not in expected_modes and time.monotonic() < deadline:
            time.sleep(0.05)
            observed = int(self._high_ctrl.get_mode())
        return observed

# ── MicPlugin (sensor, subprocess) ────────────────────────────────────────────

def _mic_subprocess(namespace: str):
    """Mic capture subprocess — polls MediaController, publishes AudioChunk."""
    # A fresh interpreter does not inherit the parent's atomic log writer.
    # Idempotent when the launcher has already installed it before importing device.
    from common import logsafe
    logsafe.install(check_fd=False)

    import os as _os
    _os.environ.setdefault('CYCLONEDDS_URI', 'file:///work/noetix_sdk_bumi/config/dds.xml')
    import sys as _sys
    _sys.path.insert(0, '/work/noetix_sdk_bumi/build')
    import time as _time
    import struct as _struct
    import numpy as _np
    import audioop as _audioop

    import rclpy as _rclpy
    from rclpy.node import Node as _Node
    from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy, DurabilityPolicy
    from audio_msgs.msg import AudioChunk as _AudioChunk

    _QOS = QoSProfile(
        reliability=ReliabilityPolicy.BEST_EFFORT,
        history=HistoryPolicy.KEEP_LAST,
        depth=200,
        durability=DurabilityPolicy.VOLATILE,
    )

    from mediacontrol_py import MediaController
    media_ctrl = MediaController.instance()
    media_ctrl.init()
    _time.sleep(3)

    _rclpy.init()
    node = _Node("bumi_mic_sub")
    topic = f"/{namespace}/mic/audio"
    pub = node.create_publisher(_AudioChunk, topic, _QOS)
    # The original topic retains SDK start stamps (possibly zero). Recording
    # needs a shared host clock and chunk-END stamps, as used by G1's recorder.
    # Publish the same PCM once more; do not open a second SDK capture client.
    recording_pub = node.create_publisher(_AudioChunk, f"/{namespace}/mic/audio_recording", _QOS)

    print(f"[mic_subprocess] publishing to {topic}", flush=True)

    frame_count = 0
    t_start = _time.monotonic()
    buffer = _np.array([], dtype=_np.int16)
    buffer_start_us = 0
    previous_rate = None
    resample_state = None
    MIN_CHUNK_SAMPLES = 512  # 1024 bytes = 32ms @ 16kHz

    while True:
        try:
            audio = media_ctrl.get_audio_capture_data()
            capture_end_ns = _time.time_ns()
            if audio.channels == 0 or len(audio.audio_data) == 0:
                _time.sleep(0.005)
                continue

            # Downmix 8ch → mono (channel 0) using numpy for speed
            samples = _np.array(audio.audio_data, dtype=_np.int16)
            if len(samples) % audio.channels:
                raise ValueError("SDK audio payload is not a whole number of channel frames")
            source_rate = int(getattr(audio, "sample_rate", 0))
            if not 8000 <= source_rate <= 192000:
                raise ValueError(f"Invalid SDK microphone sample_rate: {source_rate}")
            if source_rate != previous_rate:
                buffer = _np.array([], dtype=_np.int16)
                buffer_start_us = 0
                resample_state = None
                previous_rate = source_rate
            mono = samples[::audio.channels]

            # SDK returns low-amplitude signal (~8-bit dynamic range in 16-bit container)
            # Apply moderate gain to reach usable 16-bit level without clipping
            mono = _np.clip(mono.astype(_np.int32) * 50, -32768, 32767).astype(_np.int16)
            if source_rate != 16000:
                # Respect the SDK sample rate: labelling 48 kHz samples as
                # 16 kHz makes counting sound slow and breaks A/V duration.
                converted, resample_state = _audioop.ratecv(
                    mono.tobytes(), 2, 1, source_rate, 16000, resample_state)
                mono = _np.frombuffer(converted, dtype=_np.int16)

            # Accumulate until we have enough for a proper chunk
            if len(buffer) == 0:
                timestamp_us = getattr(audio, 'timestamp_us', 0)
                buffer_start_us = (timestamp_us if type(timestamp_us) is int
                                   and 1_000_000_000_000_000 <= timestamp_us < 10_000_000_000_000_000 else 0)
            buffer = _np.concatenate([buffer, mono])

            if len(buffer) >= MIN_CHUNK_SAMPLES:
                msg = _AudioChunk()
                msg.format = "pcm_16k_16bit_mono"
                msg.data = buffer.tobytes()
                if buffer_start_us:
                    msg.header.stamp.sec = buffer_start_us // 1_000_000
                    msg.header.stamp.nanosec = (buffer_start_us % 1_000_000) * 1000
                pub.publish(msg)
                recording_msg = _AudioChunk()
                recording_msg.format = "audio/pcm-16k"
                recording_msg.data = msg.data
                end_ns = capture_end_ns
                recording_msg.header.stamp.sec = end_ns // 1_000_000_000
                recording_msg.header.stamp.nanosec = end_ns % 1_000_000_000
                recording_pub.publish(recording_msg)
                buffer = _np.array([], dtype=_np.int16)
                buffer_start_us = 0

                frame_count += 1
                if frame_count % 200 == 0:
                    elapsed = _time.monotonic() - t_start
                    print(f"[mic_subprocess] {frame_count} chunks, {frame_count/elapsed:.1f} chunks/s", flush=True)
        except Exception as e:
            print(f"[mic_subprocess] error: {e}", flush=True)
            _time.sleep(0.5)


class MicPlugin:
    PREFIX = "mic"

    def __init__(self, plugin_config: dict, namespace: str, executor, media_ctrl):
        self._namespace = namespace
        self._topic = f"/{namespace}/mic/audio"
        self._proc: subprocess.Popen | None = None

    def get_tool(self) -> dict:
        return {
            "name": "mic",
            "type": "sensor",
            "multiInstance": False,
            "description": f"Bumi microphone — 8ch array, outputs mono PCM 16kHz 16bit. Publishes to {self._topic}",
            "inputSchema": {"type": "object", "properties": {}},
            "topic_out": [{"topic": self._topic, "format": "audio/pcm-16k"}],
        }

    def start(self) -> None:
        import sys
        self._proc = subprocess.Popen(
            [sys.executable, "-c",
             # Protect import-time output as well as the child entry point.
             "import sys; sys.path.insert(0, '/work'); "
             "from common import logsafe; logsafe.install(check_fd=False); "
             f"from device import _mic_subprocess; _mic_subprocess({self._namespace!r})"],
            stdout=subprocess.PIPE, stderr=subprocess.STDOUT,
        )
        # Forward subprocess stdout in background
        def _fwd():
            for line in self._proc.stdout:
                print(line.decode(errors='replace').rstrip(), flush=True)
        threading.Thread(target=_fwd, daemon=True).start()

    def stop(self) -> None:
        if self._proc:
            self._proc.terminate()
            self._proc = None

    def dispatch(self, action: str, args: dict) -> dict | None:
        if action == "start":
            return {"state": "running", "topic_out": [{"topic": self._topic, "format": "audio/pcm-16k"}]}
        if action == "stop":
            return {"state": "idle"}
        if action == "info":
            return {"state": "running" if self._proc and self._proc.poll() is None else "idle"}
        return None


# ── SpeakerPlugin (actuator) ─────────────────────────────────────────────────

class SpeakerPlugin:
    PREFIX = "speaker"

    def __init__(self, plugin_config: dict, namespace: str, executor, media_ctrl):
        self._media_ctrl = media_ctrl
        self._namespace = namespace
        self._node = Node("bumi_speaker")
        self._executor = executor
        executor.add_node(self._node)
        self._playing = False
        self._sub = None
        self._input_topic = ""
        self._frames_submitted = 0
        self._last_audio_time = 0.0
        self._last_error = None
        self._last_config_change = 0.0
        self._config_lock = threading.Lock()
        # HTTP MCP requests are handled concurrently.  Serialize operations
        # which change the shared MediaController audio state so a
        # start/stop sequence cannot interleave.
        self._control_lock = threading.RLock()

    @staticmethod
    def _enum_name(value) -> str:
        """Return a JSON-safe name for a pybind11 enum value."""
        name = getattr(value, "name", None)
        if name:
            return str(name)
        return str(value).rsplit(".", 1)[-1]

    @staticmethod
    def _make_playback_stream(msg):
        """Convert an AudioChunk (mono PCM16) into a Bumi playback stream.

        AudioChunk carries raw bytes.  The MediaController playback API
        expects a typed AudioStream whose data is interleaved and stereo on
        Bumi, so each mono sample is duplicated into L/R here.
        """
        audio_format = getattr(msg, "format", "")
        if audio_format not in _AUDIO_PCM_FORMATS:
            formats = ", ".join(sorted(_AUDIO_PCM_FORMATS))
            raise ValueError(
                f"unsupported AudioChunk format {audio_format!r}; expected one of {formats}"
            )

        pcm_bytes = bytes(msg.data)
        if not pcm_bytes:
            return None
        if len(pcm_bytes) % 2:
            raise ValueError(f"PCM16 payload has odd byte length: {len(pcm_bytes)}")

        mono_samples = struct.unpack(f"<{len(pcm_bytes) // 2}h", pcm_bytes)
        stereo_samples = [sample for sample in mono_samples for _ in range(2)]

        from mediacontrol_py import AudioStream

        stream = AudioStream()
        stream.channels = _AUDIO_PLAYBACK_CHANNELS
        stream.sample_rate = _AUDIO_SAMPLE_RATE
        stream.format = _AUDIO_S16_LE_FORMAT
        stream.duration_ms = max(
            1,
            round(len(mono_samples) * 1000 / _AUDIO_SAMPLE_RATE),
        )
        stream.timestamp_us = time.time_ns() // 1000
        stream.audio_data = stereo_samples
        return stream

    def _destroy_subscription(self) -> None:
        if self._sub is None:
            return
        try:
            self._node.destroy_subscription(self._sub)
        finally:
            self._sub = None

    def _wait_for_config_slot(self) -> None:
        """Honor the SDK's 500 ms minimum interval between set calls."""
        remaining = _AUDIO_CONFIG_INTERVAL_S - (
            time.monotonic() - self._last_config_change
        )
        if remaining > 0:
            time.sleep(remaining)

    def _set_config(
        self, getter_name: str, setter_name: str, enabled: bool, force: bool = False
    ) -> bool:
        """Set one MediaController route while honoring its 500 ms limit.

        ``force`` skips the read-back check.  The getter reflects the last
        config sample the SDK received, so right after a write of the opposite
        value it can still return the stale one — believing it there would
        silently skip the write and leave the route closed.  The start path
        must therefore always write.
        """
        with self._config_lock:
            setter = getattr(self._media_ctrl, setter_name)
            if not force:
                getter = getattr(self._media_ctrl, getter_name)
                if bool(getter()) == enabled:
                    return False
            self._wait_for_config_slot()
            setter(enabled)
            self._last_config_change = time.monotonic()
            return True

    def _disable_config(self, getter_name: str, setter_name: str) -> bool:
        """Disable one MediaController route, only writing when necessary."""
        return self._set_config(getter_name, setter_name, False)

    def _enable_external_playback(self) -> None:
        self._set_config(
            "get_external_custom_audio_data_to_playback_enable",
            "set_external_custom_audio_data_to_playback_enable",
            True,
            force=True,
        )

    def _disable_external_playback(self) -> None:
        self._disable_config(
            "get_external_custom_audio_data_to_playback_enable",
            "set_external_custom_audio_data_to_playback_enable",
        )

    def _read_system_status(self) -> dict:
        status = self._media_ctrl.get_system_status()
        return {
            "work_status": self._enum_name(getattr(status, "value", None)),
            "reason": self._enum_name(getattr(status, "reason", None)),
        }

    @staticmethod
    def _is_healthy_status(status: dict, allowed_work_statuses) -> bool:
        """Return whether the audio agent has left a reset/error transition."""
        return (
            status.get("work_status") in allowed_work_statuses
            and status.get("reason") not in {"CMD_RESET", "ERROR_SLEEPED"}
        )

    def _wait_for_reset(
        self,
        timeout_s: float = _AUDIO_AGENT_RESET_TIMEOUT_S,
    ) -> tuple[dict, bool]:
        """Wait for CMD_RESET, then a fresh READY/SLEEPED state.

        The SDK status before the command can still be returned immediately
        after ``restart()``.  Therefore a healthy status alone is not enough:
        first observe the reset acknowledgement, then wait for the subsequent
        healthy sample.  The boolean distinguishes a real completed reset from
        a timeout whose last sample happened to be healthy.
        """
        deadline = time.monotonic() + timeout_s
        latest = {"work_status": "unknown", "reason": "unknown"}
        status_error = None
        reset_acknowledged = False
        while time.monotonic() < deadline:
            try:
                latest = self._read_system_status()
                status_error = None
                if latest["reason"] == "CMD_RESET":
                    reset_acknowledged = True
                if (
                    reset_acknowledged
                    and self._is_healthy_status(latest, _AUDIO_RESET_RECOVERED_STATUSES)
                ):
                    return latest, True
            except Exception as exc:
                status_error = str(exc)
            time.sleep(_AUDIO_AGENT_POLL_INTERVAL_S)
        if status_error:
            latest["status_error"] = status_error
        return latest, False

    def _get_system_error(self) -> dict | None:
        try:
            error = self._media_ctrl.get_system_error()
            code = int(getattr(error, "code", 0))
            message = str(getattr(error, "message", ""))
            if code or message:
                return {"code": code, "message": message}
        except Exception as exc:
            return {"message": str(exc)}
        return None

    @staticmethod
    def _is_error_status(status: dict) -> bool:
        # EXIT/CMD_RESET is a normal asynchronous reset transition.  Callers
        # wait for it to settle and only treat ERROR_SLEEPED as a hard error.
        return status.get("reason") == "ERROR_SLEEPED"

    def _status_error_result(self, requested_state: str, status: dict, recovery: str | None = None) -> dict:
        result = {"state": "error", "requested_state": requested_state, **status}
        system_error = self._get_system_error()
        if system_error:
            result["system_error"] = system_error
        if recovery:
            result["recovery"] = recovery
        return result

    def _stop_playback_locked(self) -> dict:
        """Stop ROS playback and release its MediaController route."""
        self._playing = False
        self._destroy_subscription()
        self._input_topic = ""
        errors = []
        try:
            self._media_ctrl.pause_audio_playback()
        except Exception as exc:
            errors.append(f"pause_audio_playback: {exc}")
        try:
            self._disable_external_playback()
        except Exception as exc:
            errors.append(f"disable_external_playback: {exc}")
        if errors:
            self._last_error = "; ".join(errors)
            return {"state": "error", "error": self._last_error}
        self._last_error = None
        return {"state": "idle"}

    def _recover_audio_agent_locked(self) -> dict | None:
        """Restart the vendor audio agent if it is down, before playing.

        ``ERROR_SLEEPED`` is the one state where the robot's audio agent is
        genuinely dead and no external playback reaches the speaker; the SDK's
        documented recovery is ``restart()`` ("重启语音模块").  Every other
        state — including ``SLEEPED``, which is where the agent sits whenever
        nobody said its wake word — plays fine, verified on hardware.

        This is deliberately not a user-facing action: nobody operating the
        speaker card should have to know the vendor voice agent exists.
        Returns an error dict when recovery failed, otherwise ``None``.
        """
        try:
            current = self._read_system_status()
        except Exception:
            # A transient status read must not block playback; the frames
            # themselves are the real test of whether the path works.
            return None
        if not self._is_error_status(current):
            return None

        self._node.get_logger().warn(
            f"Speaker: audio agent down ({current}); restarting the voice module"
        )
        try:
            self._media_ctrl.restart()
        except Exception as exc:
            return self._status_error_result("playing", current, recovery=str(exc))
        status, reset_completed = self._wait_for_reset()
        if not reset_completed:
            return self._status_error_result(
                "playing", status,
                recovery="the robot's audio agent did not come back; power-cycle the robot",
            )
        self._node.get_logger().info(f"Speaker: audio agent recovered ({status})")
        return None

    def get_tool(self) -> dict:
        return {
            "name": "speaker",
            "type": "actuator",
            "multiInstance": False,
            "description": "Bumi speaker — plays the PCM audio of its connected input topic on the robot speaker, with volume control.",
            "inputSchema": {
                "type": "object",
                "properties": {
                    "action": {
                        "type": "string",
                        "enum": ["start", "stop", "info", "get_volume", "set_volume"],
                    },
                    "input_topic": {
                        "type": "string",
                        "description": "ROS2 topic to subscribe for PCM audio (provided by the canvas connection)",
                    },
                    "volume": {
                        "type": "integer",
                        "description": "Volume level 0-200",
                        "minimum": 0, "maximum": 200,
                    },
                },
                "required": ["action"],
                "x-action-params": {
                    "start": {
                        "params": ["input_topic"],
                        "description": "Subscribe to the connected audio topic and play it on the robot speaker",
                    },
                    "stop": {
                        "params": [],
                        "description": "Stop audio playback",
                    },
                    "info": {
                        "params": [],
                        "description": "Get subscription, submitted-frame, volume and audio-agent status",
                    },
                    "get_volume": {
                        "params": [],
                        "description": "Get current volume (0-200)",
                    },
                    "set_volume": {
                        "params": ["volume"],
                        "description": "Set volume (0-200)",
                    },
                },
            },
            "topic_in": [{
                "format": "audio/pcm-16k",
                "message_type": "audio_msgs/msg/AudioChunk",
            }],
            "topic_out": [],
        }

    def start(self) -> None:
        pass

    def stop(self) -> None:
        self._stop_playback()

    def dispatch(self, action: str, args: dict) -> dict | None:
        args.pop('_tool_name', None)

        # The canvas starts a card with 'start' plus the resolved input_topic
        # (web/js/canvas.js), so start IS the playback action — an earlier
        # revision answered start with a bare {"state": "ready"} and only
        # subscribed on a separate 'play', which no caller ever sent: the card
        # showed running while the driver had no subscription at all.  'play'
        # stays accepted, unadvertised, for layouts saved against that build.
        if action in ("start", "play"):
            return self._start_playback(args)
        if action == "stop":
            return self._stop_playback()
        if action == "info":
            topic_in = [{
                "format": "audio/pcm-16k",
                "message_type": "audio_msgs/msg/AudioChunk",
            }]
            if self._input_topic:
                topic_in[0]["topic"] = self._input_topic
            try:
                system_status = self._read_system_status()
            except Exception as exc:
                system_status = {"status_error": str(exc)}
            try:
                volume = self._media_ctrl.get_volume()
            except Exception as exc:
                volume = {"error": str(exc)}
            return {
                "state": "playing" if self._playing else "idle",
                "topic_in": topic_in,
                # Frames handed to the SDK, NOT frames heard: publishing is
                # fire-and-forget, so a rising count alone never proves audio
                # reached the speaker.
                "frames_submitted": self._frames_submitted,
                "last_audio_time": self._last_audio_time or None,
                "last_error": self._last_error,
                "volume": volume,
                "system_status": system_status,
            }
        if action == "get_volume":
            vol = self._media_ctrl.get_volume()
            return {"volume": vol}
        if action == "set_volume":
            vol = int(args.get("volume", 100))
            try:
                with self._config_lock:
                    self._wait_for_config_slot()
                    self._media_ctrl.set_volume(vol)
                    self._last_config_change = time.monotonic()
                return {"volume": vol, "state": "set"}
            except Exception as exc:
                return {"state": "error", "error": str(exc)}
        return None

    def _stop_playback(self) -> dict:
        with self._control_lock:
            return self._stop_playback_locked()

    def _start_playback(self, args: dict) -> dict:
        input_topic = str(args.get("input_topic") or "").strip()
        if not input_topic:
            return {"error": "input_topic is required"}

        with self._control_lock:
            # Stop delivering frames from the previous topic before changing
            # the MediaController route or installing the new subscription.
            previous = self._stop_playback_locked()
            if previous["state"] == "error":
                return previous

            recovery_error = self._recover_audio_agent_locked()
            if recovery_error is not None:
                return recovery_error

            try:
                # Playback needs this route open and the output unpaused.  It
                # does NOT need the vendor voice agent awake — a full TTS
                # utterance was verified playing at SLEEPED/CMD_SLEEPED.
                self._enable_external_playback()
                self._media_ctrl.resume_audio_playback()
            except Exception as exc:
                self._last_error = str(exc)
                return {"state": "error", "error": str(exc)}

            self._playing = True
            self._input_topic = input_topic
            self._frames_submitted = 0
            self._last_audio_time = 0.0
            self._last_error = None

            # Subscribe to the audio topic
            def _on_audio(msg: AudioChunk):
                if not self._playing:
                    return
                try:
                    stream = self._make_playback_stream(msg)
                    if stream is None:
                        return
                    self._media_ctrl.publish_external_audio_playback_stream(stream)
                    self._frames_submitted += 1
                    self._last_audio_time = time.time()
                    if self._frames_submitted == 1 or self._frames_submitted % 100 == 0:
                        self._node.get_logger().info(
                            f"Speaker submitted {self._frames_submitted} AudioChunk frame(s) "
                            f"from {input_topic}"
                        )
                except Exception as e:
                    self._last_error = str(e)
                    self._node.get_logger().warn(f"Speaker playback error: {e}")

            try:
                self._sub = self._node.create_subscription(
                    AudioChunk, input_topic, _on_audio, _LOW_LAT_QOS
                )
            except Exception as exc:
                self._playing = False
                self._input_topic = ""
                self._last_error = str(exc)
                return {"state": "error", "error": str(exc)}

            return {
                "state": "playing",
                "input_topic": input_topic,
                "topic_in": [{
                    "topic": input_topic,
                    "format": "audio/pcm-16k",
                    "message_type": "audio_msgs/msg/AudioChunk",
                }],
            }


# ── CameraPlugin (sensor, subprocess) ────────────────────────────────────────

class _CameraPreviewWorker:
    """One running preview, one latest pending frame, and bounded gyro history."""

    def __init__(self, process, enabled=True, *, publish=None, passthrough=None, on_close=None):
        from collections import deque

        self._process = process
        self._publish = publish
        self._passthrough = passthrough
        self._on_close = on_close
        self._condition = threading.Condition()
        self._pending = self._result = None
        self._pending_at = self._received_at = None
        self._samples = deque(maxlen=256)
        self._enabled = bool(enabled)
        self._generation = 0
        self._reset_visual = self._reset_imu = True
        self._closed = self._busy = False
        self._submitted = self._processed = self._dropped = self._stale = 0
        self._thread = threading.Thread(
            target=self._run, daemon=True, name="bumi_camera_preview")
        self._thread.start()

    def set_enabled(self, enabled):
        with self._condition:
            if self._enabled != bool(enabled):
                self._enabled = bool(enabled)
                self._invalidate()

    def _invalidate(self):
        # Caller owns the condition. Never mutate the active stabilizer here.
        self._generation += 1
        self._dropped += self._pending is not None
        self._pending = self._result = None
        self._pending_at = self._received_at = None
        self._samples.clear()
        self._reset_visual = self._reset_imu = True

    def submit(self, frame, gyro_samples, reset_visual=False, reset_imu=False, *, received_at=None):
        with self._condition:
            if self._closed or (not self._enabled and self._passthrough is None):
                return
            if reset_visual:
                self._invalidate()
            if reset_imu:
                self._samples.clear()
                self._reset_imu = True
            # Replacing a waiting image must not lose the gyro packets or the
            # reset that arrived with that image. No frame queue can grow here.
            self._samples.extend(gyro_samples)
            self._submitted += 1
            self._dropped += self._pending is not None
            self._pending = frame
            self._pending_at = time.monotonic()
            self._received_at = self._pending_at if received_at is None else received_at
            self._condition.notify()

    def take_result(self):
        with self._condition:
            result, self._result = self._result, None
            return result

    def close(self, timeout=0.5):
        with self._condition:
            self._closed = True
            self._invalidate()
            self._condition.notify()
        if threading.current_thread() is not self._thread:
            self._thread.join(timeout=timeout)

    def _run(self):
        try:
            self._work_loop()
        finally:
            # A blocked codec/publish may outlive bounded close(). Keep its ROS
            # node alive until it returns, then release it on this same thread.
            if self._on_close is not None:
                self._on_close()

    def _work_loop(self):
        while True:
            with self._condition:
                self._condition.wait_for(lambda: self._closed or self._pending is not None)
                if self._closed:
                    return
                frame, self._pending = self._pending, None
                pending_at, received_at = self._pending_at, self._received_at
                self._pending_at = self._received_at = None
                samples = list(self._samples)
                self._samples.clear()
                generation = self._generation
                enabled = self._enabled
                reset_visual, reset_imu = self._reset_visual, self._reset_imu
                self._reset_visual = self._reset_imu = False
                self._busy = True
            started = time.monotonic()
            try:
                result = (self._process(frame, samples, reset_visual, reset_imu) if enabled
                          else self._passthrough(frame))
            except Exception as exc:
                # Keep an optional display failure out of the capture thread.
                print(f"[camera_subprocess] preview worker failed: {exc}", flush=True)
                result = None
                reset_visual = True
            else:
                reset_visual = False
            finally:
                # Release SDK handles before waiting for the next image.
                frame = samples = None
            with self._condition:
                self._processed += 1
                if generation == self._generation and not self._closed:
                    self._reset_visual |= reset_visual
                    valid = True
                    if self._publish is None:
                        self._result = result
                else:
                    self._stale += 1
                    valid = False
                diagnostics = {
                    'preview_submitted_frames': self._submitted,
                    'preview_processed_frames': self._processed,
                    'preview_dropped_frames': self._dropped,
                    'preview_stale_results': self._stale,
                    'preview_process_ms': round((time.monotonic()-started)*1000, 3),
                    'preview_queue_ms': round(max(0., started-pending_at)*1000, 3),
                    'preview_received_at': received_at,
                }
            if valid and result is not None and self._publish is not None:
                # DDS publication must not own the queue lock: even a blocked
                # preview publisher cannot hold up capture, controls or close.
                # This final check admits publication. A later switch/close
                # cannot revoke an already admitted DDS call.
                with self._condition:
                    valid = generation == self._generation and not self._closed
                if valid:
                    try:
                        self._publish(result, diagnostics)
                    except Exception as exc:
                        print(f"[camera_subprocess] preview publisher failed: {exc}", flush=True)
            with self._condition:
                self._busy = False
                self._condition.notify_all()


def _camera_subprocess(namespace: str, stabilize: bool = False, stabilization_config=None):
    """Camera subprocess — captures Realsense D435i color+depth, publishes to ROS2."""
    # Match the Q5 camera worker's child-process logging protection.
    # Idempotent when the launcher has already installed it before importing device.
    from common import logsafe
    logsafe.install(check_fd=False)

    from array import array
    import time as _time
    import numpy as _np
    import zlib as _zlib

    import rclpy as _rclpy
    from rclpy.node import Node as _Node
    from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy, DurabilityPolicy
    from sensor_msgs.msg import CompressedImage as _CompressedImage

    _QOS = QoSProfile(
        reliability=ReliabilityPolicy.BEST_EFFORT,
        history=HistoryPolicy.KEEP_LAST,
        depth=1,
        durability=DurabilityPolicy.VOLATILE,
    )
    _CONTROL_QOS = QoSProfile(
        reliability=ReliabilityPolicy.RELIABLE,
        history=HistoryPolicy.KEEP_LAST,
        depth=1,
        durability=DurabilityPolicy.TRANSIENT_LOCAL,
    )

    import pyrealsense2 as rs
    import cv2

    def make_jpeg_encoder():
        # Each thread owns its encoder. Sharing/locking TurboJPEG would let a
        # slow preview encode hold up raw media publication again.
        try:
            from turbojpeg import TurboJPEG, TJPF_BGR
            encoder = TurboJPEG()

            def encode(bgr_image):
                return encoder.encode(bgr_image, pixel_format=TJPF_BGR, quality=80)
            print("[camera_subprocess] using TurboJPEG encoder", flush=True)
        except Exception:
            def encode(bgr_image):
                _, buf = cv2.imencode('.jpg', bgr_image, [cv2.IMWRITE_JPEG_QUALITY, 80])
                return buf.tobytes()
            print("[camera_subprocess] using cv2 JPEG encoder", flush=True)
        return encode

    encode_jpeg = make_jpeg_encoder()

    _rclpy.init()
    node = _Node("bumi_camera_sub")
    color_topic = f"/{namespace}/camera/color"
    depth_topic = f"/{namespace}/camera/depth"
    optical_frame = f"{namespace}_rgb_optical"
    color_pub = node.create_publisher(_CompressedImage, color_topic, _QOS)
    depth_pub = node.create_publisher(_CompressedImage, depth_topic, _QOS)
    preview_pub = node.create_publisher(_CompressedImage, f"/{namespace}/camera/preview", _QOS)

    def close_ros():
        # The worker owns the last possible DDS publish. Keep the ROS node
        # alive until active preview processing/publication has returned.
        try:
            node.destroy_node()
        finally:
            _rclpy.shutdown()

    def publish(pub, data, fmt, stamp_ns, frame_id):
        msg = _CompressedImage()
        msg.header.stamp.sec, msg.header.stamp.nanosec = divmod(stamp_ns, 1_000_000_000)
        msg.header.frame_id = frame_id
        msg.format, msg.data = fmt, array('B', data)
        pub.publish(msg)

    from std_msgs.msg import Bool
    from camera_motion import RealSenseCapture
    from camera_specs import CaptureClock
    stabilizer = None
    preview_worker = None
    last_stabilization_status = {"mode": "off"}
    status_stamp = -math.inf

    def set_stabilize(msg):
        nonlocal stabilize
        if stabilize != bool(msg.data):
            stabilize = bool(msg.data)
            if preview_worker is not None:
                preview_worker.set_enabled(stabilize)

    node.create_subscription(
        Bool, f"/{namespace}/camera/stabilize", set_stabilize, _CONTROL_QOS)

    capture = RealSenseCapture(rs)
    pipeline = capture.pipeline
    try:
        capture.start()
    except Exception as e:
        print(f"[camera_subprocess] Realsense pipeline start failed: {e}", flush=True)
        capture.stop()
        close_ros()
        return

    # VOP detects objects in the RGB image, while navi samples the depth map at
    # those RGB pixel coordinates.  D435i color and depth come from different
    # lenses, so equal resolutions alone do not make their pixels correspond.
    # Register every depth frame onto the color optical plane before publishing
    # it; the resulting depth image consequently uses the color intrinsics and
    # camera identity declared by camera_specs.py.
    align_to_color = rs.align(rs.stream.color)

    print(f"[camera_subprocess] publishing color→{color_topic} "
          f"depth-aligned-to-color→{depth_topic}", flush=True)

    # **The camera knows its own optics; say so out loud.** navi's avoidance
    # corridor is metric, so every frame it converts its half-width back into a
    # range of image columns using the horizontal field of view — and a wrong
    # value there does not raise anything, it makes the robot refuse doorways
    # while the depth map reports clear ahead. The D435i reports real intrinsics
    # for the exact profile that was negotiated, which is the only source that
    # accounts for the 4:3 crop this driver asks the 16:9 RGB sensor for.
    #
    # Sent over stdout because the parent already forwards it: no second pipe,
    # no file, and the line stays in `docker logs` where somebody debugging a
    # wrong field of view will look first. See `camera_specs.INTRINSICS_MARKER`.
    _streams = {}
    try:
        import json as _json
        for _name, _stream in (("color", rs.stream.color),
                               ("depth_sensor", rs.stream.depth)):
            _intr = (pipeline.get_active_profile()
                     .get_stream(_stream).as_video_stream_profile().intrinsics)
            _streams[_name] = {
                "width": _intr.width, "height": _intr.height,
                "fx": _intr.fx, "fy": _intr.fy,
                "ppx": _intr.ppx, "ppy": _intr.ppy,
                "model": str(_intr.model).rsplit(".", 1)[-1],
                "coeffs": list(_intr.coeffs),
            }
        # rs.align projects the depth samples onto the color image plane.  Its
        # output grid therefore has the color profile's geometry, not the raw
        # depth sensor's geometry.  Keep the latter in the diagnostic payload
        # under depth_sensor, but advertise the actual published output here.
        _streams["depth"] = dict(_streams["color"])
        print("[camera_subprocess] INTRINSICS " + _json.dumps(_streams), flush=True)
    except Exception as _e:
        # Not fatal: the cards fall back to the datasheet-derived declaration in
        # `camera_specs.SPECS` and say `source` accordingly. Losing the camera
        # over a failed introspection call would be the worse trade.
        print(f"[camera_subprocess] intrinsics unavailable: {_e}", flush=True)

    # Optional read-only RGB-D branch for the bundle-local visual odometry card.
    # main.py sets BUMI_VISUAL_ODOMETRY only when that card is enabled; the branch
    # shares this pipeline and must never take media production down: construction
    # and every publish are wrapped, and a fault only logs.
    raw_inputs = None
    raw_publish_failures = 0
    if os.environ.get("BUMI_VISUAL_ODOMETRY") == "1":
        # A bad config value must not silently become "unlimited": 0/negative/
        # NaN/infinite would make min_interval_s zero and publish all 30 fps.
        # Fall back to the documented 10 Hz and never exceed the camera rate.
        raw_rate_hz = 10.0
        raw_rate_env = os.environ.get("BUMI_VISUAL_ODOMETRY_MAX_FPS")
        if raw_rate_env not in (None, ""):
            try:
                candidate = float(raw_rate_env)
                if math.isfinite(candidate) and 0.0 < candidate <= 30.0:
                    raw_rate_hz = candidate
                else:
                    print(f"[camera_subprocess] invalid raw rate {raw_rate_env!r}; "
                          "using 10 Hz", flush=True)
            except ValueError:
                print(f"[camera_subprocess] invalid raw rate {raw_rate_env!r}; "
                      "using 10 Hz", flush=True)
        try:
            from visual_inputs import RawCameraPublisher
            raw_inputs = RawCameraPublisher(
                node, namespace, pipeline, _QOS,
                min_interval_s=(1.0/raw_rate_hz if raw_rate_hz > 0 else 0.0))
        except Exception as _e:
            print(f"[camera_subprocess] raw RGB-D branch unavailable: {_e}", flush=True)
        if raw_inputs is not None:
            # Card stop/start is delivered as a Bool over a private control
            # topic; the raw branch must not keep publishing after the sensor
            # card is stopped. Reliable QoS so stop/start ordering survives.
            try:
                from std_msgs.msg import Bool
                def raw_enabled(msg):
                    raw_inputs.enabled = bool(msg.data)
                node.create_subscription(
                    Bool, f"/{namespace}/odometry_input/raw_enabled",
                    raw_enabled,
                    _CONTROL_QOS)
            except Exception as _e:
                print(f"[camera_subprocess] raw enable control unavailable: {_e}", flush=True)

    color_clock, depth_clock = CaptureClock("color"), CaptureClock("depth")
    frame_count = 0
    preview_failures = 0
    encode_preview = None
    preview_started_at = _time.monotonic()
    preview_published = 0
    last_preview_published_at = None

    def process_preview(frame, gyro_samples, reset_visual, reset_imu):
        nonlocal stabilizer, stabilization_config, encode_preview
        # Keep RealSense handles alive while their NumPy views are processed.
        (handles, color, depth, jpeg, stamp_ns, captured_at, imu_stamp, arrived,
         motion_status, gyro_enabled) = frame
        status = {"mode": "waiting"}
        frame_id = optical_frame
        failure = None
        try:
            if reset_visual or color is None:
                stabilizer = None
            elif reset_imu and stabilizer is not None:
                stabilizer.reset_imu()
            if color is not None:
                if stabilizer is None:
                    from camera_stabilization import CameraStabilizer
                    try:
                        stabilizer = CameraStabilizer(
                            _streams.get("color"), **(stabilization_config or {}))
                    except (TypeError, ValueError) as exc:
                        print(f"[camera_subprocess] invalid stabilization config: {exc}; "
                              "using uncalibrated defaults", flush=True)
                        stabilization_config = {}
                        stabilizer = CameraStabilizer(_streams.get("color"))
                if gyro_enabled:
                    stabilizer.add_camera_imu(gyro_samples)
                preview = stabilizer.process(
                    color, depth, arrived, capture_stamp=captured_at, imu_stamp=imu_stamp)
                if preview is not color:
                    if encode_preview is None:
                        encode_preview = make_jpeg_encoder()
                    jpeg = encode_preview(preview)
                    frame_id += "_stabilized"
                status = dict(stabilizer.status)
                status.update(motion_status)
        except Exception as exc:
            stabilizer = None
            jpeg = None
            status = {"mode": "error"}
            failure = ' '.join(str(exc).split())[:300]
        return jpeg, stamp_ns, frame_id, status, failure

    def passthrough_preview(frame):
        return frame[3], frame[4], optical_frame, {"mode": "off"}, None

    def publish_preview(result, diagnostics):
        nonlocal preview_failures, preview_published, last_preview_published_at
        jpeg, stamp_ns, frame_id, status, failure = result
        status = dict(status)
        diagnostics = dict(diagnostics)
        received_at = diagnostics.pop('preview_received_at')
        publish_started = _time.monotonic()
        published = False
        if jpeg is not None:
            try:
                publish(preview_pub, jpeg, "jpeg", stamp_ns, frame_id)
                published = True
            except Exception as exc:
                status = {"mode": "error"}
                failure = ' '.join(str(exc).split())[:300]
        published_at = _time.monotonic()
        interval = None
        if published:
            preview_published += 1
            if last_preview_published_at is not None:
                interval = round((published_at-last_preview_published_at)*1000, 3)
            last_preview_published_at = published_at
        diagnostics.update({
            'preview_published_frames': preview_published,
            'preview_publish_ms': round((published_at-publish_started)*1000, 3),
            'preview_publish_interval_ms': interval,
            'preview_fps': round(preview_published/max(published_at-preview_started_at, 1e-6), 3),
            # Sensor time may use another epoch: this measures host receipt
            # through completed DDS publication, never hardware capture age.
            'preview_frame_age_ms': round(max(0., published_at-received_at)*1000, 3),
            'preview_frame_age_source': 'host_receive',
        })
        status.update(diagnostics)
        if failure is not None:
            preview_failures += 1
            if preview_failures == 1 or preview_failures % 100 == 0:
                print(f"[camera_subprocess] preview failed "
                      f"(failure #{preview_failures}): {failure}", flush=True)
        report_stabilization(status)

    def report_stabilization(status):
        nonlocal last_stabilization_status, status_stamp
        now = _time.monotonic()
        mode_changed = status["mode"] != last_stabilization_status["mode"]
        if status != last_stabilization_status and (
                now-status_stamp >= 1 or (mode_changed and (
                    status["mode"] in ("off", "waiting")
                    or last_stabilization_status["mode"] in ("off", "waiting")))):
            print("[camera_subprocess] STABILIZATION " + json.dumps(status), flush=True)
            last_stabilization_status = dict(status)
            status_stamp = now

    preview_worker = _CameraPreviewWorker(
        process_preview, enabled=stabilize, publish=publish_preview,
        passthrough=passthrough_preview, on_close=close_ros)

    t_start = _time.monotonic()
    try:
        while True:
            # The camera node owns the raw_enabled subscription. This is a
            # separate process from the bundle executor, so it must service its
            # own callbacks; otherwise card stop/start never reaches it.
            _rclpy.spin_once(node, timeout_sec=0)
            t0 = _time.monotonic()
            source_frames = capture.wait_for_frames(timeout_ms=1000)
            received_ns = _time.time_ns()
            arrived = _time.monotonic()
            t_wait = arrived - t0
            # Process Card controls again after the camera wait.
            _rclpy.spin_once(node, timeout_sec=0)

            frames = align_to_color.process(source_frames)
            t_enc = None
            color_image = depth_image = jpeg_bytes = color_stamp_ns = None
            color_reason = depth_reason = None
            color_frame = frames.get_color_frame()
            if color_frame:
                color_stamp_ns, color_reason = color_clock.map(color_frame, received_ns)
                if color_stamp_ns is not None:
                    color_image = _np.asanyarray(color_frame.get_data())
                    t1 = _time.monotonic()
                    jpeg_bytes = encode_jpeg(color_image)
                    t_enc = _time.monotonic() - t1
                    publish(color_pub, jpeg_bytes, "jpeg", color_stamp_ns, optical_frame)

            depth_frame = frames.get_depth_frame()
            if depth_frame:
                # One hardware-clock offset preserves the actual RGB/depth skew.
                depth_clock.adopt_offset(color_clock)
                depth_stamp_ns, depth_reason = depth_clock.map(depth_frame, received_ns)
                if depth_stamp_ns is not None:
                    depth_image = _np.asanyarray(depth_frame.get_data())
                    publish(depth_pub, _zlib.compress(depth_image.tobytes(), 1),
                            "16UC1; compressedDepth zlib", depth_stamp_ns, optical_frame)

            if raw_inputs is not None and getattr(raw_inputs, 'enabled', True):
                try:
                    raw_inputs.publish(source_frames, frames)
                except Exception as _e:
                    raw_publish_failures += 1
                    if raw_publish_failures == 1 or raw_publish_failures % 100 == 0:
                        detail = ' '.join(str(_e).split())[:300]
                        print(f"[camera_subprocess] raw RGB-D publish failed "
                              f"(failure #{raw_publish_failures}): {detail}", flush=True)

            # A dropped frame means that topic published nothing at all, so
            # it has to be visible. Throttled like the raw branch above: the
            # loop runs at 30 Hz and a persistent fault must not become 30
            # log records a second.
            for clock, reason in ((color_clock, color_reason), (depth_clock, depth_reason)):
                if reason and (clock.dropped == 1 or clock.dropped % 100 == 0):
                    print(f"[camera_subprocess] dropped {clock.name} frame "
                          f"(drop #{clock.dropped}, {clock.re_anchors} clock re-anchors): "
                          f"{reason}", flush=True)

            # Skip rejected RGB timestamps without disturbing an in-flight
            # preview or resetting the crop on a single duplicate frame.
            if not color_frame or color_stamp_ns is not None:
                captured_at, imu_stamp, gyro_samples = arrived, arrived, []
                reset_visual, reset_imu = color_image is None, False
                if color_image is not None:
                    try:
                        # RGB and gyro use the same native camera clock; USB/DDS
                        # receipt jitter must not become an IMU synchronization offset.
                        sensor_stamp, gyro_samples, epoch_reset = capture.motion_for(color_frame)
                        if sensor_stamp is not None:
                            captured_at = capture.visual_stamp
                            imu_stamp = sensor_stamp
                        reset_visual = epoch_reset
                        reset_imu = bool(capture.motion_status.get("imu_reset"))
                    except (RuntimeError, ValueError, TypeError):
                        reset_visual = reset_imu = True
                frame = ((color_frame, depth_frame), color_image, depth_image,
                         jpeg_bytes, color_stamp_ns, captured_at, imu_stamp, arrived,
                         dict(capture.motion_status), capture.gyro_enabled)
                preview_worker.submit(frame, gyro_samples, reset_visual=reset_visual,
                                      reset_imu=reset_imu, received_at=arrived)

            frame_count += 1
            # Log every 300 frames (~15s at 20fps)
            if frame_count % 300 == 0:
                elapsed = _time.monotonic() - t_start
                fps = frame_count / elapsed
                enc_text = f"{t_enc*1000:.1f}ms" if t_enc is not None else "skipped"
                print(f"[camera_subprocess] {frame_count} frames, {fps:.1f} fps, "
                      f"last: wait={t_wait*1000:.1f}ms enc={enc_text}, "
                      f"clock drops color={color_clock.dropped}/{color_clock.re_anchors} "
                      f"depth={depth_clock.dropped}/{depth_clock.re_anchors}", flush=True)

            _time.sleep(0.001)  # yield CPU
    except Exception as e:
        print(f"[camera_subprocess] error: {e}", flush=True)
    finally:
        preview_worker.close()
        capture.stop()


class _CameraFrameNode(Node):
    """Caches the existing color JPEG stream for persistent vision capture."""

    def __init__(self, color_topic: str):
        super().__init__("bumi_camera_frame_cache")
        self._color_topic = color_topic
        self._condition = threading.Condition()
        self._sequence = 0
        self._latest: dict | None = None
        qos = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
            durability=DurabilityPolicy.VOLATILE,
        )
        self._sub = self.create_subscription(
            CompressedImage, color_topic, self._on_frame, qos)

    def _on_frame(self, msg: CompressedImage) -> None:
        received_at = datetime.now().astimezone()
        frame = {
            "topic": self._color_topic,
            "format": msg.format or "jpeg",
            "width": 640,
            "height": 480,
            "ros_timestamp": {
                "sec": int(msg.header.stamp.sec),
                "nanosec": int(msg.header.stamp.nanosec),
            },
            "received_at": received_at.isoformat(),
            "timestamp_ms": received_at.timestamp() * 1000,
            "received_monotonic": time.monotonic(),
            "data": bytes(msg.data),
        }
        with self._condition:
            self._sequence += 1
            frame["frame_sequence"] = self._sequence
            self._latest = frame
            self._condition.notify_all()

    def wait_for_frame(self, after_sequence=None, timeout_s=5.0):
        """Read a cached frame, or wait for a strictly later sequence."""
        deadline = time.monotonic() + max(0.0, timeout_s)
        with self._condition:
            if after_sequence is None and self._latest is not None:
                return dict(self._latest), self._sequence
            baseline = self._sequence if after_sequence is None else after_sequence
            while self._sequence <= baseline:
                remaining = deadline - time.monotonic()
                if remaining <= 0:
                    return None, self._sequence
                self._condition.wait(remaining)
            return dict(self._latest), self._sequence


class CameraPlugin:
    PREFIX = "camera"

    def __init__(self, plugin_config: dict, namespace: str, executor):
        self._namespace = namespace
        self._color_topic = f"/{namespace}/camera/color"
        self._depth_topic = f"/{namespace}/camera/depth"
        self._outputs = {
            "camera": [{"topic": self._color_topic, "format": "image/jpeg"}],
            "depth": [{"topic": self._depth_topic, "format": "image/depth-zlib"}],
            "camera_preview": [{"topic": f"/{namespace}/camera/preview", "format": "image/jpeg"}],
        }
        self._proc: subprocess.Popen | None = None
        self._frame_node = _CameraFrameNode(self._color_topic)
        executor.add_node(self._frame_node)
        from std_msgs.msg import Bool
        self._stabilize = plugin_config.get("stabilize", False) is True
        self._stabilization_config = plugin_config.get("stabilization") or {}
        self._stabilization_status = {"mode": "waiting" if self._stabilize else "off"}
        self._stabilize_pub = self._frame_node.create_publisher(
            Bool, f"/{namespace}/camera/stabilize",
            QoSProfile(reliability=ReliabilityPolicy.RELIABLE,
                       history=HistoryPolicy.KEEP_LAST, depth=1,
                       durability=DurabilityPolicy.TRANSIENT_LOCAL))
        # What the RealSense reported about itself, keyed by stream name. Filled
        # in by the stdout forwarder below once the pipeline negotiates a
        # profile; empty until then, which is why `camera_specs` also carries a
        # fallback — the declaration has to be answerable before the camera runs.
        self._intrinsics: dict = {}
        self._intrinsics_lock = threading.Lock()
        calibration = plugin_config.get("calibration") if isinstance(plugin_config, dict) else None
        self._mount_config = (
            calibration.get("camera_to_body") if isinstance(calibration, dict) else None
        )
        self._body_frame = os.environ.get("CAMERA_BODY_FRAME", "base_link")
        self._mount_epoch = uuid.uuid4().hex

    def _camera_info(self, tool_name: str, topic: str, fmt: str) -> list:
        """This port's optics — `motus.camera/1`, see `camera_specs.py`.

        The numbers live in a module that does not import rclpy, so they can be
        asserted on a laptop. A field of view that is wrong by a factor of 1.6
        does not raise anything; it makes the robot refuse doorways while the
        depth map reports clear ahead.
        """
        from camera_specs import declare

        with self._intrinsics_lock:
            intrinsics = dict(self._intrinsics)
        try:
            return declare(
                tool_name, topic, fmt, intrinsics,
                namespace=self._namespace,
                mount_config=self._mount_config,
                body_frame=self._body_frame,
                epoch=self._mount_epoch,
            )
        except Exception as exc:                              # noqa: BLE001
            # A declaration this driver cannot build is a bug in this driver,
            # and it must not take the camera's `info()` down with it — the
            # consumer's own fallback is conservative and says so.
            print(f"[camera] camera_info for {tool_name} failed: {exc}", flush=True)
            return []

    def get_tools(self) -> list:
        return [
            {
                "name": "camera",
                "type": "sensor",
                "multiInstance": False,
                "description": f"Bumi Realsense D435i color camera — 640x480 JPEG @ 30fps. Publishes to {self._color_topic}",
                "inputSchema": {"type": "object", "properties": {}},
                "configSchema": {
                    "type": "object",
                    "properties": {
                        "stabilize": {
                            "type": "boolean", "title": "预览防抖", "default": False,
                            "description": "稳定独立预览；运动时固定裁剪四边各约 6%。",
                            "scope": "shared",
                        },
                    },
                },
                "topic_out": self._outputs["camera"],
            },
            {
                "name": "depth",
                "type": "sensor",
                "multiInstance": False,
                "description": f"Bumi Realsense D435i depth registered to the RGB image — 640x480 zlib-compressed Z16 @ 30fps. Publishes to {self._depth_topic}",
                "inputSchema": {"type": "object", "properties": {}},
                "topic_out": self._outputs["depth"],
            },
            {
                "name": "camera_preview",
                "type": "sensor",
                "multiInstance": False,
                "description": "Bumi 相机防抖预览，仅供观看。VOP、导航和测量使用 camera 和 depth。",
                "inputSchema": {"type": "object", "properties": {}},
                "topic_out": self._outputs["camera_preview"],
            },
        ]

    def start(self) -> None:
        import sys
        env = dict(os.environ)
        self._proc = subprocess.Popen(
            [sys.executable, "-c",
             # Protect import-time output as well as the child entry point.
             "import sys; sys.path.insert(0, '/work'); "
             "from common import logsafe; logsafe.install(check_fd=False); "
             f"from device import _camera_subprocess; import json; "
             f"_camera_subprocess({self._namespace!r}, stabilize={self._stabilize!r}, "
             f"stabilization_config=json.loads({json.dumps(self._stabilization_config)!r}))"],
            stdout=subprocess.PIPE, stderr=subprocess.STDOUT, env=env,
        )
        def _fwd():
            from camera_specs import parse_intrinsics_line

            for line in self._proc.stdout:
                text = line.decode(errors='replace').rstrip()
                # Printed either way: the declaration is what the cards serve,
                # but the line itself is what somebody debugging a wrong field
                # of view will grep for in `docker logs`.
                print(text, flush=True)
                payload = parse_intrinsics_line(text)
                if payload:
                    with self._intrinsics_lock:
                        self._intrinsics = payload
                    print("[camera] adopted RealSense intrinsics for "
                          + ", ".join(sorted(payload)), flush=True)
                marker = "[camera_subprocess] STABILIZATION "
                if text.startswith(marker):
                    try:
                        status = json.loads(text[len(marker):])
                        if isinstance(status, dict):
                            with self._intrinsics_lock:
                                self._stabilization_status = status
                    except ValueError:
                        pass
        threading.Thread(target=_fwd, daemon=True).start()

    def stop(self) -> None:
        if self._proc:
            self._proc.terminate()
            self._proc = None

    def is_running(self) -> bool:
        return self._proc is not None and self._proc.poll() is None

    def wait_for_color_frame(self, after_sequence=None, timeout_s=5.0):
        return self._frame_node.wait_for_frame(after_sequence, timeout_s)

    def dispatch(self, action: str, args: dict) -> dict | None:
        if action == "config" and args.get('_tool_name', 'camera') == 'camera':
            if 'stabilize' in args:
                if type(args['stabilize']) is not bool:
                    return {"state": "error", "error": "stabilize must be a boolean"}
                from std_msgs.msg import Bool
                if self._stabilize != args['stabilize']:
                    self._stabilization_status = {"mode": "waiting" if args['stabilize'] else "off"}
                self._stabilize = args['stabilize']
                self._stabilize_pub.publish(Bool(data=self._stabilize))
            return {"state": "configured", "stabilize": self._stabilize}
        if action == "start":
            return {"state": "running"}
        if action == "stop":
            return {"state": "idle"}
        if action == "info":
            tool_name = args.get('_tool_name', '')
            outputs = self._outputs.get(tool_name)
            info = {"state": "running"}
            if outputs:
                info["topic_out"] = outputs
                info["camera_info"] = self._camera_info(
                    tool_name, outputs[0]["topic"], outputs[0]["format"])
                if tool_name != "depth":
                    info["stabilize"] = self._stabilize
                    info["stabilization"] = (dict(self._stabilization_status)
                                             if self._stabilize else {"mode": "off"})
            return info
        return None


# ── Higher-level Bumi cards ──────────────────────────────────────────────────
#
# These cards intentionally live in device.py with the base device plugins so
# the Bumi bundle has a single implementation module.


_WORKMODE_NAMES = {
    0: "enabled", 1: "ready", 2: "walking", 3: "whole_body_walking", 5: "dance",
    8: "greet", 9: "shake", 10: "cheer", 11: "start_teach",
    12: "end_teach", 14: "save_teach_1", 23: "play_teach",
    26: "protection", 27: "fall_to_stand", 28: "stand_to_fall",
    29: "save_teach_2", 30: "disabled", 31: "dance1", 32: "dance2",
    33: "tear",
}

_MOTOR_ERROR_NAMES = {
    0x02: "overcurrent",
    0x03: "undervoltage",
    0x04: "encoder_error",
    0x06: "brake_voltage_high",
    0x07: "driver_error",
    0x08: "overvoltage",
    0x09: "undervoltage",
    0x0A: "overcurrent",
    0x0B: "mos_overtemperature",
    0x0C: "coil_overtemperature",
    0x0D: "communication_lost",
    0x0E: "overload",
}

_JOINT_NAMES_BY_ID = [
    "l_arm_pitch_joint", "l_arm_roll_joint", "l_arm_yaw_joint", "l_elbow_pitch_joint",
    "l_leg_pitch_joint", "l_leg_roll_joint", "l_leg_yaw_joint",
    "l_knee_pitch_joint", "l_ankle_pitch_joint", "l_ankle_roll_joint",
    "r_arm_pitch_joint", "r_arm_roll_joint", "r_arm_yaw_joint", "r_elbow_pitch_joint",
    "r_leg_pitch_joint", "r_leg_roll_joint", "r_leg_yaw_joint",
    "r_knee_pitch_joint", "r_ankle_pitch_joint", "r_ankle_roll_joint",
    "waist_yaw_joint",
]


def _finite_number(value: Any, field: str) -> float:
    if isinstance(value, bool):
        raise ValueError(f"{field} must be a number")
    try:
        result = float(value)
    except (TypeError, ValueError) as exc:
        raise ValueError(f"{field} must be a number") from exc
    if not math.isfinite(result):
        raise ValueError(f"{field} must be finite")
    return result


def _quaternion_xyzw_to_rpy(quaternion: list[float]) -> list[float] | None:
    """Convert the SDK's documented [x, y, z, w] quaternion to roll/pitch/yaw."""
    norm = math.sqrt(sum(value * value for value in quaternion))
    if norm < 1e-12:
        return None
    x, y, z, w = (value / norm for value in quaternion)
    sinr_cosp = 2.0 * (w * x + y * z)
    cosr_cosp = 1.0 - 2.0 * (x * x + y * y)
    roll = math.atan2(sinr_cosp, cosr_cosp)
    sinp = 2.0 * (w * y - z * x)
    pitch = math.copysign(math.pi / 2.0, sinp) if abs(sinp) >= 1.0 else math.asin(sinp)
    siny_cosp = 2.0 * (w * z + x * y)
    cosy_cosp = 1.0 - 2.0 * (y * y + z * z)
    yaw = math.atan2(siny_cosp, cosy_cosp)
    return [round(roll, 6), round(pitch, 6), round(yaw, 6)]


class _MotionStateNode(Node):
    def __init__(self, namespace: str, high_ctrl, interval_s: float,
                 activity_velocity_threshold: float):
        super().__init__("bumi_motion_state")
        self._high_ctrl = high_ctrl
        self._topic = f"/{namespace}/motion/state"
        self._pub = self.create_publisher(String, self._topic, 10)
        # Second publisher, carrying the robot's own motion in motus.odom/1.
        # Published *alongside* the vendor-shaped topic above rather than
        # replacing it: that one has consumers not visible from inside this
        # bundle, and a 10 Hz duplicate is much cheaper than finding out which.
        self._odom_topic = f"/{namespace}/state/odom"
        self._odom_pub = self.create_publisher(String, self._odom_topic, 10)
        self._interval_s = interval_s
        self._activity_velocity_threshold = activity_velocity_threshold
        self._running = False
        self._thread = None
        self._odom_thread = None
        self._odom_samples = 0
        self._odom_burst_size = 0
        # Consecutive SDK failures are one outage, not fifty independent
        # warnings per second.  The first failure and every hundredth retain
        # visibility; the first good sample announces recovery immediately.
        self._odom_read_failures = 0

    @property
    def topic(self) -> str:
        return self._topic

    @property
    def odom_topic(self) -> str:
        return self._odom_topic

    def start_polling(self):
        if self._running:
            return
        self._running = True
        self._thread = threading.Thread(target=self._loop, daemon=True, name="bumi_motion_state")
        self._thread.start()
        self._odom_thread = threading.Thread(target=self._odom_loop, daemon=True,
                                             name="bumi_odom")
        self._odom_thread.start()

    def stop_polling(self):
        self._running = False
        for thread in (self._thread, self._odom_thread):
            if thread and thread.is_alive():
                thread.join(timeout=1.0)

    # ── motus.odom/1 ─────────────────────────────────────────────────────────

    def odom_health(self) -> dict:
        import odom_spec

        return {
            "odom_samples": self._odom_samples,
            # Raw IMU readings behind the last published average. Five on a
            # healthy loop; 0 means nothing was read in the window and every
            # axis of that sample was `null`, which is a different statement
            # from a robot holding still.
            "odom_burst_samples": self._odom_burst_size,
            "odom_note": odom_spec.HEALTH_NOTE,
        }

    def _odom_loop(self):
        """Read the IMU fast, publish the average slowly.

        The shape of what goes out lives in `odom_spec`, which imports no rclpy
        and is therefore assertable on a laptop — the `None`s in a sample are
        the part of this that fails silently, so they are the part that must not
        only be checkable on a robot.
        """
        import odom_spec

        burst = []
        last_publish = 0.0
        while self._running:
            try:
                imu = self._high_ctrl.get_imu_data()
                burst.append(odom_spec.reading(imu.angular_vel))
            except Exception as exc:                          # noqa: BLE001
                # A reading we could not take is not a reading of zero.
                # Dropping it leaves the window holding only what was
                # understood, and an empty window publishes all-`None`.
                self._odom_read_failures += 1
                if self._odom_read_failures == 1 or self._odom_read_failures % 100 == 0:
                    self.get_logger().warn(
                        f"motus.odom/1 read failed ({self._odom_read_failures}): {exc}")
            else:
                if self._odom_read_failures:
                    self.get_logger().info(
                        "motus.odom/1 read recovered after "
                        f"{self._odom_read_failures} failure(s)")
                    self._odom_read_failures = 0

            now = time.monotonic()
            if now - last_publish < odom_spec.PUBLISH_S:
                time.sleep(odom_spec.SAMPLE_S)
                continue
            last_publish = now

            readings, burst = burst, []
            self._odom_burst_size = len(readings)
            try:
                mode = None
                mode_name = ""
                try:
                    mode = int(self._high_ctrl.get_mode())
                    mode_name = _WORKMODE_NAMES.get(mode, "unknown")
                except Exception:                             # noqa: BLE001
                    pass
                sample = odom_spec.sample(
                    readings, received_ms=int(time.time() * 1000),
                    workmode=mode, workmode_name=mode_name)
            except Exception as exc:                          # noqa: BLE001
                self.get_logger().warn(f"motus.odom/1 publish failed: {exc}")
                time.sleep(odom_spec.SAMPLE_S)
                continue

            message = String()
            message.data = json.dumps(sample, ensure_ascii=False)
            self._odom_pub.publish(message)
            self._odom_samples += 1
            time.sleep(odom_spec.SAMPLE_S)

    def _loop(self):
        while self._running:
            try:
                payload = self._read_once()
                msg = String()
                msg.data = json.dumps(payload, ensure_ascii=False)
                self._pub.publish(msg)
                time.sleep(self._interval_s)
            except Exception as exc:
                error = {
                    "state": "error", "fresh": False,
                    "reason": str(exc),
                }
                msg = String()
                msg.data = json.dumps(error, ensure_ascii=False)
                self._pub.publish(msg)
                time.sleep(max(0.5, self._interval_s))

    def _read_once(self) -> dict:
        mode = int(self._high_ctrl.get_mode())
        imu = self._high_ctrl.get_imu_data()
        raw_joint_state = self._high_ctrl.get_joint_state()
        if len(raw_joint_state) != 21:
            raise RuntimeError(f"HighController returned {len(raw_joint_state)} joints, expected 21")

        quaternion = [float(imu.ori[index]) for index in range(4)]
        angular_velocity = [float(imu.angular_vel[index]) for index in range(3)]
        linear_acceleration = [float(imu.linear_acc[index]) for index in range(3)]
        joint_states = []
        faults = []
        for index, joint in enumerate(raw_joint_state):
            motor_id = int(getattr(joint, "motor_id", index))
            error = int(getattr(joint, "error", 0))
            documented_fault = error in _MOTOR_ERROR_NAMES
            item = {
                "motor_id": motor_id,
                "joint": _JOINT_NAMES_BY_ID[index],
                "position": round(float(joint.pos), 6),
                "velocity": round(float(joint.vel), 6),
                "torque": round(float(joint.tau), 6),
                "temperature": int(joint.temperature),
                "error": error,
                "fault": documented_fault,
                "error_documented": error == 0 or documented_fault,
            }
            joint_states.append(item)
            if documented_fault:
                faults.append({
                    "motor_id": motor_id, "joint": _JOINT_NAMES_BY_ID[index],
                    "error": error,
                    "error_name": _MOTOR_ERROR_NAMES[error],
                    "temperature": int(joint.temperature),
                })

        absolute_velocities = [abs(item["velocity"]) for item in joint_states]
        max_velocity = max(absolute_velocities)
        most_active_index = absolute_velocities.index(max_velocity)
        moving = [item for item in joint_states
                  if abs(item["velocity"]) >= self._activity_velocity_threshold]

        return {
            "state": "completed",
            "fresh": True,
            "source": "Noetix HighController/CycloneDDS",
            "activity": "moving" if moving else "stationary",
            "activity_description": (
                "at least one joint velocity reached the configured activity threshold"
                if moving else
                "all joint velocities are below the configured activity threshold"
            ),
            "workmode": {
                "code": mode, "name": _WORKMODE_NAMES.get(mode, "unknown"),
                "protection": mode == 26,
            },
            "body_motion": {
                "orientation": {
                    "quaternion_xyzw": [round(value, 8) for value in quaternion],
                    "roll_pitch_yaw_rad": _quaternion_xyzw_to_rpy(quaternion),
                },
                "angular_velocity": {
                    "xyz": [round(value, 6) for value in angular_velocity],
                    "magnitude": round(math.sqrt(sum(value * value for value in angular_velocity)), 6),
                },
                "linear_acceleration": {
                    "xyz": [round(value, 6) for value in linear_acceleration],
                    "magnitude": round(math.sqrt(sum(value * value for value in linear_acceleration)), 6),
                },
            },
            "joint_motion": {
                "joint_count": len(joint_states),
                "activity_velocity_threshold": self._activity_velocity_threshold,
                "moving_joint_count": len(moving),
                "moving_joints": [item["joint"] for item in moving],
                "max_abs_velocity": round(max_velocity, 6),
                "mean_abs_velocity": round(sum(absolute_velocities) / len(absolute_velocities), 6),
                "most_active_joint": {
                    "motor_id": joint_states[most_active_index]["motor_id"],
                    "joint": joint_states[most_active_index]["joint"],
                    "velocity": joint_states[most_active_index]["velocity"],
                },
            },
            "motor_faults": faults,
            "joint_states": joint_states,
        }


class MotionStatePlugin:
    PREFIX = "motion_state"

    def __init__(self, plugin_config: dict, namespace: str, executor, high_ctrl):
        interval = _finite_number(plugin_config.get("poll_interval_s", 0.5), "poll_interval_s")
        if not 0.02 <= interval <= 2.0:
            raise ValueError("poll_interval_s must be in [0.02, 2.0]")
        activity_threshold = _finite_number(
            plugin_config.get("activity_velocity_threshold", 0.15),
            "activity_velocity_threshold",
        )
        if not 0.001 <= activity_threshold <= 10.0:
            raise ValueError("activity_velocity_threshold must be in [0.001, 10.0]")
        self._node = _MotionStateNode(namespace, high_ctrl, interval, activity_threshold)
        executor.add_node(self._node)

    def _odom_interface(self) -> dict:
        import odom_spec

        return odom_spec.interface()

    def get_tool(self) -> dict:
        return {
            "name": "motion_state", "type": "sensor", "multiInstance": False,
            "description": (
                "Bumi 整机运动状态：持续输出工作模式、保护状态、运动判断、IMU 姿态与动态、"
                "关节运动统计、已确认的电机故障，以及全部 21 个关节的位置、速度、力矩、温度"
                f"和原始错误值。不包含电池信息，也不控制机器人。同一份 IMU 角速度另按 "
                f"motus.odom/1 以 10 Hz 发到 {self._node.odom_topic}（机体系；"
                "Bumi 的 SDK 不提供平移速度，vx/vy/vz 恒为 null）。"
            ),
            "inputSchema": {"type": "object", "properties": {}},
            "topic_out": [{"topic": self._node.topic, "format": "data/json"},
                          {"topic": self._node.odom_topic, "format": "state/odom"}],
        }

    def start(self):
        self._node.start_polling()

    def stop(self):
        self._node.stop_polling()

    def dispatch(self, action: str, args: dict) -> dict | None:
        if action == "start":
            return {"state": "running"}
        if action == "stop":
            return {"state": "idle"}
        if action == "info":
            return {
                "state": "running",
                "topic_out": [{"topic": self._node.topic, "format": "data/json"},
                              {"topic": self._node.odom_topic,
                               "format": "state/odom"}],
                # Read once at start by anything that needs to know whether this
                # robot reports its own motion, and which axes of it.
                "odom_interface": self._odom_interface(),
                **self._node.odom_health(),
            }
        return None


# ── VisionCapturePlugin (persistent RGB photos and videos) ──────────────────

CARD = "vision_capture"
_FIRST_FRAME_TIMEOUT_S = 5.0


def _acp_notify(action_id, status, result, tool):
    """Report the asynchronous terminal result using the same ACP API as Q5."""
    # Build the payload inside the try: json.dumps or the env lookup raising
    # must not escape the rotate worker's finally (it would skip the idle
    # flip and wedge the busy-guard forever).
    try:
        url = os.environ.get("AGENT_CORE_URL", "https://localhost:15678").rstrip("/")
        payload = json.dumps({"action_id": action_id, "status": status,
                              "result": result, "tool": tool, "ts": time.time()}).encode()
        request = urllib.request.Request(
            f"{url}/api/acp/complete", data=payload,
            headers={"Content-Type": "application/json"}, method="POST")
        # The local Agent Core endpoint uses a self-signed certificate.
        context = ssl._create_unverified_context() if url.startswith("https://") else None
        with urllib.request.urlopen(request, timeout=5, context=context) as response:
            response.read()
    except Exception as exc:
        print(f"[Bumi ACP] callback failed for {action_id}: {exc}", flush=True)


class VisionCapturePlugin:
    PREFIX = "vision_capture"

    def __init__(self, plugin_config, camera_plugin, namespace="bumi", executor=None, mic_enabled=True):
        self._worker = camera_plugin
        self._executor = executor
        self._video_topic = getattr(camera_plugin, "_color_topic", f"/{namespace}/camera/color")
        self._audio_topic = f"/{namespace}/mic/audio_recording"
        self._mic_enabled = mic_enabled
        self._output_dir = Path(str(plugin_config.get(
            "output_dir", "/opt/phanthy-motus/data/vision_capture"))).expanduser()
        self._fps = max(1, min(15, int(plugin_config.get("fps", 15))))
        self._max_duration_s = max(1, min(30, int(plugin_config.get("max_duration_s", 30))))
        self._recording_lock = threading.Lock()
        self._active_recording = None
        self._last_recording = None

    def get_tool(self):
        return {
            "name": CARD, "type": "actuator", "multiInstance": False,
            "description": "Capture a Bumi RGB photo or record a real-time video (1–30 seconds), optionally with microphone AAC audio. Software A/V synchronization.",
            "inputSchema": {"type": "object", "properties": {
                "action": {"type": "string", "enum": ["start", "capture_photo", "record_video", "info", "stop"]},
                "duration_s": {"type": "integer", "minimum": 1, "maximum": self._max_duration_s,
                               "default": min(5, self._max_duration_s),
                               "description": "默认值为5秒（可填写1–30秒）"},
                "include_audio": {
                    "type": "boolean", "default": True, "enum": [True, False],
                    "oneOf": [{"const": True, "title": "true（有声，默认）"},
                              {"const": False, "title": "false（无声）"}],
                    "description": "true 为有声（默认），false 为无声。有声模式下麦克风不可用时返回错误。",
                },
            }, "required": ["action"], "additionalProperties": False,
                "x-action-params": {
                    "start": {"params": [], "description": "启用卡片；拍照与录像操作各自检查设备是否就绪。"},
                    "capture_photo": {"params": [], "description": "拍摄并保存一张当前 RGB 照片。"},
                    "record_video": {"params": ["duration_s", "include_audio"], "description": "录像默认 5 秒、带现场声音。include_audio=true 为有声，false 为无声。"},
                    "info": {"params": [], "description": "查看保存目录与相机状态。"},
                    "stop": {"params": [], "description": "停用卡片并请求取消当前录像；立即返回 idle，清理终态由 ACP/info 报告。"},
                },
                "x-completion": {
                    "actions": ["record_video"],
                    "timeout": self._max_duration_s + 45,
                }},
        }

    def get_tools(self):
        return [self.get_tool()]

    def start(self):
        # Actuator lifecycle marker. Device readiness belongs to business
        # actions, not canvas activation (README_dev.md lifecycle contract).
        return {"state": "ready"}

    def stop(self):
        # ``BumiDeviceBundle.stop_all`` calls this during SIGTERM/redeploy. Completing
        # the ACP action here prevents Agent Core from retaining a pending
        # recording while the daemon thread and its encoder are torn down.
        return self._stop_recording()

    def _camera_ready(self):
        return self._worker is not None and self._worker.is_running()

    def _info(self):
        frame = None
        if self._camera_ready():
            try:
                frame, _ = self._frame(timeout_s=0)
            except RuntimeError:
                pass
        timestamp_ms = (frame or {}).get("timestamp_ms", 0)
        age = round(max(0.0, time.time() - timestamp_ms / 1000), 2) if timestamp_ms else None
        with self._recording_lock:
            active = ({key: self._active_recording.get(key) for key in
                       ("action_id", "state", "duration_s", "include_audio", "started_at")}
                      if self._active_recording else None)
            last_recording = self._last_recording
        return {"ok": self._camera_ready(), "output_dir": str(self._output_dir),
                "photos_dir": str(self._output_dir / "photos"),
                "videos_dir": str(self._output_dir / "videos"), "fps": self._fps,
                "max_duration_s": self._max_duration_s, "latest_frame_age_s": age,
                "source": "bumi_camera", "active_recording": active,
                "audio_topic": self._audio_topic, "mic_enabled": self._mic_enabled,
                "last_recording": last_recording}

    def _frame(self, after_sequence=None, timeout_s=_FIRST_FRAME_TIMEOUT_S):
        if not self._camera_ready():
            raise RuntimeError("Bumi camera worker is unavailable")
        frame, sequence = self._worker.wait_for_color_frame(after_sequence, timeout_s)
        if not isinstance(frame, dict) or not frame.get("data"):
            raise RuntimeError("No RGB frame has arrived yet")
        timestamp_ms = frame.get("timestamp_ms", 0)
        if timestamp_ms and time.time() - timestamp_ms / 1000 > 3.0:
            frame, sequence = self._worker.wait_for_color_frame(sequence, timeout_s)
            if (not isinstance(frame, dict) or not frame.get("data") or
                    (frame.get("timestamp_ms") and
                     time.time() - frame["timestamp_ms"] / 1000 > 3.0)):
                raise RuntimeError("No fresh RGB frame has arrived yet")
        return frame, sequence

    def _capture_photo(self, args):
        try:
            frame, _ = self._frame()
            directory = self._output_dir / "photos"
            directory.mkdir(parents=True, exist_ok=True)
            stamp = datetime.now().strftime("%Y%m%d_%H%M%S_%f")
            path = directory / f"IMG_{stamp}.jpg"
            # Exclusive creation protects an existing photo from a timestamp collision.
            with path.open("xb") as output:
                try:
                    output.write(frame["data"])
                except Exception:
                    path.unlink(missing_ok=True)
                    raise
            return {"ok": True, "media_type": "photo", "file_path": str(path),
                    "captured_at": datetime.now().isoformat(timespec="seconds"),
                    "frame_age_s": round(max(0.0, time.time() - frame.get("timestamp_ms", 0) / 1000), 2)}
        except Exception as exc:
            return {"ok": False, "code": "CAPTURE_FAILED", "message": str(exc)}

    @staticmethod
    def _cancelled_result():
        return {"ok": False, "code": "RECORD_CANCELLED",
                "message": "Video recording was cancelled"}

    def _finish_recording(self, active, status, result):
        """Send one ACP terminal event and release the active-recording slot."""
        with self._recording_lock:
            if self._active_recording is not active:
                return
            # A stop can race the worker after encoding but before terminal
            # notification. Whichever takes this lock first decides the result.
            if result.get("ok") and active["cancel_event"].is_set():
                try:
                    Path(result["file_path"]).unlink(missing_ok=True)
                    result, status = self._cancelled_result(), "cancelled"
                except OSError as exc:
                    result = {"ok": False, "code": "CLEANUP_FAILED", "message": str(exc)}
                    status = "error"
            self._last_recording = {**result, "status": status, "action_id": active["action_id"]}
            self._active_recording = None
        _acp_notify(active["action_id"], status, result, CARD)

    def _record_video_async(self, active):
        def on_encoding():
            with self._recording_lock:
                if not active["cancel_event"].is_set():
                    active["state"] = "encoding"

        try:
            from bumi_av_recording import record

            result = record(
                executor=self._executor, video_topic=self._video_topic,
                audio_topic=self._audio_topic if active["include_audio"] else None,
                directory=self._output_dir / "videos", duration_s=active["duration_s"],
                fps=self._fps, cancel=active["cancel_event"], on_encoding=on_encoding,
            )
        except Exception as exc:
            code = getattr(exc, "code", "AV_RECORD_FAILED")
            status = "cancelled" if code == "RECORD_CANCELLED" else "error"
            result = {"ok": False, "code": code, "message": str(exc)}
        else:
            status = "completed"
        self._finish_recording(active, status, result)

    def _start_video_recording(self, args):
        requested = args.get("duration_s", min(5, self._max_duration_s))
        if type(requested) is not int:
            return {"ok": False, "code": "INVALID_DURATION", "message": "duration_s must be an integer"}
        if not 1 <= requested <= self._max_duration_s:
            return {"ok": False, "code": "INVALID_DURATION", "message": f"duration_s must be between 1 and {self._max_duration_s}"}
        include_audio = args.get("include_audio", True)
        if type(include_audio) is not bool:
            return {"ok": False, "code": "INVALID_AUDIO_OPTION", "message": "include_audio must be a boolean"}
        if not self._camera_ready():
            return {"ok": False, "code": "RECORD_FAILED", "message": "Bumi camera worker is unavailable"}
        if self._executor is None:
            return {"ok": False, "code": "RECORD_UNAVAILABLE", "message": "Recording requires the bundle ROS executor"}
        if include_audio and not self._mic_enabled:
            return {"ok": False, "code": "AUDIO_UNAVAILABLE", "message": "Enable the Bumi mic card to record audio"}
        if not shutil.which("ffmpeg"):
            return {"ok": False, "code": "ENCODER_UNAVAILABLE", "message": "ffmpeg is not installed"}
        with self._recording_lock:
            if self._active_recording:
                return {"ok": False, "code": "RECORD_IN_PROGRESS", "message": "A video recording is already in progress",
                        "action_id": self._active_recording["action_id"]}
            action_id = f"vision_capture_record_video_{time.time_ns()}"
            cancel_event = threading.Event()
            active = {"action_id": action_id, "state": "recording", "duration_s": requested,
                      "include_audio": include_audio,
                      "started_at": datetime.now().isoformat(timespec="seconds"),
                      "cancel_event": cancel_event}
            thread = threading.Thread(target=self._record_video_async,
                                      args=(active,), daemon=True,
                                      name="bumi_vision_capture_record_video")
            active["thread"] = thread
            self._active_recording = active
            try:
                thread.start()
            except Exception as exc:
                self._active_recording = None
                return {"ok": False, "code": "RECORD_START_FAILED", "message": str(exc)}
        return {"ok": True, "state": "queued", "action_id": action_id, "media_type": "video",
                "include_audio": include_audio,
                "requested_duration_s": requested, "message": "Video recording started; completion will be reported asynchronously."}

    def _stop_recording(self, *, wait=True):
        with self._recording_lock:
            active = self._active_recording
            if not active:
                return {"state": "idle", "cancellation_pending": False,
                        "message": "No video recording is in progress"}
            active["state"] = "stopping"
            active["cancel_event"].set()
        if not wait:
            # Canvas stop is an immediate lifecycle marker. The worker still
            # owns the slot until cleanup and the actual ACP terminal result.
            return {"ok": True, "state": "idle", "recording_state": "stopping",
                    "cancellation_pending": True, "action_id": active["action_id"],
                    "message": "Cancellation requested; cleanup completion is reported by ACP/info"}
        # Keep the slot until the worker has removed its partial output. A new
        # recording must not race cleanup of a cancelled recording.
        active["thread"].join(timeout=6)
        state = "stopping" if active["thread"].is_alive() else "idle"
        return {"ok": True, "state": state, "action_id": active["action_id"],
                "message": "Video recording cancelled" if state == "idle"
                else "Waiting for video recording to cancel"}

    def dispatch(self, action, args):
        if action == "start":
            return self.start()
        if action == "info":
            return self._info()
        if action == "capture_photo":
            return self._capture_photo(args)
        if action == "record_video":
            return self._start_video_recording(args)
        if action == "stop":
            return self._stop_recording(wait=False)
        return None
