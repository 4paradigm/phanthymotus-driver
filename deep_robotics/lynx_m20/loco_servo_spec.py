#!/usr/bin/env python3
"""山猫 M20 流速度控制卡纯函数层。

只做 descriptor 构造、字段校验与安全判定，不 import rclpy、不碰硬件。
速度采用归一化 axis：原生 Cmd=21 的 X/Y/Yaw 均为 [-1, 1]，
供应商开发指南 V1.1.8 未给出实测 m/s 标定，故不虚构 SI 单位。
"""

from __future__ import annotations

AXES = ["vx", "vy", "vz", "wx", "wy", "wz"]
DOF = 6
SCHEMA = "motus.control/1"
NATIVE_AXIS_COMMAND = 21

# 前/左/偏航三个可执行轴；其余三轴在地面底盘上锁零。
AXIS_LIMIT = 1.0
LOCKED_LIMIT = 0.0
# 加速度上限（每帧最大变化量）；按 20 Hz 原生刷新率下的保守步长设定，
# 未真机标定，属于保守估计而非实测值。
STEP_LIMIT = 0.2
WATCHDOG_MS = 500  # 与 velocity_command_timeout: 0.5 对齐
EXPECTED_HZ = 20.0
MAX_HZ = 20.0


def build_descriptor() -> dict:
    """返回 motus.control/1 twist descriptor；twist 的 lower/upper 是速度包络。"""
    return {
        "control_interface": SCHEMA,
        "mode": "twist",
        "dof": DOF,
        "joint_names": list(AXES),
        "units": {"linear": "normalised", "angular": "normalised", "time": "s"},
        "limits": {
            "lower": [-AXIS_LIMIT, -AXIS_LIMIT, LOCKED_LIMIT, LOCKED_LIMIT, LOCKED_LIMIT, -AXIS_LIMIT],
            "upper": [AXIS_LIMIT, AXIS_LIMIT, LOCKED_LIMIT, LOCKED_LIMIT, LOCKED_LIMIT, AXIS_LIMIT],
            "max_delta_per_step": [STEP_LIMIT] * DOF,
            "zero_immediate": True,
        },
        "frame": "base_link",
        "rate": {
            "max_hz": MAX_HZ,
            "expected_hz": EXPECTED_HZ,
            "watchdog_ms": WATCHDOG_MS,
            "max_obs_age_ms": 1000,
        },
        "force_torque": None,
    }


def validate_speed_argument(value, *, name: str) -> float:
    """校验单个速度分量，越界抛 ValueError，不 clamp。"""
    if isinstance(value, bool) or not isinstance(value, (int, float)):
        raise ValueError(f"{name} 必须是数字，收到 {value!r}")
    number = float(value)
    if number != number or number in (float("inf"), float("-inf")):
        raise ValueError(f"{name} 必须是有限数，收到 {value!r}")
    if abs(number) > AXIS_LIMIT:
        raise ValueError(f"{name} 必须在 [-1, 1]，收到 {number}")
    return number


def validate_input_topic(topic) -> str:
    if not isinstance(topic, str) or not topic.strip():
        raise ValueError("input_topic 必须是非空字符串")
    return topic.strip()


def resolve_dry_run(args: dict, current_dry_run: bool) -> tuple[bool, str | None]:
    """解析 dry_run 切换，返回 (new_dry_run, error_code)。

    从 dry_run=true 切到实时驱动必须显式 confirm=true；
    参数类型错误直接拒绝，不猜、不 clamp。
    """
    if "dry_run" not in args:
        return current_dry_run, None
    requested = args["dry_run"]
    if not isinstance(requested, bool):
        return current_dry_run, "INVALID_ARGUMENT"
    if requested is False and current_dry_run is True and args.get("confirm") is not True:
        return current_dry_run, "CONFIRM_REQUIRED"
    return requested, None


# 允许实时底盘控制的运动状态：1 = stand、17 = rl_control。其余（0 idle、2 soft_estop、
# 3 damping、4 lie）都不该接受速度流：趴着或急停状态下把速度打开，机器人会用不可预期
# 的姿态动起来。
LIVE_PERMITTED_STATES = (1, 17)
_MOTION_STATE_NAMES = {0: "idle", 1: "stand", 2: "soft_estop", 3: "damping", 4: "lie", 17: "rl_control"}


def live_gate_error(motion_state, *, native_enabled: bool = True) -> str | None:
    """实时控制前的硬件闸门：返回拒绝码，None 表示允许。

    只看 ``confirm=true`` 是不够的——那只是调用方的自我声明，不是机器人的状态。
    「趴着」「急停中」「原生通道没开」这三种情况下把 Cmd=21 打开，等于让上游策略
    直接在不可运动的底盘上写速度。**状态未知也拒绝**：说不出机器人现在什么姿势，
    就不该给它开实时控制。
    """
    if not native_enabled:
        return "NATIVE_DISABLED"
    if motion_state is None:
        return "MOTION_STATE_UNKNOWN"
    try:
        state = int(motion_state)
    except (TypeError, ValueError):
        return "MOTION_STATE_UNKNOWN"
    if state not in LIVE_PERMITTED_STATES:
        return "MOTION_NOT_PERMITTED"
    return None


def motion_state_name(state) -> str | None:
    try:
        return _MOTION_STATE_NAMES.get(int(state))
    except (TypeError, ValueError):
        return None


def native_axis_payload(values) -> dict:
    """把六维 twist 映射为原生 Cmd=21 的 X/Y/Yaw 归一化轴。"""
    if len(values) != DOF:
        raise ValueError(f"twist 必须有 {DOF} 维，收到 {len(values)}")
    return {
        "X": float(values[0]),
        "Y": float(values[1]),
        "Z": 0.0,
        "Roll": 0.0,
        "Pitch": 0.0,
        "Yaw": float(values[5]),
    }


def input_schema() -> dict:
    return {
        "type": "object",
        "properties": {
            "action": {"type": "string", "enum": ["start", "stop", "pause", "resume", "info", "config"]},
            "input_topic": {"type": "string", "description": "control/velocity 指令流话题"},
            "dry_run": {"type": "boolean", "description": "空跑：只检查计数，不驱动底盘"},
            "confirm": {"type": "boolean", "description": "从 dry_run 切到实时驱动的显式确认"},
        },
        "required": ["action"],
        "x-is-dangerous": True,
        "x-resource": ["base"],
        "x-action-params": {
            "start": {"params": ["input_topic"]},
            "stop": {"params": []},
            "pause": {"params": []},
            "resume": {"params": []},
            "info": {"params": ["input_topic"]},
            "config": {"params": ["dry_run", "confirm"]},
        },
    }
