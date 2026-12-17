"""众擎 T800 底盘连续速度伺服卡片（`motus.control/1` `twist` 入口）。

与 `unitree/r1/loco_servo.py` 保持同一契约与交互模型：
- `loco` 是调用型接口（一次 `tools/call` 执行一段移动），面向人或 LLM；
- `loco_servo` 是流式数据面执行器，订阅 Domain 42 上的 `motus.control/1` `twist`
  速度流（6 维 `[vx, vy, vz, wx, wy, wz]`），经共享 `ControlSink` 审查后，在
  Domain 69 上持续发布 `/motion/body_vel_cmd`（`BodyVelCmd`）。

与 R1 的两处本体架构适配：
1. 双域 ROS 2：Domain 42（`ctx_core`）接收控制流与看门狗定时，Domain 69
   （`ctx_robot`）发布 `/motion/body_vel_cmd`；
2. 非持久化高频速度流：T800 底层需定频刷新 `BodyVelCmd`（与 `LocomotionPlugin`
   一致），并在看门狗超时、暂停、停止、切回空跑或姿态不合法时同步停止刷新并显式发布
   零速度，同时检测发布失败并进入 fail-closed 状态。
"""

from __future__ import annotations

import json
import math
import pathlib
import sys
import threading
import time
from collections.abc import Callable
from contextlib import suppress

try:
    from common.control import ControlSink, parse_descriptor
except ImportError:  # 仓库开发树运行（容器内 common/ 位于同级目录）
    sys.path.insert(0, str(pathlib.Path(__file__).resolve().parents[2]))
    from common.control import ControlSink, parse_descriptor

from control import WALK_MOTION_STATES

AXIS_NAMES = ["vx", "vy", "vz", "wx", "wy", "wz"]
DOF = 6

# 保守室内连续导航默认上限（m/s 与 rad/s，estimate, pending calibration on T800）。
# 可通过 plugins.loco_servo 覆盖，但绝不超过 config.yaml 中 control.max_* 的安全天花板。
DEFAULT_VX_LIMIT = 0.5
DEFAULT_VY_LIMIT = 0.3
DEFAULT_WZ_LIMIT = 0.8

# 每帧加速度步长上限（对应 expected_hz，estimate, pending calibration on T800），
# 防止策略突发跳变冲击底盘。
VX_ACCEL = 0.15
VY_ACCEL = 0.15
WZ_ACCEL = 0.30
PINNED_ACCEL = 1e-6

# T800 机身包络估算（m）：身高 1.73 m（开发版官方规格）；
# URDF 两肩关节中心间距 0.326 m（±0.163 m），叠加臂厚按自然下垂保守估算半宽 0.27 m、
# 前后各 0.15 m。标注 source="estimate" 提示上游 Navi 仍需加安全余量。
FOOTPRINT_HALF_WIDTH = 0.27
FOOTPRINT_HALF_LENGTH = 0.15
FOOTPRINT_FRONT = 0.15
FOOTPRINT_REAR = 0.15
FOOTPRINT_HEIGHT = 1.73

DEFAULT_EXPECTED_HZ = 10.0
MAX_HZ = 20.0
WATCHDOG_MS = 300
MAX_OBS_AGE_MS = 500
DEFAULT_REPEAT_HZ = 100.0
# 100 Hz 持续刷新线程中对姿态状态的短缓存窗口，降低 StatePlugin 锁竞争。
POSTURE_CACHE_SEC = 0.1


def _positive_finite(value, name: str) -> float:
    if isinstance(value, bool) or not isinstance(value, (int, float)):
        raise TypeError(f"{name} must be a positive finite number")
    result = float(value)
    if not math.isfinite(result) or result <= 0:
        raise ValueError(f"{name} must be a positive finite number")
    return result


def _nonnegative_finite(value, name: str) -> float:
    if isinstance(value, bool) or not isinstance(value, (int, float)):
        raise TypeError(f"{name} must be a nonnegative finite number")
    result = float(value)
    if not math.isfinite(result) or result < 0:
        raise ValueError(f"{name} must be a nonnegative finite number")
    return result


def _step_limit(accel: float, floor: float) -> float:
    """加速度步长不小于同轴死区，避免起步阶段出现多拍无效爬坡。"""
    return max(accel, floor)


def build_descriptor(
    expected_hz: float = DEFAULT_EXPECTED_HZ,
    *,
    vx_limit: float = DEFAULT_VX_LIMIT,
    vy_limit: float = DEFAULT_VY_LIMIT,
    wz_limit: float = DEFAULT_WZ_LIMIT,
    min_vx: float = 0.0,
    min_vy: float = 0.0,
    min_wz: float = 0.0,
    min_wz_moving: float | None = None,
    watchdog_ms: int = WATCHDOG_MS,
    max_obs_age_ms: int = MAX_OBS_AGE_MS,
) -> dict:
    """构造 T800 底盘 `motus.control/1` `twist` 动作空间声明（无 ROS 依赖）。"""
    hz = _positive_finite(expected_hz, "loco_servo.expected_hz")
    if hz > MAX_HZ:
        raise ValueError(f"loco_servo.expected_hz must be in (0, {MAX_HZ}]")
    vx = _positive_finite(vx_limit, "loco_servo.max_vx")
    vy = _positive_finite(vy_limit, "loco_servo.max_vy")
    wz = _positive_finite(wz_limit, "loco_servo.max_vyaw")

    floor_vx = _nonnegative_finite(min_vx, "loco_servo.min_vx")
    floor_vy = _nonnegative_finite(min_vy, "loco_servo.min_vy")
    floor_wz = _nonnegative_finite(min_wz, "loco_servo.min_wz")
    for axis, floor, ceiling in (
        ("vx", floor_vx, vx),
        ("vy", floor_vy, vy),
        ("wz", floor_wz, wz),
    ):
        if floor >= ceiling:
            raise ValueError(
                f"loco_servo min_{axis}={floor:g} must be below max_{axis}={ceiling:g}"
            )

    moving_wz = None
    if min_wz_moving is not None:
        moving_wz = _nonnegative_finite(min_wz_moving, "loco_servo.min_wz_moving")
        if moving_wz >= wz:
            raise ValueError(
                f"loco_servo min_wz_moving={moving_wz:g} must be below max_vyaw={wz:g}"
            )

    limits: dict = {
        "lower": [-vx, -vy, 0.0, 0.0, 0.0, -wz],
        "upper": [vx, vy, 0.0, 0.0, 0.0, wz],
        "max_delta_per_step": [
            _step_limit(VX_ACCEL, floor_vx),
            _step_limit(VY_ACCEL, floor_vy),
            PINNED_ACCEL,
            PINNED_ACCEL,
            PINNED_ACCEL,
            _step_limit(WZ_ACCEL, floor_wz),
        ],
        "zero_immediate": True,
    }
    # 仅在显式标定配置了非零死区时才声明 min_magnitude，避免把其他机型的死区
    # 当作 T800 的硬件实测值传给规划器。
    if any(floor > 0.0 for floor in (floor_vx, floor_vy, floor_wz)):
        limits["min_magnitude"] = [floor_vx, floor_vy, 0.0, 0.0, 0.0, floor_wz]
        if moving_wz is not None:
            limits["min_magnitude_moving"] = [
                floor_vx,
                floor_vy,
                0.0,
                0.0,
                0.0,
                moving_wz,
            ]

    return {
        "control_interface": "motus.control/1",
        "mode": "twist",
        "dof": DOF,
        "joint_names": list(AXIS_NAMES),
        "units": {"linear": "m/s", "angular": "rad/s", "time": "s"},
        "limits": limits,
        "groups": [
            {
                "name": "base",
                "offset": 0,
                "count": DOF,
                "unit": "m/s",
                "resource": "base",
            }
        ],
        "frame": "base_link",
        "rate": {
            "max_hz": MAX_HZ,
            "expected_hz": hz,
            "watchdog_ms": int(watchdog_ms),
            "max_obs_age_ms": int(max_obs_age_ms),
        },
        "force_torque": None,
        "footprint": {
            "shape": "box",
            "half_width": FOOTPRINT_HALF_WIDTH,
            "half_length": FOOTPRINT_HALF_LENGTH,
            "front": FOOTPRINT_FRONT,
            "rear": FOOTPRINT_REAR,
            "height": FOOTPRINT_HEIGHT,
            "source": "estimate",
            "arms": "at-rest",
        },
    }


class LocoServoPlugin:
    """T800 底盘连续速度伺服卡片：一卡、一订阅、一 ControlSink、一定频发布循环。"""

    _TOGGLES = ("dry_run", "rotate_only", "require_standing")

    def __init__(
        self,
        config: dict,
        namespace: str,
        ros2,
        state=None,
        loco_plugin=None,
        *,
        plugin_config: dict | None = None,
        velocity_publisher: Callable[[float, float, float], None] | None = None,
        subscriber_opener: Callable[[str], tuple[object, object]] | None = None,
        clock: Callable[[], float] = time.monotonic,
        wall_clock: Callable[[], int] | None = None,
    ):
        self._config = config or {}
        self._ns = namespace
        self._ros2 = ros2
        self._state = state
        self._loco = loco_plugin
        self._clock = clock
        self._wall_clock = wall_clock
        self._custom_publisher = velocity_publisher
        self._subscriber_opener = subscriber_opener

        pconf = (
            dict(plugin_config)
            if plugin_config is not None
            else dict(self._config.get("plugins", {}).get("loco_servo", {}) or {})
        )
        control_cfg = self._config.get("control", {}) or {}
        hard_vx = _positive_finite(control_cfg.get("max_vx", 2.0), "control.max_vx")
        hard_vy = _positive_finite(control_cfg.get("max_vy", 1.0), "control.max_vy")
        hard_wz = _positive_finite(control_cfg.get("max_vyaw", 2.0), "control.max_vyaw")

        vx_limit = _positive_finite(
            pconf.get("max_vx", DEFAULT_VX_LIMIT), "loco_servo.max_vx"
        )
        vy_limit = _positive_finite(
            pconf.get("max_vy", DEFAULT_VY_LIMIT), "loco_servo.max_vy"
        )
        wz_limit = _positive_finite(
            pconf.get("max_vyaw", DEFAULT_WZ_LIMIT), "loco_servo.max_vyaw"
        )
        if vx_limit > hard_vx or vy_limit > hard_vy or wz_limit > hard_wz:
            raise ValueError(
                "loco_servo velocity limits must not exceed control limits "
                f"({hard_vx:g}, {hard_vy:g}, {hard_wz:g})"
            )

        self._expected_hz = _positive_finite(
            pconf.get("expected_hz", DEFAULT_EXPECTED_HZ), "loco_servo.expected_hz"
        )
        if self._expected_hz > MAX_HZ:
            raise ValueError(f"loco_servo.expected_hz must be in (0, {MAX_HZ}]")

        self._repeat_hz = _positive_finite(
            pconf.get("repeat_hz", control_cfg.get("velocity_rate_hz", DEFAULT_REPEAT_HZ)),
            "loco_servo.repeat_hz",
        )
        self._watchdog_ms = int(pconf.get("watchdog_ms", WATCHDOG_MS))
        if self._watchdog_ms <= 0:
            raise ValueError("loco_servo.watchdog_ms must be positive")
        self._max_obs_age_ms = int(pconf.get("max_obs_age_ms", MAX_OBS_AGE_MS))
        if self._max_obs_age_ms <= 0:
            raise ValueError("loco_servo.max_obs_age_ms must be positive")

        self._dry_run = self._parse_bool(pconf.get("dry_run", True), "loco_servo.dry_run")
        self._rotate_only = self._parse_bool(
            pconf.get("rotate_only", False), "loco_servo.rotate_only"
        )
        self._require_standing = self._parse_bool(
            pconf.get("require_standing", True), "loco_servo.require_standing"
        )

        self._descriptor_raw = build_descriptor(
            self._expected_hz,
            vx_limit=vx_limit,
            vy_limit=vy_limit,
            wz_limit=wz_limit,
            min_vx=pconf.get("min_vx", 0.0),
            min_vy=pconf.get("min_vy", 0.0),
            min_wz=pconf.get("min_wz", 0.0),
            min_wz_moving=pconf.get("min_wz_moving"),
            watchdog_ms=self._watchdog_ms,
            max_obs_age_ms=self._max_obs_age_ms,
        )
        self._descriptor = parse_descriptor(self._descriptor_raw)

        self._sink_lock = threading.Lock()
        self._lock = threading.RLock()
        self._publish_lock = threading.Lock()
        self._body_node = None
        self._body_pub = None
        self._body_msg_type = None
        self._sub_node = None
        self._ticker = None
        self._sink: ControlSink | None = None

        self._input_topic = ""
        self._running = False
        self._paused = False
        self._barrier_ms = 0
        self._active_target: tuple[float, float, float] | None = None
        self._last_applied_at: float | None = None
        self._repeat_stop = threading.Event()
        self._repeat_thread: threading.Thread | None = None

        self._suppressed = 0
        self._applied = 0
        self._dry_run_commands = 0
        self._last_dry_run_moving: bool | None = None
        self._published = 0
        self._holds = 0
        self._refused = 0
        self._publish_errors = 0
        self._last_publish_error = ""
        self._stop_failures = 0
        self._release_failed = False
        self._release_error = ""
        self._posture_problem_text = ""
        self._posture_checked_at = float("-inf")
        self._last_command: dict | None = None
        self._conflict_providers: list[Callable[[], str]] = []

        if loco_plugin is not None and hasattr(loco_plugin, "attach_servo"):
            loco_plugin.attach_servo(self)

    @staticmethod
    def _parse_bool(value, name: str) -> bool:
        if not isinstance(value, bool):
            raise TypeError(f"{name} must be a boolean")
        return value

    def _current_wall_ms(self) -> int:
        if self._wall_clock is not None:
            return int(self._wall_clock())
        return int(time.time() * 1000)

    def register_conflict_provider(self, provider: Callable[[], str]) -> None:
        """注册其他底盘/姿态占用检查器（返回非空字符串表示冲突原因）。"""
        with self._lock:
            self._conflict_providers.append(provider)

    # ── MCP tool schema ──────────────────────────────────────────────────────

    def get_tool(self) -> dict:
        return {
            "name": "loco_servo",
            "type": "actuator",
            "multiInstance": False,
            "description": (
                "T800 底盘连续速度伺服：订阅一路 motus.control/1 twist 指令流"
                f"（6 维，≤{self._expected_hz:g} Hz）并通过 /motion/body_vel_cmd "
                "驱动底盘。普通移动请用 loco，本卡片面向导航/策略流；默认开启空跑。"
            ),
            "inputSchema": {
                "type": "object",
                "properties": {
                    "action": {
                        "type": "string",
                        # config 仅用于画布/MCP 表单热更新；x-action-params 仅向 LLM 暴露 pause/resume。
                        "enum": ["start", "stop", "pause", "resume", "info", "config"],
                    },
                    "input_topic": {
                        "type": "string",
                        "description": "control/velocity 指令流话题",
                    },
                    "dry_run": {"type": "boolean"},
                    "rotate_only": {"type": "boolean"},
                    "require_standing": {"type": "boolean"},
                },
                "required": ["action"],
                # 与 R1 一致：不向 LLM 暴露 start/stop，避免模型停止后丢失画布连线。
                "x-action-params": {
                    "pause": {
                        "params": [],
                        "description": "立即发布零速度停止底盘并保持订阅；resume 可继续",
                    },
                    "resume": {
                        "params": [],
                        "description": "恢复接收新的速度指令",
                    },
                },
                "x-hooks": {
                    "on_interrupt_motion": {"action": "pause"},
                    "on_interrupt_all": {"action": "pause"},
                },
                "x-is-dangerous": True,
                "x-resource": ["base"],
            },
            "topic_in": [
                {
                    "format": "control/velocity",
                    "desc": "motus.control/1 twist，6 维 [vx,vy,vz,wx,wy,wz]",
                }
            ],
            "configSchema": {
                "type": "object",
                "properties": {
                    "dry_run": {
                        "type": "boolean",
                        "default": self._dry_run,
                        "scope": "instance",
                        "description": (
                            "空跑：照常接收、检查、计数并打日志，但不向 /motion/body_vel_cmd "
                            "发送真实速度。T800 首次接入导航流时默认开启，确认方向与量级后再关闭。"
                        ),
                    },
                    "rotate_only": {
                        "type": "boolean",
                        "default": self._rotate_only,
                        "scope": "instance",
                        "description": "只转不走：下发前将 vx / vy 清零，仅保留 vyaw。",
                    },
                    "require_standing": {
                        "type": "boolean",
                        "default": self._require_standing,
                        "scope": "instance",
                        "description": (
                            "要求机器人处于可行走 motion_state（rl_basic/walk/lower_body_balance）"
                            "且遥测新鲜才执行速度指令。"
                        ),
                    },
                },
            },
        }

    # ── bundle lifecycle ─────────────────────────────────────────────────────

    def start(self) -> None:
        """Bundle 启动钩子：只准备 Domain 69 发布器，绝不订阅或驱动底盘。"""
        if self._custom_publisher is not None or self._ros2 is None:
            return
        if self._body_pub is not None:
            return
        from interface_protocol.msg import BodyVelCmd
        from rclpy.node import Node
        from rclpy.qos import QoSProfile, ReliabilityPolicy

        node = Node("t800_loco_servo_pub", context=self._ros2.ctx_robot)
        qos = QoSProfile(depth=10, reliability=ReliabilityPolicy.RELIABLE)
        topic = self._config.get("topics", {}).get("body_velocity", "/motion/body_vel_cmd")
        pub = node.create_publisher(BodyVelCmd, topic, qos)
        self._ros2.executor_robot.add_node(node)
        with self._publish_lock:
            self._body_node = node
            self._body_pub = pub
            self._body_msg_type = BodyVelCmd

    def stop(self) -> None:
        """Bundle 停止钩子：先刹车拆流，再销毁 Domain 69 发布节点。"""
        self._stop()
        with self._publish_lock:
            node = self._body_node
            self._body_node = None
            self._body_pub = None
            self._body_msg_type = None
        if node is not None and self._ros2 is not None:
            with suppress(Exception):
                self._ros2.executor_robot.remove_node(node)
            with suppress(Exception):
                node.destroy_node()

    def halt(self) -> dict:
        """物理急停/中断入口：立即暂停并显式发布零速度；已暂停且已归零时幂等返回。"""
        with self._lock:
            was_running = self._running
            was_paused = self._paused
            had_output = self._active_target is not None or self._release_failed
            need_hold = (was_running and not was_paused) or had_output
            if was_running:
                self._paused = True
        if need_hold:
            ok = self._hold(force_hardware_zero=had_output)
            if not ok:
                return {
                    "state": "error",
                    "error": f"zero velocity release failed: {self._release_error}",
                    "release_failed": True,
                }
        return {"state": "paused" if was_running else "idle"}

    def motion_active(self) -> bool:
        """仅在零速释放失败（fail-closed）时阻塞全机新运动；正常运行时由显式抢占接管。"""
        with self._lock:
            return self._release_failed

    def is_streaming(self) -> bool:
        with self._lock:
            return self._running and not self._paused

    # ── MCP dispatch ─────────────────────────────────────────────────────────

    def dispatch(self, action: str, args: dict):
        if action == "config":
            return self._config_action(args)
        if action == "start":
            return self._start(args)
        if action == "stop":
            return self._stop()
        if action == "pause":
            return self._halt_action(True)
        if action == "resume":
            return self._halt_action(False)
        if action == "info":
            return self._info()
        return None

    def _config_action(self, args: dict) -> dict:
        """热切换三项运行时开关，仅更新本次显式传入的字段。"""
        changes: dict[str, bool] = {}
        for key in self._TOGGLES:
            if key not in args:
                continue
            value = args[key]
            if not isinstance(value, bool):
                return {
                    "ok": False,
                    "code": "INVALID_ARGUMENT",
                    "message": f"{key} must be a boolean",
                }
            changes[key] = value

        with self._sink_lock:
            with self._lock:
                was_running = self._running
                was_paused = self._paused
                was_dry_run = self._dry_run
                was_rotate_only = self._rotate_only
            entering_dry_run = changes.get("dry_run") is True and not was_dry_run
            leaving_dry_run = changes.get("dry_run") is False and was_dry_run
            enabling_rotate_only = (
                changes.get("rotate_only") is True and not was_rotate_only
            )

            # 从实机切回空跑，或运行中开启只转不走时，先发零刹停已下发速度。
            if (
                was_running
                and not was_paused
                and (entering_dry_run or (enabling_rotate_only and not was_dry_run))
                and not self._hold(force_hardware_zero=not was_dry_run)
            ):
                with self._lock:
                    self._paused = True
                    err = self._release_error
                return {
                    "ok": False,
                    "state": "error",
                    "code": "RELEASE_FAILED",
                    "message": f"无法停止当前底盘输出，配置未应用：{err}",
                    "release_failed": True,
                }

            with self._lock:
                changed: dict[str, bool] = {}
                for key, new_val in changes.items():
                    attr = f"_{key}"
                    if getattr(self, attr) != new_val:
                        changed[key] = new_val
                        setattr(self, attr, new_val)

                if (leaving_dry_run or entering_dry_run or enabling_rotate_only) and self._sink is not None:
                    self._sink.rebase([0.0] * DOF)
                    self._active_target = None
                    self._last_applied_at = None
                if leaving_dry_run:
                    self._barrier_ms = self._current_wall_ms()

                if changes.get("require_standing") is False:
                    self._posture_problem_text = ""

                state = (
                    "running"
                    if self._running and not self._paused
                    else "paused"
                    if self._running
                    else "idle"
                )

        if changed:
            print(
                f"[loco_servo] config changed while {state}: "
                + ", ".join(f"{k}={v}" for k, v in changed.items()),
                flush=True,
            )
        return {
            "ok": True,
            "state": state,
            **{key: getattr(self, f"_{key}") for key in self._TOGGLES},
        }

    def _start(self, args: dict) -> dict:
        topic = (args.get("input_topic") or "").strip()
        if not topic:
            topics = args.get("input_topics") or []
            topic = str(topics[0] if topics else "").strip()
        if not topic:
            return {
                "state": "error",
                "message": "缺少 input_topic —— 请在画布上把一路 control/velocity 源连到这张卡片",
            }

        conflict = self._chassis_conflict()
        if conflict:
            return {"state": "error", "message": conflict}

        if self._subscriber_opener is None and self._ros2 is None:
            return {"state": "error", "message": "没有 ROS 上下文，无法订阅"}

        with self._lock:
            need_recovery = self._release_failed
        if need_recovery and not self._hold(force_hardware_zero=True):
            with self._lock:
                err = self._release_error
            return {
                "state": "error",
                "message": f"上次零速释放未确认且重试失败，禁止启动：{err}",
                "release_failed": True,
            }

        if any(key in args for key in self._TOGGLES):
            cfg_res = self._config_action(args)
            if not cfg_res.get("ok"):
                return {
                    "state": "error",
                    "code": cfg_res.get("code", "INVALID_ARGUMENT"),
                    "message": cfg_res.get("message", "无效配置参数"),
                }

        sink = ControlSink(
            self._descriptor,
            self._apply,
            on_watchdog=self._on_watchdog_or_abort,
            on_abort=self._on_watchdog_or_abort,
            hold_on_command_expiry=True,
            clock=lambda: int(self._clock() * 1000),
            wall_clock=self._wall_clock,
        )
        sink.rebase([0.0] * DOF)

        with self._sink_lock, self._lock:
            if self._running:
                return {
                    "state": "error",
                    "message": f"已经在运行（{self._input_topic}）",
                }
            self._sink = sink
            self._input_topic = topic
            self._running = True
            self._paused = False
            self._barrier_ms = self._current_wall_ms()
            self._active_target = None
            self._last_applied_at = None
            self._suppressed = 0
            self._applied = 0
            self._dry_run_commands = 0
            self._last_dry_run_moving = None
            self._published = 0
            self._holds = 0
            self._refused = 0
            self._publish_errors = 0
            self._last_publish_error = ""
            self._stop_failures = 0
            self._posture_problem_text = ""
            self._posture_checked_at = float("-inf")
            self._last_command = None

        try:
            self._open(topic)
            self._start_repeat_thread()
        except Exception as exc:  # noqa: BLE001
            self._teardown_subscription()
            self._stop_repeat_thread()
            with self._lock:
                self._running = False
                self._sink = None
                self._input_topic = ""
            return {"state": "error", "message": f"启动失败: {exc}"}

        print(
            f"[loco_servo] streaming from {topic} (dry_run={self._dry_run})",
            flush=True,
        )
        return {
            "state": "running",
            "input": topic,
            "dry_run": self._dry_run,
            "rotate_only": self._rotate_only,
            "require_standing": self._require_standing,
            "control_interface": self._interface(),
        }

    def _halt_action(self, halted: bool) -> dict:
        with self._sink_lock:
            with self._lock:
                if not self._running:
                    return {"state": "idle", "message": "卡片未在运行"}
                need_retry_release = (not halted) and self._release_failed
            if not halted:
                conflict = self._chassis_conflict()
                if conflict:
                    return {"state": "error", "message": conflict}
                if need_retry_release and not self._hold(force_hardware_zero=True):
                    with self._lock:
                        err = self._release_error
                    return {
                        "state": "error",
                        "message": f"上次零速释放未确认且重试失败：{err}",
                        "release_failed": True,
                    }
            with self._lock:
                if not self._running:
                    return {"state": "idle", "message": "卡片未在运行"}
                if not halted:
                    if self._sink is not None:
                        self._sink.rebase([0.0] * DOF)
                    self._barrier_ms = self._current_wall_ms()
                self._paused = bool(halted)
                topic = self._input_topic
            if halted:
                ok = self._hold()
                if not ok:
                    with self._lock:
                        err = self._release_error
                    return {
                        "state": "error",
                        "error": f"zero velocity release failed: {err}",
                        "release_failed": True,
                        "input": topic,
                    }
                with self._lock:
                    if self._sink is not None:
                        self._sink.rebase([0.0] * DOF)
        return {
            "state": "paused" if halted else "running",
            "input": topic,
        }

    def _stop(self) -> dict:
        with self._lock:
            was_running = self._running
            had_release_failure = self._release_failed
            if not was_running and not had_release_failure:
                return {"state": "idle"}
            self._paused = True

        # 先刹停底盘，再拆除订阅与刷新线程，避免拆流窗口继续滑行。
        stop_ok = self._hold(force_hardware_zero=had_release_failure)
        self._stop_repeat_thread()
        self._teardown_subscription()

        with self._sink_lock, self._lock:
            self._running = False
            self._paused = False
            self._sink = None
            self._active_target = None
            self._last_applied_at = None

        if not stop_ok:
            return {
                "state": "error",
                "error": f"zero velocity release failed: {self._release_error}",
                "release_failed": True,
            }
        return {"state": "idle"}

    def _info(self) -> dict:
        with self._lock:
            state = (
                "error"
                if self._release_failed
                else (
                    "running"
                    if self._running and not self._paused
                    else "paused"
                    if self._running
                    else "idle"
                )
            )
            return {
                "state": state,
                "input": self._input_topic,
                "dry_run": self._dry_run,
                "rotate_only": self._rotate_only,
                "require_standing": self._require_standing,
                "suppressed_translations": self._suppressed,
                "applied": self._applied,
                "dry_run_commands": self._dry_run_commands,
                "published": self._published,
                "holds": self._holds,
                "refused": self._refused,
                "publish_errors": self._publish_errors,
                "last_publish_error": self._last_publish_error,
                "stop_failures": self._stop_failures,
                "release_failed": self._release_failed,
                "release_error": self._release_error,
                "posture_problem": self._posture_problem_text,
                "last": self._last_command,
                "control_interface": self._interface(),
            }

    def _interface(self) -> dict:
        out = dict(self._descriptor_raw)
        if self._dry_run:
            out["dry_run"] = True
        if self._rotate_only:
            out["rotate_only"] = True
        return out

    # ── arbitration & posture gate ───────────────────────────────────────────

    def _chassis_conflict(self) -> str:
        if self._loco is not None:
            motion_active = getattr(self._loco, "motion_active", None)
            if callable(motion_active) and motion_active():
                return (
                    "loco 卡片正在驱动底盘 —— 两张卡片同时写 /motion/body_vel_cmd "
                    "会互相冲突，请先调用 loco 的 stop_move。"
                )
        with self._lock:
            providers = list(self._conflict_providers)
        for provider in providers:
            try:
                reason = provider()
            except Exception as exc:  # noqa: BLE001
                return f"底盘互斥检查失败（fail-closed）：{exc}"
            if reason:
                return reason
        return ""

    def _posture_problem(self, *, force: bool = True) -> str:
        """按命令执行时实时检查 T800 运动状态与遥测新鲜度（严格遵循 StatePlugin stale）。"""
        now = self._clock()
        with self._lock:
            if not self._require_standing:
                self._posture_problem_text = ""
                self._posture_checked_at = now
                return ""
            if not force and (now - self._posture_checked_at) < POSTURE_CACHE_SEC:
                return self._posture_problem_text
            state = self._state

        if state is None:
            problem = "未连接 StatePlugin，无法核验 motion_state"
            with self._lock:
                self._posture_problem_text = problem
                self._posture_checked_at = now
            return problem

        snapshot = None
        if hasattr(state, "dispatch"):
            try:
                snapshot = state.dispatch("motion_state", {})
            except Exception as exc:  # noqa: BLE001
                problem = f"读取 motion_state 失败（{exc}）"
                with self._lock:
                    self._posture_problem_text = problem
                    self._posture_checked_at = now
                return problem

        if isinstance(snapshot, dict):
            task = str(snapshot.get("current_motion_task") or "").strip()
            stale = bool(snapshot.get("stale", False))
            if stale or not task or snapshot.get("state") == "no_data":
                problem = "读不到新鲜的 motion_state 遥测（缺失或已过期），拒绝下发速度指令"
                with self._lock:
                    self._posture_problem_text = problem
                    self._posture_checked_at = now
                return problem
        else:
            try:
                task, _ = state.current_motion()
                task = str(task or "").strip()
            except Exception as exc:  # noqa: BLE001
                problem = f"读取 motion_state 失败（{exc}）"
                with self._lock:
                    self._posture_problem_text = problem
                    self._posture_checked_at = now
                return problem
            if not task:
                problem = "当前 motion_state 未知，拒绝下发速度指令"
                with self._lock:
                    self._posture_problem_text = problem
                    self._posture_checked_at = now
                return problem

        if task not in WALK_MOTION_STATES:
            problem = (
                f"机器人当前 motion_state={task}，不在可行走状态 {WALK_MOTION_STATES}，"
                "不执行速度指令。请先切换到行走/下肢平衡状态"
            )
        else:
            problem = ""
        with self._lock:
            self._posture_problem_text = problem
            self._posture_checked_at = now
        return problem

    def pause_for_explicit_command(self, reason: str = "") -> bool:
        """由显式底盘/姿态卡片在执行前调用：显式人控指令优先于运行中的策略流。"""
        with self._lock:
            if not self._running or self._paused:
                had_output = self._active_target is not None or self._release_failed
                was_active_stream = False
            else:
                self._paused = True
                had_output = False
                was_active_stream = True
        if not was_active_stream:
            if had_output:
                self._hold(force_hardware_zero=True)
            return False
        self._hold()
        suffix = f": {reason}" if reason else ""
        print(f"[loco_servo] paused by explicit command{suffix}", flush=True)
        return True

    # ── Domain 42 subscription & Domain 69 repeat publisher ──────────────────

    def _open(self, topic: str) -> None:
        if self._subscriber_opener is not None:
            node, ticker = self._subscriber_opener(topic)
            with self._lock:
                self._sub_node = node
                self._ticker = ticker
            return

        from rclpy.node import Node
        from std_msgs.msg import String

        node = Node(
            f"t800_loco_servo_in_{abs(hash(topic)) % 100000}",
            context=self._ros2.ctx_core,
        )
        node.create_subscription(String, topic, self._on_message, 1)
        ticker = node.create_timer(self._watchdog_ms / 2000.0, self._tick)
        self._ros2.executor_core.add_node(node)
        with self._lock:
            self._sub_node = node
            self._ticker = ticker

    def _teardown_subscription(self) -> None:
        with self._lock:
            node, ticker = self._sub_node, self._ticker
            self._sub_node = None
            self._ticker = None
        if ticker is not None and node is not None and hasattr(node, "destroy_timer"):
            with suppress(Exception):
                node.destroy_timer(ticker)
        if node is not None:
            if self._ros2 is not None and hasattr(self._ros2, "executor_core"):
                with suppress(Exception):
                    self._ros2.executor_core.remove_node(node)
            if hasattr(node, "destroy_node"):
                with suppress(Exception):
                    node.destroy_node()

    def _start_repeat_thread(self) -> None:
        stop_event = threading.Event()
        thread = threading.Thread(
            target=self._repeat_loop,
            args=(stop_event,),
            daemon=True,
            name="t800-loco-servo-pub",
        )
        with self._lock:
            self._repeat_stop = stop_event
            self._repeat_thread = thread
        thread.start()

    def _stop_repeat_thread(self) -> None:
        with self._lock:
            stop_event = self._repeat_stop
            thread = self._repeat_thread
            self._repeat_thread = None
        stop_event.set()
        if thread is not None and thread is not threading.current_thread():
            thread.join(timeout=1.0)

    def _repeat_loop(self, stop_event: threading.Event) -> None:
        period = 1.0 / self._repeat_hz
        watchdog_sec = self._watchdog_ms / 1000.0
        while not stop_event.wait(period):
            with self._lock:
                if not self._running or self._paused or self._dry_run:
                    continue
                target = self._active_target
                applied_at = self._last_applied_at
                sink = self._sink
            if target is None:
                continue
            if applied_at is not None and (self._clock() - applied_at) > watchdog_sec:
                if sink is not None:
                    self._tick()
                else:
                    self._hold()
                continue
            posture = self._posture_problem(force=False)
            if posture:
                self._refuse_posture(posture)
                continue
            self._emit_active_target(target)

    def _on_message(self, message) -> None:
        try:
            raw = message.data if hasattr(message, "data") else message
            command = json.loads(raw) if isinstance(raw, str) else raw
        except Exception:  # noqa: BLE001
            return  # 单条畸形消息不能击垮持续控制流
        if not isinstance(command, dict):
            return
        with self._sink_lock:
            with self._lock:
                sink = self._sink
                paused = self._paused
                barrier_ms = self._barrier_ms
                refused_before = self._refused
            if sink is None or paused:
                return
            stamp = command.get("stamp_ms")
            if (
                barrier_ms
                and isinstance(stamp, (int, float))
                and not isinstance(stamp, bool)
                and math.isfinite(stamp)
                and stamp < barrier_ms
            ):
                with self._lock:
                    self._last_command = {
                        "verdict": "DROPPED",
                        "reason": "command predates session/resume barrier",
                        "at": time.time(),
                    }
                return
            outcome = sink.submit(command)
            with self._lock:
                posture_refused = self._refused > refused_before
                if outcome is not None and getattr(outcome, "verdict", None) is not None:
                    verdict_name = str(getattr(outcome.verdict, "name", outcome.verdict))
                    if not (posture_refused and verdict_name in ("APPLIED", "CLAMPED")):
                        self._last_command = {
                            "verdict": verdict_name,
                            "reason": getattr(outcome, "reason", ""),
                            "at": time.time(),
                        }
            if posture_refused:
                sink.rebase([0.0] * DOF)

    def _tick(self) -> None:
        with self._sink_lock:
            with self._lock:
                sink = self._sink
                paused = self._paused
            if sink is not None and not paused:
                sink.tick()

    def _on_watchdog_or_abort(self, *_args) -> None:
        self._hold()
        with self._lock:
            sink = self._sink
        if sink is not None:
            sink.rebase([0.0] * DOF)

    def _refuse_posture(self, posture: str) -> None:
        had_active = False
        with self._lock:
            had_active = self._active_target is not None
            self._refused += 1
            count = self._refused
            self._last_command = {
                "verdict": "REFUSED",
                "reason": posture,
                "at": time.time(),
            }
        if count == 1 or count % 100 == 0:
            print(f"[loco_servo] 拒绝执行（第 {count} 条）：{posture}", flush=True)
        if had_active:
            self._hold()

    def _apply(self, values, _gripper=None) -> None:
        vx, vy, wz = float(values[0]), float(values[1]), float(values[5])

        with self._lock:
            if not self._running or self._paused:
                return
            rotate_only = self._rotate_only
            dry_run = self._dry_run

        if rotate_only and (vx != 0.0 or vy != 0.0):
            with self._lock:
                if self._suppressed == 0:
                    print(
                        f"[loco_servo] rotate_only: 抑制平移 vx={vx:+.3f} "
                        f"vy={vy:+.3f}，只执行 vyaw={wz:+.3f}",
                        flush=True,
                    )
                self._suppressed += 1
            vx = 0.0
            vy = 0.0

        posture = self._posture_problem()
        if posture:
            self._refuse_posture(posture)
            return

        with self._lock:
            self._refused = 0
            self._applied += 1

        if dry_run:
            moving = vx != 0.0 or vy != 0.0 or wz != 0.0
            with self._lock:
                self._dry_run_commands += 1
                count = self._dry_run_commands
                transition = moving != self._last_dry_run_moving
                self._last_dry_run_moving = moving
            if count == 1 or transition or count % 100 == 0:
                print(
                    f"[loco_servo] DRY RUN BodyVelCmd(vx={vx:+.3f}, vy={vy:+.3f}, "
                    f"vyaw={wz:+.3f}) (count={count})",
                    flush=True,
                )
            return

        is_zero = vx == 0.0 and vy == 0.0 and wz == 0.0
        with self._publish_lock:
            with self._lock:
                if not self._running or self._paused or self._dry_run:
                    return
                if is_zero:
                    self._active_target = None
                    self._last_applied_at = None
                else:
                    self._active_target = (vx, vy, wz)
                    self._last_applied_at = self._clock()
            self._publish_velocity_locked(vx, vy, wz, is_stop=is_zero)

    def _emit_active_target(self, expected_target: tuple[float, float, float]) -> None:
        with self._publish_lock:
            with self._lock:
                if (
                    not self._running
                    or self._paused
                    or self._dry_run
                    or self._active_target != expected_target
                ):
                    return
                vx, vy, wz = self._active_target
            self._publish_velocity_locked(vx, vy, wz, is_stop=False)

    def _hold(self, *, force_hardware_zero: bool = False) -> bool:
        """看门狗、abort、暂停、停止或切空跑时统一刹停底盘。"""
        with self._lock:
            self._holds += 1
            dry_run = self._dry_run
            had_active = self._active_target is not None or self._release_failed

        if dry_run and not force_hardware_zero and not had_active:
            print("[loco_servo] DRY RUN BodyVelCmd(0, 0, 0)", flush=True)
            return True

        with self._publish_lock:
            with self._lock:
                self._active_target = None
                self._last_applied_at = None
            return self._publish_velocity_locked(0.0, 0.0, 0.0, is_stop=True)

    def _publish_velocity_locked(
        self, vx: float, vy: float, wz: float, *, is_stop: bool
    ) -> bool:
        """在 `_publish_lock` 内执行一次底盘速度发布，并维护失败计数与 fail-closed 状态。"""
        try:
            if self._custom_publisher is not None:
                self._custom_publisher(vx, vy, wz)
            else:
                if self._body_pub is None or self._body_msg_type is None or self._body_node is None:
                    raise RuntimeError("loco_servo body velocity publisher is not initialized")
                msg = self._body_msg_type()
                msg.header.stamp = self._body_node.get_clock().now().to_msg()
                msg.header.frame_id = "body"
                msg.linear_velocity = [vx, vy]
                msg.yaw_velocity = wz
                self._body_pub.publish(msg)
        except Exception as exc:  # noqa: BLE001
            err = str(exc)
            with self._lock:
                if is_stop:
                    self._stop_failures += 1
                    self._release_failed = True
                    self._release_error = err
                    count = self._stop_failures
                else:
                    self._publish_errors += 1
                    self._last_publish_error = err
                    count = self._publish_errors
            if is_stop:
                print(
                    f"[loco_servo] 零速释放失败（第 {count} 次）：{err}",
                    flush=True,
                )
            elif count == 1 or count % 100 == 0:
                print(
                    f"[loco_servo] 速度发布失败（第 {count} 次）：{err}",
                    flush=True,
                )
            return False

        with self._lock:
            self._published += 1
            if is_stop:
                self._release_failed = False
                self._release_error = ""
            elif self._publish_errors:
                print(
                    f"[loco_servo] 速度发布恢复（此前失败 {self._publish_errors} 次）",
                    flush=True,
                )
                self._publish_errors = 0
                self._last_publish_error = ""
        return True
