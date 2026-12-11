#!/usr/bin/env python3
"""
loco_servo.py — Unitree G1 guarded velocity-stream actuator (`control/velocity`).

Subscribes to a `motus.control/1` twist stream (e.g. `/actucore/navi/cmd`),
validates every command through `common.control.ControlSink` (schema, freshness,
step clamp, hard limits, 300ms watchdog), and forwards bounded-duration velocity
commands to G1's `LocoClient.SetVelocity(vx, vy, wz, duration)`.

Safety properties:
  * **Bounded velocity duration (`0.5s`)**: never sends the SDK's 10-day
    `continuous_move=True` command. Even if this container crashes or is killed,
    G1's onboard controller stops locomotion once the short duration expires.
  * **300ms software watchdog + serialized SDK lock**: watchdog, pause, stop,
    and zero-velocity commands increment an epoch and acquire `_sdk_lock` before
    calling `StopMove()`, guaranteeing no stale in-flight `SetVelocity` can land
    after a stop.
  * **`dry_run: true` by default**: wiring and starting the card never moves
    hardware until an operator explicitly disables `dry_run`.
  * **Standing FSM admission**: requires fresh `rt/sportmodestate` in
    `LOCO_STATES` (500/501/801/802) when `require_standing` is enabled.
"""
from __future__ import annotations

import json
import math
import threading
import time

from common.control import ControlSink, parse_descriptor

AXIS_NAMES = ["vx", "vy", "vz", "wx", "wy", "wz"]
DEFAULT_EXPECTED_HZ = 10.0
MAX_HZ = 20.0
WATCHDOG_MS = 300
MAX_OBS_AGE_MS = 500
DEFAULT_CMD_DURATION_S = 0.5
STANDING_FSMS = frozenset((500, 501, 801, 802))
FSM_MAX_AGE_S = 1.0

# Measured on G1 (54 cm overall shoulder/chassis width -> 0.27 m half-width).
FOOTPRINT_HALF_WIDTH_M = 0.27
FOOTPRINT_HALF_LENGTH_M = 0.12
FOOTPRINT_HEIGHT_M = 1.32

# SI acceleration limits (m/s^2 and rad/s^2); divided by expected_hz in
# build_descriptor() to obtain per-step deltas (floored at standstill deadband).
VX_ACCEL_MPS2 = 1.5
VY_ACCEL_MPS2 = 1.0
WZ_ACCEL_RADPS2 = 2.5
PINNED_ACCEL = 1e-6

DEFAULT_MIN_VX = 0.15
DEFAULT_MIN_VY = 0.15
DEFAULT_MIN_WZ = 0.25
DEFAULT_MIN_VX_MOVING = 0.10
DEFAULT_MIN_VY_MOVING = 0.10
DEFAULT_MIN_WZ_MOVING = 0.10


def _step_limit(accel_per_s2: float, expected_hz: float, floor: float) -> float:
    """Convert SI acceleration to per-step delta at expected_hz, floored at deadband."""
    per_step = float(accel_per_s2) / float(expected_hz)
    return max(per_step, float(floor))


def create_servo_client(client_cls, timeout_s: float = 0.05):
    """Initialize a G1 LocoClient and then apply the bounded RPC timeout.

    `Init()` resets the SDK timeout to 5.0 s, so `SetTimeout()` must run after `Init()`.
    """
    client = client_cls()
    client.Init()
    client.SetTimeout(float(timeout_s))
    return client


def build_descriptor(expected_hz: float = DEFAULT_EXPECTED_HZ, *,
                     min_vx: float = DEFAULT_MIN_VX,
                     min_wz: float = DEFAULT_MIN_WZ,
                     footprint_half_width: float = FOOTPRINT_HALF_WIDTH_M,
                     footprint_source: str = "measured") -> dict:
    """Authoritative motus.control/1 descriptor for Unitree G1 base twist."""
    if not math.isfinite(expected_hz) or expected_hz <= 0.0:
        raise ValueError(f"expected_hz must be positive, got {expected_hz}")
    return {
        "control_interface": "motus.control/1",
        "mode": "twist",
        "dof": 6,
        "joint_names": list(AXIS_NAMES),
        "units": {"linear": "m/s", "angular": "rad/s", "time": "s"},
        "limits": {
            "lower": [-0.5, -0.3, 0.0, 0.0, 0.0, -1.0],
            "upper": [0.6, 0.3, 0.0, 0.0, 0.0, 1.0],
            "max_delta_per_step": [
                _step_limit(VX_ACCEL_MPS2, expected_hz, min_vx),
                _step_limit(VY_ACCEL_MPS2, expected_hz, DEFAULT_MIN_VY),
                PINNED_ACCEL, PINNED_ACCEL, PINNED_ACCEL,
                _step_limit(WZ_ACCEL_RADPS2, expected_hz, min_wz),
            ],
            "min_magnitude": [float(min_vx), DEFAULT_MIN_VY, 0.0, 0.0, 0.0, float(min_wz)],
            "min_magnitude_moving": [
                min(DEFAULT_MIN_VX_MOVING, float(min_vx)),
                DEFAULT_MIN_VY_MOVING,
                0.0, 0.0, 0.0,
                min(DEFAULT_MIN_WZ_MOVING, float(min_wz)),
            ],
            # Explicit zero on any velocity axis must bypass max_delta_per_step
            # slew clamping so a single stop command brakes immediately.
            "zero_immediate": True,
        },
        "footprint": {
            "shape": "box",
            "half_width": float(footprint_half_width),
            "half_length": FOOTPRINT_HALF_LENGTH_M,
            "front": FOOTPRINT_HALF_LENGTH_M,
            "rear": FOOTPRINT_HALF_LENGTH_M,
            "height": FOOTPRINT_HEIGHT_M,
            "source": str(footprint_source),
            "arms": "at-rest",
        },
        "groups": [
            {"name": "base_linear", "offset": 0, "count": 3,
             "unit": "m/s", "resource": "base"},
            {"name": "base_angular", "offset": 3, "count": 3,
             "unit": "rad/s", "resource": "base"},
        ],
        "frame": "base_link",
        "rate": {
            "max_hz": MAX_HZ,
            "expected_hz": expected_hz,
            "watchdog_ms": WATCHDOG_MS,
            "max_obs_age_ms": MAX_OBS_AGE_MS,
        },
        "force_torque": None,
    }


class G1LocoServoPlugin:
    PREFIX = "loco_servo"
    _TOGGLES = ("dry_run", "rotate_only", "require_standing")

    def __init__(self, plugin_cfg: dict, namespace: str, executor,
                 loco_client, fsm_reader, can_start=None):
        cfg = dict(plugin_cfg or {})
        self._namespace = namespace
        self._executor = executor
        self._client = loco_client
        self._fsm_reader = fsm_reader
        self._can_start = can_start

        self._expected_hz = float(cfg.get("expected_hz", DEFAULT_EXPECTED_HZ))
        if not math.isfinite(self._expected_hz) or not (0 < self._expected_hz <= MAX_HZ):
            raise ValueError(f"loco_servo.expected_hz must be in (0, {MAX_HZ}]")
        self._cmd_duration_s = float(cfg.get("cmd_duration_s", DEFAULT_CMD_DURATION_S))
        if not math.isfinite(self._cmd_duration_s) or not (0.15 <= self._cmd_duration_s <= 1.0):
            raise ValueError("loco_servo.cmd_duration_s must be in [0.15, 1.0]")

        self._min_vx = float(cfg.get("min_vx", DEFAULT_MIN_VX))
        self._min_wz = float(cfg.get("min_wz", DEFAULT_MIN_WZ))
        if not (math.isfinite(self._min_vx) and 0.0 <= self._min_vx <= 0.6):
            raise ValueError("loco_servo.min_vx must be in [0.0, 0.6]")
        if not (math.isfinite(self._min_wz) and 0.0 <= self._min_wz <= 1.0):
            raise ValueError("loco_servo.min_wz must be in [0.0, 1.0]")

        self._dry_run = bool(cfg.get("dry_run", True))
        self._rotate_only = bool(cfg.get("rotate_only", False))
        self._require_standing = bool(cfg.get("require_standing", True))

        self._descriptor_raw = build_descriptor(
            self._expected_hz,
            min_vx=self._min_vx,
            min_wz=self._min_wz,
            footprint_half_width=float(cfg.get("footprint_half_width", FOOTPRINT_HALF_WIDTH_M)),
            footprint_source=str(cfg.get("footprint_source", "measured")),
        )
        self._descriptor = parse_descriptor(self._descriptor_raw)

        self._lock = threading.RLock()
        self._sdk_lock = threading.Lock()
        self._epoch = 0

        self._sink: ControlSink | None = None
        self._sub_node = None
        self._state_pub = None
        self._ticker = None
        self._state_topic = f"/{self._namespace}/loco_servo/state"
        self._running = False
        self._paused = False
        self._shutdown = False
        self._input_topic = ""

        self._applied = 0
        self._holds = 0
        self._refused = 0
        self._sdk_errors = 0
        self._suppressed_translations = 0
        self._last_ret: int | None = None
        self._last_stop_ret: int | None = None
        self._last_command: dict | None = None
        self._last_twist: tuple[float, float, float] | None = None
        self._active_motion = False
        self._watchdog_held = False
        self._apply_rejected_posture = False
        self._sdk_err_streak = 0
        self._stop_err_streak = 0
        self._fsm_problem = ""

    # ── bundle lifecycle (deliberately inert on boot) ────────────────────────

    def start(self):
        """Do not subscribe or drive motors on container boot."""
        pass

    def stop(self):
        with self._lock:
            self._shutdown = True
        self._stop()

    # ── MCP tool schema & dispatch ───────────────────────────────────────────

    def get_tool(self) -> dict:
        return {
            "name": "loco_servo",
            "type": "actuator",
            "multiInstance": False,
            "description": (
                "G1 底盘连续速度伺服（control/velocity）：接收 navi 等策略发来的 "
                "motus.control/1 twist 流，经 ControlSink 限幅、300ms 看门狗与有界短时长 "
                "SetVelocity 下发给底盘。默认开启 dry_run 空跑，确认决策正常后再关闭。"
            ),
            "inputSchema": {
                "type": "object",
                "properties": {
                    "action": {
                        "type": "string",
                        "enum": ["start", "stop", "pause", "resume", "info", "config"],
                    },
                    "input_topic": {
                        "type": "string",
                        "description": "control/velocity 指令流话题（如 /actucore/navi/cmd）",
                    },
                    "dry_run": {
                        "type": "boolean",
                        "description": "空跑模式：只校验和计数，不向底盘 SDK 发送运动指令",
                    },
                    "rotate_only": {
                        "type": "boolean",
                        "description": "仅原地转向：将 vx/vy 清零，只执行 wz",
                    },
                    "require_standing": {
                        "type": "boolean",
                        "description": "要求 G1 处于站立主运控状态（FSM 500/501/801/802）才允许执行",
                    },
                    "confirm": {
                        "type": "boolean",
                        "description": "关闭 dry_run（启用真实底盘运动）或关闭 require_standing 时必须显式传 true",
                    },
                },
                "required": ["action"],
                "x-action-params": {
                    "start": {
                        "params": ["input_topic", "dry_run", "rotate_only", "require_standing", "confirm"],
                        "description": "订阅 control/velocity 指令流并启动底盘速度伺服（关闭 dry_run 须传 confirm=true）",
                    },
                    "stop": {
                        "params": [],
                        "description": "停稳底盘并取消订阅，退回空闲态",
                    },
                    "info": {"params": [], "description": "查看当前状态、已执行计数、实时 FSM 姿态与安全开关"},
                    "pause": {"params": [], "description": "立即停稳底盘并暂停消费指令流"},
                    "resume": {"params": [], "description": "恢复消费指令流"},
                    "config": {
                        "params": ["dry_run", "rotate_only", "require_standing", "confirm"],
                        "description": "更新安全开关；关闭 dry_run 或 require_standing 必须显式传 confirm=true",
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
                {"format": "control/velocity",
                 "desc": "motus.control/1 twist [vx, vy, vz, wx, wy, wz]"},
            ],
            "topic_out": [
                {"topic": self._state_topic,
                 "format": "data/json",
                 "desc": "loco_servo 实时状态流（state / dry_run / applied / last_twist / fsm）"},
            ],
            "configSchema": {
                "type": "object",
                "properties": {
                    "dry_run": {
                        "type": "boolean", "default": True,
                        "title": "空跑模式 (dry_run)",
                        "description": "开启时只校验和计数，不向底盘 SDK 发送任何运动指令",
                        "scope": "instance",
                    },
                    "rotate_only": {
                        "type": "boolean", "default": False,
                        "title": "仅转向模式 (rotate_only)",
                        "description": "开启时强制 vx=vy=0，只允许原地转向 wz",
                        "scope": "instance",
                    },
                    "require_standing": {
                        "type": "boolean", "default": True,
                        "title": "要求站立运控态 (require_standing)",
                        "description": "校验 G1 FSM 处于可走运控状态（500/501/801/802）才执行",
                        "scope": "instance",
                    },
                    "confirm": {
                        "type": "boolean", "default": False,
                        "title": "确认启用真实底盘运动 (confirm)",
                        "description": "关闭 dry_run 或 require_standing 时必须同时勾选确认",
                        "scope": "instance",
                    },
                },
            },
        }

    def dispatch(self, action: str, args: dict):
        if action == "info":
            return self._info()
        if action == "start":
            return self._start(args)
        if action == "stop":
            return self._stop()
        if action == "pause":
            return self._halt(True)
        if action == "resume":
            return self._halt(False)
        if action == "config":
            return self._config(args)
        return None

    # ── actions ──────────────────────────────────────────────────────────────

    def _apply_toggles(self, args: dict) -> dict | None:
        changed = {}
        for key in self._TOGGLES:
            if key in args and args[key] is not None:
                if not isinstance(args[key], bool):
                    return {"error": f"{key} 必须是布尔值", "code": "INVALID_ARGUMENT"}
                changed[key] = args[key]
        if "confirm" in args and args["confirm"] is not None and not isinstance(args["confirm"], bool):
            return {"error": "confirm 必须是布尔值", "code": "INVALID_ARGUMENT"}
        if not changed:
            return None
        need_stop = False
        enabled_live = False
        with self._lock:
            dangerous_transition = (
                (changed.get("dry_run") is False and self._dry_run)
                or (changed.get("require_standing") is False and self._require_standing)
            )
            if dangerous_transition and args.get("confirm") is not True:
                return {
                    "error": "关闭 dry_run 或姿态保护会启用真实底盘运动或移除站立准入门，必须显式提供 confirm=true",
                    "code": "CONFIRM_REQUIRED",
                }
            if "dry_run" in changed:
                if not self._dry_run and changed["dry_run"] and self._running:
                    need_stop = True
                if self._dry_run and not changed["dry_run"]:
                    enabled_live = True
                self._dry_run = changed["dry_run"]
            if "rotate_only" in changed:
                self._rotate_only = changed["rotate_only"]
            if "require_standing" in changed:
                self._require_standing = changed["require_standing"]
        if enabled_live:
            print("[loco_servo] live control enabled (dry_run=False, confirmed)", flush=True)
        if need_stop:
            # Switching live -> dry_run while running should actively brake first.
            self._hold(force_live=True)
            self._rebase_zero()
        return changed

    def _status_summary(self) -> dict:
        posture_problem = self._posture_problem()
        fsm_snapshot = {}
        try:
            raw_fsm = self._fsm_reader() or {}
            if "fsm_id" in raw_fsm:
                fsm_snapshot = {
                    "fsm_id": raw_fsm.get("fsm_id"),
                    "age_s": round(time.time() - raw_fsm["ts"], 2) if isinstance(raw_fsm.get("ts"), (int, float)) else None,
                }
        except Exception:
            fsm_snapshot = {}
        with self._lock:
            state = ("paused" if self._paused else "running") if self._running else "idle"
            return {
                "state": state,
                "input": self._input_topic,
                "dry_run": self._dry_run,
                "rotate_only": self._rotate_only,
                "require_standing": self._require_standing,
                "applied": self._applied,
                "holds": self._holds,
                "refused": self._refused,
                "sdk_errors": self._sdk_errors,
                "suppressed_translations": self._suppressed_translations,
                "last_twist": list(self._last_twist) if self._last_twist else None,
                "fsm": fsm_snapshot,
                "posture_problem": posture_problem,
                "last": self._last_command,
            }

    def _config(self, args: dict) -> dict:
        changed = self._apply_toggles(args)
        if isinstance(changed, dict) and "error" in changed:
            summary = self._status_summary()
            return {
                "ok": False,
                "state": summary["state"],
                "code": changed.get("code", "INVALID_ARGUMENT"),
                "message": changed["error"],
                "dry_run": summary["dry_run"],
                "require_standing": summary["require_standing"],
            }
        self._publish_state()
        return {
            "ok": True,
            "status": "configured",
            "config": changed or {},
            **self._status_summary(),
        }

    def _start(self, args: dict) -> dict:
        toggle_res = self._apply_toggles(args)
        if isinstance(toggle_res, dict) and "error" in toggle_res:
            return {
                "ok": False,
                "state": "error",
                "code": toggle_res.get("code", "INVALID_ARGUMENT"),
                "message": toggle_res["error"],
            }

        topic = (args.get("input_topic") or "").strip()
        if not topic:
            topics = args.get("input_topics") or []
            if topics:
                topic = str(topics[0] or "").strip()
        if not topic:
            return {"state": "error", "message": "缺少 input_topic，请在画布上将 control/velocity 连入 loco_servo"}

        busy_reason = self._check_base_available()
        if busy_reason:
            return {"state": "error", "message": busy_reason}

        with self._lock:
            if self._shutdown:
                return {"state": "error", "message": "驱动正在关闭"}
            if self._running:
                if topic == self._input_topic:
                    return self._start_reply()
                # Rewiring to a new topic: tear down old subscription first.
                old_node, old_ticker = self._sub_node, self._ticker
                self._sub_node = self._ticker = self._sink = None
                self._running = self._paused = False
                self._epoch += 1
            else:
                old_node = old_ticker = None

        if old_node is not None:
            self._hold()
            self._close_node(old_node, old_ticker)

        with self._lock:
            self._epoch += 1
            self._input_topic = topic
            self._paused = False
            self._watchdog_held = False
            self._sink = ControlSink(
                self._descriptor,
                apply=self._apply,
                on_watchdog=self._on_watchdog,
                on_abort=self._on_abort,
                hold_on_command_expiry=True,
            )
            try:
                self._open(topic)
            except Exception as exc:
                self._sink = None
                self._input_topic = ""
                return {"state": "error", "message": f"订阅 {topic} 失败：{exc}"}
            self._running = True
            return self._start_reply()

    def _start_reply(self) -> dict:
        summary = self._status_summary()
        return {
            **summary,
            # Actuator lifecycle contract: `start` returns state="ready", `stop` returns state="idle".
            "state": "ready",
            "stream_state": summary["state"],
            "cmd_duration_s": self._cmd_duration_s,
            "topic_out": [
                {"topic": self._state_topic, "format": "data/json"},
            ],
            "control_interface": self._interface(),
        }

    def _check_base_available(self) -> str:
        if self._can_start is None:
            return ""
        try:
            verdict = self._can_start()
        except Exception as exc:
            return f"底盘仲裁状态不可读：{exc}"
        if isinstance(verdict, dict) and verdict.get("available") is False:
            reason = verdict.get("reason") or verdict.get("state") or "底盘正被显式运动占用"
            return f"无法启动 loco_servo：{reason}"
        return ""

    def _halt(self, halted: bool) -> dict:
        if not halted:
            busy_reason = self._check_base_available()
            if busy_reason:
                return {"state": "error", "message": busy_reason}
        resumed = False
        with self._lock:
            if self._shutdown and not halted:
                return {"state": "error", "message": "驱动正在关闭"}
            if not self._running:
                return {"state": "idle", "message": "卡片未在运行"}
            if not halted and self._paused:
                resumed = True
            self._paused = bool(halted)
            if halted:
                self._epoch += 1
        if halted:
            self._hold()
            self._rebase_zero()
        elif resumed:
            print("[loco_servo] resumed: fresh valid commands may move the chassis", flush=True)
        self._publish_state()
        return {
            **self._status_summary(),
            "last_stop_ret": self._last_stop_ret,
        }

    def _stop(self) -> dict:
        with self._lock:
            if not self._running:
                return {"state": "idle"}
            self._running = False
            self._paused = False
            self._watchdog_held = False
            self._epoch += 1
            self._sink = None
            node, ticker = self._sub_node, self._ticker
            self._sub_node = self._ticker = None
        try:
            self._hold()
        finally:
            self._close_node(node, ticker)
        return {"state": "idle", "last_stop_ret": self._last_stop_ret}

    def _interface(self) -> dict:
        out = dict(self._descriptor_raw)
        if self._dry_run:
            out["dry_run"] = True
        if self._rotate_only:
            out["rotate_only"] = True
        return out

    def _info(self) -> dict:
        summary = self._status_summary()
        with self._lock:
            return {
                **summary,
                "cmd_duration_s": self._cmd_duration_s,
                "last_ret": self._last_ret,
                "last_stop_ret": self._last_stop_ret,
                "topic_out": [
                    {"topic": self._state_topic, "format": "data/json"},
                ],
                "control_interface": self._interface(),
            }

    def _publish_state(self):
        pub = self._state_pub
        if pub is None:
            return
        try:
            from std_msgs.msg import String
            msg = String()
            msg.data = json.dumps(
                {**self._status_summary(), "ts": round(time.time(), 3)},
                ensure_ascii=False,
            )
            pub.publish(msg)
        except Exception:
            pass

    # ── ROS2 subscription & watchdog ─────────────────────────────────────────

    def _open(self, topic: str):
        from rclpy.node import Node
        from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy
        from std_msgs.msg import String

        node = Node(f"g1_loco_servo_{abs(hash(topic)) % 100000}")
        qos = QoSProfile(
            depth=1,
            history=HistoryPolicy.KEEP_LAST,
            reliability=ReliabilityPolicy.BEST_EFFORT,
        )
        node.create_subscription(String, topic, self._on_message, qos)
        self._state_pub = node.create_publisher(String, self._state_topic, qos)
        ticker = node.create_timer(WATCHDOG_MS / 2000.0, self._tick)
        self._executor.add_node(node)
        self._sub_node = node
        self._ticker = ticker

    def _close_node(self, node, ticker):
        self._state_pub = None
        if node is None:
            return
        if ticker is not None:
            try:
                node.destroy_timer(ticker)
            except Exception:
                pass
        try:
            self._executor.remove_node(node)
        except Exception:
            pass
        try:
            node.destroy_node()
        except Exception:
            pass

    def _on_message(self, message):
        with self._lock:
            sink = self._sink
            dry_run = self._dry_run
            if self._shutdown or not self._running or self._paused or sink is None:
                return
        try:
            command = json.loads(message.data)
        except (ValueError, TypeError):
            return
        if not dry_run:
            problem = self._posture_problem()
            if problem:
                with self._lock:
                    self._refused += 1
                    self._last_command = {
                        "verdict": "REFUSED",
                        "reason": problem,
                        "at": time.time(),
                    }
                    need_brake = self._active_motion
                    self._active_motion = False
                if need_brake:
                    self._hold()
                self._rebase_zero()
                return
        with self._lock:
            self._apply_rejected_posture = False
        outcome = sink.submit(command)
        need_rebase = False
        with self._lock:
            if self._apply_rejected_posture:
                self._apply_rejected_posture = False
                need_rebase = True
                self._last_command = {
                    "verdict": "REFUSED",
                    "reason": self._fsm_problem or "posture rejected",
                    "at": time.time(),
                }
            else:
                self._last_command = {
                    "verdict": str(getattr(outcome.verdict, "name", outcome.verdict)),
                    "reason": outcome.reason,
                    "at": time.time(),
                }
                if not outcome.applied:
                    self._refused += 1
        if need_rebase:
            # Post-submit rebase guarantees ControlSink's _last_values is reset
            # to zero even if FSM flipped between pre-submit check and _apply().
            self._rebase_zero()

    def _tick(self):
        with self._lock:
            sink = self._sink if (self._running and not self._paused) else None
        if sink is not None:
            sink.tick()
        self._publish_state()

    def _rebase_zero(self):
        """Reset ControlSink slew baseline to zero after a confirmed hold (outside submit)."""
        with self._lock:
            sink = self._sink
        if sink is not None:
            try:
                sink.rebase((0.0,) * 6)
            except Exception:
                pass

    def _on_watchdog(self):
        with self._lock:
            self._watchdog_held = True
        self._hold()
        self._rebase_zero()

    def _on_abort(self, _reason: str = ""):
        with self._lock:
            self._watchdog_held = True
        self._hold()
        self._rebase_zero()

    # ── FSM admission & serialized SDK dispatch ──────────────────────────────

    def _posture_problem(self) -> str:
        if not self._require_standing:
            self._fsm_problem = ""
            return ""
        try:
            fsm = self._fsm_reader() or {}
            stamp = fsm.get("ts")
            valid_stamp = (
                isinstance(stamp, (int, float))
                and not isinstance(stamp, bool)
                and math.isfinite(stamp)
            )
            if not valid_stamp or not (0.0 <= time.time() - stamp < FSM_MAX_AGE_S):
                self._fsm_problem = "FSM 状态缺失或过期（等待 rt/sportmodestate）"
            elif type(fsm.get("fsm_id")) is not int or fsm["fsm_id"] not in STANDING_FSMS:
                self._fsm_problem = f"G1 FSM={fsm.get('fsm_id')}，不在站立运控态（500/501/801/802）"
            else:
                self._fsm_problem = ""
        except Exception as exc:
            self._fsm_problem = f"读取 FSM 状态失败：{exc}"
        return self._fsm_problem

    def _apply(self, values, _gripper=None):
        with self._lock:
            if self._shutdown or not self._running or self._paused:
                return
            epoch = self._epoch
            dry_run = self._dry_run
            rotate_only = self._rotate_only
            duration_s = self._cmd_duration_s

        vx, vy, wz = float(values[0]), float(values[1]), float(values[5])
        if rotate_only and (abs(vx) > 1e-6 or abs(vy) > 1e-6):
            vx, vy = 0.0, 0.0
            with self._lock:
                self._suppressed_translations += 1

        if dry_run:
            with self._lock:
                self._applied += 1
                self._last_twist = (vx, vy, wz)
            return

        problem = self._posture_problem()
        if problem:
            with self._lock:
                self._refused += 1
                self._apply_rejected_posture = True
                need_brake = self._active_motion
                self._active_motion = False
            if need_brake:
                self._hold()
            return

        with self._sdk_lock:
            # Re-verify epoch inside SDK lock so a stale Move can never run after StopMove.
            resuming_from_hold = False
            with self._lock:
                if self._shutdown or not self._running or self._paused or self._epoch != epoch or self._dry_run:
                    return
                if self._watchdog_held and not (abs(vx) <= 1e-6 and abs(vy) <= 1e-6 and abs(wz) <= 1e-6):
                    self._watchdog_held = False
                    resuming_from_hold = True
            if resuming_from_hold:
                # Continuous-control contract: announce recovery from a watchdog/abort hold
                # before the first subsequent live velocity command moves the chassis.
                print(
                    f"[loco_servo] resuming live motion after watchdog/abort hold "
                    f"(vx={vx:+.2f}, vy={vy:+.2f}, wz={wz:+.2f})",
                    flush=True,
                )
            try:
                if abs(vx) <= 1e-6 and abs(vy) <= 1e-6 and abs(wz) <= 1e-6:
                    ret = self._client.StopMove()
                    with self._lock:
                        self._holds += 1
                        self._last_stop_ret = ret
                        self._last_twist = (0.0, 0.0, 0.0)
                        self._active_motion = False
                        if ret not in (0, None):
                            self._sdk_errors += 1
                        else:
                            self._sdk_err_streak = 0
                else:
                    ret = self._client.SetVelocity(vx, vy, wz, duration_s)
                    with self._lock:
                        self._applied += 1
                        self._last_ret = ret
                        self._last_twist = (vx, vy, wz)
                        self._active_motion = True
                        if ret not in (0, None):
                            self._sdk_errors += 1
                        else:
                            self._sdk_err_streak = 0
            except Exception as exc:
                with self._lock:
                    self._sdk_errors += 1
                    self._sdk_err_streak += 1
                    streak = self._sdk_err_streak
                if streak == 1 or streak % 100 == 0:
                    print(f"[loco_servo] SDK command failed (n={streak}): {exc}", flush=True)

    def _hold(self, *, force_live: bool = False):
        # Always advance _epoch under _lock before waiting on _sdk_lock so any
        # already-admitted _apply() blocked on _sdk_lock is invalidated and
        # cannot issue SetVelocity() after a watchdog/abort/pause/posture hold.
        with self._lock:
            self._epoch += 1
            self._active_motion = False
            if self._dry_run and not force_live:
                self._holds += 1
                self._last_twist = (0.0, 0.0, 0.0)
                return
        with self._sdk_lock:
            try:
                ret = self._client.StopMove()
                with self._lock:
                    self._holds += 1
                    self._last_stop_ret = ret
                    self._last_twist = (0.0, 0.0, 0.0)
                    self._active_motion = False
                    if ret not in (0, None):
                        self._sdk_errors += 1
                    else:
                        self._stop_err_streak = 0
            except Exception as exc:
                with self._lock:
                    self._sdk_errors += 1
                    self._stop_err_streak += 1
                    streak = self._stop_err_streak
                if streak == 1 or streak % 100 == 0:
                    print(f"[loco_servo] StopMove failed (n={streak}): {exc}", flush=True)
