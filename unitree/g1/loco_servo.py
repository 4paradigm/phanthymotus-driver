#!/usr/bin/env python3
"""
loco_servo.py — Unitree G1 guarded velocity-stream actuator (`control/velocity`).

Subscribes to a `motus.control/1` twist stream (e.g. `/actucore/navi/cmd`),
validates every command through `common.control.ControlSink` (schema, freshness,
step clamp, hard limits, 300ms watchdog), and forwards bounded-duration velocity
commands to G1's `LocoClient.SetVelocity(vx, vy, wz, duration)`.

Safety properties:
  * **Velocity duration capped by the frame lease and `cmd_duration_s`**: never sends the SDK's 10-day
    `continuous_move=True` command. Reject a non-zero request if its remaining
    lease cannot cover the configured minimum. Verify actual stopping on G1.
  * **300ms software watchdog + serialized SDK lock**: stale callbacks cannot
    issue velocity after a stop. Active motion also brakes on lease expiry.
  * **`dry_run: true` by default**: wiring and starting the card never moves
    hardware until an operator explicitly disables `dry_run`.
  * **Standing FSM admission**: requires fresh `rt/sportmodestate` in
    `LOCO_STATES` (500/501/801/802) when `require_standing` is enabled.
"""
from __future__ import annotations

import json
import math
import sys
import threading
import time

from common.control import ControlSink, Verdict, parse_descriptor

AXIS_NAMES = ["vx", "vy", "vz", "wx", "wy", "wz"]
DEFAULT_EXPECTED_HZ = 10.0
MAX_HZ = 20.0
WATCHDOG_MS = 300  # Card deadline and duration cap. Physical brake latency is unverified.
# Check short command and observation leases independently of the watchdog
# ceiling. This is a polling period, not a guarantee of physical stop time.
LEASE_POLL_SECONDS = 0.020
MAX_OBS_AGE_MS = 500
DEFAULT_CMD_DURATION_S = WATCHDOG_MS / 1000
# Preserve the existing 0.15 s G1 configuration floor (0ae1e8d6).
# This is a card policy, not a measured SDK latency or firmware limit.
MIN_CMD_DURATION_MS = 150
VELOCITY_FORMAT = "control/velocity"
# G1 echoes seq in JSON status. Conservatively cap its magnitude at the
# largest whole bit width guaranteed finite for binary64 consumers. Keep
# exact integer ordering here. This is a local guard, not a protocol limit.
MAX_SEQ_BITS = sys.float_info.max_exp - 1
STANDING_FSMS = frozenset((500, 501, 801, 802))
FSM_MAX_AGE_S = 1.0

# Measured on G1 with swing/arm clearance margin (0.30 m half-width, 0.24 m half-length).
FOOTPRINT_HALF_WIDTH_M = 0.30
FOOTPRINT_HALF_LENGTH_M = 0.24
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


def pause_loco_servo(servo) -> dict | None:
    """Explicit base owners may proceed only after a confirmed pause."""
    if servo is None:
        return None
    try:
        # Only the handoff hook guarantees that a latched brake failure
        # cannot trigger another physical stop on each ownership probe.
        reply = servo.pause_for_handoff()
    except Exception as exc:
        return {"error": f"loco_servo 暂停失败：{exc}"}
    if (not isinstance(reply, dict) or reply.get("state") not in ("paused", "idle")
            or reply.get("error") or reply.get("ok", True) is not True or reply.get("stop_fault")):
        return {"error": "loco_servo 未确认暂停，拒绝交接底盘", "servo": reply}
    return None


def _single_topic(args):
    topics = args.get("input_topics", [])
    if not isinstance(topics, list) or len(topics) > 1:
        return ""
    names = ([args["input_topic"]] if "input_topic" in args else []) + topics
    if any(not isinstance(name, str) or not name.strip() for name in names):
        return ""
    unique = {name.strip() for name in names}
    return unique.pop() if len(unique) == 1 else ""


def _wire_problem(command, source, descriptor):
    """Reject wrong-port hints even on frames without a descriptor echo."""
    if not isinstance(command, dict) or command.get("gripper") is not None:
        return "只接受底盘 twist 对象"
    sender = command.get("source")
    if not isinstance(sender, str) or not sender.strip() or (source and sender != source):
        return "来源缺失或变化，请停止后重新接线"
    contract = command.get("control_interface", {})
    if not isinstance(contract, dict):
        return "无效的底盘控制描述"
    if ("control_interface" in contract
            and contract["control_interface"] != descriptor["control_interface"]):
        return "控制描述版本不匹配"
    # Ordinary frames may omit these hints. A conflicting declaration on
    # either the command or the descriptor echo must never override the other.
    for declaration in (command, contract):
        if declaration.get("format", VELOCITY_FORMAT) != VELOCITY_FORMAT:
            return "底盘只接受 control/velocity"
        groups = declaration.get("groups", [])
        if (declaration.get("resource", "base") != "base"
                or not isinstance(groups, list)
                or any(not isinstance(group, dict) or group.get("resource", "base") != "base"
                       for group in groups)):
            return "速度帧或控制分组指定的资源不是底盘 base"
        if any(key in declaration and declaration[key] != descriptor["frame"]
               for key in ("frame", "frame_id")):
            return "底盘只接受 base_link 坐标系"
        if any(key in declaration and declaration[key] != descriptor[key]
               for key in ("mode", "dof", "joint_names")):
            return "底盘只接受标准六轴 twist"
        units = declaration.get("units", {})
        if not isinstance(units, dict) or any(
                key not in descriptor["units"] or unit != descriptor["units"][key]
                for key, unit in units.items()):
            return "底盘速度单位必须为 m/s、rad/s，时间单位为 s"
    # A legacy head port is always a conflict. For unrelated names, only
    # explicit per-frame base markers can disambiguate a suffix. Descriptor
    # echoes alone are intermittent, and contradictions were rejected above.
    name = sender.strip().casefold()
    marked_base = command.get("format") == VELOCITY_FORMAT and command.get("resource") == "base"
    if name in ("mcp__actucore__navi_head", "navi_head") or (
            name.rsplit("_", 1)[-1] == "head" and not marked_base):
        return "头部速度不能接到底盘"
    seq = command.get("seq")
    if type(seq) is not int or seq < 0 or seq.bit_length() > MAX_SEQ_BITS:
        return "无效序号"
    return ""


class _ApplyRefused(Exception):
    """A local refusal must not commit a successful ControlSink submission."""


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
        if not (MIN_CMD_DURATION_MS / 1000 <= self._cmd_duration_s <= 1.0):
            raise ValueError("loco_servo.cmd_duration_s must be in [0.15, 1.0]")
        # Preserve legacy mounts, including the old 0.5 s setting. The
        # watchdog and each frame's remaining lease can only shorten it.
        self._cmd_duration_cap_s = min(self._cmd_duration_s, WATCHDOG_MS / 1000)
        self._cmd_duration_warning = ""
        if self._cmd_duration_s > self._cmd_duration_cap_s:
            self._cmd_duration_warning = (
                f"cmd_duration_s 配置为 {self._cmd_duration_s:g} 秒，"
                f"受看门狗限制，单帧实际最多 {self._cmd_duration_cap_s:g} 秒"
            )

        self._min_vx = float(cfg.get("min_vx", DEFAULT_MIN_VX))
        self._min_wz = float(cfg.get("min_wz", DEFAULT_MIN_WZ))
        if not (math.isfinite(self._min_vx) and 0.0 <= self._min_vx <= 0.6):
            raise ValueError("loco_servo.min_vx must be in [0.0, 0.6]")
        if not (math.isfinite(self._min_wz) and 0.0 <= self._min_wz <= 1.0):
            raise ValueError("loco_servo.min_wz must be in [0.0, 1.0]")

        for key in self._TOGGLES:
            if key in cfg and not isinstance(cfg[key], bool):
                raise ValueError(f"loco_servo.{key} 必须是布尔值")
        width = cfg.get("footprint_half_width", FOOTPRINT_HALF_WIDTH_M)
        if type(width) not in (int, float) or not math.isfinite(width) or width <= 0:
            raise ValueError("loco_servo.footprint_half_width 必须为正数")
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
        # ControlSink is stateful. Serialize submit/tick/rebase with lifecycle
        # changes, including a live-to-dry switch on the HTTP thread.
        self._stream_lock = threading.RLock()
        self._sdk_lock = threading.Lock()
        self._source = ""
        self._since_ms: int | None = None
        self._stop_fault = False
        self._command = None
        self._apply_error = ""
        self._epoch = 0
        self._pending_interrupts = 0

        self._sink: ControlSink | None = None
        self._sub_node = None
        self._ticker = None
        self._running = False
        self._paused = False
        self._shutdown = False
        self._input_topic = ""

        self._applied = 0
        self._holds = 0
        self._brake_count = 0  # Completed SDK attempts only, excluding dry holds.
        self._refused = 0
        self._dropped = 0
        self._dropped_brake_requests = 0
        self._sdk_errors = 0
        self._suppressed_translations = 0
        self._last_ret: int | None = None
        self._last_stop_ret: int | None = None
        self._last_command: dict | None = None
        self._last_twist: tuple[float, float, float] | None = None
        self._active_motion = False
        self._watchdog_held = False

    # ── bundle lifecycle (deliberately inert on boot) ────────────────────────

    def start(self):
        """Do not subscribe or drive motors on container boot."""
        pass

    def stop(self):
        with self._lock:
            self._shutdown = True
        with self._stream_lock:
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
                        # `config` is handled by dispatch() but deliberately not
                        # declared: the canvas drives it from configSchema, and
                        # declaring it is what would hand the model the switch.
                        "enum": ["start", "stop", "pause", "resume", "info"],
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
                },
                "required": ["action"],
                # **Only `pause`/`resume` are declared here, and that is the
                # point.** agent-core expands each entry into its own
                # LLM-callable function (`mcp_client._to_openai_schema`), so an
                # entry carrying `dry_run` would let the model turn its own dry
                # run off — this card's whole safety story is that disabling dry
                # run is an operator's act. `start` is left out for the same
                # reason R1's card leaves it out: it needs an `input_topic` the
                # model does not have, and `api/config.py::_start_and_resolve`
                # supplies that from the canvas wiring rather than from this
                # schema, so the canvas is unaffected. A model that could stop
                # this card could not start it again. `pause` stays reachable
                # because it only ever brakes — it is what the `x-hooks` below
                # fire on an interrupt.
                "x-action-params": {
                    "pause": {"params": [], "description": "请求底盘停车并暂停指令流，不能解除停车故障锁止"},
                    "resume": {"params": [], "description": "恢复消费指令流"},
                },
                "x-hooks": {
                    "on_interrupt_motion": {"action": "pause"},
                    "on_interrupt_all": {"action": "pause"},
                },
                "x-is-dangerous": True,
                "x-resource": ["base"],
            },
            "topic_in": [
                {"format": VELOCITY_FORMAT,
                 "desc": "motus.control/1 twist [vx, vy, vz, wx, wy, wz]"},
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
                },
            },
        }

    def pause_for_interrupt(self) -> dict:
        """A brake-only callback that does not wait for base arbitration IPC."""
        # Fence preflight and queued frames before waiting for an in-flight
        # send. Keep braking serialized with submit and the SDK call itself.
        with self._lock:
            self._pending_interrupts += 1
            self._epoch += 1
            brakes_at_request = self._brake_count
        try:
            with self._stream_lock:
                return self._halt(True, brakes_at_request=brakes_at_request)
        finally:
            with self._lock:
                self._pending_interrupts -= 1

    def dispatch(self, action: str, args: dict):
        if action == "pause":
            return self.pause_for_interrupt()
        with self._stream_lock:
            if action == "info":
                return self._info()
            if action == "stop":
                return self._stop()
            if action not in ("start", "resume", "config"):
                return None
            error = self._toggle_error(args)
            if error:
                return error
            if action == "config":
                enabling_live = self._dry_run and args.get("dry_run") is False
                if not (enabling_live and self._running and not self._paused):
                    return self._config(args)
            if action == "start":
                topic = _single_topic(args)
                fmt = args.get("input_format", VELOCITY_FORMAT)
                # Older Core starts can omit input_format. Check the original
                # port name as well, before querying or acquiring the base.
                if fmt == "control/head_velocity" or topic.rsplit("/", 1)[-1] == "head_cmd":
                    return {"state": "error", "message": "接到了头部端口 head_cmd（input_format 为 "
                            "control/head_velocity），请改接底盘 cmd（control/velocity）"}
                if fmt != VELOCITY_FORMAT:
                    return {"state": "error", "message": "输入格式 input_format 不匹配，底盘只接受 control/velocity"}
                if not topic:
                    return {"state": "error", "message": "请在画布上仅接一路 control/velocity 到 loco_servo"}
            epoch = self._epoch

        # SmartMotionProxy.get_state can wait behind a navigation RPC. Query
        # only at ownership transitions and never block a brake on that IPC.
        busy_reason = self._check_base_available()
        with self._stream_lock:
            if self._stop_fault:
                return self._fault_reply()
            if self._shutdown or epoch != self._epoch:
                return {"state": "error", "message": "底盘仲裁期间状态已改变，请重新确认"}
            if busy_reason:
                return {"state": "error", "message": busy_reason}
            if action == "start":
                return self._start(args, topic)
            if action == "resume":
                return self._halt(False)
            return self._config(args)

    # ── actions ──────────────────────────────────────────────────────────────

    def _toggle_error(self, args):
        for key in self._TOGGLES:
            if key in args and not isinstance(args[key], bool):
                return {"ok": False, "state": "error", "code": "INVALID_ARGUMENT",
                        "message": f"{key} 必须是布尔值"}
        if self._stop_fault:
            return self._fault_reply()
        return None

    def _apply_toggles(self, args):
        changes = {k: args[k] for k in self._TOGGLES
                   if k in args and args[k] != getattr(self, "_" + k)}
        if changes:
            if self._running and not self._paused and not self._dry_run:
                if not self._hold():
                    return self._fault_reply()
            for key, value in changes.items():
                setattr(self, "_" + key, value)
            self._rearm()
            if changes.get("dry_run") is False:
                self._last_twist = None  # No command yet in this live session.
                print("[loco_servo] live control enabled (dry_run=False)", flush=True)
        return changes

    def _fault_reply(self):
        return {"state": "error", "ok": False, "code": "STOP_UNCONFIRMED",
                "message": "此前停车未确认，恢复仍锁止。请检查现场并手动执行 stop。",
                "last_stop_ret": self._last_stop_ret}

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
                "cmd_duration_cap_s": self._cmd_duration_cap_s,
                "cmd_duration_warning": self._cmd_duration_warning,
                "dry_run": self._dry_run,
                "rotate_only": self._rotate_only,
                "require_standing": self._require_standing,
                "applied": self._applied,
                "holds": self._holds,
                "refused": self._refused,
                "dropped": self._dropped,
                "dropped_brake_requests": self._dropped_brake_requests,
                "sdk_errors": self._sdk_errors,
                "stop_fault": self._stop_fault,
                "source": self._source,
                "suppressed_translations": self._suppressed_translations,
                "last_twist": list(self._last_twist) if self._last_twist else None,
                "fsm": fsm_snapshot,
                "posture_problem": posture_problem,
                "last": self._last_command,
            }

    def _config(self, args: dict) -> dict:
        changed = self._apply_toggles(args)
        if self._stop_fault:
            return self._fault_reply()
        return {"ok": True, "status": "configured", "config": changed, **self._status_summary()}

    def _start(self, args: dict, topic: str) -> dict:
        with self._lock:
            if self._shutdown:
                return {"state": "error", "message": "驱动正在关闭"}
            same_topic = self._running and topic == self._input_topic
            rewiring = self._running and not same_topic
            if rewiring:
                # Rewiring to a new topic: tear down old subscription first.
                old_node, old_ticker = self._sub_node, self._ticker
                self._sub_node = self._ticker = self._sink = None
                self._running = self._paused = False
                self._epoch += 1

        # dispatch still owns _stream_lock. Never hold _lock while waiting
        # for SDK braking, which publishes its acknowledgement under _lock.
        if same_topic:
            self._apply_toggles(args)
            return self._fault_reply() if self._stop_fault else self._start_reply()
        if rewiring:
            self._hold()
            self._close_node(old_node, old_ticker)
            if self._stop_fault:
                return self._fault_reply()

        with self._lock:
            self._epoch += 1
            self._input_topic = topic
            self._paused = False
            self._watchdog_held = False
            self._sink = ControlSink(
                self._descriptor,
                apply=self._apply_checked,
                on_watchdog=self._on_watchdog,
                on_abort=self._on_abort,
                hold_on_command_expiry=True, require_observation=True,
                require_live_lease=True, future_tolerance_ms=0, max_ttl_ms=WATCHDOG_MS,
                reject_raw_bounds=True,
            )
            try:
                self._open(topic)
            except Exception as exc:
                self._sink = None
                self._input_topic = ""
                return {"state": "error", "message": f"订阅 {topic} 失败：{exc}"}
            changes = self._apply_toggles(args)
            if not self._stop_fault:
                self._source = ""
                self._last_command = self._last_twist = None
                if not changes:  # A changed toggle has already fenced this transition.
                    self._rearm(first_start=True)
                self._running = True
                return self._start_reply()
            # A newly opened subscription must not survive a failed transition.
            node, ticker = self._sub_node, self._ticker
            self._sub_node = self._ticker = self._sink = None
            self._input_topic = ""
        self._close_node(node, ticker)
        return self._fault_reply()

    def _start_reply(self) -> dict:
        summary = self._status_summary()
        return {
            **summary,
            # Actuator lifecycle contract: `start` returns state="ready", `stop` returns state="idle".
            "state": "ready",
            "stream_state": summary["state"],
            "cmd_duration_s": self._cmd_duration_s,
            "control_interface": self._interface(),
        }

    def _check_base_available(self) -> str:
        if self._can_start is None:
            return ""
        try:
            verdict = self._can_start()
        except Exception as exc:
            return f"底盘仲裁状态不可读：{exc}"
        if not isinstance(verdict, dict):
            return "底盘仲裁状态不可读"
        if verdict.get("available") is not True:
            reason = verdict.get("reason") or verdict.get("state") or "底盘正被显式运动占用"
            return f"无法启动 loco_servo：{reason}"
        return ""

    def pause_for_handoff(self) -> dict:
        """Pause for a peer without turning repeated ownership probes into brake retries."""
        with self._stream_lock:
            return self._halt(True, handoff=True)

    def _halt(self, halted: bool, *, handoff=False, brakes_at_request=None) -> dict:
        # An interrupted submit may already have braked under the stream lock.
        # Preserve that receipt, including failure. A later explicit request
        # takes a fresh count and retains its own attempt.
        with self._lock:
            braked = brakes_at_request is not None and self._brake_count != brakes_at_request
        if self._stop_fault:
            if halted and not handoff and not self._shutdown and not braked:
                # Exactly one attempt for this explicit pause/interrupt.
                # A successful reply still cannot release the stop latch.
                self._hold()
            return self._fault_reply()
        resumed = False
        with self._lock:
            # Even a repeated pause must invalidate a pending resume.
            if halted:
                self._epoch += 1
            if self._shutdown and not halted:
                return {"state": "error", "message": "驱动正在关闭"}
            if not self._running:
                return {"state": "idle", "message": "卡片未在运行"}
            if halted and self._paused:
                return self._status_summary()
            if not halted and self._paused:
                resumed = True
            self._paused = bool(halted)
            need_hold = not braked or self._active_motion
        if halted:
            if need_hold:
                self._hold()
            self._rebase_zero()
            if self._stop_fault:
                return self._fault_reply()
        elif resumed:
            self._rearm()
            print("[loco_servo] resumed: fresh valid commands may move the chassis", flush=True)
        return {
            **self._status_summary(),
            "last_stop_ret": self._last_stop_ret,
        }

    def _stop(self) -> dict:
        with self._lock:
            self._epoch += 1
            if not self._running and not self._stop_fault:
                return {"state": "idle"}
            must_brake = self._stop_fault or not self._paused
            self._running = False
            self._paused = False
            self._watchdog_held = False
            self._sink = None
            node, ticker = self._sub_node, self._ticker
            self._sub_node = self._ticker = None
        try:
            # Only an explicit, confirmed stop releases an unconfirmed brake.
            if must_brake and self._hold(force_live=self._stop_fault):
                with self._lock:
                    self._stop_fault = False
        finally:
            self._close_node(node, ticker)
        if self._stop_fault:
            return self._fault_reply()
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
                "control_interface": self._interface(),
            }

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
        owner = self._sink
        ticker = None
        try:
            node.create_subscription(String, topic, lambda m: self._on_message(m, owner), qos)
            ticker = node.create_timer(LEASE_POLL_SECONDS, lambda: self._tick(owner))
            self._executor.add_node(node)
        except Exception:
            self._close_node(node, ticker)
            raise
        self._sub_node, self._ticker = node, ticker

    def _close_node(self, node, ticker):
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

    def _on_message(self, message, owner=None):
        with self._stream_lock:
            sink = self._sink
            if (self._shutdown or not self._running or self._paused or sink is None
                    or self._stop_fault or (owner is not None and owner is not sink)):
                return
            try:
                command = json.loads(message.data)
            except (ValueError, TypeError, RecursionError):
                command = None
            problem = _wire_problem(command, self._source, self._descriptor_raw)
            if not problem and not self._dry_run:
                problem = self._posture_problem()
            if problem:
                self._refuse(problem)
                return
            # A new frame can win the race with the 20 ms timer. Retire the
            # previous lease before submit can overwrite its deadline.
            sink.tick()
            if self._paused or self._stop_fault:
                return
            # Validate without consuming a sequence number. A too-short
            # request must not acquire ownership, even during a dry run.
            rejected = sink.validate(command, record_rejection=True)
            if rejected:
                self._refuse(rejected.reason, verdict=rejected.verdict)
                return
            # Only the two legacy Navi base identifiers may omit the per-frame
            # contract. Never infer a relay's target from its name or echo.
            if command["source"] not in ("mcp__actucore__navi", "navi") and (
                    command.get("format") != VELOCITY_FORMAT or command.get("resource") != "base"):
                self._refuse("转发来源每帧均须声明 format=control/velocity 和 resource=base")
                return
            if any(command["values"]) and self._remaining_ms(command) < MIN_CMD_DURATION_MS:
                self._refuse(f"指令或观测剩余不足 {MIN_CMD_DURATION_MS} ms")
                return
            with self._lock:
                self._command = command
            try:
                outcome = sink.submit(command)
            except _ApplyRefused as exc:
                # submit already arbitrated. Preserve the consumed sequence
                # and priority even if a late device-side gate refused output.
                self._refuse(str(exc))
                return
            finally:
                with self._lock:
                    self._command = None
            if not outcome.applied:
                self._refuse(outcome.reason, verdict=outcome.verdict)
                return
            with self._lock:
                self._source = command["source"]
                self._last_command = {"verdict": outcome.verdict.name, "reason": outcome.reason,
                                      "at": time.time(), "seq": command["seq"]}

    def _refuse(self, reason, *, verdict: Verdict | None = None):
        with self._lock:
            need_brake = self._active_motion and not self._stop_fault
            # Routine drops still brake and rebase, but are not wiring faults.
            if verdict is Verdict.DROPPED:
                self._dropped += 1
                if need_brake:
                    self._dropped_brake_requests += 1
            else:
                self._refused += 1
            self._last_command = {"verdict": verdict.name if verdict else "REFUSED",
                                  "reason": reason, "at": time.time()}
        if need_brake:
            self._hold()
        # Resume from rest after a hold, never from the previous velocity.
        self._rebase_zero()

    def _tick(self, owner=None):
        with self._stream_lock:
            sink = self._sink
            if (self._running and not self._paused and sink is not None
                    and (owner is None or owner is sink)):
                sink.tick()

    def _rearm(self, *, first_start=False):
        self._epoch += 1
        now_ms = int(time.time() * 1000)
        # Navi stamps have millisecond resolution. On a transition an already
        # queued packet can share the new timestamp even with a higher seq.
        # ControlSink uses an inclusive floor, so wait for the next millisecond.
        if first_start and self._since_ms is None:
            self._since_ms = now_ms
        else:
            self._since_ms = max(self._since_ms or 0, now_ms + 1)
        if self._sink is not None:
            self._sink.rearm(min_stamp_ms=self._since_ms)
        self._rebase_zero()

    def _rebase_zero(self):
        """Reset ControlSink slew baseline to zero after a confirmed hold (outside submit)."""
        with self._lock:
            sink = self._sink
        if sink is not None:
            sink.rebase((0.0,) * 6)

    def _on_watchdog(self, *, abort=False):
        with self._lock:
            need_brake = self._active_motion and not self._stop_fault
            if need_brake:
                self._watchdog_held = True
            elif abort or self._stop_fault or self._command is not None:
                # Normal ticks serialize with submit. A direct watchdog call
                # must also fence a first _apply waiting for _sdk_lock, before
                # _active_motion is true (test_watchdog_invalidates_queued_apply_before_sdk_lock).
                self._epoch += 1
        if need_brake:
            self._hold()
        self._rebase_zero()

    def _on_abort(self, _reason: str = ""):
        self._on_watchdog(abort=True)

    # ── FSM admission & serialized SDK dispatch ──────────────────────────────

    def _posture_problem(self) -> str:
        if not self._require_standing:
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
                return "FSM 状态缺失或过期（等待 rt/sportmodestate）"
            if type(fsm.get("fsm_id")) is not int or fsm["fsm_id"] not in STANDING_FSMS:
                return f"G1 FSM={fsm.get('fsm_id')}，不在站立运控态（500/501/801/802）"
            return ""
        except Exception as exc:
            return f"读取 FSM 状态失败：{exc}"

    def _remaining_ms(self, command):
        """Use unrounded wall time at the SDK boundary. Never extend a lease."""
        now = time.time() * 1000
        max_age = self._descriptor.max_obs_age_ms
        if max_age is None or now < max(command["stamp_ms"], command["obs_stamp_ms"]):
            return 0.
        return min(command["ttl_ms"] - (now - command["stamp_ms"]),
                   max_age - (now - command["obs_stamp_ms"]))

    def _lease_duration(self, cap_s):
        left_ms = self._remaining_ms(self._command) if self._command is not None else 0.
        if left_ms < MIN_CMD_DURATION_MS:
            with self._lock:
                self._apply_error = f"等待 SDK 后指令或观测剩余不足 {MIN_CMD_DURATION_MS} ms"
            return None
        return min(cap_s, left_ms / 1000)

    def _apply_checked(self, values, gripper=None):
        # A normal callback return renews the sink lease and clears stand-down.
        self._apply(values, gripper)
        with self._lock:
            if self._apply_error:
                raise _ApplyRefused(self._apply_error)

    def _apply(self, values, _gripper=None):
        with self._lock:
            self._apply_error = ""
            if self._shutdown or not self._running or self._paused or self._pending_interrupts:
                self._apply_error = "指令已因状态改变失效"
                return
            epoch = self._epoch
            dry_run = self._dry_run
            rotate_only = self._rotate_only
            duration_s = self._cmd_duration_cap_s

        vx, vy, wz = float(values[0]), float(values[1]), float(values[5])
        if rotate_only and (vx or vy):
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
                self._apply_error = problem
            return

        with self._sdk_lock:
            # Re-verify epoch inside SDK lock so a stale Move can never run after StopMove.
            with self._lock:
                if self._shutdown or not self._running or self._paused or self._epoch != epoch or self._dry_run:
                    self._apply_error = "指令已因状态改变失效"
                    return
                resuming_from_hold = self._watchdog_held
            if not (vx or vy or wz):
                self._brake()
                return
            duration_s = self._lease_duration(duration_s)
            if duration_s is None:
                return
            if resuming_from_hold:
                # Continuous-control contract: announce recovery from a watchdog/abort hold
                # before the first subsequent live velocity command moves the chassis.
                print(
                    f"[loco_servo] resuming live motion after watchdog/abort hold "
                    f"(vx={vx:+.2f}, vy={vy:+.2f}, wz={wz:+.2f})",
                    flush=True,
                )
                # Logging can block. Never send with the pre-log lease.
                duration_s = self._lease_duration(duration_s)
                if duration_s is None:
                    return
            with self._lock:
                if self._pending_interrupts or self._epoch != epoch:
                    self._apply_error = "暂停或状态改变，取消待发送指令"
                    return
            try:
                ret = self._client.SetVelocity(vx, vy, wz, duration_s)
            except Exception:
                ret = None
            with self._lock:
                self._last_ret = ret
                if type(ret) is int and ret == 0:
                    self._applied += 1
                    self._last_twist = (vx, vy, wz)
                    self._active_motion = True
                    self._watchdog_held = False
                    return
                self._sdk_errors += 1
                self._apply_error = f"SetVelocity 未确认，ret={ret}"
            self._brake()

    def _brake(self):
        """Called under the SDK lock. Only an integer zero confirms the RPC."""
        try:
            ret = self._client.StopMove()
        except Exception:
            ret = None
        # Publish the acknowledgement, hold count and motion state together.
        with self._lock:
            self._holds += 1
            self._brake_count += 1
            self._last_stop_ret = ret
            if type(ret) is int and ret == 0:
                self._last_twist = (0.0, 0.0, 0.0)
                self._active_motion = False
                return True
            self._sdk_errors += 1
            self._stop_fault = True
            self._paused = self._running
            self._apply_error = f"StopMove 未确认，ret={ret}"
            return False

    def _hold(self, *, force_live: bool = False):
        with self._lock:
            self._epoch += 1
            if self._dry_run and not force_live:
                self._holds += 1
                self._last_twist = (0.0, 0.0, 0.0)
                return True
        with self._sdk_lock:
            return self._brake()
