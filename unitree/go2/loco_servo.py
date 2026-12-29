#!/usr/bin/env python3
"""Continuous ``motus.control/1`` velocity input for the Unitree Go2.

Follows ``deep_robotics/s10_pro/loco_servo.py``, the other quadruped wired to
navi: the same settings, descriptor shape, hold/rebase discipline, barrier on
stale commands and arbitration with the call-shaped ``loco`` card. What is
Go2-specific is the transport (``SportClient.Move`` / ``StopMove`` through the
bundle's RpcProxy) and the posture source (``loco_state``'s FSM code from
``rt/sportmodestate``). Go2's ``Move`` walks in its standing modes directly, so
there is no S10-style mode/gait preparation before the stream takes over.
Posture refusals return normally after holding and rebasing so arriving
commands do not trip the silence watchdog while the stream stays armed.
"""

from __future__ import annotations

import copy
import json
import math
import threading
import time

from common.control import ControlSink, parse_descriptor

AXES = ["vx", "vy", "vz", "wx", "wy", "wz"]
WZ_LIMIT = 1.0  # Yaw command ceiling (rad/s).
# S10 Pro's 1.00 m/s tier is omitted because no Go2 stop was measured near it.
SPEED_PRESETS = {"slow": .30, "normal": .60}
# min_vx: at 0.20 m/s for 3 s one Go2 moved only 0.09 m (2026-12-21). Declared
# to the planner; slower commands are not boosted.
DEFAULT_SETTINGS = {"dry_run": True, "rotate_only": False, "require_standing": True,
                    "speed_preset": "normal", "min_vx": 0.25, "min_wz": 0.,
                    "linear_acceleration": 2.5, "angular_acceleration": 2.,
                    "wz_limit": WZ_LIMIT}
# Bundle keys in config.yaml's loco_servo block that are not card settings.
BUNDLE_KEYS = ("enabled", "expected_hz")
DEFAULT_EXPECTED_HZ = 10.0
MAX_HZ = 20.0
# Measured on Go2 on 2026-12-21 across six real navi runs
# (`/actucore/navi/cmd` beside `rt/sportmodestate`): navi publishes at 10 Hz,
# tick gaps have a 100 ms median and p99 at most 121 ms. The only 489 ms gap
# preceded navi's first non-zero command 0.9 s into a run (0 to 0.47 m/s).
# Mid-stream gaps across all six runs were at most 129 ms.
# At 0.60 m/s, 500 ms covers the longest gap and bounds blind travel at 0.3 m
# with healthy RPCs. A lost Move reply can delay StopMove by MOVE_TIMEOUT_S,
# at most about 1.0 s total or 0.6 m (derived, not measured). No stop arrives
# while DDS is down.
# Go2 stops were measured on 2026-12-21, 2026-12-23 and 2026-12-25 at body
# speeds of 0.07-0.56 m/s, under commands up to the 0.60 m/s ceiling. After
# StopMove, speed fell below 0.05 m/s within 0.29 s and the dog travelled about
# 6 cm. Flat floor only.
WATCHDOG_MS = 500
MAX_COMMAND_TTL_MS = 500
MAX_OBS_AGE_MS = 500
# navi, the camera driver and this card share the host clock, but capture
# times mapped from the device clock may be slightly ahead. We chose one
# navi period at 10 Hz (100 ms) as the margin without measuring the skew.
FUTURE_TOLERANCE_MS = 100
# Unitree's Go2 specification gives a static standing envelope of 700 x 310 mm
# (length x width). navi adds its own margin.
FOOTPRINT_HALF_WIDTH = 0.310 / 2.0
FOOTPRINT_HALF_LENGTH = 0.700 / 2.0
TICK_S = 0.05
MOVE_TIMEOUT_S = 0.5
STOP_TIMEOUT_S = 0.5
STOP_DEFERRED_MESSAGE = "腿已锁定，解锁后会补发一次停车"
IGNORED_ARGS = {"config", "instance_id", "_tool_name", "input_topic", "input_topics"}


def _validated_settings(values):
    unknown = set(values) - set(DEFAULT_SETTINGS)
    if unknown:
        raise ValueError("unsupported loco_servo setting: " + ", ".join(sorted(unknown)))
    result = {**DEFAULT_SETTINGS, **values}
    for key in ("dry_run", "rotate_only", "require_standing"):
        if type(result[key]) is not bool:
            raise ValueError(f"{key} must be a boolean")
    if result["speed_preset"] not in SPEED_PRESETS:
        raise ValueError("speed_preset must be slow or normal")
    for key in ("min_vx", "min_wz", "linear_acceleration", "angular_acceleration", "wz_limit"):
        value = result[key]
        allow_zero = key in ("min_vx", "min_wz")
        try:
            valid = (not isinstance(value, bool) and isinstance(value, (int, float))
                     and math.isfinite(value) and (value >= 0 if allow_zero else value > 0))
        except OverflowError:
            valid = False
        if not valid:
            raise ValueError(f"{key} must be a finite {'nonnegative' if allow_zero else 'positive'} number")
        result[key] = float(value)
    if result["min_vx"] > SPEED_PRESETS[result["speed_preset"]]:
        raise ValueError("min_vx must not exceed the selected forward-speed limit")
    if result["wz_limit"] > WZ_LIMIT:
        raise ValueError("wz_limit must not exceed the chassis yaw limit")
    if result["min_wz"] > result["wz_limit"]:
        raise ValueError("min_wz must not exceed wz_limit")
    return result


def build_descriptor(expected_hz=DEFAULT_EXPECTED_HZ, settings=None):
    settings = _validated_settings(settings or {})
    vx = 0. if settings["rotate_only"] else SPEED_PRESETS[settings["speed_preset"]]
    # Cross the gait deadband in one step (README_dev.md, limits.min_magnitude).
    vx_floor = min(vx, settings["min_vx"])
    linear_step = settings["linear_acceleration"] / expected_hz
    angular_step = settings["angular_acceleration"] / expected_hz
    return {
        "control_interface": "motus.control/1", "mode": "twist", "dof": 6,
        "joint_names": list(AXES), "units": {"linear": "m/s", "angular": "rad/s", "time": "s"},
        # vy is pinned like the S10 Pro and Tianyi servos: navi drives vx/wz.
        "limits": {"lower": [-vx, 0, 0, 0, 0, -settings["wz_limit"]],
                   "upper": [vx, 0, 0, 0, 0, settings["wz_limit"]],
                   "min_magnitude": [vx_floor, 0, 0, 0, 0, settings["min_wz"]],
                   "zero_immediate": True,
                   "max_delta_per_step": [max(linear_step, vx_floor), linear_step, 1e-6, 1e-6, 1e-6,
                                          max(angular_step, settings["min_wz"])]},
        "frame": "base_link",
        "footprint": {"half_width": FOOTPRINT_HALF_WIDTH, "half_length": FOOTPRINT_HALF_LENGTH,
                      "source": "vendor-spec"},
        "rate": {"max_hz": MAX_HZ, "expected_hz": float(expected_hz), "watchdog_ms": WATCHDOG_MS,
                 "max_command_ttl_ms": MAX_COMMAND_TTL_MS, "max_obs_age_ms": MAX_OBS_AGE_MS},
        "force_torque": None,
    }


class LocoServoPlugin:
    PREFIX = "loco_servo"

    def __init__(self, plugin_config, namespace, executor, proxy,
                 loco_plugin=None, state_source=None):
        config = dict(plugin_config or {})
        self._executor = executor
        self._proxy = proxy
        self.motion = loco_plugin
        # loco_state supplies standing_problem() and legs_locked().
        self._state = state_source
        self._expected_hz = float(config.get("expected_hz", DEFAULT_EXPECTED_HZ))
        if not 0 < self._expected_hz <= MAX_HZ:
            raise ValueError(f"loco_servo.expected_hz must be in (0, {MAX_HZ}]")
        self._settings = _validated_settings(
            {k: v for k, v in config.items() if k not in BUNDLE_KEYS})
        self._descriptor_raw = build_descriptor(self._expected_hz, self._settings)
        self._descriptor = parse_descriptor(self._descriptor_raw)
        self._lock = threading.RLock()
        # loco takes this around its pause-to-ownership step.
        self.chassis_lifecycle = threading.RLock()
        self._sink = None
        self._node = None
        self._ticker = None
        self._running = False
        self._paused = False
        self._disarm_message = None
        self._receive_error = None
        self._topic = ""
        self._dry_run = self._settings["dry_run"]
        self._barrier_ms = 0
        self._last_output = [0.] * 6
        self._dry_run_commands = 0
        self._last = None
        self._last_refusal_reason = None
        self._applied = 0
        self._refused = 0
        self._posture_refused = 0
        self._sdk_errors = 0
        self._last_ret = 0
        self._stop_pending = False
        self._stop_deferred = False  # A stop was due while the legs were locked.
        self._stop_error = None
        self._chassis_owners = []
        if loco_plugin is not None:
            self.add_chassis_owner("loco", loco_plugin)

    def add_chassis_owner(self, name, owner):
        """Register a chassis-commanding card that arbitrates with loco_servo."""
        if owner is None:
            return
        if not any(existing is owner for _, existing in self._chassis_owners):
            self._chassis_owners.append((name, owner))
        if hasattr(owner, "attach_servo"):
            owner.attach_servo(self)

    def get_tool(self):
        properties = {
            "dry_run": {"type": "boolean", "description": "空跑：检查、整形并计数，不调用 SDK，机器狗不会动。运行中切到实走会先暂停，恢复或重新启动后才执行。"},
            "rotate_only": {"type": "boolean", "description": "只转不走：平移清零，保留转向。"},
            "require_standing": {"type": "boolean", "description": "要求机器狗处于站立/行走状态才执行指令；只有没接底盘的台架才需要关掉。"},
            "speed_preset": {"type": "string", "enum": list(SPEED_PRESETS),
                             "description": "前后速度上限：slow=0.30、normal=0.60 m/s。修改后重启 navi 读取新上限。"},
            "min_vx": {"type": "number", "minimum": 0, "maximum": SPEED_PRESETS[self._settings["speed_preset"]],
                       "description": "实测最小稳定前后速度，向规划器声明，不抬高执行速度；0 表示不声明。"},
            "min_wz": {"type": "number", "minimum": 0, "maximum": WZ_LIMIT,
                       "description": "最小稳定转向角速度（rad/s），左右共用。0 表示不声明；须小于或等于 wz_limit。修改后重启 navi 读取规划下限。"},
            "linear_acceleration": {"type": "number", "exclusiveMinimum": 0,
                                    "description": "平移加速度（m/s²），低于 min_vx × expected_hz（默认 2.5）时不会更慢。零速立即停车。"},
            "angular_acceleration": {"type": "number", "exclusiveMinimum": 0,
                                     "description": "转向加速度（rad/s²），每帧角速度变化上限不低于 min_wz。"},
            "wz_limit": {"type": "number", "exclusiveMinimum": 0, "maximum": WZ_LIMIT,
                         "description": "转向速度上限（rad/s）；同步用于规划器声明和执行限幅，修改后重启 navi 读取新上限。"},
        }
        return {"name": self.PREFIX, "type": "actuator", "multiInstance": False,
                "description": "Go2 连续速度控制：订阅 control/velocity 指令流驱动底盘，给 navi 等导航模型用；默认空跑。普通走动用 loco 的 move。",
                "inputSchema": {"type": "object", "properties": {
                    "action": {"type": "string", "enum": ["start", "stop", "pause", "resume", "info"]},
                    "input_topic": {"type": "string"}}, "required": ["action"], "x-is-dangerous": True,
                    # agent-core makes each entry callable by the model. Keep start and config
                    # on the canvas because both accept dry_run and only an operator may disable it.
                    "x-action-params": {
                        "pause": {"params": [], "description": "暂停执行并停车，姿态检查确认阻尼或站立锁定时不发 StopMove"},
                        "resume": {"params": [], "description": "继续执行"}}, "x-resource": "base",
                    "x-hooks": {"on_interrupt_motion": {"action": "pause"},
                                "on_interrupt_all": {"action": "pause"}}},
                "configSchema": {"type": "object", "properties": {
                    key: {**prop, "default": self._dry_run if key == "dry_run" else self._settings[key],
                          "scope": "instance"} for key, prop in properties.items()}},
                "topic_in": [{"format": "control/velocity", "desc": "motus.control/1 twist [vx,vy,vz,wx,wy,wz]"}]}

    def start(self):
        # Bundle startup never moves the chassis; canvas start opens the stream.
        pass

    def stop(self):
        self.dispatch("stop", {})

    def dispatch(self, action, args):
        if action == "start":
            return self._start(args)
        if action == "resume":
            return self._halt(False)
        if action in ("stop", "pause", "config"):
            with self.chassis_lifecycle:
                if action == "config":
                    return self._configure(args)
                if action == "stop":
                    return self._stop()
                return self._halt(True)
        if action == "info":
            with self._lock:
                return {**self._status(), "input": self._topic,
                        **self._settings, "dry_run": self._dry_run,
                        "vx_limit": self._descriptor_raw["limits"]["upper"][0],
                        "applied": self._applied, "refused": self._refused,
                        "dry_run_commands": self._dry_run_commands,
                        "sdk_errors": self._sdk_errors, "last_ret": self._last_ret,
                        "last_command": copy.deepcopy(self._last),
                        "stop_pending": self._stop_pending, "stop_error": self._stop_error,
                        "stop_deferred": self._stop_deferred, "receive_error": self._receive_error,
                        "control_interface": self._interface()}
        return None

    def _status(self):
        if self._disarm_message:
            return {"state": "error", "message": self._disarm_message}
        if self._running:
            return {"state": "paused" if self._paused else "running"}
        if self._stop_pending:
            return {"state": "error", "message": f"{self._stop_error}，仍在重试停车"}
        if self._stop_deferred:
            return {"state": "idle", "message": STOP_DEFERRED_MESSAGE}
        return {"state": "idle"}

    def _interface(self):
        # dry_run rides along so navi can say its commands are being swallowed.
        out = copy.deepcopy(self._descriptor_raw)
        if self._dry_run:
            out["dry_run"] = True
        return out

    def _configure(self, args):
        try:
            nested = args.get("config", {})
            if not isinstance(nested, dict):
                raise ValueError("config must be an object")
            changes = {**nested, **{k: v for k, v in args.items() if k not in IGNORED_ARGS}}
            with self._lock:
                current = {**self._settings, "dry_run": self._dry_run}
                candidate = _validated_settings({**current, **changes})
                if candidate == current:
                    return {"ok": True, **candidate}
                raw = build_descriptor(self._expected_hz, candidate)
                parsed = parse_descriptor(raw)
                if self._running or self._stop_pending:
                    if not self._hold():
                        self._paused = True
                        raise RuntimeError("StopMove unconfirmed; settings remain unchanged")
                if self._sink is not None:
                    # Same twist layout. The hold rebased velocity.
                    self._sink.reconfigure(parsed)
                if self._running and self._dry_run and not candidate["dry_run"]:
                    # Saving settings must not activate an existing stream.
                    # Only a subsequent start/resume drives the chassis.
                    self._paused = True
                changed = {k: v for k, v in candidate.items() if current.get(k) != v}
                self._settings, self._dry_run = candidate, candidate["dry_run"]
                self._descriptor_raw, self._descriptor = raw, parsed
                self._barrier_ms = int(time.time() * 1000)
                state = "idle" if not self._running else "paused" if self._paused else "running"
            print("[loco_servo] config: " + ", ".join(f"{k}={v}" for k, v in changed.items()),
                  flush=True)
            return {"ok": True, **candidate, "state": state}
        except (ValueError, TypeError, RuntimeError) as exc:
            return {"ok": False, "code": "INVALID_ARGUMENT", "message": str(exc)}

    def _other_chassis_owner(self):
        owners = list(self._chassis_owners)
        if self.motion is not None and not any(owner is self.motion for _, owner in owners):
            owners.insert(0, ("loco", self.motion))
        for name, owner in owners:
            if owner.is_moving():
                return f"{name} 正在控制底盘，请先停止"
        return None

    def _new_sink(self):
        # ControlSink clamps longer TTLs to the descriptor's max_command_ttl_ms.
        self._sink = ControlSink(self._descriptor, self._apply, on_watchdog=self._hold,
                                 on_abort=self._hold, hold_on_command_expiry=True,
                                 future_tolerance_ms=FUTURE_TOLERANCE_MS, require_observation=True)
        self._last_output = [0.] * 6
        self._sink.rebase(self._last_output)

    def _standing_problem(self):
        if not self._settings["require_standing"]:
            return None
        if self._state is None:
            return "没有运动状态来源（loco_state 未启用），无法确认机器狗站着"
        return self._state.standing_problem()

    def _legs_locked(self):
        if not self._settings["require_standing"] or self._state is None:
            return False
        return self._state.legs_locked()

    def _start(self, args):
        with self.chassis_lifecycle:
            with self._lock:
                if self._running:
                    return {"state": "error", "message": "loco_servo 已在运行"}
                has_node = self._node is not None
            if has_node:
                # Retry a pending stop first. A deferred stop keeps its timer until handover.
                stopped = self._stop(restarting=True)
                if stopped["state"] == "error":
                    return stopped
            # agent-core also sends the first of input_topics as input_topic.
            inputs = args.get("input_topics") or []
            if not isinstance(inputs, list):
                return {"state": "error", "message": "input_topics 必须是列表"}
            topics = []
            for raw in [args.get("input_topic") or "", *inputs]:
                if not isinstance(raw, str):
                    return {"state": "error", "message": "输入话题必须是字符串"}
                name = raw.strip()
                if name and name not in topics:
                    topics.append(name)
            if not topics:
                return {"state": "error", "message": "缺少 input_topic，请连接 control/velocity 输出"}
            if len(topics) > 1:
                return {"state": "error", "message": (
                    f"loco_servo 只能连接一个 control/velocity 输入，当前连接了{'、'.join(topics)}，请删除多余的连线")}
            topic = topics[0]
            if self._executor is None:
                return {"state": "error", "message": "没有 ROS 上下文，无法接入 control/velocity"}
            owner = self._other_chassis_owner()
            if owner:
                return {"state": "error", "message": owner}
            config = self._configure({k: v for k, v in args.items() if k not in IGNORED_ARGS})
            if not config.get("ok"):
                return {**config, "state": "error"}
            with self._lock:
                self._new_sink()
                self._applied = self._refused = self._posture_refused = 0
                self._sdk_errors = self._dry_run_commands = 0
                self._last_ret, self._last = 0, None
                self._last_refusal_reason = None
                old = (self._node, self._ticker)
                try:
                    self._open(topic)
                except Exception as exc:                      # noqa: BLE001
                    self._sink = None
                    return {"state": "error", "message": f"启动 control/velocity 订阅失败: {exc}"}
                self._barrier_ms = int(time.time() * 1000)
                self._running, self._paused = True, False
                self._disarm_message = None
                self._receive_error = None
                self._topic = topic
            if old[0] is not None:
                self._close(*old)
        print(f"[loco_servo] streaming from {topic} (dry_run={self._dry_run})", flush=True)
        return {"state": "ready", "input": topic, "control_interface": self._interface()}

    def _stop(self, *, restarting=False):
        with self._lock:
            unconfirmed = (self._running or self._stop_pending) and not self._hold()
            self._running = self._paused = False
            self._sink = None
            self._topic = ""
            if unconfirmed:
                if self._disarm_message:
                    return {"state": "error", "message": f"{self._stop_error}，仍在重试停车。{self._disarm_message}"}
                return self._status()
            if not restarting:
                self._disarm_message = None
            if self._stop_deferred:
                return {"state": "idle", "message": STOP_DEFERRED_MESSAGE}
            node, ticker = self._node, self._ticker
            self._node = self._ticker = None
        if node is not None:
            self._close(node, ticker)
        return {"state": "idle"}

    def _halt(self, paused):
        with self.chassis_lifecycle, self._lock:
            if not self._running:
                return self._status()
            if not paused:
                owner = self._other_chassis_owner()
                if owner:
                    return {"state": "error", "message": owner}
            if not self._hold():
                self._paused = True
                return {"state": "error", "message": "StopMove unconfirmed; stream remains paused"}
            self._paused = bool(paused)
            self._barrier_ms = int(time.time() * 1000)
            result = {"state": "paused" if paused else "running", "input": self._topic}
            if self._stop_deferred:
                result["message"] = STOP_DEFERRED_MESSAGE
            return result

    def pause_for_explicit_command(self, _reason=""):
        """Called by another chassis owner under ``chassis_lifecycle`` before it
        drives the chassis. An unconfirmed stop blocks handover even after the
        stream ends."""
        with self._lock:
            if self._stop_pending or (self._running and not self._paused):
                self._paused = True
                self._barrier_ms = int(time.time() * 1000)
                if not self._hold():
                    return {"state": "error", "code": "STOP_UNCONFIRMED",
                            "message": "loco_servo 的 StopMove 未被确认，底盘仍归 loco_servo"}
                print(f"[loco_servo] paused by explicit command: {_reason}", flush=True)
        return None

    # ── wiring ───────────────────────────────────────────────────────────────

    def _open(self, topic):
        from rclpy.node import Node
        from std_msgs.msg import String

        # With MultiThreadedExecutor, an RPC wait blocks only this node's default mutually exclusive group.
        node = Node(f"go2_loco_servo_{abs(hash(topic)) % 100000}")
        try:
            node.create_subscription(String, topic, self._on_message, 1)
            # The watchdog needs its own clock when messages stop. Retry an
            # unconfirmed StopMove once per tick (0.5 s timeout) unless locked.
            ticker = node.create_timer(TICK_S, lambda: self._tick(node))
            self._executor.add_node(node)
        except Exception:
            node.destroy_node()
            raise
        self._node, self._ticker = node, ticker

    def _close(self, node, ticker):
        if node is not None and ticker is not None:
            try:
                ticker.cancel()
            except Exception:                                 # noqa: BLE001
                pass
        if node is not None:
            try:
                self._executor.remove_node(node)
                node.destroy_node()
            except Exception:                                 # noqa: BLE001
                pass

    def _on_message(self, message):
        with self._lock:
            if self._running and not self._paused and self._sink:
                try:
                    self._submit(json.loads(message.data))
                except (TypeError, ValueError, RecursionError):
                    self._refused += 1
                except Exception as exc:                      # noqa: BLE001
                    # A failed send has already disarmed the stream.
                    self._last = {"verdict": "ERROR", "reason": str(exc)}
                    if self._running:
                        self._disarm(f"处理速度指令异常：{type(exc).__name__}: {exc}")

    def _submit(self, command):
        if isinstance(command, dict):
            stamp = command.get("stamp_ms")
            if isinstance(stamp, (int, float)) and stamp <= self._barrier_ms:
                self._last = {"verdict": "DROPPED", "reason": "command predates start/resume/config"}
                return
        if self._settings["rotate_only"] and isinstance(command, dict):
            # Existing policies can send a bounded forward component with yaw.
            values = command.get("values")
            if isinstance(values, list) and len(values) == 6 and type(values[0]) in (float, int):
                if abs(values[0]) <= SPEED_PRESETS[self._settings["speed_preset"]]:
                    command = {**command, "values": [0., *values[1:]]}
        sink, refused = self._sink, self._refused
        outcome = sink.submit(command)
        if self._sink is sink:
            # submit() writes _last_values after _apply() returns, undoing any
            # rebase by _hold() inside _apply(). Restore the actual output here.
            sink.rebase(self._last_output)
        refused_now = self._refused != refused
        self._last = {"verdict": outcome.verdict.name if not refused_now else "REFUSED",
                      "reason": self._last_refusal_reason if refused_now else outcome.reason,
                      "output": list(self._last_output), "dry_run": self._dry_run}

    def _tick(self, source=None):
        with self._lock:
            # A queued callback may outlive its node.
            if self._node is None or (source is not None and source is not self._node):
                return
            try:
                if self._stop_pending or (self._stop_deferred and self._standing_problem() is None):
                    self._hold()
                elif self._running and not self._paused and self._sink:
                    self._sink.tick()
            except Exception as exc:                          # noqa: BLE001
                if not self._running:
                    raise
                self._disarm(f"loco_servo 定时器异常：{type(exc).__name__}: {exc}")
            if self._running or self._stop_pending or self._stop_deferred:
                return
            node, ticker = self._node, self._ticker
            self._node = self._ticker = None
        # Destroy the node off its own timer callback.
        threading.Thread(target=self._close, args=(node, ticker), daemon=True).start()

    def _apply(self, values, _gripper=None):
        values = [0.0 if value == 0 else value for value in values]
        problem = self._standing_problem()
        if problem:
            self._refused += 1
            self._posture_refused += 1
            self._last_refusal_reason = problem
            if self._posture_refused == 1 or self._posture_refused % 100 == 0:
                print(f"[loco_servo] 拒绝速度命令（第 {self._posture_refused} 条）：{problem}",
                      flush=True)
            # Commands are arriving, so the silence watchdog must not escalate.
            if self._posture_refused == 1 or any(self._last_output):
                self._hold()
            return
        self._posture_refused = 0
        self._last_refusal_reason = None
        if self._dry_run:
            self._last_output = values
            self._applied += 1
            self._dry_run_commands += 1
            return
        try:
            ret = self._proxy.Move(float(values[0]), float(values[1]), float(values[5]),
                                   timeout=MOVE_TIMEOUT_S)
        except Exception as exc:                              # noqa: BLE001
            ret, reason = None, f"Move RPC failed: {exc}"
        else:
            reason = f"Move returned {ret}"
        if ret == 0:
            self._stop_deferred = False
            self._last_output = values
            self._applied += 1
            return
        self._refused += 1
        self._sdk_errors += 1
        self._last_ret = ret
        print(f"[loco_servo] SDK 拒绝了速度命令，已停车并断开指令流：{reason}", flush=True)
        # A failed send cannot satisfy ControlSink's watchdog. Hold the chassis
        # and disarm the stream before another non-zero command.
        self._disarm(reason)
        raise RuntimeError(reason)

    def receive_fault(self, reason, broken):
        with self._lock:
            self._receive_error = reason
            if not broken:
                return
            if self._running:
                self._disarm(reason)
                return
            node = self._node
        if node is not None:
            self._tick(node)

    def _disarm(self, reason):
        with self._lock:
            if not self._paused or self._stop_pending:
                self._hold()
            self._running, self._paused = False, True
            self._disarm_message = f"指令流已断开（{reason}），请重新调用 start"
            self._sink = None

    def _hold(self, *_args):
        """Hold the chassis, retrying any unconfirmed StopMove.

        False means a StopMove is unconfirmed and will be retried. True means
        nothing is unconfirmed, but a stop may be deferred until the legs unlock
        (``_stop_deferred``).
        """
        if (self._paused or not self._running) and not self._stop_pending and self._other_chassis_owner():
            # Leave loco's move alone unless a StopMove is still unconfirmed.
            return True
        stop_due = not self._dry_run or self._stop_pending or self._stop_deferred
        if stop_due and self._legs_locked():
            if self._stop_pending or any(self._last_output):
                self._stop_deferred = True
        elif stop_due:
            try:
                ret = self._proxy.StopMove(timeout=STOP_TIMEOUT_S)
            except Exception as exc:                          # noqa: BLE001
                ret, err = None, f"StopMove RPC failed: {exc}"
            else:
                err = f"StopMove returned {ret}"
            if ret != 0:
                first = not self._stop_pending
                self._stop_pending, self._stop_error = True, err
                self._paused = True
                if first:
                    print(f"[loco_servo] {err}; retrying until confirmed", flush=True)
                return False
            self._stop_deferred = False
        self._stop_pending, self._stop_error = False, None
        self._last_output = [0.] * 6
        if self._sink is not None:
            self._sink.rebase(self._last_output)
        return True
