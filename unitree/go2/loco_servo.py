#!/usr/bin/env python3
"""Continuous ``motus.control/1`` twist input for the Unitree Go2 chassis.

``loco`` is call-shaped: one MCP call asks the robot to move. A navigation
policy such as ActuCore's ``navi`` is stream-shaped and publishes a fresh
velocity every tick on a ``control/velocity`` topic. This card is that
data-plane sink, the Go2 counterpart of ``unitree/r1/loco_servo.py`` and
``unitree/as2w/loco_servo.py``.

It shares ``loco``'s RpcProxy and both end in the same ``SportClient.Move``.
Matching ``x-resource`` does not keep two routes to one motor apart, so the two
cards are wired together explicitly: this card refuses to start while ``loco``
is moving, and ``loco``'s own motion commands pause it first. An explicit
instruction from a person outranks a running policy.

The posture gate reads the FSM code Go2 reports in ``rt/sportmodestate``
(``error_code``: 100 agile, 1013 balance_stand, ...). ``mode`` in the same
message stays 0 on current firmware and says nothing. The reading comes from
``loco_state``'s existing subscription rather than an RPC per command.
"""

from __future__ import annotations

import json
import threading
import time

from common.control import ControlSink, parse_descriptor


# Indoor visual-navigation envelope, well below the product's headline speed
# (loco accepts vx up to 3.8 m/s). A policy may ask for less, never for more.
VX_LIMIT = 0.8          # m/s
VY_LIMIT = 0.4          # m/s
WZ_LIMIT = 1.2          # rad/s

# Step limits per accepted command. For twist these bound acceleration:
# at 10 Hz, 0.1 m/s per step is 1 m/s². Go2's no-motion thresholds have not
# been measured, so no ``min_magnitude`` is declared; copying R1's biped
# numbers onto a quadruped would be a false hardware claim.
VX_STEP = 0.10
VY_STEP = 0.05
WZ_STEP = 0.20
PINNED_STEP = 1e-6

# Unitree's Go2 specification lists the standing envelope as
# 700 x 310 x 400 mm (length x width x height). Static body only; navi adds
# its own margin for leg swing.
FOOTPRINT_HALF_WIDTH = 0.310 / 2.0
FOOTPRINT_FRONT = 0.700 / 2.0
FOOTPRINT_REAR = 0.700 / 2.0
FOOTPRINT_HEIGHT = 0.400

# Rate and freshness bounds are carried over from unitree/r1/loco_servo.py and
# estimated for Go2, not measured on it. At the 0.8 m/s cap the 300 ms
# watchdog is about 24 cm of travel before the chassis is told to stop.
DEFAULT_EXPECTED_HZ = 10.0
MAX_HZ = 20.0
WATCHDOG_MS = 300
MAX_OBS_AGE_MS = 500

# FSM codes (``SportModeState.error_code``) in which a Move is a walk. Anything
# else — lying down, damping, sitting, a flip in progress, or a code this list
# does not know — refuses the command. Names follow device._GO2_STATE_CODES.
MOVABLE_FSM = {
    100: "agile",
    1013: "balance_stand",
    1015: "regular_walk",
    1016: "regular_run",
    1017: "economy_mode",
    2007: "dodge_avoid",
    2010: "classic",
}
# A state reading older than this is no reading. Estimated, as above;
# rt/sportmodestate normally arrives far faster than this.
STATE_MAX_AGE_S = 1.0

AXIS_NAMES = ["vx", "vy", "vz", "wx", "wy", "wz"]


def build_descriptor(expected_hz=DEFAULT_EXPECTED_HZ):
    """Return Go2's bounded continuous chassis action space."""
    return {
        "control_interface": "motus.control/1",
        "mode": "twist",
        "dof": 6,
        "joint_names": list(AXIS_NAMES),
        "units": {"linear": "m/s", "angular": "rad/s", "time": "s"},
        "limits": {
            # vz, wx, wy are pinned to zero so a policy commanding them is
            # rejected rather than having part of its output dropped.
            "lower": [-VX_LIMIT, -VY_LIMIT, 0.0, 0.0, 0.0, -WZ_LIMIT],
            "upper": [VX_LIMIT, VY_LIMIT, 0.0, 0.0, 0.0, WZ_LIMIT],
            "max_delta_per_step": [VX_STEP, VY_STEP, PINNED_STEP,
                                   PINNED_STEP, PINNED_STEP, WZ_STEP],
            # No max_velocity: in a velocity space it would be jerk.
        },
        "groups": [{"name": "base", "offset": 0, "count": 6,
                    "unit": "m/s", "resource": "base"}],
        "frame": "base_link",
        "rate": {
            "max_hz": MAX_HZ,
            "expected_hz": float(expected_hz),
            "watchdog_ms": WATCHDOG_MS,
            "max_obs_age_ms": MAX_OBS_AGE_MS,
        },
        # The chassis reports no force-torque; null keeps that visible.
        "force_torque": None,
        "footprint": {
            "shape": "box",
            "half_width": FOOTPRINT_HALF_WIDTH,
            "front": FOOTPRINT_FRONT,
            "rear": FOOTPRINT_REAR,
            "height": FOOTPRINT_HEIGHT,
            "source": "vendor-spec",
        },
    }


class LocoServoPlugin:
    """Subscribe to one velocity stream and apply it through SportClient.Move."""

    PREFIX = "locoservo"      # no underscore — dispatch routes on partition("_")

    _TOGGLES = ("dry_run", "rotate_only", "require_standing")

    def __init__(self, plugin_config, namespace, executor, proxy,
                 loco_plugin=None, state_source=None):
        config = plugin_config or {}
        self._namespace = namespace
        self._executor = executor
        self._proxy = proxy
        self._loco = loco_plugin
        # Anything with ``latest_fsm() -> (code | None, age_s)``; in the bundle
        # this is the loco_state plugin.
        self._state = state_source
        self._expected_hz = float(config.get("expected_hz", DEFAULT_EXPECTED_HZ))
        if not 0 < self._expected_hz <= MAX_HZ:
            raise ValueError(f"loco_servo.expected_hz must be in (0, {MAX_HZ}]")

        # Off by default, as on R1: start() is inert, and a chassis moves only
        # after a stream is wired, a policy started and a target given. A
        # default-on dry run makes every fresh deploy a silently dead chassis.
        self._dry_run = bool(config.get("dry_run", False))
        self._rotate_only = bool(config.get("rotate_only", False))
        self._require_standing = bool(config.get("require_standing", True))
        self._descriptor_raw = build_descriptor(self._expected_hz)
        self._descriptor = parse_descriptor(self._descriptor_raw)

        self._lock = (loco_plugin.motion_lock if loco_plugin is not None
                      else threading.RLock())
        self._sink = None
        self._node = None
        self._ticker = None
        self._input_topic = ""
        self._running = False
        self._paused = False
        self._applied = 0
        self._holds = 0
        self._refused = 0
        self._sdk_errors = 0
        self._last_ret = 0
        self._stop_failures = 0
        self._last_command = None
        self._posture_error = ""
        # True once a stop is confirmed and no Move has been sent since: the
        # chassis is at rest, so the step limit must count from zero.
        self._stopped = True

        if loco_plugin is not None:
            loco_plugin.attach_servo(self)

    # ── tool ─────────────────────────────────────────────────────────────────

    def get_tool(self):
        return {
            "name": "loco_servo",
            "type": "actuator",
            "multiInstance": False,
            "description": (
                "Go2 底盘的连续速度控制：订阅一路 motus.control/1 twist 指令流"
                f"（6 维，≤{self._expected_hz:g} Hz）驱动底盘。"
                "普通走动用 loco 的 move，这张卡片是给 navi 等导航/执行模型用的。"),
            "inputSchema": {
                "type": "object",
                "properties": {
                    "action": {"type": "string", "enum": [
                        "start", "stop", "pause", "resume", "info"]},
                    "input_topic": {"type": "string",
                                    "description": "control/velocity 指令流话题"},
                },
                "required": ["action"],
                # start/stop are absent: start needs an input topic the model
                # does not have, so a model that stopped it could not restart it.
                "x-action-params": {
                    "pause": {"params": [],
                              "description": "立即停止底盘并保持订阅；resume 可继续"},
                    "resume": {"params": [], "description": "继续执行"},
                },
                "x-hooks": {
                    "on_interrupt_motion": {"action": "pause"},
                    "on_interrupt_all": {"action": "pause"},
                },
                "x-is-dangerous": True,
                "x-resource": ["base"],
            },
            "configSchema": {
                "type": "object",
                "properties": {
                    "dry_run": {
                        "type": "boolean", "default": False,
                        "description": "空跑：照常接收、检查、计数，但不调用 SDK，"
                                       "机器狗不会动。第一次在真机上试新策略时先打开"},
                    "rotate_only": {
                        "type": "boolean", "default": False,
                        "description": "只转不走：vx / vy 在到达 SDK 前清零，保留 vyaw"},
                    "require_standing": {
                        "type": "boolean", "default": True,
                        "description": "要求机器狗处于站立/行走状态才执行指令。"
                                       "只有没接底盘的台架才需要关掉"},
                },
            },
            "topic_in": [{
                "format": "control/velocity",
                "desc": "motus.control/1 twist，6 维 [vx,vy,vz,wx,wy,wz]",
            }],
        }

    def dispatch(self, action, args):
        if action == "start":
            return self._start(args)
        if action == "stop":
            return self._stop()
        if action == "pause":
            return self._halt(True)
        if action == "resume":
            return self._halt(False)
        if action == "info":
            return self._info()
        if action == "config":
            return self._config(args)
        return None

    def start(self):
        # Bundle startup must never make the chassis move. Canvas start supplies
        # an input topic and is the deliberate act that opens the stream.
        pass

    def stop(self):
        self._stop()

    # ── state ────────────────────────────────────────────────────────────────

    def _state_name(self):
        if self._running and self._paused:
            return "paused"
        return "running" if self._running else "idle"

    def _interface(self):
        # dry_run / rotate_only ride along so the upstream card can say that
        # its commands are being swallowed; it has no other way to know.
        out = dict(self._descriptor_raw)
        if self._dry_run:
            out["dry_run"] = True
        if self._rotate_only:
            out["rotate_only"] = True
        return out

    def _info(self):
        with self._lock:
            return {
                "state": self._state_name(),
                "input": self._input_topic,
                "dry_run": self._dry_run,
                "rotate_only": self._rotate_only,
                "require_standing": self._require_standing,
                "applied": self._applied,
                "holds": self._holds,
                "refused": self._refused,
                "sdk_errors": self._sdk_errors,
                "last_ret": self._last_ret,
                "stop_failures": self._stop_failures,
                "posture_problem": self._posture_error,
                "last": self._last_command,
                "control_interface": self._interface(),
            }

    def _config(self, args):
        """Apply the operator's switches, including while streaming."""
        for name in self._TOGGLES:
            if name in args and not isinstance(args[name], bool):
                return {"ok": False, "code": "INVALID_ARGUMENT",
                        "message": f"{name} must be a boolean"}
        changed = {}
        with self._lock:
            if (args.get("dry_run") is True and not self._dry_run
                    and self._running and not self._paused):
                # Going dry while the chassis is moving must stop it now.
                self._hold()
            for name in self._TOGGLES:
                if name in args and getattr(self, f"_{name}") != args[name]:
                    changed[name] = args[name]
                    setattr(self, f"_{name}", args[name])
            state = self._state_name()
        if changed:
            print(f"[loco_servo] config changed while {state}: "
                  + ", ".join(f"{k}={v}" for k, v in changed.items()), flush=True)
        return {"ok": True, "state": state,
                **{name: getattr(self, f"_{name}") for name in self._TOGGLES}}

    # ── lifecycle ────────────────────────────────────────────────────────────

    def _start(self, args):
        topic = str(args.get("input_topic") or "").strip()
        if not topic:
            topics = args.get("input_topics") or []
            topic = str(topics[0] if topics else "").strip()
        if not topic:
            return {"state": "error", "message":
                    "缺少 input_topic —— 请在画布上把一路 control/velocity 源连到这张卡片"}
        with self._lock:
            if self._running:
                return {"state": "error",
                        "message": f"已经在运行（{self._input_topic}）"}
            if self._loco is not None and self._loco.is_moving():
                return {"state": "error", "message":
                        "loco 正在驱动底盘（move 未结束）—— 请先调用 loco 的 stop_move"}
            if self._executor is None:
                return {"state": "error", "message": "没有 ROS 上下文，无法订阅"}
            # Posture is checked per command, not here: the canvas comes up
            # while the dog is often lying down, and that says nothing about
            # whether the wiring is right.
            self._sink = ControlSink(self._descriptor, self._apply,
                                     on_watchdog=self._hold, on_abort=self._hold)
            self._input_topic = topic
            self._running = True
            self._paused = False
            # Without a baseline the sink passes the first command unclamped,
            # so a fresh session could start at the full speed cap.
            self._sink.rebase([0.0] * 6)
            self._stopped = True
            self._applied = self._holds = self._refused = 0
            self._stop_failures = self._sdk_errors = 0
            self._last_ret = 0
            self._posture_error = ""
            try:
                self._open(topic)
            except Exception as exc:                          # noqa: BLE001
                self._running = False
                self._sink = None
                self._input_topic = ""
                return {"state": "error", "message": f"启动失败: {exc}"}
        print(f"[loco_servo] streaming from {topic} (dry_run={self._dry_run})",
              flush=True)
        return {"state": "running", "input": topic, "dry_run": self._dry_run,
                "rotate_only": self._rotate_only,
                "control_interface": self._interface()}

    def _stop(self):
        with self._lock:
            if not self._running:
                return {"state": "idle"}
            # Stop the chassis before tearing down the subscription.
            if not self._paused:
                self._hold()
            self._running = False
            self._paused = False
            self._sink = None
            node, ticker = self._node, self._ticker
            self._node = None
            self._ticker = None
        if node is not None and ticker is not None:
            try:
                node.destroy_timer(ticker)
            except Exception:                                 # noqa: BLE001
                pass
        if node is not None:
            try:
                self._executor.remove_node(node)
                node.destroy_node()
            except Exception:                                 # noqa: BLE001
                pass
        return {"state": "idle"}

    def _halt(self, paused):
        """pause / resume. A chassis given a velocity keeps going, so pause
        commands a stop rather than just ignoring the stream."""
        with self._lock:
            if not self._running:
                return {"state": "idle", "message": "卡片未在运行"}
            if not paused and self._loco is not None and self._loco.is_moving():
                return {"state": "error", "message":
                        "loco 正在驱动底盘 —— 请先调用 loco 的 stop_move"}
            self._paused = bool(paused)
            if paused:
                self._hold()
            self._settle_baseline()
            return {"state": self._state_name(), "input": self._input_topic}

    def pause_for_explicit_command(self, reason=""):
        """Called by ``loco`` before it drives the chassis itself."""
        with self._lock:
            if not self._running or self._paused:
                return False
            self._paused = True
            self._hold()
            self._settle_baseline()
        print(f"[loco_servo] paused by explicit loco command: {reason}", flush=True)
        return True

    # ── wiring ───────────────────────────────────────────────────────────────

    def _open(self, topic):
        from rclpy.node import Node
        from std_msgs.msg import String

        node = Node(f"go2_loco_servo_{abs(hash(topic)) % 100000}")
        try:
            node.create_subscription(String, topic, self._on_message, 1)
            # The watchdog fires from tick, so it needs its own clock: the
            # point is to notice that messages have stopped arriving.
            ticker = node.create_timer(WATCHDOG_MS / 2000.0, self._tick)
            self._executor.add_node(node)
        except Exception:
            node.destroy_node()
            raise
        self._ticker = ticker
        self._node = node

    def _on_message(self, message):
        # Serialised with watchdog, pause and loco's own commands: a callback
        # that started before preemption finishes before the explicit command.
        with self._lock:
            sink = self._sink
            if sink is None or not self._running or self._paused:
                return
            try:
                command = json.loads(message.data)
            except (TypeError, ValueError):
                return          # one bad frame must not take the stream down
            self._last_command = None
            outcome = sink.submit(command)
            self._settle_baseline()
            if self._last_command is None and outcome is not None:
                self._last_command = {
                    "verdict": str(getattr(outcome.verdict, "name", outcome.verdict)),
                    "reason": getattr(outcome, "reason", ""),
                    "at": time.time(),
                }

    def _tick(self):
        with self._lock:
            if self._sink is not None and self._running and not self._paused:
                self._sink.tick()
                self._settle_baseline()

    def _settle_baseline(self):
        """Count the next step from zero once the chassis is confirmed at rest.

        Called after submit/tick return, never inside them: a submit records
        the values it applied when it finishes, which would overwrite a rebase
        made from within _apply. A refused command is recorded the same way,
        though nothing moved.
        """
        if self._stopped and self._sink is not None:
            self._sink.rebase([0.0] * 6)

    def _posture_problem(self):
        if not self._require_standing:
            return ""
        if self._state is None:
            return "没有运动状态来源（loco_state 未启用），无法确认机器狗站着"
        code, age = self._state.latest_fsm()
        if code is None or age > STATE_MAX_AGE_S:
            return "读不到 rt/sportmodestate 运动状态，不执行速度指令"
        if code not in MOVABLE_FSM:
            return (f"机器狗当前状态码 {code}，不是站立/行走状态，不执行速度指令。"
                    "请先用 loco 的 stand_up / balance_stand 让它站起来")
        return ""

    def _apply(self, values, _gripper=None):
        # Called by the sink from inside _on_message, so the lock is held.
        vx, vy, wz = float(values[0]), float(values[1]), float(values[5])
        if self._rotate_only:
            vx = vy = 0.0
        problem = self._posture_problem()
        newly_refused = bool(problem) and not self._posture_error
        self._posture_error = problem
        if problem:
            self._refused += 1
            if self._refused == 1 or self._refused % 100 == 0:
                print(f"[loco_servo] 拒绝执行（第 {self._refused} 条）：{problem}",
                      flush=True)
            self._last_command = {"verdict": "REFUSED", "reason": problem,
                                  "at": time.time()}
            # Stop once when the gate closes, not ten times a second after.
            if newly_refused:
                self._hold()
            return
        if self._dry_run:
            self._applied += 1
            return
        try:
            ret = self._proxy.Move(vx, vy, wz)
        except Exception as exc:                              # noqa: BLE001
            ret = None
            reason = f"Move RPC failed: {exc}"
        else:
            reason = f"Move returned {ret}"
        if ret == 0:
            self._applied += 1
            self._stopped = False
            if self._sdk_errors:
                print(f"[loco_servo] SDK 恢复接受指令（此前拒绝 {self._sdk_errors} 条）",
                      flush=True)
            self._sdk_errors = 0
            self._last_ret = 0
            return
        # Kept, not discarded: an SDK rejecting every command must not look
        # like one working perfectly.
        self._sdk_errors += 1
        self._last_ret = ret
        if self._sdk_errors == 1 or self._sdk_errors % 100 == 0:
            print(f"[loco_servo] SDK 拒绝了指令（第 {self._sdk_errors} 条）："
                  f"Move(vx={vx:+.3f}, vy={vy:+.3f}, vyaw={wz:+.3f}) -> {reason}",
                  flush=True)
        self._last_command = {"verdict": "SDK_ERROR", "reason": reason,
                              "at": time.time()}
        self._hold()

    def _hold(self, *_args):
        """Watchdog, abort, pause and teardown land here: a chassis holds by
        being told to stop, not by being left alone."""
        with self._lock:
            # A paused policy no longer owns the chassis; its watchdog must not
            # stop an explicit loco movement that has since taken over.
            if self._loco is not None and self._loco.is_moving():
                return
            self._holds += 1
            if self._dry_run:
                self._stopped = True
                return
            try:
                ret = self._proxy.StopMove()
            except Exception as exc:                          # noqa: BLE001
                print(f"[loco_servo] StopMove raised: {exc}", flush=True)
                ret = None
            if ret == 0:
                self._stopped = True
            else:
                # Not confirmed: the chassis may still be at the last commanded
                # speed, so the step baseline stays where it was.
                self._stop_failures += 1
                self._last_ret = ret
                # Reachable once per command when every Move fails too.
                if self._stop_failures == 1 or self._stop_failures % 100 == 0:
                    print(f"[loco_servo] StopMove 未被确认（第 {self._stop_failures} 次）："
                          f"ret={ret}", flush=True)
