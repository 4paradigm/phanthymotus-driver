#!/usr/bin/env python3
"""Continuous ``motus.control/1`` twist input for the Unitree AS2W chassis.

``loco`` is call-shaped: one MCP call asks the robot to move.  Visual
navigation is stream-shaped and publishes a fresh velocity command every tick.
This card is that data-plane sink.  It deliberately shares the same RpcProxy as
``loco`` and explicitly arbitrates with it, because both ultimately call the
same SportClient.Move service.
"""

from __future__ import annotations

import json
import threading
import time

from common.control import ControlSink, parse_descriptor
from common.control.sink import Outcome


# Initial indoor visual-navigation envelope. These are deliberately far below
# the product's headline speed: AS2-W command scale, lateral support, deadbands
# and stopping distance still need to be measured on this chassis/firmware.
VX_LIMIT = 0.30
VY_LIMIT = 0.10
WZ_LIMIT = 0.40

# Conservative command-step limits.  For twist these are acceleration limits,
# not joint velocity limits.  AS2W's actual no-motion thresholds have not been
# measured, so no ``min_magnitude`` is declared yet; copying R1's foot-gait
# thresholds onto a wheel-legged chassis would be a false hardware claim.
VX_STEP = 0.03
VY_STEP = 0.02
WZ_STEP = 0.05
PINNED_STEP = 1e-6

# Unitree's AS2-W specification lists the standing envelope as
# 721 x 493 x 521 mm (length x width x height). Navigation needs the static
# envelope, not a pre-inflated clearance: navi adds its own margin for wheel-leg
# motion. Front/rear are symmetric because the public specification does not
# locate the rotation centre more precisely than the chassis centre.
FOOTPRINT_HALF_WIDTH = 0.493 / 2.0
FOOTPRINT_FRONT = 0.721 / 2.0
FOOTPRINT_REAR = 0.721 / 2.0
FOOTPRINT_HEIGHT = 0.521

DEFAULT_EXPECTED_HZ = 10.0
MAX_HZ = 20.0
WATCHDOG_MS = 300
MAX_OBS_AGE_MS = 500
TICK_S = 0.02
ZERO = (0.0,) * 6

STANDING_STATES = {
    "STAND_UP", "BALANCE_STAND", "RECOVERY_STAND", "STANDING",
    "AI_STAND_UP", "AI_BALANCE_STAND", "AI_RECOVERY_STAND",
}
MOVING_STATES = {
    "WALK", "WALKING", "RUN", "RUNNING", "MOVE", "MOVING",
    "REGULAR_WALK", "REGULAR_RUN", "AI_FREE_WALK", "AI_WALK", "AI_RUN",
}

AXIS_NAMES = ["vx", "vy", "vz", "wx", "wy", "wz"]


def build_descriptor(expected_hz=DEFAULT_EXPECTED_HZ):
    """Return AS2W's bounded continuous chassis action space."""
    return {
        "control_interface": "motus.control/1",
        "mode": "twist",
        "dof": 6,
        "joint_names": list(AXIS_NAMES),
        "units": {"linear": "m/s", "angular": "rad/s", "time": "s"},
        "limits": {
            "lower": [-VX_LIMIT, -VY_LIMIT, 0.0, 0.0, 0.0, -WZ_LIMIT],
            "upper": [VX_LIMIT, VY_LIMIT, 0.0, 0.0, 0.0, WZ_LIMIT],
            "max_delta_per_step": [VX_STEP, VY_STEP, PINNED_STEP,
                                   PINNED_STEP, PINNED_STEP, WZ_STEP],
            # A zero axis from Navi cancels that component immediately.
            "zero_immediate": True,
        },
        # The base spans both linear and angular axes. Use the two units above.
        "groups": [{"name": "base", "offset": 0, "count": 6, "resource": "base"}],
        "frame": "base_link",
        "rate": {
            "max_hz": MAX_HZ,
            "expected_hz": float(expected_hz),
            "watchdog_ms": WATCHDOG_MS,
            "max_obs_age_ms": MAX_OBS_AGE_MS,
        },
        "force_torque": None,
        "footprint": {
            "shape": "box",
            "half_width": FOOTPRINT_HALF_WIDTH,
            "half_length": (FOOTPRINT_FRONT + FOOTPRINT_REAR) / 2,
            "front": FOOTPRINT_FRONT,
            "rear": FOOTPRINT_REAR,
            "height": FOOTPRINT_HEIGHT,
            "source": "vendor-spec",
        },
    }


class _VelocitySink(ControlSink):
    def screen(self, command):
        """Read-only until submit. Reuse the sink's actual bounds before slew.

        Twist has no max_velocity derivative limit. Other cards keep their
        existing clamp order. Only submit may acquire priority or advance seq.
        """
        error = self._check_contract(command)
        if error is not None:
            return error
        values = tuple(command["values"])
        validity = self._check_freshness(command, self._wall_clock(), hold_on_expiry=any(values))
        if isinstance(validity, Outcome):
            return validity
        return self._check_hard_limits(values, self._clock())


class LocoServoPlugin:
    """Subscribe to one velocity stream and safely apply it to SportClient."""

    PREFIX = "locoservo"

    def __init__(self, plugin_config, namespace, executor, proxy,
                 loco_plugin=None, special_motion_plugin=None,
                 controlled_spatial_plugin=None):
        config = plugin_config or {}
        self._namespace = namespace
        self._executor = executor
        self._proxy = proxy
        self._loco = loco_plugin
        self._special_motion = special_motion_plugin
        self._controlled_spatial = controlled_spatial_plugin
        self._expected_hz = float(
            config.get("expected_hz", DEFAULT_EXPECTED_HZ))
        if not 0 < self._expected_hz <= MAX_HZ:
            raise ValueError(
                f"loco_servo.expected_hz must be in (0, {MAX_HZ}]")

        self._dry_run = config.get("dry_run") is not False
        self._rotate_only = bool(config.get("rotate_only", False))
        self._require_standing = config.get("require_standing") is not False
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
        self._last_command = None
        self._posture_error = ""
        self._accept_from_ms = 0
        self._window = None
        self._last_output = ZERO  # Slew reference only, never measured velocity.
        self._stop_error = ""
        self._pending = None

        if loco_plugin is not None:
            loco_plugin.attach_servo(self)

    def attach_special_motion(self, plugin):
        self._special_motion = plugin

    def attach_controlled_spatial(self, plugin):
        self._controlled_spatial = plugin

    def get_tool(self):
        return {
            "name": "loco_servo",
            "type": "actuator",
            "multiInstance": False,
            "description": (
                "AS2-W 底盘速度伺服。连接 Navi 的 cmd（control/velocity）"
                "接收六轴速度指令，默认空跑，不驱动底盘。"),
            "inputSchema": {
                "type": "object",
                "properties": {
                    "action": {"type": "string", "enum": [
                        "start", "stop", "pause", "resume", "info", "config"]},
                    "input_topic": {"type": "string"},
                    "input_topics": {"type": "array", "items": {"type": "string"}},
                    "dry_run": {"type": "boolean"},
                    "rotate_only": {"type": "boolean"},
                    "require_standing": {"type": "boolean"},
                    "confirm": {"type": "boolean",
                                "description": "变更实时控制和姿态保护时需要操作员明确确认。"},
                },
                "required": ["action"],
                "x-action-params": {
                    "start": {
                        "params": ["input_topic"],
                        "description": "订阅画布连接的单路 control/velocity 速度话题。",
                    },
                    "stop": {"params": [], "description": "请求停车并解除速度订阅。"},
                    "pause": {"params": [], "description": "请求停车，暂停接收指令。"},
                    "resume": {"params": [], "description": "复查底盘占用和姿态，恢复接收新指令。"},
                    "info": {"params": [], "description": "读取空跑开关、订阅话题、指令结果和停车错误。"},
                    "config": {
                        # Agent Core turns these parameters into model tools.
                        # Never offer the model its own live-control confirmation.
                        "params": [],
                        "description": "读取当前伺服配置。安全开关由操作员设置。",
                    },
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
                    "dry_run": {"type": "boolean", "default": True,
                                "description": "空跑校验，不发送底盘指令。保持开启。"},
                    "rotate_only": {"type": "boolean", "default": False,
                                    "description": "仅保留转向，禁止前后和横向速度。"},
                    "require_standing": {"type": "boolean", "default": True,
                                         "description": "校验站立或行走状态。保持开启。"},
                },
            },
            "topic_in": [{
                "format": "control/velocity",
                "desc": "motus.control/1 twist [vx,vy,vz,wx,wy,wz]",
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
            with self._lock:
                return self._config(args)
        return None

    def start(self):
        # Bundle startup must never make the chassis move.  Canvas start supplies
        # an input topic and is the deliberate action that opens the stream.
        pass

    def stop(self):
        self._stop()

    def _interface(self):
        out = dict(self._descriptor_raw)
        if self._dry_run:
            out["dry_run"] = True
        if self._rotate_only:
            out["rotate_only"] = True
        return out

    def _start(self, args):
        with self._lock:
            return self._start_locked(args)

    def _start_locked(self, args):
        if self._running:
            return {"state": "error", "message": f"已经在运行（{self._input_topic}）"}
        if self._stop_error:
            return {"state": "error", "message": self._stop_error}
        topics = args.get("input_topics", [])
        if not isinstance(topics, list):
            return {"state": "error", "message": "input_topics 必须是话题列表"}
        if "input_topic" in args:
            topics = [args["input_topic"], *topics]
        if not topics or any(not isinstance(t, str) or not t.strip() for t in topics):
            return {"state": "error", "message":
                    "缺少 input_topic，请连接 control/velocity 输出"}
        distinct = {t.strip() for t in topics}
        if len(distinct) != 1:
            return {"state": "error", "message": "只能连接一路底盘速度话题，请检查 Navi 的 cmd 接线"}
        topic = distinct.pop()
        if self._loco is not None and self._loco.is_moving():
            return {"state": "error", "message":
                    "loco 正在占用底盘，请先调用 stop_move"}
        owner = self._other_owner()
        if owner:
            return {"state": "error", "message":
                    f"{owner} 正在占用底盘，无法启动 loco_servo"}
        # Starting an actuator stream arms it to accept the next fresh policy
        # command. Validate the vendor motion gate before opening the
        # subscription; the per-command check remains as a defensive fallback.
        posture = self._posture_problem()
        if posture:
            return {"state": "error", "message":
                    f"无法启动 loco_servo：{posture}"}
        if self._executor is None:
            return {"state": "error", "message": "没有 ROS 上下文，无法订阅"}

        self._sink = _VelocitySink(
            self._descriptor, self._apply, on_watchdog=self._expired,
            on_abort=self._expired, hold_on_command_expiry=True,
            require_live_lease=True, require_observation=True, future_tolerance_ms=0)
        self._input_topic = topic
        self._last_command = None
        self._running = True
        self._paused = False
        try:
            self._open(topic)
        except Exception as exc:
            self._running = False
            self._sink = None
            self._input_topic = ""
            return {"state": "error", "message": f"启动失败: {exc}"}
        self._new_window()
        return {"state": "running", "input": topic,
                "dry_run": self._dry_run,
                "control_interface": self._interface()}

    def _new_window(self):
        """Discard queued commands without resetting source arbitration or seq."""
        self._window = object()
        self._accept_from_ms = int(time.time() * 1000)
        self._last_output = ZERO
        self._sink.rebase(ZERO)

    def _stop(self):
        with self._lock:
            if not self._running:
                return {"state": "idle"}
            if not self._paused or self._stop_error:
                self._hold()
            if self._stop_error:
                return {"state": "error", "message": self._stop_error}
            self._running = False
            self._paused = False
            self._sink = None
            self._input_topic = ""
            node, ticker = self._node, self._ticker
            self._node = None
            self._ticker = None
        if node is not None and ticker is not None:
            try:
                node.destroy_timer(ticker)
            except Exception:
                pass
        if node is not None:
            try:
                self._executor.remove_node(node)
                node.destroy_node()
            except Exception:
                pass
        # Actuator lifecycle vocabulary: teardown leaves the card idle and
        # restartable. ``stopped`` is not a canvas lifecycle state.
        return {"state": "idle"}

    def _halt(self, paused):
        resumed = False
        with self._lock:
            if not self._running:
                return {"state": "idle"}
            if self._stop_error:
                return {"state": "error", "message": self._stop_error}
            if paused and self._paused:
                return {"state": "paused", "input": self._input_topic}
            if not paused and self._loco is not None and self._loco.is_moving():
                return {"state": "error", "message":
                        "loco 正在占用底盘，请先调用 stop_move"}
            if not paused:
                owner = self._other_owner()
                if owner:
                    return {"state": "error", "message":
                            f"{owner} 正在占用底盘，无法恢复 loco_servo"}
                if self._paused:
                    posture = self._posture_problem()
                    if posture:
                        return {"state": "paused", "message":
                                f"无法恢复 loco_servo：{posture}"}
                    resumed = True
            self._paused = bool(paused)
            if paused:
                self._hold()
                if self._stop_error:
                    return {"state": "error", "message": self._stop_error}
            elif resumed:
                self._new_window()
        if resumed:
            print("[loco_servo] resumed: fresh valid control commands may "
                  "move the chassis", flush=True)
        return {"state": "paused" if paused else "running",
                "input": self._input_topic}

    def pause_for_explicit_command(self, reason=""):
        with self._lock:
            if not self._running or self._paused:
                return False
            self._paused = True
            self._hold()
        print(f"[loco_servo] paused by explicit command: {reason}", flush=True)
        return not self._stop_error

    def pause_for_posture(self, action):
        """Distinguish a successful StopMove from an inert dry-run pause."""
        with self._lock:
            paused = self.pause_for_explicit_command(f"loco.{action}")
            return self.handoff_error(action), paused and not self._dry_run

    def handoff_error(self, action):
        """Called under the shared chassis lock before another writer acts."""
        with self._lock:
            if not self._stop_error:
                return None
            return {"ret": -1, "accepted": False, "action": action,
                    "error": "SERVO_STOP_FAILED", "reason": self._stop_error}

    def _config(self, args):
        dangerous_transition = (
            (args.get("dry_run") is False and self._dry_run)
            or (args.get("require_standing") is False
                and self._require_standing)
        )
        if dangerous_transition and args.get("confirm") is not True:
            return {
                "ok": False,
                "state": ("paused" if self._running and self._paused else
                          "running" if self._running else "idle"),
                "code": "CONFIRM_REQUIRED",
                "message": (
                    "关闭 dry_run 或姿态保护会启用真实底盘运动或移除运动门，"
                    "必须提供 confirm=true"),
            }
        for name in ("dry_run", "rotate_only", "require_standing"):
            if name in args and args[name] is not True and args[name] is not False:
                return {"ok": False, "code": "INVALID_ARGUMENT",
                        "message": f"{name} must be a boolean"}
        # dispatch holds the same chassis lock across confirmation and apply.
        if self._stop_error:
            return {"ok": False, "state": "error", "message": self._stop_error}
        enabling_live = args.get("dry_run") is False and self._dry_run
        effective_gate = args.get("require_standing", self._require_standing)
        if enabling_live and self._running and not self._paused and effective_gate:
            posture = self._posture_problem(force=True)
            if posture:
                return {"ok": False, "state": "running", "code": "MOTION_GATE_REJECTED",
                        "message": f"无法启用实时底盘控制：{posture}"}
        changed = {k: args[k] for k in ("dry_run", "rotate_only", "require_standing")
                   if k in args and args[k] != getattr(self, "_" + k)}
        if changed and self._running and not self._paused:
            if not self._dry_run:
                self._hold()
                if self._stop_error:
                    return {"ok": False, "state": "error", "message": self._stop_error}
            self._new_window()
        for name, value in changed.items():
            setattr(self, "_" + name, value)
        state = ("paused" if self._running and self._paused else
                 "running" if self._running else "idle")
        return {"ok": True, "state": state,
                "dry_run": self._dry_run,
                "rotate_only": self._rotate_only,
                "require_standing": self._require_standing}

    def _other_owner(self):
        if (self._special_motion is not None
                and self._special_motion.is_running()):
            return "special_motion"
        if (self._controlled_spatial is not None
                and self._controlled_spatial.is_navigating()):
            return "controlled_spatial"
        return ""

    def _info(self):
        with self._lock:
            return {
                "state": ("paused" if self._running and self._paused else
                          "running" if self._running else "idle"),
                "input": self._input_topic,
                "topic_in": ([{"topic": self._input_topic, "format": "control/velocity"}]
                             if self._running else []),
                "stop_error": self._stop_error,
                "dry_run": self._dry_run,
                "rotate_only": self._rotate_only,
                "require_standing": self._require_standing,
                "applied": self._applied,
                "holds": self._holds,
                "refused": self._refused,
                "sdk_errors": self._sdk_errors,
                "last_ret": self._last_ret,
                "posture_problem": self._posture_error,
                "last": self._last_command,
                "control_interface": self._interface(),
            }

    def _open(self, topic):
        from rclpy.callback_groups import MutuallyExclusiveCallbackGroup
        from rclpy.node import Node
        from std_msgs.msg import String

        node = Node(f"as2w_loco_servo_{abs(hash(topic)) % 100000}")
        session = self._sink
        try:
            subscription = node.create_subscription(
                String, topic, lambda msg: self._on_message(msg, session), 1)
            # A slow state query must not monopolize the timer's callback group.
            self._watchdog_group = MutuallyExclusiveCallbackGroup()
            ticker = node.create_timer(TICK_S, lambda: self._tick(session),
                                       callback_group=self._watchdog_group)
            if not subscription or not ticker or self._executor.add_node(node) is False:
                raise RuntimeError("未能注册速度订阅或看门狗")
        except Exception:
            try:
                self._executor.remove_node(node)
            finally:
                node.destroy_node()
            raise
        self._ticker = ticker
        self._node = node

    def _on_message(self, message, session=None):
        # Only the read-only posture RPC is outside the chassis lock. A stop,
        # expiry, restart or mode change invalidates its outstanding result.
        with self._lock:
            sink = self._sink
            if sink is None or not self._running or self._paused:
                return
            if session is not None and session is not sink:
                return
            # The next subscription callback may beat the timer to an expiry.
            # Do not let submit replace an expired lease before we brake.
            if any(self._last_output):
                sink.tick()
                if self._paused:
                    return
            try:
                command = json.loads(message.data)
            except (TypeError, ValueError, RecursionError):
                self._last_command = {"verdict": "REJECTED", "reason": "无效 JSON",
                                      "at": time.time()}
                return
            if isinstance(command, dict):
                if command.get("gripper") is not None:
                    self._last_command = {"verdict": "REJECTED", "reason": "底盘不接受 gripper",
                                          "at": time.time()}
                    return
                stamp = command.get("stamp_ms")
                if type(stamp) in (float, int) and stamp < self._accept_from_ms:
                    self._last_command = {"verdict": "DROPPED", "reason": "指令早于本次启动或恢复",
                                          "at": time.time()}
                    return
            error = sink.screen(command)
            if error is not None:
                self._last_command = {"verdict": error.verdict.name, "reason": error.reason,
                                      "at": time.time()}
                if isinstance(command, dict):
                    self._last_command["seq"] = command.get("seq")
                return
            window = self._window
            values = command["values"]
            check = self._require_standing and (
                values[5] or (not self._rotate_only and any(values[:2])))
        posture = self._read_posture() if check else ""
        with self._lock:
            if not self._running or self._paused or sink is not self._sink or window is not self._window:
                return
            if any(self._last_output):
                sink.tick()
                if self._paused or window is not self._window:
                    return
            if check:
                self._posture_error = posture
            self._last_command = None
            self._pending = (command, posture)
            try:
                outcome = sink.submit(command)
            finally:
                self._pending = None
            if outcome.applied:
                # submit stores its requested output *after* _apply returns.
                # A refusal, hold or rotate-only filter may have changed it.
                sink.rebase(self._last_output)
            if self._last_command is None:
                self._last_command = {
                    "verdict": outcome.verdict.name,
                    "reason": outcome.reason,
                    "at": time.time(),
                }
            if isinstance(command, dict):
                self._last_command["seq"] = command.get("seq")
            if outcome.applied and not self._stop_error:
                self._last_command["output"] = list(self._last_output)

    def _tick(self, session=None):
        with self._lock:
            if session is not None and session is not self._sink:
                return
            if self._sink is not None and self._running and not self._paused:
                self._sink.tick()

    def _posture_problem(self, force=False):
        if not self._require_standing and not force:
            return ""
        self._posture_error = self._read_posture()
        return self._posture_error

    def _read_posture(self):
        try:
            code, state = self._proxy.GetState()
        except Exception as exc:
            return f"读不到运动状态（{exc}）"
        if type(code) is not int or code != 0 or not isinstance(state, dict):
            return f"读不到运动状态（code={code}）"
        name = str(state.get("fsm_name", "")).strip().upper()
        standing = name in STANDING_STATES or name in MOVING_STATES
        return "" if standing else f"机器人当前状态 {name or 'UNKNOWN'} 不允许移动"

    def _apply(self, values, _gripper=None):
        with self._lock:
            if not self._running or self._paused:
                return
            vx, vy, wz = float(values[0]), float(values[1]), float(values[5])
            if self._rotate_only:
                vx = vy = 0.0
            if not (vx or vy or wz):
                # Reached only after the normal seq, TTL and priority checks.
                self._hold()
                if not self._stop_error:
                    self._applied += 1
                return
            cmd, problem = self._pending if self._pending is not None else (None, self._posture_problem())
            if not problem and cmd is not None:
                # GetState is synchronous; a valid packet can expire mid-RPC.
                now = int(time.time() * 1000)
                if (not 0 <= now - cmd["stamp_ms"] < min(cmd["ttl_ms"], WATCHDOG_MS)
                        or not 0 <= now - cmd["obs_stamp_ms"] < MAX_OBS_AGE_MS):
                    problem = "读取姿态后指令或观测已过期"
            if problem:
                self._refused += 1
                self._last_command = {"verdict": "REFUSED", "reason": problem,
                                      "at": time.time()}
                self._hold()
                return
            if self._dry_run:
                self._last_output = (vx, vy, 0., 0., 0., wz)
                self._applied += 1
                return
            try:
                ret = self._proxy.Move(vx, vy, wz)
            except Exception as exc:
                ret = 3104
                problem = f"Move RPC failed: {exc}"
            self._last_ret = ret
            if type(ret) is not int or ret != 0:
                self._sdk_errors += 1
                self._last_command = {"verdict": "SDK_ERROR",
                                      "reason": problem or f"Move returned {ret}",
                                      "at": time.time()}
                self._hold()
            else:
                self._last_output = (vx, vy, 0., 0., 0., wz)
                self._applied += 1
                self._sdk_errors = 0

    def _expired(self, *_args):
        # Expired dry-run commands from before a mode change must never
        # translate into real RPCs. A successful stop already rebased to zero.
        if any(self._last_output):
            self._hold()

    def _hold(self):
        with self._lock:
            # A paused policy no longer owns the chassis. Its watchdog or
            # shutdown must not stop a subsequent explicit loco movement.
            if (self._loco is not None and self._loco.is_moving()) or self._other_owner():
                return
            self._window = object()
            self._holds += 1
            if not self._dry_run:
                try:
                    ret = self._proxy.StopMove()
                except Exception as exc:
                    ret = 3104
                    print(f"[loco_servo] StopMove failed: {exc}", flush=True)
                if type(ret) is not int or ret != 0:
                    self._last_ret = ret
                    self._sdk_errors += 1
                    self._paused = True
                    self._stop_error = f"StopMove 返回 {ret}，未确认停止，请现场核实"
                    self._last_command = {"verdict": "SDK_ERROR", "reason": self._stop_error,
                                          "at": time.time()}
                    return
                self._stop_error = ""
            self._last_output = ZERO
            if self._sink is not None and self._pending is None:
                self._sink.rebase(ZERO)
