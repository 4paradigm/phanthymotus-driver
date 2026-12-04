"""Continuous ``motus.control/1`` velocity input for the S10 Pro."""

from __future__ import annotations

import copy
import http.client
import json
import math
import os
import threading
import time

from chassis_settings import GAITS, MODES, NAVIGATION, S10ChassisSettings
from common.control import ControlSink, parse_descriptor
from domain_bridge import CoreSubscriber

AXES = ["vx", "vy", "vz", "wx", "wy", "wz"]
VX_LIMIT, WZ_LIMIT = 1.67, 1.0
LEGACY_VY_LIMIT = 0.4
# S10 Pro operating maximum: 2 m/s (https://www.deeprobotics.cn/products/detail/2.html).
# Driver tiers use 15/30/50% of that maximum, below this SDK's 1.67 m/s cap.
# These are command ceilings, not measured minimum stable chassis speeds.
SPEED_PRESETS = {"slow": .30, "normal": .60, "fast": 1.00}
DEFAULT_SETTINGS = {"dry_run": True, "rotate_only": False, "speed_preset": "normal",
                    "min_vx": 0., "min_vy": 0., "min_wz": 0., "linear_acceleration": .3,
                    "angular_acceleration": 2., "wz_limit": WZ_LIMIT}


def _validated_settings(values):
    unknown = set(values) - set(DEFAULT_SETTINGS)
    if unknown:
        raise ValueError("unsupported loco_servo setting: " + ", ".join(sorted(unknown)))
    result = {**DEFAULT_SETTINGS, **values}
    for key in ("dry_run", "rotate_only"):
        if type(result[key]) is not bool:
            raise ValueError(f"{key} must be a boolean")
    if result["speed_preset"] not in SPEED_PRESETS:
        raise ValueError("speed_preset must be slow, normal or fast")
    for key in ("min_vx", "min_vy", "min_wz", "linear_acceleration", "angular_acceleration", "wz_limit"):
        value = result[key]
        allow_zero = key in ("min_vx", "min_vy", "min_wz")
        try:
            valid = (not isinstance(value, bool) and isinstance(value, (int, float))
                     and math.isfinite(value) and (value >= 0 if allow_zero else value > 0))
        except OverflowError:
            valid = False
        if not valid:
            raise ValueError(f"{key} must be a finite {'nonnegative' if allow_zero else 'positive'} number")
        result[key] = float(value)
    if result["min_vx"] > min(SPEED_PRESETS[result["speed_preset"]], VX_LIMIT):
        raise ValueError("min_vx must not exceed the selected forward-speed limit")
    if result["min_vy"] > LEGACY_VY_LIMIT:
        raise ValueError("min_vy must not exceed the previous lateral-speed limit")
    # Saved cards can still supply the old floor. This servo disables vy.
    result["min_vy"] = 0.
    if result["wz_limit"] > WZ_LIMIT:
        raise ValueError("wz_limit must not exceed the chassis yaw limit")
    if result["min_wz"] > result["wz_limit"]:
        raise ValueError("min_wz must not exceed wz_limit")
    return result


def build_descriptor(expected_hz=10.0, settings=None):
    settings = _validated_settings(settings or {})
    vx = 0. if settings["rotate_only"] else min(SPEED_PRESETS[settings["speed_preset"]], VX_LIMIT)
    linear_step = settings["linear_acceleration"] / expected_hz
    angular_step = settings["angular_acceleration"] / expected_hz
    return {
        "control_interface": "motus.control/1", "mode": "twist", "dof": 6,
        "joint_names": AXES, "units": {"linear": "m/s", "angular": "rad/s", "time": "s"},
        "limits": {"lower": [-vx, 0, 0, 0, 0, -settings["wz_limit"]],
                   "upper": [vx, 0, 0, 0, 0, settings["wz_limit"]],
                   "min_magnitude": [min(vx, settings["min_vx"]), 0, 0, 0, 0, settings["min_wz"]],
                   "zero_immediate": True,
                   "max_delta_per_step": [linear_step, linear_step, 1e-6, 1e-6, 1e-6, angular_step]},
        "frame": "base_link",
        # Estimated standing width and the existing longitudinal sweep extent.
        "footprint": {"half_width": 0.20, "half_length": 0.23, "source": "estimate"},
        "rate": {"max_hz": 20.0, "expected_hz": float(expected_hz), "watchdog_ms": 1000,
                 "max_command_ttl_ms": 1000, "max_obs_age_ms": 1000},
        "force_torque": None,
    }


class S10LocoServoPlugin:
    PREFIX = "loco_servo"
    NAVI_TOPIC = "/actucore/navi/cmd"
    PREPARE_TIMEOUT = 15.0  # Same feedback window as loco.gait.

    def __init__(self, native, ros2=None, motion=None, config=None):
        self.native, self.ros2, self.motion = native, ros2, motion
        self._chassis = getattr(motion, "settings", None) or S10ChassisSettings(native)
        self._preparing = {}
        self._restore_pending = {}
        self.navigation = None
        self._motion_enabled = False
        self._settings = _validated_settings(config or {})
        self._descriptor_raw = build_descriptor(settings=self._settings)
        self._descriptor = parse_descriptor(self._descriptor_raw)
        self._lock = threading.RLock()
        self.chassis_lifecycle = threading.RLock()
        self._activation = None
        self._navi_input = False
        self._wait_id = None
        self._goal_clear = False
        self._wait_message = ""
        self._goal_check = threading.Lock()
        self._sink = None
        self._node = None
        self._timer = None
        self._running = False
        self._paused = False
        self._topic = ""
        self._subscriber = None
        self._reader = None
        self._reader_stop = threading.Event()
        self._dry_run = self._settings["dry_run"]
        self._live_selected = False
        self._barrier_ms = 0
        self._last_output = [0.] * 6
        self._dry_run_commands = 0
        self._last = None
        self._applied = 0
        self._refused = 0
        self._posture_refused = 0
        self._stop_pending = False
        self._stop_error = None

    def get_tool(self):
        properties = {
            "dry_run": {"type": "boolean", "description": "空跑：检查、整形并计数，不切换厂家模式或发送速度。选择 No 后，启动或恢复才进入实机控制；运行中切换会先暂停。"},
            "rotate_only": {"type": "boolean", "description": "只转不走：平移清零，保留转向。"},
            "speed_preset": {"type": "string", "enum": list(SPEED_PRESETS),
                             "description": "山猫前后速度上限：slow=0.30、normal=0.60、fast=1.00 m/s，低于 SDK 1.67 m/s 上限；非实测最低速度，不放大指令，不改变转向上限。修改后重启 navi 读取新上限。"},
            "min_vx": {"type": "number", "minimum": 0, "maximum": SPEED_PRESETS[self._settings["speed_preset"]],
                       "description": "实测最小稳定前后速度，仅向规划器声明，不抬高执行速度；0 表示不声明。"},
            "min_wz": {"type": "number", "minimum": 0, "maximum": WZ_LIMIT,
                       "description": "最小稳定转向角速度（rad/s），左右共用。0 表示不声明；取值须小于或等于 wz_limit。修改后重启 Navi 读取规划下限。"},
            "linear_acceleration": {"type": "number", "exclusiveMinimum": 0,
                                    "description": "平移标称加速度（m/s²），按10Hz换算每帧步长；零速度立即停车。"},
            "angular_acceleration": {"type": "number", "exclusiveMinimum": 0,
                                     "description": "转向标称加速度（rad/s²），按10Hz换算每帧步长。"},
            "wz_limit": {"type": "number", "exclusiveMinimum": 0, "maximum": WZ_LIMIT,
                         "description": "转向速度上限（rad/s）；同步用于规划器声明和执行限幅，修改后重启 navi 读取新上限。"},
        }
        return {"name": self.PREFIX, "type": "actuator", "multiInstance": False,
                "description": "山猫 S10 Pro 连续速度控制：速度档位、空跑及执行限制，默认空跑。",
                "inputSchema": {"type": "object", "properties": {
                    "action": {"type": "string", "enum": ["start", "stop", "pause", "resume", "info", "config"]},
                    "input_topic": {"type": "string"}, "confirm": {"type": "boolean",
                        "description": "启动或配置时可显式确认实机控制。空跑选 No 后，恢复使用已选模式。显式 false 会拒绝实机请求。"},
                    **copy.deepcopy(properties)}, "required": ["action"], "x-is-dangerous": True,
                    "x-action-params": {"start": {"params": ["input_topic", *properties, "confirm"]}, "stop": {"params": []},
                        "pause": {"params": []}, "resume": {"params": [], "description": "继续执行"}, "info": {"params": []},
                        "config": {"params": [*properties, "confirm"]}}, "x-resource": "base",
                    "x-hooks": {"on_interrupt_motion": {"action": "pause"},
                                "on_interrupt_all": {"action": "pause"}}},
                "configSchema": {"type": "object", "properties": {
                    key: {**prop, "default": self._dry_run if key == "dry_run" else self._settings[key],
                          "scope": "instance"} for key, prop in properties.items()}},
                "topic_in": [{"format": "control/velocity", "desc": "motus.control/1 twist [vx,vy,vz,wx,wy,wz]"}]}

    def start(self):
        pass

    def stop(self):
        self.dispatch("stop", {})

    def _refresh_motion_permission(self):
        value = os.environ.get("S10_MOTION_ENABLED", "0")
        self._motion_enabled = value == "1"
        return self._motion_enabled, value in {"0", "1"}

    def dispatch(self, action, args):
        if action in ("start", "resume"):
            result = self._start(args) if action == "start" else self._halt(False, args)
            if result["state"] in {"ready", "running"} and self._wait_id:
                self.check_navigation_ready(baseline_only=True)
                result["message"] = self._wait_message
            return result
        if action in ("stop", "pause", "config"):
            with self.chassis_lifecycle:
                if action == "config":
                    result = self._configure(args)
                    if result.get("ok"):
                        self._cancel_activation()
                    return result
                self._cancel_activation()
                return self._stop() if action == "stop" else self._halt(True)
        if action == "info":
            with self._lock:
                pending = self._unrestored()
                state = "paused" if self._paused else "running" if self._running else "idle"
                if self._activation is not None:
                    state = "preparing"
                return {"state": "recovery_required" if pending else state,
                        **({"message": self._wait_message} if self._wait_id and not self._paused else {}),
                        "motion_enabled": self._refresh_motion_permission()[0], "input": self._topic,
                        **self._settings, "dry_run": self._dry_run,
                        "vx_limit": self._descriptor_raw["limits"]["upper"][0],
                        "applied": self._applied, "refused": self._refused,
                        "dry_run_commands": self._dry_run_commands, "last_command": copy.deepcopy(self._last),
                        "stop_pending": self._stop_pending, "stop_error": self._stop_error,
                        "restore_pending": pending,
                        "control_interface": copy.deepcopy(self._descriptor_raw)}
        return None

    def _configure(self, args):
        try:
            nested = args.get("config", {})
            if not isinstance(nested, dict):
                raise ValueError("config must be an object")
            changes = {**nested, **{k: v for k, v in args.items()
                       if k not in {"config", "confirm", "instance_id", "_tool_name"}}}
            with self._lock:
                candidate = _validated_settings({**self._settings, "dry_run": self._dry_run, **changes})
                if not candidate["dry_run"]:
                    enabled, valid = self._refresh_motion_permission()
                    if not valid or not enabled:
                        return {"ok": False, "code": "INVALID_MOTION_PERMISSION" if not valid else "MOTION_DISABLED",
                                "message": "S10_MOTION_ENABLED must be 1 for real chassis control"}
                    if (("confirm" in args and args["confirm"] is not True)
                            or not (args.get("confirm") is True or changes.get("dry_run") is False
                                    or self._live_selected)):
                        return {"ok": False, "code": "CONFIRM_REQUIRED", "message": "real chassis control was not confirmed"}
                if candidate == {**self._settings, "dry_run": self._dry_run}:
                    self._live_selected = not candidate["dry_run"]
                    return {"ok": True, **candidate}
                raw = build_descriptor(settings=candidate)
                parsed = parse_descriptor(raw)
                if self._running or self._stop_pending:
                    if not self._hold():
                        self._paused = True
                        raise RuntimeError("native stop unconfirmed; settings remain unchanged")
                    if self._running and self._dry_run and not candidate["dry_run"]:
                        # Saving settings must not activate an existing stream.
                        # Only a subsequent start/resume enters native mode.
                        self._paused = True
                self._settings, self._dry_run = candidate, candidate["dry_run"]
                self._live_selected = not self._dry_run
                if self._dry_run:
                    self._wait_id = None
                self._descriptor_raw, self._descriptor = raw, parsed
                if self._running:
                    # Settings keep the twist layout fixed. The confirmed hold
                    # rebased velocity; retain admission and watchdog history.
                    self._sink.descriptor = parsed
                self._barrier_ms = int(time.time() * 1000)
                return {"ok": True, **candidate,
                        "state": "paused" if self._paused else "running" if self._running else "idle"}
        except (ValueError, TypeError, RuntimeError, OSError) as exc:
            return {"ok": False, "code": "INVALID_ARGUMENT", "message": str(exc)}

    def _other_chassis_owner(self):
        if self.motion is not None and self.motion.is_moving():
            return "loco 正在控制底盘，请先停止"
        if self.navigation is not None and self.navigation.is_moving():
            return "navigation 正在控制底盘，请先停止"
        return None

    def _send_setting(self, field, value):
        result = self._chassis.send(field, value)
        if isinstance(result, dict) and (result.get("ErrorCode", 0) not in (0, "0")
                                         or result.get("state") == "disabled"):
            raise RuntimeError(f"S10 {field} rejected: {result}")

    def _begin_preparation(self):
        previous = {field: self._chassis.reported(field) for field in NAVIGATION}
        required = {}
        for field, value in NAVIGATION.items():
            old, stamp = previous[field]
            now = time.monotonic()
            required[field] = (now, field == "Gait" or stamp is not None)
            # Remember the pre-transition state before either write can change it.
            # A lost write acknowledgement may still have changed the controller.
            self._preparing[field] = old if stamp is not None and 0 <= now - stamp <= 1 else None
            self._send_setting(field, value)
        return required

    def _missing_feedback(self, required):
        missing = []
        for field, (since, mandatory) in required.items():
            value, stamp = self._chassis.reported(field)
            if stamp is None and not mandatory:
                continue
            required[field] = (since, True)
            if (value != NAVIGATION[field] or stamp is None
                    or stamp < since or time.monotonic() - stamp > 1):
                missing.append(field)
        return missing

    def _unrestored(self):
        with self._lock:
            for field, (old, since) in tuple(self._restore_pending.items()):
                value, stamp = self._chassis.reported(field)
                if old is not None and value == old and stamp is not None and stamp >= since:
                    del self._restore_pending[field]
            return list(self._restore_pending)

    def _cancel_activation(self):
        with self._lock:
            self._activation = None
            if not self._preparing:
                return
            self._hold()
            # Unavailable prior values cannot be guessed. Keep ownership visible
            # until feedback confirms restoration or a new preparation succeeds.
            for field, old in reversed(self._preparing.items()):
                if field in self._restore_pending:
                    old = self._restore_pending[field][0]
                self._restore_pending[field] = (old, time.monotonic())
                supported = GAITS.values() if field == "Gait" else MODES.values()
                if old in supported:
                    try:
                        self._send_setting(field, old)
                    except Exception:
                        pass  # Only subsequent device feedback can release the gate.
            self._preparing.clear()

    def _new_sink(self):
        self._sink = ControlSink(self._descriptor, self._apply, on_watchdog=self._hold,
                                 on_abort=self._hold, hold_on_command_expiry=True)
        self._last_output = [0.] * 6
        self._sink.rebase(self._last_output)

    @staticmethod
    def _call_navi(action):
        # ActuCore's local MCP service owns the goal. Velocity packets do not
        # carry the action id, so their timestamps cannot identify a new goal.
        conn = http.client.HTTPConnection("127.0.0.1", 15730, timeout=.75)
        try:
            body = {"jsonrpc": "2.0", "id": 1, "method": "tools/call",
                    "params": {"name": "navi", "arguments": {"action": action}}}
            conn.request("POST", "/mcp", json.dumps(body), {"Content-Type": "application/json"})
            response = conn.getresponse()
            if response.status == 200:
                content = json.load(response)["result"]["content"]
                result = json.loads(content[0]["text"])
                if isinstance(result, dict):
                    return result
        except (OSError, http.client.HTTPException, ValueError, TypeError, KeyError, IndexError):
            pass
        finally:
            conn.close()
        return {}

    def _standing(self):
        check = getattr(self.motion, "standing_problem", None)
        return check is not None and not check()

    def _wait_for_goal(self):
        self._wait_id = object()
        self._goal_clear = False
        self._wait_message = self._navigation_blocked() or "已站立，正在确认 Navi 任务"

    def _navigation_blocked(self):
        return self._other_chassis_owner() if self._standing() else "已连接，等待起身"

    def check_navigation_ready(self, *, baseline_only=False):
        with self._goal_check:
            with self.chassis_lifecycle, self._lock:
                waiting = self._wait_id
                if not waiting or self._paused or not self._running or self._activation or self._stop_pending:
                    return
                blocked = self._navigation_blocked()
                if blocked:
                    self._goal_clear = False
                    self._wait_message = blocked
                    return
                if baseline_only and self._goal_clear:
                    return
            info = self._call_navi("info")
            with self.chassis_lifecycle, self._lock:
                if self._wait_id is not waiting or self._paused or not self._running:
                    return
                blocked = self._navigation_blocked()
                if blocked:
                    self._goal_clear = False
                    self._wait_message = blocked
                    return
                if (info.get("topic") != self._topic or not isinstance(info.get("target"), str)
                        or info.get("state") not in {"idle", "running", "paused"}):
                    self._goal_clear = False
                    self._wait_message = "已站立，等待确认已连接的 Navi"
                    return
                self._navi_input = True
                if not self._goal_clear:
                    if info["target"] and self._call_navi("stop_navigation").get("state") != "running":
                        self._wait_message = "已站立，等待清除旧导航"
                        return
                    self._goal_clear = True
                    self._wait_message = "已站立，等待新导航"
                    return
                if baseline_only or not info["target"] or info["state"] != "running":
                    return
                self._wait_message = "正在准备导航模式和步态"
                token = self._activation = object()
        result = self._activate(token, None, True)
        if result["state"] == "error":
            with self._lock:
                if self._wait_id is waiting:
                    self._goal_clear = False
                    self._wait_message = result["message"]
                    self._refused += 1
                    self._last = {"verdict": "REFUSED", "reason": result["message"]}

    def _start(self, args):
        with self.chassis_lifecycle:
            if self._running or self._activation is not None:
                return {"state": "error", "message": "loco_servo 已在运行或正在启动"}
            if self._subscriber is not None:
                stopped = self._stop()
                if stopped["state"] == "error":
                    return stopped
            topic = str(args.get("input_topic") or "").strip()
            if not topic: return {"state": "error", "message": "缺少 input_topic，请连接 control/velocity 输出"}
            if self.ros2 is None:
                return {"state": "error", "message": "没有 ROS runtime，无法接入 control/velocity"}
            owner = self._other_chassis_owner()
            if owner:
                return {"state": "error", "message": owner}
            config = self._configure({k: v for k, v in args.items() if k not in {"input_topic", "input_topics"}})
            if not config.get("ok"):
                return {**config, "state": "error"}
            token = self._activation = object()
            self._navi_input = topic == self.NAVI_TOPIC
            has_posture = callable(getattr(self.motion, "standing_problem", None))
            if not self._navi_input and not self._dry_run and has_posture:
                self._navi_input = self._call_navi("info").get("topic") == topic
            self._wait_id = None
            if not self._dry_run and (self._navi_input or has_posture and not self._standing()):
                self._wait_for_goal()
            live = not self._dry_run and not self._wait_id
        return self._activate(token, topic, live)

    def _activate(self, token, topic, live):
        # Prepare slow local DDS and transport dependencies outside the chassis
        # lock. A stop or explicit command invalidates this activation meanwhile.
        subscriber = stream = None
        stage = "启动 control/velocity 订阅失败"
        try:
            if topic:
                profile = os.environ.get("S10_CORE_FASTDDS_PROFILE", "/tmp/s10-pro-core-fastdds.xml")
                subscriber = CoreSubscriber(profile, topic)
            if live and self._activation is token:
                stage = "启动导航模式失败" if topic else "恢复导航模式失败"
                ensure_plaintext = getattr(self.native, "ensure_plaintext_transport", None)
                if ensure_plaintext is not None:
                    ensure_plaintext()
            with self.chassis_lifecycle, self._lock:
                if self._activation is not token:
                    raise RuntimeError("控制请求已被后续操作取消")
                stream = subscriber if topic else self._subscriber
                if (stream is None or not stream._process.is_alive()
                        or (not topic and (not self._running or self._sink is None))):
                    raise RuntimeError("control/velocity 订阅已退出，请重新启动")
                if topic:
                    stage = "启动 control/velocity 订阅失败"
                    self._subscriber, subscriber = subscriber, None
                    self._reader_stop.clear()
                    self._reader = threading.Thread(target=self._read_loop, daemon=True,
                                                    name="s10-loco-servo-reader")
                    self._reader.start()
                    self._new_sink()
                if live and not self._refresh_motion_permission()[0]:
                    raise RuntimeError("S10_MOTION_ENABLED must be 1")
                stage = "启动导航模式失败" if topic else "恢复导航模式失败"
                if live and self._wait_id and self._navigation_blocked():
                    raise RuntimeError("请先起身并释放底盘")
                required = self._begin_preparation() if live else {}
            deadline = time.monotonic() + self.PREPARE_TIMEOUT
            while True:
                with self.chassis_lifecycle, self._lock:
                    if self._activation is not token:
                        raise RuntimeError("控制请求已被后续操作取消")
                    if not stream._process.is_alive():
                        raise RuntimeError("control/velocity 订阅已退出，请重新启动")
                    if live and not self._refresh_motion_permission()[0]:
                        raise RuntimeError("S10_MOTION_ENABLED must be 1")
                    if live and self._wait_id and self._navigation_blocked():
                        raise RuntimeError("站姿反馈或底盘控制权已变化")
                    missing = self._missing_feedback(required)
                    if not missing:
                        if live:
                            self._wait_id = None
                            self._preparing.clear()
                            self._restore_pending.clear()
                        self._barrier_ms = int(time.time() * 1000)
                        self._running, self._paused = True, False
                        if topic:
                            self._topic = topic
                            return {"state": "ready", "input": topic, "control_interface": self._descriptor_raw}
                        return {"state": "running", "input": self._topic}
                    if time.monotonic() >= deadline:
                        raise RuntimeError(f"timed out waiting for new S10 feedback: {', '.join(missing)}")
                time.sleep(.05)
        except Exception as exc:
            with self.chassis_lifecycle:
                if self._activation is token:
                    self._cancel_activation()
                if topic and stream is not None and self._subscriber is stream and not self._running:
                    self._stop()
                return {"state": "error", "message": f"{stage}: {exc}", "restore_pending": self._unrestored()}
        finally:
            if subscriber is not None:
                subscriber.stop()
            with self.chassis_lifecycle:
                if self._activation is token:
                    self._activation = None

    def _stop(self):
        with self._lock:
            if (self._running or self._stop_pending) and not self._hold():
                self._paused = True
                return {"state": "error", "message": "native stop unconfirmed; stream remains paused"}
            self._running = self._paused = False
            self._wait_id = None
            subscriber, self._subscriber = self._subscriber, None
            reader, self._reader = self._reader, None
            self._reader_stop.set()
            self._sink = None; self._topic = ""
        if subscriber: subscriber.stop()
        if reader and reader.is_alive() and reader is not threading.current_thread(): reader.join(timeout=1)
        pending = self._unrestored()
        return {"state": "recovery_required", "restore_pending": pending} if pending else {"state": "idle"}

    def _halt(self, paused, args=None):
        with self.chassis_lifecycle, self._lock:
            if not self._running:
                pending = self._unrestored()
                return {"state": "recovery_required", "restore_pending": pending} if pending else {"state": "idle"}
            if not paused:
                if self._activation is not None:
                    return {"state": "error", "message": "loco_servo 正在启动或恢复"}
                owner = self._other_chassis_owner()
                if owner:
                    return {"state": "error", "message": owner}
            if not paused and not self._dry_run:
                # Canvas can attach the input topic and hidden fields to resume.
                # Revalidate the selected mode, honoring a legacy explicit confirmation.
                confirmation = {"confirm": args["confirm"]} if args and "confirm" in args else {}
                config = self._configure(confirmation)
                if not config.get("ok"):
                    self._paused = True
                    self._hold()
                    return {**config, "state": "error"}
            if not self._hold():
                self._paused = True
                return {"state": "error", "message": "native stop unconfirmed; stream remains paused"}
            if self._navi_input and not self._dry_run and (paused or self._paused or self._wait_id):
                self._paused = paused
                self._wait_for_goal()
                return {"state": "paused" if paused else "running", "input": self._topic,
                        "message": "已暂停" if paused else self._wait_message}
            if not paused and not self._dry_run and (self._paused or self._wait_id):
                if self._wait_id and not self._standing():
                    return {"state": "error", "message": "请先起身"}
                token = self._activation = object()
            else:
                self._paused = bool(paused)
                self._barrier_ms = int(time.time() * 1000)
                return {"state": "paused" if paused else "running", "input": self._topic}
        return self._activate(token, None, True)

    def pause_for_explicit_command(self, _reason=""):
        with self.chassis_lifecycle, self._lock:
            self._cancel_activation()
            if self._unrestored():
                return {"state": "error", "code": "RESTORE_UNCONFIRMED",
                        "message": "S10 mode/gait restoration unconfirmed; retry live servo preparation"}
            if self._stop_pending or (self._running and not self._paused):
                was_paused = self._paused
                self._paused = True
                self._barrier_ms = int(time.time() * 1000)
                if not self._hold():
                    return {"state": "error", "code": "STOP_UNCONFIRMED",
                            "message": "native stop unconfirmed; servo retains control"}
                if (self._navi_input or self._wait_id) and not self._dry_run:
                    self._wait_for_goal()
                    self._paused = was_paused
        return None

    def attach_navigation(self, plugin):
        self.navigation = plugin

    def _on_message(self, message):
        with self._lock:
            if self._running and not self._paused and self._sink:
                try: self._submit(json.loads(message.data))
                except (TypeError, ValueError): self._refused += 1

    def _submit(self, command):
        if self._wait_id:
            return
        if not self._dry_run and isinstance(command, dict):
            from_navi = command.get("source") == "mcp__actucore__navi"
            if from_navi and not self._navi_input:
                # A custom topic may have started before ActuCore was available.
                if self._hold():
                    self._navi_input = True
                    self._wait_for_goal()
                return
            if self._navi_input and not from_navi:
                self._refused += 1
                return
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
            sink.rebase(self._last_output)
        self._last = {"verdict": outcome.verdict.name if self._refused == refused else "REFUSED",
                      "reason": outcome.reason, "output": list(self._last_output),
                      "dry_run": self._dry_run}

    def _read_loop(self):
        # The starter installs the sink before releasing its local setup lock.
        with self._lock:
            if not self._running and not self._stop_pending and self._activation is None:
                return
        next_check = 0.
        while not self._reader_stop.wait(0.05):
            if self._reader is not threading.current_thread():
                return
            if self._stop_pending:
                self._tick()
                continue
            if not self._running:
                if self._activation is not None:
                    continue
                return
            subscriber = self._subscriber
            if subscriber is None:
                return
            if not subscriber._process.is_alive():
                with self._lock:
                    if self._subscriber is subscriber:
                        self._refused += 1
                        self._disarm()
                continue
            payload = subscriber.latest()
            if payload is not None:
                with self._lock:
                    if self._subscriber is subscriber and self._running and not self._paused and self._sink:
                        try: self._submit(json.loads(payload))
                        except (TypeError, ValueError): self._refused += 1
                        except Exception as exc:
                            # Keep the stop retry loop alive after a native send
                            # fault has already disarmed command admission.
                            self._last = {"verdict": "ERROR", "reason": str(exc)}
            self._tick()
            if self._wait_id and not self._paused and (
                    time.monotonic() >= next_check or self._goal_clear and payload is not None):
                self.check_navigation_ready(baseline_only=payload is None)
                next_check = time.monotonic() + .25

    def _tick(self):
        with self._lock:
            if self._stop_pending:
                if self._hold() and not self._running:
                    self._reader_stop.set()
            elif self._running and not self._paused and not self._wait_id and self._sink:
                self._sink.tick()

    def _apply(self, values, _gripper=None):
        # Keep signed zeros identical in native commands and status reports.
        values = [0.0 if value == 0 else value for value in values]
        if self._settings["rotate_only"]:
            values[0] = values[1] = 0.
        values[5] = max(-self._settings["wz_limit"], min(self._settings["wz_limit"], values[5]))
        standing_problem = getattr(self.motion, "standing_problem", None)
        if standing_problem is not None:
            problem = standing_problem()
            if problem:
                self._refused += 1
                self._posture_refused += 1
                if self._posture_refused == 1 or self._posture_refused % 100 == 0:
                    print(f"[loco_servo] 拒绝速度命令（第 {self._posture_refused} 条）：{problem}",
                          flush=True)
                if self._hold() and self._navi_input and not self._dry_run:
                    self._wait_for_goal()
                return
        self._posture_refused = 0
        if self._dry_run:
            self._last_output = values
            self._applied += 1
            self._dry_run_commands += 1
            return
        enabled, valid = self._refresh_motion_permission()
        if not valid or not enabled:
            self._refused += 1
            self._disarm()
            return
        try:
            ret = self.native.send(0x00100001, 0x00110002,
                                   {"X": float(values[0]), "Y": float(values[1]), "Z": 0.0,
                                    "Roll": 0.0, "Pitch": 0.0, "Yaw": float(values[5])})
            if isinstance(ret, dict) and ret.get("ErrorCode", 0) not in (0, "0"):
                raise RuntimeError(f"native velocity command rejected: {ret.get('ErrorCode')}")
            self._last_output = values
            self._applied += 1
        except Exception:
            self._refused += 1
            # A failed send cannot satisfy ControlSink's watchdog. Hold the
            # chassis and disarm the stream before another non-zero command.
            self._disarm()
            raise

    def _disarm(self):
        with self._lock:
            if not self._paused or self._stop_pending:
                self._hold()
            self._running, self._paused = False, True
            self._sink = None
            if not self._stop_pending:
                self._reader_stop.set()

    def _hold(self, *_args):
        if self._wait_id and not self._stop_pending and not self._preparing:
            return True
        if self._paused and not self._stop_pending and self._other_chassis_owner():
            return True
        if not self._dry_run or self._stop_pending or self._preparing:
            try:
                result = self.native.send(0x00100001, 0x00110002,
                    {"X": 0.0, "Y": 0.0, "Z": 0.0, "Roll": 0.0, "Pitch": 0.0, "Yaw": 0.0})
                if isinstance(result, dict) and result.get("ErrorCode", 0) not in (0, "0"):
                    raise RuntimeError(f"native stop rejected: {result['ErrorCode']}")
            except Exception as exc:
                self._stop_pending, self._stop_error = True, str(exc)
                self._paused = True
                return False
        self._stop_pending, self._stop_error = False, None
        self._last_output = [0.] * 6
        if self._sink is not None:
            self._sink.rebase(self._last_output)
        return True
