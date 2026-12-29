"""Continuous ``motus.control/1`` velocity input for the S10 Pro."""

from __future__ import annotations

import copy
import json
import math
import os
import threading
import time

from chassis_settings import GAITS, MODES, NAVIGATION, S10ChassisSettings
from common.control import ControlSink, parse_descriptor
from domain_bridge import CoreSubscriber

AXES = ["vx", "vy", "vz", "wx", "wy", "wz"]
UNITS = {"linear": "m/s", "angular": "rad/s", "time": "s"}
# Core domain 42 runs on this host. Allow one millisecond for timestamp
# rounding, not a remote clock skew allowance.
FUTURE_TOLERANCE_MS = 1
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
    if not all(isinstance(key, str) for key in values):
        raise ValueError("loco_servo setting names must be strings")
    unknown = set(values) - set(DEFAULT_SETTINGS)
    if unknown:
        raise ValueError("unsupported loco_servo setting: " + ", ".join(sorted(unknown)))
    result = {**DEFAULT_SETTINGS, **values}
    for key in ("dry_run", "rotate_only"):
        if type(result[key]) is not bool:
            raise ValueError(f"{key} must be a boolean")
    if not isinstance(result["speed_preset"], str) or result["speed_preset"] not in SPEED_PRESETS:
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
        "joint_names": list(AXES), "units": dict(UNITS),
        "limits": {"lower": [-vx, 0, 0, 0, 0, -settings["wz_limit"]],
                   "upper": [vx, 0, 0, 0, 0, settings["wz_limit"]],
                   "min_magnitude": [min(vx, settings["min_vx"]), 0, 0, 0, 0, settings["min_wz"]],
                   "zero_immediate": True,
                   "max_delta_per_step": [linear_step, linear_step, 1e-6, 1e-6, 1e-6, angular_step]},
        "frame": "base_link",
        # Estimated walking half-width (0.20 m static URDF + 0.05 m gait margin)
        # and URDF collision half-length (0.6174 m wheel-to-wheel span -> 0.31 m).
        "footprint": {"half_width": 0.25, "half_length": 0.31, "source": "estimate"},
        "rate": {"max_hz": 20.0, "expected_hz": float(expected_hz), "watchdog_ms": 1000,
                 "max_command_ttl_ms": 1000, "max_obs_age_ms": 1000},
        "force_torque": None,
    }


class _RefusedVelocity(RuntimeError):
    """Abort submit before it can record an output that was never applied."""


class _ExpiredVelocity(_RefusedVelocity):
    """The command passed admission but expired before the write."""


class S10LocoServoPlugin:
    PREFIX = "loco_servo"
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
        self._awaiting_standup = False
        self._sink = None
        self._pending_frame = None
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
        self._armed_ns = 0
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
                    "input_topic": {"type": "string"},
                    "input_topics": {"type": "array", "items": {"type": "string"},
                                     "minItems": 1, "maxItems": 1},
                    "confirm": {"type": "boolean",
                        "description": "启动或配置时可显式确认实机控制。空跑选 No 后，恢复使用已选模式。显式 false 会拒绝实机请求。"},
                    **copy.deepcopy(properties)}, "required": ["action"], "x-is-dangerous": True,
                    # Agent Core expands this mapping into LLM functions. Live
                    # output and resumption must remain operator decisions.
                    "x-action-params": {"pause": {"params": []}, "info": {"params": []}},
                    "x-resource": "base",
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
        if action == "start":
            return self._start(args)
        if action == "resume":
            return self._halt(False, args)
        if action in ("stop", "pause", "config"):
            reader = None
            with self.chassis_lifecycle:
                if action == "config":
                    result = self._configure(args)
                    if result.get("ok"):
                        self._cancel_activation()
                    return result
                self._cancel_activation()
                if action == "stop":
                    result, reader = self._stop(join=False)
                else:
                    return self._halt(True)
            if reader and reader.is_alive() and reader is not threading.current_thread():
                reader.join(timeout=1)
            return result
        if action == "info":
            with self._lock:
                pending = self._unrestored()
                state = "paused" if self._paused else "running" if self._running else "idle"
                if self._activation is not None:
                    state = "preparing"
                return {"state": "recovery_required" if pending else state,
                        **({"message": "已连接，等待起身"} if self._awaiting_standup and not self._paused else {}),
                        "motion_enabled": self._refresh_motion_permission()[0], "input": self._topic,
                        "topic_in": self._topic_in() if self._running else [],
                        **self._settings, "dry_run": self._dry_run,
                        "vx_limit": self._descriptor_raw["limits"]["upper"][0],
                        "applied": self._applied, "refused": self._refused,
                        "dry_run_commands": self._dry_run_commands, "last_command": copy.deepcopy(self._last),
                        "stop_pending": self._stop_pending, "stop_error": self._stop_error,
                        "restore_pending": pending,
                        "control_interface": copy.deepcopy(self._descriptor_raw)}
        return None

    def _configure(self, args, *, stage_only=False):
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
                if not stage_only and candidate == {**self._settings, "dry_run": self._dry_run}:
                    self._live_selected = not candidate["dry_run"]
                    return {"ok": True, **candidate}
                raw = build_descriptor(settings=candidate)
                parsed = parse_descriptor(raw)
                if stage_only:
                    # A failed or cancelled start must not save its live
                    # selection or lend it to a concurrent partial config.
                    return {"ok": True, "selection": (candidate, raw, parsed)}
                if self._running or self._stop_pending:
                    if not self._hold():
                        self._paused = True
                        raise RuntimeError("native stop unconfirmed; settings remain unchanged")
                    if self._running and self._dry_run and not candidate["dry_run"]:
                        # Saving settings must not activate an existing stream.
                        # Only a subsequent start/resume enters native mode.
                        self._paused = True
                self._install_settings(candidate, raw, parsed)
                self._arm_stream()
                return {"ok": True, **candidate,
                        "state": "paused" if self._paused else "running" if self._running else "idle"}
        except (ValueError, TypeError, RuntimeError, OSError) as exc:
            return {"ok": False, "code": "INVALID_ARGUMENT", "message": str(exc)}

    def _install_settings(self, candidate, raw, parsed):
        if self._sink is not None:
            # Preserve arbitration, sequence history and the output baseline.
            self._sink.reconfigure(parsed)
        self._settings, self._dry_run = candidate, candidate["dry_run"]
        self._live_selected = not self._dry_run
        if self._dry_run:
            self._awaiting_standup = False
        self._descriptor_raw, self._descriptor = raw, parsed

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

    def _topic_in(self):
        return [{"topic": self._topic, "format": "control/velocity"}]

    @staticmethod
    def _monotonic_ms():
        return int(time.monotonic() * 1000)

    @staticmethod
    def _wall_ms():
        return int(time.time() * 1000)

    @property
    def _min_stamp_ms(self):
        return self._barrier_ms + 1

    def _arm_stream(self):
        # Keep the high-water mark across stop/start, which replaces the sink.
        # Commands are stamped in whole ms. The first eligible stamp is the
        # following millisecond, even when the wall clock moved backwards.
        self._barrier_ms = max(self._barrier_ms, self._wall_ms())
        if self._sink is not None:
            self._sink.rearm(min_stamp_ms=self._min_stamp_ms)
        # Independently reject payloads queued with a rounded-up timestamp.
        self._armed_ns = time.monotonic_ns()

    def _velocity_sink(self, *, apply, wall_clock, on_watchdog=None, old_frame_diagnostic=False):
        # Admission and pre-write checks share policy, never sequence history.
        return ControlSink(
            self._descriptor, apply, on_watchdog=on_watchdog, on_abort=on_watchdog,
            clock=lambda: self._monotonic_ms(), wall_clock=wall_clock,
            hold_on_command_expiry=True, require_live_lease=True, require_observation=True,
            reject_raw_bounds=True, future_tolerance_ms=FUTURE_TOLERANCE_MS,
            min_stamp_ms=None if old_frame_diagnostic else self._min_stamp_ms,
        )

    def _new_sink(self):
        self._last = None
        self._sink = self._velocity_sink(
            apply=self._apply, wall_clock=lambda: self._wall_ms(), on_watchdog=self._hold,
        )
        self._last_output = [0.] * 6
        self._sink.rebase(self._last_output)

    def _standing_problem(self):
        check = getattr(self.motion, "standing_problem", None)
        return check() if check is not None else None

    def _start(self, args):
        with self.chassis_lifecycle:
            if self._running or self._activation is not None:
                return {"state": "error", "message": "loco_servo 已在运行或正在启动"}
            if self._subscriber is not None or self._stop_pending:
                stopped = self._stop()
                if stopped["state"] == "error":
                    return stopped
            topics = args.get("input_topics", [])
            if not isinstance(topics, list) or len(topics) > 1:
                return {"state": "error", "message": "只能接一路 control/velocity 输入"}
            single = args.get("input_topic")
            if single is not None and not (isinstance(single, str) and not single.strip()):
                topics = [single, *topics]
            # Core starts with input_topic/input_topics. Metadata supplied
            # by a direct caller cannot substitute or contradict that wiring.
            if not topics:
                return {"state": "error", "message": "缺少 input_topic，请连接 control/velocity 输出"}
            for key in ("topic_in", "input_bindings"):
                if key in args:
                    bindings = args[key]
                    if (not isinstance(bindings, list) or len(bindings) != 1
                            or not isinstance(bindings[0], dict)
                            or bindings[0].get("format") != "control/velocity"):
                        return {"state": "error", "message": f"{key} 必须为一路 control/velocity 绑定"}
                    problem = self._contract_problem(bindings[0], binding=True)
                    if problem:
                        return {"state": "error", "message": f"{key}: {problem}"}
                    bound_topic = bindings[0].get("topic")
                    if not isinstance(bound_topic, str) or not bound_topic.strip():
                        return {"state": "error", "message": f"{key}[0].topic 缺失或无效，请提供非空话题名"}
                    topics = [*topics, bound_topic]
            if not all(isinstance(t, str) and t.strip() for t in topics):
                return {"state": "error", "message": "缺少 input_topic，请连接 control/velocity 输出"}
            topic = topics[0].strip()
            if any(t.strip() != topic for t in topics):
                return {"state": "error", "message": "输入话题与绑定不一致"}
            if self.ros2 is None:
                return {"state": "error", "message": "没有 ROS runtime，无法接入 control/velocity"}
            owner = self._other_chassis_owner()
            if owner:
                return {"state": "error", "message": owner}
            wiring = {"input_topic", "input_topics", "topic_in", "input_bindings"}
            config = self._configure({k: v for k, v in args.items() if k not in wiring}, stage_only=True)
            if not config.get("ok"):
                return {**config, "state": "error"}
            selection = config["selection"]
            live = not selection[0]["dry_run"]
            defer_prepare = live and bool(self._standing_problem())
            token = self._activation = object()
        return self._activate(token, topic, live, defer_prepare=defer_prepare, selection=selection)

    def _activate(self, token, topic, live, *, defer_prepare=False, selection=None):
        # Prepare slow local DDS and transport dependencies outside the chassis
        # lock. A stop or explicit command invalidates this activation meanwhile.
        subscriber = stream = None
        stage = "启动 control/velocity 订阅失败"
        try:
            if topic:
                profile = os.environ.get("S10_CORE_FASTDDS_PROFILE", "/tmp/s10-pro-core-fastdds.xml")
                subscriber = CoreSubscriber(profile, topic)
            if live and not defer_prepare and self._activation is token:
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
                    self._reader_stop = threading.Event()
                    self._reader = threading.Thread(target=self._read_loop, daemon=True,
                                                    name="s10-loco-servo-reader")
                    self._reader.start()
                    self._new_sink()
                if live and not self._refresh_motion_permission()[0]:
                    raise RuntimeError("S10_MOTION_ENABLED must be 1")
                if defer_prepare:
                    self._install_settings(*selection)
                    self._awaiting_standup = True
                    self._arm_stream()
                    self._running, self._paused = True, False
                    self._topic = topic
                    return {"state": "ready", "input": topic, "message": "已连接，等待起身",
                            "topic_in": self._topic_in(), "control_interface": copy.deepcopy(self._descriptor_raw)}
                stage = "启动导航模式失败" if topic else "恢复导航模式失败"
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
                    missing = self._missing_feedback(required)
                    if not missing:
                        if selection is not None:
                            self._install_settings(*selection)
                        if live:
                            self._preparing.clear()
                            self._restore_pending.clear()
                        self._awaiting_standup = False
                        self._arm_stream()
                        self._running, self._paused = True, False
                        if topic:
                            self._topic = topic
                            return {"state": "ready", "input": topic, "topic_in": self._topic_in(),
                                    "control_interface": copy.deepcopy(self._descriptor_raw)}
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

    def _stop(self, *, join=True):
        with self._lock:
            if (self._running or self._stop_pending) and not self._hold():
                self._paused = True
                result = {"state": "error", "message": "native stop unconfirmed; stream remains paused"}
                return result if join else (result, None)
            self._running = self._paused = False
            self._awaiting_standup = False
            subscriber, self._subscriber = self._subscriber, None
            reader, self._reader = self._reader, None
            self._reader_stop.set()
            self._sink = None; self._topic = ""
        if subscriber: subscriber.stop()
        if join and reader and reader.is_alive() and reader is not threading.current_thread():
            reader.join(timeout=1)
        pending = self._unrestored()
        result = {"state": "recovery_required", "restore_pending": pending} if pending else {"state": "idle"}
        return result if join else (result, reader)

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
            if not paused and not self._dry_run and self._paused:
                if self._standing_problem():
                    self._awaiting_standup = True
                    self._paused = False
                    self._arm_stream()
                    return {"state": "running", "input": self._topic, "message": "已连接，等待起身"}
                token = self._activation = object()
            else:
                self._paused = bool(paused)
                self._arm_stream()
                return {"state": "paused" if paused else "running", "input": self._topic}
        return self._activate(token, None, True)

    def pause_for_explicit_command(self, _reason=""):
        with self.chassis_lifecycle, self._lock:
            self._cancel_activation()
            if self._unrestored():
                return {"state": "error", "code": "RESTORE_UNCONFIRMED",
                        "message": "S10 mode/gait restoration unconfirmed; retry live servo preparation"}
            if self._stop_pending or (self._running and not self._paused):
                keep_waiting = self._awaiting_standup and not self._stop_pending and not self._dry_run
                self._paused = True
                self._arm_stream()
                if not self._hold():
                    return {"state": "error", "code": "STOP_UNCONFIRMED",
                            "message": "native stop unconfirmed; servo retains control"}
                if keep_waiting:
                    self._paused = False
        return None

    def attach_navigation(self, plugin):
        self.navigation = plugin

    def _receive(self, payload, received_ns):
        """Consume a single subscriber payload under the lifecycle state lock."""
        if not self._running or self._paused or not self._sink or self._awaiting_standup:
            return
        if received_ns <= self._armed_ns:
            self._last = {"verdict": "DROPPED", "reason": "queued before start/resume/config"}
            return
        try:
            command = json.loads(payload)
        except (TypeError, ValueError):
            self._refused += 1
            return
        self._admit(command)
        if isinstance(command, dict):
            # This is a stream, not an asynchronous ACP action. Correlate
            # each verdict with the producer's existing sequence identifier.
            if isinstance(command.get("source"), str):
                self._last["source"] = command["source"]
            if type(command.get("seq")) is int:
                self._last["seq"] = command["seq"]

    def _contract_problem(self, command, *, binding=False):
        interface = command.get("control_interface", {})
        if not isinstance(interface, dict):
            return "control_interface must be a descriptor"
        # Bindings and periodic descriptor echoes need the same checks as
        # packets, but only packets go through ControlSink.
        if interface.get("control_interface", "motus.control/1") != "motus.control/1":
            return "expected descriptor control_interface=motus.control/1"
        for fields in (command, interface) if binding else (interface,):
            for key, expected in (("mode", self._descriptor.mode), ("dof", self._descriptor.dof),
                                  ("schema", "motus.control/1")):
                if key in fields and fields[key] != expected:
                    return f"expected {key}={expected}"
        for fields in (command, interface):
            for key, expected in (("joint_names", AXES), ("frame", self._descriptor.frame),
                                  ("frame_id", self._descriptor.frame)):
                if key in fields and fields[key] != expected:
                    return f"expected {key}={expected}"
            # Navi can put a head on port 0 with the same source name as the
            # base. Check every explicit target, including descriptor echoes.
            groups = fields.get("groups", [])
            if not isinstance(groups, list) or not all(isinstance(g, dict) for g in groups):
                return "expected a list of control groups"
            for target in (fields, *groups):
                if target.get("format", "control/velocity") != "control/velocity":
                    return "expected format=control/velocity"
                if target.get("resource", "base") != "base":
                    return "expected resource=base"
            units = fields.get("units", UNITS)
            if (not isinstance(units, dict) or not units
                    or any(key not in UNITS or value != UNITS[key] for key, value in units.items())):
                return "expected SI twist units (m/s, rad/s, s)"
        # The declared port and frame are checked on both bindings and packets.
        # Direct ROS frames can omit both. Block the known Core head source as
        # an extra guard, never as proof that other senders are chassis inputs.
        source = command.get("source")
        if isinstance(source, str):
            if not source or source.strip() != source:
                return "expected a nonempty source without surrounding spaces"
            if source.endswith("_head"):
                return "head command cannot drive chassis"
        return ""

    def _admit(self, command):
        # The end-of-loop poll is too late: an arriving frame must not renew
        # an expired command before braking. A failed brake keeps the gate closed.
        self._sink.tick()
        if self._stop_pending or self._paused:
            self._refused += 1
            self._last = {"verdict": "REFUSED", "reason": self._stop_error or "paused"}
            return
        if isinstance(command, dict):
            problem = self._contract_problem(command)
            if problem:
                self._last = {"verdict": "REJECTED", "reason": problem}
                self._refused += 1
                return
            values = command.get("values")
            if self._settings["rotate_only"] and isinstance(values, list) and len(values) == 6:
                # vx is the only value hidden from the shared raw bounds check.
                limit = SPEED_PRESETS[self._settings["speed_preset"]]
                if type(values[0]) not in (int, float) or not -limit <= values[0] <= limit:
                    self._last = {"verdict": "REJECTED", "reason": f"vx outside ±{limit}"}
                    self._refused += 1
                    return
                command = {**command, "values": [0., *values[1:]]}
        sink = self._sink
        # ControlSink invokes _apply synchronously and only returns its expiry
        # after _apply. Capture the same clocks before admission, under _lock.
        self._pending_frame = (command, self._monotonic_ms(), self._wall_ms())
        try:
            outcome = sink.submit(command)
        except _RefusedVelocity as exc:
            self._refused += 1
            # Leave submit before rebasing on zero. A revoked permission has
            # already disarmed the sink and requested its own stop.
            stopped = self._sink is sink and self._hold()
            expired = isinstance(exc, _ExpiredVelocity)
            self._last = {"verdict": "DROPPED" if expired and stopped else "REFUSED",
                          "reason": str(exc), "output": list(self._last_output),
                          "dry_run": self._dry_run}
            return
        finally:
            self._pending_frame = None
        if self._sink is sink:
            sink.rebase(self._last_output)
        verdict = outcome.verdict.name
        reason = outcome.reason
        if verdict == "REJECTED":
            self._refused += 1
            # Count every rejection. Only translate the diagnostic after the
            # sink has made its decision, independent of its error wording.
            stamp = command.get("stamp_ms") if isinstance(command, dict) else None
            if type(stamp) in (int, float) and 0 <= stamp < self._min_stamp_ms:
                # The floor follows contract/TTL checks but precedes raw bounds.
                # Inspect the rejected frame at its own timestamp without a
                # session floor, callback, arbitration or second counter update.
                check = self._velocity_sink(apply=None, wall_clock=lambda: stamp,
                                            old_frame_diagnostic=True).validate(command)
                old = "command predates start/resume/config"
                if check is None or check.verdict.name == "DROPPED":
                    self._last = {"verdict": "DROPPED", "reason": old}
                    return
                reason = f"{check.reason}, {old}"
        self._last = {"verdict": verdict,
                      "reason": reason, "output": list(self._last_output),
                      "dry_run": self._dry_run}

    def _read_loop(self):
        # The starter installs the sink before releasing its local setup lock.
        with self._lock:
            if self._reader is not threading.current_thread():
                return
            subscriber, stopped = self._subscriber, self._reader_stop
            if not self._running and not self._stop_pending and self._activation is None:
                return
        next_prepare = 0.0
        while not stopped.wait(0.05):
            if self._stop_pending:
                with self._lock:
                    if stopped.is_set():
                        return
                    self._tick()
                continue
            if not self._running:
                if self._activation is not None:
                    continue
                return
            if self._awaiting_standup and not self._paused and time.monotonic() >= next_prepare:
                token = None
                with self.chassis_lifecycle, self._lock:
                    if stopped.is_set():
                        return
                    if (self._awaiting_standup and self._running and not self._paused
                            and self._activation is None and not self._dry_run
                            and not self._standing_problem() and not self._other_chassis_owner()):
                        token = self._activation = object()
                if token is not None:
                    result = self._activate(token, None, True)
                    if result["state"] == "error":
                        with self._lock:
                            if stopped.is_set():
                                return
                            self._last = {"verdict": "REFUSED", "reason": result["message"]}
                        next_prepare = time.monotonic() + 1.0
                else:
                    next_prepare = time.monotonic() + 0.25
            try:
                if not subscriber._process.is_alive():
                    raise RuntimeError("control/velocity 订阅已退出")
                read_started = time.monotonic_ns()
                payload = subscriber.latest()
            except Exception as exc:
                with self._lock:
                    if stopped.is_set():
                        return
                    self._refused += 1
                    self._last = {"verdict": "ERROR", "reason": str(exc)}
                    self._disarm()
                continue
            with self._lock:
                # stop() may detach us while latest() is in progress. Never
                # submit that old payload into a replacement subscription.
                if stopped.is_set():
                    return
                if payload is not None:
                    try:
                        self._receive(payload, getattr(subscriber, "received_ns", read_started))
                    except Exception as exc:
                        self._last = {"verdict": "ERROR", "reason": str(exc)}
                        if self._running:
                            self._disarm()
                self._tick()

    def _tick(self):
        with self._lock:
            if self._stop_pending:
                if self._hold() and not self._running:
                    self._reader_stop.set()
            elif self._running and not self._paused and not self._awaiting_standup and self._sink:
                self._sink.tick()

    def _velocity_guard(self):
        """Revalidate before writing without consuming another sequence or lease."""
        command, received, wall = self._pending_frame
        # The active sink records seq before entering apply, so validating on
        # that instance would reject this command as its own replay. This
        # read-only validator never submits, arbitrates or touches hardware.
        # Advance the entry wall time by monotonic elapsed time as a floor.
        # A backwards clock step or an allowed 1 ms lead cannot add lifetime.
        origin = max(wall, command["stamp_ms"], command.get("obs_stamp_ms") or 0)

        def effective_wall():
            return max(self._wall_ms(), origin + self._monotonic_ms() - received)

        verifier = self._velocity_sink(apply=None, wall_clock=effective_wall)

        def check():
            if (self._monotonic_ms() - received >= self._descriptor.watchdog_ms
                    or verifier.validate(command) is not None):
                raise _ExpiredVelocity("command or observation expired before S10 velocity write")
        return check

    def _apply(self, values, _gripper=None):
        # Keep signed zeros identical in native commands and status reports.
        values = [0.0 if value == 0 else value for value in values]
        if self._settings["rotate_only"]:
            values[0] = values[1] = 0.
        values[5] = max(-self._settings["wz_limit"], min(self._settings["wz_limit"], values[5]))
        moving = any(values)
        if moving and self._pending_frame is None:
            raise _RefusedVelocity("missing S10 velocity frame for deadline check")
        check = self._velocity_guard() if moving else None
        standing_problem = getattr(self.motion, "standing_problem", None)
        if standing_problem is not None:
            problem = standing_problem()
            if problem:
                self._posture_refused += 1
                if self._posture_refused == 1 or self._posture_refused % 100 == 0:
                    print(f"[loco_servo] 拒绝速度命令（第 {self._posture_refused} 条）：{problem}",
                          flush=True)
                raise _RefusedVelocity(str(problem))
        self._posture_refused = 0
        if check is not None:
            check()
        if self._dry_run:
            self._last_output = values
            self._applied += 1
            self._dry_run_commands += 1
            return
        enabled, valid = self._refresh_motion_permission()
        if not valid or not enabled:
            self._disarm()
            raise _RefusedVelocity("S10_MOTION_ENABLED must be 1")
        if check is not None:
            send_checked = getattr(self.native, "send_checked", None)
            if not callable(send_checked):
                raise _RefusedVelocity("non-zero S10 velocity requires send_checked")
        try:
            items = {"X": float(values[0]), "Y": float(values[1]), "Z": 0.0,
                     "Roll": 0.0, "Pitch": 0.0, "Yaw": float(values[5])}
            if check is not None:
                ret = send_checked(0x00100001, 0x00110002, items, before_send=check)
            else:
                ret = self.native.send(0x00100001, 0x00110002, items)
            if isinstance(ret, dict) and (ret.get("ErrorCode", 0) not in (0, "0")
                                          or ret.get("state") == "disabled"):
                raise RuntimeError(f"native velocity command rejected: {ret}")
            self._last_output = values
            self._applied += 1
        except _ExpiredVelocity:
            # Leave submit without recording a successful apply. The caller
            # sends zero after the native client's send lock is released.
            raise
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
        if self._awaiting_standup and not self._stop_pending and not self._preparing:
            return True
        if self._paused and not self._stop_pending and self._other_chassis_owner():
            return True
        if not self._dry_run or self._stop_pending or self._preparing:
            try:
                result = self.native.send(0x00100001, 0x00110002,
                    {"X": 0.0, "Y": 0.0, "Z": 0.0, "Roll": 0.0, "Pitch": 0.0, "Yaw": 0.0})
                if isinstance(result, dict) and (result.get("ErrorCode", 0) not in (0, "0")
                                                 or result.get("state") == "disabled"):
                    raise RuntimeError(f"native stop rejected: {result}")
            except Exception as exc:
                self._stop_pending, self._stop_error = True, str(exc)
                self._paused = True
                return False
        self._stop_pending, self._stop_error = False, None
        self._last_output = [0.] * 6
        if self._sink is not None:
            self._sink.rebase(self._last_output)
        return True
