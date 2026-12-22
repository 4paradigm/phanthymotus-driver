"""A3 continuous body-velocity stream: navi's motus.control/1 -> the loco publisher.

The card contract is tianyi2.0/loco_servo.py's (start/stop/pause/resume/info/
config, dry_run by default, shared ControlSink, interrupt hooks pause). The
backend is not: A3 has no vendor velocity action to lease. Every accepted
command is handed to LocoPlugin, whose 20 Hz publisher ramps toward it,
normalizes it against the firmware's directional limits and keeps reading
GetAction. A zero in the stream ramps to a stop; WATCHDOG_MS of silence does
the same.

One publisher, one owner. loco.move is refused while this card holds the
chassis; mc_mode posture changes and loco.stop pause this card first, and it
stays paused until an explicit resume or start.
"""

from __future__ import annotations

import copy
import json
import math
import threading
import time

from common.control import ControlSink, parse_descriptor

INPUT_TOPIC = "/actucore/navi/cmd"
WATCHDOG_MS = 500
MAX_OBS_AGE_MS = 600
FUTURE_TOLERANCE_MS = 100
MAX_APPLY_HZ = 20
GATE_RETRY_S = 0.5
SPEED_PRESETS = {"slow": 0.15, "normal": 0.30, "fast": 0.50}
TOGGLES = {"dry_run": True, "rotate_only": False}
CONFIG_KEYS = (*TOGGLES, "speed_preset", "min_vx", "min_wz",
               "linear_acceleration", "angular_acceleration", "wz_limit")
ZERO = [0.0] * 6
ZERO_AXES = {"forward": 0.0, "lateral": 0.0, "angular": 0.0}


class _MotionRefused(RuntimeError):
    pass


class _LatestControlInbox:
    """Short receiver lock, independent of the lock held during RPCs.

    Keep one latest motion and one priority zero command. The control worker
    consumes them; the bridge reader never waits for a motion gate.
    """

    def __init__(self):
        self._lock = threading.Lock()
        self._active = False
        self._generation = 0
        self._motion = self._zero = None
        self._received = self._coalesced = self._cleared = self._processed = 0

    def activate(self, generation, active):
        with self._lock:
            self._cleared += int(self._motion is not None) + int(self._zero is not None)
            self._motion = self._zero = None
            self._generation, self._active = generation, active

    def put(self, message, generation):
        try:
            payload = json.loads(message.data)
            values = payload.get("values") if isinstance(payload, dict) else None
            zero = (isinstance(values, list) and len(values) == 6 and
                    all(isinstance(v, (int, float)) and not isinstance(v, bool) and v == 0
                        for v in values))
        except (ValueError, TypeError, AttributeError):
            zero = False  # The consumer still validates/counts malformed input.
        with self._lock:
            if not self._active or generation is not None and generation != self._generation:
                return False
            self._received += 1
            entry = (message, self._generation, time.monotonic())
            if zero:
                self._coalesced += int(self._motion is not None) + int(self._zero is not None)
                self._motion, self._zero = None, entry
            else:
                self._coalesced += int(self._motion is not None)
                self._motion = entry
            return True

    def take(self, allow_motion=True):
        with self._lock:
            if not self._active:
                return None
            if self._zero is not None:
                entry, self._zero = self._zero, None
            elif allow_motion and self._motion is not None:
                entry, self._motion = self._motion, None
            else:
                return None
            self._processed += 1
            return entry

    def info(self):
        with self._lock:
            return {"active": self._active, "received": self._received,
                    "processed": self._processed, "coalesced": self._coalesced,
                    "cleared": self._cleared,
                    "pending": int(self._motion is not None) + int(self._zero is not None)}


def _positive(value, key):
    message = f"loco_servo.{key} must be a positive finite number"
    if isinstance(value, bool) or not isinstance(value, (int, float)):
        raise ValueError(message)
    try:
        valid = math.isfinite(value) and value > 0
    except OverflowError:
        valid = False
    if not valid:
        raise ValueError(message)
    return float(value)


def _validated_min(value, maximum, key):
    message = f"loco_servo.{key} must be finite and between 0 and {maximum:g}"
    if isinstance(value, bool) or not isinstance(value, (int, float)):
        raise ValueError(message)
    try:
        valid = math.isfinite(value) and 0 <= value <= maximum
    except OverflowError:
        valid = False
    if not valid:
        raise ValueError(message)
    return float(value)


def _validated_speed_preset(value):
    if not isinstance(value, str) or value not in SPEED_PRESETS:
        raise ValueError("loco_servo.speed_preset must be one of: " + ", ".join(SPEED_PRESETS))
    return value


def effective_limits(card, firmware, preset):
    """Card caps (and the speed preset) intersected with the firmware's limits.

    ``firmware`` is LocoPlugin._firmware_limits()'s answer: forward/lateral in
    m/s, angular in deg/s. None means the firmware has not been read (dry run
    without an MDU answer), and only the card caps apply.
    """
    if firmware is None:
        firmware = {axis: (-math.inf, math.inf) for axis in ("forward", "lateral", "angular")}

    def cut(axis, low, high):
        lo, hi = max(firmware[axis][0], low), min(firmware[axis][1], high)
        return (lo, hi) if lo <= hi else (0.0, 0.0)

    return {"vx": cut("forward", card["forward"][0], min(card["forward"][1], preset)),
            "vy": cut("lateral", *card["lateral"]),
            "wz": tuple(math.radians(value) for value in cut("angular", *card["angular"]))}


def build_descriptor(hz, limits, min_vx, min_wz, linear_acceleration, angular_acceleration,
                     footprint=None):
    descriptor = {
        "control_interface": "motus.control/1", "mode": "twist", "dof": 6,
        "joint_names": ["vx", "vy", "vz", "wx", "wy", "wz"],
        "frame": "base_link",
        "units": {"linear": "m/s", "angular": "rad/s", "time": "s"},
        "limits": {"lower": [limits["vx"][0], limits["vy"][0], 0, 0, 0, limits["wz"][0]],
                   "upper": [limits["vx"][1], limits["vy"][1], 0, 0, 0, limits["wz"][1]],
                   "min_magnitude": [min_vx, 0, 0, 0, 0, min_wz],
                   "min_magnitude_moving": [min_vx, 0, 0, 0, 0, 0],
                   # The middle axes are pinned at zero by their hard bounds; the
                   # descriptor still requires a positive step for every dimension.
                   "max_delta_per_step": [linear_acceleration / hz, linear_acceleration / hz,
                                          1e-6, 1e-6, 1e-6, angular_acceleration / hz],
                   "zero_immediate": True},
        "groups": [{"name": "base", "offset": 0, "count": 6, "unit": "m/s", "resource": "base"}],
        "rate": {"max_hz": MAX_APPLY_HZ, "expected_hz": hz, "watchdog_ms": WATCHDOG_MS,
                 "max_obs_age_ms": MAX_OBS_AGE_MS},
        "force_torque": None,
    }
    if isinstance(footprint, dict) and footprint:
        descriptor["footprint"] = copy.deepcopy(footprint)
    return descriptor


class LocoServoPlugin:
    def __init__(self, nodes, loco, config, gate):
        self._nodes = nodes
        self._loco = loco
        self._gate = gate
        self._lock = threading.RLock()
        self._stop_lock = threading.Lock()
        hz = _positive(config.get("expected_hz", 10.0), "expected_hz")
        if hz > MAX_APPLY_HZ:
            raise ValueError(f"loco_servo.expected_hz must be <= {MAX_APPLY_HZ}")
        self._hz = hz
        # The publisher ramps at LocoPlugin.ACCEL; the sink's per-command step
        # is the same acceleration, so the two limiters agree.
        self._accel = (_positive(config.get("linear_acceleration", loco.ACCEL["forward"]),
                                 "linear_acceleration"),
                       _positive(config.get("angular_acceleration", math.radians(loco.ACCEL["angular"])),
                                 "angular_acceleration"))
        self._card = dict(loco.CARD_LIMITS)
        self._preset = _validated_speed_preset(config.get("speed_preset", "normal"))
        self._firmware = None
        self._limits = effective_limits(self._card, None, SPEED_PRESETS[self._preset])
        self._min_vx = _validated_min(config.get("min_vx", 0.0), self._limits["vx"][1], "min_vx")
        self._min_wz = _validated_min(config.get("min_wz", 0.0), self._limits["wz"][1], "min_wz")
        self._footprint = config.get("footprint")
        self._descriptor = build_descriptor(self._hz, self._limits, self._min_vx, self._min_wz,
                                            *self._accel, footprint=self._footprint)
        self._parsed_descriptor = parse_descriptor(self._descriptor)
        self._card_max_wz = math.radians(self._card["angular"][1])
        self._wz_limit = _validated_min(config.get("wz_limit", self._card_max_wz),
                                        self._card_max_wz, "wz_limit")
        if not self._wz_limit:
            raise ValueError("loco_servo.wz_limit must be positive")
        self._settings = dict(TOGGLES)
        for key in TOGGLES:
            if key in config:
                if not isinstance(config[key], bool):
                    raise ValueError(f"loco_servo.{key} must be boolean")
                self._settings[key] = config[key]
        self._controller_thread = None
        self._controller_stop = threading.Event()
        self._controller_wake = threading.Event()
        self._controller_failed = False
        self._closing = False
        self._running = self._paused = False
        self._yielded = False
        self._pause_reason = None
        self._generation = 0
        self._owner = None           # LocoPlugin stream token for this run of the card
        self._stream_open = False    # the publisher is reserved right now (false while paused)
        self._input_topic = ""
        self._barrier_ms = 0
        self._gate_fresh = False     # the motion gate just passed for a publisher restart
        self._gate_retry_at = None
        self._gate_refusal = ""      # why the last publisher restart was refused
        self._last_output = list(ZERO)
        self._last_output_at = None
        self._last_valid_at = None
        self._command_requested_values = list(ZERO)
        self._last = None
        self._subscription = None
        self._sink = None
        self._counts = {key: 0 for key in
                        ("received", "accepted", "published", "dry_run_commands", "rejected",
                         "dropped", "holds", "publish_errors", "refused")}
        self._inbox = _LatestControlInbox()

    def get_tool(self):
        tool_def = {
            "name": "loco_servo", "type": "actuator", "multiInstance": False,
            "description": "A3 底盘连续速度控制：接收 navi 的速度流（vx/vy/wz），经 loco 的 20 Hz 通道驱动行走；默认空跑。",
            "inputSchema": {
                "type": "object", "required": ["action"],
                "properties": {
                    "action": {"type": "string", "enum":
                               ["start", "stop", "pause", "resume", "info", "config"]},
                    "input_topic": {"type": "string", "default": INPUT_TOPIC}}},
            "x-resource": ["base", "leg"], "x-is-dangerous": True,
            "x-hooks": {"on_interrupt_motion": {"action": "pause"},
                        "on_interrupt_all": {"action": "pause"}},
            "x-action-params": {
                "start": {"params": ["input_topic", *CONFIG_KEYS],
                          "description": "应用本次填写的配置后订阅速度话题；省略的配置保持当前值，准备接收新的导航指令"},
                "stop": {"params": [], "description": "停车并释放速度订阅"},
                "pause": {"params": [], "description": "停车，保持订阅"},
                "resume": {"params": [], "description": "恢复接收新的速度指令"},
                "info": {"params": [], "description": "查看状态、动作空间及执行诊断"},
                "config": {"params": list(CONFIG_KEYS),
                           "description": "更新空跑、执行限制及标称加速度；设置变化前先停车"}},
            "topic_in": [{"topic": INPUT_TOPIC, "format": "control/velocity",
                          "desc": "motus.control/1 twist [vx,vy,vz,wx,wy,wz]"}],
            "configSchema": {"type": "object", "properties": {
                "speed_preset": {"type": "string", "default": self._preset,
                                 "enum": list(SPEED_PRESETS),
                                 "description": "直行速度档位：slow=0.15、normal=0.30、fast=0.50 m/s。只改变前进速度上限（不超过固件限速），不放大转向；切档后需重启 navi 读取新上限。"},
                "linear_acceleration": {"type": "number", "default": self._accel[0],
                                        "exclusiveMinimum": 0,
                                        "description": f"直行标称加速度（m/s²），默认 {self._accel[0]:g}；按 expected_hz 换算为每帧速度步长，由共享 ControlSink 钳制。显式零速度立即停车。"},
                "angular_acceleration": {"type": "number", "default": self._accel[1],
                                         "exclusiveMinimum": 0,
                                         "description": f"转向标称加速度（rad/s²），默认 {self._accel[1]:.3f}；按 expected_hz 换算为每帧速度步长，由共享 ControlSink 钳制。显式零速度立即停车。"},
                "wz_limit": {"type": "number", "default": self._wz_limit, "exclusiveMinimum": 0,
                             "maximum": self._card_max_wz,
                             "description": f"转向限幅（rad/s），默认 {self._card_max_wz:.3f}（即 loco 的 45°/s，不额外限制）；超出的转向指令截到该值执行，不拒收。"},
                "min_vx": {"type": "number", "default": self._min_vx, "minimum": 0.0,
                           "maximum": self._limits["vx"][1],
                           "description": "实测最小稳定直行速度（m/s），仅向规划器声明，不在执行端强行抬高速度；0 不声明。修改后需重新启动 navi 读取。"},
                "min_wz": {"type": "number", "default": self._min_wz, "minimum": 0.0,
                           "maximum": self._card_max_wz,
                           "description": "实测原地转向死区下限（rad/s），仅向规划器声明（移动中转向死区保持 0）；0 不声明。修改后需重新启动 navi 读取。"},
                "dry_run": {"type": "boolean", "default": self._settings["dry_run"],
                            "description": "空跑：照常接收、检查、计数，但不向底盘发送速度。第一次上机先保持开启，检查它想发什么。"},
                "rotate_only": {"type": "boolean", "default": self._settings["rotate_only"],
                                "description": "只转不走：vx / vy 在到达底盘前被清零，保留 wz。"}}},
        }
        # Agent Core constructs action-specific functions from x-action-params;
        # configSchema alone does not advertise a dispatchable config action.
        # Copy the constraints/descriptions, but never copy form defaults into
        # the action schema: a stale default (notably dry_run=true) would
        # otherwise overwrite the value the user just saved in the gear.
        action_settings = copy.deepcopy(tool_def["configSchema"]["properties"])
        for field in action_settings.values():
            field.pop("default", None)
        tool_def["inputSchema"]["properties"].update(action_settings)
        return tool_def

    def start(self):
        """Bundle lazy-start hook, intentionally inert: no motion on startup."""

    def stop(self):
        return self._stop()

    def dispatch(self, action, args):
        if action == "stop":
            return self._stop()  # In particular, do not retain an outer RLock.
        with self._lock:
            if action == "info":
                return self._info()
            if action == "config":
                return self._configure(args)
            if action == "start":
                return self._start(args)
            if action in ("pause", "resume"):
                if not self._running:
                    return {"state": "idle"}
                if action == "resume":
                    if self._controller_failed or (
                            self._controller_thread is not None and not self._controller_thread.is_alive()):
                        return {"state": "error", "error": "control worker stopped; stop/start the card"}
                    problem = self._loco.walk_conflict()
                    if problem:
                        return {"state": "error", "error": problem}
                    if not self._settings["dry_run"]:
                        try:
                            self._activate_live()
                        except Exception as exc:
                            return {"state": "error", "state_detail": "paused", "error": str(exc)}
                    self._yielded = False
                    self._pause_reason = None
                self._inbox.activate(self._generation, False)
                self._paused = action == "pause"
                if action == "pause":
                    self._pause_reason = "paused_by_request"
                self._hold()
                if action == "pause":
                    # A paused card holds nothing: loco.move may take the chassis.
                    self._release_stream()
                self._barrier_ms = int(time.time() * 1000)
                self._inbox.activate(self._generation, not self._paused)
                self._controller_wake.set()
                return self._info()
        return None

    # -- lifecycle -------------------------------------------------------------

    def _start(self, args):
        if self._closing:
            return {"state": "error", "error": "previous control worker is stopping; retry stop before restart"}
        topic = args.get("input_topic")
        if not topic:
            topics = args.get("input_topics")
            topic = topics[0] if isinstance(topics, list) and topics else INPUT_TOPIC
        if not isinstance(topic, str) or not topic.strip().startswith("/"):
            return {"state": "error", "error": "input_topic must be an absolute ROS topic"}
        if self._running:
            if self._input_topic != topic.strip():
                return {"state": "error", "error": "stop before changing input_topic"}
            if any(key in args for key in CONFIG_KEYS):
                result = self._configure(args)
                if not result.get("ok"):
                    return result
            return self._info()
        problem = self._loco.walk_conflict()
        if problem:
            return {"state": "error", "error": problem}
        # Some canvas clients send configuration on start rather than in a
        # preceding config call. Honour explicit values (including false)
        # before the publisher is reserved or a subscription is opened.
        if any(key in args for key in CONFIG_KEYS):
            result = self._configure(args)
            if not result.get("ok"):
                return result
        self._generation += 1
        generation = self._generation
        self._owner = generation
        self._yielded = False
        self._pause_reason = None
        self._input_topic = topic.strip()
        self._barrier_ms = int(time.time() * 1000)
        self._sink = ControlSink(self._parsed_descriptor, self._apply,
                                 on_watchdog=self._hold, on_abort=self._hold)
        self._sink.rebase(ZERO)
        if not self._settings["dry_run"]:
            try:
                self._activate_live()
            except Exception as exc:
                self._sink = None
                return {"state": "error", "error": f"loco_servo start failed: {exc}"}
        # A dry run reads nothing from the robot: card start must stay free of
        # RPCs, and the firmware limits are read when the card goes live.
        try:
            self._open(self._input_topic, generation)
        except Exception as exc:
            self._release_stream()
            self._sink = None
            return {"state": "error", "error": f"loco_servo start failed: {exc}"}
        self._running = True
        self._paused = False
        self._inbox.activate(self._generation, True)
        try:
            self._start_controller(generation)
        except Exception as exc:
            self._running = False
            self._inbox.activate(self._generation, False)
            self._controller_thread = None
            self._close_subscription()
            self._release_stream()
            self._sink = None
            return {"state": "error", "error": f"control worker start failed: {exc}"}
        return self._info()

    def _stop(self):
        # Never join under _lock: the worker may already be waiting to acquire
        # it. _closing prevents start from replacing resources during the join.
        with self._stop_lock:
            with self._lock:
                self._inbox.activate(self._generation, False)
                self._paused = True
                self._hold()
                self._closing = True
                self._running = False
                self._generation += 1
                self._controller_stop.set()
                self._controller_wake.set()
                worker = self._controller_thread
            if worker is not None:
                if worker is threading.current_thread():
                    return {"state": "error", "error": "control worker cannot join itself; retry stop externally"}
                worker.join(timeout=1.0)
                if worker.is_alive():
                    return {"state": "error", "error": "control worker has not stopped; restart blocked"}
            with self._lock:
                self._controller_thread = None
                self._sink = None
                self._release_stream()
                self._owner = None
                self._close_subscription()
                self._yielded = False
                self._pause_reason = None
                self._paused = False
                self._closing = False
                return {"state": "idle"}

    def _start_controller(self, generation):
        stop, wake = threading.Event(), threading.Event()
        self._controller_failed = False
        self._controller_stop, self._controller_wake = stop, wake
        worker = threading.Thread(target=self._control_loop,
                                  args=(generation, stop, wake),
                                  name=f"a3-loco-servo-control-{generation}", daemon=True)
        self._controller_thread = worker
        worker.start()

    def _control_loop(self, generation, stop, wake):
        try:
            while not stop.is_set():
                # Clear before processing: an arrival during a blocked gate
                # call stays signalled and is consumed on the very next pass.
                wake.clear()
                with self._lock:
                    if not self._running or generation != self._generation:
                        return
                self._tick(generation)
                if stop.is_set():
                    return
                with self._lock:
                    delay = None if self._paused else 0.02
                    # A paused worker sleeps until resume or stop wakes it.
                    if not self._paused and self._inbox.info()["pending"]:
                        due_in = (self._last_output_at + 1 / MAX_APPLY_HZ - time.monotonic()
                                  if self._last_output_at is not None else 0)
                        delay = max(0, min(delay, due_in))
                wake.wait(delay)
        except Exception as exc:
            with self._lock:
                if generation == self._generation and self._running:
                    self._controller_failed = True
                    self._paused = True
                    self._pause_reason = f"control worker failed: {exc}"
                    self._inbox.activate(generation, False)
                    self._hold()
                    self._record("ERROR", f"control worker failed: {exc}")

    def _open(self, topic, generation):
        # Integer depth keeps rclpy's default profile (RELIABLE, VOLATILE),
        # which is what navi's publisher offers; the same subscription R1 and
        # Bumi use. The core facade routes it through the bridge process.
        self._subscription = self._nodes.core.create_subscription(
            self._nodes._String, topic, lambda message: self._on_message(message, generation), 1)

    def _close_subscription(self):
        subscription, self._subscription = self._subscription, None
        if subscription is not None:
            try:
                self._nodes.core.destroy_subscription(subscription)
            except Exception as exc:
                self._record("ERROR", f"subscription teardown failed: {exc}")

    def _on_message(self, message, generation):
        # No plugin lock here: waiting on it would block the bridge reader and
        # accumulate already-aging commands in its queue.
        if self._inbox.put(message, generation):
            self._controller_wake.set()

    # -- robot side ------------------------------------------------------------

    def _apply_limits(self, firmware):
        limits = effective_limits(self._card, firmware, SPEED_PRESETS[self._preset])
        if self._min_vx > limits["vx"][1]:
            raise RuntimeError(f"固件前进限速 {limits['vx'][1]:g} m/s 低于 min_vx={self._min_vx:g}")
        descriptor = build_descriptor(self._hz, limits, self._min_vx, self._min_wz,
                                      *self._accel, footprint=self._footprint)
        parsed = parse_descriptor(descriptor)
        if self._sink is not None:
            self._sink.reconfigure(parsed)
        self._firmware, self._limits = firmware, limits
        self._descriptor, self._parsed_descriptor = descriptor, parsed

    def _activate_live(self):
        """Firmware limits, MOTION gate and publisher ownership for real output."""
        try:
            firmware = self._loco._firmware_limits()
        except Exception as exc:
            raise RuntimeError(f"无法获取固件速度限制: {exc}") from exc
        rejected = self._gate()
        if rejected:
            raise RuntimeError(rejected.get("reason") or str(rejected))
        self._loco._require_velocity_subscriber()
        self._apply_limits(firmware)
        self._loco.open_velocity_stream(self._owner, firmware)
        self._stream_open = True

    def _release_stream(self):
        """Give the publisher back; a target still being followed ramps to zero."""
        self._stream_open = False
        if self._owner is not None:
            self._loco.close_velocity_stream(self._owner)

    # -- command path ----------------------------------------------------------

    def _tick(self, generation):
        with self._lock:
            if not self._running or generation != self._generation:
                return
            if self._paused:
                self._inbox.activate(self._generation, False)
                return
            # A burst after transport jitter is not proof that navi computed
            # commands above 20 Hz. Keep its latest motion until the next apply
            # slot rather than throwing it away. Zero commands never wait.
            motion_due = self._last_output_at is None or (
                time.monotonic() - self._last_output_at >= 1 / MAX_APPLY_HZ)
            pending = self._inbox.take(allow_motion=motion_due)
            if pending is not None:
                self._process_message(*pending)
                if self._paused:
                    self._inbox.activate(self._generation, False)
                    return
            if not self._settings["dry_run"] and self._stream_open:
                fault = self._loco.stream_fault()
                if fault:
                    # Something braked the publisher while it was following us
                    # (left MOTION, stale state, publish failure). A person decides.
                    self._paused = True
                    self._pause_reason = f"{fault['code']}: {fault['reason']}"
                    self._hold()
                    self._release_stream()  # A paused card holds nothing.
                    self._record("ERROR", self._pause_reason)
                    self._inbox.activate(self._generation, False)
                    return
            self._sink.tick()

    def _process_message(self, message, generation, received_mono):
        with self._lock:
            if not self._running or self._paused or generation != self._generation:
                return
            self._counts["received"] += 1
            try:
                command = json.loads(message.data)
                problem = self._validate(command)
                if problem:
                    self._counts["rejected"] += 1
                    self._record("REJECTED", problem)
                    return
                if command["stamp_ms"] <= self._barrier_ms:
                    self._counts["dropped"] += 1
                    self._record("DROPPED", "command predates start/resume/config")
                    return
                if not self._settings["dry_run"] and any(command["values"]) and not self._loco.stream_running():
                    # The publisher exits after its zero frames. Before it is
                    # restarted, read the motion state as loco.move does.
                    if self._restart_gate():
                        return
                self._command_requested_values = list(command["values"])
                outcome = self._sink.submit(command)
                if outcome.applied:
                    # rotate_only and the turn cap change what reached the
                    # chassis. The next shared clamp must start at that output.
                    self._sink.rebase(self._last_output)
                    self._counts["accepted"] += 1
                    self._last_valid_at = received_mono
                    self._record(outcome.verdict.name, outcome.reason,
                                 requested=list(command["values"]),
                                 output=list(self._last_output),
                                 dry_run=self._settings["dry_run"])
                else:
                    self._counts["dropped" if outcome.verdict.name == "DROPPED" else "rejected"] += 1
                    self._record(outcome.verdict.name, outcome.reason)
            except _MotionRefused as exc:
                self._counts["refused"] += 1
                self._record("REFUSED", str(exc))
            except (ValueError, TypeError, KeyError, OverflowError) as exc:
                self._counts["rejected"] += 1
                self._record("REJECTED", str(exc))
            except Exception as exc:
                self._counts["publish_errors"] += 1
                self._paused = True
                self._pause_reason = str(exc)
                self._hold()
                self._record("ERROR", str(exc))

    def _restart_gate(self):
        """Refuse the frame (and remember the refusal briefly) when the robot cannot walk yet."""
        now = time.monotonic()
        if self._gate_retry_at is not None and now < self._gate_retry_at:
            self._counts["refused"] += 1
            self._record("REFUSED", self._gate_refusal or "motion gate refused")
            return True
        rejected = self._gate()
        if rejected is None:
            try:
                self._loco._require_velocity_subscriber()
            except Exception as exc:
                rejected = {"reason": str(exc)}
        if rejected is not None:
            self._gate_retry_at = now + GATE_RETRY_S
            self._gate_refusal = rejected.get("reason") or str(rejected)
            self._counts["refused"] += 1
            self._record("REFUSED", self._gate_refusal)
            return True
        self._gate_retry_at = None
        self._gate_fresh = True
        return False

    def _validate(self, command):
        if not isinstance(command, dict):
            return "command must be an object"
        if command.get("frame", "base_link") not in ("base_link", "body"):
            return "only body/base_link velocity commands are supported"
        # The shared sink performs schema, shape, seq, TTL and source
        # arbitration. Guard NaN/Inf before its comparisons, and reject
        # unsupported axes even in rotate_only mode: silently accepting a
        # strafe is misleading.
        values = command.get("values")
        if not isinstance(values, list) or len(values) != 6:
            return "values must contain six numbers"
        limits = self._descriptor["limits"]
        for i, value in enumerate(values):
            if isinstance(value, bool) or not isinstance(value, (int, float)) or not math.isfinite(value):
                return "values must contain finite numbers"
            if not limits["lower"][i] <= value <= limits["upper"][i]:
                return f"axis {i} is unsupported or exceeds configured velocity limits"
        now = int(time.time() * 1000)
        for key in ("stamp_ms", "ttl_ms", "priority", "obs_stamp_ms"):
            value = command.get(key, 0)
            if isinstance(value, bool) or not isinstance(value, (int, float)) or not math.isfinite(value):
                return f"{key} must be finite"
        if command.get("stamp_ms", 0) > now + FUTURE_TOLERANCE_MS:
            return "command timestamp is in the future"
        if command.get("obs_stamp_ms", 0) > now + FUTURE_TOLERANCE_MS:
            return "observation timestamp is in the future"
        return ""

    def _motion_problem(self):
        fault = self._loco.stream_fault()
        if fault:
            return f"底盘速度流已中止（{fault['code']}: {fault['reason']}），请 resume 或重新 start"
        blocked = self._loco.walk_blocked()
        if blocked:
            return f"{blocked} 进行中，暂不接受速度指令"
        return ""

    def _apply(self, values, _gripper=None):
        # Run after sink freshness/shape/arbitration checks: invalid input
        # must neither move the chassis nor issue a stop against a live stream.
        requested = list(self._command_requested_values)
        if self._settings["rotate_only"]:
            requested[0] = requested[1] = 0.0
        if any(requested):
            problem = self._motion_problem()
            if problem:
                self._hold()
                raise _MotionRefused(problem)
        output = list(values)
        if self._settings["rotate_only"]:
            output[0] = output[1] = 0.0
        # Shape the turn of a non-zero command: navi's yaw request, capped.
        cap = min(self._wz_limit, self._limits["wz"][1])
        output[5] = max(-cap, min(cap, output[5]))
        if self._settings["dry_run"]:
            self._counts["dry_run_commands"] += 1
        elif self._stream_open:
            gated, self._gate_fresh = self._gate_fresh, False
            self._loco.submit_stream_velocity(
                self._owner, {"forward": output[0], "lateral": output[1],
                              "angular": math.degrees(output[5])}, gated=gated)
            self._counts["published"] += 1
        self._last_output = output
        self._last_output_at = time.monotonic()

    def _hold(self, *_args):
        """Zero the live stream; the publisher ramps to a stop and exits after its zero frames."""
        self._counts["holds"] += 1
        if not self._settings["dry_run"] and self._stream_open:
            try:
                self._loco.submit_stream_velocity(self._owner, ZERO_AXES)
            except Exception as exc:
                self._counts["publish_errors"] += 1
                self._record("ERROR", f"zero velocity publish failed: {exc}")
        self._last_output = list(ZERO)
        self._last_output_at = None
        self._last_valid_at = None
        if self._sink is not None:
            self._sink.rebase(self._last_output)

    def _record(self, verdict, reason="", **extra):
        self._last = {"verdict": verdict, "reason": reason, **extra}

    # -- configuration ---------------------------------------------------------

    def _configure(self, args):
        updates = {key: args[key] for key in TOGGLES if key in args}
        if any(not isinstance(value, bool) for value in updates.values()):
            return {"state": "error", "error": "configuration toggles must be boolean"}
        try:
            acceleration = (_positive(args.get("linear_acceleration", self._accel[0]),
                                      "linear_acceleration"),
                            _positive(args.get("angular_acceleration", self._accel[1]),
                                      "angular_acceleration"))
            preset = _validated_speed_preset(args.get("speed_preset", self._preset))
            limits = effective_limits(self._card, self._firmware, SPEED_PRESETS[preset])
            min_vx = _validated_min(args.get("min_vx", self._min_vx), limits["vx"][1], "min_vx")
            min_wz = _validated_min(args.get("min_wz", self._min_wz), limits["wz"][1], "min_wz")
            wz_limit = _validated_min(args.get("wz_limit", self._wz_limit), self._card_max_wz, "wz_limit")
            if not wz_limit:
                raise ValueError("loco_servo.wz_limit must be positive")
            descriptor = build_descriptor(self._hz, limits, min_vx, min_wz,
                                          *acceleration, footprint=self._footprint)
            parsed_descriptor = parse_descriptor(descriptor)
        except ValueError as exc:
            return {"state": "error", "error": str(exc)}
        # The turn cap only affects later commands: no stop required.
        self._wz_limit = wz_limit
        if (preset != self._preset or min_vx != self._min_vx or min_wz != self._min_wz or
                acceleration != self._accel or
                any(self._settings[key] != value for key, value in updates.items())):
            self._inbox.activate(self._generation, False)
            # Stop under the OLD mode, especially before enabling dry_run.
            if self._running:
                self._hold()
                was_live, now_live = not self._settings["dry_run"], not updates.get(
                    "dry_run", self._settings["dry_run"])
                if now_live and not was_live and not self._paused and not self._yielded:
                    # While paused the publisher stays free; resume acquires it.
                    try:
                        self._activate_live()
                    except Exception as exc:
                        self._inbox.activate(self._generation, self._running and not self._paused
                                             and not self._yielded)
                        return {"state": "error", "error": str(exc), "dry_run": self._settings["dry_run"]}
                elif was_live and not now_live:
                    self._release_stream()  # The publisher ramps to zero on its own.
            # Keep the existing sink and its source/sequence arbitration;
            # reconfigure only the declared limits and their shared clamp.
            if self._sink is not None:
                self._sink.reconfigure(parsed_descriptor)
            self._settings.update(updates)
            self._preset, self._accel = preset, acceleration
            self._min_vx, self._min_wz = min_vx, min_wz
            self._limits, self._descriptor = limits, descriptor
            self._parsed_descriptor = parsed_descriptor
            self._barrier_ms = int(time.time() * 1000)
            self._inbox.activate(self._generation,
                                 self._running and not self._paused and not self._yielded)
        return {"ok": True, **self._info()}

    # -- helpers for other cards ----------------------------------------------

    def reserves_chassis(self):
        """Local stream reservation; this does not assert publisher ownership."""
        with self._lock:
            return (self._running and not self._paused and not self._yielded
                    and not self._closing)

    def pause_for_explicit_command(self, reason=""):
        with self._lock:
            if self._running:
                self._inbox.activate(self._generation, False)
                # Keep the first reason: loco.block pauses for mc_mode and its
                # own halt would otherwise relabel that as a loco stop.
                if not (self._paused and self._pause_reason):
                    self._pause_reason = reason
                self._paused = True
                self._hold()
                self._release_stream()
                # After the handover even zero commands could interrupt the
                # new owner. Resume must be explicit.
                self._yielded = True
                self._record("PAUSED", reason)
            return True

    def _info(self):
        with self._lock:
            interface = copy.deepcopy(self._descriptor)
            interface.update({key: self._settings[key] for key in ("dry_run", "rotate_only")})
            return {
                "state": ("stopping" if self._closing else
                          "paused" if self._running and self._paused else
                          "running" if self._running else "idle"),
                "input": self._input_topic, "speed_preset": self._preset,
                "dry_run": self._settings["dry_run"], "rotate_only": self._settings["rotate_only"],
                "vx_limit": {"forward": self._limits["vx"][1], "backward": self._limits["vx"][0]},
                "min_vx": self._min_vx, "min_wz": self._min_wz,
                "linear_acceleration": self._accel[0], "angular_acceleration": self._accel[1],
                "wz_limit": min(self._wz_limit, self._limits["wz"][1]),
                "limits": {"vx": list(self._limits["vx"]), "vy": list(self._limits["vy"]),
                           "wz": list(self._limits["wz"])},
                "firmware_limits": (None if self._firmware is None else
                                    {axis: list(pair) for axis, pair in self._firmware.items()}),
                "paused_reason": self._pause_reason,
                "yielded_to_explicit_command": self._yielded,
                "chassis_reserved": self.reserves_chassis(),
                "control_interface": interface,
                "counts": dict(self._counts), "last": copy.deepcopy(self._last),
                "input_queue": self._inbox.info(),
                "dispatch": {"mode": "dedicated_worker", "watchdog_poll_ms": 20,
                             "step_limiter": "shared_control_sink", "step_basis": "per_command",
                             "execution_deadline_basis": "receive_watchdog",
                             "receive_watchdog_ms": WATCHDOG_MS, "max_apply_hz": MAX_APPLY_HZ,
                             "publisher": "loco_20hz_stream",
                             "publisher_running": self._loco.stream_running(),
                             "stream_fault": self._loco.stream_fault(),
                             "worker_failed": self._controller_failed,
                             "worker_alive": bool(
                                 self._controller_thread and self._controller_thread.is_alive())},
                "output": list(self._last_output),
                "acceleration_limits": {"linear_m_s2": self._accel[0],
                                        "angular_rad_s2": self._accel[1]},
                "command_age_ms": (int((time.monotonic() - self._last_valid_at) * 1000)
                                   if self._last_valid_at is not None else None),
            }
