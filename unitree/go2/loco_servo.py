"""Go2 standard quadruped, MCF firmware. See LOCO_SERVO.md for limits."""

import copy
import json
import threading
import time
from contextlib import contextmanager

from common.control import ControlSink, parse_descriptor
from servo_feedback import Feedback


ZERO = (0.,) * 6
NAVI = "mcp__actucore__navi"
LEASE_MS = 500
SDK_TIMEOUT_MS = 50
WATCH_PERIOD = .02
OPTIONS = {"dry_run": True, "rotate_only": False}
META = {"instance_id", "input_topic", "input_topics", "_tool_name", "config"}


class _Cancelled(Exception):
    """An interrupt superseded an in-flight read-only status check."""


class _BrakeFailed(Exception):
    """The brake already latched the fault. Do not send a second stop here."""


def _motion_descriptor():
    # #982's Go2 observations and vendor dimensions, without a planner margin.
    # No measured deadband. min_magnitude would raise Navi's own speed caps.
    vx = .6
    return {
        "control_interface": "motus.control/1", "frame": "base_link",
        "mode": "twist", "dof": 6, "joint_names": ["vx", "vy", "vz", "wx", "wy", "wz"],
        "units": {"linear": "m/s", "angular": "rad/s", "time": "s"},
        "footprint": {"source": "vendor-spec", "half_width": .155, "half_length": .35},
        "limits": {"lower": [-vx, 0, 0, 0, 0, -1.], "upper": [vx, 0, 0, 0, 0, 1.],
                   "zero_immediate": True,
                   "max_delta_per_step": [.25, 1e-6, 1e-6, 1e-6, 1e-6, .2]},
        "rate": {"expected_hz": 10, "max_hz": 20, "watchdog_ms": LEASE_MS,
                 "max_command_ttl_ms": LEASE_MS, "max_obs_age_ms": LEASE_MS},
        "force_torque": None,
    }


def descriptor(settings):
    # NaviPlugin._degradations reads precisely these two flags from the
    # negotiated descriptor. Never forward arbitrary instance configuration.
    return {**_motion_descriptor(), "dry_run": settings["dry_run"],
            "rotate_only": settings["rotate_only"]}


def _settings(current, args):
    nested = args.get("config", {})
    if not isinstance(nested, dict):
        raise ValueError("config 必须是对象")
    result = current.copy()
    for fields in (nested, {key: v for key, v in args.items() if key not in META}):
        for key, value in fields.items():
            if key not in OPTIONS or type(value) is not bool:
                raise ValueError(f"无效设置 {key}，仅支持布尔 dry_run 和 rotate_only")
            if key in nested and value is not nested[key]:
                raise ValueError(f"设置冲突 {key}")
            result[key] = value
    return result


def _topic(args):
    many = args.get("input_topics", [])
    if not isinstance(many, list) or len(many) > 1:
        raise ValueError("仅允许一路 control/velocity")
    topics = many + ([args["input_topic"]] if "input_topic" in args else [])
    if (not topics or any(not isinstance(t, str) or not t.strip() or t.strip() != t for t in topics)
            or len(set(topics)) != 1):
        raise ValueError("请将 Navi 底盘 control/velocity 单独接入")
    return topics[0]


def _clients():
    # Dedicated clients on the bundle's already initialised DDS domain. A Move
    # must not queue behind video/audio RPCs or consume another RPC's late reply.
    from unitree_sdk2py.comm.motion_switcher.motion_switcher_client import MotionSwitcherClient
    from unitree_sdk2py.go2.sport.sport_client import SportClient
    sport, switch = SportClient(), MotionSwitcherClient()
    for client in (sport, switch):
        client.SetTimeout(SDK_TIMEOUT_MS / 1000)
        client.Init()
    return sport, switch


class LocoServo:
    def __init__(self, config, executor, loco, base_busy):
        self.feedback = Feedback()
        self.config_error = None
        try:
            fields = {k: v for k, v in config.items() if k != "enabled"}
            self._configured = _settings(OPTIONS, {"config": fields})
        except ValueError as exc:
            # Keep the feedback interlock and other tools available. An
            # invalid mount cannot be made live through start/config overrides.
            self.config_error = f"plugins.loco_servo 配置错误，{exc}"
            self._configured = OPTIONS.copy()
        self._settings = self._configured
        self._instances = {}
        self._instance = None
        self._starting = False
        self._control_generation = None
        self._executor = executor
        self._loco = loco
        self._base_busy = base_busy
        self._sdk = None
        self._lock = threading.RLock()
        self._mode_lock = threading.Lock()
        self._interrupt = threading.Event()
        self._other_calls = 0
        self._handoff = None
        self._generation = 0
        self._retry = None
        self._stop_ret = None
        self._retries = 0
        self._node = self._sink = None
        self._topic = ""
        self._state = "error" if self.config_error else "idle"
        self._fault = self.config_error
        self._stop_due = False
        self._last = None
        self._sent = self._simulated = self._refused = 0
        self._output = ZERO
        self._expires_ms = None
        self._barrier = 0
        self._closed = False

    def get_tool(self):
        return {
            "name": "loco_servo", "type": "actuator", "multiInstance": False,
            "description": "Go2 底盘伺服，接 Navi 速度流，默认空跑。实走限标准四足 mcf。",
            "topic_in": [{"format": "control/velocity", "desc": "Navi 底盘 twist，前后 m/s，转向 rad/s"}],
            "inputSchema": {"type": "object", "required": ["action"],
                            "properties": {"action": {"type": "string", "enum": [
                                "start", "pause", "resume", "stop", "info"]},
                                "input_topic": {"type": "string"},
                                "input_topics": {"type": "array", "items": {"type": "string"}}},
                            "x-resource": "base", "x-is-dangerous": True,
                            "x-action-params": {"pause": {"params": [], "description": "暂停并请求停车"}},
                            "x-hooks": {k: {"action": "pause"} for k in
                                        ("on_interrupt_motion", "on_interrupt_all")}},
            "configSchema": {"type": "object", "properties": {
                key: {"type": "boolean", "scope": "instance", "description": text,
                      "default": self._configured[key]}
                for key, text in (("dry_run", "空跑，仅校验并计数。停止后设置，下次启动生效。"),
                                  ("rotate_only", "仅转向，忽略合规前进速度，保留转向。停止后设置。"))}},
        }

    def start(self):
        # Bundle startup does not open a subscription or create a motion client.
        pass

    def stop(self):
        self._interrupt.set()
        with self._lock:
            if self._closed:
                return
            self._closed = True
        result = self.dispatch("stop", {})
        if result["state"] == "error":
            print(f"[go2] {result['message']}", flush=True)

    @contextmanager
    def _handoff_guard(self):
        # Held only for checking/enqueuing a release or recording its
        # acknowledgment. Never exclude manual brakes during an RPC wait.
        with self._lock:
            if self._closed or self._handoff != self._generation:
                raise ValueError("交接已中断")
            yield

    def call_other(self, action, call, *, emergency=False, prepare=None, handoff=False):
        """Reserve ownership across a competing MCP call, including timed moves."""
        if emergency:
            self._interrupt.set()
        with self._lock:
            if emergency:
                self._generation += 1
            elif self._handoff is not None:
                return {"ret": -1, "state": "error", "message": "独立避障操作进行中"}
            elif handoff and (self._closed or self._other_calls or self._loco.motion_busy()):
                return {"ret": -1, "state": "error", "message": "底盘占用或驱动正在关闭，拒绝避障操作"}
            elif self._starting:
                return {"ret": -1, "state": "error", "message": "正在检查伺服启动条件"}
            if not emergency and self._loco.stop_failed:
                return {"ret": -1, "state": "error", "message": "上一段移动停车未确认"}
            if not self._settings["dry_run"] and self._state in ("running", "error"):
                if not emergency:
                    return {"state": "error", "message": "伺服尚未释放底盘，请先停止伺服"}
                # This servo holds the only live writer. Never queue a manual
                # emergency behind video IPC, or send StopMove before Damp.
                self._state, self._fault = "error", f"已被 {action} 中断，请停止伺服"
                reason = self.feedback.stop_block_reason
                if action != "damp" and reason:
                    return {"ret": -1, "state": "error", "message": reason}
                self._stop_due = True
                if not self._brake(damp=action == "damp"):
                    return {"ret": self._stop_ret, "state": "error", "message": self._fault}
                return {"ret": 0, "status": "stopped", "duration": 0} if action == "move" else {"ret": 0}
            elif emergency and self._settings["dry_run"] and self._state == "running":
                self._interrupt.clear()
            if prepare is not None:
                refusal = prepare(bool(self._other_calls))
                if refusal:
                    return refusal
            self._other_calls += 1
            if handoff:
                self._handoff = self._generation
        try:
            if handoff:
                return call(guard=self._handoff_guard)
            return call()
        finally:
            with self._lock:
                self._other_calls -= 1
                if handoff:
                    self._handoff = None

    def _info(self, instance=None):
        settings = self._settings
        if self._state == "idle" and isinstance(instance, str) and instance:
            settings = self._instances.get(instance, self._configured)
        return {"state": self._state, "message": self._fault, "input": self._topic,
                "instance_id": self._instance,
                "base_blockers": self._base_busy(),
                "topic_in": [{"topic": self._topic, "format": "control/velocity"}],
                "stop_pending": self._stop_due and self._state == "error",
                "stop_retries": self._retries,
                "stop_ret": self._stop_ret,
                "last_command": copy.deepcopy(self._last), "last_output": list(self._output),
                "move_sent": self._sent, "dry_run_commands": self._simulated,
                "refused": self._refused, "feedback": self.feedback.inspect(
                    self._stop_due, generation=self._control_generation),
                "control_interface": descriptor(settings), **settings}

    def _check_ownership(self):
        blockers = self._base_busy()
        if blockers:
            details = "，".join(f"{name} {reason}" for name, reason in blockers.items())
            raise ValueError(f"其他底盘控制尚未释放，{details}")
        if self._other_calls:
            raise ValueError("其他底盘操作尚未结束")

    def _activate(self, action, args):
        instance = args.get("instance_id")
        required = "idle" if action == "start" else "paused"
        with self._lock:
            if self._closed or self._starting or self._state != required:
                raise ValueError(self._fault or "请先确认当前伺服状态")
            if instance is not None and not isinstance(instance, str):
                raise ValueError("instance_id 必须是字符串")
            if action == "start":
                topic = _topic(args)
                settings = _settings(self._instances.get(instance, self._configured), args)
                control = None if settings["dry_run"] else self.feedback.override_generation
            else:
                if instance != self._instance:
                    raise ValueError("只能恢复原伺服实例")
                if _settings(self._settings, args) != self._settings:
                    raise ValueError("恢复不能修改空跑或转向设置，请先停止伺服")
                if ("input_topic" in args or "input_topics" in args) and _topic(args) != self._topic:
                    raise ValueError("恢复不能更换速度输入")
                settings = self._settings
                control = self._control_generation
            if not settings["dry_run"]:
                self._check_ownership()
            self._starting = True
            self._interrupt.clear()
            generation = self._generation
            sdk = self._sdk

        # Reserve activation without holding the emergency path across DDS
        # setup or a mode RPC. A stop or takeover invalidates the reservation.
        try:
            if not settings["dry_run"]:
                if sdk is None:
                    sdk = _clients()
                if self._interrupt.is_set():
                    raise ValueError("启动或恢复已被中断")
                self._check_mode(sdk)
            with self._lock:
                if (self._closed or self._state != required or self._interrupt.is_set()
                        or generation != self._generation):
                    raise ValueError("启动或恢复已被中断")
                if not settings["dry_run"]:
                    self._check_ownership()
                    self._check_feedback(control)
                    self._sdk = sdk
                if action == "start":
                    self._subscribe(topic, settings)
                    self._instance = instance
                    self._control_generation = control
                self._generation += 1
                self._discard_queued()
                self._state = "running"
                return {"state": "ready" if action == "start" else "running",
                        "input": self._topic, "control_interface": descriptor(settings)}
        finally:
            with self._lock:
                self._starting = False

    def dispatch(self, action, args):
        if action in ("start", "resume"):
            try:
                return self._activate(action, args)
            except Exception as exc:
                return {"state": "error", "message": str(exc)}
        if action in ("stop", "pause"):
            self._interrupt.set()
        with self._lock:
            instance = args.get("instance_id")
            if self.config_error:
                if action == "config":
                    raise ValueError(self.config_error)
                return self._info()
            if action == "info":
                return self._info(instance)
            if action == "config":
                if instance is not None and not isinstance(instance, str):
                    raise ValueError("instance_id 必须是字符串")
                candidate = _settings(self._instances.get(instance, self._configured), args)
                if self._starting or (self._state != "idle" and (
                        instance != self._instance or candidate != self._settings)):
                    raise ValueError("请先停止伺服再修改设置")
                if self._state == "idle":
                    self._settings = candidate
                    if instance:
                        self._instances[instance] = candidate
                    else:
                        self._configured = candidate
                return {"ok": True, **candidate}
            if action not in ("stop", "pause"):
                return None
            self._generation += 1
            self._interrupt.set()
            if self._state == "idle" or (action == "pause" and self._state != "running"):
                return self._info()
            self._state = "paused"
            if not self._brake() or action == "pause":
                return self._info()
            node, self._node = self._node, None
            self._done.set()
            self._topic, self._state, self._fault, self._sink = "", "idle", None, None
            self._instance = self._control_generation = None
            self._settings = self._configured
        self._executor.remove_node(node)
        node.destroy_node()
        return {"state": "idle"}

    def _subscribe(self, topic, settings):
        from rclpy.node import Node
        from std_msgs.msg import String
        limits = parse_descriptor(_motion_descriptor())
        sink = ControlSink(limits, self._accept, on_watchdog=self._brake,
                           hold_on_command_expiry=True, require_observation=True,
                           future_tolerance_ms=0, require_live_lease=True, max_ttl_ms=LEASE_MS,
                           reject_raw_bounds=True)
        sink.rebase(ZERO)
        node = Node("go2_navi_velocity")
        done = threading.Event()
        try:
            node.create_subscription(String, topic, lambda msg: self._receive(node, msg), 1)
            self._executor.add_node(node)
            threading.Thread(target=self._watch, args=(node, done), daemon=True,
                             name="go2_navi_watchdog").start()
        except Exception:
            done.set()
            self._executor.remove_node(node)
            node.destroy_node()
            raise
        self._settings, self._topic, self._node, self._sink, self._done = settings, topic, node, sink, done
        self._last = None
        self._sent = self._simulated = self._refused = self._retries = 0
        self._stop_ret = None

    def _check_mode(self, sdk):
        if not self._mode_lock.acquire(blocking=False):
            raise ValueError("前一次运控查询尚未返回")
        try:
            code, mode = sdk[1].CheckMode()
        finally:
            self._mode_lock.release()
        if (type(code) is not int or code != 0 or not isinstance(mode, dict)
                or str(mode.get("form")) != "0" or mode.get("name") != "mcf"):
            raise ValueError("无法确认标准四足 mcf 运控模式")

    def _check_feedback(self, control):
        issues = self.feedback.inspect(self._stop_due, generation=control)["issues"]
        if issues:
            raise ValueError("，".join(issues))

    def _watch(self, node, done):
        # ROS callback stalls (including a dead executor) cannot stop this clock.
        while not done.wait(WATCH_PERIOD):
            with self._lock:
                if self._node is not node:
                    return
                if self._state == "running" and not self._interrupt.is_set():
                    try:
                        self._tick()
                    except Exception as exc:
                        self._fail(str(exc))
                elif self._state == "error" and self._retry is not None:
                    self._retry_stop()

    def _retry_stop(self):
        # One additional StopMove after a timed-out stop. Require both fresh
        # feedback streams, observed movement, and unchanged exclusive control.
        since, generation = self._retry
        elapsed = (time.monotonic() - since) * 1000
        if elapsed < SDK_TIMEOUT_MS:
            return
        self._retry = None
        if (elapsed > 2 * SDK_TIMEOUT_MS or self._interrupt.is_set() or self._closed
                or self._other_calls or not self._stop_due
                or not self.feedback.still_moving(since, self._output, generation)):
            return
        if self._brake(retry_generation=generation):
            self._fault = "补发 StopMove 获成功回执，仍需确认停稳并明确停止伺服"

    def _tick(self):
        if (self._control_generation is not None
                and self.feedback.override_generation != self._control_generation):
            self._fail("控制期间出现手柄接管、锁定或无效时序，请停止后重新检查")
            return
        if self._stop_due:
            issues = self.feedback.inspect(True, generation=self._control_generation)["issues"]
            if issues:
                self._fail("，".join(issues))
                return
        was_active = self._expires_ms is not None
        result = self._sink.tick()
        if result:
            self._last = {"verdict": result.verdict.name, "reason": result.reason}
        return was_active and result is not None

    def _discard_queued(self):
        # The inclusive sink barrier needs one more millisecond. A command
        # written before this transition in the same millisecond is ambiguous.
        self._barrier = max(self._barrier, int(time.time() * 1000))
        self._sink.rearm(min_stamp_ms=self._barrier + 1)

    def _brake(self, *, damp=False, retry_generation=None):
        self._retry = None
        self._generation += 1
        was_moving = self._stop_due or any(self._output)
        if self._stop_due:
            try:
                reason = self.feedback.stop_block_reason
                if not damp and reason:
                    raise RuntimeError(reason)
                generation = self.feedback.override_generation
                if retry_generation is not None:
                    if self._interrupt.is_set() or generation != retry_generation:
                        return False
                    self._retries += 1
                self._stop_ret = -1
                if damp:
                    self.feedback.begin_damp()
                ret = self._sdk[0].Damp() if damp else self._sdk[0].StopMove()
                if type(ret) is int:
                    self._stop_ret = ret
                if type(ret) is not int or ret != 0:
                    # 3104 is RPC_ERR_CLIENT_API_TIMEOUT, not an explicit refusal.
                    if (type(ret) is int and ret == 3104 and self._state == "running"
                            and generation == self._control_generation and not self._interrupt.is_set()
                            and not self.feedback.inspect(True, generation=generation)["issues"]):
                        self._retry = (time.monotonic(), generation)
                    raise RuntimeError(f"{'Damp' if damp else 'StopMove'} 返回 {ret}")
                if damp:
                    self.feedback.confirm_damp()
            except Exception as exc:
                self._state, self._fault = "error", f"停车未确认，{exc}"
                return False
            self._stop_due = False
        self._output = ZERO
        self._expires_ms = None
        self._sink.rebase(ZERO)
        if was_moving:
            self._discard_queued()
        return True

    def _fail(self, reason):
        self._state, self._fault = "error", reason
        if not self._brake():
            self._fault = f"{reason}，{self._fault}"

    def _receive(self, node, msg):
        with self._lock:
            if node is not self._node or self._state != "running" or self._interrupt.is_set():
                return
            try:
                # If this callback discovers expiry before the timer, finish
                # the hold first. Never issue a new Move in the same callback.
                if self._tick() or self._state != "running":
                    self._refused += 1
                    return
                frame = json.loads(msg.data)
                self._validate(frame)
                # Screen the raw request before masking translation. submit()
                # checks freshness again after a potentially slow status RPC.
                rejected = self._sink.validate(frame, record_rejection=True)
                if rejected is not None:
                    self._last = {"verdict": rejected.verdict.name, "reason": rejected.reason,
                                  "seq": frame["seq"]}
                    self._refused += 1
                    return
                if self._settings["rotate_only"]:
                    frame["values"][0] = 0.
                moving = any(frame["values"])
                if moving and self._remaining_ms(frame) < SDK_TIMEOUT_MS:
                    raise ValueError("指令或观测剩余时间不足一次 SDK 超时窗口")
                check_mode = moving and not self._settings["dry_run"]
                generation = self._generation
            except (ValueError, TypeError, OverflowError, RecursionError) as exc:
                self._refused += 1
                self._last = {"verdict": "REJECTED", "reason": str(exc)}
                return
        # A blocked CheckMode must not prevent pause, stop, or the watchdog
        # from using the separate SportClient. A late reply cannot renew a
        # velocity after a stop, a pause/resume, or a new subscription.
        mode_error = None
        if check_mode:
            try:
                self._check_mode(self._sdk)
            except Exception as exc:
                mode_error = exc
        with self._lock:
            if (node is not self._node or self._state != "running" or self._interrupt.is_set()
                    or generation != self._generation):
                return
            try:
                if self._tick() or self._state != "running":
                    self._refused += 1
                    return
                if mode_error is not None:
                    raise mode_error
                if check_mode and self._remaining_ms(frame) <= 0:
                    raise RuntimeError("运控检查后指令或观测已过期")
                self._frame = frame
                outcome = self._sink.submit(frame)
                self._last = {"verdict": outcome.verdict.name, "reason": outcome.reason,
                              "seq": frame["seq"], "output": list(self._output)}
                if not outcome.applied:
                    self._refused += 1
                else:
                    self._barrier = max(self._barrier, frame["stamp_ms"])
                    self._expires_ms = outcome.expires_at_ms if any(self._output) else None
                    if self._expires_ms is not None and time.monotonic() * 1000 >= self._expires_ms:
                        self._tick()
            except _Cancelled as exc:
                self._refused += 1
                self._last = {"verdict": "DROPPED", "reason": str(exc)}
            except _BrakeFailed as exc:
                self._refused += 1
                self._last = {"verdict": "ERROR", "reason": str(exc)}
            except Exception as exc:
                self._refused += 1
                if self._state != "error":
                    self._fail(str(exc))
                self._last = {"verdict": "ERROR", "reason": self._fault}

    def receive_fault(self, error):
        self._interrupt.set()
        with self._lock:
            self._generation += 1
            if self._state == "running":
                self._fail(f"ROS 收取指令失败，{type(error).__name__}")

    def _validate(self, frame):
        if not isinstance(frame, dict) or frame.get("source") != NAVI:
            raise ValueError("只接受 Navi 底盘源")
        limits = self._sink.descriptor
        # Core echoes the negotiated descriptor periodically, falls back to
        # the four layout fields without a binding and omits it on other ticks.
        echo = frame.get("control_interface", {})
        if not isinstance(echo, dict):
            raise ValueError("control_interface 回显必须为对象")
        for fields in (frame, echo):
            if any(fields.get(k, limits.frame) != limits.frame for k in ("frame", "frame_id")):
                raise ValueError("仅支持 base_link 车身坐标系")
            if (fields.get("control_mode", limits.mode) != limits.mode
                    or fields.get("schema", "motus.control/1") != "motus.control/1"):
                raise ValueError("速度协议或模式不匹配")
            if ("unit" in fields or any(fields.get(f"{key}_unit", unit) != unit
                                        for key, unit in limits.units.items())):
                raise ValueError("单位应为 m/s、rad/s 和 s")
            if "units" in fields:
                units = fields["units"]
                if (not isinstance(units, dict) or not units
                        or any(k not in limits.units or v != limits.units[k] for k, v in units.items())):
                    raise ValueError("单位应为 m/s、rad/s 和 s")
            if fields.get("joint_names", list(limits.joint_names)) != list(limits.joint_names):
                raise ValueError("速度轴顺序不匹配")
        if (echo.get("control_interface", "motus.control/1") != "motus.control/1"
                or echo.get("mode", limits.mode) != limits.mode or echo.get("dof", limits.dof) != limits.dof):
            raise ValueError("control_interface 回显与底盘协议不匹配")
        if type(frame.get("seq")) is not int or frame["seq"] < 0 or "gripper" in frame:
            raise ValueError("无效序号或夹爪字段")
        stamp = frame.get("stamp_ms")
        if type(stamp) is not int:
            raise ValueError("指令时间须为整数毫秒")
        obs = frame.get("obs_stamp_ms")
        if type(obs) is not int or obs > stamp:
            raise ValueError("观测时间缺失、无效或晚于指令")

    @staticmethod
    def _remaining_ms(frame):
        return min(frame["stamp_ms"] + frame["ttl_ms"],
                   frame["obs_stamp_ms"] + LEASE_MS) - int(time.time() * 1000)

    def _accept(self, values, gripper):
        if self._settings["dry_run"]:
            self._simulated += 1
        elif not any(values):
            if not self._brake():
                raise _BrakeFailed(self._fault)
        else:
            self._check_feedback(self._control_generation)
            # The previous lease may expire between tick() and apply().
            if self._expires_ms is not None and time.monotonic() * 1000 >= self._expires_ms:
                if not self._brake():
                    raise _BrakeFailed(self._fault)
                raise _Cancelled("运控检查期间上一帧已过期，先停车")
            if self._remaining_ms(self._frame) < SDK_TIMEOUT_MS:
                raise _Cancelled("运控检查后剩余时间不足一次 SDK 超时窗口")
            if self._interrupt.is_set():
                raise _Cancelled("运控检查期间被中断")
            if self.feedback.override_generation != self._control_generation:
                raise RuntimeError("运控检查期间失去控制权")
            self._stop_due = True  # A transport failure can mean an uncertain send.
            ret = self._sdk[0].Move(values[0], 0., values[5])
            if type(ret) is not int or ret != 0:
                raise RuntimeError(f"Move 返回 {ret}")
            self._sent += 1  # _CallNoReply confirms a local send only.
        self._output = values
