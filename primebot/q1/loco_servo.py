"""Canvas-facing Q1 twist subscriber. All physical I/O stays in the vendor process."""
from copy import deepcopy
import json
import math
import re
import threading
import time
from uuid import uuid4

from common.control import ControlSink, parse_descriptor
from common.vendor_runtime import action_schema, tool
from servo_limits import (JOINT_NAMES, LOWER, MIN_LINEAR_M_S, MIN_YAW_RAD_S, UPPER,
                          WATCHDOG_MS, check_deadband, minimum_magnitudes)

MIN_BY_AXIS = minimum_magnitudes()
ZERO = (0.,) * 6
# Read-only preflight. No source is claimed until the first eligible frame.
OPEN_TIMEOUT = 1.9  # Leave scheduling margin within the 2 s synchronous budget.
# Allow a frame that triggers a stop to return the result of DELETE as well.
# Only the original packet lease can authorise publishing a nonzero velocity.
IPC_TIMEOUT = 4.
CONFIRM_TTL = 120
LIMIT_NOTE = ("速度限值、每帧步进和超时预算均为软件策略。实际步态死区未标定，"
              "加速度和制动距离未实测。")
INTERFACE = {
    "control_interface": "motus.control/1", "mode": "twist", "dof": 6,
    "frame": "base_link", "joint_names": list(JOINT_NAMES),
    "units": {"linear": "m/s", "angular": "rad/s", "time": "s"},
    "limits": {"lower": list(LOWER), "upper": list(UPPER),
               # Driver rejection floors for Navi, not measured gait thresholds.
               "min_magnitude": list(MIN_BY_AXIS),
               # One input floor is the smallest step that can leave zero
               # without falling back into the deadband. This limits changes
               # per accepted command, not physical acceleration. The parser
               # needs positive steps even for vz/wx/wy, whose bounds stay zero.
               "max_delta_per_step": [MIN_LINEAR_M_S] * 3 + [MIN_YAW_RAD_S] * 3,
               "zero_immediate": True},
    "rate": {"max_hz": 20, "expected_hz": 10, "watchdog_ms": WATCHDOG_MS,
             "max_command_ttl_ms": WATCHDOG_MS, "max_obs_age_ms": 500},
    # Q1 Explorer manual §2.3, standing dimensions 88 × 39 × 18 cm.
    # No sway, swing or accessories. Approximate the pivot by the box midpoint.
    # NaviPlugin._start uses 2 * half_length for its rear clearance check.
    "footprint": {"shape": "box", "half_width": .195, "height": .88, "front": .09,
                  "rear": .09, "half_length": .09, "source": "estimate"},
    "force_torque": None,
    "groups": [{"name": "base", "offset": 0, "count": 6, "resource": "base"}],
}
CONTRACT = parse_descriptor(INTERFACE)
# Bound the caller's wait only. The original RPC keeps its own deadline.
INFO_WAIT_S = 1 / INTERFACE["rate"]["max_hz"]


def input_topic(args):
    topics = args.get("input_topics", [])
    if not isinstance(topics, list) or len(topics) > 1:
        raise ValueError("只允许连接一路 control/velocity")
    if "input_topic" in args:
        topics = [*topics, args["input_topic"]]
    if not topics or not all(isinstance(x, str) and re.fullmatch(r"(/[a-zA-Z_]\w*)+", x, re.ASCII)
                             for x in topics) or len(set(topics)) != 1:
        raise ValueError("请连接唯一的绝对 control/velocity 话题")
    return topics[0]


class TwistGate:
    """The only source/sequence arbiter. Preserve its monotonic lease through IPC."""

    def __init__(self):
        # Keep this sink free of bound callbacks, ROS and I/O. Competing
        # sources are screened on an isolated copy before replacing a brake.
        self.sink = ControlSink(CONTRACT, lambda *_: None, require_observation=True,
                                future_tolerance_ms=0, reject_raw_bounds=True, min_stamp_ms=math.ceil(time.time() * 1000),
                                max_ttl_ms=WATCHDOG_MS, require_live_lease=True, hold_on_command_expiry=True)
        self.condition = threading.Condition()
        self.cancelled = threading.Event()
        self.pending = None
        self.rebase()
        self.last = {}
        self.next_step = 0.
        self.q1_rejected = 0

    def rebase(self, values=ZERO):
        self.values = values
        self.sink.rebase(values)

    def tick(self):
        outcome = self.sink.tick()
        if outcome is not None:
            self.rebase()
            self.last = {"verdict": outcome.verdict.value, "reason": outcome.reason}

    def stats(self):
        # Keep the existing canvas total. Only merge Q1-specific rejections
        # into the snapshot returned to this caller, never into the shared sink.
        stats = self.sink.stats()
        stats["q1_rejected"] = self.q1_rejected
        if self.q1_rejected:
            counters = stats["counters"]
            counters["rejected"] = counters.get("rejected", 0) + self.q1_rejected
        return stats

    def validate(self, message):
        if not isinstance(message, dict) or "gripper" in message:
            raise ValueError("需要底盘控制对象")
        rejected = self.sink.validate(message, record_rejection=True)
        if rejected is not None:
            self.last = {"verdict": rejected.verdict.value, "reason": rejected.reason}
            return False
        try:
            check_deadband(message["values"])
        except ValueError:
            self.q1_rejected += 1
            raise
        echo = message.get("control_interface", {})
        if not isinstance(echo, dict) or echo.get("control_interface", INTERFACE["control_interface"]) != INTERFACE["control_interface"]:
            raise ValueError("上游控制描述与 Q1 不一致")
        for fields in (message, echo, message.get("header", {})):
            if not isinstance(fields, dict):
                raise ValueError("速度帧头无效")
            if (fields.get("frame_id", "base_link") != "base_link"
                    or fields.get("format", "control/velocity") != "control/velocity"
                    or any(fields.get(k, INTERFACE[k]) != INTERFACE[k] for k in
                           ("mode", "dof", "joint_names", "frame", "units"))):
                raise ValueError("仅接收 base_link 机身系、m/s 和 rad/s 的底盘速度")
        source = message["source"]
        # The sink uses the exact wire string for ownership and sequence checks.
        if source != source.strip():
            self.q1_rejected += 1
            raise ValueError("source 首尾不能有空白字符")
        priority = message.get("priority", 0)
        if type(priority) not in (float, int) or not math.isfinite(priority):
            raise ValueError("优先级无效")
        if message["seq"] < 0 or not source:
            raise ValueError("缺少来源或有效序号")
        # Navi's _step_head uses the same six-axis twist schema and can
        # omit format/descriptor. The producer then identifies it by _head.
        if source.endswith("_head"):
            raise ValueError("不能使用 Navi 头部速度帧")
        return True

    def braking(self, message):
        return not any(message["values"]) or any(old and old * new <= 0
                                                 for old, new in zip(self.values, message["values"]))

    def enqueue(self, message):
        if not self.validate(message):
            return
        # validate() does not arbitrate. Only simulate submit for competing
        # sources. The live sink never consumes an unforwarded sequence.
        source = message["source"]
        if self.sink.stats()["holder"] not in (None, source):
            result = deepcopy(self.sink).submit(message)
            if not result.applied:
                self.last = {"verdict": result.verdict.value, "reason": result.reason}
                return
        previous = self.pending
        if previous and self.sink.validate(previous) is None:
            if source == previous["source"]:
                if message["seq"] <= previous["seq"]:
                    return
            else:
                trial = deepcopy(self.sink)
                if trial.submit(previous).applied and not trial.submit(message).applied:
                    return
            if self.braking(previous) and any(message["values"]):
                return
        self.pending = message
        self.condition.notify()

    def submit(self, message):
        self.tick()
        if not self.validate(message):
            return None
        now = time.monotonic()
        # Admission only. Never scale an already clamped vector a second time.
        if now < self.next_step and any(abs(new) > abs(old) for old, new in zip(self.values, message["values"])):
            if not self.braking(message):
                self.last = {"verdict": "dropped", "reason": "速度步进频率超过 20 Hz"}
                return None
            # A mixed overspeed/stop must never suppress the stop.
            message = dict(message, values=ZERO)
        result = self.sink.submit(message)
        self.last = {"verdict": result.verdict.value, "reason": result.reason,
                     "source": message.get("source"), "seq": message["seq"]}
        if not result.applied:
            return None
        # A reversal may clamp to a small residual of the *old* sign. Brake
        # that axis before reversing and rebase to the actual outgoing vector.
        values = tuple(0. if v * desired <= 0 or abs(v) < minimum else v
                       for v, desired, minimum in zip(result.values, message["values"], MIN_BY_AXIS))
        self.next_step = now + 1 / INTERFACE["rate"]["max_hz"]
        if values != result.values:
            self.last.update(verdict="clamped", reason="反向或小于驱动下限的残差归零")
        self.rebase(values)
        return result.expires_at_ms / 1000


class LocoServoCard:
    PREFIX = "loco_servo"

    def __init__(self, ros, link, allow_live):
        self.ros, self.link = ros, link
        self.allow_live = allow_live is True
        self.lock = threading.RLock()
        # Never wait for a vendor call under this lock. Core can replay
        # config before the interrupt hook, even with a frame in flight.
        self.quick = threading.RLock()
        self.pausing = False
        self.info_pending = False
        self.interrupt_epoch = 0
        self.worker_error = None
        self.topic = self.node = self.gate = self.token = None
        self.state = "idle"
        self.vendor = {}
        self.after_stop = "idle"
        self.shutdown = False
        self.settings = {}
        self.confirmations = {}

    def get_tool(self):
        schema = action_schema({"info": ([], "查看空跑、控制源、限速、反馈与停车状态"),
                                "pause": ([], "停车并暂停消费速度帧")}, {})
        # Core dispatches project lifecycle separately. Instance settings
        # belong to configSchema, never to a callable action's parameters.
        schema["properties"]["input_topic"] = {
            "type": "string", "pattern": "^(/[A-Za-z_][A-Za-z0-9_]*)+$",
            "description": "由画布在启动时注入的唯一 control/velocity 绝对话题"}
        schema.update({"x-resource": list(CONTRACT.resources), "x-is-dangerous": True,
                       "x-hooks": {"on_interrupt_motion": {"action": "pause"},
                                   "on_interrupt_all": {"action": "pause"}}})
        card = tool(self.PREFIX, "actuator", "启元 Q1 探索版底盘速度伺服，连接 Navi，默认空跑。",
                    schema, topic_in=[{"format": "control/velocity",
                                       "desc": "单路机身速度，前进、左移为 m/s，左转为 rad/s"}])
        # Project start replays saved instance config, then calls ordinary
        # start without a one-shot live argument. A persisted confirm alone
        # would also authorize the next replay. Bind it to a short-lived code
        # in this process, consumed by the matching instance's start attempt.
        card["configSchema"] = {"type": "object", "properties": {
            "dry_run": {"type": "boolean", "scope": "instance", "default": True, "title": "仅空跑（下次启动生效）"},
            "confirm": {"type": "boolean", "scope": "instance", "default": False, "title": "确认已获得本次实机运动授权"},
            "confirmation_id": {"type": "string", "scope": "instance", "title": "本次实机确认编号（空跑留空）",
                                "description": "获得现场授权后，从本卡详情的描述中复制。仅在两分钟内启动一次有效。"},
        }}
        return card

    def start(self):
        # Registration alone must not even subscribe.
        pass

    def stop(self):
        self._cancel_frames()
        with self.lock:
            self.shutdown = True
            self._close("idle")

    def _session_flags(self):
        # Disabling input does not release a live session. Read the token once
        # so a concurrent close cannot produce contradictory status flags.
        reserved = self.token is not None
        return {"dry_run": not reserved, "live_session_reserved": reserved}

    def _stopping(self):
        return {"state": "stopping", **self._session_flags(),
                "input_topic": self.topic, "control_interface": deepcopy(INTERFACE),
                "message": "已停用速度输入，正在请求停车，尚未确认停稳",
                "description": f"正在请求停车，尚未确认停稳。{LIMIT_NOTE}"}

    def _finish_pause(self):
        with self.lock:
            try:
                self._close("paused" if self.topic else "idle")
            except Exception as exc:
                self.state, self.worker_error = "error", f"暂停清理失败 {exc}"
            finally:
                with self.quick:
                    self.pausing = False

    def _pause(self):
        with self.quick:
            if self.pausing:
                return self._stopping()
            self._cancel_frames()
            self.confirmations.clear()
            self.settings.clear()
            # Only a no-I/O transition is safe on the interrupt path.
            if self.lock.acquire(blocking=False):
                try:
                    if not self.token and not self.node:
                        return self._close("paused" if self.topic else "idle")
                finally:
                    self.lock.release()
            self.pausing = True
            try:
                threading.Thread(target=self._finish_pause, name="q1_servo_pause", daemon=True).start()
            except Exception as exc:
                self.pausing = False
                self.state, self.worker_error = "error", f"无法启动停车线程，请显式停止并核实停车状态 {exc}"
                return {**self._stopping(), "state": "error", "message": self.worker_error}
            return self._stopping()

    def _status(self, instance=""):
        with self.quick:
            if self.pausing:
                return self._stopping()
            return self._snapshot(instance)

    def _snapshot(self, instance):
        description = "启元 Q1 探索版底盘速度伺服，默认空跑。"
        description += (f" 驱动非零指令下限为前后、横移各 {MIN_LINEAR_M_S:g} m/s，"
                        f"偏航 {MIN_YAW_RAD_S:g} rad/s。{LIMIT_NOTE}")
        # Canvas details display the description, not the nested vendor status.
        warning = self.vendor.get("vendor_timing", {}).get("warning")
        if warning:
            description += f" 最近一次伺服会话告警。{warning}。"
        # Canvas details need the number before config. Reading it never extends its expiry.
        code = None
        if self.allow_live and instance and not self.shutdown and not self.gate and not self.token:
            now = time.monotonic()
            self.confirmations = {k: v for k, v in self.confirmations.items() if now < v[1]}
            if instance not in self.confirmations:
                self.confirmations[instance] = uuid4().hex[:12], now + CONFIRM_TTL
            code, expiry = self.confirmations[instance]
            description += f" 本卡本次实机确认编号 {code}，剩余 {math.ceil(expiry-now)} 秒。编号不能替代现场授权。"
        gate = self.gate
        if gate:
            with gate.condition:
                last, target, stats = gate.last.copy(), list(gate.values), gate.stats()
        else:
            last, target, stats = {}, list(ZERO), {}
        return {"state": "ready" if self.state == "running" else self.state,
                "input_topic": self.topic, "control_interface": deepcopy(INTERFACE),
                "description": description, "confirmation_id": code, "allow_live": self.allow_live,
                **self._session_flags(),
                "last_command": last, "target": target, "sink": stats, "vendor": self.vendor,
                "message": self.worker_error or self.vendor.get("message")}

    def _confirmed(self, instance, code):
        expected, expiry = self.confirmations.get(instance, (None, 0.))
        return bool(self.allow_live and code and code == expected and time.monotonic() < expiry)

    def _config(self, instance, args):
        # Core pushes this both on save and before start/pause/resume. Only a
        # start can consume a confirmation. Config must never prevent a pause.
        dry, confirm, code = args.get("dry_run", True), args.get("confirm", False), args.get("confirmation_id", "")
        self.settings[instance] = None
        if type(dry) is not bool or type(confirm) is not bool or not isinstance(code, str):
            return {"state": "error", "message": "请使用布尔值 dry_run、confirm 和文本确认编号"}
        self.settings[instance] = dry, confirm, code
        valid = not dry and confirm and self._confirmed(instance, code)
        return {"state": "configured", "dry_run": dry, "confirm": confirm, "confirmation_valid": valid,
                "message": "仅保存下次启动设置，不改变本次运行状态"}

    def _request(self, action, **payload):
        try:
            options = {"cancelled": self.gate.cancelled} if action == "frame" else {}
            timeout = OPEN_TIMEOUT if action == "open" else IPC_TIMEOUT
            deadline = time.monotonic() + timeout if action == "open" else None
            self.vendor = self.link.request("servo", (self.token, action, payload), timeout, **options)
            if deadline is not None and self.vendor.get("ok") is True and time.monotonic() >= deadline:
                # Even a reply routed on time may reach this thread too late.
                # Keep the original token for the independently budgeted close.
                self.vendor = {"ok": False, "state": "unknown",
                               "message": "厂家启动检查超时，厂家会话可能已打开，须关闭原会话。"
                                          "请核对关闭回执和 live_session_reserved。"}
        except Exception as exc:
            self.vendor = {"state": "unknown", "message": f"厂家通信异常 {exc}"}
        if self.vendor.get("ok") is not True:
            self.state = "error"
            if self.gate:
                self._cancel_frames()
                with self.gate.condition:
                    self.gate.rebase()
                    self.gate.pending = None
                    self.gate.condition.notify()
            return False
        return True

    def _receive(self, gate, data):
        # The Core executor never takes the IPC/dispatch lock. At most one
        # packet can wait while the vendor is busy. Preserve pending brakes.
        with gate.condition:
            if self.pausing or gate.cancelled.is_set() or self.gate is not gate or self.state != "running":
                return
            try:
                if len(data) > 8192:
                    raise ValueError("速度帧过大")
                message = json.loads(data)
                if not self.token:
                    gate.submit(message)
                    return
                gate.enqueue(message)
            except (ValueError, TypeError, OverflowError, RecursionError) as exc:
                gate.last = {"verdict": "rejected", "reason": str(exc)}
                return

    def _forward(self, gate):
        try:
            self._pump(gate)
        except Exception as exc:
            with self.lock:
                if self.gate is gate:
                    self.worker_error = f"速度转发线程异常 {exc}"
                    self.state = "error"
                    self._cancel_frames()
                    self._close("error")

    def _pump(self, gate):
        while True:
            with gate.condition:
                while self.gate is gate and self.state == "running" and gate.pending is None:
                    gate.condition.wait()
                if self.gate is not gate or self.state != "running":
                    return
            with self.lock:
                if self.pausing or gate.cancelled.is_set() or self.gate is not gate or self.state != "running":
                    return
                with gate.condition:
                    message, gate.pending = gate.pending, None
                    # Recheck sequence, remaining TTL and observation age at
                    # dequeue. Superseded frames never advance the slew baseline.
                    deadline = gate.submit(message)
                    if deadline is None:
                        continue
                    values = gate.values
                if not self._request("frame", values=values, expires=deadline,
                                     source=message["source"], seq=message["seq"]):
                    return
                if self.vendor.get("state") == "priming":
                    with gate.condition:
                        gate.rebase()

    def _subscribe(self, topic, gate):
        from rclpy.clock import Clock, ClockType
        from rclpy.qos import QoSProfile, ReliabilityPolicy
        from std_msgs.msg import String

        node = self.ros.rclpy.create_node("primebot_q1_servo", context=self.ros.ctx_core,
                                         start_parameter_services=False)
        try:
            types = dict(node.get_topic_names_and_types()).get(topic, [])
            if set(types) - {"std_msgs/msg/String"}:
                raise ValueError(f"{topic} 已绑定非 String 话题")
            node.create_subscription(String, topic, lambda msg: self._receive(gate, msg.data),
                                     QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT))

            def tick():
                with gate.condition:
                    if self.gate is gate:
                        gate.tick()

            node.create_timer(.02, tick, clock=Clock(clock_type=ClockType.STEADY_TIME))
            self.ros.executor_core.add_node(node)
            self.node = node
        except Exception:
            node.destroy_node()
            raise

    def _cancel_frames(self):
        # A pause can arrive while a frame is waiting for the shared vendor
        # pipe. Invalidate it before waiting for the dispatch lock.
        with self.quick:
            # A start blocked in subscribe/open does not have a gate yet.
            self.interrupt_epoch += 1
            gate = self.gate
            if gate:
                gate.cancelled.set()
                token = self.token
                if token:
                    # The child may be publishing while its IPC call is pending.
                    self.link.cancel(servo_token=token)

    def _close(self, state):
        with self.quick:
            self.confirmations.clear()
            self.settings.clear()
        if self.gate:
            gate = self.gate
            with gate.condition:
                self.gate = gate.pending = None
                gate.condition.notify()
        if self.token:
            self.after_stop = state
            if self._request("close"):
                if self.vendor.get("state") == "stopping":
                    state = "stopping"
                elif self.vendor.get("state") == "idle":
                    self.token = None
                else:
                    state = "error"
            else:
                state = "error"
        if self.node:
            node, self.node = self.node, None
            self.ros.executor_core.remove_node(node)
            node.destroy_node()
        self.state = state
        if state == "idle":
            self.topic = None
        return self._status()

    def _busy_info(self):
        message = "伺服请求处理中，当前厂家状态未确认，请稍后查询"
        return {"state": "busy", "message": message, "description": f"{message}。{LIMIT_NOTE}",
                **self._session_flags(),
                "input_topic": self.topic, "control_interface": deepcopy(INTERFACE)}

    def _refresh_info(self, token, epoch, instance, result, done):
        # Serialize with frames and closes even after the caller stops waiting.
        # An on-time reply may be the only proof of a completed stop.
        with self.lock:
            try:
                if self.token != token:
                    return
                if self.interrupt_epoch != epoch or self.pausing:
                    # A frame may have reported a real fault while this query
                    # was waiting to start. Never mask it with a busy reply.
                    if self.state == "error" or self.pausing:
                        result.update(self._status(instance))
                    return
                if self._request("info") and not self.gate and self.vendor.get("state") == "idle":
                    self.token, self.state = None, self.after_stop
                    if self.state == "idle":
                        self.topic = None
                result.update(self._status(instance))
            finally:
                self.info_pending = False
                done.set()

    def _info(self, instance):
        if not self.lock.acquire(timeout=INFO_WAIT_S):
            return self._busy_info()
        try:
            if not self.token:
                return self._status(instance)
            if self.info_pending:
                return self._busy_info()
            self.info_pending = True
            result, done = {}, threading.Event()
            try:
                threading.Thread(target=self._refresh_info, name="q1_servo_info", daemon=True,
                                 args=(self.token, self.interrupt_epoch, instance, result, done)).start()
            except RuntimeError as exc:
                self.info_pending = False
                return {**self._busy_info(), "message": f"未启动状态查询，当前厂家状态未确认 {exc}"}
        finally:
            self.lock.release()
        if done.wait(INFO_WAIT_S) and result:
            return result
        return self._busy_info()

    def dispatch(self, action, args):
        if action == "pause":
            return self._pause()
        if action == "stop":
            self._cancel_frames()
        instance = args.get("instance_id", "")
        with self.quick:
            start_epoch = self.interrupt_epoch
            if not isinstance(instance, str) and action != "stop":
                return {"state": "error", "message": "实例编号无效"}
            if action in ("config", "start") and (action == "config" or "instance_id" in args):
                if not instance or instance != instance.strip():
                    return {"state": "error", "message": "请在画布上配置并启动同一卡片，实例编号不能为空或带首尾空格"}
            if action == "start" and not instance and any(s and not s[0] for s in self.settings.values()):
                return {"state": "error", "message": "有实机配置待启动，请使用同一卡片的实例编号"}
            if action in ("info", self.PREFIX) and instance and instance != instance.strip():
                return {"state": "error", "message": "实例编号无效"}
            if action == "config":
                return self._config(instance, args)
            if self.pausing and action != "stop":
                if action in ("info", self.PREFIX):
                    return self._stopping()
                return {"state": "error", "message": "尚在请求停车，请先核实停稳"}
        if action in ("info", self.PREFIX):
            return self._info(instance)
        with self.lock:
            if action == "stop":
                return self._close("idle")
            if action == "resume":
                if self.state != "paused":
                    return {"state": "error", "message": "未暂停"}
                # A resume never grants physical motion. Live operation requires a new explicit start.
                args = {"input_topic": self.topic}
            elif action != "start":
                return None
            if self.pausing or self.shutdown or self.gate or self.node or self.token:
                return {"state": "error", "message": "请先停止现有会话，并核对停车状态"}
            with self.quick:
                settings = self.settings.pop(instance, (True, False, "")) if action == "start" else (True, False, "")
                dry, confirm, code = settings or (True, False, "")
                valid = confirm and self._confirmed(instance, code)
                self.confirmations.clear()
            if settings is None or any(k in args for k in ("dry_run", "confirm", "confirmation_id")):
                return {"state": "error", "message": "请通过画布实例 config 保存启动参数"}
            if not dry and not valid:
                return {"state": "error", "message": "实机需要部署和现场授权、confirm=true 及本卡详情中的有效确认编号"}
            if getattr(self.ros, "executor_core", None) is None or getattr(self.ros, "ctx_core", None) is None:
                return {"state": "error", "message": "Core ROS 2 未就绪"}
            try:
                topic = input_topic(args)
                gate = TwistGate()
                self._subscribe(topic, gate)
            except Exception as exc:
                return {"state": "error", "message": str(exc)}
            self.vendor = {}
            self.worker_error = None
            if not dry:
                self.token = uuid4().hex
                if not self._request("open"):
                    failure = self.vendor
                    if failure.get("state") != "unknown" and not failure.get("close_required"):
                        self.token = None
                    closing = self.token is not None
                    result = self._close("error")
                    if closing:
                        # The close can have its own proof or failure. Do not
                        # replace it with the earlier open outcome.
                        result["close_result"] = self.vendor
                    return {**result, "state": "error", "message": failure.get("message", "厂家连接未就绪"),
                            "vendor": failure}
            # Include the entire activation millisecond in the discarded window.
            with self.quick:
                if self.pausing or self.interrupt_epoch != start_epoch:
                    # The interrupting stop/pause owns cleanup as soon as we release self.lock.
                    return {"state": "error", "message": "启动已被停车请求中断"}
                gate.sink.rearm(min_stamp_ms=int(time.time() * 1000) + 1)
                self.gate, self.topic, self.state = gate, topic, "running"
            if self.token:
                try:
                    threading.Thread(target=self._forward, args=(gate,), name="q1_servo_ipc", daemon=True).start()
                except Exception as exc:
                    self._cancel_frames()
                    self.topic = None
                    return {**self._close("error"), "state": "error", "message": f"启动速度转发线程失败 {exc}"}
            return self._status()
