"""Read-only Navi wiring and telemetry diagnostics. No command transport."""

from copy import deepcopy
import json
import re
import threading
import time

from . import ControlSink, SCHEMA, Verdict

_ZERO = (0.0,) * 6
_MAX_CLOSE_ATTEMPTS = 3
# ActuCore plugins/navi/plugin.py::_command_message names its base stream
# with the card prefix. The head stream and other producers are not accepted.
_NAVI_SOURCE = "mcp__actucore__navi"


class _RollbackFailed(RuntimeError):
    """Registration failed and cleanup still owns the subscription."""

    def __init__(self, close):
        super().__init__("Core subscription rollback failed")
        self.close = close


def _detach_node(executor, node, members):
    # A wake can fail after removal. If the executor exposes its membership,
    # check it even when remove_node returned normally.
    try:
        removed = executor.remove_node(node)
    except Exception:
        if not callable(members) or node in members():
            raise
        return
    retained = node in members() if callable(members) else removed is False
    if retained:
        raise RuntimeError("Core executor retained subscription")


def _node_destroyed(node):
    # destroy_node can raise from its final executor wake, after destroying
    # the node. Only the actual node handle can confirm this on an exception.
    try:
        from rclpy.exceptions import InvalidHandle
    except ImportError:
        return False
    try:
        with node.handle:
            pass
    except InvalidHandle:
        return True
    except Exception:
        return False
    return False


def ros_subscription(executor, context=None):
    """Use only with the driver's Core executor, never the body DDS context."""
    def subscribe(topic, receive):
        if executor is None:
            raise RuntimeError("Core executor unavailable")
        from rclpy.node import Node
        from rclpy.qos import QoSProfile, ReliabilityPolicy
        from std_msgs.msg import String

        ctx = context if context is not None else getattr(executor, "context", None)
        members = getattr(executor, "get_nodes", None)
        node = Node(f"navi_preview_{id(receive)}", context=ctx)
        detached, destroyed = True, False

        def close():
            nonlocal detached, destroyed
            # Retry only unfinished steps, never double-destroy a node.
            try:
                if not detached:
                    _detach_node(executor, node, members)
                    detached = True
            finally:
                if not destroyed:
                    try:
                        if node.destroy_node() is False:
                            raise RuntimeError("Core node destruction refused")
                    except Exception:
                        if not _node_destroyed(node):
                            raise
                    destroyed = True

        try:
            qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)
            node.create_subscription(String, topic, lambda msg: receive(msg.data), qos)
            detached = False  # add_node may raise after insertion.
            accepted = executor.add_node(node)
            if accepted is False or (callable(members) and node not in members()):
                raise RuntimeError("Core executor refused subscription")
        except Exception:
            try:
                close()
            except Exception as exc:
                raise _RollbackFailed(close) from exc
            raise
        return close
    return subscribe


def _interface(lateral, footprint):
    # Fixed diagnostic policy envelope, deliberately not hardware ratings.
    # Keep Core's 300 ms command cap and the Navi default 500 ms observation
    # budget for comparing wiring across models. Neither measures braking.
    # Never copy these diagnostic limits into a live actuator descriptor.
    watchdog_ms = 300
    upper = [0.5, 0.3 if lateral else 0.0, 0.0, 0.0, 0.0, 0.75]
    interface = {
        "control_interface": SCHEMA, "mode": "twist", "dof": 6,
        "joint_names": ["vx", "vy", "vz", "wx", "wy", "wz"],
        "units": {"linear": "m/s", "angular": "rad/s", "time": "s"},
        "limits": {"lower": [-v for v in upper], "upper": upper,
                   "max_delta_per_step": [0.1, 0.1, 1, 1, 1, 0.15],
                   "zero_immediate": True},
        "groups": [{"name": "base", "offset": 0, "count": 6, "resource": "base"}],
        "frame": "base_link", "force_torque": None,
        "rate": {"max_hz": 20, "expected_hz": 10, "watchdog_ms": watchdog_ms,
                 "max_command_ttl_ms": watchdog_ms, "max_obs_age_ms": 500},
        "dry_run": True, "physical_output": False, "limits_source": "preview_policy",
    }
    if footprint:
        interface["footprint"] = deepcopy(footprint)
    return interface


def _topic(args):
    topics = args.get("input_topics", [])
    if not isinstance(topics, list) or len(topics) > 1:
        return None
    single = args.get("input_topic")
    topic = topics[0] if topics else single
    if single is not None and single != topic:
        return None
    if (isinstance(topic, str) and len(topic) <= 240
            and re.fullmatch(r"(/[a-zA-Z_][a-zA-Z_0-9]*)+", topic)):
        return topic
    return None


def _error(message):
    return {"ok": False, "state": "error", "message": message,
            "dry_run": True, "physical_output": False}


def _matches_base(metadata, interface):
    # Port 0 can carry head-only yaw with the same source and topic as a base.
    # Older base messages have no target tags. Check every explicit declaration.
    declarations = [metadata]
    if "groups" in metadata:
        groups = metadata["groups"]
        if not isinstance(groups, list) or len(groups) != 1 or not isinstance(groups[0], dict):
            return False
        group = groups[0]
        for key, expected in interface["groups"][0].items():
            if key in group and (type(group[key]) is not type(expected) or group[key] != expected):
                return False
        declarations.append(group)
    for item in declarations:
        if "units" in item:
            # Twist descriptors may omit the standalone time unit. Both
            # velocity units must still be explicit and agree on every echo.
            units = item["units"]
            expected = interface["units"]
            if units != expected and units != {k: expected[k] for k in ("linear", "angular")}:
                return False
        if (item.get("format", "control/velocity") != "control/velocity"
                or item.get("resource", "base") != "base"
                or item.get("frame_id", "base_link") != "base_link"
                or any(item[key] != interface[key]
                       for key in ("mode", "dof", "joint_names", "frame")
                       if key in item)):
            return False
    return True


class NaviPreview:
    """A receive-only monitor. There is intentionally no SDK or live-mode hook."""

    PREFIX = "loco_servo"

    def __init__(self, model, *, subscribe, feedback, lateral=False, footprint=None):
        self._model = model
        self._subscribe = subscribe
        self._feedback = feedback
        self._interface = _interface(lateral, footprint)
        self._lifecycle = threading.Lock()
        self._lock = threading.Lock()
        self._session = self._close = self._sink = None
        self._closed = False
        self._lost = False
        self._close_attempts = 0
        self._paused = False
        self._topic = self._reason = ""
        self._preview = _ZERO
        self._accepted = self._rejected = self._dropped = 0
        self._last_drop_reason = ""

    def get_tool(self):
        return {
            "name": self.PREFIX, "type": "actuator", "multiInstance": False,
            "description": f"{self._model} 底盘速度联调（只读）。Navi 的 cmd 仅连接本卡，"
                           "不要并接实动卡。用 info 对照限步预览和设备反馈。本卡不能运动或制动。",
            "inputSchema": {
                "type": "object",
                "properties": {
                    "action": {"type": "string", "enum": ["start", "stop", "pause", "resume", "info"]},
                    "input_topic": {"type": "string", "description": "Navi 的 cmd 话题"},
                    "input_topics": {"type": "array", "maxItems": 1, "items": {"type": "string"},
                                     "description": "画布的单路接线回显，须与 input_topic 一致"},
                },
                "required": ["action"],
                # An undeclared resource would block even unrelated physical actions.
                "x-resource": ["base_preview"],
                # Only Canvas knows the topic needed to start or restore a subscription.
                "x-action-params": {
                    "pause": {"params": [], "description": "暂停预览"},
                    "resume": {"params": [], "description": "恢复预览，等待新的速度帧"},
                    "info": {"params": [], "description": "读取预览状态和已有反馈"},
                },
                "x-hooks": {"on_interrupt_motion": {"action": "pause"},
                            "on_interrupt_all": {"action": "pause"}},
            },
            "topic_in": [{"format": "control/velocity", "desc": "Navi 底盘速度（仅预览）"}],
        }

    def start(self):
        # The bundle starts before Canvas wiring exists.
        pass

    def stop(self):
        with self._lifecycle:
            self._closed = True
            self._disconnect()

    def dispatch(self, action, args):
        if action == "info":
            # Vendor snapshots may take their own locks. Keep them outside both
            # locks, then account for any deadline crossed while reading them.
            try:
                feedback = self._feedback()
                if not isinstance(feedback, dict):
                    raise ValueError("expected a feedback object")
                json.dumps(feedback, allow_nan=False)
            except Exception as exc:
                feedback = {"available": False, "reason": type(exc).__name__}
            with self._lock:
                return {**self._summary(), "feedback": feedback}
        with self._lifecycle:
            if action == "stop":
                return self._disconnect()
            if self._closed:
                return _error("驱动正在关闭")
            if not isinstance(args, dict) or args.get("dry_run", True) is not True:
                return _error("仅支持只读预览")
            if self._close_attempts and action in ("start", "pause", "resume"):
                return _error(self._reason)
            if action == "start":
                return self._connect(_topic(args))
            if action in ("pause", "resume"):
                with self._lock:
                    if self._session is None or self._lost:
                        return _error("请先接线并启动预览")
                    if action == "pause":
                        self._paused = True
                        self._clear("paused")
                    elif self._paused:
                        self._paused = False
                        self._sink.rearm(min_stamp_ms=time.time_ns() // 1_000_000)
                        self._clear("waiting")
                    return self._summary()
            return _error("不支持该操作")

    def _summary(self):
        # The only observable output is this snapshot. No refresh thread,
        # retained nonzero publisher or hidden SDK call exists.
        if self._sink and not self._paused and not self._lost:
            self._sink.tick()
        state = "idle" if self._session is None else "paused" if self._paused else "ready"
        bound = [{"topic": self._topic, "format": "control/velocity"}] if self._topic and not self._lost else []
        return {"ok": not self._lost, "state": "error" if self._lost else state,
                "topic_in": bound, "input_topic": self._topic,
                "dry_run": True, "physical_output": False,
                "control_interface": deepcopy(self._interface), "preview": list(self._preview),
                "accepted": self._accepted, "rejected": self._rejected, "reason": self._reason,
                "dropped": self._dropped, "last_drop_reason": self._last_drop_reason}

    def _connect(self, topic):
        if not topic:
            return _error("请连接唯一的 Navi cmd 绝对话题")
        with self._lock:
            if self._lost:
                return _error("订阅异常，请先停止并清理订阅")
            if self._session is not None:
                if self._topic == topic:
                    return self._summary()
                return _error("请先停止预览再换线")
        session = object()
        lost = threading.Event()

        def receive(raw):
            if raw is None:
                lost.set()
            self._receive(session, raw)

        try:
            close = self._subscribe(topic, receive)
            if not callable(close):
                raise TypeError("subscription requires cleanup")
        except _RollbackFailed as exc:
            return self._cleanup_failed(exc.close, exc.__cause__)
        except TimeoutError:
            return _error("订阅初始化超时（TimeoutError），请检查 Core 订阅进程及 DDS 就绪日志")
        except Exception as exc:
            return _error(f"订阅失败（{type(exc).__name__}）")
        with self._lock:
            if not lost.is_set():
                self._close = close
                self._session = session
                self._topic = topic
                self._accepted = self._rejected = self._dropped = 0
                self._last_drop_reason = ""
                self._reset()
                return self._summary()
        with self._lock:
            self._close = close
        result = self._disconnect()
        if result["state"] == "error":
            return result
        return _error("初始化期间订阅断开")

    def _cleanup_failed(self, close, exc):
        with self._lock:
            self._close = close
            self._lost = True
            self._close_attempts += 1
            hint = ("请先停止并清理订阅（stop）" if self._close_attempts < _MAX_CLOSE_ATTEMPTS
                    else "已停止重试并禁止重新接线，请确认安全且获授权后重启驱动")
            self._reason = (f"订阅清理失败，未确认释放（{type(exc).__name__}，"
                            f"{self._close_attempts}/{_MAX_CLOSE_ATTEMPTS}），{hint}")
            return _error(self._reason)

    def _disconnect(self):
        with self._lock:
            if self._close_attempts >= _MAX_CLOSE_ATTEMPTS:
                return _error(self._reason)
            close = self._close
            self._session = self._sink = None
            self._topic = ""
            self._paused = False
            self._preview = _ZERO
            self._lost = close is not None
            if close is not None:
                self._reason = "正在清理旧订阅"
        if close is not None:
            try:
                if close() is False:
                    raise RuntimeError("subscription close refused")
            except Exception as exc:
                return self._cleanup_failed(close, exc)
        with self._lock:
            self._close = None
            self._close_attempts = 0
            self._lost = False
            self._reason = ""
            return self._summary()

    def _reset(self):
        self._sink = ControlSink(
            self._interface, apply=self._show, on_watchdog=lambda: self._clear("expired"),
            on_abort=lambda: self._clear("watchdog"), hold_on_command_expiry=True,
            max_ttl_ms=self._interface["rate"]["max_command_ttl_ms"],
            future_tolerance_ms=0, require_observation=True, require_live_lease=True,
            reject_raw_bounds=True,
            min_stamp_ms=time.time_ns() // 1_000_000,
        )
        self._clear("waiting")

    def _clear(self, reason):
        self._preview = _ZERO
        self._reason = reason
        self._sink.rebase(_ZERO)

    def _show(self, values, _gripper):
        self._preview = values
        self._reason = ""

    def _receive(self, session, raw):
        with self._lock:
            if self._session is not session or self._lost:
                return
            if raw is None:
                self._lost = True
                self._clear("subscription lost")
                return
            if self._paused:
                return
            self._sink.tick()
            try:
                if not isinstance(raw, str) or len(raw) > 65536:
                    raise ValueError
                message = json.loads(raw)
                if not isinstance(message, dict):
                    raise ValueError
                if message.get("source") != _NAVI_SOURCE:
                    self._rejected += 1
                    self._clear(f"Navi 来源不匹配，底盘预览要求 {_NAVI_SOURCE}")
                    return
                if "gripper" in message:
                    raise ValueError
                # Normal twists carry mode and dof. The optional descriptor
                # echo and any extra metadata must not contradict the wire.
                echo = message.get("control_interface", {})
                if not isinstance(echo, dict) or echo.get("control_interface", SCHEMA) != SCHEMA:
                    raise ValueError
                if not _matches_base(message, self._interface) or not _matches_base(echo, self._interface):
                    raise ValueError
                if (type(message.get("seq")) is not int or message["seq"] < 0
                        or message.get("obs_stamp_ms") > message.get("stamp_ms")):
                    raise ValueError
                result = self._sink.submit(message)
                if result.applied:
                    self._accepted += 1
                    return
                if result.verdict is Verdict.DROPPED:
                    # tick() still expires the last valid frame on its own
                    # deadline. Network loss neither clears nor renews it.
                    self._dropped += 1
                    self._last_drop_reason = result.reason[:160]
                    return
                reason = result.reason[:160]
            except (TypeError, ValueError, OverflowError, RecursionError):
                reason = "invalid Navi command"
            self._rejected += 1
            self._clear(reason)
