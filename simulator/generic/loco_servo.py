"""One Navi body-twist stream into the local simulated world. No hardware bus."""

from __future__ import annotations

import json
import math
import time

from common.control import ControlSink, SCHEMA, Verdict
from simulator.generic.card_base import Card
from simulator.generic.world import ServoLeaseExpired

AXES = ("vx", "vy", "vz", "wx", "wy", "wz")
ZERO = (0.0,) * 6
# Simulation defaults, not measured timing bounds. Match the G1 watchdog.
# Navi's default lifetime is two periods (200 ms at 10 Hz), below this cap.
WATCHDOG_MS = 300
# actucore/plugins/navi/policy.py Config.max_obs_age_ms and plugin.py
# _capabilities(). The perception stream has its own, slower cadence.
MAX_OBS_AGE_MS = 500
NAVI_HZ = 10.0


def _wall_ms():
    return time.time_ns() // 1_000_000


def descriptor(motion: dict) -> dict:
    """Use loaded LocalBackend settings, including scenario overrides."""
    if not all(math.isfinite(v) and v > 0 for v in motion.values()):
        raise ValueError("仿真底盘限速、加速度、半径与步进频率须为正有限数")
    expected_hz = min(NAVI_HZ, motion["tick_hz"])
    lin, ang, radius = motion["max_lin"], motion["max_ang"], motion["radius"]
    return {
        "control_interface": SCHEMA, "mode": "twist", "dof": 6, "joint_names": list(AXES),
        "frame": "base_link", "units": {"linear": "m/s", "angular": "rad/s", "time": "s"},
        "groups": [
            {"name": "base_linear", "offset": 0, "count": 3, "unit": "m/s", "resource": "base"},
            {"name": "base_angular", "offset": 3, "count": 3, "unit": "rad/s", "resource": "base"},
        ],
        "limits": {
            "lower": [-lin, 0, 0, 0, 0, -ang], "upper": [lin, 0, 0, 0, 0, ang],
            "max_delta_per_step": [motion["accel"] / expected_hz, 1e-6, 1e-6, 1e-6, 1e-6,
                                   motion["ang_accel"] / expected_hz],
            "zero_immediate": True,
        },
        "footprint": {"shape": "circle", "radius": radius, "half_width": radius,
                      "half_length": radius, "front": radius, "rear": radius,
                      "turn_radius_m": radius, "source": "estimate"},
        "rate": {"source": "simulation_defaults", "expected_hz": expected_hz,
                 "max_hz": motion["tick_hz"], "watchdog_ms": WATCHDOG_MS,
                 "max_command_ttl_ms": WATCHDOG_MS, "max_obs_age_ms": MAX_OBS_AGE_MS},
        "force_torque": None,
    }


def _topic(args: dict) -> str:
    topics = args.get("input_topics", [])
    if not isinstance(topics, list) or len(topics) > 1:
        raise ValueError("只允许连接一路 control/velocity")
    topic = args.get("input_topic", topics[0] if topics else None)
    if (not isinstance(topic, str) or not topic.startswith("/") or topic != topic.strip()
            or (topics and topic != topics[0])):
        raise ValueError("请将 Navi 的 control/velocity 单路接入仿真底盘")
    if topic.casefold().endswith("/head_cmd"):
        raise ValueError("头部速度话题不能接入仿真底盘")
    return topic


def _check_declarations(frame: dict, interface: dict) -> None:
    """Producers may echo the descriptor periodically. Reject conflicting metadata
    on either layer before accepting a frame into the shared sink."""
    source = frame.get("source")
    if (not isinstance(source, str) or not source or source != source.strip()
            or not source.isprintable()):
        raise ValueError("速度来源须为非空字符串且首尾无空白")
    # Core head_cmd uses the same six-axis twist even on remapped topics.
    # Between descriptor echoes its producer suffix identifies pure head yaw.
    if source.casefold() == "head" or source.casefold().endswith("_head"):
        raise ValueError("头部速度指令不能驱动仿真底盘")
    expected = {
        "format": "control/velocity", "schema": SCHEMA, "resource": "base",
        "mode": interface["mode"], "control_mode": interface["mode"],
        "frame": interface["frame"], "frame_id": interface["frame"],
        "joint_names": interface["joint_names"], "axes": interface["joint_names"],
        "axis_names": interface["joint_names"],
    }
    layers = [frame]
    if "control_interface" in frame:
        echo = frame["control_interface"]
        if (not isinstance(echo, dict) or echo.get("control_interface") != SCHEMA
                or type(echo.get("dof")) is not int or echo["dof"] != interface["dof"]
                or "mode" not in echo or "joint_names" not in echo):
            raise ValueError("回传的动作空间不完整或不匹配")
        if "source" in echo and echo["source"] != source:
            raise ValueError("回传的 source 与速度帧来源不一致")
        layers.append(echo)
    for layer in layers:
        if "units" in layer:
            units = layer["units"]
            expected_units = interface["units"]
            if (not isinstance(units, dict) or not units or any(
                    key not in expected_units or value != expected_units[key] for key, value in units.items())):
                raise ValueError("速度流的 units 与仿真底盘声明不一致")
        groups = layer.get("groups", [])
        if not isinstance(groups, list) or any(
                not isinstance(g, dict) or g.get("resource", "base") != "base" for g in groups):
            raise ValueError("控制分组只能指向底盘")
        for key, value in expected.items():
            if key in layer and layer[key] != value:
                raise ValueError(f"速度流的 {key} 与仿真底盘声明不一致")


class LocoServoCard(Card):
    NAME = "loco_servo"
    KIND = "actuator"
    DESCRIPTION = "虚拟底盘速度伺服，接入 Navi 的前后速度和偏航角速度。默认空跑，仅限本地仿真。"
    TOPIC_IN = [{"format": "control/velocity", "desc": "Navi 底盘速度 (motus.control/1 twist)"}]
    RESOURCES = ["base"]
    HOOKS = {"on_interrupt_motion": {"action": "pause"}, "on_interrupt_all": {"action": "pause"}}
    ACTIONS = {"pause": ([], "仿真底盘暂停跟随并减速停车"), "resume": ([], "恢复接收新帧")}
    MODEL_ACTIONS = ("pause", "info")
    OPERATOR_ACTIONS = ("start", "stop", "resume")
    CONFIG_SCHEMA = {
        "type": "object", "properties": {
            "dry_run": {"type": "boolean", "scope": "instance", "default": True,
                        "title": "空跑模式", "description": "仅校验速度帧。关闭并重新启动项目后驱动虚拟底盘。"},
        },
    }

    def __init__(self, world, config, namespace, ros2=None):
        super().__init__(world, config, namespace, ros2)
        self._dry_run = True
        self._configured = None
        self._instance_id = None
        self._topic = ""
        self._paused = False
        self._session = None
        self._sink = None
        self._motion = None
        self._error = ""
        self._last = {}
        self._pending_remove = self._pending_destroy = None

    def get_tool(self) -> dict:
        tool = super().get_tool()
        schema = tool["inputSchema"]
        schema["x-is-dangerous"] = True
        # Only these two actions expand to model-callable functions in Core.
        schema["x-action-params"] = {k: schema["x-action-params"][k] for k in self.MODEL_ACTIONS}
        return tool

    def start(self):
        """DriverBundle startup does not subscribe. The canvas supplies the wire."""

    def stop(self):
        with self._lock:
            self._stop()
            if self._error:
                raise RuntimeError(self._error)

    def _brake(self, reason: str, *, release=False):
        if self._session:
            self.world.stop_servo(self._session, reason, release=release)
        if self._sink:
            self._sink.rebase(ZERO)

    def _stop(self):
        self._running = self._paused = False
        self._brake("停止伺服", release=True)
        self._session = self._sink = self._configured = None
        self._motion = None
        self._instance_id = None
        self._dry_run = True
        self._topic = ""
        self._error = self._close_subscription()

    def _close_subscription(self) -> str:
        """Invalidate callbacks first. A failed registration needs destruction
        only. If cleanup fails, stop can retry just the unfinished operations."""
        if self._node is not None:
            self._pending_remove = self._pending_destroy = self._node
            self._node = None
        errors = []
        if self._pending_remove is not None:
            try:
                self._ros2.executor_core.remove_node(self._pending_remove)
                self._pending_remove = None
            except Exception as exc:
                errors.append(f"移除订阅节点失败: {exc}")
        if self._pending_destroy is not None:
            try:
                self._pending_destroy.destroy_node()
                self._pending_destroy = None
            except Exception as exc:
                errors.append(f"销毁订阅节点失败: {exc}")
        return "，".join(errors)

    def dispatch(self, action: str, args: dict) -> dict:
        with self._lock:
            if action in ("config", "start") and (self._pending_remove is not None
                                                  or self._pending_destroy is not None):
                return {"state": "error", "message": self._error + "，请先重试停止", "adapter_ok": False}
            retrying_start = action == "start" and self._running
            note = ""
            try:
                if action == "config":
                    value = args.get("dry_run", True)
                    if not isinstance(value, bool):
                        # Reject before mutating a live session or its lease.
                        # Never reuse an idle instance's stale arming permission.
                        if not self._running:
                            self._configured = None
                        return {"state": "error", "message": "dry_run 只能填写布尔值，配置未生效",
                                "adapter_ok": False, "dry_run": self._dry_run}
                    if value and not self._dry_run:
                        self._brake("切回空跑", release=True)
                        self._session = None
                        self._dry_run = True
                    # Core replays saved config before start and other actions.
                    # Never arm a running subscription from config alone.
                    self._configured = (args.get("instance_id"), value)
                    return {"state": "configured", "dry_run": self._dry_run,
                            "next_start_dry_run": value}
                if action == "start":
                    self._start(args)
                elif action == "stop":
                    self._stop()
                elif action == "pause":
                    if not self._running:
                        if self._configured and not self._configured[1]:
                            note = "本次关闭空跑的配置已作废，请重新配置后启动。"
                        self._configured = None
                    self._paused = self._running
                    self._brake("暂停伺服")
                elif action == "resume":
                    if not self._running:
                        raise ValueError("请先在画布启动伺服")
                    self._sink.rearm(min_stamp_ms=_wall_ms() + 1)
                    self._paused = False
                elif action != "info":
                    return super().dispatch(action, args)
                result = self.info()
                if note:
                    result["message"] = note + result["message"]
                return result
            except Exception as exc:
                message = str(exc) or type(exc).__name__
                if retrying_start:
                    # A conflicting request never owned this subscription.
                    message += "，现有订阅保持不变，请先停止再重新配置"
                elif action in ("config", "start"):
                    self._stop()
                    if self._error:
                        message += "，" + self._error
                return {"state": "error", "message": message, "adapter_ok": False}

    def _start(self, args):
        topic = _topic(args)
        if self._running:
            if topic != self._topic or args.get("instance_id") != self._instance_id:
                raise ValueError("实例或话题与现有伺服订阅不匹配")
            if args.get("dry_run", self._dry_run) is not self._dry_run:
                raise ValueError("重复启动不能更改空跑模式")
            # Retain the exact lease, sequence numbers and paused/fault state.
            return
        if self._ros2 is None:
            raise ValueError("缺少 ROS 2 Core 上下文，无法接收速度流")
        motion = self.world.servo_limits()
        interface = descriptor(motion)
        self._dry_run = self._configured != (args.get("instance_id"), False)
        if "dry_run" in args:
            value = args["dry_run"]
            if not isinstance(value, bool) or (not value and self._dry_run):
                raise ValueError("关闭空跑须先在同一画布实例中配置 dry_run=false")
            self._dry_run = value
        self._configured = None
        # The callback runs before the sink returns the expiry deadline.
        # Only submit's successful Outcome carries both values and lease.
        self._sink = ControlSink(
            interface, lambda values, gripper: None,
            clock=self.world.servo_time_ms, wall_clock=_wall_ms,
            require_observation=True, future_tolerance_ms=0, max_ttl_ms=WATCHDOG_MS,
            require_live_lease=True, hold_on_command_expiry=True, reject_raw_bounds=True,
        )
        self._sink.rebase(ZERO)
        if not self._dry_run:
            self._session = self.world.acquire_servo(motion)
        self._subscribe(topic)
        self._instance_id = args.get("instance_id")
        self._topic = topic
        self._last = {}
        # Same-millisecond commands could have been queued before start.
        self._sink.rearm(min_stamp_ms=_wall_ms() + 1)
        self._motion = motion
        self._running = True

    def _subscribe(self, topic):
        from rclpy.node import Node
        from rclpy.qos import QoSProfile, ReliabilityPolicy
        from std_msgs.msg import String

        node = Node("sim_loco_servo", context=self._ros2.ctx_core)
        # Until add_node succeeds, rollback must destroy the orphan without
        # removing a node the executor never accepted.
        self._pending_destroy = node
        qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)
        node.create_subscription(String, topic, lambda msg: self._receive(node, msg), qos)
        executor = self._ros2.executor_core
        try:
            added = executor.add_node(node)
        except Exception:
            # rclpy inserts into the executor before setting node.executor.
            # A failure in the setter itself can leave a partially added node.
            try:
                attached = node in executor.get_nodes()
            except Exception:
                attached = getattr(node, "executor", None) is executor
            if attached:
                self._pending_remove = node
            raise
        if not added:
            raise RuntimeError("仿真伺服节点无法加入 Core 执行器")
        self._node = node
        self._pending_destroy = None

    def _fault(self):
        return self._error or (self._session.revoked if self._session else "")

    def _tick(self):
        # VirtualWorld enforces the exact lease before integrating. Synchronise
        # the sink's slew baseline before accepting the next command as well.
        if self._sink and (outcome := self._sink.tick()):
            self._brake(outcome.reason)
            self._last = {"verdict": outcome.verdict.value, "reason": outcome.reason}

    def _receive(self, node, msg):
        with self._lock:
            if node is not self._node or not self._running or self._paused or self._fault():
                return
            try:
                self._tick()
                frame = json.loads(msg.data)
                if not isinstance(frame, dict):
                    raise ValueError("底盘速度帧须为 JSON 对象")
                if (type(frame.get("seq")) is not int or frame["seq"] < 1
                        or type(frame.get("dof")) is not int):
                    raise ValueError("seq 须为正整数，dof 须为整数")
                if (type(frame.get("stamp_ms")) is not int
                        or type(frame.get("obs_stamp_ms")) is not int
                        or frame["obs_stamp_ms"] > frame["stamp_ms"]):
                    raise ValueError("时间戳无效或观测晚于指令")
                if frame.get("gripper") is not None:
                    raise ValueError("底盘不接收夹爪指令")
                _check_declarations(frame, self._sink.descriptor.raw)
                outcome = self._sink.submit(frame)
                self._last = {"source": frame["source"], "seq": frame["seq"], "verdict": outcome.verdict.value,
                              "reason": outcome.reason, "values": outcome.values,
                              "submitted_to_world": False}
                if not outcome.applied:
                    # A late or duplicate packet neither interrupts nor renews
                    # the last valid lease. Its own expiry still brakes via tick.
                    if outcome.verdict in (Verdict.REJECTED, Verdict.ABORTED):
                        self._brake(outcome.reason)
                    return
            except (ValueError, TypeError, OverflowError, RecursionError) as exc:
                self._last = {"verdict": "rejected", "reason": str(exc)}
                self._brake(str(exc))
                return
            if self._session:
                # Only a successful submit returns the remaining lease (which
                # can be shorter than ttl_ms). Never restart it on delivery.
                try:
                    self.world.drive_servo(self._session, outcome.values[0], outcome.values[5],
                                           outcome.expires_at_ms)
                    self._last["submitted_to_world"] = True
                except ServoLeaseExpired as exc:
                    # The world has already zeroed the target. Consume the sink
                    # deadline without clearing its replay or priority history.
                    self._sink.tick()
                    self._sink.rebase(ZERO)
                    self._last.update(verdict=Verdict.DROPPED.value, reason=str(exc))
                except Exception as exc:
                    self._error = str(exc) or type(exc).__name__
                    self._last.update(verdict="error", reason=self._error)
                    self._brake(self._error, release=True)

    def info(self) -> dict:
        with self._lock:
            self._tick()
            try:
                motion = self.world.servo_limits()
                interface = descriptor(motion)
                problem = ""
            except ValueError as exc:
                # Preserve inspection and stop even for an invalid scene.
                # Start performs the same validation and refuses to subscribe.
                interface = None
                problem = str(exc) or "无法获取仿真底盘参数"
            if self._running and (interface is None or self._motion != motion):
                self._error = problem or "场景限值已改变，请重新启动项目"
                self._brake(self._error, release=True)
            # Core negotiates *before* replaying this instance's saved config.
            # Idle dry_run is a safe default, not a promise about a future start.
            if interface and self._running and self._dry_run:
                interface["dry_run"] = True
            state = "paused" if self._paused else "running" if self._running else "idle"
            return {"state": "error" if self._fault() else state, "message": self._fault() or problem,
                    "dry_run": self._dry_run, "control_interface": interface,
                    "topic_in": [dict(self.TOPIC_IN[0], topic=self._topic)] if self._topic else [],
                    "last": self._last, "sink": self._sink.stats() if self._sink else None}
