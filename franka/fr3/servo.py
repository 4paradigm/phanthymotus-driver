"""FR3 continuous and synchronized control. Each lease owns both native sessions."""

from __future__ import annotations

import copy
import json
import logging
import math
import re
import threading
import time
from collections import deque
from concurrent.futures import ThreadPoolExecutor
from dataclasses import dataclass, field

from common.control import ControlSink, Outcome, Verdict
from common.control.descriptor import SYNC_SCHEMA
from common.vendor_runtime import action_schema, tool
from franka.fr3.arm_ips import mapping
from franka.fr3.device import FrankaPlugin, JOINT_NAMES as ARM_NAMES
from franka.fr3.gripper_hardware import GripperSession
from franka.fr3.servo_hand import ContinuousHand, GRASP_OFF, GRASP_ON, HAND_OPEN, HAND_SPEED, HAND_TOLERANCE
from franka.fr3.servo_reset import RESET_PROPERTIES, reset_to_work
from hardware import JOINT_LOWER, JOINT_MARGIN, JOINT_UPPER, SessionManager, TERMINAL_STATUSES


log = logging.getLogger(__name__)
JOINT_NAMES = (*ARM_NAMES, "fr3_gripper")
LOWER = tuple(q + JOINT_MARGIN for q in JOINT_LOWER)
UPPER = tuple(q - JOINT_MARGIN for q in JOINT_UPPER)
HZ, WATCHDOG_MS = 14.0, 500
FUTURE_TOLERANCE_MS = 50
ARM_SPEED, ARM_TOLERANCE = 1.45, math.radians(.1)
SERVO_SETTINGS = {
    "mode": dict(type="string", enum=["continuous", "sync_chunk"], default="continuous", title="执行模式"),
    "expected_hz": dict(type="number", minimum=5, maximum=100, default=15, title="连续控制频率 (Hz)"),
    "max_speed_rad_s": dict(type="number", minimum=.05, maximum=ARM_SPEED, default=.6, title="连续关节限速 (rad/s)"),
    "max_obs_age_ms": dict(type="integer", minimum=200, maximum=15000, default=5000, title="连续观测有效期 (ms)"),
    "watchdog_ms": dict(type="integer", minimum=100, maximum=5000, default=WATCHDOG_MS, title="连续看门狗 (ms)"),
}
# The native TIMED backend adds a one-second stationary lead and requires
# another two seconds of timeout margin for physical settling.
TIMED_LEAD, SETTLE_MARGIN = 1., 2.
SHUTDOWN_GRACE_S = 3.5
INPUT_FORMAT, STATE_FORMAT = "control/joint", "state/joint"
READY_FORMAT, RECEIPT_FORMAT = "sync/ready", "sync/receipt"
TOPIC = re.compile(r"(?:/[A-Za-z_][A-Za-z0-9_]*)+")


def _settings(selection):
    values = {k: selection.get(k, spec["default"]) for k, spec in SERVO_SETTINGS.items()}
    if values["mode"] not in SERVO_SETTINGS["mode"]["enum"]:
        raise ValueError("mode must be continuous or sync_chunk")
    for key, spec in SERVO_SETTINGS.items():
        if key == "mode":
            continue
        value = values[key]
        types = (int,) if spec["type"] == "integer" else (int, float)
        if type(value) not in types or not spec["minimum"] <= value <= spec["maximum"]:
            raise ValueError(f"{key} must be a {spec['type']} in [{spec['minimum']}, {spec['maximum']}]")
    return values


def build_descriptor(namespace="franka", instance_id="servo", **settings):
    cfg = _settings(settings)
    sync = cfg["mode"] == "sync_chunk"
    rate = (dict(max_hz=HZ, expected_hz=HZ, watchdog_ms=WATCHDOG_MS, max_obs_age_ms=500) if sync else
            dict(max_hz=100, expected_hz=cfg["expected_hz"], watchdog_ms=cfg["watchdog_ms"],
                 max_obs_age_ms=cfg["max_obs_age_ms"]))
    descriptor = {
        "control_interface": "motus.control/1", "mode": "joint_position", "dof": 8,
        "joint_names": list(JOINT_NAMES),
        "units": {"angle": "rad", "gripper": "normalized", "time": "s"},
        "groups": [{"name": name, "offset": offset, "count": count,
                    "mode": "joint_position", "resource": name,
                    "unit": "rad" if name == "arm" else "normalized"}
                   for name, offset, count in (("arm", 0, 7), ("gripper", 7, 1))],
        "limits": {"lower": [*LOWER, 0.], "upper": [*UPPER, 1.],
                   "max_velocity": [ARM_SPEED if sync else cfg["max_speed_rad_s"]] * 7 + [20.],
                   "max_delta_per_step": [.1 if sync else .25] * 7 + [1.]},
        "rate": rate,
        "force_torque": None, "urdf_ref": "model",
    }
    if sync:
        prefix = f"/{namespace.strip('/') or 'franka'}/{instance_id.replace('-', '_')}"
        descriptor["sync_chunk"] = {
            "schema": SYNC_SCHEMA, "ready_topic": prefix + "/sync/ready",
            "receipt_topic": prefix + "/sync/receipt", "max_infer_wait_ms": 5000,
            "max_state_drift": [.03] * 7 + [.05], "max_exec_steps": 50, "chunk_deadline_ms": 45_000,
        }
    return descriptor


def _in_bounds(q):
    return (isinstance(q, (tuple, list)) and len(q) == 7
            and all(type(value) in (float, int) and lo <= value <= hi
                    for value, lo, hi in zip(q, LOWER, UPPER)))


def _stationary(arm):
    dq = arm.get("dq", ())
    return (arm.get("robot_mode") == 1 and isinstance(dq, (list, tuple)) and len(dq) == 7
            and all(type(v) in (int, float) and abs(v) <= .02 for v in dq))


def _stable_width(previous, current):
    return (previous is not None and 0 < current[0] - previous[0] < WATCHDOG_MS * 1_000_000
            and abs(current[1] - previous[1]) <= HAND_TOLERANCE)


def _plan(q_d, hand, points):
    """Interpolate each accepted point with C2 rest-to-rest Bernstein segments."""
    if not _in_bounds(q_d):
        raise ValueError("Desired arm starting pose is outside the FR3 margin")
    segments, hand_targets = [], []
    previous, end = tuple(q_d), 0.
    grasped, width = hand["is_grasped"], max(0., hand["width"])
    opening = min(HAND_OPEN, hand["max_width"])
    for *joint, closure in points:
        goal = tuple(joint)
        grasp = closure > GRASP_OFF if grasped else closure >= GRASP_ON
        target = 0. if grasp else opening
        hand_target = None
        if grasp != grasped or (not grasp and abs(target - width) > HAND_TOLERANCE):
            hand_target = (grasp, target)
        distance = max(abs(a - b) for a, b in zip(previous, goal))
        # The derivative hull for [p,p,p,q,q,q] is bounded by 5d/T,
        # 20d/T² and 120d/T³. Native also checks position-dependent FCI velocity.
        duration = max(1 / HZ, 5 * distance / ARM_SPEED,
                       math.sqrt(20 * distance / 9.9), (120 * distance / 4900) ** (1 / 3))
        if hand_target is not None:
            # Releasing a grasp may start anywhere in the calibrated opening range.
            travel = opening if grasped else abs(width - target)
            duration = max(duration, travel / HAND_SPEED + 2 / HZ)
        hand_targets.append((end, hand_target))
        end += duration
        segments.append((end, (previous,) * 3 + (goal,) * 3))
        previous, grasped, width = goal, grasp, target if hand_target else width
    return segments, hand_targets, (grasped, target)


@dataclass
class _Sample:
    arm: dict
    hand: dict
    stamps: tuple[int, int]
    captures: tuple[int, int]
    hand_started: int
    values: list[float]


@dataclass
class _Execution:
    token: object
    goal: tuple
    hand_targets: deque
    final_hand_target: tuple
    after_wall: int
    after_capture: int
    deadline: int
    expires: float
    arm_id: str | None = None
    hand_id: str | None = None
    hand_target: tuple | None = None
    hand_after: int = 0
    arm_running: float | None = None
    settled_sample: tuple[int, float] | None = None


@dataclass
class _Run:
    ip: str
    side: str | None
    owner: object
    input_topic: str
    descriptor: dict
    enabled_after: int
    blocked: threading.Event = field(default_factory=threading.Event)
    arm: object = None
    hand: object = None
    continuous_hand: ContinuousHand | None = None
    servo_id: str | None = None
    last_warn_at: float = -math.inf
    sink: ControlSink | None = None
    node: object = None
    publishers: dict = field(default_factory=dict)
    points: list = field(default_factory=list)
    identity: tuple | None = None
    expires: float = 0.
    execution: _Execution | None = None
    last_stamp: int = 0
    last_captures: tuple[int, int] = (0, 0)
    stop_after: tuple[int, int] | None = None
    stop_arm_id: str | None = None
    stop_hand_id: str | None = None
    stop_fault: bool = False
    pending_aborts: int = 0
    stop_sample: tuple | None = None
    close_deadline: float | None = None
    error: str | None = None
    receipts: tuple | None = None
    last_receipt_at: float = 0.


@dataclass
class _Card:
    lock: object = field(default_factory=threading.RLock)
    selection: dict = field(default_factory=dict)
    run: _Run | None = None
    epoch: int = 0
    pending_halts: int = 0
    confirmed_endpoint: tuple[str, str | None] | None = None
    stop_error: str | None = None


class FrankaServoPlugin:
    PREFIX = "servo"

    def __init__(self, config, namespace="franka", ros2=None, *, manager=None,
                 gripper_manager=None, discovery=None, controller_configuration=None,
                 wall_clock=time.time, monotonic_clock=time.monotonic):
        self._namespace = namespace.strip("/") or "franka"
        self._ros2 = ros2
        self._manager = manager if manager is not None else SessionManager()
        self._hand_manager = (gripper_manager if gripper_manager is not None
                              else SessionManager(session_factory=GripperSession))
        self._discovery = discovery
        self._controller = controller_configuration
        self._wall, self._mono = wall_clock, monotonic_clock
        self._lock = threading.Lock()
        self._cards = {}
        self._closed = False
        self._fields = ("arm",) if self._controller is not None else ("robot_ip", "manual_robot_ip")
        self._defaults = {key: config[key] for key in self._fields if key in config} | _settings(config)
        self._fields += tuple(SERVO_SETTINGS)

    def _wall_ms(self):
        return int(self._wall() * 1000)

    def get_tools(self):
        schema = action_schema({"pause": ([], "Stop the FR3 arm and Hand."),
                                "resume": ([], "Resume accepting fresh commands."),
                                "reset_to_work": (["confirm_motion", *RESET_PROPERTIES],
                                                  "Move to the work pose while idle or paused.")},
                               {**RESET_PROPERTIES, "confirm_motion": {"type": "boolean", "const": True},
                                "input_topic": {"type": "string"},
                                "input_topics": {"type": "array", "items": {"type": "string"}, "minItems": 1}})
        schema.update({"x-is-dangerous": True, "x-resource": ["arm", "gripper"],
                       "x-hooks": {event: {"action": "pause"} for event in
                                   ("on_interrupt_motion", "on_interrupt_all")}})
        if self._controller is not None:
            properties = {"arm": {"type": "string", "enum": ["left", "right"], "scope": "instance"}}
        else:
            robots = self._discovery.snapshot()["robots"] if self._discovery is not None else []
            with self._lock:
                configured = {s.get("robot_ip") for s in
                              (self._defaults, *(card.selection for card in self._cards.values()))}
            options = {robot["ip"]: robot["label"] for robot in robots}
            for ip in sorted(ip for ip in configured if isinstance(ip, str) and ip not in ("", "__manual__")):
                options.setdefault(ip, ip)
            options["__manual__"] = "手动输入 IP"
            properties = {"robot_ip": {"type": "string", "title": "机械臂", "scope": "instance",
                                       "x-sensitive": True, "oneOf": [dict(const=ip, title=label)
                                                                       for ip, label in options.items()]},
                          "manual_robot_ip": {"type": "string", "scope": "instance", "x-sensitive": True,
                                              "advanced": True, "title": "手动 IP"}}
        properties["confirm_motion"] = {"type": "boolean", "scope": "instance", "default": False,
                                        "title": "确认允许 Servo 运动"}
        properties.update({key: dict(copy.deepcopy(spec), scope="instance") for key, spec in SERVO_SETTINGS.items()})
        definition = tool(self.PREFIX, "actuator", "FR3 七轴与夹爪连续伺服或同步块控制。", schema,
                          topic_in=[{"format": INPUT_FORMAT}], topic_out=[{"format": STATE_FORMAT}])
        definition.update(multiInstance=True, configSchema={"type": "object", "properties": properties,
                                                              "required": [self._fields[0]]})
        return [definition]

    def start(self):
        # Only the canvas start action with explicit confirmation acquires either endpoint.
        pass

    def _describe(self, key, card):
        run = card.run
        descriptor = (copy.deepcopy(run.descriptor) if run else
                      build_descriptor(self._namespace, key, **{**self._defaults, **card.selection}))
        topics = self._topics(key, descriptor)
        if run is None:
            state = "error" if card.stop_error else "idle"
        else:
            state = ("error" if run.stop_fault else "stopping" if run.close_deadline is not None or run.stop_after
                     else "paused" if run.blocked.is_set() else "running")
        return {"state": state, "paused": bool(run and run.blocked.is_set()),
                "mode": "sync_chunk" if "sync_chunk" in descriptor else "continuous",
                "input": run.input_topic if run else "",
                "topic_in": [{"format": INPUT_FORMAT, "topic": run.input_topic}] if run else [{"format": INPUT_FORMAT}],
                "topic_out": [{"topic": topics[STATE_FORMAT], "format": STATE_FORMAT}],
                "control_interface": descriptor, "control_descriptor": descriptor,
                "error": run.error if run else card.stop_error}

    def _topics(self, key, descriptor):
        topics = {STATE_FORMAT: f"/{self._namespace}/{key.replace('-', '_')}/state/joint"}
        if sync := descriptor.get("sync_chunk"):
            topics.update({READY_FORMAT: sync["ready_topic"], RECEIPT_FORMAT: sync["receipt_topic"]})
        return topics

    def _selected(self, selection, *, connect=False):
        if self._controller is not None:
            side = selection.get("arm")
            if side not in (None, "left", "right") or (connect and side is None):
                raise ValueError("Select arm=left or arm=right")
            return (mapping(self._controller.snapshot()[1])[side] if connect else None), side
        ip = FrankaPlugin._validate(selection).get("robot_ip")
        if connect and not ip:
            raise ValueError("Select a Franka controller IP before start")
        return ip, None

    def call_tool(self, name, args):
        return self.dispatch(args.get("action", name), {**args, "_tool_name": name})

    def dispatch(self, action, args):
        if args.get("_tool_name", self.PREFIX) != self.PREFIX:
            return None
        if action not in ("start", "config", "info", "pause", "resume", "stop", "reset_to_work"):
            return None
        key = args.get("instance_id")
        concrete_instance = key is not None and key != ""
        supplied = {k: args[k] for k in self._fields if k in args}
        invalid_confirm = "confirm_motion" in args and type(args["confirm_motion"]) is not bool
        if not concrete_instance and action == "config":
            try:
                if invalid_confirm:
                    raise ValueError("confirm_motion must be a boolean")
                with self._lock:
                    selection = {**self._defaults, **supplied}
                    _settings(selection)
                    self._selected(selection)
                    self._defaults = selection
            except (RuntimeError, ValueError) as exc:
                return {"state": "error", "adapter_ok": False, "message": str(exc)}
            return {"state": "configured"}
        if not key and action in ("pause", "stop"):
            with self._lock:
                cards = list(self._cards.items())
                for _, card in cards:
                    self._gate_halt(card)
            return {"state": "stopping", "instances": self._halt_all(cards, action)}
        try:
            key = FrankaPlugin._instance_id({"instance_id": self.PREFIX if key is None else key})
        except ValueError as exc:
            return {"state": "error", "adapter_ok": False, "message": str(exc)}
        with self._lock:
            if any(other != key and other.replace("-", "_") == key.replace("-", "_")
                   for other in self._cards):
                return {"state": "error", "adapter_ok": False,
                        "message": "instance_id collides with another card's DDS topic"}
            card = self._cards.setdefault(key, _Card())
            if action in ("pause", "stop"):
                self._gate_halt(card)
            epoch = card.epoch
            defaults = self._defaults.copy()
        if action in ("pause", "stop"):
            return self._halt(key, card, action)
        with card.lock:
            if action in ("config", "start", "reset_to_work"):
                selection = {**defaults, **card.selection, **supplied}
                try:
                    if invalid_confirm:
                        raise ValueError("confirm_motion must be a boolean")
                    _settings(selection)
                    if card.run is not None and selection != card.selection:
                        raise ValueError("Stop Servo before changing its configuration")
                    self._selected(selection)
                    if action == "reset_to_work":
                        if args.get("confirm_motion") is not True:
                            raise ValueError("reset_to_work requires confirm_motion=true")
                        run = card.run
                        if card.stop_error or (run and (not run.blocked.is_set() or run.stop_after is not None
                                                       or run.stop_fault or run.close_deadline is not None)):
                            raise RuntimeError("reset_to_work requires idle or a confirmed paused Servo")
                        result = reset_to_work(self, card, selection, args, epoch)
                        return {**self._describe(key, card), **result}
                    if action == "start":
                        self._open(key, card, selection, args, epoch, concrete_instance)
                    elif args.get("confirm_motion") is True:
                        card.confirmed_endpoint = self._selected(selection, connect=True)
                    elif (args.get("confirm_motion") is False or
                          (card.confirmed_endpoint is not None and
                           self._selected(selection, connect=True) != card.confirmed_endpoint)):
                        card.confirmed_endpoint = None
                except (RuntimeError, ValueError, OSError) as exc:
                    if action == "config":
                        card.confirmed_endpoint = None
                    return {"state": "error", "adapter_ok": False, "message": str(exc)}
                card.selection = selection
            elif action == "resume" and card.run:
                run = card.run
                with self._lock:
                    if (self._closed or card.epoch != epoch or card.pending_halts or
                            run.close_deadline is not None or run.stop_fault or run.stop_after):
                        return {"state": "error", "message": "Wait for confirmed stop before resume"}
                    run.enabled_after = self._wall_ms()
                    run.error = None
                    run.blocked.clear()
            return self._describe(key, card)

    def _open(self, key, card, selection, args, epoch, concrete_instance):
        if args.get("confirm_motion") is False or (
                "confirm_motion" not in args and (not concrete_instance or card.confirmed_endpoint is None)):
            raise ValueError("confirm_motion=true is required")
        topic = args.get("input_topic")
        if "input_topics" in args:
            topics = args["input_topics"]
            if (not isinstance(topics, list) or not topics or
                    not all(isinstance(item, str) and TOPIC.fullmatch(item) for item in topics)):
                raise ValueError("input_topics must be a nonempty list of absolute ROS topics")
            if "input_topic" in args and topic != topics[0]:
                raise ValueError("input_topic conflicts with input_topics[0]")
            topic = topics[0]
        if not isinstance(topic, str) or not TOPIC.fullmatch(topic):
            raise ValueError("An absolute control/joint input_topic is required")
        if card.run is not None:
            raise RuntimeError("Stop the existing Servo before starting again")
        descriptor = build_descriptor(self._namespace, key, **selection)
        if topic in self._topics(key, descriptor).values():
            raise ValueError("Servo input and feedback topics must be different")
        ip, side = self._selected(selection, connect=True)
        if card.confirmed_endpoint is not None and card.confirmed_endpoint != (ip, side):
            card.confirmed_endpoint = None
            if args.get("confirm_motion") is not True:
                raise ValueError("Controller changed; confirm_motion=true is required again")
        run = _Run(ip, side, object(), topic, descriptor, self._wall_ms())
        with self._lock:
            if self._closed or epoch != card.epoch or card.pending_halts:
                raise RuntimeError("Servo start was cancelled")
            card.run = run
        try:
            run.arm = self._manager.acquire(ip, run.owner, exclusive=True, reason="servo control")
            self._require_enabled(run)
            run.hand = self._hand_manager.acquire(ip, run.owner, exclusive=True, reason="servo control")
            self._require_enabled(run)
            sync = "sync_chunk" in descriptor
            if not sync:
                run.continuous_hand = ContinuousHand(run.hand, run.owner, self._mono)
            run.sink = ControlSink(run.descriptor, lambda values, _: run.points.append(values),
                                   on_watchdog=lambda: self._request_stop(run),
                                   clock=lambda: int(self._mono() * 1000), wall_clock=self._wall_ms,
                                   require_live_lease=True, require_observation=True, sync_buffered=sync,
                                   clamp_joint_velocity=not sync,
                                   future_tolerance_ms=None if sync else FUTURE_TOLERANCE_MS)
            if self._ros2 is not None:
                self._open_ros(key, card, run)
            self._require_enabled(run)
            card.stop_error = None
        except Exception:
            self._release(card, run)
            raise

    def _require_enabled(self, run):
        if run.blocked.is_set() or self._closed or run.pending_aborts:
            raise RuntimeError("Servo motion is no longer enabled")
        if run.side is not None and mapping(self._controller.snapshot()[1])[run.side] != run.ip:
            raise RuntimeError("Controller mapping changed; stop and start Servo again")

    def _open_ros(self, key, card, run):
        from rclpy.node import Node
        from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
        from std_msgs.msg import String

        def qos(reliability, durability, depth):
            return QoSProfile(depth=depth, reliability=reliability, history=HistoryPolicy.KEEP_LAST,
                              durability=durability)

        best_effort = qos(ReliabilityPolicy.BEST_EFFORT, DurabilityPolicy.VOLATILE, 1)
        reliable = qos(ReliabilityPolicy.RELIABLE, DurabilityPolicy.TRANSIENT_LOCAL, 20)
        node = Node(f"{self._namespace.replace('/', '_')}_{key.replace('-', '_')}_servo",
                    context=getattr(self._ros2, "ctx_core", None))
        run.node = node
        for fmt, topic in self._topics(key, run.descriptor).items():
            publisher = node.create_publisher(String, topic, reliable if fmt == RECEIPT_FORMAT else best_effort)

            def publish(data, publisher=publisher):
                message = String()
                message.data = json.dumps(data, allow_nan=False, separators=(",", ":"))
                publisher.publish(message)

            run.publishers[fmt] = publish

        def receive(message):
            try:
                payload = json.loads(message.data)
            except (TypeError, ValueError, RecursionError):
                return
            self._submit(card, run, payload)

        node.create_subscription(String, run.input_topic, receive, best_effort)
        rate = run.descriptor["rate"]
        period = min(1 / rate["expected_hz"], rate["watchdog_ms"] / 1000)
        node.create_timer(period, lambda: self._tick(card, run))
        self._ros2.executor_core.add_node(node)

    def _sample(self, run):
        arm, hand = run.arm.snapshot(), (run.continuous_hand or run.hand).snapshot()
        mono_ns, wall = int(self._mono() * 1e9), self._wall_ms()
        freshness_ms = min(WATCHDOG_MS, run.descriptor["rate"]["watchdog_ms"])
        stamps, captures = [], []
        for state, key in ((arm, "captured_ns"), (hand, "sdk_received_ns")):
            capture, received = state.get(key), state.get("timestamp_ms")
            if (not state.get("connected") or type(capture) is not int or type(received) is not int
                    or not 0 < capture <= mono_ns or received > wall):
                return None
            # Stamp the older physical measurement, not a later pipe receipt or timer tick.
            stamp = min(received, wall - (mono_ns - capture) // 1_000_000)
            if not 0 <= wall - stamp < freshness_ms:
                return None
            stamps.append(stamp)
            captures.append(capture)
        width, maximum, grasped = hand.get("width"), hand.get("max_width"), hand.get("is_grasped")
        if (not _in_bounds(arm.get("q")) or type(grasped) is not bool
                or not all(type(x) in (float, int) and math.isfinite(x) for x in (width, maximum))):
            return None
        closure = min(1., max(0., 1. - width / HAND_OPEN))
        read_ms = hand.get("sdk_read_ms", 0)
        if type(read_ms) not in (int, float) or not math.isfinite(read_ms) or not 0 <= read_ms < freshness_ms:
            return None
        return _Sample(arm, hand, tuple(stamps), tuple(captures), captures[1] - int(read_ms * 1e6),
                       [*arm["q"], closure])

    @staticmethod
    def _hardware_ready(sample):
        return (sample.arm.get("control_ready") is True and sample.hand.get("control_ready") is True
                and sample.hand["max_width"] > 0 and _in_bounds(sample.arm.get("q_d")))

    def submit(self, instance_id, payload):
        with self._lock:
            card = self._cards.get(instance_id)
            run = card.run if card else None
        if run is None:
            return Outcome(Verdict.DROPPED, "Servo is not running")
        return self._submit(card, run, payload)

    def _submit(self, card, run, payload):
        with card.lock:
            if (card.run is not run or run.blocked.is_set() or run.pending_aborts
                    or run.stop_after is not None or self._closed):
                return Outcome(Verdict.DROPPED, "Servo is not enabled")
            mode = "continuous" if run.continuous_hand else "sync_chunk"
            if not isinstance(payload, dict) or payload.get("execution_mode", "continuous") != mode:
                return Outcome(Verdict.REJECTED, f"FR3 Servo requires execution_mode={mode}")
            stamp = payload.get("stamp_ms")
            if type(stamp) is not int or stamp <= run.enabled_after:
                return Outcome(Verdict.DROPPED, "Command predates start/resume")
            try:
                self._require_enabled(run)
                if run.continuous_hand:
                    return self._submit_continuous(run, payload)
            except Exception as exc:
                self._cancel(run, str(exc))
                return Outcome(Verdict.ABORTED, str(exc))
            first = run.identity is None
            now, wall = self._mono(), self._wall_ms()
            outcome = run.sink.submit(payload)
            if outcome.applied and first:
                run.identity = tuple(payload[key] for key in ("source", "session_id", "generation"))
                run.expires = now + (payload["chunk_deadline_ms"] - wall) / 1000
            if outcome.sync_token is not None:
                try:
                    self._dispatch_chunk(run, payload, outcome.sync_token)
                except Exception as exc:
                    self._cancel(run, str(exc))
                    return Outcome(Verdict.ABORTED, str(exc))
            return outcome

    def _submit_continuous(self, run, payload):
        # Check the raw input before slew limiting can hide an unsafe target.
        raw = payload.get("values")
        if not isinstance(raw, (list, tuple)) or len(raw) != len(JOINT_NAMES):
            return Outcome(Verdict.REJECTED, "Expected eight joint values")
        if payload.get("gripper") is not None:
            return Outcome(Verdict.REJECTED, "Specify FR3 Hand closure only in values[7]")
        limits = run.descriptor["limits"]
        bounded = []
        for i, (value, lo, hi) in enumerate(zip(raw, limits["lower"], limits["upper"])):
            tolerance = .15 if i == 7 else .12
            if type(value) not in (int, float) or not lo - tolerance <= value <= hi + tolerance:
                return Outcome(Verdict.REJECTED, f"{JOINT_NAMES[i]} outside the FR3 soft limit")
            bounded.append(min(hi, max(lo, value)))

        sample = self._sample(run)
        run.sink.tick()
        if run.stop_after is not None:
            return Outcome(Verdict.DROPPED, "Wait for confirmed watchdog stop")
        if sample is None or not self._hardware_ready(sample):
            if run.servo_id is None:
                return Outcome(Verdict.DROPPED, "Waiting for fresh FR3 arm and Hand feedback")
            raise RuntimeError("FR3 arm or Hand lost control readiness")
        if run.servo_id is None:
            run.sink.rebase(sample.values)
        outcome = run.sink.submit({**payload, "values": bounded})
        if not outcome.applied:
            return outcome
        values = run.points.pop()
        if bounded != list(raw):
            warning = "FR3 Servo target clamped to joint limits"
            outcome.verdict = Verdict.CLAMPED
            outcome.warnings.append(warning)
            now = self._mono()
            if now - run.last_warn_at >= 1.:
                log.warning("%s (%s)", warning, run.ip)
                run.last_warn_at = now

        def check_lease():
            # Order admission against pause/stop; never hold the gate across native I/O.
            with self._lock:
                self._require_enabled(run)
                if int(self._mono() * 1000) >= outcome.expires_at_ms:
                    raise TimeoutError("Continuous target expired before native submit")

        if run.servo_id is None:
            check_lease()
            run.servo_id = run.arm.start_servo(run.owner, max_speed_rad_s=limits["max_velocity"][0],
                                               watchdog_s=run.descriptor["rate"]["watchdog_ms"] / 1000)
        check_lease()
        run.arm.send_servo_target(run.owner, run.servo_id, values[:7])
        check_lease()
        run.continuous_hand.submit(values[7], sample.hand, outcome.expires_at_ms)
        return outcome

    def _dispatch_chunk(self, run, payload, token):
        sample = self._sample(run)
        if sample is None or not self._hardware_ready(sample) or not _stationary(sample.arm):
            raise RuntimeError("Both endpoints must provide fresh, stationary control feedback")
        if any(abs(a - b) > limit for a, b, limit in zip(
                sample.values, payload["obs_state"], run.descriptor["sync_chunk"]["max_state_drift"])):
            raise RuntimeError("Measured state drifted while receiving the chunk")
        q_d = sample.arm["q_d"]
        if max(abs(a - b) for a, b in zip(sample.arm["q"], q_d)) > .003:
            raise RuntimeError("Measured arm and native desired positions disagree at TIMED start")
        segments, schedule, final_hand = _plan(q_d, sample.hand, run.points)
        goal = run.points[-1]
        run.points.clear()
        wall, now = self._wall_ms(), self._mono()
        deadline = payload["chunk_deadline_ms"]
        timeout = min((deadline - wall) / 1000, run.expires - now)
        if timeout <= segments[-1][0] + TIMED_LEAD + SETTLE_MARGIN:
            raise TimeoutError("Chunk deadline cannot fit TIMED motion and settling")
        motion = _Execution(token, goal, deque((time, target) for time, target in schedule if target),
                            final_hand, wall, int(now * 1e9), deadline, run.expires)
        run.execution = motion
        # Admission is ordered against all stop gates; the serialized native
        # write is already in flight and cannot be recalled after admission.
        with self._lock:
            self._motion_enabled(run, motion)
        motion.arm_id = run.arm.move_timed(run.owner, segments, ARM_SPEED, ARM_TOLERANCE, timeout)
        self._motion_enabled(run, motion)

    def _motion_enabled(self, run, motion):
        self._require_enabled(run)
        if self._wall_ms() >= motion.deadline or self._mono() >= motion.expires:
            raise TimeoutError("Sync chunk deadline expired before native submit")

    def _send_hand(self, run, motion):
        _, target = motion.hand_targets[0]
        grasp, width = target
        sample = self._sample(run)
        if sample is None or not self._hardware_ready(sample) or width > sample.hand["max_width"]:
            raise RuntimeError("Fresh calibrated Hand feedback is required before native submit")
        # Native status/snapshot calls may have delayed this tick past its live lease.
        run.sink.tick()
        if run.sink.sync_abort_token is not None:
            return  # The sink has already requested both stops with the actual expiry reason.
        with self._lock:
            self._motion_enabled(run, motion)
            timeout = min((motion.deadline - self._wall_ms()) / 1000, motion.expires - self._mono())
            if timeout < 1:
                raise TimeoutError("Chunk deadline cannot fit a native Hand action")
            motion.hand_after = int(self._mono() * 1e9)
        motion.hand_id = run.hand.command(run.owner, "grasp" if grasp else "set_position",
                                          width_m=width, speed_m_s=HAND_SPEED, timeout_s=timeout,
                                          **({"force_n": 30, "epsilon_inner_m": .005,
                                              "epsilon_outer_m": HAND_OPEN} if grasp else {}))
        motion.hand_target = target
        motion.hand_targets.popleft()
        self._motion_enabled(run, motion)

    @staticmethod
    def _result(session, command_id):
        if command_id is None:
            return {"status": "idle"}
        result = session.motion(command_id)
        if result.get("status") in TERMINAL_STATUSES:
            return session.wait(command_id, timeout=0)  # Mark the native result consumed.
        return result

    @staticmethod
    def _hand_at(sample, target):
        grasp, width = target
        return (sample["is_grasped"] if grasp else
                not sample["is_grasped"] and abs(sample["width"] - width) <= HAND_TOLERANCE)

    def _completion(self, run, sample):
        motion = run.execution
        arm = self._result(run.arm, motion.arm_id)
        if arm["status"] not in ("submitted", "accepted", "running", "succeeded"):
            raise RuntimeError(arm.get("error") or "FR3 arm trajectory failed")
        if arm["status"] == "running" and motion.arm_running is None:
            motion.arm_running = self._mono()
        if motion.hand_id is not None:
            hand = self._result(run.hand, motion.hand_id)
            if hand["status"] not in ("submitted", "accepted", "running", "succeeded"):
                raise RuntimeError(hand.get("error") or "FR3 Hand action failed")
            if (sample is not None and hand["status"] == "succeeded" and
                    sample.hand_started > motion.hand_after and self._hand_at(sample.hand, motion.hand_target)):
                motion.hand_id = None
        if sample is None:
            return False
        if not self._hardware_ready(sample):
            raise RuntimeError("FR3 arm or Hand lost control readiness")
        if min(sample.stamps) <= motion.after_wall or min(sample.captures[0], sample.hand_started) <= motion.after_capture:
            motion.settled_sample = None
            return False
        if motion.hand_id is None and motion.hand_targets:
            offset, _ = motion.hand_targets[0]
            # Native success proves all arm offsets elapsed. Finish the Hand queue
            # in order even if a previous Hand action took longer than its slot.
            if (arm["status"] == "succeeded" or
                    (motion.arm_running is not None and
                     (offset == 0 or self._mono() >= motion.arm_running + TIMED_LEAD + offset))):
                self._send_hand(run, motion)
        capture = min(sample.captures[0], sample.hand_started)
        if (arm["status"] != "succeeded" or motion.hand_id is not None or motion.hand_targets
                or capture <= motion.hand_after or not self._at_goal(sample, motion)):
            motion.settled_sample = None
            return False
        previous = motion.settled_sample
        motion.settled_sample = capture, sample.hand["width"]
        return _stable_width(previous, motion.settled_sample)

    def _at_goal(self, sample, motion):
        return (_stationary(sample.arm)
                and all(abs(a - b) <= ARM_TOLERANCE for a, b in zip(sample.arm["q"], motion.goal))
                and self._hand_at(sample.hand, motion.final_hand_target))

    def _request_stop(self, run):
        if run.stop_after is not None:
            return
        run.points.clear()
        motion = run.execution
        arm_id = motion.arm_id if motion else run.servo_id
        if run.continuous_hand:
            run.continuous_hand.reset()
        errors = []
        # The independent native pipes must not wait for one another's STOP write.
        with ThreadPoolExecutor(max_workers=2) as pool:
            arm_stop = pool.submit(run.arm.stop_motion, run.owner, arm_id)
            hand_stop = (pool.submit(run.continuous_hand.stop_gripper) if run.continuous_hand else
                         pool.submit(run.hand.stop_gripper, run.owner))
            try:
                result = arm_stop.result()
                run.stop_arm_id = arm_id or (result.get("command_id") if isinstance(result, dict) else None)
            except Exception as exc:
                errors.append(f"Arm STOP failed: {exc}")
            try:
                run.stop_hand_id = hand_stop.result()["command_id"]
            except Exception as exc:
                errors.append(f"Hand STOP failed: {exc}")
        if errors:
            run.stop_fault = True
            run.error = "; ".join(errors)
        run.stop_after = self._wall_ms(), int(self._mono() * 1e9)
        run.stop_sample = None

    def _cancel(self, run, reason, *, fault=True):
        if run.continuous_hand:
            run.blocked.set()
        if fault and not run.stop_fault:
            run.error = reason
        if run.identity is not None and not run.sink.sync_abort_token:
            run.sink.invalidate_sync(*run.identity, reason=reason)
        self._request_stop(run)

    def abort(self, instance_id, source, session_id, generation):
        with self._lock:
            card = self._cards.get(instance_id)
            run = card.run if card else None
            if run is None:
                return False
            ident = run.identity
            match = (ident is not None and ident[:2] == (source, session_id)
                     and type(generation) is int and generation >= ident[2])
            if match:
                run.pending_aborts += 1
        with card.lock:
            try:
                if card.run is not run:
                    return False
                return run.sink.invalidate_sync(source, session_id, generation)
            finally:
                if match:
                    with self._lock:
                        run.pending_aborts -= 1

    @staticmethod
    def _gate_halt(card):
        card.epoch += 1
        card.pending_halts += 1
        if card.run is not None:
            card.run.blocked.set()

    def _halt(self, key, card, action):
        with card.lock:
            try:
                run = card.run
                if run and run.close_deadline is None:
                    if action == "stop":
                        run.close_deadline = self._mono() + SHUTDOWN_GRACE_S
                    try:
                        self._cancel(run, f"Servo {action}", fault=False)
                    except Exception as exc:
                        run.stop_fault = True
                        run.error = f"Servo {action} failed: {exc}"
                        log.exception("FR3 Servo %s could not request a stop", key)
                return self._describe(key, card)
            finally:
                with self._lock:
                    card.pending_halts -= 1

    def _halt_all(self, cards, action):
        if not cards:
            return []
        # Gates are already closed for every card; one slow endpoint cannot
        # delay the other cards' first STOP requests.
        with ThreadPoolExecutor(max_workers=len(cards)) as pool:
            futures = [pool.submit(self._halt, key, card, action) for key, card in cards]
            return [result.result() for result in futures]

    def _stopped(self, run, sample):
        if sample is None or not _stationary(sample.arm) or run.stop_fault:
            run.stop_sample = None
            return False
        wall, capture = run.stop_after
        if min(sample.stamps) <= wall or min(sample.captures[0], sample.hand_started) <= capture:
            run.stop_sample = None
            return False
        arm = self._result(run.arm, run.stop_arm_id)
        hand = self._result(run.hand, run.stop_hand_id)
        hand_stopped = hand["status"] in TERMINAL_STATUSES and hand.get("stop_status") == "stopped"
        if arm["status"] not in ("idle", *TERMINAL_STATUSES) or not hand_stopped:
            run.stop_sample = None
            return False
        current = sample.captures[1], sample.hand["width"]
        previous = run.stop_sample
        run.stop_sample = current
        return _stable_width(previous, current)

    def tick(self, instance_id):
        with self._lock:
            card = self._cards.get(instance_id)
            run = card.run if card else None
        return self._tick(card, run) if run else {}

    def _tick(self, card, run):
        with card.lock:
            if card.run is not run:
                return {}
            if self._finish_closing(card, run):
                return {}
            try:
                return self._sample_and_publish(card, run)
            except Exception as exc:
                self._cancel(run, f"Servo feedback error: {exc}")
                log.exception("FR3 Servo feedback failed")
                return {}
            finally:
                if card.run is run:
                    self._finish_closing(card, run)

    def _sample_and_publish(self, card, run):
        sink = run.sink
        sink.tick()  # Never renew a lease whose watchdog or deadline already expired.
        if not run.blocked.is_set() and not run.pending_aborts:
            try:
                self._require_enabled(run)
            except (ValueError, RuntimeError) as exc:
                run.blocked.set()
                self._cancel(run, str(exc))
        sample = self._sample(run)
        fresh = (sample is not None and min(sample.stamps) > run.last_stamp
                 and all(current > previous for current, previous in zip(sample.captures, run.last_captures)))
        result = {}
        if run.stop_after is not None:
            if sample is None or not _stationary(sample.arm):
                run.stop_sample = None
            stopped = bool(fresh and self._stopped(run, sample))
            if self._finish_closing(card, run):
                return result
            if stopped:
                token = sink.sync_abort_token
                if token is None or self._publish_feedback(run, sample, result, token=token, aborted=True):
                    run.stop_after = None
                    run.execution = run.identity = None
                    if run.continuous_hand:
                        run.servo_id = None
                        run.enabled_after = self._wall_ms()
                        sink.reset()
        elif run.servo_id is not None and not run.blocked.is_set():
            arm = self._result(run.arm, run.servo_id)
            if arm["status"] not in ("submitted", "accepted", "running"):
                raise RuntimeError(arm.get("error") or "Native FR3 Servo ended unexpectedly")
            if sample is None or not self._hardware_ready(sample):
                raise RuntimeError("FR3 arm or Hand lost control readiness")
            # A slow snapshot must not let a deferred Hand action outlive the watchdog.
            sink.tick()
            if run.stop_after is None and not run.blocked.is_set():
                with self._lock:
                    self._require_enabled(run)
                run.continuous_hand.tick()
        elif run.identity is not None and sample is not None and not self._hardware_ready(sample):
            self._cancel(run, "FR3 arm or Hand lost control readiness")
        elif run.execution is not None and not run.blocked.is_set() and not run.pending_aborts:
            motion = run.execution
            if sample is None or not self._at_goal(sample, motion):
                motion.settled_sample = None
            done = self._completion(run, sample if fresh else None)
            if (fresh and min(sample.stamps) > motion.after_wall and
                    min(sample.captures[0], sample.hand_started) > motion.after_capture):
                # Linearize feedback admission against stop/abort gates; the
                # card lock still serializes the sink call with the actual stop.
                with self._lock:
                    admitted = not run.blocked.is_set() and not run.pending_aborts and not self._closed
                if admitted and self._publish_feedback(run, sample, result, token=motion.token,
                                                        completed=done, progress=not done) and done:
                    run.execution = run.identity = None
        if fresh and not result:
            self._publish_feedback(run, sample, result)
        if run.continuous_hand:
            return result
        receipts = sink.drain_receipts()
        if receipts:
            result[RECEIPT_FORMAT] = receipts
            run.receipts = self._mono(), receipts
        if run.receipts:
            published_at, saved = run.receipts
            lag = self._mono() - published_at
            if receipts or (.35 <= lag <= 1.4 and self._mono() - run.last_receipt_at >= .35):
                for receipt in saved:
                    self._publish(run, RECEIPT_FORMAT, receipt)
                run.last_receipt_at = self._mono()
            if lag > 1.4:
                run.receipts = None
        return result

    def _publish_feedback(self, run, sample, result, **flags):
        stamp = min(sample.stamps)
        state = dict(schema="motus.control/1", kind="joint_state", dof=8, joint_names=list(JOINT_NAMES),
                     stamp_ms=stamp, values=sample.values)
        if run.continuous_hand:
            run.last_stamp, run.last_captures = stamp, sample.captures
            result[STATE_FORMAT] = state
            self._publish(run, STATE_FORMAT, state)
            return True
        progress = flags.get("progress", False)
        stationary = _stationary(sample.arm) and run.execution is None and run.stop_after is None
        stationary = not progress and (stationary or flags.get("completed", False) or flags.get("aborted", False))
        ready = (not run.blocked.is_set() and not run.pending_aborts and not run.stop_fault
                 and stationary and self._hardware_ready(sample))
        feedback = run.sink.sync_feedback(dict(schema=SYNC_SCHEMA, kind="state", stamp_ms=stamp,
                                               values=sample.values, ready=ready,
                                               stationary=stationary, holder=None), **flags)
        if feedback is None:
            return False
        run.last_stamp, run.last_captures = stamp, sample.captures
        if run.blocked.is_set() or run.pending_aborts or self._closed:
            feedback["ready"] = False
        state["values"] = feedback["values"]
        result.update({STATE_FORMAT: state, READY_FORMAT: feedback})
        self._publish(run, STATE_FORMAT, state)
        self._publish(run, READY_FORMAT, feedback)
        return True

    @staticmethod
    def _publish(run, fmt, payload):
        publisher = run.publishers.get(fmt)
        if publisher is not None:
            publisher(payload)

    def _finish_closing(self, card, run, *, force=False):
        if not force and run.close_deadline is None:
            return False
        if run.stop_after is not None or run.stop_fault:
            if not force and self._mono() < run.close_deadline:
                return False
            detail = "Arm/Hand stop was not confirmed before Servo teardown"
            card.stop_error = f"{detail}: {run.error}" if run.error else detail
            log.error("FR3 Servo %s: %s", run.ip, card.stop_error)
        elif not force and run.receipts is not None and self._mono() < run.close_deadline:
            return False  # Keep the normal, measured receipt available for its short DDS replay.
        self._release(card, run)
        return True

    def _release(self, card, run):
        # Stop invalidates callbacks before we destroy the node or release ownership.
        run.blocked.set()
        card.run = None
        cleanup = []
        if run.node is not None:
            cleanup.extend((("ROS remove node", self._ros2.executor_core.remove_node, (run.node,)),
                            ("ROS destroy node", run.node.destroy_node, ())))
        for endpoint, manager, session in (("Hand", self._hand_manager, run.hand),
                                           ("Arm", self._manager, run.arm)):
            if session is not None:
                cleanup.append((endpoint, manager.release, (run.ip, run.owner)))
        for endpoint, close, args in cleanup:
            try:
                close(*args)
            except Exception as exc:
                error = f"{endpoint} cleanup failed: {exc}"
                card.stop_error = f"{card.stop_error}; {error}" if card.stop_error else error
                log.exception("FR3 Servo %s: %s", run.ip, error)

    def stop(self):
        with self._lock:
            self._closed = True
            cards = list(self._cards.items())
            for _, card in cards:
                self._gate_halt(card)
        deadline = time.monotonic() + SHUTDOWN_GRACE_S
        try:
            self._halt_all(cards, "stop")
            while self._ros2 is not None and time.monotonic() < deadline and any(card.run for _, card in cards):
                for _, card in cards:
                    run = card.run
                    if run is not None:
                        self._tick(card, run)
                time.sleep(.02)
        finally:
            for _, card in cards:
                with card.lock:
                    if card.run is not None:
                        self._finish_closing(card, card.run, force=True)
