"""Dry-run Q1 velocity stream validation on the Core DDS domain."""
from copy import deepcopy
import json
import math
import threading
import time

from common.control import ControlSink
from common.vendor_runtime import action_schema, tool

WATCHDOG_MS = 500
WATCHDOG_POLL_S = .05
LINEAR_LIMIT = .30
YAW_LIMIT = .30
MIN_SPEED = .20
ACTIVE_AXIS_STEP = MIN_SPEED
PINNED_AXIS_STEP = 1e-6
MAX_PAYLOAD = 4096
ZERO = (0., 0., 0.)
DESCRIPTOR = {
    "control_interface": "motus.control/1", "mode": "twist", "dof": 6,
    "joint_names": ["vx", "vy", "vz", "wx", "wy", "wz"], "frame": "base_link",
    "units": {"linear": "m/s", "angular": "rad/s", "time": "s"},
    "limits": {"lower": [-LINEAR_LIMIT, -LINEAR_LIMIT, 0, 0, 0, -YAW_LIMIT],
               "upper": [LINEAR_LIMIT, LINEAR_LIMIT, 0, 0, 0, YAW_LIMIT],
               "min_magnitude": [MIN_SPEED, MIN_SPEED, 0, 0, 0, MIN_SPEED],
               "max_delta_per_step": [ACTIVE_AXIS_STEP, ACTIVE_AXIS_STEP, PINNED_AXIS_STEP,
                                      PINNED_AXIS_STEP, PINNED_AXIS_STEP, ACTIVE_AXIS_STEP],
               "zero_immediate": True},
    "rate": {"max_hz": 20., "expected_hz": 10., "watchdog_ms": WATCHDOG_MS,
             "max_command_ttl_ms": WATCHDOG_MS, "max_obs_age_ms": 600},
    "force_torque": None,
}


class VelocityStream:
    """One subscription's simulated output and command admission state."""

    def __init__(self, *, clock=None, wall_clock=None):
        self.clock = clock or time.monotonic
        wall_clock = wall_clock or time.time
        self.velocity = ZERO
        self.deadline = None
        self.last_apply = -math.inf
        self.fault = None
        self.last = {}
        self.sink = ControlSink(
            DESCRIPTOR, self.apply, clock=lambda: self.clock() * 1000,
            wall_clock=lambda: wall_clock() * 1000, require_observation=True,
            future_tolerance_ms=50, min_stamp_ms=math.floor(wall_clock() * 1000),
            require_live_lease=True, hold_on_command_expiry=True,
        )
        self.rebase()

    def rebase(self):
        vx, vy, wz = self.velocity
        self.sink.rebase((vx, vy, 0., 0., 0., wz))

    def apply(self, values, _gripper):
        vx, vy, _, _, _, wz = values
        norm = math.hypot(vx, vy)
        if norm > LINEAR_LIMIT:
            vx, vy = vx * LINEAR_LIMIT / norm, vy * LINEAR_LIMIT / norm
        # The timed-motion SDK path only accepts zero or at least 0.2 per axis.
        self.velocity = tuple(v if abs(v) >= MIN_SPEED else 0. for v in (vx, vy, wz))

    def expire(self):
        if self.deadline is not None and self.clock() >= self.deadline:
            self.fault = "速度命令或观测超时，请重新启动卡片"
            self.velocity = ZERO
            self.deadline = None

    def submit(self, message):
        self.expire()
        if self.fault:
            self.last = {"verdict": "rejected", "reason": self.fault}
            return self.last
        # Precheck the envelope before ControlSink's arbitration can change
        # holders. An unsafe command cannot evict a healthy source.
        values = message.get("values")
        limits = DESCRIPTOR["limits"]
        valid_values = isinstance(values, list) and len(values) == DESCRIPTOR["dof"] and all(
            type(value) in (int, float) and lower <= value <= upper
            for value, lower, upper in zip(values, limits["lower"], limits["upper"])
        )
        if type(message.get("dof")) is not int or not valid_values:
            self.last = {"verdict": "rejected", "reason": "速度超限、维度错误或存在不支持的轴"}
            return self.last
        now = self.clock()
        # A brake frame bypasses the rate limiter. No other frame can renew a lease
        # above the rate advertised to producers.
        if any(values) and now - self.last_apply < 1 / DESCRIPTOR["rate"]["max_hz"]:
            self.last = {"verdict": "dropped", "reason": "速度流超过接收频率"}
            return self.last
        outcome = self.sink.submit(message)
        self.last = {"verdict": outcome.verdict.value, "reason": outcome.reason}
        if outcome.applied:
            # The next frame must slew from the shaped output, even when a
            # sub-deadband clamp just drove an axis to zero.
            self.rebase()
            self.last_apply = now
            ttl_left = float(message["ttl_ms"]) / 1000
            self.deadline = min(outcome.expires_at_ms / 1000, now + WATCHDOG_MS / 1000, now + ttl_left)
        return self.last

    def info(self):
        self.expire()
        stats = self.sink.stats()
        return {"state": "stopped" if self.fault else "running", "dry_run": True,
                "fault": self.fault, "output": list(self.velocity),
                "last_command": self.last, "holder": stats["holder"], "counters": stats["counters"]}


class LocoServoCard:
    PREFIX = "loco_servo"

    def __init__(self, ros, loco=None):
        self.ros = ros
        self.loco = loco
        self.lock = loco.handoff_lock if loco is not None else threading.RLock()
        self.stream = self.topic = self.node = None

    def get_tools(self):
        properties = {
            "input_topic": {"type": "string", "description": "上游 control/velocity 话题"},
            "dry_run": {"type": "boolean", "enum": [True], "default": True, "description": "仅支持空跑"},
        }
        schema = action_schema({
            "start": (list(properties), "订阅速度流"),
            "stop": ([], "停止速度流空跑"),
            "info": ([], "查看速度接口与模拟输出"),
        }, properties)
        # Core scheduling metadata. A future SDK path needs shared base arbitration.
        schema["x-resource"] = "base"
        schema["x-hooks"] = {"on_interrupt_motion": {"action": "stop"},
                             "on_interrupt_all": {"action": "stop"}}
        definition = tool(self.PREFIX, "actuator", "Q1 连续速度空跑，检查速度、来源优先级和超时。", schema,
                          topic_in=[{"format": "control/velocity", "desc": "motus.control/1 机身速度"}])
        return [definition]

    def start(self):
        pass  # Only an explicit canvas start opens a subscription.

    def stop(self):
        self.dispatch("stop", {})

    def _subscription_node(self, topic, stream):
        from rclpy.clock import Clock, ClockType
        from rclpy.qos import QoSProfile, QoSReliabilityPolicy
        from std_msgs.msg import String

        node = self.ros.rclpy.create_node("primebot_q1_loco_servo", context=self.ros.ctx_core,
                                         start_parameter_services=False)
        try:
            node.create_subscription(String, topic, lambda msg: self._receive(stream, msg.data),
                                     QoSProfile(depth=1, reliability=QoSReliabilityPolicy.BEST_EFFORT))
            node.create_timer(WATCHDOG_POLL_S, lambda: self._watchdog(stream),
                              clock=Clock(clock_type=ClockType.STEADY_TIME))
            self.ros.executor_core.add_node(node)
        except Exception:
            node.destroy_node()
            raise
        return node

    def _receive(self, stream, data):
        if len(data) > MAX_PAYLOAD:
            return
        try:
            message = json.loads(data)
        except (ValueError, RecursionError):
            return
        if not isinstance(message, dict):
            return
        # A callback from a removed subscription may still be in flight.
        # Drop it and avoid waiting on lifecycle operations in the executor.
        if not self.lock.acquire(blocking=False):
            return
        try:
            if self.stream is stream:
                stream.submit(message)
        finally:
            self.lock.release()

    def _watchdog(self, stream):
        # The node owns the timer. Ignore ticks racing with stop or restart.
        if not self.lock.acquire(blocking=False):
            return
        try:
            if self.stream is stream:
                stream.expire()
        finally:
            self.lock.release()

    def _stop(self):
        node = self.node
        self.node = self.topic = self.stream = None
        if node is not None:
            self.ros.executor_core.remove_node(node)
            node.destroy_node()
        return {"state": "idle"}

    def dispatch(self, action, args):
        with self.lock:
            if action in (self.PREFIX, "info"):
                status = self.stream.info() if self.stream else {"state": "idle", "dry_run": True}
                return {**status, "control_interface": deepcopy(DESCRIPTOR), "input_topic": self.topic}
            if action == "stop":
                return self._stop()
            if action != "start":
                return None
            if args.get("dry_run", True) is not True:
                return {"state": "error", "message": "loco_servo 当前仅支持空跑"}
            topic = args.get("input_topic")
            if not isinstance(topic, str) or not topic.startswith("/"):
                return {"state": "error", "message": "请连接 control/velocity 或填写绝对 ROS 话题名"}
            if self.ros.executor_core is None:
                return {"state": "error", "message": "Core DDS 未启用"}
            if self.loco is not None:
                error = self.loco.servo_start_error()
                if error is not None:
                    return error
            self._stop()
            stream = VelocityStream()
            try:
                self.node = self._subscription_node(topic, stream)
            except Exception as exc:
                return {"state": "error", "message": f"无法订阅速度流：{exc}"}
            self.stream, self.topic = stream, topic
            return {"state": "running", "input_topic": topic, "dry_run": True,
                    "control_interface": deepcopy(DESCRIPTOR)}
