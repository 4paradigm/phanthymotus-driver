"""Q1 continuous velocity MCP card and command admission for the vendor link."""
from copy import deepcopy
import json
import math
import threading
import time
from uuid import uuid4

from common.control import ControlSink
from common.vendor_runtime import action_schema, tool

NAME = "loco_servo"
WATCHDOG_MS = 500
COMMAND_TIMEOUT_S = .12
LINEAR_LIMIT = .30
YAW_LIMIT = .30
MIN_SPEED = .20
MAX_PAYLOAD = 4096
ZERO = (0., 0., 0.)
DESCRIPTOR = {
    "control_interface": "motus.control/1", "mode": "twist", "dof": 6,
    "joint_names": ["vx", "vy", "vz", "wx", "wy", "wz"], "frame": "base_link",
    "units": {"linear": "m/s", "angular": "rad/s", "time": "s"},
    "limits": {"lower": [-LINEAR_LIMIT, -LINEAR_LIMIT, 0, 0, 0, -YAW_LIMIT],
               "upper": [LINEAR_LIMIT, LINEAR_LIMIT, 0, 0, 0, YAW_LIMIT],
               "min_magnitude": [MIN_SPEED, MIN_SPEED, 0, 0, 0, MIN_SPEED],
               "zero_immediate": True},
    "rate": {"max_hz": 20., "expected_hz": 10., "watchdog_ms": WATCHDOG_MS,
             "max_command_ttl_ms": WATCHDOG_MS, "max_obs_age_ms": 600},
    "force_torque": None,
}


class VelocityStream:
    """One start token. The owning MotionController lock serializes all access."""

    def __init__(self, token, dry_run, *, clock=None, wall_clock=None):
        self.token = token
        self.dry_run = dry_run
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

    def apply(self, values, _gripper):
        vx, vy, _, _, _, wz = values
        norm = math.hypot(vx, vy)
        if norm > LINEAR_LIMIT:
            vx, vy = vx * LINEAR_LIMIT / norm, vy * LINEAR_LIMIT / norm
        # The timed-motion SDK path only accepts zero or at least 0.2 per axis.
        self.velocity = tuple(v if abs(v) >= MIN_SPEED else 0. for v in (vx, vy, wz))

    def expire(self):
        if self.deadline is not None and self.clock() >= self.deadline:
            self.halt("速度命令或观测超时，请重新启动卡片")

    def halt(self, reason):
        self.fault = reason
        self.velocity = ZERO
        self.deadline = None

    def submit(self, message):
        self.expire()
        if self.fault:
            return {"verdict": "rejected", "reason": self.fault}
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
            self.last_apply = now
            ttl_left = float(message["ttl_ms"]) / 1000
            self.deadline = min(outcome.expires_at_ms / 1000, now + WATCHDOG_MS / 1000, now + ttl_left)
        return self.last

    def info(self):
        self.expire()
        stats = self.sink.stats()
        return {"dry_run": self.dry_run, "fault": self.fault, "output": list(self.velocity),
                "last_command": self.last, "holder": stats["holder"], "counters": stats["counters"]}


class LocoServoCard:
    def __init__(self, link, ros):
        self.link, self.ros = link, ros
        self.lock = threading.Lock()
        self.token = self.topic = self.node = None

    def get_tools(self):
        properties = {
            "input_topic": {"type": "string", "description": "上游 control/velocity 话题"},
            "dry_run": {"type": "boolean", "default": True, "description": "空跑，只验证命令"},
            "confirm": {"type": "boolean", "default": False, "description": "确认允许实机控制"},
        }
        schema = action_schema({
            "start": (list(properties), "订阅速度流"),
            "stop": ([], "停止订阅并停车"),
            "info": ([], "查看速度控制接口与状态"),
        }, properties)
        schema.update({"x-resource": "base", "x-is-dangerous": True,
                       "x-hooks": {"on_interrupt_motion": {"action": "stop"},
                                   "on_interrupt_all": {"action": "stop"}}})
        definition = tool(NAME, "actuator", "Q1 连续速度控制，支持限速、控制权与断流停车。", schema,
                          topic_in=[{"format": "control/velocity", "desc": "motus.control/1 机身速度"}])
        definition["configSchema"] = {"type": "object", "properties": {
            key: {**properties[key], "scope": "instance"} for key in ("dry_run", "confirm")}}
        return [definition]

    def start(self):
        pass  # Only an explicit canvas start opens a subscription.

    def stop(self):
        self.dispatch("stop", {})

    def request(self, action, token, payload=None, timeout=2.):
        return self.link.request("servo", (action, token, payload), timeout)

    def _subscription_node(self, topic, token):
        from rclpy.qos import QoSProfile, QoSReliabilityPolicy
        from std_msgs.msg import String

        node = self.ros.rclpy.create_node("primebot_q1_loco_servo", context=self.ros.ctx_core,
                                         start_parameter_services=False)
        try:
            node.create_subscription(String, topic, lambda msg: self._receive(token, msg.data),
                                     QoSProfile(depth=1, reliability=QoSReliabilityPolicy.BEST_EFFORT))
            self.ros.executor_core.add_node(node)
        except Exception:
            node.destroy_node()
            raise
        return node

    def _receive(self, token, data):
        if len(data) > MAX_PAYLOAD:
            return
        try:
            message = json.loads(data)
        except (ValueError, RecursionError):
            return
        if not isinstance(message, dict):
            return
        # DDS callbacks must not wait behind a start/stop. Keep at most one
        # in-flight frame and let the child expire its lease independently.
        if not self.lock.acquire(blocking=False):
            return
        try:
            if self.token == token and self.node is not None:
                self.request("command", token, message, timeout=COMMAND_TIMEOUT_S)
        finally:
            self.lock.release()

    def _stop(self):
        node, self.node, self.topic = self.node, None, None
        try:
            if self.token is not None:
                result = self.request("stop", self.token)
                if result.get("state") != "idle":
                    return {"state": "error", "message": result.get("message", "无法确认已请求停车")}
                self.token = None
            return {"state": "idle"}
        finally:
            if node is not None:
                self.ros.executor_core.remove_node(node)
                node.destroy_node()

    def dispatch(self, action, args):
        with self.lock:
            if action in (NAME, "info"):
                status = self.request("info", self.token) if self.token else {"state": "idle"}
                return {**status, "control_interface": deepcopy(DESCRIPTOR), "input_topic": self.topic}
            if action == "stop":
                return self._stop()
            if action != "start":
                return None
            topic = args.get("input_topic")
            dry_run, confirm = args.get("dry_run", True), args.get("confirm", False)
            if not isinstance(topic, str) or not topic.startswith("/"):
                return {"state": "error", "message": "请连接 control/velocity 或填写绝对 ROS 话题名"}
            if type(dry_run) is not bool or (not dry_run and confirm is not True):
                return {"state": "error", "message": "实机控制需要 dry_run=false 且 confirm=true"}
            if self.ros.executor_core is None:
                return {"state": "error", "message": "Core DDS 未启用"}
            stopped = self._stop()
            if stopped["state"] != "idle":
                return stopped
            self.token = uuid4().hex
            result = self.request("arm", self.token, dry_run)
            if result.get("state") != "ready":
                self._stop()
                return {"state": "error", "message": result.get("message", "速度卡未就绪")}
            try:
                self.node = self._subscription_node(topic, self.token)
            except Exception as exc:
                self._stop()
                return {"state": "error", "message": f"无法订阅速度流：{exc}"}
            self.topic = topic
            return {"state": "running", "input_topic": topic, "dry_run": dry_run,
                    "control_interface": deepcopy(DESCRIPTOR)}
