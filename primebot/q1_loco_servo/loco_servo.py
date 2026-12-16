"""Q1 velocity stream validation and guarded Core-to-vendor bridge."""
from copy import deepcopy
import json
import math
import os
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
OUTPUT_TOPIC = "/primebot_q1/loco_servo/velocity"
BRIDGE_SCHEMA = "phanthy.q1.velocity/1"
BRIDGE_SOURCE = "primebot-q1-loco-servo"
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

    def __init__(self, *, clock=None, wall_clock=None, output=None, dry_run=True):
        self.clock = clock or time.monotonic
        wall_clock = wall_clock or time.time
        self.velocity = ZERO
        self.output = output or (lambda velocity: None)
        self.dry_run = bool(dry_run)
        self.last_apply = -math.inf
        self.last = {}
        # Keep the sequence monotonic across container restarts so the Q1
        # controller's replay guard does not reject a newly started card.
        self.bridge_seq = time.monotonic_ns()
        self._pending_frame = None
        self.sink = ControlSink(
            DESCRIPTOR, self.apply, clock=lambda: self.clock() * 1000,
            wall_clock=lambda: wall_clock() * 1000, require_observation=True,
            future_tolerance_ms=50, min_stamp_ms=math.floor(wall_clock() * 1000),
            require_live_lease=True, hold_on_command_expiry=True,
            on_watchdog=self.watchdog, on_abort=self.watchdog,
        )
        self.rebase()

    def rebase(self):
        vx, vy, wz = self.velocity
        self.sink.rebase((vx, vy, 0., 0., 0., wz))

    def _emit(self, velocity, frame=None):
        wall_ms = int(time.time() * 1000)
        source = frame or {}
        self.bridge_seq += 1
        self.output({
            "schema": BRIDGE_SCHEMA,
            "source": BRIDGE_SOURCE,
            "seq": self.bridge_seq,
            "stamp_ms": wall_ms,
            "obs_stamp_ms": source.get("obs_stamp_ms", wall_ms),
            "ttl_ms": min(int(source.get("ttl_ms", WATCHDOG_MS)), WATCHDOG_MS),
            "values": list(velocity),
        })

    def watchdog(self):
        """Publish an authenticated zero frame and reset the slew baseline."""
        self.velocity = ZERO
        self._emit(ZERO)
        self.rebase()

    def tick(self):
        return self.sink.tick()

    def apply(self, values, _gripper):
        vx, vy, _, _, _, wz = values
        norm = math.hypot(vx, vy)
        if norm > LINEAR_LIMIT:
            vx, vy = vx * LINEAR_LIMIT / norm, vy * LINEAR_LIMIT / norm
        # The timed-motion SDK path only accepts zero or at least 0.2 per axis.
        self.velocity = tuple(v if abs(v) >= MIN_SPEED else 0. for v in (vx, vy, wz))
        self._emit(self.velocity, self._pending_frame)

    def submit(self, message):
        # Precheck the envelope before ControlSink's arbitration can change
        # holders. An unsafe command cannot evict a healthy source.
        values = message.get("values")
        limits = DESCRIPTOR["limits"]
        valid_values = isinstance(values, list) and len(values) == DESCRIPTOR["dof"] and all(
            type(value) in (int, float) and lower <= value <= upper
            for value, lower, upper in zip(values, limits["lower"], limits["upper"])
        )
        if type(message.get("dof")) is not int or not valid_values:
            self.last = {"verdict": "rejected", "reason": 'Velocity exceeds limits, has the wrong dimensions, or uses an unsupported axis.'}
            return self.last
        now = self.clock()
        # A brake frame bypasses the rate limiter. No other frame can renew a lease
        # above the rate advertised to producers.
        if any(values) and now - self.last_apply < 1 / DESCRIPTOR["rate"]["max_hz"]:
            self.last = {"verdict": "dropped", "reason": 'Velocity stream exceeded the accepted input rate.'}
            return self.last
        self._pending_frame = message
        try:
            outcome = self.sink.submit(message)
        finally:
            self._pending_frame = None
        self.last = {"verdict": outcome.verdict.value, "reason": outcome.reason}
        if outcome.applied:
            # The next frame must slew from the shaped output, even when a
            # sub-deadband clamp just drove an axis to zero.
            self.rebase()
            self.last_apply = now
        return self.last

    def info(self):
        stats = self.sink.stats()
        return {"state": "running", "dry_run": self.dry_run, "output": list(self.velocity),
                "last_command": self.last, "holder": stats["holder"],
                "holding": stats["holding"], "stood_down": stats["stood_down"],
                "watchdog_strikes": stats["watchdog_strikes"], "counters": stats["counters"]}


class LocoServoCard:
    PREFIX = "loco_servo"

    def __init__(self, ros):
        self.ros = ros
        self.lock = threading.RLock()
        self.executor = getattr(ros, "executor_core", None) or getattr(ros, "executor_robot", None)
        self.context = getattr(ros, "ctx_core", None) or getattr(ros, "ctx_robot", None)
        self.stream = self.topic = self.node = self.publisher = None
        self.hardware_enabled = os.environ.get("Q1_ENABLE_LIVE_SERVO", "0").strip() == "1"
        self.bridge_token = os.environ.get("Q1_SERVO_BRIDGE_TOKEN", "")

    def _descriptor(self, dry_run=True):
        descriptor = deepcopy(DESCRIPTOR)
        descriptor["dry_run"] = bool(dry_run)
        return descriptor

    def get_tools(self):
        properties = {
            "input_topic": {"type": "string", "description": 'Upstream control/velocity topic.'},
            "dry_run": {"type": "boolean", "default": True, "description": 'true runs in dry-run mode; false requests control of the Q1 base.'},
            "confirm_hardware": {"type": "boolean", "default": False, "description": 'Explicit confirmation for live hardware control; must be true when dry_run=false.'},
        }
        schema = action_schema({
            "start": (list(properties), 'Subscribe to the velocity stream and run in the explicitly selected mode.'),
            "stop": ([], 'Stop the velocity stream and publish zero velocity.'),
            "info": ([], 'Get velocity-interface and output status.'),
        }, properties)
        schema["x-hooks"] = {"on_interrupt_motion": {"action": "stop"},
                             "on_interrupt_all": {"action": "stop"}}
        definition = tool(self.PREFIX, "actuator", 'Q1 continuous velocity control. Dry-run is the default; live mode must be enabled on both the canvas and the robot.', schema,
                          topic_in=[{"format": "control/velocity", "desc": 'motus.control/1 body velocity'}])
        definition["inputSchema"]["x-resource"] = ["base"]
        return [definition]

    def start(self):
        pass  # Only an explicit canvas start opens a subscription.

    def stop(self):
        self.dispatch("stop", {})

    def _subscription_node(self, topic, stream):
        from rclpy.clock import Clock, ClockType
        from rclpy.qos import QoSProfile, QoSReliabilityPolicy
        from std_msgs.msg import String

        node = self.ros.rclpy.create_node("primebot_q1_loco_servo", context=self.context,
                                         start_parameter_services=False)
        try:
            if not stream.dry_run:
                self.publisher = node.create_publisher(String, OUTPUT_TOPIC, 1)
                stream.output = self._publish_velocity
            node.create_subscription(String, topic, lambda msg: self._receive(stream, msg.data),
                                     QoSProfile(depth=1, reliability=QoSReliabilityPolicy.BEST_EFFORT))
            node.create_timer(WATCHDOG_POLL_S, lambda: self._watchdog(stream),
                              clock=Clock(clock_type=ClockType.STEADY_TIME))
            self.executor.add_node(node)
        except Exception:
            self.publisher = None
            node.destroy_node()
            raise
        return node

    def _publish_velocity(self, frame):
        if self.publisher is None:
            return
        from common.control.bridge import sign_frame
        from std_msgs.msg import String
        message = String()
        signed = sign_frame(frame, self.bridge_token)
        message.data = json.dumps(signed, separators=(",", ":"), sort_keys=True)
        self.publisher.publish(message)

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
                was_holding = stream.sink.holding
                result = stream.submit(message)
                resumed = was_holding and not stream.sink.holding
                if resumed and result["verdict"] in ("applied", "clamped"):
                    print("[loco_servo] velocity stream resumed after watchdog hold", flush=True)
        finally:
            self.lock.release()

    def _watchdog(self, stream):
        # The node owns the timer. Ignore ticks racing with stop or restart.
        if not self.lock.acquire(blocking=False):
            return
        try:
            if self.stream is stream:
                stream.tick()
        finally:
            self.lock.release()

    def _stop(self):
        node = self.node
        if self.stream is not None and not self.stream.dry_run:
            self.stream.watchdog()
        self.publisher = None
        self.node = self.topic = self.stream = None
        if node is not None:
            self.executor.remove_node(node)
            node.destroy_node()
        return {"state": "idle"}

    def dispatch(self, action, args):
        with self.lock:
            if action in (self.PREFIX, "info"):
                status = self.stream.info() if self.stream else {"state": "idle", "dry_run": True}
                return {**status, "hardware_enabled": self.hardware_enabled,
                        "control_interface": self._descriptor(status.get("dry_run", True)),
                        "input_topic": self.topic}
            if action == "stop":
                return self._stop()
            if action != "start":
                return None
            dry_run = args.get("dry_run", True)
            if type(dry_run) is not bool:
                return {"state": "error", "message": 'dry_run must be a boolean.'}
            if not dry_run and args.get("confirm_hardware") is not True:
                return {"state": "error", "message": 'Live hardware control requires both dry_run=false and confirm_hardware=true.'}
            if not dry_run and not self.hardware_enabled:
                return {"state": "error", "message": 'Q1_ENABLE_LIVE_SERVO=1 is not set in the container; live hardware control remains disabled.'}
            if not dry_run and len(self.bridge_token) < 32:
                return {"state": "error", "message": 'Live hardware control also requires a shared Q1_SERVO_BRIDGE_TOKEN of at least 32 characters.'}
            topic = args.get("input_topic")
            if not isinstance(topic, str) or not topic.startswith("/"):
                return {"state": "error", "message": 'Connect a control/velocity input or provide an absolute ROS topic name.'}
            if self.executor is None or self.context is None:
                return {"state": "error", "message": 'ROS 2 DDS is not enabled.'}
            self._stop()
            stream = VelocityStream(output=lambda _velocity: None, dry_run=dry_run)
            try:
                self.node = self._subscription_node(topic, stream)
            except Exception as exc:
                return {"state": "error", "message": f'Unable to subscribe to velocity stream: {exc}'}
            self.stream, self.topic = stream, topic
            return {"state": "running", "input_topic": topic, "dry_run": dry_run,
                    "control_interface": self._descriptor(dry_run)}
