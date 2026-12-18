"""Q1 actuator for a Core-domain continuous velocity stream."""
from copy import deepcopy
import json
import math
import os
import threading
import time

from common.control import ControlSink
from common.vendor_runtime import action_schema, tool
from servo_protocol import (FUTURE_TOLERANCE_MS, MAX_AGE_MS, MAX_LINEAR_SPEED,
                            MAX_OBSERVATION_AGE_MS, MAX_YAW_SPEED, MIN_GAIT_SPEED)

WATCHDOG_MS = MAX_AGE_MS
WATCHDOG_POLL_S = .05
PINNED_AXIS_STEP = 1e-6
MAX_PAYLOAD = 4096
ZERO = (0., 0., 0.)
DESCRIPTOR = {
    "control_interface": "motus.control/1", "mode": "twist", "dof": 6,
    "joint_names": ["vx", "vy", "vz", "wx", "wy", "wz"], "frame": "base_link",
    "units": {"linear": "m/s", "angular": "rad/s", "time": "s"},
    "limits": {"lower": [-MAX_LINEAR_SPEED, -MAX_LINEAR_SPEED, 0, 0, 0, -MAX_YAW_SPEED],
               "upper": [MAX_LINEAR_SPEED, MAX_LINEAR_SPEED, 0, 0, 0, MAX_YAW_SPEED],
               "min_magnitude": [MIN_GAIT_SPEED, MIN_GAIT_SPEED, 0, 0, 0, MIN_GAIT_SPEED],
               "max_delta_per_step": [MIN_GAIT_SPEED, MIN_GAIT_SPEED, PINNED_AXIS_STEP,
                                      PINNED_AXIS_STEP, PINNED_AXIS_STEP, MIN_GAIT_SPEED],
               "zero_immediate": True},
    "rate": {"max_hz": 20., "expected_hz": 10., "watchdog_ms": WATCHDOG_MS,
             "max_command_ttl_ms": WATCHDOG_MS, "max_obs_age_ms": MAX_OBSERVATION_AGE_MS},
    "force_torque": None,
}


class VelocityStream:
    """One subscription's simulated output and command admission state."""

    def __init__(self, *, clock=None, wall_clock=None, output=None, dry_run=True):
        self.clock = clock or time.monotonic
        self.wall_clock = wall_clock or time.time
        self.velocity = ZERO
        self.output = output
        self.dry_run = bool(dry_run)
        self.last_apply = -math.inf
        self.last = {}
        # Restarting the card must advance beyond the prior stream's sequence.
        self.vendor_seq = time.monotonic_ns()
        self.last_submitted_seq = None
        self._pending_frame = None
        self.sink = ControlSink(
            DESCRIPTOR, self.apply, clock=lambda: self.clock() * 1000,
            wall_clock=lambda: self.wall_clock() * 1000, require_observation=True,
            future_tolerance_ms=FUTURE_TOLERANCE_MS, min_stamp_ms=math.floor(self.wall_clock() * 1000),
            require_live_lease=True, hold_on_command_expiry=True,
            on_watchdog=self.watchdog, on_abort=self.watchdog,
        )
        self.rebase()

    def rebase(self):
        vx, vy, wz = self.velocity
        self.sink.rebase((vx, vy, 0., 0., 0., wz))

    def _emit(self, velocity, frame=None):
        if self.dry_run or self.output is None:
            return
        wall_ms = self.wall_clock() * 1000
        source = frame or {}
        self.vendor_seq = max(self.vendor_seq + 1, time.monotonic_ns())
        self.output({
            "seq": self.vendor_seq,
            "stamp_ms": source.get("stamp_ms", wall_ms),
            "obs_stamp_ms": source.get("obs_stamp_ms", wall_ms),
            "ttl_ms": min(source.get("ttl_ms", WATCHDOG_MS), WATCHDOG_MS),
            "values": list(velocity),
        })
        self.last_submitted_seq = self.vendor_seq

    def watchdog(self):
        """Send zero velocity to the vendor link and reset the slew baseline."""
        self.velocity = ZERO
        self._emit(ZERO)
        self.rebase()

    def tick(self):
        return self.sink.tick()

    def apply(self, values, _gripper):
        vx, vy, _, _, _, wz = values
        # ControlSink limits the step; only this adapter applies the Q1 gait floor.
        self.velocity = tuple(value if abs(value) >= MIN_GAIT_SPEED else 0.
                              for value in (vx, vy, wz))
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
        planar_speed = math.hypot(values[0], values[1]) if valid_values else 0.
        # Reject before ControlSink arbitration so an invalid diagonal command
        # cannot evict a currently healthy holder.
        if type(message.get("dof")) is not int or not valid_values:
            self.last = {"verdict": "rejected", "reason": "Invalid velocity dimensions or axis limits."}
            return self.last
        if planar_speed > MAX_LINEAR_SPEED + 1e-9:
            self.last = {"verdict": "rejected", "reason": f"Planar speed exceeds {MAX_LINEAR_SPEED:.2f} m/s."}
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

    def __init__(self, ros, link):
        self.ros = ros
        self.link = link
        self.lock = threading.RLock()
        self.executor = ros.executor_core
        self.context = ros.ctx_core
        self.stream = self.topic = self.node = None
        self.hardware_enabled = os.environ.get("Q1_ENABLE_LIVE_SERVO", "0").strip() == "1"

    def _descriptor(self):
        return deepcopy(DESCRIPTOR)

    def get_tools(self):
        properties = {
            "input_topic": {"type": "string", "description": 'Upstream control/velocity topic.'},
            "dry_run": {"type": "boolean", "default": True, "description": 'true runs in dry-run mode; false requests control of the Q1 base.'},
            "confirm_hardware": {"type": "boolean", "default": False, "description": 'Explicit confirmation for live hardware control; must be true when dry_run=false.'},
        }
        schema = action_schema({
            "start": (list(properties), 'Subscribe to the velocity stream and run in the explicitly selected mode.'),
            "stop": ([], 'Stop the velocity stream and send zero velocity.'),
            "info": ([], 'Get velocity-interface and output status.'),
        }, properties)
        # start/stop are canvas lifecycle operations. Exposing either as an
        # LLM action would let a model choose an arbitrary input topic or
        # re-arm a stream after it stopped one. Keep only read-only info in
        # x-action-params, as the R1 navigation servo does.
        schema["x-action-params"].pop("start")
        schema["x-action-params"].pop("stop")
        schema["x-is-dangerous"] = True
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
            node.create_subscription(String, topic, lambda msg: self._receive(stream, msg.data),
                                     QoSProfile(depth=1, reliability=QoSReliabilityPolicy.BEST_EFFORT))
            node.create_timer(WATCHDOG_POLL_S, lambda: self._watchdog(stream),
                              clock=Clock(clock_type=ClockType.STEADY_TIME))
            self.executor.add_node(node)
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
        self.node = self.topic = self.stream = None
        if node is not None:
            self.executor.remove_node(node)
            node.destroy_node()
        return {"state": "idle"}

    def dispatch(self, action, args):
        with self.lock:
            if action in (self.PREFIX, "info"):
                status = self.stream.info() if self.stream else {"state": "idle", "dry_run": True}
                if self.stream and not self.stream.dry_run:
                    status["vendor_velocity"] = {
                        **self.link.velocity_status(),
                        "last_submitted_seq": self.stream.last_submitted_seq,
                    }
                return {**status, "hardware_enabled": self.hardware_enabled,
                        "control_interface": self._descriptor(),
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
            topic = args.get("input_topic")
            if not isinstance(topic, str) or not topic.startswith("/"):
                return {"state": "error", "message": 'Connect a control/velocity input or provide an absolute ROS topic name.'}
            if self.executor is None or self.context is None:
                return {"state": "error", "message": 'Core-domain ROS 2 DDS is not enabled.'}
            self._stop()
            stream = VelocityStream(output=self.link.offer_velocity, dry_run=dry_run)
            try:
                self.node = self._subscription_node(topic, stream)
            except Exception as exc:
                return {"state": "error", "message": f'Unable to subscribe to velocity stream: {exc}'}
            self.stream, self.topic = stream, topic
            return {"state": "running", "input_topic": topic, "dry_run": dry_run,
                    "control_interface": self._descriptor()}
