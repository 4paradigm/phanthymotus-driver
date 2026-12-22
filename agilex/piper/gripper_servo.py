"""Continuous PiPER gripper control over the shared driver CAN connection."""

from dataclasses import asdict
import json
import threading
import time

from common.control import ControlSink
from common.vendor_runtime import action_schema, tool

GRIPPER_SERVO = "gripper_servo"
PERIOD = .05
WATCHDOG_MS = 300


class GripperServo:
    def __init__(self, runtime):
        self.runtime = runtime
        self.topic = runtime.topic.rsplit("/", 1)[0] + f"/{GRIPPER_SERVO}/feedback"
        self.lock = threading.Lock()
        self.node = self.publisher = self.message_type = None
        self.input_topic = None
        self.sink = self.descriptor = self.driver = None
        self.deadline_ms = None
        self.next_send = 0.
        self.state = "idle"
        self.error = None
        self.feedback = None

    def get_tool(self):
        schema = action_schema({
            "start": (["input_topic"], "Subscribe to absolute opening targets"),
            "stop": ([], "Stop accepting targets and hold the measured opening"),
            "info": ([], "Read the control descriptor and measured feedback"),
        }, {"input_topic": {"type": "string", "description": "DDS command topic"}})
        schema.update({
            "x-resource": ["gripper"], "x-is-dangerous": True,
            "x-hooks": {hook: {"action": "stop"}
                        for hook in ("on_interrupt_motion", "on_interrupt_all")},
        })
        definition = tool(
            GRIPPER_SERVO, "actuator", "Continuous absolute PiPER gripper opening control",
            schema,
            topic_in=[{"format": "control/joint", "desc": "motus.control/1, one opening in metres"}],
            topic_out=[{"topic": self.topic, "format": "data/json"}],
        )
        definition["title"] = "Gripper servo"
        return definition

    def _descriptor(self, bounds):
        low, high = (value / 1000 for value in bounds)
        return {
            "control_interface": "motus.control/1", "mode": "joint_position", "dof": 1,
            "joint_names": ["gripper_opening"], "units": {"linear": "m", "time": "s"},
            "limits": {"lower": [low], "upper": [high]},
            "groups": [{"name": "gripper", "offset": 0, "count": 1,
                        "unit": "m", "resource": "gripper"}],
            "rate": {"max_hz": 20, "expected_hz": 20, "watchdog_ms": WATCHDOG_MS,
                     "max_obs_age_ms": 500},
            "force_torque": None,
        }

    def _blocked(self):
        runtime = self.runtime
        # The gate can be owned by a joint movement. Only gripper operations
        # conflict with the stream.
        return runtime.closed or (runtime.gate.locked() and runtime.active_object == "gripper")

    def _apply(self, values, _gripper):
        self.runtime.require_motion_permission()
        self.driver.servo_gripper(values[0] * 1000, self.runtime.gripper_torque)

    def _hold(self):
        if self.deadline_ms is None:
            return
        self.deadline_ms = None
        self.feedback = None
        try:
            self.runtime.require_motion_permission()
            self.feedback = asdict(self.driver.servo_gripper(None, self.runtime.gripper_torque))
        except (ValueError, RuntimeError, OSError) as exc:
            self.state, self.error = "fault", str(exc)

    def _command(self, message, token):
        with self.lock, self.runtime.lifecycle, self.runtime.connection_lock:
            if token is not self.sink or self.state not in {"running", "holding"}:
                return
            if self._blocked() or self.runtime.driver is not self.driver:
                return
            now = time.monotonic()
            if now < self.next_send:
                return
            try:
                payload = json.loads(message.data)
            except ValueError:
                self.error = "Invalid command JSON"
                return
            if isinstance(payload, dict) and payload.get("gripper") is not None:
                self.error = "Use values[0] for the gripper opening"
                return
            try:
                outcome = self.sink.submit(payload)
                if outcome.applied:
                    self.next_send = now + PERIOD
                    self.deadline_ms = outcome.expires_at_ms
                    self.state, self.error = "running", None
                else:
                    self.error = outcome.reason
            except (ValueError, RuntimeError, OSError) as exc:
                self._hold()
                self.state, self.error = "fault", str(exc)

    def _tick(self, token):
        with self.lock, self.runtime.lifecycle, self.runtime.connection_lock:
            if token is not self.sink:
                return
            if self.runtime.gate.locked() and self.runtime.active_object == "gripper":
                return
            if self.runtime.driver is not self.driver or self.runtime.closed:
                self.deadline_ms = None
                self.feedback = None
                self.state, self.error = "fault", "PiPER connection or gripper ownership changed"
            else:
                if self.deadline_ms is not None and time.monotonic() * 1000 >= self.deadline_ms:
                    self.state, self.error = "holding", "Command lease expired"
                    self._hold()
                try:
                    self.feedback = asdict(self.driver.get_gripper())
                except (RuntimeError, OSError) as exc:
                    self._hold()
                    self.feedback = None
                    self.state, self.error = "fault", str(exc)
            self.publisher.publish(self.message_type(data=json.dumps(self._status())))

    def _status(self):
        return {"state": self.state, "input_topic": self.input_topic,
                "feedback": self.feedback if self.node is not None else None, "error": self.error}

    def _start(self, topic):
        if not isinstance(topic, str) or not topic.strip():
            raise ValueError("input_topic is required")
        if self.node is not None:
            if topic == self.input_topic and self.state != "fault":
                return
            raise RuntimeError("Stop gripper_servo before starting another session")
        ros = self.runtime.ros2
        if ros is None or ros.ctx_core is None or ros.executor_core is None:
            raise RuntimeError("gripper_servo requires the Agent Core DDS domain")
        if self._blocked():
            raise RuntimeError("The PiPER gripper is unavailable")
        self.runtime.require_motion_permission()
        driver = self.runtime.connected()
        grip = driver.servo_gripper_state()
        descriptor = self._descriptor(driver.gripper_range())
        sink = ControlSink(descriptor, self._apply, max_ttl_ms=WATCHDOG_MS,
                           future_tolerance_ms=50, min_stamp_ms=int(time.time() * 1000),
                           require_observation=True, require_live_lease=True)

        from rclpy.node import Node
        from rclpy.qos import QoSProfile, ReliabilityPolicy
        from std_msgs.msg import String

        node = Node("piper_gripper_servo", context=ros.ctx_core)
        qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)
        try:
            publisher = node.create_publisher(String, self.topic, qos)
            node.create_subscription(String, topic, lambda msg: self._command(msg, sink), qos)
            node.create_timer(PERIOD, lambda: self._tick(sink))
            ros.executor_core.add_node(node)
        except Exception:
            node.destroy_node()
            raise
        self.node, self.publisher, self.message_type = node, publisher, String
        self.input_topic, self.sink, self.descriptor, self.driver = topic, sink, descriptor, driver
        self.state, self.error, self.feedback = "running", None, asdict(grip)
        self.next_send = 0.

    def stop(self):
        with self.lock, self.runtime.lifecycle, self.runtime.connection_lock:
            if self.node is None:
                return self._status()
            if not self.runtime.closed and self.runtime.driver is self.driver:
                self._hold()
            self.deadline_ms = None
            node, self.node = self.node, None
            self.publisher = self.sink = self.driver = None
            self.state, self.input_topic = "idle", None
            self.descriptor = self.feedback = None
            status = self._status()
        self.runtime.ros2.executor_core.remove_node(node)
        node.destroy_node()
        return status

    def dispatch(self, action, args):
        if action == "stop":
            return self.stop()
        with self.lock:
            if action == "start":
                with self.runtime.lifecycle, self.runtime.connection_lock:
                    self._start(args.get("input_topic"))
            elif action != "info":
                raise ValueError("Unknown gripper_servo action")
            bounds = self.runtime.config.get("gripper_limits_mm", (0., 70.))
            if self.descriptor is None:
                with self.runtime.connection_lock:
                    if self.runtime.driver is not None:
                        bounds = self.runtime.driver.gripper_range()
            return {**self._status(), "control_interface": self.descriptor or self._descriptor(bounds),
                    "topic_out": self.get_tool()["topic_out"]}
