"""Exclusive M20 Pro SDK Deploy session. No native client or mode switching."""
import json
import math
import os
import threading
import time

LIMITS = {"x": .7, "y": .5, "yaw": .7}
TRANSITIONS = {"stand": ("idle", "lie_down"), "lie_down": ("stand", "rl_control"),
               "rl_control": ("stand",), "damping": ("idle", "stand", "lie_down", "rl_control")}
ZERO = (0., 0., 0.)
FIELDS = ("robot", "current_state", "requested_state", "command_source", "telemetry_fresh",
          "safety_mode", "rejected_commands", "command_timed_out")


class Controller:
    def __init__(self, velocity, command, clock=time.monotonic):
        self.velocity, self.command, self.clock = velocity, command, clock
        self.lock = threading.Lock()
        self.last = -math.inf
        self.status = {}
        self.deadline = 0.
        self.vector = None
        self.closed = False
        self.pending = None

    def feedback(self, msg):
        with self.lock:
            if self.closed:
                return
            self.last = self.clock()
            self.status = {key: getattr(msg, key) for key in FIELDS}
            if msg.current_state == self.pending:
                self.pending = None
            if self.vector is not None and not self._moving_allowed():
                self._zero()

    def _snapshot(self):
        return dict(self.status, online=not self.closed and self.clock() - self.last < .25,
                    pending=self.pending)

    def _ready(self):
        return (self._snapshot()["online"] and self.status["robot"] == "M20" and self.status["telemetry_fresh"]
                and self.status["command_source"] == "ros2" and self.status["safety_mode"] == 0)

    def _moving_allowed(self):
        return self._ready() and not self.pending and self.status["current_state"] == "rl_control"

    def _zero(self):
        self.vector = None
        self.velocity(ZERO)

    def tick(self):
        with self.lock:
            if self.vector is not None:
                if self.clock() >= self.deadline or not self._moving_allowed():
                    self._zero()
                else:
                    self.velocity(self.vector)

    def close(self):
        with self.lock:
            self.closed = True
            self._zero()

    def dispatch(self, action, args):
        with self.lock:
            if action in ("status", "info", "start"):
                return self._snapshot()
            if self.closed:
                raise ValueError("SDK session closed")
            if action == "stop":
                self._zero()
            elif args.get("confirm") is not True or not self._ready():
                raise ValueError("Require confirm=true and fresh, safe ROS 2 SDK feedback")
            elif action == "move":
                if not self._moving_allowed():
                    raise ValueError("Require confirmed rl_control")
                values = tuple(args.get(key, 0.) for key in LIMITS)
                for value, limit in zip(values, LIMITS.values()):
                    if type(value) not in (int, float) or not -limit <= value <= limit:
                        raise ValueError("Invalid SDK velocity")
                self.vector = values
                self.deadline = self.clock() + .25
            elif self.status["current_state"] in TRANSITIONS.get(action, ()):
                self._zero()
                self.command(action)
                self.pending = action
            else:
                raise ValueError("Unsupported SDK transition")
            return self._snapshot()


class SDKDeploy:
    def __init__(self, namespace, ros2):
        from domain_bridge import CoreBridge
        from drdds.msg import RobotStatus
        from geometry_msgs.msg import Twist
        from rclpy.node import Node
        from std_msgs.msg import String

        self.core = CoreBridge(os.environ.get("M20_CORE_FASTDDS_PROFILE", "/opt/phanthy-motus/dds-local.xml"))
        self.node = Node("lynx_m20_sdk_deploy", context=ros2.ctx_robot)
        try:
            self.topic = f"/{namespace}/lynx_m20/sdk_deploy/state"
            output = self.core.create_publisher(String, self.topic, 1)
            states = self.node.create_publisher(String, "/rl_deploy/command_state", 1)
            speeds = self.node.create_publisher(Twist, "/rl_deploy/cmd_vel", 1)

            def velocity(values):
                msg = Twist()
                msg.linear.x, msg.linear.y, msg.angular.z = map(float, values)
                speeds.publish(msg)

            def command(action):
                if states.get_subscription_count() != 1:
                    raise ValueError("Require one SDK command subscriber")
                states.publish(String(data=action))

            self.control = Controller(velocity, command)
            self.node.create_subscription(RobotStatus, "/rl_deploy/status", self.control.feedback, 1)
            self.node.create_timer(.02, self.control.tick)

            def report():
                output.publish(String(data=json.dumps(self.dispatch("status", {}))))

            self.node.create_timer(.1, report)
            self.core.start()
            ros2.executor_robot.add_node(self.node)
        except BaseException:
            self.node.destroy_node()
            self.core.destroy_node()
            raise

    def get_tool(self):
        from common.vendor_runtime import action_schema, tool
        actions = {name: (["confirm"], "Request " + name) for name in TRANSITIONS}
        actions.update(move=(["confirm", *LIMITS], "Renew velocity for 250 ms"),
                       stop=([], "Zero velocity"), status=([], "Read SDK feedback"))
        props = {key: {"type": "number", "minimum": -limit, "maximum": limit}
                 for key, limit in LIMITS.items()}
        props["confirm"] = {"type": "boolean"}
        return tool("sdk_deploy", "actuator", "M20 Pro SDK Deploy " + self.topic,
                    action_schema(actions, props), topic_out=[{"topic": self.topic, "format": "data/json"}])

    def dispatch(self, action, args):
        return self.control.dispatch(action, args)

    def start(self):
        pass

    def stop(self):
        try:
            self.control.close()
        finally:
            self.node.destroy_node()
            self.core.destroy_node()
