"""On-demand, read-only Helios motor_state card."""

import json
import os
import threading
import time

from common.vendor_runtime import tool
from .feedback import GROUPS
from .motor_feedback import ETHERCAT, HARDWARE, JOINTS, SCOPE, SERVO, SYSTEM, MotorFeedback


def motor_signals(snapshot, rows):
    """Build the scalar signal and diagnostic stream from the same snapshot as the table."""
    result = {key: value for key, value in snapshot.items() if key not in GROUPS and key != "sources"}
    for topic, status in snapshot["sources"].items():
        prefix = "source_" + topic.replace("/", "_")
        for key in ("state", "received_at_ms", "age_ms", "error"):
            result[f"{prefix}_{key}"] = status.get(key)
    for idx, row in enumerate(rows):
        prefix = f"motor_{idx:02d}_{row['name']}"
        result[f"{prefix}_position_rad"] = row["q"]
        result[f"{prefix}_velocity_rad_s"] = row["dq"]
        result[f"{prefix}_torque_nm"] = row["tau"]
        result[f"{prefix}_gravity_torque_nm"] = row["gravity_tau"]
        for key in ("online", "enabled", "error", "error_code"):
            result[f"{prefix}_{key}"] = row[key]
    return result


class HeliosMotorState:
    def __init__(self, config, namespace="rokae_helios", ros2=None):
        self._config = config
        self._ros2 = ros2
        self._node = self._timer = None
        self._publishers = ()
        self._running = False
        self._lock = threading.RLock()
        base = f"/{namespace}/state/motors"
        self._topics = [{"topic": base + "/table", "format": "data/json"},
                        {"topic": base, "format": "data/json"}]
        self._feedback = MotorFeedback(os.getenv("HELIOS_STATE_URL", config["state_url"]), config)

    def get_tool(self):
        sensor = tool("motor_state", "sensor",
                      "Helios-2.1 live table of 20 motors at 5 Hz. Each row reports q (rad), dq (rad/s), "
                      "tau and gravity_tau (Nm), online, enabled and fault status. "
                      "iNex does not report motor temperature, current or voltage.",
                      topic_out=self._topics)
        sensor["readOnly"] = True
        sensor["configSchema"] = {"type": "object", "properties": {
            "state_url": {"type": "string", "scope": "shared", "x-sensitive": True,
                          "description": "iNex state WebSocket URL (defaults to the deployment setting)"}
        }}
        return sensor

    def start(self):
        """Prepare the publisher at driver startup. The canvas start action opens iNex."""
        with self._lock:
            if self._ros2 is None or self._node is not None:
                return
            from rclpy.node import Node
            from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
            from std_msgs.msg import String

            node = Node("helios_motor_state", context=self._ros2.ctx_core)
            try:
                qos = QoSProfile(depth=1, history=HistoryPolicy.KEEP_LAST,
                                 reliability=ReliabilityPolicy.BEST_EFFORT, durability=DurabilityPolicy.VOLATILE)
                publishers = tuple(node.create_publisher(String, t["topic"], qos) for t in self._topics)
                timer = node.create_timer(1 / 5, self._publish_if_running)
                timer.cancel()
                self._ros2.executor_core.add_node(node)
            except Exception:
                node.destroy_node()
                raise
            self._node, self._publishers, self._timer = node, publishers, timer
            self._message_type = String

    def _activate(self):
        if self._running:
            return
        try:
            self._feedback.start()
            self._running = True
            if self._timer is not None:
                self._timer.reset()
        except Exception:
            self._deactivate()
            raise

    def _deactivate(self):
        if self._running and self._timer is not None:
            self._timer.cancel()
        self._running = False
        self._feedback.stop()

    def stop(self):
        with self._lock:
            self._deactivate()
            if self._node is not None:
                self._ros2.executor_core.remove_node(self._node)
                self._node.destroy_node()
                self._node = self._timer = None
                self._publishers = ()

    def payload(self):
        status, values = self._feedback.snapshot()
        joints = values.get(JOINTS, {})
        torques = values.get(SCOPE, {})
        servos = values.get(SERVO, {})
        hardware = values.get(HARDWARE, {})
        bus = values.get(ETHERCAT, {})
        system = values.get(SYSTEM, {})
        result = {
            **status, "timestamp_ms": int(time.time() * 1000),
            "all_online": all(row["online"] for row in servos.values()) if servos else None,
            "all_enabled": all(row["enabled"] for row in servos.values()) if servos else None,
            "fault_count": sum(row["error"] or row["error_code"] != 0 for row in servos.values()) if servos else None,
            "hardware_fault_code": hardware.get("fault_code"),
            "hardware_fault_message": hardware.get("fault_message"),
            "hardware_error_code": hardware.get("hardware_error_code"),
            "is_hardware_error": hardware.get("is_hardware_error"),
            "ethercat_slave_count": bus.get("count"),
            "ethercat_all_op": hardware["is_all_op"] and bus["all_op"] if hardware and bus else None,
            "powered_mask": system.get("powered_mask"), "robot_mode": system.get("robot_mode"),
        }
        for group, names in GROUPS.items():
            rows = []
            for name in names:
                joint = joints.get(name, {})
                torque = torques.get(name, {})
                servo = servos.get(name, {})
                rows.append({"name": name, "q": joint.get("q"), "dq": joint.get("dq"),
                             "tau": torque.get("motor_torque_nm"), "gravity_tau": torque.get("gravity_torque_nm"),
                             "online": servo.get("online"), "enabled": servo.get("enabled"),
                             "error": servo.get("error"), "error_code": servo.get("error_code")})
            result[group] = rows
        return result

    def _publish(self):
        if not self._publishers:
            return
        snapshot = self.payload()
        rows = [row for group in GROUPS for row in snapshot[group]]
        # Core updates a single array of records in place. Extra top-level keys switch it to a log.
        outputs = ({"motors": rows}, motor_signals(snapshot, rows))
        for publisher, data in zip(self._publishers, outputs):
            msg = self._message_type()
            msg.data = json.dumps(data, ensure_ascii=False, allow_nan=False)
            publisher.publish(msg)

    def _publish_if_running(self):
        with self._lock:
            if self._running:
                self._publish()

    def dispatch(self, action, args):
        with self._lock:
            if action == "info":
                return {**self.get_tool(), "state": "running" if self._running else "idle"}
            if action in ("motor_state", "read"):
                return {"data": self.payload(), "topic_out": self._topics}
            if action in ("config", "start"):
                url = args.get("state_url")
                if url and url != self._feedback.url:
                    replacement = MotorFeedback(url, self._config)
                    resume = self._running
                    self._deactivate()
                    self._feedback = replacement
                    if resume:
                        self._activate()
                if action == "start":
                    self._activate()
                return {"state": "running" if action == "start" else "configured", "topic_out": self._topics}
            if action == "stop":
                self._deactivate()
                self._publish()
                return {"state": "idle", "topic_out": self._topics}
            raise ValueError(f"unsupported motor_state action: {action}")
