"""On-demand, read-only Helios motor_state card."""

import json
import os
import threading
import time

from common.vendor_runtime import tool
from .feedback import GROUPS
from .motor_feedback import ETHERCAT, HARDWARE, SERVO, SYSTEM, MotorFeedback


SERVO_FIELDS = ("online", "enabled", "error", "error_code")


class HeliosMotorState:
    def __init__(self, config, namespace="rokae_helios", ros2=None):
        self._config = config
        self._ros2 = ros2
        self._node = self._publisher = self._timer = None
        self._running = False
        self._lock = threading.RLock()
        self._topics = [{"topic": f"/{namespace}/state/motors", "format": "data/json"}]
        self._feedback = MotorFeedback(os.getenv("HELIOS_STATE_URL", config["state_url"]), config)

    def get_tool(self):
        sensor = tool("motor_state", "sensor",
                      "Helios-2.1 motor diagnostics at 5 Hz: overall health (ok/fault/unknown), online, enable and fault status for 20 axes, "
                      "controller faults, EtherCAT status and power state. Use read for named motor records. "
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
                                 reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.VOLATILE)
                publisher = node.create_publisher(String, self._topics[0]["topic"], qos)
                timer = node.create_timer(1 / 5, self._publish_if_running)
                timer.cancel()
                self._ros2.executor_core.add_node(node)
            except Exception:
                node.destroy_node()
                raise
            self._node, self._publisher, self._timer = node, publisher, timer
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

    def _halt_locked(self):
        """Stop publishing; the caller stops the returned feedback worker outside the lock."""
        if self._running and self._timer is not None:
            self._timer.cancel()
        self._running = False
        return self._feedback

    def _deactivate(self):
        self._halt_locked().stop()

    def stop(self):
        with self._lock:
            feedback = self._halt_locked()
        feedback.stop()  # may join for seconds; never hold the lock the executor timer uses
        with self._lock:
            if self._node is not None:
                self._ros2.executor_core.remove_node(self._node)
                self._node.destroy_node()
                self._node = self._publisher = self._timer = None

    def payload(self):
        status, values = self._feedback.snapshot()
        servos = values.get(SERVO, {})
        hardware = values.get(HARDWARE, {})
        bus = values.get(ETHERCAT, {})
        system = values.get(SYSTEM, {})
        # Either source alone is meaningful: the controller's live flag, or the slave inventory.
        op_flags = ([hardware["is_all_op"]] if hardware else []) + ([bus["all_op"]] if bus else [])
        fault_count = sum(row["error"] or row["error_code"] != 0 for row in servos.values()) if servos else None
        all_online = all(row["online"] for row in servos.values()) if servos else None
        all_op = all(op_flags) if op_flags else None
        if status["state"] != "online" or fault_count is None:
            health = "unknown"
        elif (fault_count or not all_online or all_op is False
              or hardware.get("is_hardware_error") or hardware.get("fault_code")):
            health = "fault"
        else:
            health = "ok"  # disabled axes are normal while unpowered and are not a fault
        result = {
            **status, "health": health, "timestamp_ms": int(time.time() * 1000),
            "all_online": all_online,
            "all_enabled": all(row["enabled"] for row in servos.values()) if servos else None,
            "fault_count": fault_count,
            "hardware_fault_code": hardware.get("fault_code"),
            "hardware_fault_message": hardware.get("fault_message"),
            "hardware_error_code": hardware.get("hardware_error_code"),
            "is_hardware_error": hardware.get("is_hardware_error"),
            "ethercat_slave_count": bus.get("count"),
            "ethercat_all_op": all_op,
            "powered_mask": system.get("powered_mask"), "robot_mode": system.get("robot_mode"),
        }
        for group, names in GROUPS.items():
            rows = []
            for name in names:
                servo = servos.get(name, {})
                rows.append({"name": name, **{field: servo.get(field) for field in SERVO_FIELDS}})
            result[group] = rows
        return result

    def _publish(self):
        if self._publisher is None:
            return
        snapshot = self.payload()
        motors = [motor for group in GROUPS for motor in snapshot[group]]
        signals = {field: [motor[field] for motor in motors] for field in SERVO_FIELDS}
        fresh = snapshot["state"] == "online"
        signals["offline_joints"] = [i for i, m in enumerate(motors) if not m["online"]] if fresh else None
        signals["disabled_joints"] = [i for i, m in enumerate(motors) if not m["enabled"]] if fresh else None
        signals["motor_errors"] = [
            {"joint_index": i, "name": m["name"], "code": m["error_code"]}
            for i, m in enumerate(motors) if m["error"] or m["error_code"]
        ] if fresh else None
        signals.update({key: value for key, value in snapshot.items() if key not in GROUPS})
        msg = self._message_type()
        msg.data = json.dumps(signals, allow_nan=False)
        self._publisher.publish(msg)

    def _publish_if_running(self):
        # Runs on the executor shared with joints and battery: skip a tick rather than wait.
        if not self._lock.acquire(blocking=False):
            return
        try:
            if self._running:
                self._publish()
        finally:
            self._lock.release()

    def dispatch(self, action, args):
        if action == "info":
            with self._lock:
                return {**self.get_tool(), "state": "running" if self._running else "idle"}
        if action in ("motor_state", "read"):
            return {"data": self.payload(), "topic_out": self._topics}
        if action in ("config", "start"):
            url = args.get("state_url")
            if url and url != self._feedback.url:
                replacement = MotorFeedback(url, self._config)
                with self._lock:
                    resume = self._running
                    previous = self._halt_locked()
                    self._feedback = replacement
                previous.stop()
                if resume:
                    with self._lock:
                        self._activate()
            if action == "start":
                with self._lock:
                    self._activate()
            return {"state": "running" if action == "start" else "configured", "topic_out": self._topics}
        if action == "stop":
            with self._lock:
                feedback = self._halt_locked()
            feedback.stop()
            with self._lock:
                self._publish()
            return {"state": "idle", "topic_out": self._topics}
        raise ValueError(f"unsupported motor_state action: {action}")
