"""Domain-42-only input/feedback transport; all ROS entities have one owner.

No domain-0 context, bodyctrl_msgs import or hardware publisher is used here.
Actual DDS integration must be tested in ROS Humble; offline tests exercise the
owner loop with a transport double, not a claim of ROS verification.
"""
from __future__ import annotations

import json
import logging
import threading
import time

from common.teleop_contract import MAX_WIRE_BYTES, STATE_TOPIC


TRANSIENT_FAILURES = ('teleop_target_stale', 'teleop_output_loop_gap_recalibrate',
                      'measured_joint_feedback_stale')


def _transient(exc):
    return any(marker in str(exc) for marker in TRANSIENT_FAILURES)


def decode_input(text):
    if not isinstance(text, str) or len(text.encode("utf-8")) > MAX_WIRE_BYTES:
        raise ValueError("teleop_packet_too_large_or_invalid")

    def unique(pairs):
        value = {}
        for key, item in pairs:
            if key in value:
                raise ValueError("duplicate_json_field")
            value[key] = item
        return value

    value = json.loads(text, object_pairs_hook=unique)
    if not isinstance(value, dict):
        raise ValueError("invalid_teleop_packet")
    return value


class PreviewBus:
    def __init__(self, ros2, session, run_id):
        self.context, self.session, self.run_id = ros2.context, session, run_id
        if self.context.get_domain_id() != 42:
            raise ValueError("teleop_requires_domain_42")
        self.topic = session.input_topic
        self.executor = None
        self._transient_failures = 0
        self._closed = threading.Event()
        self._ready = threading.Event()
        self._status_lock = threading.Lock()
        self._error = None
        self._state = "starting"
        self._thread = threading.Thread(target=self._run, name="kuavo-teleop-preview", daemon=True)

    def start(self):
        if self._closed.is_set():
            raise RuntimeError("teleop_transport_cancelled")
        self._thread.start()
        if not self._ready.wait(3):
            self._closed.set()
            raise RuntimeError("teleop_transport_start_timeout")
        with self._status_lock:
            if self._error:
                raise RuntimeError(self._error)
        if self._closed.is_set():
            raise RuntimeError("teleop_transport_cancelled")

    def status(self):
        with self._status_lock:
            return {"state": self._state, "error": self._error, "domain_id": 42,
                    "thread_alive": self._thread.is_alive()}

    def close(self):
        self._closed.set()
        if self._thread.ident is not None and self._thread is not threading.current_thread():
            self._thread.join(3)
            if self._thread.is_alive():
                raise RuntimeError("teleop_transport_stop_timeout")

    def _receive(self, message):
        try:
            self.session.receive(decode_input(message.data), self.run_id)
        except (ValueError, TypeError, RecursionError) as exc:
            self.session.reject(exc, self.run_id)

    def _run(self):
        node = executor = None
        try:
            from rclpy.executors import SingleThreadedExecutor
            from rclpy.node import Node
            from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy, DurabilityPolicy
            from std_msgs.msg import String
            executor = SingleThreadedExecutor(context=self.context)
            node = Node("kuavo_teleop_preview", context=self.context)
            qos = QoSProfile(depth=16, reliability=ReliabilityPolicy.RELIABLE,
                             history=HistoryPolicy.KEEP_LAST, durability=DurabilityPolicy.VOLATILE)
            publisher = node.create_publisher(String, STATE_TOPIC, qos)
            node.create_subscription(String, self.topic, self._receive, qos)
            executor.add_node(node)
            with self._status_lock:
                self._state = "running"
            self._ready.set()
            next_step = 0.
            while not self._closed.is_set() and self.context.ok():
                executor.spin_once(timeout_sec=min(.02, max(0., next_step-time.monotonic())))
                # Drain bounded input, preserving grip/tracking edges in receive,
                # then solve only for the newest sample. Never replay a backlog.
                for _ in range(16):
                    if self._closed.is_set():
                        break
                    executor.spin_once(timeout_sec=0.)
                if time.monotonic() >= next_step and not self._closed.is_set():
                    next_step = time.monotonic()+1/30
                    self.session.step(self.run_id)
                    if self.executor is not None:
                        preview, engaged = self.session.output()
                        try:
                            self.executor.tick(preview, engaged)
                            self._transient_failures = 0
                        except Exception as exc:
                            if _transient(exc):
                                # A scheduler hiccup or one late frame must not end
                                # the operator's session; tolerate a short burst.
                                self._transient_failures += 1
                                if self._transient_failures > 15:
                                    self.session.reject(f"live_output_failed: {exc}", self.run_id)
                            else:
                                self.session.reject(f"live_output_failed: {exc}", self.run_id)
                        self.session.set_execution(self.executor.status())
                        self.session.set_execution(self.executor.status())
                    feedback = self.session.feedback(self.run_id)
                    if feedback is not None:
                        message = String()
                        message.data = json.dumps(feedback, allow_nan=False, separators=(",", ":"))
                        publisher.publish(message)
        except Exception as exc:
            with self._status_lock:
                self._error = f"{type(exc).__name__}: {exc}"
            self.session.reject("teleop_transport_error", self.run_id)
            logging.getLogger(__name__).exception("Kuavo preview transport failed")
        finally:
            if self.executor is not None:
                self.executor.stop_publishing("transport_stopped")
            try:
                if executor is not None:
                    if node is not None:
                        executor.remove_node(node)
                    executor.shutdown()
                if node is not None:
                    node.destroy_node()
            finally:
                with self._status_lock:
                    self._state = "error" if self._error else "stopped"
                self._ready.set()
