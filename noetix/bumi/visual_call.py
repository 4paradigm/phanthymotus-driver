"""Bumi visual calling card. No inference/model or remote lifecycle ownership."""
from __future__ import annotations

import copy
import json
import logging
import queue
import threading
import time
import uuid
from dataclasses import dataclass, field

from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import String
from visual_call_contract import CONFIG_SCHEMA, FRESHNESS, CallTracker, configuration


def topics(args):
    inputs = args.get("input_topics") or [args.get("input_topic", "")]
    if not isinstance(inputs, list) or not 1 <= len(inputs) <= 2 or any(not isinstance(t, str) or not t.startswith("/") for t in inputs):
        raise ValueError("connect one pose stream and optionally its /gesture stream")
    roots = {t.removesuffix("/gesture") for t in inputs}
    if len(roots) != 1:
        raise ValueError("pose and gesture must come from the same pose instance")
    root = roots.pop()
    if not root or root.endswith(("/skeleton", "/overlay_img")) or root not in inputs or len(inputs) != len(set(inputs)):
        raise ValueError("a per-frame pose input is required")
    return root, root + "/gesture"


@dataclass
class _Session:
    cancel: threading.Event = field(default_factory=threading.Event)
    ready: threading.Event = field(default_factory=threading.Event)
    jobs: queue.Queue = field(default_factory=lambda: queue.Queue(maxsize=1))
    node: object = None
    worker: object = None
    events: object = None
    text: object = None
    task_cancel: object = None
    disposing: bool = False
    disposed: bool = False


class VisualCallPlugin:
    def __init__(self, plugin_config, namespace, executor, loco_plugin, *, wall=time.time, mono=time.monotonic):
        self._lock = threading.RLock()
        self._executor, self._loco = executor, loco_plugin
        self._wall, self._mono = wall, mono
        values = {k: v for k, v in plugin_config.items() if k != "enabled"}
        self._tracker = CallTracker(values)
        self._active = None
        self._sessions = []
        self._input = ()
        self._generation = 0
        self._last_event = None
        self._reported = None
        self._events_topic = f"/{namespace}/visual_call/events"
        self._text_topic = f"/{namespace}/visual_call/response_text"

    def get_tools(self):
        return [{
            "name": "visual_call", "type": "actuator", "multiInstance": False,
            "description": "明确挥手呼唤 Bumi；连续确认后仅在空闲 walking 模式挥手并提交应答文本。不自动使能或抢占其他动作。",
            "inputSchema": {
                "type": "object",
                "properties": {
                    "action": {"type": "string", "enum": ["start", "stop", "info", "config"]},
                    "input_topic": {"type": "string"},
                    "input_topics": {"type": "array", "items": {"type": "string"}, "minItems": 1, "maxItems": 2},
                    "config": copy.deepcopy(CONFIG_SCHEMA),
                },
                "required": ["action"],
                "x-resource": ["base", "mouth"],
                "x-action-params": {"start": {"params": ["input_topic", "input_topics"]},
                                    "stop": {"params": []}, "info": {"params": []}, "config": {"params": ["config"]}},
            },
            "configSchema": copy.deepcopy(CONFIG_SCHEMA),
            "topic_in": [{"format": "data/json", "desc": "逐帧 pose（必接）"},
                         {"format": "data/json", "desc": "同实例 /gesture（可按后缀推导）"}],
            "topic_out": [{"topic": self._events_topic, "format": "data/json", "desc": "呼唤与状态事件"},
                          {"topic": self._text_topic, "format": "data/json", "desc": "仅应答文本，连接 TTS"}],
        }]

    def start(self):
        """Bundle startup deliberately does not subscribe or arm this card."""

    def _snapshot(self, error=None):
        pending = bool(self._sessions and self._active is None)
        return {
            "ok": error is None,
            "state": "error" if error else "running" if self._active else "stopping" if pending else "idle",
            "status": self._tracker.status if self._active else "idle",
            "reason": self._tracker.reason,
            "error": error,
            "topic_in": [{"topic": t, "format": "data/json"} for t in self._input],
            "topic_out": self.get_tools()[0]["topic_out"],
            "freshness_scope": FRESHNESS,
            "capture_delay_checked": False,
            "distance_mode": "bbox_ratio" if self._tracker.config["bbox_height_ratio_min"] is not None else "disabled",
            "config": dict(self._tracker.config),
            "last_event": copy.deepcopy(self._last_event),
            "counters": dict(self._tracker.counts),
        }

    def dispatch(self, action, args):
        if action == "start":
            return self._start(args)
        if action == "stop":
            self.stop()
        elif action == "config":
            try:
                nested = args.get("config", {})
                if not isinstance(nested, dict):
                    raise TypeError("config must be an object")
                flat = {k: v for k, v in args.items() if k not in ("action", "_tool_name", "config")}
                if set(nested) & set(flat):
                    raise ValueError("duplicate config fields")
                with self._lock:
                    merged = configuration({**nested, **flat}, self._tracker.config)
                    self._tracker.config = merged
                    self._tracker.reset("config_changed")
                    if self._active and self._active.task_cancel:
                        self._active.task_cancel.set()
            except (ValueError, TypeError) as error:
                with self._lock:
                    return self._snapshot(str(error))
        elif action != "info":
            with self._lock:
                return self._snapshot(f"unknown action: {action}")
        self._reap()
        with self._lock:
            if self._active:
                self._tracker.tick(self._wall(), self._mono())
                if self._tracker.status == "stale" and self._active.task_cancel:
                    self._active.task_cancel.set()
            return self._snapshot()

    def _start(self, args):
        self._reap()
        try:
            inputs = topics(args)
            if self._loco is None:
                raise ValueError("plugins.loco.enabled and HighController are required")
            if self._executor is None:
                raise ValueError("ROS executor is required")
        except ValueError as error:
            with self._lock:
                return self._snapshot(str(error))
        with self._lock:
            if self._active:
                return self._snapshot(None if inputs == self._input else "stop before rebinding pose input")
            if self._sessions:
                return self._snapshot("previous lifecycle is still stopping")
            self._generation += 1
            generation = self._generation
            session = _Session()
            self._sessions.append(session)
        error = None
        try:
            subscription_qos = QoSProfile(
                reliability=ReliabilityPolicy.BEST_EFFORT, history=HistoryPolicy.KEEP_LAST,
                depth=10, durability=DurabilityPolicy.VOLATILE)
            publication_qos = QoSProfile(
                reliability=ReliabilityPolicy.RELIABLE, history=HistoryPolicy.KEEP_LAST,
                depth=10, durability=DurabilityPolicy.VOLATILE)
            session.node = Node("bumi_visual_call")
            session.events = session.node.create_publisher(String, self._events_topic, publication_qos)
            session.text = session.node.create_publisher(String, self._text_topic, publication_qos)
            session.node.create_subscription(String, inputs[0], lambda msg: self._receive(session, msg, False), subscription_qos)
            session.node.create_subscription(String, inputs[1], lambda msg: self._receive(session, msg, True), subscription_qos)
            session.node.create_timer(0.05, lambda: self._tick(session))
            self._executor.add_node(session.node)
            with self._lock:
                if generation == self._generation and not session.cancel.is_set():
                    self._active = session
                    self._input = inputs
                    self._tracker.reset()
                    self._tracker.busy = False
                    self._reported = None
                else:
                    session.cancel.set()
            session.worker = threading.Thread(target=self._respond, args=(session,), name="bumi_visual_call", daemon=True)
            session.worker.start()
        except Exception as exc:  # noqa: BLE001 -- roll back partially created ROS resources
            error = f"visual_call startup failed: {exc}"
            session.cancel.set()
            with self._lock:
                if self._active is session:
                    self._active = None
        finally:
            session.ready.set()
        if session.cancel.is_set():
            self._reap(join=True)
        with self._lock:
            return self._snapshot(error)

    def stop(self):
        with self._lock:
            self._generation += 1
            self._active = None
            self._tracker.reset("stopped")
            for session in self._sessions:
                session.cancel.set()
                if session.task_cancel:
                    session.task_cancel.set()
        # Cancel first; resource creation, disposal and thread joining are all
        # outside the state lock. An in-flight SDK wave is never reset here.
        self._reap(join=True)

    def _reap(self, join=False):
        with self._lock:
            sessions = [s for s in self._sessions if s.cancel.is_set()]
        for session in sessions:
            if not session.ready.is_set():
                continue
            with self._lock:
                dispose = not session.disposing
                session.disposing = True
            if dispose:
                destroyed = session.node is None
                try:
                    if session.node is not None:
                        try:
                            self._executor.remove_node(session.node)
                        except Exception as exc:  # noqa: BLE001 -- destruction must still run
                            logging.getLogger(__name__).warning("visual_call remove_node: %s", exc)
                        session.node.destroy_node()
                        destroyed = True
                except Exception as exc:  # noqa: BLE001 -- retain failed cleanup for retry
                    with self._lock:
                        self._tracker.counts["cleanup_error"] = self._tracker.counts.get("cleanup_error", 0) + 1
                    # Other sessions and thread cleanup must still run.
                    logging.getLogger(__name__).warning("visual_call cleanup: %s", exc)
                finally:
                    with self._lock:
                        session.disposed = destroyed
                        session.disposing = destroyed
            worker = session.worker
            if join and worker and worker.ident is not None and worker is not threading.current_thread():
                worker.join(timeout=3.5)
            with self._lock:
                if (session.disposed and (worker is None or not worker.is_alive() or worker is threading.current_thread())
                        and session in self._sessions):
                    self._sessions.remove(session)

    def _valid(self, session):
        return self._active is session and not session.cancel.is_set()

    def _receive(self, session, message, gesture):
        try:
            if len(message.data) > 262144:
                raise ValueError("pose payload too large")
            payload = json.loads(message.data, parse_constant=lambda value: (_ for _ in ()).throw(ValueError(value)))
        except (ValueError, TypeError):
            with self._lock:
                if self._valid(session) and not gesture:
                    self._tracker.invalidate("invalid_message")
                    if session.task_cancel:
                        session.task_cancel.set()
                    self._report(session)
            return
        with self._lock:
            if not self._valid(session):
                return
            wall, mono = self._wall(), self._mono()
            revision = self._tracker.revision
            self._tracker.tick(wall, mono)
            trigger = (self._tracker.gesture if gesture else self._tracker.pose)(payload, wall, mono)
            if self._tracker.revision != revision and session.task_cancel:
                session.task_cancel.set()
            if trigger:
                trigger.update(event_id=uuid.uuid4().hex, cancel=threading.Event(),
                               response_text=self._tracker.config["response_text"])
                session.task_cancel = trigger["cancel"]
                session.jobs.put_nowait(trigger)
            self._report(session)

    def _tick(self, session):
        with self._lock:
            if self._valid(session):
                self._tracker.tick(self._wall(), self._mono())
                if self._tracker.status == "stale" and session.task_cancel:
                    session.task_cancel.set()
                self._report(session)

    def _publish(self, publisher, payload):
        message = String()
        message.data = json.dumps(payload, ensure_ascii=False, allow_nan=False)
        publisher.publish(message)

    def _report(self, session, *, event="state_changed", task=None, response=None, reason=None):
        """Called under RLock: no publisher can race node destruction in stop."""
        marker = (self._tracker.status, self._tracker.reason)
        if event == "state_changed" and marker == self._reported:
            return
        task = task or {}
        position = task.get("position")
        payload = {
            "schema": "bumi.visual_call/1", "event": event, "priority": int(event == "call_detected"),
            "status": self._tracker.status, "reason": reason or self._tracker.reason,
            "event_id": task.get("event_id"), "track_id": task.get("track_id"), "gesture": task.get("gesture"),
            "position": position, "horizontal_offset": position[0] if position else None,
            "offset_convention": "image_center_0_right_positive", "timestamp": self._wall(),
            "source_timestamp": task.get("source_timestamp"), "freshness_scope": FRESHNESS,
            "capture_delay_checked": False,
            "response": response or {"action": "wave", "action_status": "not_requested", "command_sent": False,
                                     "speech_status": "not_requested"},
        }
        self._last_event = payload
        try:
            self._publish(session.events, payload)
            self._reported = marker
        except Exception:  # noqa: BLE001 -- a lost diagnostic must not break the executor
            self._tracker.counts["event_publish_failed"] = self._tracker.counts.get("event_publish_failed", 0) + 1

    def _respond(self, session):
        while not session.cancel.is_set():
            try:
                task = session.jobs.get(timeout=0.05)
            except queue.Empty:
                continue
            result = {"command_sent": False}
            response = {"action": "wave", "action_status": "cancelled", "command_sent": False,
                        "speech_status": "cancelled"}
            reason = "cancelled"
            try:
                with self._lock:
                    self._tracker.tick(self._wall(), self._mono())
                    if not self._valid(session) or self._tracker.status == "stale":
                        task["cancel"].set()
                if not task["cancel"].is_set():
                    result = self._loco.try_visual_greeting(task["cancel"])
                    response.update(command_sent=bool(result.get("command_sent")),
                                    action_status=result.get("state", "failed"), speech_status="not_requested")
                    reason = result.get("reason", "action_failed")
                with self._lock:
                    self._tracker.tick(self._wall(), self._mono())
                    if self._valid(session) and not task["cancel"].is_set() and self._tracker.status != "stale":
                        if result.get("command_sent") and result.get("state") in ("running", "accepted_unconfirmed"):
                            self._report(session, event="call_detected", task=task, response=response, reason="action_accepted")
                            try:
                                self._publish(session.text, {"text": task["response_text"], "event_id": task["event_id"]})
                                response["speech_status"], reason = "submitted", "text_submitted"
                            except Exception:  # noqa: BLE001 -- do not retry an audio submission
                                response["speech_status"], reason = "failed", "publish_failed"
                        else:
                            self._report(session, event="ignored", task=task, response=response, reason=reason)
                    else:
                        response["speech_status"], reason = "cancelled", "cancelled"
            except Exception:  # noqa: BLE001 -- SDK/ROS boundary, always retire this job
                response["action_status"], reason = "failed", "action_failed"
            finally:
                with self._lock:
                    self._tracker.finish(reason)
                    if self._valid(session):
                        self._report(session, event="response_update", task=task, response=response, reason=reason)
                    session.task_cancel = None
                session.jobs.task_done()
        self._reap()
