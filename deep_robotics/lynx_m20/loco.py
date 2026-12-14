"""High-level locomotion; reuse M20Nodes' sole motion stream and feedback."""
from __future__ import annotations

import math
import threading
import time
from uuid import uuid4

from common.snapshot_archive import CompletionGate, acp_notify
from common.vendor_runtime import action_schema, tool

GAITS = {"basic": 0x1001, "standard_stairs": 0x1003, "agile_flat": 0x3002, "agile_stairs": 0x3003}
MOTION_STATES = {"idle": 0, "stand": 1, "soft_estop": 2, "damping": 3, "lie": 4, "rl_control": 17}
MODES = {"normal": 0, "navigation": 1, "assist": 2}
FEEDBACK_TIMEOUT = 10.0


class _ActionId(str):
    response_mark = "loco"


def native_reply_state(result, message_type, command):
    """A matching reply is not physical completion; unknown ack semantics stay unknown."""
    if not isinstance(result, dict) or result.get("state") == "disabled":
        return "error"
    body = result.get("PatrolDevice")
    if not isinstance(body, dict) or (body.get("Type"), body.get("Command")) != (message_type, command):
        return "error"
    items = body.get("Items")
    if not isinstance(items, dict):
        return "error"
    codes = [source[k] for source in (body, items) for k in ("ErrorCode", "ErrCode")
             if k in source]
    if any(type(code) not in (int, str) or code not in (0, "0") for code in codes):
        return "error"
    # Other firmware may use one of these explicit error markers. Do not
    # infer success from an unfamiliar Result/Ret field or a generic echo.
    for source in (body, items):
        if source.get("Error") not in (None, False, 0, "0", ""):
            return "error"
        for key in ("Code", "Result", "Ret"):
            value = source.get(key)
            if type(value) in (int, str):
                try:
                    if int(value) != 0:
                        return "error"
                except ValueError:
                    pass
    # The documented transport confirms correlation, not command semantics.
    return "accepted" if codes else "reply_received"


def _number(value, field, low, high):
    if type(value) not in (int, float) or not math.isfinite(value) or not low <= value <= high:
        raise ValueError(f"{field} must be a finite number in [{low}, {high}]")
    return float(value)


class M20MotionPlugin:
    """Public Card ID is loco. Python class name retained for sibling-PR compatibility."""
    ACTIONS = {
        "stand": (["transport"], "起立，等待新鲜运动反馈；ROS 2 按 1→17 推进"),
        "lie": (["transport"], "静止后趴下，等待反馈"),
        "soft_estop": (["transport"], "触发软急停（非硬急停复位）"),
        "gait": (["transport", "gait"], "切换步态，等待反馈"),
        "mode": (["mode", "confirm"], "切换工作模式，原生回复不代表物理状态已确认"),
        "axis": (["x", "y", "yaw", "duration"], "归一化轴控制；复用既有定时速度流"),
        "velocity": (["transport", "x", "y", "yaw", "duration"], "导航速度控制；复用既有定时速度流"),
        "stopmotion": (["transport"], "发送零速度停止当前本地速度流"),
    }

    def __init__(self, nodes):
        self.nodes = nodes
        if not hasattr(nodes, "chassis_lock"):
            nodes.chassis_lock = threading.RLock()
        self._transition = None
        self._gate = CompletionGate()

    def get_tool(self):
        result = tool("loco", "actuator", "山猫 M20 高层运动、步态及工作模式", action_schema(self.ACTIONS, {
            "transport": {"type": "string", "enum": ["native", "ros2"], "default": "native"},
            "gait": {"type": "string", "enum": list(GAITS)},
            "mode": {"type": "string", "enum": list(MODES)},
            "confirm": {"type": "boolean", "description": "模式切换必须显式 true"},
            "x": {"type": "number", "minimum": -1, "maximum": 1, "examples": [1, -1],
                  "description": "Use +/-1; blank=0. Forward/backward normalized axis [-1, 1]."},
            "y": {"type": "number", "minimum": -1, "maximum": 1, "examples": [0.5, -0.5],
                  "description": "Use |y| >= 0.5; blank=0. Left/right normalized axis [-1, 1]."},
            "yaw": {"type": "number", "minimum": -1, "maximum": 1, "examples": [0.4, -0.4],
                    "description": "Use +/-0.4; blank=0. Normalized yaw axis [-1, 1]; physical rate not calibrated."},
            "duration": {"type": "number", "minimum": 0, "maximum": 60, "default": 1,
                         "description": "秒；0 表示持续至显式停止，保持原契约"},
        }))
        schema = result["inputSchema"]
        schema["x-resource"] = "base"
        schema["x-is-dangerous"] = True
        schema["x-completion"] = {"actions": ["stand", "lie", "soft_estop", "gait"], "timeout": 30}
        return result

    def start(self):
        pass

    def stop(self):
        with self.nodes.chassis_lock:
            self.cancel_transition("bundle_stop")
            try:
                self._pause_servo("loco.stop")
            finally:
                self.nodes.stop_velocity(reason="bundle_stop")

    def response_sent(self, action_id):
        self._gate.release(action_id)

    def _pause_servo(self, reason):
        servo = getattr(self.nodes, "loco_servo", None)
        if servo is not None:
            servo.pause_for_explicit_command(reason=reason)

    def _feedback(self):
        return self.nodes.motion_feedback()

    def _validate(self, action, args):
        if action not in self.ACTIONS:
            raise ValueError(f"unsupported loco action: {action}")
        transport = args.get("transport", "native")
        if transport not in ("native", "ros2"):
            raise ValueError("invalid transport")
        if action == "mode":
            if args.get("mode") not in MODES or args.get("confirm") is not True or transport != "native":
                raise ValueError("mode requires valid mode, native transport and confirm=true")
        if action == "gait" and args.get("gait") not in GAITS:
            raise ValueError("invalid gait")
        if action == "axis" and transport != "native":
            raise ValueError("axis only supports native transport")
        if action in ("axis", "velocity"):
            values = {key: _number(args.get(key.lower(), 0), key, -1, 1)
                      for key in ("X", "Y", "Yaw")}
            values.update({"Z": 0.0, "Roll": 0.0, "Pitch": 0.0})
            return transport, values, _number(args.get("duration", 1), "duration", 0, 60)
        return transport, None, None

    def cancel_transition(self, reason):
        with self.nodes.chassis_lock:
            current = self._transition
            if current is not None:
                current["reason"] = reason
                current["cancel"].set()
                self._transition = None
            self.nodes.pending_motion_transition = False

    def _end_transition(self, transition, status, result):
        with self.nodes.chassis_lock:
            if self._transition is transition:
                self._transition = None
                self.nodes.pending_motion_transition = False
            if transition["cancel"].is_set():
                status = "cancelled"
                result = {"reason": transition["reason"], "physical_confirmed": False}
        action_id = transition["id"]
        event = {"completed": "motion_action_completed", "cancelled": "motion_action_cancelled",
                 "error": "motion_command_failed"}[status]
        self.nodes.publish_motion_event(event, request_id=str(action_id), action=transition["action"],
                                        **result)
        if self._gate.wait(action_id, 5):
            acp_notify(action_id, status, result, "loco", retries=1)

    def _wait_transition(self, transition):
        status, result = "error", {"reason": "feedback_timeout", "physical_confirmed": False}
        try:
            while time.monotonic() < transition["deadline"]:
                with self.nodes.chassis_lock:
                    if self._transition is not transition or transition["cancel"].is_set():
                        break
                    feedback = self._feedback()
                    if feedback["fresh"] and feedback["sequence"] > transition["baseline"]:
                        observed = feedback.get(transition["field"])
                        if type(observed) is not int:
                            observed = None
                        if transition["ros_stand"] and observed == 1:
                            # The same chassis lock serializes this second phase with cancellation.
                            self.nodes.publish_motion_state(17)
                            transition["baseline"] = feedback["sequence"]
                            transition["ros_stand"] = False
                        elif observed in transition["expected"]:
                            status = "completed"
                            result = {"observed": {transition["field"]: observed},
                                      "feedback_sequence": feedback["sequence"],
                                      "physical_confirmed": False, "feedback_confirmed": True,
                                      "confirmation_scope": "reported_target_state_only"}
                            break
                transition["cancel"].wait(0.05)
        except Exception as exc:
            result = {"reason": "feedback_or_transition_error", "error_type": type(exc).__name__,
                      "physical_confirmed": False}
        self._end_transition(transition, status, result)

    def _start_transition(self, action, transport, request_id, result, baseline, field, expected):
        action_id = _ActionId(request_id)
        transition = {"id": action_id, "action": action, "baseline": baseline, "field": field,
                      "expected": expected, "ros_stand": action == "stand" and transport == "ros2",
                      "deadline": time.monotonic() + FEEDBACK_TIMEOUT, "cancel": threading.Event(),
                      "reason": "replaced"}
        self._gate.open(action_id)
        self._transition = transition
        self.nodes.pending_motion_transition = True
        threading.Thread(target=self._wait_transition, args=(transition,), daemon=True,
                         name="m20-loco-feedback").start()
        return {**result, "state": "accepted", "action_id": action_id,
                "reply_state": result["state"], "physical_confirmed": False,
                "completion_timeout": FEEDBACK_TIMEOUT}

    def _request(self, t, c, items, request_id, action):
        result = self.nodes.native.request(t, c, items)
        state = native_reply_state(result, t, c)
        event = {"error": "motion_command_failed", "accepted": "motion_request_accepted",
                 "reply_received": "motion_reply_received"}[state]
        self.nodes.publish_motion_event(event, action=action, request_id=request_id,
                                        reply_state=state, physical_confirmed=False)
        return {**result, "state": state, "request_id": request_id, "physical_confirmed": False}

    def dispatch(self, action, args):
        if action in ("start", "info"):
            return {"state": "ready", "pending_transition": self._transition is not None}
        if action == "stop":
            self.stop()
            return {"state": "idle", "physical_confirmed": False}
        request_id = f"m20_{action}_{uuid4().hex}"
        try:
            transport, values, duration = self._validate(action, args)
            with self.nodes.chassis_lock:
                navigation_active = getattr(self.nodes, "navigation_active", lambda: False)
                if action not in ("stopmotion", "soft_estop") and navigation_active():
                    self.nodes.publish_motion_event("motion_command_failed", action=action,
                                                    request_id=request_id, reason="navigation_busy")
                    return {"state": "error", "reason": "navigation_busy", "request_id": request_id}
                self.nodes.publish_motion_event("motion_requested", action=action, request_id=request_id,
                                                transport=transport,
                                                arguments={k: args[k] for k in ("mode", "gait", "x", "y", "yaw", "duration") if k in args})
                self.cancel_transition("replaced_by_" + action)
                self._pause_servo("loco." + action)
                if action == "stopmotion":
                    self.nodes.stop_velocity(reason="command")
                    return {"state": "stopped", "request_id": request_id,
                            "physical_confirmed": False, "confirmation_scope": "zero_frames_sent"}
                if action in ("stand", "lie", "soft_estop", "gait", "mode") and getattr(self.nodes, "_motion_command", None) is not None:
                    self.nodes.stop_velocity(reason="transition")
                if action == "mode":
                    return self._request(1101, 5, {"Mode": MODES[args["mode"]]}, request_id, action)
                if action in ("axis", "velocity"):
                    if transport == "native":
                        r = self.nodes.set_native_velocity(21 if action == "axis" else 25, values, duration,
                                                           request_id=request_id)
                    else:
                        r = self.nodes.set_ros_velocity(values["X"], values["Y"], values["Yaw"], duration,
                                                        request_id=request_id)
                    return {**r, "request_id": request_id, "physical_confirmed": False}

                if action == "gait":
                    target = GAITS[args["gait"]]
                    field, expected = "gait", {target}
                    if transport == "native":
                        r = self._request(2, 23, {"GaitParam": target}, request_id, action)
                    else:
                        r = self.nodes.publish_gait(target)
                else:
                    target = {"stand": 1, "lie": 4, "soft_estop": 2}[action]
                    field, expected = "state", {17} if action == "stand" else {target}
                    if transport == "native":
                        r = self._request(2, 22, {"MotionParam": target}, request_id, action)
                    else:
                        r = self.nodes.publish_motion_state(target)
                if r.get("state") not in ("accepted", "reply_received", "published"):
                    return r
                if transport == "ros2":
                    self.nodes.publish_motion_event("motion_request_published", action=action,
                                                    request_id=request_id, physical_confirmed=False)
                # Only samples received after the dispatch boundary can confirm the request.
                baseline = self._feedback()["sequence"]
                return self._start_transition(action, transport, request_id, r, baseline, field, expected)
        except Exception as exc:
            self.nodes.publish_motion_event("motion_command_failed", action=action, request_id=request_id,
                                            error_type=type(exc).__name__, physical_confirmed=False)
            raise


class M20MotionEventsPlugin:
    """Existing topic remains a read-only view of the single event publisher."""
    def __init__(self, nodes):
        self.nodes = nodes
        self._running = False

    def get_tool(self):
        return tool("motion_events", "sensor", "运动命令回执、真实反馈和流停止事件；非物理停稳保证",
                    topic_out=[{"topic": self.nodes.motion_event_topic, "format": "data/json"}])

    def start(self):
        pass

    def stop(self):
        self._running = False

    def dispatch(self, action, args):
        if action == "start":
            self._running = True
        elif action == "stop":
            self._running = False
            return {"state": "idle", "shared_sampling": True}
        elif action not in ("info", "motion_events"):
            return None
        return {"state": "ready" if action == "start" else "running" if self._running else "idle",
                "topic_out": self.get_tool()["topic_out"], "shared_sampling": True,
                "event_error": getattr(self.nodes, "motion_event_error", None)}
