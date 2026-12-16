"""Continuous Q5 neck velocity control over the Agent Core DDS bus."""

from __future__ import annotations

import copy
import json
import math
import queue
import re
import threading
import time

from body_command import get_router
from common.control import ControlSink
from joint_limits import JOINT_LIMITS, limits_for
from q5_media_bridge import HEAD_ZERO_QUEUE_DEPTH


CARD = "head_servo"
# Navi port 2 is separate from the chassis velocity stream on port 0.
INPUT_FORMAT = "control/head_velocity"
INPUT_TOPIC = "/actucore/navi/head_cmd"
JOINTS = ("neck_pitch_joint", "neck_yaw_joint")
TICK_S = 0.05
MAX_INTEGRATION_S = 0.15
WATCHDOG_MS = 500
MAX_OBS_AGE_MS = 600
MAX_SPEED = (0.20, 0.25)
MAX_LEAD_RAD = 0.05
SOFT_MARGIN_RAD = 0.03
SOFT_LIMITS = {
    name: (JOINT_LIMITS[name][0] + SOFT_MARGIN_RAD, JOINT_LIMITS[name][1] - SOFT_MARGIN_RAD)
    for name in JOINTS
}
CONFIG_LIMITS = {"max_wy": MAX_SPEED[0], "max_wz": MAX_SPEED[1], "max_lead_deg": math.degrees(MAX_LEAD_RAD)}
CONFIG_DESCRIPTIONS = {
    "max_wy": "俯仰角速度上限（rad/s）",
    "max_wz": "偏航角速度上限（rad/s）",
    "max_lead_deg": "目标位置相对实际位置的最大领先角度（度）",
}
FEEDBACK_AGE_MS = 500
FSM_AGE_MS = 2500
LIFECYCLE_MAX_AGE_S = 2.5
SUBSCRIPTION_TIMEOUT_S = 1.0
MPC_POLL_S = 0.15
MPC_MAX_AGE_S = 0.4
# FaultStatus.msg declares byte constants, while its level field is uint8.
FAULT_LEVEL_CRITICAL = 1
FAULT_LEVEL_ERROR = 2
TOPIC_PATTERN = re.compile(r"(?:/[a-zA-Z_][a-zA-Z0-9_]*)+")


def _clamp(value, lower, upper):
    return max(lower, min(value, upper))


class _RobotInterlocks:
    """Read Q5 faults and confirm that the vendor MPC is idle."""

    def __init__(self, executor):
        from rclpy.node import Node
        from xbot_common_interfaces.msg import FaultArray
        from xbot_common_interfaces.srv import StringMessage

        self.node = Node("q5_head_servo")
        self.blocking_fault = None
        self.node.create_subscription(FaultArray, "/fault_array_agg", self._on_faults, 10)
        self.client = self.node.create_client(StringMessage, "/teleoperation/service")
        self.request = StringMessage.Request()
        self.request.data = json.dumps({"type": "mpc", "message": '{"command":"query"}'})
        executor.add_node(self.node)
        self.pending = None
        self.sent_at = float("-inf")
        self.idle_at = float("-inf")

    def poll(self, now):
        if self.pending is not None and self.pending.done():
            try:
                response = self.pending.result()
                status = json.loads(response.message)["status"]
                idle = response.result and type(status) is int and status == 0
            except Exception:
                idle = False
            self.idle_at = self.sent_at if idle else float("-inf")
            self.pending = None
        elif self.pending is not None and now - self.sent_at >= MPC_MAX_AGE_S:
            self.client.remove_pending_request(self.pending)
            self.pending = None
            self.idle_at = float("-inf")
        if self.pending is None and now - self.sent_at >= MPC_POLL_S:
            if self.client.service_is_ready():
                self.pending = self.client.call_async(self.request)
                self.sent_at = now
            else:
                self.idle_at = float("-inf")

    def idle(self, now):
        return now - self.idle_at <= MPC_MAX_AGE_S

    def _on_faults(self, message):
        self.blocking_fault = next(
            (f"{fault.joint_name or 'Q5'} fault {fault.fault_code}"
             for fault in message.faults if fault.is_active
             and (fault.level <= FAULT_LEVEL_CRITICAL or
                  (fault.joint_name in JOINTS and fault.level <= FAULT_LEVEL_ERROR))),
            None,
        )


class Plugin:
    def __init__(self, config, namespace, executor, client):
        self._client = client
        self._router = get_router(client, executor)
        self._bridge = getattr(client, "head_servo_bridge", None)
        self._dry_run = config.get("dry_run", True)
        self._signs = (config.get("pitch_sign", 1), config.get("yaw_sign", 1))
        if type(self._dry_run) is not bool or any(type(v) is not int or v not in (-1, 1) for v in self._signs):
            raise ValueError("dry_run must be boolean and pitch_sign/yaw_sign must be +1 or -1")
        self._interlocks = _RobotInterlocks(executor) if not self._dry_run and executor is not None else None
        self._descriptor = {
            "control_interface": "motus.control/1",
            "mode": "twist",
            "dof": 6,
            "joint_names": ["vx", "vy", "vz", "wx", "wy", "wz"],
            "frame": "neck_pitch_link",
            "units": {"linear": "m/s", "angular": "rad/s", "time": "s"},
            "limits": {
                "lower": [0.0] * 4 + [-v for v in MAX_SPEED],
                "upper": [0.0] * 4 + list(MAX_SPEED),
                "min_magnitude": [0.0] * 6,
                "max_delta_per_step": [TICK_S] * 6,
                "zero_immediate": True,
            },
            "rate": {"expected_hz": 1 / TICK_S, "max_hz": 1 / TICK_S,
                     "watchdog_ms": WATCHDOG_MS, "max_obs_age_ms": MAX_OBS_AGE_MS},
            "groups": [{"name": "head", "offset": 0, "count": 6, "unit": "rad/s", "resource": "head"}],
            "force_torque": None,
            "dry_run": self._dry_run,
        }
        self._settings = dict(CONFIG_LIMITS)
        self._settings, self._descriptor = self._candidate(config)
        self._last_twist = (0.0,) * 6
        self._lock = threading.Lock()
        self._shutdown = threading.Event()
        self._worker = None
        self._state = "idle"
        self._topic = INPUT_TOPIC
        self._session = None
        self._session_number = 0
        self._subscription = "inactive"
        self._subscription_deadline = 0.0
        self._sink = None
        self._target = None
        self._last_apply = None
        self._moving_axes = (False, False)
        self._needs_hold = False
        self._hold_status = "not_needed"
        self._counts = dict(received=0, published=0, dry_run=0, holds=0, malformed=0)
        self._reason = ""
        self._last_verdict = None

    def _candidate(self, args):
        settings = self._settings.copy()
        for key, ceiling in CONFIG_LIMITS.items():
            value = args.get(key, settings[key])
            if type(value) not in (int, float) or not 0 < value <= ceiling:
                raise ValueError(f"{key} must be a number in (0, {ceiling}]")
            settings[key] = float(value)
        descriptor = copy.deepcopy(self._descriptor)
        speeds = [settings["max_wy"], settings["max_wz"]]
        descriptor["limits"]["lower"][4:] = [-v for v in speeds]
        descriptor["limits"]["upper"][4:] = speeds
        return settings, descriptor

    def _configure(self, args):
        unknown = args.keys() - CONFIG_LIMITS.keys() - {"instance_id"}
        if unknown:
            raise ValueError(f"unsupported head_servo settings: {sorted(unknown)}")
        settings, descriptor = self._candidate(args)
        if self._sink is not None:
            self._sink.reconfigure(descriptor)
            # Keep the slew baseline inside tighter bounds without resetting sequence or TTL.
            upper = descriptor["limits"]["upper"]
            self._last_twist = tuple(_clamp(v, -cap, cap) for v, cap in zip(self._last_twist, upper))
            self._sink.rebase(self._last_twist)
        self._settings, self._descriptor = settings, descriptor

    def get_tool(self):
        fields = {
            key: {"type": "number", "exclusiveMinimum": 0, "maximum": ceiling,
                  "description": CONFIG_DESCRIPTIONS[key]}
            for key, ceiling in CONFIG_LIMITS.items()
        }
        return {
            "name": CARD, "type": "actuator", "multiInstance": False,
            "description": "Q5 连续头部角速度控制，接收 wy（俯仰，下为正）和 wz（偏航，左为正）。",
            "topic_in": [{"format": INPUT_FORMAT,
                          "desc": "motus.control/1 六轴 twist，须携带 Unix 毫秒观测时间戳 obs_stamp_ms"}],
            "configSchema": {"type": "object", "properties": {
                key: {**field, "default": self._settings[key]} for key, field in fields.items()
            }},
            "inputSchema": {
                "type": "object", "required": ["action"],
                "properties": {
                    "action": {"type": "string", "enum": ["start", "pause", "resume", "stop", "info", "config"]},
                    **fields,
                    "input_topic": {"type": "string", "default": INPUT_TOPIC},
                },
                "x-resource": ["head"],
                "x-is-dangerous": True,
                "x-hooks": {"on_interrupt_motion": {"action": "pause"},
                            "on_interrupt_all": {"action": "pause"}},
                "x-action-params": {
                    "config": {"params": list(CONFIG_LIMITS), "description": "调整头部角速度和领先角度上限"},
                    "start": {"params": ["input_topic", *CONFIG_LIMITS], "description": "订阅头部速度话题"},
                    "pause": {"params": [], "description": "暂停并保持当前位置"},
                    "resume": {"params": [], "description": "重新获取控制权并恢复订阅"},
                    "stop": {"params": [], "description": "停止速度订阅并释放控制权"},
                    "info": {"params": [], "description": "查看协议、限位及执行状态"},
                },
            },
        }

    def start(self):
        if self._worker is None:
            self._worker = threading.Thread(target=self._run, name="q5_head_servo", daemon=True)
            self._worker.start()

    def stop(self):
        self._shutdown.set()
        with self._lock:
            self._deactivate("idle")
        if self._worker is not None:
            self._worker.join()

    def dispatch(self, action, args):
        with self._lock:
            try:
                if action == "start":
                    if self._state != "idle":
                        raise ValueError("head_servo already started")
                    if "dry_run" in args:
                        raise ValueError("dry_run is fixed by the Q5 bundle configuration")
                    supplied_topics = args.get("input_topics") or []
                    if not isinstance(supplied_topics, list):
                        raise ValueError("input_topics must be an array")
                    topic = args.get("input_topic") or (supplied_topics[0] if supplied_topics else INPUT_TOPIC)
                    if not isinstance(topic, str) or TOPIC_PATTERN.fullmatch(topic) is None:
                        raise ValueError("input_topic must be an absolute ROS topic")
                    self._activate(topic, args)
                elif action == "config":
                    self._configure(args)
                elif action == "resume":
                    if self._state == "paused":
                        self._activate(self._topic, {})
                elif action == "pause":
                    if self._state == "running":
                        self._deactivate("paused")
                elif action == "stop":
                    self._deactivate("idle")
                elif action != "info":
                    return None
            except (ValueError, RuntimeError, OSError) as exc:
                # Agent Core uses state, not ok, to detect a failed project start.
                return {"ok": False, "state": "error", "servo_state": self._state,
                        "error": str(exc), "message": str(exc)}
            return {
                "ok": action not in ("pause", "stop") or (
                    self._hold_status != "blocked" and self._subscription != "unsubscribe_failed"
                ),
                "state": self._state, "dry_run": self._dry_run,
                "config": self._settings.copy(),
                "input_topic": self._topic,
                "topic_in": [{"topic": self._topic, "format": INPUT_FORMAT}],
                "control_interface": copy.deepcopy(self._descriptor),
                "subscription": self._subscription, "hold_status": self._hold_status,
                "joint_limits_rad": limits_for(JOINTS),
                "soft_limits_rad": dict(SOFT_LIMITS),
                "actual_rad": self._feedback(),
                "target_rad": dict(self._target) if self._target is not None else None,
                "last_verdict": self._last_verdict, "reason": self._reason,
                "counts": dict(self._counts),
                "sink": self._sink.stats() if self._sink is not None else None,
            }

    def _configure_bridge(self, topic, session):
        try:
            return self._bridge.configure_head_servo(topic, session)
        except queue.Full as exc:
            raise RuntimeError("Q5 head_servo bridge command queue is full") from exc

    def _activate(self, topic, args):
        settings, descriptor = self._candidate(args)
        if self._shutdown.is_set() or self._bridge is None:
            raise RuntimeError("Q5 Domain-42 bridge is unavailable")
        self._session_number += 1
        session = self._session_number
        sink = ControlSink(
            descriptor, self._apply, on_watchdog=self._watchdog, on_abort=self._watchdog,
            max_ttl_ms=WATCHDOG_MS, future_tolerance_ms=100, min_stamp_ms=int(time.time() * 1000),
            require_observation=True, require_live_lease=True, hold_on_command_expiry=True,
        )
        sink.rebase([0.0] * 6)
        if not self._dry_run:
            self._check_hardware(time.monotonic())
            if not self._router.acquire(CARD):
                raise RuntimeError("another Q5 body card owns the command publisher")
        try:
            if not self._configure_bridge(topic, session):
                raise RuntimeError("Q5 Domain-42 bridge is unavailable")
        except Exception:
            if not self._dry_run:
                self._router.release(CARD)
            raise
        self._settings, self._descriptor = settings, descriptor
        self._last_twist = (0.0,) * 6
        self._topic, self._session, self._sink = topic, session, sink
        self._subscription = "pending"
        self._subscription_deadline = time.monotonic() + SUBSCRIPTION_TIMEOUT_S
        self._target = self._last_apply = self._last_verdict = None
        self._hold_status = "not_needed"
        self._reason, self._state = "", "running"

    def _deactivate(self, state):
        if self._state == "running":
            try:
                self._hold()
            except Exception as exc:
                self._hold_status = "blocked"
                self._reason = f"hold blocked: {exc}"
            finally:
                if not self._dry_run:
                    self._router.release(CARD)
                try:
                    self._configure_bridge(None, None)
                except (ValueError, RuntimeError, OSError) as exc:
                    self._subscription = "unsubscribe_failed"
                    self._reason = "; ".join(filter(None, (self._reason, f"bridge unsubscribe failed: {exc}")))
        self._state, self._session, self._sink = state, None, None
        if state == "idle":
            self._topic = INPUT_TOPIC
        if self._subscription in ("pending", "ready"):
            self._subscription = "inactive"
        self._target = self._last_apply = None
        self._moving_axes = (False, False)
        self._needs_hold = False

    def _feedback(self):
        snap = self._client.snapshot()
        age = snap.get("age_ms")
        positions = snap.get("joints", {})
        if not snap.get("fresh") or age is None or not 0 <= age <= FEEDBACK_AGE_MS:
            return None
        if any(name not in positions or not math.isfinite(positions[name])
               or not JOINT_LIMITS[name][0] <= positions[name] <= JOINT_LIMITS[name][1] for name in JOINTS):
            return None
        return {name: positions[name] for name in JOINTS}

    def _check_hardware(self, now):
        if self._interlocks is None or not self._interlocks.idle(now):
            raise RuntimeError("Q5 MPC idle state has not been confirmed")
        if self._interlocks.blocking_fault is not None:
            raise RuntimeError(self._interlocks.blocking_fault)
        state = self._client.sensor_snapshot("robot_status")
        age = state.get("age_ms")
        if (state.get("state") != 4 or not state.get("fresh") or age is None
                or not 0 <= age <= FSM_AGE_MS
                or self._client.get_lifecycle_state(max_age_s=LIFECYCLE_MAX_AGE_S) != "active"):
            raise RuntimeError("Q5 must report fresh ACTIVE with an active motion manager")
        graph = self._router.status()
        if not (graph["ros_publisher_available"] and graph["endpoint_query_available"]
                and graph["same_name_publisher_count"] == 1):
            raise RuntimeError("Q5 body publisher could not be verified")
        if any(p["node_name"] != "mpc_policy_node" for p in graph["other_publishers"]):
            raise RuntimeError("another publisher is present on the Q5 body command topic")
        if self._state == "running" and graph["active_owner"] != CARD:
            raise RuntimeError("Q5 body command ownership was lost")
        feedback = self._feedback()
        if feedback is None:
            raise RuntimeError("fresh feedback for both Q5 neck joints is required")
        return feedback

    def _publish(self, positions):
        if not self._router.publish(positions):
            raise RuntimeError("Q5 body publisher could not send the neck command")
        self._counts["published"] += 1

    def _apply(self, values, _gripper):
        now = time.monotonic()
        actual = self._feedback() if self._dry_run else self._check_hardware(now)
        actual = actual or self._target or dict.fromkeys(JOINTS, 0.0)
        self._last_twist = tuple(values)
        if values[4] == values[5] == 0.0:
            self._hold(actual)
            if self._dry_run:
                self._counts["dry_run"] += 1
            return
        dt = TICK_S if self._last_apply is None else _clamp(now - self._last_apply, 0.0, MAX_INTEGRATION_S)
        previous = actual if self._last_apply is None else self._target
        lead = math.radians(self._settings["max_lead_deg"])
        target = {}
        for name, speed, sign, was_moving in zip(JOINTS, values[4:], self._signs, self._moving_axes):
            position = actual[name]
            lo, hi = SOFT_LIMITS[name]
            # Inside the margin, allow holding or moving inward at the commanded
            # rate without forcing a jump to the soft boundary.
            lo = max(min(lo, position), position - lead)
            hi = min(max(hi, position), position + lead)
            if speed:
                target[name] = _clamp(previous[name] + sign * speed * dt, lo, hi)
            else:
                target[name] = position if was_moving else _clamp(previous[name], lo, hi)
        if self._dry_run:
            self._counts["dry_run"] += 1
        else:
            self._needs_hold = True
            self._hold_status = "pending"
            self._publish(target)
        self._target, self._last_apply = target, now
        self._moving_axes = (values[4] != 0.0, values[5] != 0.0)

    def _hold(self, actual=None):
        if self._needs_hold:
            if actual is None:
                actual = self._check_hardware(time.monotonic())
            self._publish(actual)
            self._counts["holds"] += 1
            self._needs_hold = False
            self._hold_status = "sent"
        self._target, self._last_apply = actual, None
        self._moving_axes = (False, False)

    def _watchdog(self):
        self._hold()
        self._last_twist = (0.0,) * 6
        self._sink.rebase(self._last_twist)
        self._last_verdict, self._reason = "hold", "command stream timed out"

    def _poll(self):
        now = time.monotonic()
        if self._interlocks is not None:
            self._interlocks.poll(now)
        if self._state != "running":
            return
        self._subscription = self._bridge.head_servo_subscription(self._session)
        if self._subscription == "pending" and now >= self._subscription_deadline:
            self._subscription = "timeout"
        if self._subscription == "pending":
            return
        if self._subscription != "ready":
            raise RuntimeError(f"head_servo input subscription {self._subscription}")
        if not self._dry_run:
            self._check_hardware(now)
        self._sink.tick()
        for _ in range(HEAD_ZERO_QUEUE_DEPTH + 1):
            command = self._bridge.pop_head_command(self._session)
            if command is None:
                return
            data, stop_order = command
            applied = self._submit_command(data)
            if stop_order is None:
                return
            if applied:
                if not self._bridge.confirm_head_stop(self._session, stop_order):
                    raise RuntimeError("could not discard motion queued before the head_servo stop")
                return

    def _submit_command(self, data):
        self._counts["received"] += 1
        try:
            payload = json.loads(data)
        except (ValueError, TypeError, RecursionError):
            self._counts["malformed"] += 1
            self._last_verdict, self._reason = "rejected", "invalid command JSON"
            return False
        if isinstance(payload, dict) and payload.get("gripper") is not None:
            self._counts["malformed"] += 1
            self._last_verdict, self._reason = "rejected", "head_servo has no gripper input"
            return False
        outcome = self._sink.submit(payload)
        self._last_verdict = outcome.verdict.value
        self._reason = outcome.reason or ""
        return outcome.applied

    def _run(self):
        while not self._shutdown.wait(TICK_S):
            with self._lock:
                try:
                    self._poll()
                except Exception as exc:
                    self._reason = str(exc)
                    if self._state == "running":
                        self._deactivate("paused")


def make_plugin(config, namespace, executor, client):
    return Plugin(config, namespace, executor, client)
