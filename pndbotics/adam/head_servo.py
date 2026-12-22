"""Navi head_cmd -> Adam Pro neck targets, using the existing LowCmd writer."""
from __future__ import annotations

import json
import math
import time

from common.control import ControlSink, parse_descriptor
from device import ArmControlPlugin, HEAD_JOINT_CONTROLS

FORMAT = "control/head_velocity"
AXES = ("pitch", "yaw")  # wy positive down, wz positive left
# Match Navi / Tianyi stream timing. Observation age includes camera + VOP.
WATCHDOG_MS = 500
MAX_SPEED = ArmControlPlugin._MAX_VELOCITY_RAD_S
# About seven nominal LowCmd ticks without a new LowState. The takeover
# velocity check applies once, not while tracking a person.
MAX_AGE = 0.15
STILL_RAD_S = 0.15
LEAD = math.radians(5)  # limit stored motion to ~175 ms at the rate ceiling
HARD_LIMITS = tuple(math.radians(HEAD_JOINT_CONTROLS[a][3]) for a in AXES)
# Active travel, in AXES order. The Adam Pro simulation limits pitch to
# ~50°, while the product manual lists 60° for both axes. Keep 5° inside
# the narrower range for each axis, independent of the tracking lead.
LIMITS = (math.radians(45), math.radians(55))


def build_descriptor():
    # A rotation-only port. Navi negotiates six axes even for a two-axis neck.
    return {
        "control_interface": "motus.control/1", "mode": "twist", "dof": 6,
        "joint_names": ["vx", "vy", "vz", "wx", "wy", "wz"], "frame": "head_link",
        "units": {"linear": "m/s", "angular": "rad/s", "time": "s"},
        "limits": {
            "lower": [0.] * 4 + [-MAX_SPEED] * 2,
            "upper": [0.] * 4 + [MAX_SPEED] * 2,
            "min_magnitude": [0.] * 6,
            "max_delta_per_step": [0.1] * 6, "zero_immediate": True,
        },
        "groups": [{"name": "head", "offset": 0, "count": 6,
                    "unit": "rad/s", "resource": "head"}],
        "rate": {"max_hz": 30., "expected_hz": 15., "watchdog_ms": WATCHDOG_MS,
                 "max_obs_age_ms": 600},
        "force_torque": None,
    }


def error(message):
    return {"state": "error", "success": False, "error": message}


class HeadServoPlugin:
    """One ROS subscriber per canvas session. No separate motor thread.

    The controller lock serializes subscription callbacks with the 50 Hz sampler.
    Lifecycle operations can block on ROS teardown and DDS release, so use a
    separate lock for them and never wait while holding the controller lock.
    """

    def __init__(self, arm, executor, feedback, power, conflict=None):
        self.arm = arm
        self.executor = executor
        self.feedback = feedback
        self.power = power
        self.indices = tuple(arm._joint_index(HEAD_JOINT_CONTROLS[a][1]) for a in AXES)
        self.lifecycle = arm._worker_lock
        self.conflict = conflict
        self.authorized_instance = None
        self.instance = None
        self.node = self.subscription = self.session = self.sink = None
        self.topic = ""
        self.paused = False
        self.rate = (0., 0.)
        self.target = None
        self.brake = (False, False)
        self.reason = ""
        self.interface = parse_descriptor(build_descriptor())
        self.fault = ""
        self.writes = 0

    def get_tool(self):
        return {
            "name": "head_servo", "type": "actuator", "multiInstance": False,
            "description": "Adam Pro 头部跟随。接 Navi 的 head_cmd，首个非零速度接管 31 轴，"
                           "除颈部外保持接管姿态。仅用于静止支撑状态，不能与行走或上肢动作并用。",
            "topic_in": [{"format": FORMAT, "desc": "wy 俯仰向下为正，wz 偏航向左为正，rad/s"}],
            "inputSchema": {
                "type": "object", "required": ["action"],
                "properties": {
                    "action": {"type": "string", "enum": ["start", "stop", "pause", "resume", "info", "config"]},
                    "input_topic": {"type": "string"},
                },
                "x-resource": ["head", "adam_upper_body"], "x-is-dangerous": True,
                "x-hooks": {"on_interrupt_motion": {"action": "pause"},
                            "on_interrupt_all": {"action": "pause"}},
                "x-action-params": {
                    "pause": {"params": [], "description": "停止转头，保持控制"},
                    "resume": {"params": [], "description": "恢复接收新指令"},
                    "info": {"params": [], "description": "查看实测角、目标角和速度流状态"},
                },
            },
            "configSchema": {"type": "object", "properties": {
                "allow_full_body_hold": {
                    "type": "boolean", "default": False, "scope": "instance",
                    "title": "允许静止状态下接管全身并保持其余 29 轴",
                },
            }},
        }

    def start(self):
        # Bundle startup is discovery only. The canvas supplies the actual topic.
        return None

    def _subscribe(self, topic, token):
        from rclpy.node import Node
        from std_msgs.msg import String
        # Keep the executor node across canvas sessions, like the other head
        # servos. Retire only the subscription on stop.
        if self.node is None:
            node = Node("adam_head_servo")
            try:
                if self.executor.add_node(node) is False:
                    raise RuntimeError("ROS executor rejected head_servo node")
            except Exception:
                node.destroy_node()
                raise
            self.node = node
        return self.node.create_subscription(
            String, topic, lambda msg: self.receive(token, msg.data), 1)

    def close(self):
        # AdamDeviceBundle calls stop_all before closing persistent ROS nodes.
        if self.node is not None:
            try:
                self.executor.remove_node(self.node)
            finally:
                self.node.destroy_node()
                self.node = None

    def _new_sink(self):
        self.sink = ControlSink(
            self.interface, self._apply, on_watchdog=self._hold, on_abort=self._hold,
            hold_on_command_expiry=True, require_observation=True, max_ttl_ms=WATCHDOG_MS,
            future_tolerance_ms=50, min_stamp_ms=int(time.time() * 1000),
            require_live_lease=True)
        self.sink.rebase([0.] * 6)

    def _monitor(self, active):
        self.power.servo_active = active
        self.feedback.set_servo_active(active)

    def _connect(self, args):
        topic = args.get("input_topic")
        topics = args.get("input_topics")
        if topics:
            if not isinstance(topics, list) or len(topics) != 1 or (topic and topics[0] != topic):
                return error("head_servo 只接一路 head_cmd")
            topic = topics[0]
        topic = topic.strip() if isinstance(topic, str) else ""
        if not topic.startswith("/") or topic == "/":
            return error("请连接 Navi 的 head_cmd（control/head_velocity）")
        instance = args.get("instance_id", "")
        arm = self.arm
        with arm._lock:
            if self.session is not None:
                if instance != self.instance:
                    return error("head_servo 正在被另一个画布实例使用")
                if topic != self.topic:
                    return error("切换输入前请先停止 head_servo")
                return self._info()
            if arm._head_servo is not None:
                return error("等待上次控制权释放，请重试 stop")
            if not isinstance(instance, str) or self.authorized_instance != instance:
                return error("请在 head_servo 齿轮中确认允许静止时保持全身 31 轴")
            if arm._active or arm._streaming or arm._release_started_at is not None:
                return error("RESOURCE_BUSY: rt/lowcmd 正被占用")
            if arm._publisher is None or self.executor is None or not self.feedback or not self.power:
                return error("需要 ROS 2、LowCmd、state 和 estop")
            if not arm._state_ready.is_set():
                return error("等待 rt/lowstate 初始反馈")
            arm._head_servo = self
        token = object()
        try:
            conflict = self.conflict() if self.conflict else ""
            if conflict:
                raise RuntimeError("RESOURCE_BUSY: " + conflict)
            self._monitor(True)
            arm.start()
            self._new_sink()
            subscription = self._subscribe(topic, token)
        except Exception as exc:
            with arm._lock:
                arm._head_servo = None
            self._monitor(False)
            return error(f"head_servo 启动失败，{exc}")
        with arm._lock:
            self.subscription, self.session, self.topic = subscription, token, topic
            self.instance = instance
            self.fault = self.reason = ""
            self.writes = 0
            self.target = None
            self.paused = False
            self.brake = (False, False)
            self.rate = (0., 0.)
            return self._info()

    def _hold(self):
        self._apply([0.] * 6, None)

    def _apply(self, values, _gripper):
        new = tuple(values[4:])
        # A zero followed by another frame within one writer tick must still
        # cancel the old lead before the next integration.
        self.brake = tuple(pending or (not speed and bool(old))
                           for speed, pending, old in zip(new, self.brake, self.rate))
        self.rate = new

    def _tick(self):
        event = self.sink.tick()
        if event:
            self.reason = event.reason
            self.sink.rebase([0.] * 6)

    def receive(self, token, payload):
        try:
            frame = json.loads(payload)
        except (ValueError, TypeError, RecursionError):
            frame = None
        with self.arm._lock:
            if token is not self.session or self.session is None or self.paused:
                return
            # Reject cross-wired base commands before delta clamping.
            values = frame.get("values") if isinstance(frame, dict) else None
            if isinstance(values, list) and any(values[:4]):
                self.reason = "expected head-only twist"
                return
            self._tick()
            try:
                outcome = self.sink.submit(frame)
            except (ValueError, TypeError, OverflowError) as exc:
                self.reason = str(exc)
                return
            self.reason = "" if outcome.applied else outcome.reason

    def _sample(self, *, takeover=False):
        state, stamp = self.feedback._node.servo_feedback()
        if state is None or stamp is None:
            raise ValueError("no rt/lowstate feedback")
        age = time.monotonic() - stamp
        if not 0 <= age <= MAX_AGE:
            raise ValueError(f"lowstate age {age:.3f}s outside 0..{MAX_AGE}s")
        power = self.power._data()
        if power.get("emergency_stop") is not False:
            raise ValueError(power.get("message") or "PAC power or estop unavailable")
        if not self.arm._publisher.IsMatched():
            raise ValueError("rt/lowcmd has no matched DDS reader")
        motors = state.motor_state
        if len(motors) != self.arm._DOF:
            raise ValueError(f"expected 31 motors, received {len(motors)}")
        q = []
        for i, motor in enumerate(motors):
            if motor.state or not math.isfinite(motor.q) or not math.isfinite(motor.dq):
                raise ValueError(f"motor {i}: state={motor.state}, q={motor.q}, dq={motor.dq}")
            if takeover and abs(motor.dq) > STILL_RAD_S:
                raise ValueError(f"motor {i}: |dq|={abs(motor.dq):.3f} > {STILL_RAD_S} rad/s")
            q.append(float(motor.q))
        for axis, i, limit in zip(AXES, self.indices, HARD_LIMITS):
            angle = q[i]
            if abs(angle) > limit:
                raise ValueError(f"{axis}: {math.degrees(angle):.2f}° outside ±{math.degrees(limit):g}°")
        return q

    def fault_locked(self, reason):
        self._hold()
        self.fault = self.reason = reason or "LowCmd feedback unavailable"
        self.paused = True

    def sample_locked(self, dt):
        """Under the shared writer lock. False suppresses this entire packet."""
        arm = self.arm
        releasing = arm._release_started_at is not None
        if self.fault or (self.session is None and not releasing):
            return False
        if not self.paused:
            self._tick()
        if self.target is None and not releasing and not any(self.rate):
            return False
        q = self._sample(takeover=self.target is None)
        actual = tuple(q[i] for i in self.indices)
        if self.target is None:
            # The first nonzero frame seeds all axes from ONE current sample.
            arm._seed_hold_locked(q)
            arm._active = True
            arm._soft_arms = False
            self.target = actual
        step = min(max(dt, 0.), 1.5 / arm._rate_hz)
        targets = []
        for axis, measured, target, rate, limit, brake in zip(
                AXES, actual, self.target, self.rate, LIMITS, self.brake):
            # Normal lag is handled by the lead clamp, not an arrival test.
            if abs(measured - target) > 2 * LEAD:
                raise ValueError(f"{axis} tracking error {math.degrees(target-measured):.2f}° "
                                 f"exceeds ±{math.degrees(2*LEAD):g}°")
            if brake:
                target = measured
            if rate:
                # Outside a soft limit permit only inward motion, never a snap
                # to the boundary. Never integrate missed ticks after a stall.
                lo = max(min(-limit, target), min(measured - LEAD, target))
                hi = min(max(limit, target), max(measured + LEAD, target))
                target = max(lo, min(hi, target + rate * step))
            targets.append(target)
        self.target = tuple(targets)
        self.brake = (False, False)
        for i, target in zip(self.indices, targets):
            arm._seg_current[i] = arm._target_q[i] = target
            if releasing:
                arm._hold_q[i] = target
        return True

    def _info(self):
        def degrees(pair):
            return None if pair is None else dict(zip(AXES, map(math.degrees, pair)))
        # Show fresh physical angles even before the first velocity frame.
        # Info never polls a device or takes ownership.
        actual = age = None
        if self.feedback:
            sample, stamp = self.feedback._node.servo_feedback()
            if sample is not None and stamp is not None:
                age = time.monotonic() - stamp
                if 0 <= age <= MAX_AGE and len(sample.motor_state) == self.arm._DOF:
                    angles = tuple(sample.motor_state[i].q for i in self.indices)
                    if all(map(math.isfinite, angles)):
                        actual = angles
        reserved = self.arm._head_servo is self
        state = "paused" if self.paused else "running"
        if self.session is None:
            state = "releasing" if reserved else "idle"
        return {
            "state": state,
            "control_interface": build_descriptor(),
            "topic_in": [{"format": FORMAT, **({"topic": self.topic} if self.topic else {})}],
            "input_topic": self.topic, "actual_deg": degrees(actual),
            "feedback_age_ms": None if age is None else round(age * 1000, 1),
            "emergency_stop": self.power._data().get("emergency_stop") if self.power else None,
            "target_deg": degrees(self.target), "rate_rad_s": dict(zip(AXES, self.rate)),
            "limits_deg": degrees(LIMITS), "reason": self.reason,
            "lowcmd_active": reserved and self.arm._active and not self.fault and self.target is not None,
            "reserved": reserved, "fault": self.fault, "writes": self.writes,
            "stats": self.sink.stats() if self.sink else {},
        }

    def dispatch(self, action, args):
        if action == "info":
            with self.arm._lock:
                return self._info()
        with self.lifecycle:
            if self.instance is not None and args.get("instance_id", self.instance) != self.instance:
                return error("head_servo 正在被另一个画布实例使用")
            if action == "stop":
                return self._disconnect()
            if action == "config":
                # Agent Core sends instance-scoped config before start.
                instance = args.get("instance_id", self.instance or "")
                allow = args.get("allow_full_body_hold")
                if not isinstance(instance, str) or not isinstance(allow, bool):
                    return error("需要布尔值 allow_full_body_hold")
                self.authorized_instance = instance if allow else None
                if not allow and self.instance is not None:
                    return self._disconnect()
                return {"state": "configured", "allow_full_body_hold": allow}
            if action == "start":
                return self._connect(args)
            with self.arm._lock:
                if action not in ("pause", "resume"):
                    return None
                if self.session is None:
                    return self._info()
                if action == "pause":
                    self.paused = True
                    self._hold()
                elif self.paused:
                    if self.fault:
                        # A suspended writer cannot reuse 31 old targets.
                        try:
                            self._sample(takeover=True)
                        except Exception as exc:
                            self.fault_locked(str(exc))
                            return error(self.fault)
                        self.fault = ""
                        self.target = None
                    self._new_sink()
                    self.reason = ""
                    self.paused = False
                return self._info()

    def stop(self):
        with self.lifecycle:
            return self._disconnect()

    def _disconnect(self):
        arm = self.arm
        with arm._lock:
            if arm._head_servo is not self:
                return self._info()
            self._hold()
            self.paused = True
            subscription, self.subscription = self.subscription, None
            self.session = None
            self.topic = ""
            if arm._active:
                if self.fault or self.target is None:
                    # After an interrupted stream, do not re-enable stale gains
                    # or old pose targets. Retry only the terminal release packet.
                    self.fault = ""
                    self.target = None
                    arm._release_started_at = time.monotonic() - arm._RELEASE_SECONDS
                elif arm._release_started_at is None:
                    self.brake = (True, True)
                    arm._release_started_at = time.monotonic()
        cleanup_error = None
        if subscription is not None:
            try:
                if self.node.destroy_subscription(subscription) is False:
                    cleanup_error = "Failed to remove head_cmd subscription"
            except Exception as exc:
                cleanup_error = str(exc)
        deadline = time.monotonic() + arm._RELEASE_SECONDS + 0.5
        while True:
            with arm._lock:
                if arm._release_started_at is None:
                    arm._head_servo = None
                    self.target = self.instance = None
                    self.fault = self.reason = ""
                    result = self._info()
                    break
                if self.fault or time.monotonic() >= deadline:
                    failure = error(f"LowCmd 释放未确认，{self.fault or 'timeout'}，请排查后重试 stop")
                    return {**self._info(), **failure}
            time.sleep(0.01)
        self._monitor(False)
        return {**result, **error(cleanup_error)} if cleanup_error else result
