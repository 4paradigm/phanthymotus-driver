"""Navi head_cmd -> Adam Pro neck targets, shared by the LowCmd and MPC Stand backends."""
from __future__ import annotations

import json
import logging
import math
import time
from copy import deepcopy

from common.control import ControlSink, parse_descriptor
from device import (
    ADAM_PRO_JOINTS, HEAD_JOINT_CONTROLS, HEAD_SERVO_ARM_REQUIRED, UPPER_BODY_MAX_VELOCITY_RAD_S,
)
from estop import RL_OWNED_STATES

FORMAT = "control/head_velocity"
AXES = ("pitch", "yaw")  # wy positive down, wz positive left
# Three observed 10 Hz periods after Navi receives the VOP detections.
# Camera acquisition and upstream VOP latency are outside this budget.
MAX_OBS_AGE_MS = 300
# Five observed 10 Hz periods for stream silence and the TTL ceiling.
# Navi's 200 ms TTL or the 300 ms observation deadline brakes motion first.
WATCHDOG_MS = 500
MAX_SPEED = UPPER_BODY_MAX_VELOCITY_RAD_S
PINNED_STEP = 1e-6  # Descriptor steps must be positive. Hard limits pin vx..wx.
MAX_AGE = 0.15
MAX_PAC_AGE_MS = 1000  # Two nominal 2 Hz polls, including time spent reading PAC.
# Measured read peak 86.801 ms and pre-refresh age 588.539 ms at 2 Hz.
# Admission margin only. _sample still checks the actual age on each write.
PAC_REFRESH_MARGIN_MS = 100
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
            "max_delta_per_step": [PINNED_STEP] * 4 + [0.1] * 2, "zero_immediate": True,
        },
        "groups": [{"name": "head", "offset": 0, "count": 6,
                    "unit": "rad/s", "resource": "head"}],
        "rate": {
            "max_hz": 30., "expected_hz": 15., "watchdog_ms": WATCHDOG_MS,
            "max_command_ttl_ms": WATCHDOG_MS, "max_obs_age_ms": MAX_OBS_AGE_MS,
        },
        "force_torque": None,
    }


def error(message):
    return {"state": "error", "success": False, "error": message}


class HeadServoCore:
    """Canvas, control/head_velocity validation and neck integration. No motor I/O."""

    PREFIX = "head_servo"
    name = PREFIX
    backend = "developer_lowcmd"
    consent = "allow_full_body_hold"
    consent_desc = "接管 31 轴"

    def __init__(self, executor, feedback, power, lifecycle, control_lock):
        self.executor = executor
        self.feedback = feedback
        self.power = power
        self.indices = tuple(ADAM_PRO_JOINTS.index(HEAD_JOINT_CONTROLS[a][1]) for a in AXES)
        self.lifecycle = lifecycle
        self.control_lock = control_lock
        self.authorized_instance = None
        self.instance = None
        self._starting = None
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
            "name": self.name, "type": "actuator", "multiInstance": False,
            "description": "Adam Pro 头部跟随。接 Navi 的 head_cmd，首个非零速度接管 31 轴，"
                           "其余 29 轴保持接管姿态，无动态平衡。仅限可靠支撑、静止且现场人员"
                           "手持实体急停时使用，不能与行走或上肢动作并用。"
                           "配置授权和启动须使用同一实例 ID，驱动无法核实授权来源。"
                           "普通非零跟随的 300 ms 从 Navi 收到检测结果起算，未验证相机采集时间。"
                           "仅限静止目标，画面中有人或目标移动时禁止使用。",
            "topic_in": [{"format": FORMAT, "desc": "wy 俯仰向下为正，wz 偏航向左为正，rad/s"}],
            "inputSchema": {
                "type": "object", "required": ["action"],
                "properties": {
                    "action": {"type": "string", "enum": ["start", "stop", "pause", "resume", "info", "config"]},
                    "input_topic": {"type": "string"},
                },
                "x-resource": ["head", "adam_upper_body", "base"], "x-is-dangerous": True,
                "x-hooks": {"on_interrupt_motion": {"action": "pause"},
                            "on_interrupt_all": {"action": "pause"}},
                "x-action-params": {
                    # Canvas owns stop: it disconnects the input and releases
                    # the whole-body hold. Model interruptions use pause.
                    "pause": {"params": [], "description": "停止转头，保持控制"},
                    "resume": {"params": [], "description": "恢复接收新指令"},
                    "info": {"params": [], "description": "查看实测角、目标角和速度流状态"},
                },
            },
            "configSchema": {"type": "object", "properties": {
                "backend": {"type": "string", "enum": ["developer_lowcmd", "standing_mpc"],
                            "scope": "instance", "default": self.backend,
                            "title": "控制后端（须与驱动启动配置一致）"},
                **({self.consent: {
                    "type": "boolean", "default": False, "scope": "instance",
                    "title": "允许静止状态下接管全身并保持其余 29 轴",
                    "description": "启动前核对当前卡片和历史共享配置，旧授权可能被画布重放。",
                }} if self.consent else {}),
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
        self.command_until_ms = 0
        self.sink = ControlSink(
            self.interface, self._apply, on_watchdog=self._hold, on_abort=self._hold,
            hold_on_command_expiry=True, require_observation=True, max_ttl_ms=WATCHDOG_MS,
            future_tolerance_ms=50, min_stamp_ms=int(time.time() * 1000),
            require_live_lease=True)
        self.sink.rebase([0.] * 6)

    def _monitor(self, active):
        self.power.servo_active = active
        self.feedback.set_servo_active(active)

    def _check_start(self, args):
        if args.get("backend", self.backend) != self.backend:
            return error(f"启动配置与当前驱动 {self.backend} 不一致")
        topic = args.get("input_topic")
        topics = args.get("input_topics")
        if topics:
            if not isinstance(topics, list) or len(topics) != 1 or (topic and topics[0] != topic):
                return error("head_servo 只接一路 head_cmd")
            topic = topics[0]
        topic = topic.strip() if isinstance(topic, str) else ""
        if not topic.startswith("/") or topic == "/":
            return error("请连接 Navi 的 head_cmd（control/head_velocity）")
        instance = args.get("instance_id")
        if not isinstance(instance, str) or not instance.strip():
            return error(f"授权{self.consent_desc}需要画布 instance_id" if self.consent
                         else "Standing 需要画布 instance_id")
        if self.instance is not None and instance != self.instance:
            return error("head_servo 正在被另一个画布实例使用")
        if self._starting is not None:
            return error("head_servo 正在启动")
        if self.session is not None:
            if topic != self.topic:
                return error("切换输入前请先停止 head_servo")
            with self.control_lock:
                return self._info()
        if self.consent and self.authorized_instance != instance:
            return error(f"请在卡片设置中授权{self.consent_desc}")
        if self.executor is None or not self.feedback or not self.power:
            return error("需要 ROS 2、state 和 estop")
        if self.power.startup_error or self.power.config_warning:
            return error(self.power.startup_error or self.power.config_warning)
        # Both the sensor freshness check and the writer age check must pass.
        hz = self.power.poll_rate_hz
        budget_ms = min(MAX_PAC_AGE_MS, self.power.stale_after_ms)
        if 1000 / hz + PAC_REFRESH_MARGIN_MS >= budget_ms:
            return error(f"estop.poll_rate_hz={hz} Hz 的周期加 {PAC_REFRESH_MARGIN_MS} ms 余量"
                         f"必须小于供电有效期 {budget_ms} ms，"
                         "请恢复默认 2 Hz 和 estop.state_timeout_sec=5 后重启驱动")
        return instance, topic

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
        return event

    @staticmethod
    def _decode(payload):
        try:
            return json.loads(payload)
        except (ValueError, TypeError, RecursionError):
            return None

    def receive(self, token, payload):
        frame = self._decode(payload)
        with self.control_lock:
            if token is not self.session or self.session is None or self.paused:
                return
            self._submit(frame)

    def _submit(self, frame):
        # Snapshot readiness at receipt. The first poll may finish before
        # the next writer tick, which must never revive an earlier command.
        waiting = (self.writes == 0 and not self._lowcmd_active()
                   and self.power.cached_status().get("first_poll_pending"))
        self._tick()
        try:
            outcome = self.sink.submit(frame)
        except (ValueError, TypeError, OverflowError) as exc:
            self.reason = str(exc)
            return
        self.reason = "" if outcome.applied else outcome.reason
        if outcome.applied:
            self.command_until_ms = outcome.expires_at_ms
        if waiting and outcome.applied:
            # Keep the sink's sequence checks, but discard the velocity.
            self._hold()
            self.sink.rebase([0.] * 6)
            self.reason = "waiting for a fresh head_cmd after PAC startup"
            return
        return outcome

    def _feedback(self, *, takeover=False):
        state, stamp = self.feedback.servo_feedback()
        if state is None or stamp is None:
            raise ValueError("no rt/lowstate feedback")
        age = time.monotonic() - stamp
        if not 0 <= age <= MAX_AGE:
            raise ValueError(f"lowstate age {age:.3f}s outside 0..{MAX_AGE}s")
        power = self.power.cached_status()
        if power.get("emergency_stop") is not False:
            raise ValueError(power.get("message") or "PAC power or estop unavailable")
        pac_age = power.get("poll_age_ms")
        if not isinstance(pac_age, (int, float)) or not 0 <= pac_age <= MAX_PAC_AGE_MS:
            raise ValueError(f"PAC age {pac_age} ms outside 0..{MAX_PAC_AGE_MS} ms")
        # Reuse the PAC monitor's cached FSM snapshot. The controller may
        # take ownership between reservation and the first nonzero frame.
        if power.get("rl_conflict"):
            raise ValueError(power["rl_conflict"])
        mode = power.get("fsm_state")
        if mode in RL_OWNED_STATES:
            raise ValueError(f"RL controller is in {mode}")
        motors = state.motor_state
        if len(motors) != len(ADAM_PRO_JOINTS):
            raise ValueError(f"expected {len(ADAM_PRO_JOINTS)} motors, received {len(motors)}")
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
        return q, power

    def fault_locked(self, reason):
        self._hold()
        self.fault = self.reason = reason or "LowCmd feedback unavailable"
        self.paused = True

    def _integrate(self, q, dt, *, releasing=False):
        takeover = self.target is None
        actual = tuple(q[i] for i in self.indices)
        if takeover:
            self.target = actual
        targets = []
        for axis, measured, target, rate, limit, brake in zip(
                AXES, actual, self.target, self.rate, LIMITS, self.brake):
            # On the first release tick the validated measurement replaces
            # the old target. Later ticks must still check the held pose.
            if not (releasing and brake) and abs(measured - target) > 2 * LEAD:
                raise ValueError(f"{axis} tracking error {math.degrees(target-measured):.2f}° "
                                 f"exceeds ±{math.degrees(2*LEAD):g}°")
            if brake:
                target = measured
            if rate:
                # Outside a soft limit permit only inward motion, never a snap
                # to the boundary. Never integrate missed ticks after a stall.
                lo = max(min(-limit, target), min(measured - LEAD, target))
                hi = min(max(limit, target), max(measured + LEAD, target))
                target = max(lo, min(hi, target + rate * dt))
            targets.append(target)
        self.target = tuple(targets)
        self.brake = (False, False)
        return (q if takeover else None), dict(zip(self.indices, targets))

    def _info(self):
        def degrees(pair):
            return None if pair is None else dict(zip(AXES, map(math.degrees, pair)))
        # Show fresh physical angles even before the first velocity frame.
        # Info never polls a device or takes ownership.
        power = self.power.cached_status(include_stats=True) if self.power else {}
        pending = self.session is not None and power.get("first_poll_pending", False)
        estop = power.get("emergency_stop")
        if pending and estop is False:
            estop = None  # A previous session cannot confirm current power.
        actual = age = None
        if self.feedback:
            sample, stamp = self.feedback.servo_feedback()
            if sample is not None and stamp is not None:
                age = time.monotonic() - stamp
                if 0 <= age <= MAX_AGE and len(sample.motor_state) == len(ADAM_PRO_JOINTS):
                    angles = tuple(sample.motor_state[i].q for i in self.indices)
                    if all(map(math.isfinite, angles)):
                        actual = angles
        reserved = self._reserved()
        state = "paused" if self.paused else "running"
        if self._starting is not None:
            state = "starting"
        elif self.session is None:
            state = "releasing" if reserved else "idle"
        reason = self.reason
        if reason == "command predates the current start/resume":
            reason += ". If this persists, check for clock skew between Navi and the driver."
        descriptor = deepcopy(self.interface.raw)
        return {
            "state": state, "backend": self.backend,
            "control_interface": descriptor,
            "navi_nonzero_obs_stamp_basis": "navi_detection_received",
            "capture_time_verified": False,
            "topic_in": [{"format": FORMAT, **({"topic": self.topic} if self.topic else {})}],
            "input_topic": self.topic, "actual_deg": degrees(actual),
            "feedback_age_ms": None if age is None else round(age * 1000, 1),
            "emergency_stop": estop,
            # Current age from poll start. max_refresh_age_ms peaks just before refresh.
            "estop_age_ms": power.get("poll_age_ms"),
            "pac_pending": pending,
            "pac_limit_ms": MAX_PAC_AGE_MS,
            "pac_stats": power.get("poll_stats"),
            "fsm_state": power.get("fsm_state"),
            "fsm_status": power.get("fsm_status"),
            "rl_conflict": power.get("rl_conflict"),
            "target_deg": degrees(self.target), "rate_rad_s": dict(zip(AXES, self.rate)),
            "limits_deg": degrees(LIMITS), "reason": reason,
            "lowcmd_active": reserved and self._lowcmd_active() and not self.fault and self.target is not None,
            "reserved": reserved, "fault": self.fault, "writes": self.writes,
            "stats": self.sink.stats() if self.sink else {},
        }

    def dispatch(self, action, args):
        reply = self._dispatch(action, args)
        # All lifecycle replies use the same snapshot. Sort only after the
        # writer and PAC locks have been released, without a second poll.
        stats = (reply or {}).get("pac_stats")
        if stats is not None and "durations_ms" in stats:
            durations = stats.pop("durations_ms")
            stats["last_ms"] = durations[-1] if durations else None
            ordered = sorted(durations)
            for p in (95, 99):
                stats[f"p{p}_ms"] = ordered[math.ceil(len(ordered) * p / 100) - 1] if ordered else None
        return reply

    def _dispatch(self, action, args):
        if action == "start":
            reply = self._connect(args)
            # Actuator startup acknowledges readiness. A repeated start must
            # still expose a paused session and must never resume it.
            if reply["state"] == "running":
                reply["state"] = "ready"
            return reply
        if action == "info":
            with self.control_lock:
                return self._info()
        with self.lifecycle:
            if self.instance is not None and args.get("instance_id", self.instance) != self.instance:
                return error("head_servo 正在被另一个画布实例使用")
            if action == "stop" or (action == "pause" and self._starting is not None):
                return self._disconnect()
            if action == "config":
                if args.get("backend", self.backend) != self.backend:
                    self.authorized_instance = None
                    return error(f"本驱动已绑定 {self.backend}，切换后端需要更换驱动启动配置")
                if not self.consent:
                    return {"state": "configured", "backend": self.backend}
                # Agent Core sends instance-scoped config before start.
                instance = args.get("instance_id")
                allow = args.get(self.consent)
                if allow is True and (not isinstance(instance, str) or not instance.strip()):
                    return error(f"授权{self.consent_desc}需要画布 instance_id")
                if not isinstance(allow, bool):
                    return error(f"需要布尔值 {self.consent}")
                self.authorized_instance = instance if allow else None
                if not allow and self.instance is not None:
                    return self._disconnect()
                return {"state": "configured", self.consent: allow}
            with self.control_lock:
                if action not in ("pause", "resume"):
                    return None
                if self.session is None:
                    return self._info()
                if action == "pause":
                    self.paused = True
                    self._hold()
                elif self.paused:
                    if self.fault:
                        try:
                            self._recover()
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
        return self.dispatch("stop", {})


class HeadServoPlugin(HeadServoCore):
    """Original developer-mode backend. Only this subclass owns the shared writer."""

    def __init__(self, arm, executor, feedback, power, conflict=None):
        super().__init__(executor, feedback, power,
                         arm.lifecycle_lock if arm is not None else None,
                         arm.target_lock if arm is not None else None)
        self.arm = arm
        self.conflict = conflict

    def _lowcmd_active(self):
        return self.arm.lowcmd_active

    def _reserved(self):
        return self.arm.target_provider is self

    def _recover(self):
        self._sample(takeover=True)

    def dispatch(self, action, args):
        if self.arm is None:
            if action == "stop":
                return {"state": "idle", "reserved": False, "lowcmd_active": False}
            return error(HEAD_SERVO_ARM_REQUIRED)
        return super().dispatch(action, args)

    def _connect(self, args):
        arm = self.arm
        token = object()
        with self.lifecycle:
            check = self._check_start(args)
            if isinstance(check, dict):
                return check
            instance, topic = check
            try:
                arm.attach_target_provider(self)
            except RuntimeError as exc:
                return error(str(exc))
            with arm.target_lock:
                self._starting, self.instance = token, instance

        # Keep the reservation, but allow stop and revocation during gRPC.
        # A cancelled start must never activate or detach a newer session.
        try:
            conflict = self.conflict(self.power) if self.conflict else ""
            failure = f"RESOURCE_BUSY: {conflict}" if conflict else ""
        except Exception as exc:
            failure = f"读取运动状态失败，{exc}"

        with self.lifecycle:
            if self._starting is not token:
                return error("head_servo 启动已取消")
            if failure:
                return self._abort_start(failure)
            try:
                self._monitor(True)
                arm.start()
                self._new_sink()
                subscription = self._subscribe(topic, token)
            except Exception as exc:
                return self._abort_start(str(exc))
            with arm.target_lock:
                self._starting = None
                self.subscription, self.session, self.topic = subscription, token, topic
                self.fault = self.reason = ""
                self.writes = 0
                self.target = None
                self.paused = False
                self.brake = (False, False)
                self.rate = (0., 0.)
                return self._info()

    def _abort_start(self, reason):
        # A failed detach still needs live feedback for the subsequent stop.
        failures = [f"head_servo 启动失败，{reason}"]
        try:
            self.arm.detach_target_provider(self)
        except RuntimeError as exc:
            failures.append(f"释放预留失败，{exc}，请重试 stop")
        with self.arm.target_lock:
            self._starting = None
            reserved = self.arm.target_provider is self
            if not reserved:
                self.instance = None
        try:
            self._monitor(reserved)
        except Exception as exc:
            operation = "维持" if reserved else "停止"
            failures.append(f"{operation}反馈监测失败，{exc}")
        return {**error("；".join(failures)), "reserved": reserved}

    def _sample(self, *, takeover=False):
        q, _ = self._feedback(takeover=takeover)
        if not self.arm.writer_matched():
            # Discovery can lag startup. Once we own the body, loss of the
            # reader is a fault, including during release or fault recovery.
            if self.arm.lowcmd_active:
                raise ValueError("rt/lowcmd has no matched DDS reader")
            return None
        return q

    def sample_locked(self, dt, *, releasing):
        """Return a fresh takeover pose if needed and just the neck targets."""
        if self.fault or (self.session is None and not releasing):
            return None
        if not self.paused:
            self._tick()
        takeover = self.target is None
        if takeover and not releasing and not any(self.rate):
            return None
        q = self._sample(takeover=takeover)
        if q is None:
            # Discard the unmatched command. Discovery alone must never start
            # motion or accumulate slew steps before the next fresh command.
            self._hold()
            self.sink.rebase([0.] * 6)
            self.reason = "waiting for rt/lowcmd DDS reader and a fresh head_cmd"
            return None
        return self._integrate(q, dt, releasing=releasing)

    def _disconnect(self):
        arm = self.arm
        with arm.target_lock:
            if arm.target_provider is not self:
                return self._info()
            self._starting = None
            self._hold()
            self.paused = True
            subscription, self.subscription = self.subscription, None
            first_stop = self.session is not None
            self.session = None
            self.topic = ""
            terminal_only = bool(self.fault) or self.target is None
            if terminal_only:
                # Seed the terminal packet from fresh feedback after a fault.
                self.fault = ""
                self.target = None
            elif first_stop:
                # The first release sample consumes brake. A timeout retry keeps
                # it pending only if that sample has not run yet.
                self.brake = (True, True)
            arm.begin_release_locked(self, terminal_only=terminal_only)
        warnings = []
        if subscription is not None:
            try:
                if self.node.destroy_subscription(subscription) is False:
                    warnings.append("Failed to remove head_cmd subscription")
            except Exception as exc:
                warnings.append(f"Failed to remove head_cmd subscription: {exc}")
        try:
            arm.detach_target_provider(self)
        except RuntimeError as exc:
            with arm.target_lock:
                result = {**self._info(), **error(str(exc))}
        else:
            with arm.target_lock:
                self.target = self.instance = None
                self.fault = self.reason = ""
                result = self._info()
            try:
                self._monitor(False)
            except Exception as exc:
                warnings.append(f"Failed to stop feedback monitoring: {exc}")
        # Cleanup diagnostics must not change the writer's release verdict.
        if warnings:
            result["cleanup_warning"] = "; ".join(warnings)
            logging.getLogger(__name__).warning("head_servo cleanup: %s", result["cleanup_warning"])
        return result
