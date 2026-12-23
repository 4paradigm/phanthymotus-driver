"""Adam Pro PICO actuator. Reuses Adam's one LowCmd thread and hand writer."""

from __future__ import annotations

import json
import math
import sys
import time
import uuid

import numpy as np

from common import teleop_contract as wire
from adam_teleop_input import Operator, MAX_AGE_NS, TRIGGER_DEADBAND
from adam_teleop_motion import HOLD_LIMITS, Motion, SIDES


# Shared Adam Pro measurements in #1001 c60cfff5: 306 idle samples
# (peak 0.11042 rad/s), 500 LowState ages (peak 54.5 ms).
STILL_RAD_S = 0.15
MAX_FEEDBACK_NS = 150_000_000


def unique_fields(pairs):
    result = dict(pairs)
    if len(result) != len(pairs):
        raise ValueError("duplicate_input_field")
    return result


class RosLink:
    def __init__(self, executor, card, token):
        from rclpy.callback_groups import MutuallyExclusiveCallbackGroup
        from rclpy.node import Node
        from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy, DurabilityPolicy
        from std_msgs.msg import String

        if executor.context.get_domain_id() != 42:
            raise ValueError("expected_ros_domain_42")
        self.executor = executor
        self.node = Node("adam_teleop_control", context=executor.context)
        try:
            qos = QoSProfile(
                depth=16,
                history=HistoryPolicy.KEEP_LAST,
                reliability=ReliabilityPolicy.RELIABLE,
                durability=DurabilityPolicy.VOLATILE,
            )
            pub = self.node.create_publisher(String, wire.STATE_TOPIC, qos)

            def report():
                value = card.feedback(token)
                if value is not None:
                    pub.publish(String(data=json.dumps(value, allow_nan=False)))

            self.node.create_subscription(
                String, wire.COMMAND_TOPIC, lambda msg: card.receive(token, msg.data), qos
            )
            # A reliable feedback publish may block. Preserve ordered input
            # edges in the default group, separate from the display timer.
            self.report_group = MutuallyExclusiveCallbackGroup()
            self.node.create_timer(0.1, report, callback_group=self.report_group)
            if executor.add_node(self.node) is False:
                raise RuntimeError("ROS executor rejected teleop_control")
        except Exception:
            self.node.destroy_node()
            raise

    def close(self):
        try:
            self.executor.remove_node(self.node)
        finally:
            self.node.destroy_node()


class TeleopControl:
    name = "teleop_control"

    def __init__(self, executor, arm, hand, state, power, *, link_factory=RosLink, clock=time.monotonic_ns):
        self.arm, self.hand, self.state, self.power = arm, hand, state, power
        self.executor = executor
        self.clock, self.link_factory = clock, link_factory
        self.lock = arm.target_lock
        self.previous_switch_interval = None
        self.release_timeout = False
        self.terminal_only = False
        self.link = self.instance = self.authorized = self.token = None
        self.op = Operator(wire.host_clock_id())
        self.q = self.release_ns = self.last_tick = self.anchor = None
        self.fault = ""
        self.last_deadline = None
        self.cycle_peaks = {}
        self.paused = self.closing = False
        self.writes = self.hand_writes = self.sequence = 0
        self.max_grip, self.scale, self.wrist_scale = 0, 0.55, 0.4
        self.servo = self.latest_output = self.processed = None
        self.fingers = self.lowstate_tick = self.last_release_reason = None
        self.input_after_ns = 0

    def get_tool(self):
        actions = {"info": [], "config": [], "start": ["input_topic"], "stop": [], "pause": [], "resume": []}
        fields = {
            "allow_full_body_hold": dict(
                type="boolean",
                default=False,
                title="已悬挂静止、开发者模式且独占，允许接管 31 轴并保持腿、腰、颈",
            ),
            "position_scale": dict(
                type="number", minimum=0.1, maximum=1.0, default=0.55, title="手柄位移倍率"
            ),
            "wrist_scale": dict(
                type="number", minimum=0.0, maximum=0.6, default=0.4, title="腕部相对转角倍率，0 锁定"
            ),
            "max_grip_percent": dict(
                type="integer",
                minimum=0,
                maximum=30,
                default=0,
                title="扳机最大握持百分比，0 禁用，启用前双手须已张开",
            ),
        }
        for field in fields.values():
            field["scope"] = "instance"
        topic = {"port_id": "command", "format": wire.COMMAND_FORMAT}
        if self.instance is not None:
            topic["topic"] = wire.COMMAND_TOPIC
        return {
            "name": self.name,
            "multiInstance": False,
            "type": "actuator",
            "description": "Adam Pro 双臂遥操。仅限可靠悬挂、开发者模式、独占控制。"
            "双臂自然下垂，松开握把及扳机，X+A 一秒，松键后双握。松任一握把保持，"
            "松双握把后长按 Y+B 一秒卸力。停用行走及其他动作，专人看守实体急停。无动态平衡、碰撞规划或力控。",
            "configSchema": {"type": "object", "additionalProperties": False, "properties": fields},
            "inputSchema": {
                "type": "object",
                "required": ["action"],
                "properties": {
                    "action": {"type": "string", "enum": list(actions)},
                    "instance_id": {"type": "string"},
                    "input_topic": {"type": "string"},
                    "input_topics": {"type": "array", "items": {"type": "string"}},
                    "config": {"type": "object", "properties": fields},
                },
                "x-resource": ["adam_upper_body", "adam_hands"],
                "x-is-dangerous": True,
                "x-hooks": {
                    "on_interrupt_motion": {"action": "pause"},
                    "on_interrupt_all": {"action": "pause"},
                },
                "x-action-params": {key: {"params": params} for key, params in actions.items()},
            },
            "topic_in": [topic],
            "topic_out": [{"port_id": "state", "format": wire.FEEDBACK_FORMAT, "topic": wire.STATE_TOPIC}],
        }

    @property
    def reserved(self):
        return self.instance is not None

    def start(self):
        # Bundle boot does not subscribe or take control.
        return self.info()

    def _configure(self, instance, cfg):
        if self.reserved:
            if cfg.get("allow_full_body_hold") is False:
                self.authorized = None
                return self.stop()
            raise ValueError("stop_before_config")
        self.authorized = None
        values = {}
        fields = self.get_tool()["configSchema"]["properties"]
        if set(cfg) - fields.keys() - {"_tool_name", "instance_id"}:
            raise ValueError("unsupported_teleop_config")
        for key, spec in fields.items():
            v = cfg.get(key, spec["default"])
            if spec["type"] == "boolean":
                if type(v) is not bool:
                    raise ValueError(key)
            elif (
                type(v) not in (int, float)
                or not spec["minimum"] <= v <= spec["maximum"]
                or (spec["type"] == "integer" and int(v) != v)
            ):
                raise ValueError(key)
            values[key] = v
        self.scale = values["position_scale"]
        self.wrist_scale = values["wrist_scale"]
        self.max_grip = int(values["max_grip_percent"])
        self.authorized = instance if values["allow_full_body_hold"] else None
        return {"state": "configured", **values}

    def _connect(self, instance, args):
        topics = args.get("input_topics", [args.get("input_topic")])
        if (
            not isinstance(topics, list)
            or len(topics) != 1
            or args.get("input_topic", topics[0]) != topics[0]
        ):
            raise ValueError("请连接 teleop_device 的 /teleop/command")
        wire.binding_from_topic(topics[0])
        if self.reserved:
            if self.closing:
                raise ValueError("stop_pending")
            return self.info()
        if self.authorized != instance:
            raise ValueError("请先在齿轮确认 allow_full_body_hold")
        if self.fault:
            raise ValueError(self.fault)
        if not all((self.executor, self.arm, self.state, self.power)):
            raise ValueError("requires ROS2, arm, state and estop")
        if self.op.clock_id == "unknown-boot":
            raise ValueError("missing_host_boot_id")
        if self.max_grip and not self.hand:
            raise ValueError("hand_unavailable")
        self.servo = Motion(self.scale, self.wrist_scale, self.arm.joint_names)
        self.op = Operator(wire.host_clock_id(), bool(self.max_grip))
        self.server = uuid.uuid4().hex
        self.token = object()
        self.paused = self.closing = self.release_timeout = False
        self.sequence = self.writes = self.hand_writes = 0
        self.last_deadline = None
        self.cycle_peaks = {}
        self.last_release_reason = self.latest_output = self.processed = self.fingers = None
        self.arm.attach_target_provider(self)
        try:
            if self.hand:
                self.hand.prepare_stream(self.max_grip)
            self.state.set_servo_active(True)
            self.power.servo_active = True
            self.arm.start()
            self.link = self.link_factory(self.executor, self, self.token)
        except Exception:
            self._detach()
            raise
        # CPython's normal 5 ms GIL quantum can consume a 20 ms budget
        # on repeated NumPy calls. Limit it only while this card is running.
        interval = sys.getswitchinterval()
        if interval > 0.001:
            self.previous_switch_interval = interval
            sys.setswitchinterval(0.001)
        self.input_after_ns = self.clock()
        self.instance = instance
        return self.info()

    def _detach(self):
        self.arm.detach_target_provider(self)
        self.power.servo_active = False
        self.state.set_servo_active(False)

    def dispatch(self, action, args):
        try:
            instance = args.get("instance_id", self.instance or "default")
            if not isinstance(instance, str) or not instance or len(instance) > 128:
                raise ValueError("invalid_instance")
            if self.reserved and instance != self.instance:
                raise ValueError("RESOURCE_BUSY: another instance")
            if action == "stop":
                return self.stop(retry=self.closing)
            if action == "config":
                cfg = args.get("config", args)
                if not isinstance(cfg, dict):
                    raise ValueError("invalid_config")
                return self._configure(instance, cfg)
            if action == "start":
                return self._connect(instance, args)
            with self.lock:
                if action in ("pause", "resume") and self.reserved:
                    if action == "pause":
                        self.paused = True
                        self.op.end_interval()
                        self.op.reset("paused")
                        self._release()
                    elif self.paused and self.release_ns is None and not self.fault:
                        self.input_after_ns = self.clock()
                        self.paused = False
                        self.op.reset("waiting_baseline_confirmation")
                if action in ("info", "pause", "resume"):
                    return self.info()
                raise ValueError("unknown_action")
        except Exception as exc:
            return {"state": "error", "error": str(exc)}

    def receive(self, token, data):
        entered_ns = self.clock()
        if token is not self.token:
            return
        error = None
        stamp = None
        try:
            if not isinstance(data, str) or len(data.encode()) > wire.MAX_WIRE_BYTES:
                raise ValueError("frame_too_large")
            value = json.loads(data, object_pairs_hook=unique_fields)
            if isinstance(value, dict):
                stamp = value.get("received_monotonic_ns")
            frame = wire.validate_input(
                value, now_ns=entered_ns, clock_id=self.op.clock_id, max_age_ns=MAX_AGE_NS
            )
        except (ValueError, TypeError, OverflowError, RecursionError, KeyError) as exc:
            error = str(exc) or "invalid_input"
        decoded_ns = self.clock()
        with self.lock:
            if (
                not self.reserved
                or token is not self.token
                or self.fault
                or self.paused
                or self.closing
                or self.release_ns is not None
                or (type(stamp) is int and stamp < self.input_after_ns)
            ):
                return
            holding = self.q is not None
            if error == "input_stale":
                self.op.reject_stale(holding=holding)
            elif error:
                self.op.reset("invalid_input")
            else:
                try:
                    self.op.receive(
                        frame, self.clock(), entered_ns=entered_ns, decoded_ns=decoded_ns, holding=holding
                    )
                except ValueError:
                    self.op.reset("invalid_input")
            if self.op.align is None:
                self._release()

    def _release(self):
        if self.q is not None and self.release_ns is None:
            self.op.end_interval()
            self.last_release_reason = self.op.reason
            self.release_ns = self.clock()
            self.arm.begin_release_locked(self, terminal_only=False)
            self.op.reset("releasing")

    def _sample(self, takeover):
        msg, progress = self.state.servo_feedback()
        stamp = None if progress is None else round(progress * 1e9)
        if msg is None or stamp is None or not 0 <= self.clock() - stamp <= MAX_FEEDBACK_NS:
            raise ValueError("stale_lowstate")
        if not self.power.power_ready():
            raise ValueError("power_or_control_unavailable")
        if not self.arm.writer_matched():
            raise ValueError("no_lowcmd_reader")
        if not takeover and (msg.tick - self.lowstate_tick) % (1 << 32) >= 1 << 31:
            raise ValueError("lowstate_tick_regressed")
        self.lowstate_tick = msg.tick
        motors = msg.motor_state
        if len(motors) != len(self.arm.joint_names):
            raise ValueError("expected_31_motors")
        for i, m in enumerate(motors):
            if m.state or not math.isfinite(m.q) or not math.isfinite(m.dq):
                raise ValueError(f"motor_fault_{i}")
            if i < len(HOLD_LIMITS) and not HOLD_LIMITS[i][0] <= m.q <= HOLD_LIMITS[i][1]:
                raise ValueError(f"hold_outside_bounds_{i}")
            if takeover and abs(m.dq) > STILL_RAD_S:
                raise ValueError(f"not_still_{i}")
        return np.array([float(m.q) for m in motors]), stamp

    def _fingers(self, frame, dt):
        goal = self.fingers.copy()
        for i, side in enumerate(SIDES):
            trigger = frame[side]["trigger"]
            if trigger > TRIGGER_DEADBAND:
                self.triggered[i] = True
            if self.triggered[i]:
                sl = slice(i * 6, i * 6 + 6)
                level = max(0.0, trigger - TRIGGER_DEADBAND) / (1.0 - TRIGGER_DEADBAND)
                goal[sl] = self.hand.grip_shape(level * self.max_grip)[sl]
        step = self.hand.stream_step(dt, self.max_grip)
        command = self.fingers + np.clip(goal - self.fingers, -step, step)
        if not np.array_equal(command, self.fingers):
            self.hand.write_stream(command.tolist())
            self.fingers = command
            self.hand_writes += 1

    def _anchor(self, frame, q):
        self.servo.rebase(frame, q)
        self.anchor = self.op.generation
        self.triggered = [False, False]

    def _takeover(self, q):
        self._anchor(self.op.last, q)
        if self.max_grip:
            self.fingers = np.array(self.hand.stream_positions(), dtype=int)
            # Allow no more initial displacement than one normal hand step.
            tolerance = self.hand.stream_step(self.arm.period, 100)
            if abs(self.fingers - self.hand.grip_shape(0)).max() > tolerance:
                raise ValueError("open_both_hands_before_start")
        self.q = q.copy()

    def fault_locked(self, reason):
        self.op.reset(reason[:180] or "driver_error")
        if self.arm.lowcmd_active or self.terminal_only:
            self.fault = self.op.reason
        else:
            self.q = self.anchor = self.last_tick = None

    def _solve(self, frame, dt):
        # The sole writer owns Motion and q. During an active stream detach
        # waits for this writer's terminal packet. Let input/stop invalidate
        # the generation while NumPy runs. Never unlock during first takeover.
        q, align, limit = self.q, self.op.align, self.arm.velocity_limit * dt
        self.lock.release()
        try:
            return self.servo.step(frame, q, align, limit)
        finally:
            self.lock.acquire()

    def sample_locked(self, dt, *, releasing):
        """LowCmdTargetProvider: no DDS write or network query during sampling."""
        if not self.reserved or self.fault:
            return None
        now = self.clock()
        self.op.expire(now, holding=self.q is not None)
        if self.q is None and not self.op.engaged and not self.terminal_only:
            return None
        if self.last_tick is not None and not 0 <= now - self.last_tick <= MAX_AGE_NS:
            raise RuntimeError("write_loop_stalled")
        takeover = self.q is None or self.terminal_only
        actual, stamp = self._sample(takeover)
        sampled_ns = self.clock()
        step_ns = cpu_ns = None
        frame = self.op.last
        epoch, generation = self.op.epoch, self.op.generation
        if self.terminal_only:
            self.servo.validate_seed(actual)
            self.q = actual
        elif takeover:
            self._takeover(actual)
        if self.last_tick is not None:
            self._peak("period", now - self.last_tick)
        self.last_tick = now
        # One common input horizon at SDK speed, also A3 Replay's .15 rad guard.
        lead = self.arm.velocity_limit * wire.MAX_INPUT_AGE_NS / 1e9
        if self.release_ns is None and abs(self.q - actual).max() > lead:
            raise RuntimeError("tracking_error")
        if self.closing or releasing:
            self._release()
        candidate = self.q
        moving = self.op.engaged and frame is not self.processed and self.release_ns is None
        dt = min(self.arm.period, max(0.0, dt))
        if moving:
            self.processed = frame
            try:
                if self.anchor != generation:
                    self._anchor(frame, self.q)
                elif not takeover:
                    step_start = self.clock()
                    cpu_start = time.thread_time_ns()
                    try:
                        proposed = self._solve(frame, dt)
                    finally:
                        cpu_ns = time.thread_time_ns() - cpu_start
                        step_ns = self.clock() - step_start
                    # A newer pose is allowed, a grip edge or stale result is not.
                    if (
                        generation == self.op.generation
                        and self.op.engaged
                        and 0 <= self.clock() - frame["received_monotonic_ns"] <= MAX_AGE_NS
                    ):
                        if abs(proposed - actual).max() <= lead:
                            candidate = proposed
                        else:
                            self.op.reset("tracking_lag_regrip", forget=False)
            except (ValueError, np.linalg.LinAlgError) as exc:
                if generation == self.op.generation:
                    self.op.reset(str(exc), forget=False)

        if self.max_grip and self.release_ns is None:
            try:
                self.hand.stream_positions()
            except ValueError as exc:
                self.op.reset(str(exc))
        self.op.expire(self.clock(), site="writer_end", holding=True)
        if not self.op.engaged:
            candidate = self.q
        if takeover and not self.terminal_only and not self.op.engaged:
            self.q = self.anchor = self.last_tick = None
            return None
        if self.op.align is None:
            self._release()
        finished = self.clock()
        feedback_elapsed = finished - stamp
        work_elapsed = finished - now
        self._peak("feedback_age", feedback_elapsed)
        self._peak("sample", sampled_ns - now)
        self._peak("cycle", work_elapsed)
        if step_ns is not None:
            self._peak("motion_step", step_ns)
            self._peak("motion_cpu", cpu_ns)
        if feedback_elapsed > MAX_FEEDBACK_NS or work_elapsed > self.arm.period * 1e9:
            # Snapshot the failing cycle, not the most recent successful output.
            # Keep the evidence across stop/release. No logging in the writer.
            self.last_deadline = dict(
                feedback_expired=feedback_elapsed > MAX_FEEDBACK_NS,
                cycle_overrun=work_elapsed > self.arm.period * 1e9,
                feedback_age_ms=round(feedback_elapsed / 1e6, 3),
                cycle_ms=round(work_elapsed / 1e6, 3),
                budget_ms=round(self.arm.period * 1e3, 3),
                sample_ms=round((sampled_ns - now) / 1e6, 3),
                feedback_at_start_ms=round((now - stamp) / 1e6, 3),
                motion_cpu_ms=None if cpu_ns is None else round(cpu_ns / 1e6, 3),
                motion_step_ms=None if step_ns is None else round(step_ns / 1e6, 3),
                sequence=frame["sequence"] if frame else None,
                takeover=takeover,
                releasing=releasing,
                terminal_only=self.terminal_only,
            )
            raise RuntimeError("control_deadline_exceeded")
        self.pending = (candidate, actual, stamp, frame, epoch, generation, moving, dt)
        return (actual.tolist() if takeover else None), dict(enumerate(candidate[17:].tolist(), 17))

    def _peak(self, name, ns):
        self.cycle_peaks[name] = max(ns, self.cycle_peaks.get(name, 0))

    def on_written(self, terminal, *, lock_ns, write_ns):
        """The writer has accepted this sample. Never act on a superseded grip."""
        with self.lock:
            self._peak("writer_lock", lock_ns)
            self._peak("dds_write", write_ns)
            candidate, actual, stamp, frame, epoch, generation, moving, dt = self.pending
            self.q = candidate
            sent = self.clock()
            self.op.expire(sent, site="after_write", holding=True)
            if self.op.align is None:
                self._release()
            if (
                self.op.engaged
                and self.op.generation == generation
                and moving
                and self.max_grip
                and self.op.last is frame
                and sent - frame["received_monotonic_ns"] <= MAX_AGE_NS
            ):
                try:
                    self._fingers(frame, dt)
                except RuntimeError as exc:
                    self.op.reset(str(exc))
                    self._release()
            # Single diagnostic sample, also the future teaching capture boundary.
            self.latest_output = dict(
                monotonic_ns=sent,
                feedback_ns=stamp,
                sequence=frame["sequence"],
                mapping_epoch=epoch,
                generation=generation,
                target_q=tuple(candidate[17:].tolist()),
                measured_q=tuple(actual[17:].tolist()),
                hand_positions=None if self.fingers is None else tuple(self.fingers.tolist()),
                paused=not self.op.engaged,
                releasing=self.release_ns is not None,
            )
            if terminal:
                self.terminal_only = False
                self.q = self.anchor = self.last_tick = self.release_ns = None
                self.op.reset("waiting_baseline_confirmation")
                self.input_after_ns = sent
                return actual.tolist()

    def _phase(self):
        if self.fault:
            return "fault"
        if not self.reserved:
            return "idle"
        if self.release_ns is not None:
            return "releasing"
        if self.q is None:
            return "ready"
        return "active" if self.op.engaged else "hold"

    def info(self, *, include_timing=True):
        with self.lock:
            frame = self.op.last
            progress = self.state.servo_feedback()[1] if self.state and self.reserved else None
            phase = self._phase()
            tool = self.get_tool()
            return {
                "state": "error" if self.fault else "running" if self.reserved else "idle",
                "session_id": self.server if self.reserved else None,
                "feedback_age_ms": None
                if progress is None
                else round(self.clock() / 1e6 - progress * 1e3, 1),
                "mapping_epoch": self.op.epoch,
                "last_release_reason": self.last_release_reason,
                "last_output": self.latest_output.copy() if self.latest_output else None,
                "position_scale": self.scale,
                "wrist_scale": self.wrist_scale,
                "phase": phase,
                "reason": self.fault or self.op.reason,
                "reserved": self.reserved,
                "lowcmd_active": self.q is not None and not self.fault,
                "release_uncertain": bool(self.fault or self.release_timeout),
                "paused": self.paused,
                "mapped": self.op.align is not None,
                "writes": self.writes,
                "hand_writes": self.hand_writes,
                "max_grip_percent": self.max_grip,
                "source_sequence": frame["sequence"] if frame else None,
                **(
                    dict(
                        input_stats=self.op.timing(),
                        cycle_peaks_ms={k: round(v / 1e6, 3) for k, v in self.cycle_peaks.items()},
                        last_deadline=dict(self.last_deadline) if self.last_deadline else None,
                    )
                    if include_timing
                    else {}
                ),
                "input_age_ms": round((self.clock() - frame["received_monotonic_ns"]) / 1e6, 1)
                if frame
                else None,
                "commanded_ik_error_mm": [round(v * 1000, 1) for v in self.servo.errors]
                if self.servo
                else None,
                "topic_in": tool["topic_in"],
                "topic_out": tool["topic_out"],
            }

    def feedback(self, token):
        with self.lock:
            f = self.op.last
            if not self.reserved or token is not self.token or not f:
                return None
            phase, reason = self._phase(), self.fault or self.op.reason
            self.sequence += 1
            return dict(
                schema=wire.FEEDBACK_SCHEMA,
                instance_id=f["instance_id"],
                control_instance_id=self.instance or "adam",
                server_epoch=self.server,
                clock_id=self.op.clock_id,
                sequence=self.sequence,
                emitted_monotonic_ns=self.clock(),
                source_sequence=f["sequence"],
                connection_epoch=f["connection_epoch"],
                space_epoch=f["space_epoch"],
                mapping_epoch=self.op.epoch,
                state=phase,
                reason=reason,
                capabilities=["dual_arm_teleop"],
                execution=dict(
                    mode="live",
                    output_active=self.q is not None and not self.fault,
                    ownership_held=self.q is not None,
                    physical_confirmed=False,
                ),
                receipts=[],
                text=f"Adam {phase} {reason}",
            )

    def stop(self, *, retry=False):
        with self.lock:
            self.authorized = None
            if not self.reserved:
                return self.info()
            self.closing = True
            self.op.end_interval()
            self.op.reset("stopping")
            link, self.link = self.link, None
            self.token = None
            if retry and self.fault:
                # Only an explicit repeated stop can retry a failed release.
                # Recheck all feedback and use a fresh 31-axis zero-upper-Kp
                # packet. Never replay an interrupted ramp or stale targets.
                self.fault = ""
                self.terminal_only = True
                self.last_tick = None
                self.release_ns = self.clock()
                self.arm.begin_release_locked(self, terminal_only=True)
            elif not self.fault:
                self._release()
        cleanup_error = None
        if link:
            try:
                link.close()
            except Exception as exc:
                cleanup_error = str(exc)
        try:
            self._detach()
        except RuntimeError as exc:
            self.release_timeout = True
            return {**self.info(), "state": "error", "error": str(exc), "release_uncertain": True}
        finally:
            if self.previous_switch_interval is not None:
                if sys.getswitchinterval() == 0.001:
                    sys.setswitchinterval(self.previous_switch_interval)
                self.previous_switch_interval = None
        with self.lock:
            self.instance = None
            self.paused = self.release_timeout = False
            self.op.reset("stopped")
            if cleanup_error:
                return {**self.info(), "state": "error", "error": cleanup_error}
            return self.info()
