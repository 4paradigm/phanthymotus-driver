"""Adam Pro PICO actuator. Reuses Adam's one LowCmd thread and hand writer."""

from __future__ import annotations

import json
import math
import sys
import time
import uuid
from collections import deque
from concurrent.futures import ThreadPoolExecutor
from copy import copy, deepcopy
from dataclasses import dataclass

import numpy as np

from common import teleop_contract as wire
from adam_teleop_input import Operator, MAX_AGE_NS, TRIGGER_DEADBAND
from adam_teleop_motion import HOLD_LIMITS, Motion, SIDES


# Shared Adam Pro measurements in #1001 c60cfff5: 306 idle samples
# (peak 0.11042 rad/s), 500 LowState ages (peak 54.5 ms).
STILL_RAD_S = 0.15
MAX_FEEDBACK_NS = 150_000_000
# Existing three-period continuity guard. Independent of PICO freshness.
MAX_WRITE_GAP_NS = 60_000_000
# Preserve the existing joint lead guard independently of wire defaults.
MAX_LEAD_RAD = 0.15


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


@dataclass(frozen=True)
class IKStep:
    """One immutable input snapshot. Only the worker changes its private Motion."""

    token: object
    identity: tuple
    epoch: int
    generation: int
    frame: dict
    seed: np.ndarray
    align: np.ndarray
    motion: Motion
    submitted_ns: int

    def solve(self, clock, limit):
        start, cpu = clock(), time.thread_time_ns()
        try:
            target = self.motion.step(self.frame, self.seed, self.align, limit)
        except Exception as exc:
            target = exc
        return self, target, start - self.submitted_ns, clock() - start, time.thread_time_ns() - cpu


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
        self.op = Operator(wire.host_clock_id(), hold_ns=MAX_AGE_NS)
        self.q = self.release_ns = self.last_send_ns = self.anchor = None
        self.fault = ""
        self.pool = self.ik = self.pending = self.ik_since = None
        self.release_events = deque(maxlen=32)
        self.history = deque(maxlen=150)
        self.fault_traces = deque(maxlen=2)
        self.cycle_row = self.written_tick = None
        self.previous_terminal = self.takeover_packet = None
        self.release_event = None
        self.last_feedback_ns = self.last_ik_ns = self.last_written_ns = None
        self.ik_stats = {}
        self.first_fault = None
        self.last_deadline = self.last_limit = None
        self.overruns = 0
        self.tracking_error = None
        self.terminal_written = False
        self.cycle_peaks = {}
        self.paused = self.closing = False
        self.writes = self.hand_writes = self.sequence = 0
        self.max_grip, self.scale, self.wrist_scale = 0, 0.55, 0.4
        self.hold_timeout_s, self.empty_hands_clear = 5.0, False
        self.servo = self.latest_output = self.processed = None
        self.fingers = self.lowstate_tick = self.last_release_reason = None
        self.input_after_ns = 0

    def get_tool(self):
        actions = {
            "info": ["include_trace"],
            "config": [],
            "start": ["input_topic"],
            "stop": [],
            "status": [],
            "pause": [],
            "resume": [],
            "end_teleop": [],
        }
        fields = {
            "allow_full_body_hold": dict(
                type="boolean",
                default=False,
                title="已悬挂静止、开发者模式且独占，允许接管 31 轴并保持腿、腰、颈",
            ),
            "hold_timeout_s": dict(
                type="number", minimum=0, default=5.0, title="松握后自动卸力等待秒数，0 关闭"
            ),
            "empty_hands_clear": dict(
                type="boolean",
                default=False,
                title="全程空手、无负载、下落路径净空，允许松握超时卸力（仅禁用手指时生效）",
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
        labels = {
            "status": "查看遥操状态",
            "pause": "暂停并卸力",
            "resume": "恢复等待标定",
            "end_teleop": "结束遥操并交权",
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
            "松双握把后长按 Y+B 一秒卸力。退出选「结束遥操并交权」。停用行走及其他动作，专人看守实体急停。无动态平衡、碰撞规划或力控。",
            "configSchema": {"type": "object", "additionalProperties": False, "properties": fields},
            "inputSchema": {
                "type": "object",
                "required": ["action"],
                "properties": {
                    "action": {
                        "type": "string",
                        "enum": list(actions),
                        "oneOf": [{"const": k, "title": labels.get(k, k)} for k in actions],
                    },
                    "instance_id": {"type": "string"},
                    "include_trace": {"type": "boolean", "default": False},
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
                "x-action-params": {
                    key: {"params": params, "description": labels.get(key, key)}
                    for key, params in actions.items()
                },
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
                or not math.isfinite(v)
                or not spec["minimum"] <= v <= spec.get("maximum", math.inf)
                or (spec["type"] == "integer" and int(v) != v)
            ):
                raise ValueError(key)
            values[key] = v
        self.scale = values["position_scale"]
        self.wrist_scale = values["wrist_scale"]
        self.max_grip = int(values["max_grip_percent"])
        self.hold_timeout_s = values["hold_timeout_s"]
        self.empty_hands_clear = values["empty_hands_clear"]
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
        # At 60 ms invalidate motion. Allow one more complete input delivery
        # window to retain the heading, never to extend a grip or IK job.
        self.op = Operator(
            wire.host_clock_id(),
            bool(self.max_grip),
            hold_ns=MAX_AGE_NS,
            grip_timeout_s=self.hold_timeout_s if self.empty_hands_clear and not self.max_grip else 0,
        )
        self.server = uuid.uuid4().hex
        self.token = object()
        self.paused = self.closing = self.release_timeout = False
        self.sequence = self.writes = self.hand_writes = 0
        self.last_deadline = self.last_limit = None
        self.overruns = 0
        self.tracking_error = None
        self.terminal_written = False
        self.cycle_peaks = {}
        self.last_release_reason = self.latest_output = self.processed = self.fingers = None
        self.ik_stats = dict(
            submitted=0,
            applied=0,
            discarded=0,
            expired=0,
            over_budget=0,
            not_ready=0,
            lead_holds=0,
            lead_slows=0,
            feedback_holds=0,
        )
        # One full lead at the arm speed limit bounds loss of following.
        # No extension to the validity of any individual pose.
        self.ik_progress_limit_ns = round(MAX_LEAD_RAD / self.arm.velocity_limit * 1e9)
        self.first_fault = self.pending = self.ik = self.ik_since = None
        self.arm.attach_target_provider(self)
        try:
            self.pool = ThreadPoolExecutor(max_workers=1, thread_name_prefix="adam-ik")
            self.pool.submit(lambda: None).result()  # Start before the writer or ROS input.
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
        if self.pool is not None:
            self.pool.shutdown(wait=False, cancel_futures=True)
            self.pool = None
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
            if action == "info" and args.get("include_trace") is True:
                with self.lock:
                    traces = list(self.fault_traces)
                    result = self.info()
                # No trace copying or JSON encoding on the writer lock.
                return {**result, "fault_traces": deepcopy(traces)}
            # Canvas hides lifecycle verbs. Both entry points use the same
            # explicit stop, including the guarded terminal-only retry.
            if action in ("stop", "end_teleop"):
                return self.stop(explicit=True)
            if action == "config":
                cfg = args.get("config", args)
                if not isinstance(cfg, dict):
                    raise ValueError("invalid_config")
                return self._configure(instance, cfg)
            if action == "start":
                return self._connect(instance, args)
            if action in ("info", "status"):
                return self.info(include_timing=action == "info")
            with self.lock:
                if action not in ("pause", "resume"):
                    raise ValueError("unknown_action")
                if self.reserved and not self.fault and not self.closing:
                    if action == "pause":
                        self.paused = True
                        self.op.end_interval()
                        self.op.reset("paused")
                        self._release()
                    elif self.paused and self.release_ns is None:
                        self.input_after_ns = self.clock()
                        self.paused = False
                        self.op.reset("waiting_baseline_confirmation")
            return self.info()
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
                or (type(stamp) is int and stamp < self.input_after_ns)
            ):
                return
            if self.release_ns is not None:
                # Observe the first valid arrival after a writer-detected gap
                # without admitting controls during the unloading ramp.
                event = self.release_event
                if event and event["reason"] == "input_stale" and not error:
                    gap = event.get("timeout")
                    keys = ("instance_id", "device_id", "connection_epoch", "space_epoch")
                    if (
                        gap
                        and "next_sequence" not in gap
                        and tuple(frame[k] for k in keys) == self.op.identity
                        and stamp >= self.op.last["received_monotonic_ns"]
                        and frame["sequence"] > gap["sequence"]
                    ):
                        gap.update(
                            next_sequence=frame["sequence"],
                            gap_ms=(stamp - self.op.last["received_monotonic_ns"]) / 1e6,
                            delivery_ms=(self.clock() - stamp) / 1e6,
                        )
                return
            holding = self.q is not None
            if error == "input_stale":
                self.op.reject_stale(holding=holding, age_ns=self.clock() - stamp)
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
            else:
                self._submit_latest()

    def _record_release(self, reason):
        """One snapshot per release, including failures before a terminal retry."""
        if self.release_event is not None:
            return
        now = self.clock()
        frame = self.op.last
        detail = self.last_limit if self.last_limit and self.last_limit["reason"] == reason else None
        if reason == "input_stale":
            detail = dict(age_ms=round(self.op.stale_age_ns / 1e6, 3), limit_ms=self.op.stale_limit_ns / 1e6)
        self.last_release_reason = reason
        self.release_event = dict(
            session_id=self.server,
            mapping_epoch=self.op.epoch,
            reason=reason,
            monotonic_ns=now,
            limit=detail,
            sequence=frame["sequence"] if frame else None,
            input_age_ms=round((now - frame["received_monotonic_ns"]) / 1e6, 3) if frame else None,
            feedback_age_ms=None
            if self.last_feedback_ns is None
            else round((now - self.last_feedback_ns) / 1e6, 3),
            last_ik_ns=self.last_ik_ns,
            last_written_ns=self.last_written_ns,
            taken_over=self.last_written_ns is not None,
            terminal_written=False,
            completed_ns=None,
        )
        if reason == "input_stale" and self.op.last_timeout and self.op.stale_limit_ns != MAX_AGE_NS:
            self.release_event["timeout"] = self.op.last_timeout.copy()
        self.release_events.append(self.release_event)
        if reason not in (
            "hold_timeout",
            "operator_finish",
            "paused",
            "stopping",
            "release_buttons_then_regrip",
        ):
            self._freeze_trace(reason)

    def _freeze_trace(self, reason):
        event = self.release_event
        if "trace_ns" in event:
            return
        event["trace_ns"] = self.clock()
        # Earlier rows are immutable. Only the last row may have a pending
        # DDS receipt. Do not let a late receipt rewrite the fault snapshot.
        rows = list(self.history)
        if rows:
            rows[-1] = rows[-1].copy()
        history = getattr(self.state, "feedback_history", None)
        self.fault_traces.append(
            dict(
                trace_ns=event["trace_ns"],
                session_id=self.server,
                reason=reason,
                cycles=rows,
                lowstate=history() if history else None,
                previous_terminal=self.previous_terminal,
                takeover_packet=self.takeover_packet,
            )
        )

    def _trace_sample(self, frame, actual, stamp, msg):
        error = abs(self.q - actual)
        axis = int(error.argmax())
        held_axis = int(error[:17].argmax())
        now = self.clock()
        self.tracking_error = float(error[axis])
        self.cycle_row = dict(
            monotonic_ns=now,
            wake_late_ns=self.arm.wake_late_ns,
            writer_lock_ns=self.arm.writer_lock_ns,
            feedback_ns=stamp,
            tick=int(self.lowstate_tick),
            dds_source_ns=getattr(getattr(msg, "sample_info", None), "source_timestamp", None),
            mode_pr=getattr(msg, "mode_pr", None),
            arm_modes=tuple(getattr(m, "mode", None) for m in msg.motor_state[17:]),
            received_ns=frame["received_monotonic_ns"],
            source_ns=frame["source_monotonic_ns"],
            callback_ns=self.op.callback_ns,
            decoded_ns=self.op.decoded_ns,
            admitted_ns=self.op.admitted_ns,
            sequence=frame["sequence"],
            input_age_ms=(now - frame["received_monotonic_ns"]) / 1e6,
            grips=tuple(frame[side]["grip"] for side in SIDES),
            engaged=self.op.engaged,
            mapping_epoch=self.op.epoch,
            generation=self.op.generation,
            previous_q=tuple(self.q[17:].tolist()),
            measured_q=tuple(actual[17:].tolist()),
            measured_dq=tuple(float(m.dq) for m in msg.motor_state[17:]),
            held_axis=held_axis,
            held_error_rad=float(error[held_axis]),
            axis=axis,
            error_rad=self.tracking_error,
            lead_hold=False,
            feedback_hold=False,
            paused=not self.op.engaged,
            releasing=self.release_ns is not None,
            ik_q=None,
            written_q=None,
            write_ns=None,
            interval_ms=None,
        )
        self.history.append(self.cycle_row)

    def _release(self):
        if self.q is not None and self.release_ns is None:
            self.op.end_interval()
            self._record_release(self.op.reason)
            self.release_ns = self.clock()
            self.arm.begin_release_locked(self, terminal_only=False)
            self.op.reset("releasing")

    def _sample(self, takeover):
        reading = self.clock()
        msg, progress = self.state.servo_feedback()
        self._peak("feedback_read", self.clock() - reading)
        stamp = None if progress is None else round(progress * 1e9)
        self.last_feedback_ns = stamp
        age = None if stamp is None else self.clock() - stamp
        if msg is None or age is None or not 0 <= age <= MAX_FEEDBACK_NS:
            self.last_limit = dict(
                reason="stale_lowstate",
                age_ms=None if age is None else round(age / 1e6, 3),
                limit_ms=MAX_FEEDBACK_NS / 1e6,
            )
            raise ValueError("stale_lowstate")
        if not self.power.power_ready():
            raise ValueError("power_or_control_unavailable")
        if not self.arm.writer_matched():
            raise ValueError("no_lowcmd_reader")
        if self.terminal_only and msg.tick == self.lowstate_tick:
            raise ValueError("waiting_new_lowstate")
        if (not takeover or self.terminal_only) and (msg.tick - self.lowstate_tick) % (1 << 32) >= 1 << 31:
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
                self.last_limit = dict(reason="not_still", axis=i, dq=m.dq, limit_rad_s=STILL_RAD_S)
                raise ValueError(f"not_still_{i}")
        return np.array([float(m.q) for m in motors]), stamp, msg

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
            started = self.clock()
            self.hand.write_stream(command.tolist())
            self._peak("hand_write", self.clock() - started)
            self.fingers = command
            self.hand_writes += 1

    def _anchor(self, frame, q):
        self.servo.rebase(frame, q)
        self.anchor = self.op.generation
        # A finished result from a previous grip cannot seed this grip.
        if self.ik is not None and self.ik.done():
            self.ik = None
            self.ik_stats["discarded"] += 1
        self.blocked_axis = None
        self.processed = frame
        self.ik_since = self.clock() if self.ik is not None else None
        self.unserved_since = self.ik_since
        self.expired_results = 0
        self.triggered = [False, False]

    def _takeover(self, q):
        self._anchor(self.op.last, q)
        if self.max_grip:
            self.fingers = np.array(self.hand.stream_positions(), dtype=int)
            # Allow no more initial displacement than one normal hand step.
            tolerance = self.hand.stream_step(self.arm.period, 100)
            if abs(self.fingers - self.hand.grip_shape(0)).max() > tolerance:
                raise ValueError("open_both_hands_before_start")
        self.history.clear()
        self.written_tick = self.takeover_packet = None
        self.q = q.copy()
        self.last_ik_ns = self.last_written_ns = self.release_event = None
        self.terminal_written = False

    def fault_locked(self, reason):
        self.pending = None
        self.op.reset(reason[:180] or "driver_error")
        if self.arm.lowcmd_active or self.terminal_only:
            self.fault = self.op.reason
            self.first_fault = self.first_fault or self.fault
            self._record_release(self.fault)
            self._freeze_trace(self.fault)
            self.release_event["error"] = self.fault
            if self.last_limit and self.last_limit["reason"] == self.fault:
                self.release_event["error_limit"] = self.last_limit
        else:
            self.q = self.anchor = self.last_send_ns = self.release_ns = None

    def _submit_latest(self):
        # One running OR completed job. No FIFO. During DDS Write the new
        # seed is unconfirmed, so let on_written pick up the newest pose.
        op = self.op
        if (
            self.ik is not None
            or self.pending is not None
            or not op.engaged
            or self.anchor != op.generation
            or self.q is None
            or op.last is self.processed
        ):
            return
        # rebase replaces origin/last, chains and pose arrays are read-only.
        motion = copy(self.servo)
        motion.errors = self.servo.errors.copy()
        now = self.clock()
        job = IKStep(self.token, op.identity, op.epoch, op.generation, op.last, self.q, op.align, motion, now)
        self.processed = op.last
        self.ik_since = now
        if self.unserved_since is None:
            self.unserved_since = now
        self.ik = self.pool.submit(job.solve, self.clock, self.arm.velocity_limit * self.arm.period)
        self.ik_stats["submitted"] += 1

    def _take_ready(self, actual, dt, *, hold=False):
        # Called under target_lock after checking current LowState and power.
        # No waits, retries or catch-up steps on the sole LowCmd writer.
        if self.ik is None:
            return None, self.q
        if not self.ik.done():
            self.ik_stats["not_ready"] += 1
            return None, self.q
        future, self.ik = self.ik, None
        job, target, queue_ns, wall, cpu = future.result()
        self._peak("ik_queue", queue_ns)
        self._peak("motion_step", wall)
        self._peak("motion_cpu", cpu)
        self._peak("motion_off_cpu", max(0, wall - cpu))
        op = self.op
        late = queue_ns + wall > self.arm.period * 1e9
        self.ik_stats["over_budget"] += int(late)
        if (
            job.token is not self.token
            or job.identity != op.identity
            or job.epoch != op.epoch
            or job.generation != op.generation
            or job.seed is not self.q
            or not op.engaged
            or self.release_ns is not None
        ):
            self.ik_stats["discarded"] += 1
            return None, self.q
        # The writer period measures throughput. Only the original pose
        # timestamp determines freshness, even if newer inputs have arrived.
        if not 0 <= self.clock() - job.frame["received_monotonic_ns"] <= MAX_AGE_NS:
            self._discard_expired()
            return None, self.q
        if isinstance(target, (ValueError, np.linalg.LinAlgError)):
            raise target
        if isinstance(target, Exception):
            self.op.reset("ik_worker_failed")
            self.first_fault = self.first_fault or str(target)[:180] or type(target).__name__
            return None, self.q
        self.cycle_row.update(
            ik_q=tuple(target[17:].tolist()),
            ik_sequence=job.frame["sequence"],
            ik_received_ns=job.frame["received_monotonic_ns"],
        )
        self.last_ik_ns = job.submitted_ns + queue_ns + wall
        if hold:
            # Retire the superseded solution so on_written can schedule the
            # latest pose without advancing the commanded seed.
            self.ik_stats["discarded"] += 1
            return None, self.q
        # Keep one write horizon in reserve. Slow only steps that would
        # increase the lead. A reversal can always reduce an existing lag.
        margin = self.arm.velocity_limit * MAX_WRITE_GAP_NS / 1e9
        ceiling = MAX_LEAD_RAD - margin
        delta = target - self.q
        error = self.q - actual
        outward = np.sign(delta) * error
        scale = min(1.0, (MAX_LEAD_RAD - float(outward.max())) / (2 * margin))
        step = self.arm.velocity_limit * dt * scale
        target = job.motion.limit_elapsed(target, self.q, job.align, step)
        blocked = (outward >= ceiling) | (abs(target - actual) > np.maximum(ceiling, abs(error)))
        if blocked.any():
            axis = int(blocked.argmax())
            self.unserved_since = None
            self.expired_results = 0
            self.ik_stats["lead_holds"] += 1
            self.cycle_row["lead_hold"] = True
            now = self.clock()
            if self.blocked_axis != axis:
                self.blocked_axis, self.blocked_since = axis, now
            elif now - self.blocked_since >= self.ik_progress_limit_ns:
                self.last_limit = dict(
                    reason="tracking_stalled",
                    axis=axis,
                    error_rad=float(abs(error[axis])),
                    candidate_error_rad=float(abs(target[axis] - actual[axis])),
                    limit_rad=ceiling,
                    wait_ms=(now - self.blocked_since) / 1e6,
                    limit_ms=self.ik_progress_limit_ns / 1e6,
                )
                self.op.reset("tracking_stalled")
            return None, self.q
        self.blocked_axis = None
        self.ik_stats["lead_slows"] += int(scale < 1 and abs(delta).max() > step + 1e-8)
        return job, target

    def _discard_expired(self):
        self.ik_stats["discarded"] += 1
        self.ik_stats["expired"] += 1
        self.expired_results += 1

    def _check_ik_progress(self, now):
        # A new request never restarts this clock. Successful output,
        # an intentional lead hold or a new grip starts a new interval.
        if self.unserved_since is None or now - self.unserved_since < self.ik_progress_limit_ns:
            return
        pending = self.ik is not None and not self.ik.done()
        blocked = pending and now - self.ik_since >= self.ik_progress_limit_ns
        reason = "ik_worker_timeout" if blocked else "ik_no_valid_result"
        self.last_limit = dict(
            reason=reason,
            wait_ms=round((now - self.unserved_since) / 1e6, 3),
            limit_ms=self.ik_progress_limit_ns / 1e6,
            expired_results=self.expired_results,
            pending_ms=round((now - self.ik_since) / 1e6, 3) if pending else None,
        )
        self.op.reset(reason)

    def sample_locked(self, dt, *, releasing):
        """LowCmdTargetProvider: no DDS write or network query during sampling."""
        if not self.reserved or self.fault:
            return None
        now = self.clock()
        cpu = time.thread_time_ns()
        self.op.expire(now, holding=self.q is not None)
        if self.q is None and not self.op.engaged and not self.terminal_only:
            return None
        self._peak("wake_late", self.arm.wake_late_ns)
        self._peak("writer_lock", self.arm.writer_lock_ns)
        if self.last_send_ns is not None:
            self._check_gap(now)
            dt = min(dt, (now - self.last_send_ns) / 1e9)
        takeover = self.q is None or self.terminal_only
        actual, stamp, msg = self._sample(takeover)
        sampled_ns = self.clock()
        ready = None
        frame = self.op.last
        epoch, generation = self.op.epoch, self.op.generation
        if self.terminal_only:
            self.servo.validate_seed(actual)
            self.q = actual
        elif takeover:
            self._takeover(actual)
        self._trace_sample(frame, actual, stamp, msg)
        if self.release_ns is None and self.tracking_error > MAX_LEAD_RAD:
            self.last_limit = dict(
                reason="tracking_error",
                axis=self.cycle_row["axis"],
                error_rad=self.tracking_error,
                limit_rad=MAX_LEAD_RAD,
            )
            raise RuntimeError("tracking_error")
        if self.closing or releasing:
            self._release()
        candidate = self.q
        dt = min(self.arm.period, max(0.0, dt))
        if self.op.engaged and self.release_ns is None:
            try:
                if self.anchor != generation:
                    self._anchor(frame, self.q)
                elif self.written_tick == self.lowstate_tick:
                    # Keep sending the confirmed pose, but never integrate
                    # another step against the same physical observation.
                    self.cycle_row["feedback_hold"] = True
                    self.ik_stats["feedback_holds"] += 1
                    if frame is not self.processed:
                        self._take_ready(actual, dt, hold=True)
                elif not takeover:
                    ready, candidate = self._take_ready(actual, dt)
                    if ready is None and self.op.engaged:
                        self._check_ik_progress(now)
            except (ValueError, np.linalg.LinAlgError) as exc:
                self.op.reset(str(exc), forget=False)

        if self.max_grip and self.release_ns is None:
            try:
                self.hand.stream_positions()
            except ValueError as exc:
                self.op.reset(str(exc))
        self.op.expire(self.clock(), site="writer_end", holding=True)
        if not self.op.engaged:
            ready = None
            candidate = self.q
        if takeover and not self.terminal_only and not self.op.engaged:
            self.q = self.anchor = self.last_send_ns = None
            return None
        if self.op.align is None:
            self._release()
        self.cycle = (now, cpu, sampled_ns, takeover, releasing)
        self.pending = (candidate, actual, stamp, frame, epoch, generation, ready, dt)
        return (actual.tolist() if takeover else None), dict(enumerate(candidate[17:].tolist(), 17))

    def _check_gap(self, now):
        gap = now - self.last_send_ns
        if not 0 <= gap <= MAX_WRITE_GAP_NS:
            self.last_limit = dict(
                reason="write_loop_stalled",
                gap_ms=gap / 1e6,
                limit_ms=MAX_WRITE_GAP_NS / 1e6,
                wake_late_ms=self.arm.wake_late_ns / 1e6,
                writer_lock_ms=self.arm.writer_lock_ns / 1e6,
            )
            raise RuntimeError("write_loop_stalled")

    def before_write_locked(self, lock_ns):
        """Recheck after SDK packet construction, immediately before DDS."""
        self._peak("prewrite_lock", lock_ns)
        now, cpu, sampled_ns, takeover, releasing = self.cycle
        _, _, stamp, frame, epoch, generation, ready, _ = self.pending
        if not self.power.power_ready():
            raise ValueError("power_or_control_unavailable")
        finished = self.clock()
        feedback_elapsed = finished - stamp
        work_elapsed = finished - now
        cpu_ns = time.thread_time_ns() - cpu
        self.cycle_row.update(
            pack_ns=self.arm.pack_ns, prewrite_lock_ns=lock_ns, cycle_ns=work_elapsed, cycle_cpu_ns=cpu_ns
        )
        self._peak("cycle_cpu", cpu_ns)
        self._peak("feedback_age", feedback_elapsed)
        self._peak("sample", sampled_ns - now)
        self._peak("cycle", work_elapsed)
        late = work_elapsed > self.arm.period * 1e9
        self.overruns += int(late)
        if feedback_elapsed > MAX_FEEDBACK_NS or late:
            # Keep the slow cycle even when a fresh sample recovers.
            # Keep the evidence across stop/release. No logging in the writer.
            self.last_deadline = dict(
                feedback_expired=feedback_elapsed > MAX_FEEDBACK_NS,
                cycle_overrun=late,
                feedback_age_ms=round(feedback_elapsed / 1e6, 3),
                prewrite_lock_ms=round(lock_ns / 1e6, 3),
                cycle_ms=round(work_elapsed / 1e6, 3),
                cycle_cpu_ms=round(cpu_ns / 1e6, 3),
                budget_ms=round(self.arm.period * 1e3, 3),
                sample_ms=round((sampled_ns - now) / 1e6, 3),
                feedback_at_start_ms=round((now - stamp) / 1e6, 3),
                ik_ready=ready is not None,
                sequence=(ready.frame if ready else frame)["sequence"],
                takeover=takeover,
                releasing=releasing,
                terminal_only=self.terminal_only,
            )
        # Account for preemption during diagnostic bookkeeping as well.
        finished = self.clock()
        feedback_elapsed = finished - stamp
        if feedback_elapsed > MAX_FEEDBACK_NS:
            self.last_limit = dict(
                reason="stale_lowstate",
                age_ms=round(feedback_elapsed / 1e6, 3),
                limit_ms=MAX_FEEDBACK_NS / 1e6,
            )
            raise RuntimeError("stale_lowstate")
        if self.last_send_ns is not None:
            self._check_gap(finished)
        if ready or (takeover and not self.terminal_only):
            source = ready.frame if ready else frame
            age = finished - source["received_monotonic_ns"]
            self.op.expire(finished, site="prewrite", holding=True)
            if (
                finished - now > self.arm.period * 1e9
                or not self.op.engaged
                or self.op.epoch != epoch
                or self.op.generation != generation
                or not 0 <= age <= MAX_AGE_NS
            ):
                self.pending = None
                if ready:
                    if age > MAX_AGE_NS:
                        self._discard_expired()
                    else:
                        self.ik_stats["discarded"] += 1
                if takeover:
                    self.q = self.anchor = self.last_send_ns = self.release_ns = None
                elif self.op.align is None:
                    self._release()
                return False
        # Only successful DDS submissions advance the output watchdog.
        self.sending_ns = finished
        return True

    def _peak(self, name, ns):
        self.cycle_peaks[name] = max(ns, self.cycle_peaks.get(name, 0))

    def on_written(self, terminal, *, command, issued_at, write_ns, receipt_lock_ns):
        """The writer has accepted this sample. Never act on a superseded grip."""
        # ArmControlPlugin holds target_lock through the receipt.
        if self.last_send_ns is not None:
            self._peak("period", self.sending_ns - self.last_send_ns)
        self.written_tick = self.lowstate_tick
        motors = command.motor_cmd
        packed = tuple(m.q for m in motors)
        self.cycle_row.update(
            write_ns=self.sending_ns,
            dds_call_ns=round(issued_at * 1e9),
            packed_error_rad=max(abs(a - b) for a, b in zip(packed, self.pending[0].tolist())),
            elbow_kp=motors[27].kp,
            dds_duration_ns=write_ns,
            receipt_lock_ns=receipt_lock_ns,
            interval_ms=None if self.last_send_ns is None else (self.sending_ns - self.last_send_ns) / 1e6,
            written_q=packed[17:],
            releasing=self.release_ns is not None,
        )
        if self.last_send_ns is None or terminal:
            # Retain actual 31-axis boundaries independently of the
            # short cycle history, including the previous unload.
            boundary = dict(
                sent_ns=self.sending_ns,
                q=packed,
                kp=tuple(m.kp for m in motors),
                kd=tuple(m.kd for m in motors),
                mode=tuple(m.mode for m in motors),
                mode_pr=command.mode_pr,
            )
            if terminal:
                self.previous_terminal = boundary
            else:
                self.takeover_packet = boundary
        self.last_send_ns = self.sending_ns
        self._peak("dds_write", write_ns)
        self._peak("receipt_lock", receipt_lock_ns)
        candidate, actual, stamp, frame, epoch, generation, ready, dt = self.pending
        self.pending = None
        if ready:
            self.unserved_since = None
            self.expired_results = 0
            self._peak("ik_source_at_check", self.sending_ns - ready.frame["received_monotonic_ns"])
            self.servo = ready.motion
            self.ik_stats["applied"] += 1
        self.q = candidate
        sent = self.last_written_ns = self.clock()
        self.op.expire(sent, site="after_write", holding=True)
        if self.op.align is None:
            self._release()
        if (
            self.op.engaged
            and self.op.generation == generation
            and ready
            and self.max_grip
            and self.op.last is frame
            and 0 <= sent - frame["received_monotonic_ns"] <= MAX_AGE_NS
            and 0 <= sent - stamp <= MAX_FEEDBACK_NS
            and self.power.power_ready()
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
            sequence=(ready.frame if ready else frame)["sequence"],
            mapping_epoch=epoch,
            generation=generation,
            target_q=self.cycle_row["written_q"],
            measured_q=self.cycle_row["measured_q"],
            hand_positions=None if self.fingers is None else tuple(self.fingers.tolist()),
            paused=not self.op.engaged,
            releasing=self.release_ns is not None,
        )
        if self.release_event is not None and self.release_ns is not None:
            peak = max(map(abs, self.cycle_row["measured_dq"]))
            self.release_event["peak_arm_speed_rad_s"] = max(
                peak, self.release_event.get("peak_arm_speed_rad_s", 0)
            )
        if terminal:
            self.terminal_only = False
            self.terminal_written = True
            if self.release_event is not None:
                self.release_event.update(
                    terminal_written=True, completed_ns=sent, terminal_measured_q=self.cycle_row["measured_q"]
                )
                self.release_event = None
            self.q = self.anchor = self.last_send_ns = self.release_ns = None
            self.op.reset("waiting_baseline_confirmation")
            self.input_after_ns = sent
            return actual.tolist()
        self._submit_latest()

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

    def _status(self):
        now = self.clock()
        remaining = self.op.hold_remaining(now)
        holding = self.q is not None and self.op.hold_since_ns is not None and not self.fault
        if self.fault:
            cause = "写入断档" if self.fault == "write_loop_stalled" else self.fault
            message = f"{cause}，已停发，卸力未确认。排除故障、确认路径净空且全身静止后选「结束遥操并交权」。"
        elif self.release_timeout:
            message = "等待卸力回执超时，控制权仍保留。检查反馈和写通道后重试结束。"
        elif self.release_ns is not None:
            message = "正在卸力，请等待末帧回执"
        elif self.terminal_written and self.op.align is None:
            message = "卸力末帧已写入，未验证物理姿态。" + (
                "仍占用控制权" if self.reserved else "已交还软件控制权"
            )
        elif holding and remaining is not None:
            message = f"松握保持，{remaining:.1f} 秒后卸力。松开双握把再双握可继续"
        elif self.q is not None and not self.op.engaged:
            message = "保持中，松开双握把再双握"
        else:
            message = self.op.reason
        return dict(
            reserved=self.reserved,
            terminal_written=self.terminal_written,
            release_uncertain=bool(self.fault or self.release_timeout or self.terminal_only),
            last_release_reason=self.last_release_reason,
            grip_hold=holding,
            hold_remaining_s=round(remaining, 3) if holding and remaining is not None else None,
            releasing=self.release_ns is not None and not self.fault,
            message=message,
        )

    def info(self, *, include_timing=True):
        with self.lock:
            frame = self.op.last
            progress = self.state.servo_feedback()[1] if self.state and self.reserved else None
            phase = self._phase()
            tool = self.get_tool()
            return {
                "state": "error" if self.fault else "running" if self.reserved else "idle",
                **self._status(),
                "hold_timeout_s": self.hold_timeout_s,
                "auto_release_enabled": bool(
                    self.empty_hands_clear and not self.max_grip and self.hold_timeout_s
                ),
                "session_id": self.server if self.reserved else None,
                "feedback_age_ms": None
                if progress is None
                else round(self.clock() / 1e6 - progress * 1e3, 1),
                "mapping_epoch": self.op.epoch,
                "last_output": self.latest_output.copy() if self.latest_output else None,
                "position_scale": self.scale,
                "wrist_scale": self.wrist_scale,
                "phase": phase,
                "reason": self.fault or self.op.reason,
                "lowcmd_active": self.q is not None and not self.fault,
                "first_fault": self.first_fault,
                "tracking_error_rad": self.tracking_error,
                "last_limit": self.last_limit.copy() if self.last_limit else None,
                "cycle_overruns": self.overruns,
                "paused": self.paused,
                "mapped": self.op.align is not None,
                "writes": self.writes,
                "hand_writes": self.hand_writes,
                "max_grip_percent": self.max_grip,
                "source_sequence": frame["sequence"] if frame else None,
                **(
                    dict(
                        input_stats=self.op.timing(),
                        ik_stats=self.ik_stats.copy(),
                        release_events=deepcopy(list(self.release_events)),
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
            status = self._status()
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
                    ownership_held=self.reserved,
                    **status,
                    physical_confirmed=False,
                ),
                receipts=[],
                text=f"Adam {phase} {status['message']}",
            )

    def stop(self, *, explicit=False):
        with self.lock:
            self.authorized = None
            if not self.reserved:
                return self.info()
            retry = self.closing
            self.closing = True
            self.op.end_interval()
            self.op.reset("stopping")
            link, self.link = self.link, None
            self.token = None
            # A missed write horizon suspends output, but has not yet
            # attempted a release. Other faults still require explicit retry.
            stalled = self.fault == "write_loop_stalled" and self.release_ns is None
            if explicit and self.fault and (retry or stalled):
                # Recheck all feedback and use a fresh 31-axis zero-upper-Kp
                # packet. Never replay an interrupted ramp or stale targets.
                self.fault = ""
                self.terminal_only = True
                self.last_send_ns = None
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
            return {
                **self.info(),
                "state": "error",
                "error": f"{exc}（画布选择「结束遥操并交权」）",
                "release_uncertain": True,
            }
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
