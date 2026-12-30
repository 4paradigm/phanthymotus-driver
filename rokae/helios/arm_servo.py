"""Helios single-arm motus.control/1 joint position sink and ServoJ scheduler."""

import asyncio
from copy import deepcopy
import json
import os
import threading
import time

from common.control import ControlSink, SCHEMA
from common.vendor_runtime import action_schema, tool
from .servo_model import descriptor, measured_joints
from .servo_session import servo_session
from .teach_servo import PERIOD


READY_TIMEOUT_S = 0.5
# asyncio can wake up to one clock resolution early. On Windows a 10 ms
# sleep alone can therefore return twice in the same monotonic clock tick.
POLL_S = max(PERIOD, time.get_clock_info("monotonic").resolution)


def _step(last, target, limits, dt):
    # A delayed tick never buys a larger jump or a burst of catch-up commands.
    dt = min(PERIOD, max(0.0, dt))
    result = []
    for q, goal, velocity, step in zip(last, target, limits["max_velocity"], limits["max_delta_per_step"],
                                       strict=True):
        bound = min(step, velocity * dt)
        result.append(q + max(-bound, min(bound, goal - q)))
    return result


class HeliosArmServo:
    PREFIX = "arm_servo"

    def __init__(self, config, namespace, ros2, *, joints, motion_gate, controller=None):
        self.ros2, self.joints = ros2, joints
        self.motion_gate, self.controller = motion_gate, controller
        self.enabled = (controller is not None and controller.native
                        and os.getenv("HELIOS_ARM_SERVO_ENABLED") == "1")
        self.topic = f"/{namespace}/arm_servo/state"
        self.urdf_topic = f"/{namespace}/arm_servo/urdf"
        self.outputs = [{"topic": self.topic, "format": "state/joint", "desc": "所选单臂七轴实测角度 (rad)"}]
        self.node = self.subscription = self.input_topic = None
        self.control = self.model_url = self.model_client = None
        self.needs_info = False
        self.side, self.source, self.dry_run = "left", "actucore:ik", True
        self.lock = threading.RLock()
        self.worker = self.sink = self.goal = None
        self.cancelled = threading.Event()
        self.shutdown = self.disconnect = self.fault = False
        self.result = {"state": "idle"}
        self._configure(config.get("arm_servo", {}))

    def get_tool(self):
        schema = action_schema({
            "start": ([], "连接关节目标流并等待新指令"),
            "stop": ([], "停止跟随并退订"),
            "info": ([], "查询控制接口、实测角度与停机确认"),
            "pause": ([], "停止跟随并交权，保留输入订阅。通过 info 核对停稳。"),
            "resume": ([], "重新检查状态，仅接受恢复后的新目标"),
        }, {"input_topic": {"type": "string"}})
        for action in ("start", "stop", "info"):
            schema["x-action-params"].pop(action)
        schema.update({"x-resource": "arm", "x-is-dangerous": True,
                       "x-hooks": {hook: {"action": "pause"}
                                   for hook in ("on_interrupt_motion", "on_interrupt_all")}})
        definition = tool(self.PREFIX, "actuator", "Helios 单臂七轴连续关节位置控制，默认空跑。", schema,
                          topic_in=[{"format": "control/joint", "desc": "按关节名序的七轴绝对目标 (rad)"}],
                          topic_out=deepcopy(self.outputs))
        definition["configSchema"] = {"type": "object", "properties": {
            "side": {"type": "string", "enum": ["left", "right"], "default": "left", "title": "手臂"},
            "source": {"type": "string", "default": "actucore:ik", "title": "上游 source"},
            "dry_run": {"type": "boolean", "default": True, "title": "只预览，不驱动手臂"},
        }}
        return definition

    def _configure(self, args):
        side = args.get("side", self.side)
        source = args.get("source", self.source)
        dry = args.get("dry_run", self.dry_run)
        if side not in ("left", "right") or not isinstance(source, str) or not source.strip():
            raise ValueError("arm_servo requires left/right and a nonempty source")
        if type(dry) is not bool:
            raise ValueError("dry_run must be boolean")
        if (side, source, dry) != (self.side, self.source, self.dry_run):
            if self.subscription is not None or self.fault:
                raise RuntimeError("stop arm_servo before changing its configuration")
            self.side, self.source, self.dry_run = side, source, dry
            self.needs_info |= self.control is not None
            self.control = None
            self.result = {"state": "idle"}

    def start(self):
        """Bundle startup installs publishers only. Core asks info before starting IK."""
        from rclpy.node import Node
        from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
        from std_msgs.msg import String

        with self.lock:
            if self.node is not None:
                return
            node = Node("helios_arm_servo", context=self.ros2.ctx_core)
            try:
                self.msg_type = String
                self.stream_qos = QoSProfile(depth=1, history=HistoryPolicy.KEEP_LAST,
                                             reliability=ReliabilityPolicy.BEST_EFFORT,
                                             durability=DurabilityPolicy.VOLATILE)
                model_qos = QoSProfile(depth=1, history=HistoryPolicy.KEEP_LAST,
                                       reliability=ReliabilityPolicy.RELIABLE,
                                       durability=DurabilityPolicy.TRANSIENT_LOCAL)
                self.model_pub = node.create_publisher(String, self.urdf_topic, model_qos)
                self.state_pub = node.create_publisher(String, self.topic, self.stream_qos)
                self.ros2.executor_core.add_node(node)
            except BaseException:
                node.destroy_node()
                raise
            self.node = node

    def _prepare_model(self):
        client = self.joints.client
        if self.control is not None and self.model_client is client:
            return
        self.control = None
        try:
            xml = self.joints.model_xml()
        except Exception as exc:
            raise RuntimeError("Helios URDF unavailable, check the joints model source") from exc
        control = descriptor(xml, self.side, self.urdf_topic)
        if self.joints.client is not client:
            raise RuntimeError("joint feedback endpoint changed during model discovery")
        msg = self.msg_type()
        msg.data = xml
        self.model_pub.publish(msg)
        self.control, self.model_url, self.model_client = control, client.url, client
        self.needs_info = False

    def _info(self):
        result = {**self.result, "side": self.side, "dry_run": self.dry_run, "source": self.source,
                  "hardware_enabled": self.enabled, "input_topic": self.input_topic,
                  "topic_out": self.outputs, "restart_blocked": self.fault}
        if self.input_topic:
            result["topic_in"] = [{"topic": self.input_topic, "format": "control/joint"}]
        if result.get("feedback_age_ms") is not None:
            # Age the last measurement even during SDK preparation or a pause.
            result["feedback_age_ms"] += max(0, int((time.monotonic() - self.feedback_at) * 1000))
        if self.control is not None:
            result["control_interface"] = self.control
            result["state_interface"] = {
                "topic": self.topic, "format": "state/joint", "schema": SCHEMA, "kind": "joint_state",
                "dof": 7, "joint_names": self.control["joint_names"], "units": {"angle": "rad"},
                "stamp_source": "driver_receive", "stamp_ms": "unix_ms"}
        return deepcopy(result)

    def _report(self, **fields):
        with self.lock:
            if self.cancelled.is_set():
                fields.pop("state", None)
            self.result.update(fields)

    def _record_error(self, exc):
        message = (str(exc) or type(exc).__name__).replace(self.model_url, "<controller>")
        with self.lock:
            if not self.result.get("reason"):
                self.result["reason"] = message
            elif self.result["reason"] != message:
                self.result["cleanup_error"] = message

    def _new_sink(self):
        self.goal = None
        self.opened_ns = time.monotonic_ns()
        self.sink = ControlSink(
            self.control, lambda values, gripper: None, require_observation=True,
            max_ttl_ms=self.control["rate"]["max_command_ttl_ms"],
            min_stamp_ms=time.time_ns() // 1_000_000, require_live_lease=True,
            future_tolerance_ms=0, hold_on_command_expiry=True)

    def _validate(self, frame):
        if not isinstance(frame, dict) or frame.get("source") != self.source:
            raise ValueError("unexpected control source")
        names = self.control["joint_names"]
        group = self.control["groups"][0]["name"]
        if (frame.get("side", self.side) != self.side or frame.get("arm", group) not in (group, self.side)
                or frame.get("joint_names", names) != names
                or frame.get("frame", self.control["frame"]) != self.control["frame"]
                or frame.get("unit", "rad") != "rad" or frame.get("angle_unit", "rad") != "rad"
                or "gripper" in frame):
            raise ValueError("expected the selected arm in declared joint order (rad), no gripper")
        if "units" in frame and (not isinstance(frame["units"], dict) or frame["units"].get("angle") != "rad"):
            raise ValueError("expected joint positions in radians")
        # ControlSink clamps step size before checking bounds. Reject an illegal
        # destination even when its first clamped step would be inside the range.
        limits = self.control["limits"]
        values = frame.get("values")
        if not isinstance(values, list) or len(values) != 7 or any(
                type(q) not in (int, float) or not lo <= q <= hi
                for q, lo, hi in zip(values, limits["lower"], limits["upper"])):
            raise ValueError("expected seven finite positions inside joint limits")

    def _expired(self):
        # All-zero joint positions are a motion target too.
        return self.goal is not None and time.monotonic_ns() >= self.deadline_ns

    def _receive(self, token, msg):
        arrived = time.monotonic_ns()
        try:
            frame = json.loads(msg.data) if len(msg.data) <= 8192 else None
        except (ValueError, TypeError, RecursionError):
            frame = None
        with self.lock:
            if (token is not self.token or self.cancelled.is_set() or self.sink is None
                    or arrived < self.opened_ns or self._expired()):
                return
            if self.result["state"] == "ready" and self.goal is None and time.monotonic() >= self.ready_until:
                return
            try:
                self._validate(frame)
                if (self.result["state"] == "ready" and self.goal is None and
                        type(frame.get("seq")) is int and frame["seq"] <= self.result["seq"]):
                    raise ValueError("replayed preparation command")
                if self.goal is None and self.result["state"] == "waiting":
                    self.sink.rebase(self._measured(self.joints.feedback_snapshot()))
                outcome = self.sink.submit(frame)
                verdict, reason = outcome.verdict.value, outcome.reason
            except (ValueError, TypeError, KeyError, OverflowError) as exc:
                verdict, reason = "rejected", str(exc)
                outcome = None
            self.result["last_input"] = {"verdict": verdict, "reason": reason}
            if outcome is None or not outcome.applied:
                self.result["discarded"] += 1
                return
            self.goal = outcome.values
            self.deadline_ns = int(outcome.expires_at_ms * 1_000_000)
            self.result.update(accepted=self.result["accepted"] + 1, seq=frame["seq"],
                               target_rad=frame["values"], limited_rad=list(self.goal))

    def _measured(self, sample):
        if sample["state_url"] != self.model_url:
            raise RuntimeError("feedback does not belong to the selected controller")
        actual = measured_joints(sample, self.side)
        limits = self.control["limits"]
        if any(not lo <= q <= hi for lo, q, hi in zip(limits["lower"], actual, limits["upper"])):
            raise ValueError("Helios joint feedback outside model limits")
        return actual

    def _feedback(self):
        sample = self.joints.feedback_snapshot()
        actual = self._measured(sample)
        stamp = sample["received_at_ms"]
        frame = sample["frames_received"]
        if frame != self.last_frame:
            msg = self.msg_type()
            msg.data = json.dumps({
                "schema": SCHEMA, "kind": "joint_state", "joint_names": self.control["joint_names"],
                "dof": 7, "values": actual, "stamp_ms": stamp, "stamp_source": "driver_receive",
            }, allow_nan=False)
            self.state_pub.publish(msg)
            self.last_frame = frame
        with self.lock:
            self.feedback_at = time.monotonic()
            self.result.update(measured_rad=actual, feedback_stamp_ms=stamp, feedback_age_ms=sample["age_ms"])
        return actual

    async def _pump(self, hardware=None):
        """Return True only when a first valid target requests hardware preparation."""
        limits = self.control["limits"]
        last, issued = None, None
        if hardware is not None:
            last = hardware.measured()
            with self.lock:
                self._new_sink()
                self.sink.rebase(last)
                self._report(state="ready")
                self.ready_until = time.monotonic() + READY_TIMEOUT_S
        while not self.cancelled.is_set():
            tick = time.monotonic()
            try:
                actual = self._feedback()
            except ValueError:
                self._report(measured_rad=None, feedback_age_ms=None)
                if self.goal is not None or hardware is not None:
                    raise
                await asyncio.sleep(POLL_S)
                continue
            if hardware is not None:
                hardware.measured()  # Check the encoder stream and lease even while awaiting a target.
            with self.lock:
                if self.cancelled.is_set():
                    return
                self.sink.tick()
                if self._expired() or self.sink.holding:
                    self._report(reason="command or observation expired")
                    return
                target = self.goal
                if target is not None:
                    deadline = self.deadline_ns
                    if not self.dry_run and hardware is None:
                        # The first valid packet admits preparation only. Never play
                        # packets accumulated during an SDK startup or mode change.
                        self.sink = self.goal = None
                        self._report(state="preparing")
                        return True
            if target is None:
                if hardware is not None and tick >= self.ready_until:
                    self._report(reason="waiting for a fresh target after preparation timed out")
                    return
            else:
                if last is None:
                    last = actual
                dt = PERIOD if issued is None else tick - issued
                if dt < PERIOD:
                    await asyncio.sleep(POLL_S)
                    continue
                if dt > self.control["rate"]["watchdog_ms"] / 1000:
                    raise TimeoutError("ServoJ scheduler overrun")
                output = _step(last, target, limits, dt)
                if self.cancelled.is_set() or time.monotonic_ns() >= deadline:
                    self._report(reason="command expired or cancelled before output")
                    return
                if hardware is not None:
                    last = await hardware.send(output, deadline, cancelled=self.cancelled)
                    if last is None:
                        return
                    self._report(state="running", sent=self.result["sent"] + 1, sent_rad=list(last))
                else:
                    last = output
                    self._report(state="running", preview_rad=last)
                issued = time.monotonic()
            # Measure the next interval from the SDK acknowledgement, so a
            # slow mode change cannot cause two back-to-back publishes.
            await asyncio.sleep(POLL_S)

    async def _follow(self):
        if not await self._pump() or self.cancelled.is_set():
            return
        if not self.motion_gate.acquire(blocking=False):
            raise RuntimeError("Helios teaching or another servo session is active")
        reserved = False
        try:
            self.controller.reserve_servo()
            reserved = True
            async with servo_session(self.model_url, self.side, self.control["limits"], self._report,
                                     cancelled=self.cancelled) as session:
                try:
                    if not self.cancelled.is_set():
                        await self._pump(session)
                except Exception as exc:
                    self._record_error(exc)
                    raise
                finally:
                    with self.lock:
                        self.sink = self.goal = None
                        self.result["state"] = "stopping"
        finally:
            # Keep both local reservations on uncertain shutdown. A new session
            # must never race an arm whose physical stop cannot be established.
            self.fault = (self.result["lease_owned"] is not False or any(
                self.result[key] is False for key in ("stop_confirmed", "mode_exit_confirmed", "release_confirmed")))
            if not self.fault:
                if reserved:
                    self.controller.release_servo()
                self.motion_gate.release()

    def _work(self):
        state = "error"
        try:
            asyncio.run(self._follow())
            state = "paused"
        except Exception as exc:
            self._record_error(exc)
        finally:
            with self.lock:
                self.cancelled.set()
                self.sink = self.goal = self.worker = None
                if self.disconnect:
                    self._unsubscribe()
                    if state == "paused":
                        state = "idle"
                self.result["state"] = "error" if self.fault else state

    def _launch(self):
        self.cancelled = threading.Event()
        self.disconnect = False
        self.last_frame = None
        self.result = {"state": "waiting", "accepted": 0, "discarded": 0, "sent": 0,
                       "preview_rad": None, "sent_rad": None, "measured_rad": None,
                       "lease_owned": False, "stop_confirmed": None,
                       "mode_exit_confirmed": None, "release_confirmed": None}
        self._new_sink()
        self.worker = threading.Thread(target=self._work, daemon=True, name="helios-arm-servo")
        try:
            self.worker.start()
        except RuntimeError:
            self.worker = self.sink = None
            self.cancelled.set()
            self.result["state"] = "error"
            raise

    def _subscribe(self, args):
        topic = args.get("input_topic")
        if (not isinstance(topic, str) or not topic.startswith("/") or topic in (self.topic, self.urdf_topic)
                or args.get("input_topics", [topic]) != [topic]):
            raise ValueError("connect exactly one absolute control/joint topic")
        if self.subscription is not None:
            if self.input_topic != topic:
                raise RuntimeError("stop arm_servo before changing the input")
            if self.result["state"] in ("paused", "stopping", "error"):
                raise RuntimeError("resume a paused stream or stop before starting again")
            return
        if self.needs_info:
            raise RuntimeError("configuration changed, query arm_servo info again before starting")
        if not self.dry_run:
            if not self.enabled or not self.controller.native:
                raise RuntimeError("ServoJ hardware output is disabled")
            if self.controller.motion_artifacts():
                raise RuntimeError("iNex motion dependencies are unavailable")
            if self.control is None:
                raise RuntimeError("query arm_servo info before starting hardware output")
        if self.control is None:
            self._prepare_model()
        if not self.dry_run and self.controller.url != self.model_url:
            raise RuntimeError("controller and joint feedback endpoints differ")
        self.joints.pin_state_url(self.model_url, client=self.model_client)
        try:
            token = self.token = object()
            self.subscription = self.node.create_subscription(
                self.msg_type, topic, lambda msg: self._receive(token, msg), self.stream_qos)
            self.input_topic = topic
            self._launch()
        except BaseException:
            self._unsubscribe()
            raise

    def _unsubscribe(self):
        self.token = None
        if self.subscription is not None:
            self.node.destroy_subscription(self.subscription)
        self.subscription = self.input_topic = None
        self.joints.unpin_state_url()

    def _request_stop(self, disconnect):
        self.disconnect |= disconnect
        self.cancelled.set()
        if self.worker is not None:
            self.result["state"] = "stopping"
        elif disconnect and self.subscription is not None:
            self._unsubscribe()
            if not self.fault:
                self.result["state"] = "idle"

    def dispatch(self, action, args):
        with self.lock:
            if action in ("info", self.PREFIX):
                if self.subscription is None and not self.shutdown and not self.fault:
                    self._prepare_model()
            elif action in ("stop", "pause"):
                self._request_stop(action == "stop")
            elif self.shutdown or self.fault:
                raise RuntimeError("arm_servo shutdown or unconfirmed hardware stop")
            elif action == "config":
                self._configure(args)
                return {"state": "configured", "side": self.side, "dry_run": self.dry_run, "source": self.source}
            elif action in ("start", "resume"):
                if any(args.get(key, getattr(self, key)) != getattr(self, key)
                       for key in ("side", "dry_run", "source")):
                    raise ValueError("configure arm_servo before negotiating the control interface")
                if action == "start":
                    self._subscribe(args)
                elif self.subscription is None or self.result["state"] != "paused":
                    raise RuntimeError("resume requires a paused arm_servo subscription")
                elif args.get("input_topic", self.input_topic) != self.input_topic:
                    raise RuntimeError("stop arm_servo before changing the input")
                else:
                    self._launch()
            else:
                raise ValueError("unsupported arm_servo action")
            return self._info()

    def begin_shutdown(self):
        with self.lock:
            self.shutdown = True
            self._request_stop(True)

    def stop(self):
        self.begin_shutdown()
        with self.lock:
            worker = self.worker
        if worker is not None:
            worker.join(timeout=50)
            if worker.is_alive():
                raise RuntimeError("ServoJ shutdown is still unconfirmed")
        with self.lock:
            if self.node is not None:
                self.ros2.executor_core.remove_node(self.node)
                self.node.destroy_node()
                self.node = None
            if self.fault:
                raise RuntimeError("ServoJ stop, mode exit or release not confirmed")
