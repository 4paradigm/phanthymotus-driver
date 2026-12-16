"""Single-arm Motus TCP stream backed by the installed iNex ServoL SDK."""

import asyncio
from copy import deepcopy
import json
import math
import os
import threading
import time

from common.control import ControlSink, rotation
from common.vendor_runtime import action_schema, tool

from .feedback import validate_url
from .inex_sdk_rpc import SERVO_PERIOD_S
from .joint_controller import (
    ESTOP, JOINT, LEASE_HEARTBEAT_S, PARTS, PLAN, SYSTEM, InexSession,
    NativeWorkerUnavailable, missing_native_artifacts,
)
from .joint_move import STATIONARY_SPEED_DEG_S, finite


CARTESIAN = "cartesian/state"
SERVO_L_MODE = 5
JOINT_POSITION = 1
CARTESIAN_POSITION = 3
FEEDBACK_TIMEOUT_S = 0.25
MODE_CONFIRM_TIMEOUT_S = 1.5
COMMAND_TIMEOUT_MS = 250
MAX_OBS_AGE_MS = 500
STANDSTILL_TIMEOUT_S = 4.0
# One absolute deadline, including lease release and native process teardown.
DRIVER_STOP_TIMEOUT_S = 24.0
CLOSE_RESERVE_S = 5.0
STOP_CLEANUP_TIMEOUT_S = 40.0  # Ordinary canvas stop, outside driver shutdown.
POSE_NAMES = ("x", "y", "z", "qx", "qy", "qz", "qw")
# Bound the first deployment to a small neighbourhood of its measured start.
MAX_TRAVEL_M = 0.05
MAX_ROTATION_RAD = math.radians(15)
MAX_TRACKING_ERROR_M = 0.02
MAX_TRACKING_ERROR_RAD = math.radians(10)
MAX_TIP_SPEED_M_S = 0.02
MAX_TIP_SPEED_RAD_S = 0.15


def descriptor(side):
    hz = 1 / SERVO_PERIOD_S
    linear_step = MAX_TIP_SPEED_M_S * SERVO_PERIOD_S / math.sqrt(3)
    angular_step = MAX_TIP_SPEED_RAD_S * SERVO_PERIOD_S
    return {
        "control_interface": "motus.control/1", "mode": "eef_pose", "dof": 7,
        "joint_names": [f"{side}_tcp_{axis}" for axis in POSE_NAMES],
        "frame": "world", "end_effector": {side: f"{side}_tcp"},
        "units": {"length": "m", "rotation": "quat_xyzw", "time": "s"},
        "limits": {
            "lower": [-2.0] * 3 + [-1.0] * 4,
            "upper": [2.0] * 3 + [1.0] * 4,
            "max_delta_per_step": [linear_step] * 3 + [angular_step] * 4,
        },
        "groups": [{"name": f"arm_{side}", "offset": 0, "count": 7,
                    "resource": "arm", "mode": "eef_pose", "unit": "m+quat"}],
        "rate": {"max_hz": hz, "expected_hz": hz, "watchdog_ms": COMMAND_TIMEOUT_MS,
                 "max_obs_age_ms": MAX_OBS_AGE_MS, "max_command_ttl_ms": COMMAND_TIMEOUT_MS},
        "force_torque": None,
    }


def state_interface(control, side, topic):
    """Describe both vectors in a state/joint sample; only eef mirrors the command."""
    joints = [f"{side}_joint_{i}" for i in range(1, 8)]
    return {
        "topic": topic, "format": "state/joint", "schema": control["control_interface"],
        "kind": "joint_state", "stamp_ms": "unix_ms", "stamp_source": "driver_receive",
        "fields": {
            "values": {"mode": "joint_position", "dof": len(joints), "joint_names": joints,
                       "units": {"angle": "rad"}},
            "eef": {key: control[key] for key in ("mode", "dof", "joint_names", "units", "frame")},
        },
    }


def read_pose(data, group):
    arm = data.get(group)
    if not isinstance(arm, dict):
        raise RuntimeError("missing iNex TCP feedback for selected arm")
    pose = tuple(arm.get(axis) for axis in POSE_NAMES)
    if not all(map(finite, pose)) or not rotation.is_unit(pose[3:]):
        raise RuntimeError("invalid iNex TCP feedback")
    # The HMI WebSocket sends TCP translation in millimetres.
    return tuple(v / 1000 for v in pose[:3]) + rotation.normalize(pose[3:])


PLANNER_GROUPS = ("body", "head", "left_arm", "right_arm")
# iNex robot_wire.py RobotMode and RobotSystemStatus.powered_mask are independent.
HEAD_POWER_BIT = 1 << 3


def planner_snapshot(plan):
    """Keep missing groups distinct from missing fields in read-only diagnostics."""
    snapshot = {}
    for group in PLANNER_GROUPS:
        entry = plan.get(group)
        if group not in plan:
            snapshot[group] = "missing group"
        elif not isinstance(entry, dict):
            snapshot[group] = "invalid group"
        else:
            snapshot[group] = entry.get("planner_state", "missing planner_state")
    return snapshot


class HeadFeedback:
    """Track distinct joint samples for controllers without a separate head planner."""

    def __init__(self):
        self.seen_planner = False
        self.last = None
        self.anchor = None
        self.count = 0
        self.reason = "waiting for head joint feedback"
        self.source = "joint/state"

    def observe(self, messages):
        plan = messages[PLAN][1]
        if "head" in plan:
            self.source = "planner"
            self.seen_planner = True
            self.reason = None
            return
        self.source = "joint/state"
        if self.seen_planner:
            self.reason = "head planner disappeared"
            return
        if any(isinstance(value, dict) and "planner_state" in value
               for key, value in plan.items() if key not in PLANNER_GROUPS):
            self.reason = "unrecognized planner group"
            self.count = 0
            return
        system = messages[SYSTEM][1]
        powered = system.get("powered_mask")
        if type(powered) is int and 0 <= powered <= 0x0F and not powered & HEAD_POWER_BIT:
            # WholeBody also accepts a single arm part. RobotMode selects the
            # allowed targets; powered_mask indicates whether the head is on.
            self.source = "head_unpowered"
            self.count = 0
            self.last = self.anchor = self.reason = None
            return
        stamp, joints = messages[JOINT]
        if stamp == self.last:
            return
        if self.last is not None and not 0 < stamp - self.last <= FEEDBACK_TIMEOUT_S:
            self.count = 0
        self.last = stamp
        axes = []
        for name in ("pos", "vel"):
            groups = joints.get(name)
            values = groups.get("head") if isinstance(groups, dict) else None
            if (not isinstance(values, list) or len(values) != 2
                    or not all(type(v) in (int, float) and math.isfinite(v) for v in values)):
                self.reason = f"missing or invalid joint/state {name}.head"
                self.count = 0
                return
            axes.append(values)
        position, velocity = axes
        limit = math.radians(STATIONARY_SPEED_DEG_S)
        if max(map(abs, velocity)) > limit:
            self.reason = "head velocity exceeds stationary limit"
            self.count = 0
            return
        if not self.count:
            self.anchor = tuple(position)
        if max(abs(a - b) for a, b in zip(position, self.anchor)) > limit * FEEDBACK_TIMEOUT_S:
            self.reason = "head position changed"
            self.count = 0
            return
        self.count += 1
        self.reason = None if self.count >= 3 else "waiting for three stationary head samples"

    def require_stationary(self, now):
        if self.seen_planner or self.reason:
            raise RuntimeError(self.reason or "head planner disappeared")
        if self.last is None or not 0 <= now - self.last <= FEEDBACK_TIMEOUT_S:
            raise RuntimeError("head joint feedback is stale")


class ServoSession(InexSession):
    topics = (*InexSession.topics, CARTESIAN)
    lease_name = "Motus Helios Servo EEF"

    def __init__(self, side):
        super().__init__(side)
        self.side = side
        self.restore_profile = None
        self.native_transport_lost = False
        self.head_feedback = HeadFeedback()

    async def exchange_native(self, action, args):
        try:
            return await super().exchange_native(action, args)
        except (NativeWorkerUnavailable, OSError, asyncio.TimeoutError, asyncio.CancelledError):
            # A late reply on this channel cannot be matched to another request.
            self.native_transport_lost = True
            raise

    async def read(self):
        async with self.lock:
            try:
                # Drain a burst without starving heartbeat or the command loop.
                deadline = time.monotonic() + SERVO_PERIOD_S / 2
                for _ in range(32):
                    await self.receive(deadline)
            except (asyncio.TimeoutError, TimeoutError):
                pass
        if any(topic not in self.messages for topic in self.topics):
            return None
        if any(time.monotonic() - self.messages[topic][0] > FEEDBACK_TIMEOUT_S for topic in self.topics):
            raise RuntimeError("iNex ServoL feedback is stale")
        self.head_feedback.observe(self.messages)
        system = self.messages[SYSTEM][1]
        if system.get(f"cart_ref_frame_{self.side}") != 0:
            raise RuntimeError("select the whole-body base Cartesian frame in iNex")
        return read_pose(self.messages[CARTESIAN][1], self.group)

    def check(self, *, streaming):
        system, plan, estop = (self.messages[topic][1] for topic in (SYSTEM, PLAN, ESTOP))
        powered = system.get("powered_mask")
        if (estop.get("estop_active") != 0 or type(powered) is not int
                or not powered & (1 << (self.part - 1))
                or system.get("state") not in ((1, 2) if streaming else (1,))):
            raise RuntimeError("iNex e-stop, power or readiness prevents ServoL")
        if system.get(f"cart_ref_frame_{self.side}") != 0:
            raise RuntimeError("select the whole-body base Cartesian frame in iNex")
        mode = system.get("robot_mode")
        if type(mode) is not int or mode not in (self.part - 1, 2, 3):
            raise RuntimeError("selected arm is outside the active iNex robot mode")
        if powered < 0 or powered > 0x0F:
            raise RuntimeError("invalid iNex powered_mask")
        phase = "streaming" if streaming else "preflight"
        self.head_feedback.observe(self.messages)
        for group, planner in planner_snapshot(plan).items():
            if group == "head" and group not in plan:
                if self.head_feedback.source != "head_unpowered":
                    self.head_feedback.require_stationary(time.monotonic())
                continue
            if type(planner) is not int:
                raise RuntimeError(f"iNex {phase}: {group} invalid planner_state={planner!r}")
            state = plan[group]
            if group == self.group and streaming:
                if (state.get("plan_mode") != SERVO_L_MODE or state.get("last_fault") != 0
                        or state.get("planner_state") not in (0, 1, 3)):
                    raise RuntimeError("iNex ServoL planner is inactive, braking or faulted")
            elif planner not in (0, 3):
                raise RuntimeError(f"iNex {phase}: {group} planner_state={planner}, expected 0 or 3")
        if streaming:
            return
        profile = system.get("profile")
        if type(profile) is not int or profile not in (JOINT_POSITION, CARTESIAN_POSITION):
            raise RuntimeError(f"select joint or Cartesian position mode in iNex (profile={profile!r})")
        active = plan.get("global_active")
        if type(active) is not int or active != 0:
            raise RuntimeError(f"iNex planner is not idle (global_active={active!r})")
        selected = plan[self.group]
        if selected.get("plan_mode") == SERVO_L_MODE and (
            profile != CARTESIAN_POSITION or system.get("activity") != 0
            or selected["planner_state"] != 0 or selected.get("last_fault") != 0
            or selected.get("waypoint_total") != 0
        ):
            raise RuntimeError(f"iNex {self.group} has a ServoL plan that is not confirmed idle "
                               f"(activity={system.get('activity')!r}, planner_state={selected['planner_state']}, "
                               f"last_fault={selected.get('last_fault')!r}, "
                               f"waypoint_total={selected.get('waypoint_total')!r})")

    async def confirm_plan_mode(self, mode, profile):
        # An SDK acknowledgement does not drain HMI messages already queued
        # on the WebSocket. Allow the reported mode and profile time to converge.
        deadline = time.monotonic() + MODE_CONFIRM_TIMEOUT_S
        observed_mode = observed_profile = None
        matches = 0
        while (now := time.monotonic()) < deadline:
            self.require_lease()
            if now - self.lease_renewed_at >= LEASE_HEARTBEAT_S:
                await asyncio.wait_for(self.renew_lease(), timeout=deadline - now)
            try:
                await self.sample(deadline=deadline)
            except (asyncio.TimeoutError, TimeoutError):
                break
            observed_mode = self.messages[PLAN][1][self.group].get("plan_mode")
            observed_profile = self.messages[SYSTEM][1].get("profile")
            if (observed_mode, observed_profile) == (mode, profile):
                matches += 1
                if matches == 2:
                    return
            else:
                matches = 0
        raise TimeoutError(f"iNex {self.group} did not confirm plan_mode={mode}, profile={profile} "
                           f"(last plan_mode={observed_mode!r}, profile={observed_profile!r})")

    async def enter(self, cancelled):
        async with self.lock:
            await self.ready_feedback()
            await self.renew_lease()
            self.check(streaming=False)
            if cancelled.is_set():
                return
            profile = self.messages[SYSTEM][1]["profile"]
            if self.messages[PLAN][1][self.group]["plan_mode"] == SERVO_L_MODE:
                # A previous owner can leave an idle ServoL planner behind.
                # Reset the selected partition under the lease before arming a new stream.
                await self.exchange_native("servo_l_idle", ())
                await self.confirm_plan_mode(0, profile)
                self.check(streaming=False)
                if cancelled.is_set():
                    return
            # A write whose reply is lost can still switch the profile or arm ServoL.
            # Publish the cleanup marker only after the last read-only preflight.
            self.restore_profile = profile
            if profile == JOINT_POSITION:
                await self.rpc("robot/set_motion_profile", {"part": self.part, "profile": CARTESIAN_POSITION})
                if cancelled.is_set():
                    return
            await self.exchange_native("servo_l_mode", ())
            await self.confirm_plan_mode(SERVO_L_MODE, CARTESIAN_POSITION)
            self.check(streaming=True)

    async def send(self, pose, deadline, cancelled):
        self.require_lease()
        lease_deadline = self.lease_renewed_at + LEASE_HEARTBEAT_S + FEEDBACK_TIMEOUT_S
        deadline = min(lease_deadline, deadline, time.monotonic() + 2 * SERVO_PERIOD_S)
        if cancelled.is_set():
            return False
        remaining = deadline - time.monotonic()
        if remaining <= 0:
            raise TimeoutError("ServoL target or control lease expired")
        await asyncio.wait_for(self.exchange_native("servo_l_target", (pose, deadline)), remaining)
        return True

    @staticmethod
    def _at_standstill(sample):
        return (sample.state in ("idle", "fault")
                and max(map(abs, sample.velocities_deg_s)) <= STATIONARY_SPEED_DEG_S)

    async def _exit_servo_mode(self, url):
        if not self.native_transport_lost:
            await self.renew_lease()
            try:
                await self.exchange_native("servo_l_idle", ())
                return
            except (NativeWorkerUnavailable, OSError, asyncio.TimeoutError):
                pass
        # Reap the old worker before opening a clean reply channel for the idle write.
        await self.close_native()
        await self.renew_lease()
        await self.open_native(url, self.side)
        self.native_transport_lost = False
        await self.renew_lease()
        if not self._at_standstill(await self.sample()):
            raise RuntimeError("iNex was not at standstill after reconnecting the SDK worker")
        if time.monotonic() - self.lease_renewed_at >= LEASE_HEARTBEAT_S:
            await self.renew_lease()
        mode = self.messages[PLAN][1][self.group].get("plan_mode")
        if mode == SERVO_L_MODE:
            await self.exchange_native("servo_l_idle", ())
        elif mode != 0:
            raise RuntimeError(f"iNex planner changed to plan_mode={mode!r} during stop")

    async def stop_stream(self, url):
        # Use the HMI connection so a stalled SDK worker cannot block the stop.
        async with self.lock:
            await self.renew_lease()
            self.halt_requested_at = time.monotonic()
            await self.rpc("robot/halt", {"part": self.part, "brake_level": 0}, allow_halt_state=True)
            deadline = time.monotonic() + STANDSTILL_TIMEOUT_S
            stable = 0
            while stable < 3:
                sample = await self.sample(deadline=deadline)
                stable = stable + 1 if self._at_standstill(sample) else 0
                now = time.monotonic()
                if now >= deadline:
                    raise TimeoutError("ServoL halt did not reach standstill")
                if stable < 3 and now - self.lease_renewed_at >= LEASE_HEARTBEAT_S:
                    await asyncio.wait_for(self.renew_lease(), deadline - now)
            self.standstill_at = time.monotonic()
            await self.renew_lease()
            await self.rpc("robot/set_motion_profile", {"part": self.part, "profile": self.restore_profile})
            await self.sample()
            if self.messages[PLAN][1].get(self.group, {}).get("plan_mode") == SERVO_L_MODE:
                # Reapplying the same Cartesian profile can leave the plan mode unchanged.
                # Standstill is already confirmed before explicitly selecting idle.
                await self._exit_servo_mode(url)
            await self.confirm_plan_mode(0, self.restore_profile)


class HeliosServoEef:
    PREFIX = "servo_eef"

    def __init__(self, config, namespace, ros2, motion_gate, *, session_factory=ServoSession):
        self.url = validate_url(os.environ.get("HELIOS_STATE_URL", config["state_url"]))
        self.enabled = os.environ.get("HELIOS_SERVO_EEF_ENABLED") == "1"
        self.ros2 = ros2
        self.topic = f"/{namespace}/servo_eef/state"
        self.outputs = [{"topic": self.topic, "format": "state/joint",
                         "desc": "values: joint angles (rad); eef: measured TCP in command order (m, xyzw)"}]
        self._interfaces = {}
        for side in PARTS:
            control = descriptor(side)
            self._interfaces[side] = control, state_interface(control, side, self.topic)
        self.motion_gate = motion_gate
        self.session_factory = session_factory
        self.side = "left"
        self.node = self.publisher = self.thread = None
        self.input_topic = None
        self.lifecycle = threading.Lock()
        self.lock = threading.Lock()
        self.cancelled = threading.Event()
        self.shutting_down = False
        self.shutdown_deadline = math.inf
        self.last_rx = None
        self.stream_ready_at = None
        self.timing = {}
        self.last_session = None
        self.disconnect_requested = False
        self.pending = None
        self.result = {"state": "idle"}

    def start(self):
        pass  # The canvas supplies the input topic.

    def get_tool(self):
        schema = action_schema({
            "start": ([], "Connect to the upstream TCP stream"),
            "stop": ([], "Stop following and disconnect the input"),
            "info": ([], "Read selected arm, actual TCP and stream status"),
            "read_timing": ([], "查看验收数据：只读当前统计和最近有收包的已结束会话"),
            "pause": ([], "Request a stop while keeping the input connected. Read info to confirm standstill."),
            "resume": ([], "Accept new TCP commands after a pause"),
        }, {"side": {"type": "string", "enum": list(PARTS)},
            "input_topic": {"type": "string"}})
        for action in ("start", "stop", "info"):
            schema["x-action-params"].pop(action)
        schema.update({
            "x-resource": "arm", "x-is-dangerous": True,
            "x-hooks": {"on_interrupt_motion": {"action": "pause"},
                        "on_interrupt_all": {"action": "pause"}},
        })
        definition = tool(self.PREFIX, "actuator", "Track absolute TCP targets for one Helios arm.",
                          schema, topic_in=[{"format": "control/eef", "desc": "Motus TCP targets"}],
                          topic_out=deepcopy(self.outputs))
        definition["configSchema"] = {"type": "object", "properties": {
            "side": {"type": "string", "enum": list(PARTS), "default": "left", "title": "Arm"}}}
        return definition

    def info(self):
        with self.lock:
            control, state = self._interfaces[self.side]
            return {**self.result, "enabled": self.enabled, "side": self.side, "timing": dict(self.timing),
                    "input_topic": self.input_topic, "topic_out": deepcopy(self.outputs),
                    "control_interface": deepcopy(control), "state_interface": deepcopy(state),
                    "safety_envelope": {
                        "relative_to_session_start": {
                            "max_translation_m": MAX_TRAVEL_M, "max_rotation_rad": MAX_ROTATION_RAD,
                        },
                        "tracking_error_relative_to_latest_target": {
                            "max_translation_m": MAX_TRACKING_ERROR_M,
                            "max_rotation_rad": MAX_TRACKING_ERROR_RAD,
                        },
                    }}

    def _report(self, **fields):
        with self.lock:
            if self.result["state"] == "stopping" and fields.get("state") in ("waiting", "preparing", "running"):
                fields.pop("state")
            self.result.update(fields)

    def _take(self):
        with self.lock:
            packet, self.pending = self.pending, None
        return packet

    def _receive(self, message):
        received = time.monotonic()
        wall_ms = int(time.time() * 1000)
        if len(message.data) > 8192:
            return
        try:
            packet = json.loads(message.data)
        except (ValueError, RecursionError):
            return
        if isinstance(packet, dict):
            with self.lock:
                if not self.cancelled.is_set():
                    self.pending = packet
                    for field, key in (("stamp_ms", "command_age_ms"), ("obs_stamp_ms", "observation_age_ms")):
                        stamp = packet.get(field)
                        if type(stamp) in (int, float) and 0 < stamp < 2**53:
                            age = wall_ms - stamp
                            self.timing[key] = age
                            self.timing["max_" + key] = max(age, self.timing.get("max_" + key, age))
                    if self.last_rx is not None:
                        gap = (received - self.last_rx) * 1000
                        self.timing["max_interval_ms"] = max(gap, self.timing.get("max_interval_ms", 0))
                    if self.stream_ready_at is not None and received >= self.stream_ready_at:
                        count = self.timing.get("stream_received", 0)
                        if count == 0:
                            self.timing["first_stream_wait_ms"] = (received - self.stream_ready_at) * 1000
                        elif self.last_rx is not None:
                            self.timing["max_stream_interval_ms"] = max(
                                gap, self.timing.get("max_stream_interval_ms", 0))
                        self.timing["stream_received"] = count + 1
                    self.last_rx = received
                    self.timing["received"] = self.timing.get("received", 0) + 1

    def _stream_ready(self, started, pose, stamp):
        with self.lock:
            if self.cancelled.is_set() or self.result["state"] == "stopping":
                return
            self.stream_ready_at = time.monotonic()
            self.timing["prepare_duration_ms"] = (self.stream_ready_at - started) * 1000
            self.result.update(state="waiting", actual_tcp=pose, actual_tcp_stamp_ms=stamp)

    def _launch(self):
        with self.lock:
            if self.shutting_down:
                raise RuntimeError("servo_eef driver is shutting down")
            self.pending = None
            self.last_rx = None
            self.stream_ready_at = None
            self.timing = {}
            self.cancelled.clear()
            self.result = {"state": "waiting", "stop_confirmed": None}
        thread = threading.Thread(target=self._work, daemon=True, name=self.PREFIX)
        try:
            thread.start()
        except RuntimeError:
            self.cancelled.set()
            self._report(state="error", reason="could not start the ServoL session thread")
            raise
        self.thread = thread

    def _connect(self, topic):
        from rclpy.node import Node
        from rclpy.qos import qos_profile_sensor_data
        from std_msgs.msg import String

        node = Node("helios_servo_eef", context=self.ros2.ctx_core)
        try:
            node.create_subscription(String, topic, self._receive, qos_profile_sensor_data)
            self.publisher = node.create_publisher(String, self.topic, 10)
            self.ros2.executor_core.add_node(node)
        except BaseException:
            node.destroy_node()
            raise
        self.node = node
        self.input_topic = topic

    def _request_stop(self, *, disconnect):
        self.cancelled.set()
        with self.lock:
            if (self.thread is not None and self.thread.is_alive()
                    and self.result["state"] in ("waiting", "preparing", "running", "stopping")):
                self.disconnect_requested |= disconnect
                self.result["state"] = "stopping"
                return {"state": "stopping", "stop_confirmed": self.result.get("stop_confirmed")}
            if disconnect:
                self._disconnect_input()
                if self.result["state"] != "error":
                    self.result["state"] = "idle"
            return {key: self.result.get(key) for key in ("state", "stop_confirmed", "reason")}

    def _disconnect_input(self):
        if self.node is not None:
            self.ros2.executor_core.remove_node(self.node)
            self.node.destroy_node()
        self.node = self.publisher = self.input_topic = None

    def begin_shutdown(self):
        with self.lock:
            self.shutting_down = True
            self.shutdown_deadline = min(self.shutdown_deadline, time.monotonic() + DRIVER_STOP_TIMEOUT_S)
            self.cancelled.set()
            return self.shutdown_deadline

    def stop(self):
        deadline = self.begin_shutdown()
        if not self.lifecycle.acquire(timeout=max(0, deadline - time.monotonic())):
            self._report(stop_confirmed=False, reason="ServoL lifecycle shutdown timed out")
            raise RuntimeError("ServoL shutdown timed out waiting for a lifecycle action")
        try:
            self._request_stop(disconnect=True)
            worker = self.thread
        finally:
            self.lifecycle.release()
        if worker is not None:
            worker.join(timeout=max(0, deadline - time.monotonic()))
            if worker.is_alive():
                reason = "ServoL stop is still unconfirmed"
                self._report(stop_confirmed=False, reason=reason)
                raise RuntimeError(reason)
        result = self._request_stop(disconnect=True)
        if result["state"] in ("stopping", "error") or result["stop_confirmed"] is False:
            raise RuntimeError(result["reason"] or "ServoL shutdown could not confirm stop")
        return result

    def dispatch(self, action, args):
        if action == "read_timing":
            with self.lock:
                return {"state": self.result["state"], "side": self.side,
                        "stop_confirmed": self.result.get("stop_confirmed"),
                        "timing": dict(self.timing), "last_session": deepcopy(self.last_session)}
        if action in ("info", self.PREFIX):
            return self.info()
        with self.lifecycle:
            if self.shutting_down and action in ("start", "resume"):
                return {"state": "unavailable", "reason": "servo_eef driver is shutting down"}
            if action in ("stop", "pause"):
                return self._request_stop(disconnect=action == "stop")
            if action == "config":
                side = args.get("side", self.side)
                if not isinstance(side, str) or side not in PARTS:
                    raise ValueError(f"invalid servo_eef side {side!r}; expected 'left' or 'right'")
                # Canvas may replay the current configuration before a lifecycle action.
                if self.node is not None and side != self.side:
                    raise ValueError(f"stop servo_eef before switching from {self.side} to {side}")
                self.side = side
                return {"state": "configured", "side": side}
            if action == "resume":
                if self.node is None:
                    raise RuntimeError("connect an upstream TCP topic and start servo_eef first")
                if self.thread is None or not self.thread.is_alive():
                    self._launch()
                return self.info()
            if action != "start":
                return None
            if not self.enabled:
                return {"state": "unavailable", "reason": "HELIOS_SERVO_EEF_ENABLED is off"}
            missing = missing_native_artifacts()
            if missing:
                return {"state": "unavailable", "reason": ", ".join(missing)}
            topic = args.get("input_topic")
            side = args.get("side", self.side)
            if not isinstance(topic, str) or not topic.startswith("/") or topic == self.topic:
                raise ValueError("servo_eef needs one upstream control/eef topic")
            if side not in PARTS:
                raise ValueError("select left or right")
            if self.node is not None:
                if (side, topic) != (self.side, self.input_topic):
                    raise RuntimeError("stop servo_eef before changing its arm or input")
            else:
                self.side = side
                self._connect(topic)
                try:
                    self._launch()
                except BaseException:
                    self.thread = None
                    self._request_stop(disconnect=True)
                    raise
            info = self.info()
            if info["state"] == "stopping":
                return {"state": "unavailable", "reason": "servo_eef stop is still in progress"}
            return {**info, "state": "ready", "stream_state": info["state"]}

    def _publish(self, session, pose):
        from std_msgs.msg import String

        _, state = self._interfaces[self.side]
        joints = state["fields"]["values"]
        tcp = state["fields"]["eef"]
        joint = session.messages[JOINT][1].get("pos", {}).get(session.group)
        if not isinstance(joint, list) or len(joint) != joints["dof"] or not all(map(finite, joint)):
            raise RuntimeError("invalid ServoL joint feedback")
        if (not isinstance(pose, (list, tuple)) or len(pose) != tcp["dof"]
                or not all(map(finite, pose)) or not rotation.is_unit(pose[3:])):
            raise RuntimeError("invalid ServoL TCP feedback")
        # Preserve the receive timestamp even when a frame is published twice.
        received = min(session.messages[t][0] for t in (JOINT, CARTESIAN))
        if PLAN in session.messages:
            plan_time, plan = session.messages[PLAN]
            head = session.head_feedback
            system = session.messages.get(SYSTEM, (None, {}))[1]
            self._report(planner_states=planner_snapshot(plan), global_active=plan.get("global_active"),
                         robot_mode=system.get("robot_mode"), powered_mask=system.get("powered_mask"),
                         head_check=head.source, head_reason=head.reason,
                         planner_stamp_ms=int((time.time() - (time.monotonic() - plan_time)) * 1000))
        stamp_ms = int((time.time() - (time.monotonic() - received)) * 1000)
        self.publisher.publish(String(data=json.dumps({
            "schema": state["schema"], "kind": state["kind"], "dof": joints["dof"],
            "joint_names": joints["joint_names"], "mode": joints["mode"], "units": joints["units"],
            "values": joint, "eef": pose, "stamp_ms": stamp_ms, "frame": tcp["frame"],
        }, allow_nan=False)))
        return stamp_ms

    def _work(self):
        try:
            reason = asyncio.run(self._run())
            outcome = {"state": "paused", "reason": reason}
        except Exception as exc:
            outcome = {"state": "error", "reason": str(exc) or type(exc).__name__}
        with self.lock:
            if self.disconnect_requested:
                try:
                    self._disconnect_input()
                except Exception as exc:
                    outcome = {"state": "error", "reason": f"ServoL input could not disconnect: {exc}"}
                finally:
                    self.disconnect_requested = False
                if outcome["state"] == "paused":
                    outcome["state"] = "idle"
            self.result.update(outcome)
            if self.timing.get("received"):
                self.last_session = {**outcome, "side": self.side, "ended_ms": int(time.time() * 1000),
                                     "stop_confirmed": self.result.get("stop_confirmed"),
                                     "timing": dict(self.timing)}

    async def _cleanup_step(self, operation, deadline, reserve=0):
        # A driver shutdown may start partway through a canvas stop. Recheck
        # its absolute deadline rather than starting another full wait.
        task = asyncio.create_task(operation)
        try:
            while not task.done():
                remaining = min(deadline, self.shutdown_deadline - reserve) - time.monotonic()
                if remaining <= 0:
                    raise asyncio.TimeoutError
                await asyncio.wait({task}, timeout=min(remaining, 0.1))
            return task.result()
        finally:
            if not task.done():
                task.cancel()
                await asyncio.gather(task, return_exceptions=True)

    async def _run(self):
        session = self.session_factory(self.side)
        acquired = entered = False
        anchor = None
        next_send = next_feedback = 0.0
        deadline = math.inf
        last_pose = None
        last_sent = None
        reason = "paused"
        sink = None

        def new_sink(pose):
            control, _ = self._interfaces[self.side]
            candidate = ControlSink(control, lambda *_: None,
                                    require_observation=True,
                                    hold_on_command_expiry=True,
                                    min_stamp_ms=int(time.time() * 1000),
                                    future_tolerance_ms=20, require_live_lease=True)
            candidate.rebase(pose)
            return candidate

        try:
            self._report(watchdog_reason=None)
            await session.connect_feedback(self.url)
            feedback_deadline = time.monotonic() + 2
            while not self.cancelled.is_set():
                pose = await session.read()
                now = time.monotonic()
                if pose is None:
                    if now > feedback_deadline:
                        raise TimeoutError("iNex TCP feedback did not become ready")
                    continue
                if now >= next_feedback:
                    stamp = self._publish(session, pose)
                    self._report(actual_tcp=pose, actual_tcp_stamp_ms=stamp)
                    next_feedback = now + 0.1
                if entered:
                    session.check(streaming=True)
                    if (math.dist(anchor[:3], pose[:3]) > MAX_TRAVEL_M
                            or rotation.angle_between(anchor[3:], pose[3:]) > MAX_ROTATION_RAD):
                        raise RuntimeError("actual TCP exceeded the ServoL session envelope")
                    if (last_pose is not None and
                            (math.dist(last_pose[:3], pose[:3]) > MAX_TRACKING_ERROR_M
                             or rotation.angle_between(last_pose[3:], pose[3:]) > MAX_TRACKING_ERROR_RAD)):
                        raise RuntimeError("actual TCP is no longer tracking the ServoL target")
                    # The new sink has no watchdog until its first accepted command.
                    watchdog = sink.tick()
                    if watchdog is not None or now >= deadline:
                        self._report(watchdog_reason=watchdog.reason if watchdog is not None
                                     else "TCP command deadline reached")
                        reason = "TCP command stream expired"
                        break
                if sink is None:
                    sink = new_sink(pose)
                if now < next_send:
                    continue
                packet = self._take()
                if packet is None:
                    continue
                if packet.get("frame", "world") != "world" or packet.get("gripper") is not None:
                    self._report(command_rejection="expected world-frame arm-only TCP pose")
                    continue
                outcome = sink.submit(packet)
                if not outcome.applied:
                    self._report(command_rejection=outcome.reason)
                    continue
                target = packet["values"]
                origin = anchor if entered else pose
                if (math.dist(origin[:3], target[:3]) > MAX_TRAVEL_M
                        or rotation.angle_between(origin[3:], target[3:]) > MAX_ROTATION_RAD):
                    raise RuntimeError("requested TCP exceeds the ServoL session envelope")
                if not entered:
                    session.check(streaming=False)
                    if not self.motion_gate.acquire(blocking=False):
                        raise RuntimeError("a Helios teaching or ServoL session already owns the arm")
                    acquired = True
                    prepare_started = time.monotonic()
                    self._report(state="preparing")
                    await session.acquire_lease()
                    if self.cancelled.is_set():
                        break
                    await session.open_native(self.url, self.side)
                    if self.cancelled.is_set():
                        break
                    await session.enter(self.cancelled)
                    if self.cancelled.is_set():
                        break
                    entered = True
                    pose = await session.read()
                    if pose is None:
                        raise RuntimeError("no TCP feedback after entering ServoL")
                    anchor = pose
                    sink = new_sink(pose)
                    self._take()
                    stamp = self._publish(session, pose)
                    self._stream_ready(prepare_started, pose, stamp)
                    next_feedback = time.monotonic() + 0.1
                    deadline = time.monotonic() + COMMAND_TIMEOUT_MS / 1000
                    continue
                deadline = outcome.expires_at_ms / 1000
                if await session.send(outcome.values, deadline, self.cancelled):
                    sent = time.monotonic()
                    with self.lock:
                        if last_sent is not None:
                            self.timing["max_send_interval_ms"] = max(
                                (sent - last_sent) * 1000, self.timing.get("max_send_interval_ms", 0))
                        self.timing["sdk_sent"] = self.timing.get("sdk_sent", 0) + 1
                    last_sent = sent
                    last_pose = outcome.values
                    self._report(state="running", command_rejection=None)
                    next_send = time.monotonic() + SERVO_PERIOD_S
        finally:
            self.cancelled.set()
            self._report(state="stopping")
            cleanup_end = time.monotonic() + STOP_CLEANUP_TIMEOUT_S
            try:
                if session.restore_profile is not None:
                    try:
                        await self._cleanup_step(session.stop_stream(self.url), cleanup_end, CLOSE_RESERVE_S)
                    except Exception as exc:
                        self._report(stop_confirmed=False)
                        detail = str(exc) or type(exc).__name__
                        if not str(exc) and isinstance(exc, (asyncio.TimeoutError, TimeoutError)):
                            detail = "timed out waiting for stop cleanup"
                        raise RuntimeError(f"ServoL stop unconfirmed, check iNex HMI: {detail}") from exc
                    if time.monotonic() >= min(cleanup_end, self.shutdown_deadline):
                        self._report(stop_confirmed=False)
                        raise TimeoutError("ServoL stop exceeded shutdown deadline")
                    self._report(stop_confirmed=True)
            finally:
                standstill = getattr(session, "standstill_at", None)
                if standstill is not None:
                    with self.lock:
                        self.timing["halt_to_feedback_ms"] = (standstill - session.halt_requested_at) * 1000
                        if last_sent is not None:
                            self.timing["last_send_to_feedback_ms"] = (standstill - last_sent) * 1000
                try:
                    await self._cleanup_step(session.close(), cleanup_end + CLOSE_RESERVE_S)
                except asyncio.TimeoutError as exc:
                    self._report(stop_confirmed=False)
                    raise TimeoutError("ServoL session close timed out") from exc
                finally:
                    if acquired:
                        self.motion_gate.release()
        return reason
