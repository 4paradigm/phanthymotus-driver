"""Head-only position control via the Helios iNex HMI protocol."""

import asyncio
import ipaddress
import logging
import math
import os
import socket
import struct
import sys
import threading
import time
from functools import partial
from urllib.parse import urlsplit
from uuid import uuid4

import aiohttp

from common import logsafe
from common.snapshot_archive import AdmittedAction, CompletionGate
from common.vendor_runtime import action_schema, tool
from .arm_teach import core_tls_context
from .feedback import GROUPS, validate_url
from .inex_sdk_rpc import HEAD_MOTION_PART, InexRpcError, decode_plan_feedback, decode_plan_motion_reply
from .inex_session import InexSocketSession
from .joint_controller import (ESTOP, INEX_MACHINE_ID_FILE, INEX_SDK_DIR, JOINT,
                               LEASE_RELEASE_TIMEOUT_S, PLAN, RPC_REPLY_TIMEOUT_S, SYSTEM, TOPICS)


FEEDBACK_AXES = {group: len(names) for group, names in GROUPS.items()}
# Estimated software deadband for settled feedback, also the exclusive lower
# bound for gesture amplitude. This is not a measured head accuracy rating.
HEAD_TARGET_TOLERANCE_DEG = 0.5
# iNex SDK 1.0.3 defines three independent fields. robot_config.h:45
# identifies head motion, robot_manager_msgs.h:69 maps bit 2 to body and
# bit 3 to head. hardware_types.h:27 calls group 4 External. Verify its
# head-only routing on the target HMI before enabling automatic power.
HEAD_SERVO_GROUP = 4
_HEAD_PLAN_REQUEST = struct.pack("<I", HEAD_MOTION_PART)
HEAD_POWER_MASK = 1 << 3
JOINT_POSITION_PROFILE = 1
CONTROLLER_IDLE, CONTROLLER_READY, CONTROLLER_RUNNING = 0, 1, 2
# Nominal joint limits from the factory Helios-2.1 URDF, in yaw/pitch order.
HEAD_MODEL_LIMITS_DEG = ((-90.0, 90.0), (-30.0, 40.0))
HEAD_YAW_AMPLITUDE_MAX_DEG = min(-HEAD_MODEL_LIMITS_DEG[0][0], HEAD_MODEL_LIMITS_DEG[0][1])
# head_joint_max_vel_deg_s in the Helios-2.1 iNex motion configuration.
HEAD_PTP_MAX_SPEED_DEG_S = 25.0
HEAD_PTP_MIN_SPEED_DEG_S = HEAD_PTP_MAX_SPEED_DEG_S / 100  # iNex HMI minimum: 1%.
# Keep the motion budget independent of the time needed to clean up.
MAX_SEQUENCE_SECONDS = 52
CONNECT_TIMEOUT_S = 5
RPC_TIMEOUT_S = 0.45
# An inline heartbeat may still be waiting for ownership confirmation
# when the final joint feedback arrives.
RENEWAL_TIMEOUT_S = 2 * RPC_TIMEOUT_S
# Match the post-halt observation window in joint_controller.InexSession._stop.
# The head checks fresh planner and joint feedback. Physical stop time is unverified.
HALT_CONFIRM_S = 4.0
SOCKET_CLOSE_RESERVE_S = 10  # aiohttp default WebSocket close timeout
ACP_ATTEMPTS = 3
ACP_REQUEST_S = 3
ACP_BACKOFF_S = 0.3
CLEANUP_RESERVE_S = math.ceil(
    RPC_REPLY_TIMEOUT_S + HALT_CONFIRM_S + LEASE_RELEASE_TIMEOUT_S + RPC_REPLY_TIMEOUT_S
    + SOCKET_CLOSE_RESERVE_S + ACP_ATTEMPTS * ACP_REQUEST_S + (ACP_ATTEMPTS - 1) * ACP_BACKOFF_S
)
ACP_TIMEOUT_SECONDS = MAX_SEQUENCE_SECONDS + CLEANUP_RESERVE_S
# A connection may still be in flight when Driver shutdown begins.
SHUTDOWN_WAIT_S = CONNECT_TIMEOUT_S + CLEANUP_RESERVE_S
COMPLETION_ERROR = "上次动作回执未获 Core 确认，请检查 Core 连接并重启驱动"
# Give a delayed MCP write about one ACP retry window (9.6 s rounded
# up) from worker start. It must not add 10 s after a full sequence.
MCP_RESPONSE_TIMEOUT_SECONDS = 10.0
# Cap startup at roughly 60% of the sequence budget. The planned motion
# time is always reserved first, even when a power reply is slow.
POWER_ON_TIMEOUT_S = 30.0
# Match TeachSession's 1 s stale-sample cutoff for this same iNex stream.
FEEDBACK_MAX_AGE_S = 1.0
DEFAULT_HEAD_CONTROL_ENABLED = False
# Single-reader estimate. A 0.15 s interval plus one 0.1 s receive poll
# leaves 0.15 s for normal jitter relative to the joint driver's 0.4 s beat.
LEASE_INTERVAL_S = 0.15
logger = logging.getLogger(__name__)
AMPLITUDES = {
    "nod": ("nod_amplitude", 12, HEAD_MODEL_LIMITS_DEG[1][1], "Nod pitch (°)"),
    "shake": ("shake_amplitude", 25, HEAD_YAW_AMPLITUDE_MAX_DEG, "Shake yaw per side (°)"),
    "scan": ("scan_amplitude", 25, HEAD_YAW_AMPLITUDE_MAX_DEG, "Scan yaw per side (°)"),
}
MOTION_ACTION_PARAMS = {
    "nod": ["nod_amplitude", "cycles", "speed"],
    "shake": ["shake_amplitude", "cycles", "speed"],
    "scan": ["scan_amplitude", "scan_hold", "cycles", "speed"],
    "reset": ["speed"],
}


def _parameter(label, minimum, maximum, default, *, integer=False, exclusive=False):
    bounds = f">{minimum:g}, ≤{maximum:g}" if exclusive else f"{minimum:g}–{maximum:g}"
    return {
        "type": "integer" if integer else "number",
        "exclusiveMinimum" if exclusive else "minimum": minimum,
        "maximum": maximum, "default": default,
        "description": f"Range {bounds}. Default {default:g}. {label}.",
    }


PARAMETERS = {
    "cycles": _parameter("Cycles (integer)", 1, 5, 2, integer=True),
    "speed": _parameter("Head speed (°/s)", HEAD_PTP_MIN_SPEED_DEG_S, HEAD_PTP_MAX_SPEED_DEG_S, HEAD_PTP_MAX_SPEED_DEG_S),
    "scan_hold": _parameter("Dwell per side (s)", 0.2, 3, 1),
    **{name: _parameter(label, HEAD_TARGET_TOLERANCE_DEG, maximum, default, exclusive=True)
       for name, default, maximum, label in AMPLITUDES.values()},
}


def _move_timeout(distance_deg, speed_deg_s):
    # Load and the ownership recheck each need a full RPC window.
    # Only the start acknowledgement overlaps travel.
    # Arrival feedback can be buffered during the last inline renewal.
    travel = distance_deg / speed_deg_s
    travel_window = travel + max(FEEDBACK_MAX_AGE_S, travel / 2)
    return (2 * RENEWAL_TIMEOUT_S + 2 * RPC_TIMEOUT_S
            + max(RPC_REPLY_TIMEOUT_S, travel_window))


def _motion_values(action, args):
    values = {}
    for name in MOTION_ACTION_PARAMS[action]:
        spec = PARAMETERS[name]
        value = args.get(name, spec["default"])
        exclusive = "exclusiveMinimum" in spec
        minimum = spec["exclusiveMinimum"] if exclusive else spec["minimum"]
        maximum = spec["maximum"]
        if (type(value) not in (int, float) or
                spec["type"] == "integer" and type(value) is not int or
                not minimum <= value <= maximum or exclusive and value == minimum):
            lower_bound = "大于" if exclusive else "大于等于"
            raise ValueError(f"{name} 必须{lower_bound} {minimum:g} 且小于等于 {maximum:g}"
                             + ("且为整数" if spec["type"] == "integer" else ""))
        values[name] = value
    return values


class HeadMotionCancelled(RuntimeError):
    """The operator stopped the gesture before it completed."""


class HeadCleanupError(RuntimeError):
    """A stop, queued waypoint or control lease still needs operator attention."""


def _failure_detail(exc):
    name = type(exc).__name__
    try:
        detail = " ".join(logsafe.scrub(str(exc)).split())[:180]
    except Exception:
        # A broken exception formatter must not prevent the terminal ACP.
        return name
    return f"{name}: {detail}" if detail else name


def completion_callback():
    endpoint = os.environ.get("AGENT_CORE_URL", "https://127.0.0.1:15678").rstrip("/")
    cert = os.getenv("AGENT_CORE_CA_CERT")
    if cert is not None and not cert.strip():
        raise ValueError("Empty Core CA path")
    # Load the mounted certificate before admitting motion, as in TeachingCard.
    return partial(notify_completion, core_url=endpoint, context=core_tls_context(endpoint))


async def notify_completion(action_id, status, result, *, core_url, context):
    # Teaching's notify_core does not check the action ID. snapshot_archive.acp_notify
    # checks it but urllib can follow redirects and only bounds socket operations.
    # Keep the preflight TLS context and a total deadline per non-redirecting POST.
    payload = {"action_id": action_id, "status": status, "result": result,
               "tool": HeliosHead.PREFIX, "ts": time.time()}
    async with aiohttp.ClientSession(timeout=aiohttp.ClientTimeout(total=ACP_REQUEST_S)) as client:
        for attempt in range(ACP_ATTEMPTS):
            try:
                async with client.post(
                    f"{core_url}/api/acp/complete", json=payload, ssl=context,
                    allow_redirects=False,
                ) as response:
                    if response.status != 200:
                        raise RuntimeError(f"Agent Core completion HTTP {response.status}")
                    ack = await response.json()
                if isinstance(ack, dict) and ack.get("ok") is True and ack.get("action_id") == action_id:
                    return
                raise RuntimeError("Agent Core did not acknowledge the action ID")
            except (aiohttp.ClientError, asyncio.TimeoutError, ValueError, RuntimeError):
                if attempt + 1 == ACP_ATTEMPTS:
                    raise
                await asyncio.sleep(ACP_BACKOFF_S)


def _head_plan(client):
    # The WebSocket plan/status omits the head slot on HMI 1.0.9.
    client.spin_once()
    rc, raw = client.call_rpc("plan/query_status", _HEAD_PLAN_REQUEST, 400)
    if rc != 0:
        raise InexRpcError("Invalid native plan/query_status response")
    plan = decode_plan_feedback(raw, "head")
    if plan.global_active or plan.planner_state or plan.last_fault or plan.waypoint_index:
        raise InexRpcError("Head planner not confirmed idle")
    return plan


def _clear_head_queue(client, authorize):
    before = _head_plan(client)
    # Loading preserves the prior mode (idle or joint waypoints). An idle
    # planner can still hold a waypoint, including after an earlier cancel.
    if before.mode not in (0, 3) or before.waypoint_total != 1:
        raise InexRpcError("Expected one unstarted head waypoint")
    # Ask the WebSocket owner only after the native read has finished.
    if not authorize():
        raise InexRpcError("Head cancellation not authorized")
    rc, raw = client.call_rpc("plan/cancel", _HEAD_PLAN_REQUEST, 600)
    # Head cancellation requires all six fields to be zero. Never retry a lost write.
    if rc != 0 or any(decode_plan_motion_reply(raw)):
        raise InexRpcError("Native head cancellation not acknowledged")
    deadline = time.monotonic() + 0.5
    while True:
        after = _head_plan(client)
        if after.sequence > before.sequence and after.queue_is_cleared:
            return
        if time.monotonic() >= deadline:
            raise InexRpcError("Head queue not confirmed empty")
        time.sleep(0.02)


def _local_sdk_endpoint(host):
    # Compare the kernel's chosen source with the literal destination. UDP
    # connect performs a route lookup without sending a packet or resolving DNS.
    try:
        target = ipaddress.ip_address(host.strip("[]"))
        family = socket.AF_INET6 if target.version == 6 else socket.AF_INET
        with socket.socket(family, socket.SOCK_DGRAM) as route:
            route.connect((str(target), 7447))
            return ipaddress.ip_address(route.getsockname()[0]) == target
    except (ValueError, OSError):
        # Unknown locality keeps the original single-peer restriction.
        return False


def _queue_worker(host):
    # Keep the SDK's native libraries and logging out of the Driver process.
    import ctypes

    peer = INEX_MACHINE_ID_FILE.read_text().strip()
    if not peer or "," in peer or len(peer.split()) != 1:
        raise InexRpcError("Expected a single iNex peer")
    # SDK 1.0.3 uses its default routing on the same machine. Forcing the
    # board's machine_id as a remote peer can break RPC while topics still flow.
    os.environ.update(INEX_CONNECT=f"tcp/{host}:7447", RUST_LOG="off")
    # Never inherit an unrelated peer list from the SDK installation.
    if os.getenv("INEX_PEER_WHITELIST") or not _local_sdk_endpoint(host):
        os.environ["INEX_PEER_WHITELIST"] = peer
    from inex import Client

    ctypes.CDLL("libinex_client.so").iox_set_loglevel(0)
    client = Client()
    if client.connect(timeout_ms=1200) != 0:
        raise InexRpcError("Head SDK connection failed")

    def authorize():
        print("ready", flush=True)
        return sys.stdin.readline() == "cancel\n"

    try:
        _clear_head_queue(client, authorize)
    finally:
        client.disconnect()
    print("cleared", flush=True)
    return 0


class InexHeadSession(InexSocketSession):
    rpc_timeout = RPC_TIMEOUT_S
    halt_timeout = RPC_REPLY_TIMEOUT_S
    legacy_ack_methods = frozenset({"robot/halt", "robot/start_joint_waypoint_path"})

    def __init__(self, socket, cancelled):
        super().__init__(socket, HEAD_MOTION_PART)
        self.cancelled = cancelled
        self.next_beat = 0.0
        self.acquire_unconfirmed = False
        self.start_bounds = HEAD_MODEL_LIMITS_DEG
        self.load_state = None
        self.motion_requested = False
        self.queue_host = None

    async def rpc(self, method, params, timeout=None, *, check_feedback=None):
        reply = await super().rpc(method, params, timeout, check_feedback=check_feedback)
        if method in self.legacy_ack_methods and "status" not in reply and "error_code" not in reply:
            # Some iNex HMIs expose only MotionRep's mode and activity.
            # MotionRep stays active during BRAKING. For halt this is only
            # a provisional reply: halt() still needs post-brake feedback.
            allowed = {(0, 0), (0, 1), (1, 1)} if method == "robot/halt" else {(1, 1)}
            if (reply.keys() != {"motion_mode", "motion_active"}
                    or any(type(value) is not int for value in reply.values())
                    or (reply["motion_mode"], reply["motion_active"]) not in allowed):
                raise InexRpcError(f"Unexpected iNex {method} motion acknowledgement")
        return reply

    def control_transferred(self):
        self.owned = False
        if self.motion_requested:
            raise HeadCleanupError("iNex 控制权已转移，未确认头部停止，请立即在 HMI 核对头部状态")
        if self.load_state:
            raise HeadCleanupError("iNex 控制权已转移，未确认头部路点已清除，请在 HMI 核对，勿续跑")
        raise RuntimeError("iNex 控制权已转移，请在 HMI 核对头部状态")

    async def receive(self, timeout):
        # One socket reader, even while a slow power-on RPC is in flight.
        if self.owned and time.monotonic() >= self.next_beat:
            await self.renew_lease()
            return
        try:
            await super().receive(min(timeout, 0.1))
        except (asyncio.TimeoutError, TimeoutError):
            return

    async def renew_lease(self):
        await super().renew_lease()
        self.next_beat = time.monotonic() + LEASE_INTERVAL_S

    @staticmethod
    def require_available_control(status):
        if type(status.get("held")) is not bool:
            raise RuntimeError("无法确认 iNex 控制权状态")
        if status["held"]:
            owner = status.get("owner_name")
            owner = owner.strip()[:60] if isinstance(owner, str) else ""
            raise RuntimeError(
                f"iNex 控制权由「{owner or '其他会话'}」持有。请由当前操作员释放后再执行。"
            )

    async def acquire_control(self):
        self.require_available_control(await self.rpc("session/status", {}, timeout=RPC_REPLY_TIMEOUT_S))
        self.acquire_unconfirmed = True
        await self.acquire_lease("Motus Helios Head", timeout=RPC_REPLY_TIMEOUT_S)
        self.acquire_unconfirmed = False
        self.next_beat = time.monotonic() + LEASE_INTERVAL_S

    async def _reconcile_acquire(self):
        # A grant can outlive a missing reply. Only the original socket's
        # ownership flags authorize cleanup, never the shared display name.
        self.acquire_unconfirmed = False
        try:
            status = await self.rpc("session/status", {}, timeout=RPC_REPLY_TIMEOUT_S)
        except Exception as exc:
            raise HeadCleanupError("未确认 iNex 控制权归属，请在 HMI 核对") from exc
        if status.get("mine") is True and status.get("held") is True:
            self.owned = True
        elif status.get("mine") is False and type(status.get("held")) is bool:
            self.require_available_control(status)
        else:
            raise HeadCleanupError("未确认 iNex 控制权归属，请在 HMI 核对")

    def check(self, *, require_power=True):
        if self.cancelled.is_set():
            raise HeadMotionCancelled("Head action cancelled")
        if not self.fresh(TOPICS, time.monotonic() - FEEDBACK_MAX_AGE_S):
            raise RuntimeError("Missing or stale iNex feedback")
        estop = self.topic_data(ESTOP).get("estop_active")
        if estop is not False and not (type(estop) is int and estop == 0):
            raise RuntimeError("Emergency stop active or unknown")
        system = self.topic_data(SYSTEM)
        power = system.get("powered_mask")
        if type(power) is not int or power < 0:
            raise RuntimeError("Invalid iNex power feedback")
        if require_power and not power & HEAD_POWER_MASK:
            raise RuntimeError("Head is not powered")
        profile = system.get("profile")
        if type(profile) is not int or profile != JOINT_POSITION_PROFILE:
            raise RuntimeError("iNex 当前未处于关节位置控制模式或未报告 profile，请在 HMI 核对关节位置控制模式")
        allowed_states = ((CONTROLLER_READY, CONTROLLER_RUNNING) if require_power
                          else (CONTROLLER_IDLE, CONTROLLER_READY, CONTROLLER_RUNNING))
        state = system.get("state")
        if type(state) is not int or state not in allowed_states:
            raise RuntimeError("iNex 控制器当前未就绪")
        plan = self.topic_data(PLAN)
        states = [plan.get(group, {}).get("planner_state")
                  for group in ("body", "left_arm", "right_arm")]
        # This firmware can omit the head planner when idle.
        if "head" in plan:
            states.append(plan["head"].get("planner_state"))
        if any(type(state) is not int or state not in (0, 1, 2, 3) for state in states):
            raise RuntimeError("Unknown or failed planner state")
        active = plan.get("global_active")
        if type(active) is not int or active not in (0, 1):
            raise RuntimeError("Unknown planner activity")
        return bool(active or any(state in (1, 2) for state in states))

    async def head_limits(self):
        reply = await self.rpc("robot/get_soft_limits", {"part": HEAD_MOTION_PART}, timeout=RPC_REPLY_TIMEOUT_S)
        if not isinstance(reply, dict):
            raise RuntimeError("iNex 未返回有效的头部软限位")
        status, axes = reply.get("status"), reply.get("n")
        if ((status is not None and (type(status) is not int or status != 0))
                or type(axes) is not int or axes != 2):
            raise RuntimeError("iNex 未返回有效的头部软限位")
        lower, upper = reply.get("q_min_deg"), reply.get("q_max_deg")
        if (not isinstance(lower, list) or not isinstance(upper, list)
                or len(lower) != 2 or len(upper) != 2
                or not all(type(value) in (int, float) and math.isfinite(value)
                           for value in (*lower, *upper))
                or any(low >= high for low, high in zip(lower, upper))):
            raise RuntimeError("iNex 返回的头部软限位无效")
        return tuple(zip(lower, upper))

    async def ensure_head_power(self, deadline):
        def check_idle():
            if self.check(require_power=False):
                raise RuntimeError("iNex planner is busy")
            if self.topic_data(SYSTEM)["state"] not in (CONTROLLER_IDLE, CONTROLLER_READY):
                raise RuntimeError("iNex 控制器当前未就绪")

        check_idle()
        if self.topic_data(SYSTEM)["powered_mask"] & HEAD_POWER_MASK:
            return
        await self.renew_lease()
        check_idle()
        self.start_angles_deg()
        if self.topic_data(SYSTEM)["powered_mask"] & HEAD_POWER_MASK:
            return
        requested_at = time.monotonic()
        deadline = min(deadline, requested_at + POWER_ON_TIMEOUT_S)
        if deadline <= requested_at:
            raise TimeoutError("剩余时间不足，无法为头部上电")
        await self.rpc("robot/power_on", {"group": HEAD_SERVO_GROUP},
                       timeout=deadline - requested_at, check_feedback=check_idle)
        while time.monotonic() < deadline:
            check_idle()
            stamp, status = self.state[SYSTEM]
            if (stamp >= requested_at and status["powered_mask"] & HEAD_POWER_MASK
                    and status["state"] == CONTROLLER_READY):
                return
            await self.receive(min(0.1, max(0.001, deadline - time.monotonic())))
        raise TimeoutError("未收到 iNex 头部上电确认")

    def head_angles_deg(self):
        raw = self.topic_data(JOINT).get("pos")
        if not isinstance(raw, dict):
            raise RuntimeError("Invalid iNex joint feedback")
        # Validate the entire feedback frame, but expose only head angles.
        for source, count in FEEDBACK_AXES.items():
            values = raw.get(source)
            if (not isinstance(values, list) or len(values) != count or
                    any(type(value) not in (int, float) or not math.isfinite(value)
                        for value in values)):
                raise RuntimeError("Invalid iNex joint feedback")
        return [math.degrees(value) for value in raw["head"]]

    def start_angles_deg(self):
        # Recheck the latest pose after RPCs, without restricting halt feedback.
        angles = self.head_angles_deg()
        if any(not low - HEAD_TARGET_TOLERANCE_DEG <= value <= high + HEAD_TARGET_TOLERANCE_DEG
               for value, (low, high) in zip(angles, self.start_bounds)):
            raise RuntimeError("Current head pose is outside the allowed start range")
        return angles

    async def move(self, target, speed_deg_s) -> bool:
        """Return whether a waypoint was started and reached."""
        if self.check():
            raise RuntimeError("iNex planner is busy")
        current = self.start_angles_deg()
        travel_deg = max(abs(a - b) for a, b in zip(current, target))
        if travel_deg <= HEAD_TARGET_TOLERANCE_DEG:
            return False
        await self.renew_lease()
        if self.check():
            raise RuntimeError("iNex planner became busy")
        self.start_angles_deg()
        if not self.owned:
            self.control_transferred()
        # iNex reserves start_movetojoint for hold-to-run. Use the HMI's
        # non-looping joint trajectory protocol, one head target at a time.
        # An unanswered load may have reached the controller. Until it has
        # acknowledged our waypoint we cannot identify the queue as ours.
        self.load_state = "unconfirmed"
        loaded = await self.rpc("robot/load_joint_waypoints", {
            "part": HEAD_MOTION_PART, "waypoints": [{"joints": target, "blend_deg": 0}],
            "speed_scale": speed_deg_s / HEAD_PTP_MAX_SPEED_DEG_S,
        })
        if type(loaded.get("status")) is not int or loaded["status"] != 0:
            raise InexRpcError("iNex did not acknowledge head waypoint load")
        self.load_state = "loaded"
        if not self.owned:
            self.control_transferred()
        if self.check():
            raise RuntimeError("iNex planner became busy during head waypoint load")
        self.start_angles_deg()
        # A takeover can race the load acknowledgement. Do not start a new
        # segment on the pre-load heartbeat while a control event is buffered.
        status = await self.rpc("session/status", {})
        if not self.owned or status.get("mine") is False:
            self.control_transferred()
        if status.get("mine") is not True or status.get("held") is not True:
            raise InexRpcError("Cannot verify head control before waypoint start")
        # The status round trip may itself have delivered a stop or new feedback.
        if self.check():
            raise RuntimeError("iNex planner became busy before head waypoint start")
        self.start_angles_deg()
        started = time.monotonic()
        # From the first start attempt, even a lost reply requires braking.
        self.load_state = None
        self.motion_requested = True
        reply = await self.rpc("robot/start_joint_waypoint_path", {
            "part": HEAD_MOTION_PART, "loop": 0,
        }, timeout=RPC_REPLY_TIMEOUT_S)
        active, mode = reply.get("motion_active"), reply.get("motion_mode", 1)
        if type(active) is not int or active != 1 or type(mode) is not int or mode != 1:
            raise RuntimeError("iNex did not start head motion")
        # The caller bounds the entire move, including the RPCs above.
        while True:
            moving = self.check()
            if (not moving and self.fresh((PLAN, JOINT), started)
                    and all(abs(a - b) <= HEAD_TARGET_TOLERANCE_DEG
                            for a, b in zip(self.head_angles_deg(), target))):
                self.motion_requested = False
                return True
            await self.receive(0.08)

    async def dwell(self, seconds):
        end = time.monotonic() + seconds
        while (remaining := end - time.monotonic()) > 0:
            if self.check():
                raise RuntimeError("左右观察停留期间 iNex 规划器启动了其他运动")
            await self.receive(remaining)

    async def halt(self):
        await self.request_halt()
        # Ignore idle feedback cached before the stop acknowledgement.
        self.state.pop(PLAN, None)
        self.state.pop(JOINT, None)
        previous = None
        deadline = time.monotonic() + HALT_CONFIRM_S
        while (remaining := deadline - time.monotonic()) > 0:
            await self.receive(remaining)
            if PLAN not in self.state:
                continue
            now = time.monotonic()
            if now >= deadline:
                break
            plan = self.topic_data(PLAN)
            active = plan.get("global_active")
            planner = plan["head"].get("planner_state") if "head" in plan else 0
            if (type(active) is not int or active != 0 or type(planner) is not int
                    or planner not in (0, 3) or not self.fresh((PLAN,), now - FEEDBACK_MAX_AGE_S)):
                previous = None
                continue
            # Never pair an idle plan with a joint sample from braking.
            if not self.fresh((JOINT,), self.state[PLAN][0]):
                continue
            angles = self.head_angles_deg()
            if previous is not None:
                stamp, last = previous
                if (now - stamp <= FEEDBACK_MAX_AGE_S
                        and all(abs(a - b) <= HEAD_TARGET_TOLERANCE_DEG for a, b in zip(angles, last))):
                    return
            previous = self.state[JOINT][0], angles
            self.state.pop(PLAN)
            self.state.pop(JOINT)
        raise TimeoutError("未确认头部规划器停止")

    async def _cancel_loaded_waypoint(self):
        # Only remove our acknowledged, unstarted head waypoint. Do not use
        # a cached lease after an interruption or another operator's takeover.
        if self.load_state != "loaded":
            raise InexRpcError("Cannot identify head waypoint after an unconfirmed load")
        # This path and post-start braking are mutually exclusive. Use the
        # same bounded cleanup window, including SDK startup and readback.
        await asyncio.wait_for(self._native_cancel(), RPC_REPLY_TIMEOUT_S + HALT_CONFIRM_S)
        self.load_state = None

    async def _native_cancel(self):
        if not self.queue_host:
            raise InexRpcError("Missing head SDK endpoint")
        proc = await asyncio.create_subprocess_exec(
            "/bin/bash", "-c", 'source "$1/env.sh" >/dev/null && exec "$2" -Bu -m rokae.helios.head "$3"',
            "helios-head-sdk", str(INEX_SDK_DIR), sys.executable, self.queue_host,
            stdin=asyncio.subprocess.PIPE, stdout=asyncio.subprocess.PIPE,
        )
        try:
            while True:
                try:
                    line = await asyncio.wait_for(proc.stdout.readline(), LEASE_INTERVAL_S)
                    break
                except asyncio.TimeoutError:
                    await self.renew_lease()
            if line != b"ready\n":
                raise InexRpcError("Head SDK worker not ready")
            status = await self.rpc("session/status", {})
            if not self.owned or status.get("mine") is not True or status.get("held") is not True:
                self.control_transferred()
            proc.stdin.write(b"cancel\n")
            await proc.stdin.drain()
            if await proc.stdout.readline() != b"cleared\n" or await proc.wait() != 0:
                raise InexRpcError("Native head cancellation or readback failed")
        finally:
            proc.stdin.close()
            if proc.returncode is None:
                proc.kill()
                await proc.wait()

    async def close(self, on_motion_end=None):
        if self.acquire_unconfirmed:
            await self._reconcile_acquire()
        if not self.owned:
            # The WebSocket client's request_halt requires ownership. The halt
            # addresses a partition, not our action. Bypassing this guard after
            # a takeover could brake the new owner's move.
            # control_transferred reports unconfirmed motion/queue cleanup.
            return
        failures = []
        try:
            if self.motion_requested:
                await self.halt()
            elif self.load_state:
                await self._cancel_loaded_waypoint()
        except (Exception, asyncio.CancelledError) as exc:
            if self.motion_requested:
                logger.error("Head robot/halt failed: %s", _failure_detail(exc))
                failures.append("未确认头部停止，请立即在 HMI 核对头部状态")
            else:
                logger.error("Head plan/cancel failed: %s", _failure_detail(exc))
                failures.append("未确认头部路点已清除，请在 HMI 核对，勿续跑")
            if on_motion_end is not None:
                on_motion_end(failures[0])
        else:
            # Report confirmed inactivity before the potentially slow lease RPC.
            if on_motion_end is not None:
                on_motion_end()
        finally:
            try:
                await self.release_lease()
            except (Exception, asyncio.CancelledError) as exc:
                logger.error("Head control release failed: %s", _failure_detail(exc))
                failures.append("未确认 iNex 控制权已释放，请在 HMI 核对")
        if failures:
            raise HeadCleanupError("。".join(failures))


class HeliosHead:
    PREFIX = "head_gesture"

    def __init__(self, config, *, motion_gate=None):
        self.motion_gate = motion_gate
        self.url = validate_url(os.getenv("HELIOS_STATE_URL", config["state_url"]))
        self.motion_enabled = DEFAULT_HEAD_CONTROL_ENABLED
        self.lock = threading.Lock()
        self.cancelled = None
        self.worker = None
        self.active_id = None
        self._completion_gate = CompletionGate()
        self.last_error = None
        self.completion_failed = False
        self.shutdown_deadline = None

    def start(self):
        pass

    def begin_shutdown(self):
        with self.lock:
            if self.shutdown_deadline is None:
                self.shutdown_deadline = time.monotonic() + SHUTDOWN_WAIT_S
            if self.cancelled is not None:
                self.cancelled.set()
            return self.worker, self.shutdown_deadline

    def stop(self):
        worker, deadline = self.begin_shutdown()
        if worker is not None and worker is not threading.current_thread():
            worker.join(timeout=max(0, deadline - time.monotonic()))
            if worker.is_alive():
                raise RuntimeError(f"等待 {SHUTDOWN_WAIT_S:g} 秒后头部动作线程仍未退出，请在 iNex HMI 确认头部状态")

    def get_tool(self):
        motion_actions = list(MOTION_ACTION_PARAMS)
        actions = {action: ([*params, "confirm_motion"], action) for action, params in MOTION_ACTION_PARAMS.items()}
        actions["cancel"] = ([], "Cancel the current gesture")
        schema = action_schema(actions, {
            "confirm_motion": {"type": "boolean", "const": True,
                               "description": "Confirm the head can safely power on and move."},
            **{name: spec.copy() for name, spec in PARAMETERS.items()},
        })
        schema["properties"]["action"]["default"] = "nod"
        for action in motion_actions:
            schema["x-action-params"][action]["required"] = ["confirm_motion"]
        schema.update({
            "x-is-dangerous": True,
            "x-completion": {"actions": motion_actions, "timeout": ACP_TIMEOUT_SECONDS},
            "x-hooks": {"on_interrupt_motion": {"action": "cancel"}, "on_interrupt_all": {"action": "cancel"}},
            # The HMI grants a single lease across head, arms and waist.
            "x-resource": ["head", "arm", "waist", "leg"],
        })
        definition = tool(self.PREFIX, "actuator", "Nod, shake, scan, recenter or cancel a head gesture.", schema)
        definition["configSchema"] = {"type": "object", "properties": {
            "head_control": {"type": "string", "scope": "shared", "title": "Head Control",
                             "default": "enabled" if DEFAULT_HEAD_CONTROL_ENABLED else "disabled",
                             "oneOf": [{"const": "disabled", "title": "Disabled"},
                                       {"const": "enabled", "title": "Enabled"}]},
        }}
        return definition

    def _motion_ended(self, error=None):
        # active_id still reserves the action slot through release and ACP delivery.
        with self.lock:
            self.cancelled = None
            if error:
                self.last_error = error

    def _inactive_status(self):
        if self.last_error:
            return {"state": "error", "error": self.last_error}
        if self.active_id is not None:
            # Core polls info while stopping. A late lease failure must still reach it.
            return {"state": "stopping", "cleanup_pending": True, "action_id": self.active_id}
        return {"state": "idle"}

    def _admission_error(self):
        # Called under self.lock. A new gesture (even a no-op reset) cannot
        # verify the previous session's stop, waypoint cleanup or lease.
        if self.completion_failed:
            return f"{self.last_error}。{COMPLETION_ERROR}" if self.last_error else COMPLETION_ERROR
        if self.last_error:
            return f"{self.last_error}。请在 HMI 核实停稳、队列为空且控制权已释放后重启驱动"
        return None

    def dispatch(self, action, args):
        if action == self.PREFIX:
            return self.get_tool()
        if action in ("start", "info"):
            with self.lock:
                info = {"state": "ready", "motion_enabled": self.motion_enabled}
                if self.completion_failed or (action == "start" and self.last_error):
                    return {**info, "state": "ready" if action == "start" else "error",
                            "completion_failed": self.completion_failed, "error": self._admission_error()}
                if action == "start":
                    return info
                info["completion_failed"] = False
                if self.cancelled is not None:
                    info.update(state="stopping" if self.cancelled.is_set() else "running",
                                action_id=self.active_id)
                elif self.last_error or self.active_id is not None:
                    info.update(self._inactive_status())
                return info
        if action == "config":
            selection = args.get("head_control")
            if selection not in (None, "disabled", "enabled"):
                return {"error": "head_control 必须为 enabled 或 disabled"}
            with self.lock:
                if selection is not None:
                    self.motion_enabled = selection == "enabled"
                    if not self.motion_enabled and self.cancelled is not None:
                        self.cancelled.set()
                return {"state": "configured", "motion_enabled": self.motion_enabled}
        if action in ("cancel", "stop"):
            with self.lock:
                if self.cancelled is not None:
                    self.cancelled.set()
                    if action == "cancel":
                        return {"state": "cancel_requested"}
                    # A plain ID correlates the stop with the original ACP
                    # result without opening its MCP response gate.
                    return {"state": "stopping", "action_id": self.active_id}
                if action == "cancel" and self.active_id is None and not self.last_error:
                    return {"state": "idle", "reason": "no_active_motion"}
                return self._inactive_status()
        if action not in MOTION_ACTION_PARAMS:
            return {"error": "未知头部动作"}
        if args.get("confirm_motion") is not True:
            return {"error": "请确认头部周围安全，并传入 confirm_motion=true"}
        try:
            values = _motion_values(action, args)
            waypoints = self.build_waypoints(action, values)
        except ValueError as exc:
            return {"error": str(exc)}

        speed = values["speed"]
        result = {
            "targets_deg": [target for target, _ in waypoints],
            "speed_deg_s": speed,
        }
        with self.lock:
            if self.shutdown_deadline is not None:
                return {"error": "驱动正在关闭，不能启动新的头部动作"}
            if not self.motion_enabled:
                return {"error": "请在 Motus 卡片设置中启用 iNex 头部控制"}
            if self.active_id is not None:
                return {"error": "Head action already running"}
            error = self._admission_error()
            if error:
                return {"error": error}
            try:
                callback = completion_callback()
            except (OSError, ValueError, RuntimeError):
                return {"error": "无法初始化回执，请检查 AGENT_CORE_URL 的 HTTPS 地址和 AGENT_CORE_CA_CERT 证书"}
            action_id = f"{self.PREFIX}_{uuid4().hex}"
            cancelled = threading.Event()
            worker = threading.Thread(
                target=self.run_action, args=(action_id, waypoints, speed, result, cancelled, callback),
                kwargs={"action": action},
                name="helios-head-gesture", daemon=True,
            )
            if self.motion_gate is not None and not self.motion_gate.acquire(blocking=False):
                return {"error": "已有示教会话，请先结束录制、拖动或回放"}
            self.cancelled = cancelled
            self.active_id = action_id
            self.worker = worker
            self._completion_gate.open(action_id)
            try:
                worker.start()
            except RuntimeError:
                self._completion_gate.close(action_id)
                if self.motion_gate is not None:
                    self.motion_gate.release()
                self.cancelled = None
                self.active_id = None
                self.worker = None
                return {"error": "Could not start head action worker"}
        return {"state": "running", "action_id": AdmittedAction(action_id), **result}

    def response_sent(self, action_id):
        if isinstance(action_id, AdmittedAction):
            self._completion_gate.release(str(action_id))

    def run_action(self, action_id, waypoints, speed, result, cancelled, callback, *, action):
        response_deadline = time.monotonic() + MCP_RESPONSE_TIMEOUT_SECONDS
        try:
            moved = asyncio.run(self.execute(waypoints, speed, cancelled))
            if not moved and action != "reset":
                raise ValueError("所有目标均在到位容差内，未执行头部手势，请增大幅度")
            status = "completed"
        except HeadMotionCancelled:
            status = "cancelled"
        except (aiohttp.ClientError, asyncio.TimeoutError, TimeoutError, ValueError,
                RuntimeError, TypeError, KeyError) as exc:
            status = "error"
            result = {**result, "error": str(exc) or type(exc).__name__}
        except Exception as exc:
            status = "error"
            reason = _failure_detail(exc)
            logger.error("Head action %s failed: %s", action_id, reason)
            result = {**result, "error": reason}
        finally:
            # Also covers failures before a session existed or any motion was sent.
            self._motion_ended()
            # Lease cleanup has finished. A slow ACP reply must not hold the teaching lock.
            if self.motion_gate is not None:
                self.motion_gate.release()
        # Only a successfully acknowledged callback may rearm motion.
        completion_failed = True
        try:
            if not self._completion_gate.wait(action_id, timeout=max(0, response_deadline - time.monotonic())):
                raise TimeoutError("MCP response hook did not release the completion")
            asyncio.run(callback(action_id, status, {"state": status, **result}))
            completion_failed = False
        except (Exception, asyncio.CancelledError) as exc:
            print(f"[head_gesture] completion callback failed for {action_id}: {_failure_detail(exc)}", flush=True)
        finally:
            with self.lock:
                self.completion_failed = completion_failed
                self.active_id = None
                self.cancelled = None
                self.worker = None

    @staticmethod
    def build_waypoints(action, values):
        center = ((0, 0), 0)
        if action == "reset":
            return [center]
        amplitude = values[AMPLITUDES[action][0]]
        cycles = values["cycles"]
        if action == "nod":
            return [((0, amplitude), 0), center] * cycles
        if action == "scan":
            dwell = values["scan_hold"]
            return [((amplitude, 0), dwell), center, ((-amplitude, 0), dwell), center] * cycles
        return [((-amplitude, 0), 0), ((amplitude, 0), 0)] * cycles + [center]

    async def execute(self, waypoints, speed_deg_s, cancelled) -> bool:
        sequence_deadline = time.monotonic() + MAX_SEQUENCE_SECONDS
        if cancelled.is_set():
            raise HeadMotionCancelled("Head action cancelled")
        async with aiohttp.ClientSession() as client:
            socket = await asyncio.wait_for(client.ws_connect(self.url), CONNECT_TIMEOUT_S)
            async with socket:
                if cancelled.is_set():
                    raise HeadMotionCancelled("Head action cancelled")
                session = InexHeadSession(socket, cancelled)
                failure = None
                try:
                    await session.acquire_control()
                    await socket.send_json({"jsonrpc": "2.0", "method": "subscribe",
                                            "params": list(TOPICS)})
                    subscribed_at = time.monotonic()
                    deadline = subscribed_at + 2
                    # Early frames can age out before the last topic arrives.
                    # Require a complete, fresh set received after subscribing.
                    while True:
                        if cancelled.is_set():
                            raise HeadMotionCancelled("Head action cancelled")
                        now = time.monotonic()
                        if now >= deadline:
                            raise TimeoutError("Missing or stale initial iNex feedback")
                        if session.fresh(TOPICS, max(subscribed_at, now - FEEDBACK_MAX_AGE_S)):
                            break
                        await session.receive(deadline - now)
                    if session.check(require_power=False):
                        raise RuntimeError("iNex planner is busy")
                    soft_limits = await session.head_limits()
                    # The query may deliver a stop or new feedback even on a no-op reset.
                    if session.check(require_power=False):
                        raise RuntimeError("iNex planner is busy")
                    bounds = tuple((max(low, model_low), min(high, model_high))
                                   for (low, high), (model_low, model_high)
                                   in zip(soft_limits, HEAD_MODEL_LIMITS_DEG))
                    if any(low >= high for low, high in bounds):
                        raise RuntimeError("iNex 头部软限位与原厂模型没有有效交集")
                    session.start_bounds = bounds
                    initial = session.start_angles_deg()
                    current = initial
                    plan = []
                    for target, hold in waypoints:
                        if any(not low <= value <= high for value, (low, high) in zip(target, bounds)):
                            raise ValueError(f"头部目标 {target} 超出 iNex 允许范围")
                        distance = max(abs(a - b) for a, b in zip(current, target))
                        # A previous waypoint can finish anywhere inside its tolerance.
                        if plan:
                            distance += HEAD_TARGET_TOLERANCE_DEG
                        move_s = _move_timeout(distance, speed_deg_s)
                        # A renewal already in flight at the end of dwell may
                        # need both heartbeat and status before returning.
                        dwell_s = hold + RENEWAL_TIMEOUT_S if hold else 0
                        plan.append((target, hold, move_s, dwell_s))
                        current = target
                    # A skipped target does not change the pose. Check all
                    # targets against the measured pose before requesting power.
                    if all(abs(a - b) <= HEAD_TARGET_TOLERANCE_DEG
                           for target, _ in waypoints for a, b in zip(initial, target)):
                        return False
                    if not (INEX_SDK_DIR / "env.sh").is_file() or not INEX_MACHINE_ID_FILE.is_file():
                        raise RuntimeError("Head queue cleanup requires the iNex SDK and machine ID")
                    host = urlsplit(self.url).hostname
                    session.queue_host = f"[{host}]" if ":" in host else host
                    # Reserve all travel and dwell windows and one full renewal
                    # overrun. Later renewals can use time saved by earlier
                    # waypoints, never a future travel window or cleanup time.
                    travel_remaining = sum(move_s - RENEWAL_TIMEOUT_S + dwell_s
                                           for _, _, move_s, dwell_s in plan)
                    planned_seconds = travel_remaining + RENEWAL_TIMEOUT_S
                    if planned_seconds > sequence_deadline - time.monotonic():
                        raise ValueError("预计动作时间过长，请减少次数、幅度或停留时间")
                    await session.ensure_head_power(sequence_deadline - planned_seconds)
                    remaining = sequence_deadline - time.monotonic()
                    if planned_seconds > remaining:
                        raise ValueError("等待头部上电后剩余时间不足，请缩短动作")

                    moved = False
                    for target, hold, move_s, dwell_s in plan:
                        remaining = sequence_deadline - time.monotonic()
                        if remaining < travel_remaining:
                            raise TimeoutError("剩余时间不足，未下发下一个头部动作")
                        # Keep this dwell and all later travel reserved. Only
                        # the uncommitted time can extend the current renewal.
                        spare = remaining - travel_remaining
                        base_move_s = move_s - RENEWAL_TIMEOUT_S
                        travel_remaining -= base_move_s + dwell_s
                        move_s = base_move_s + min(RENEWAL_TIMEOUT_S, spare)
                        try:
                            if await asyncio.wait_for(session.move(list(target), speed_deg_s), move_s):
                                moved = True
                        except (asyncio.TimeoutError, TimeoutError) as exc:
                            actual = [round(angle, 2) for angle in session.head_angles_deg()]
                            raise TimeoutError(
                                f"头部动作超时（时限 {move_s:.2f} 秒）。目标 {target}°，实测 {actual}°。{exc}"
                            ) from exc
                        if hold:
                            remaining = sequence_deadline - time.monotonic()
                            try:
                                available = remaining - travel_remaining
                                if available < hold:
                                    raise asyncio.TimeoutError
                                await asyncio.wait_for(session.dwell(hold), min(dwell_s, available))
                            except (asyncio.TimeoutError, TimeoutError) as exc:
                                raise TimeoutError(f"头部观察停留超时。{exc}") from exc
                    return moved
                except Exception as exc:
                    failure = str(exc) or type(exc).__name__
                    if isinstance(exc, HeadCleanupError):
                        self._motion_ended(failure)
                    raise
                finally:
                    try:
                        await session.close(self._motion_ended)
                    except RuntimeError as exc:
                        message = f"{failure}。{exc}" if failure else str(exc)
                        if isinstance(exc, HeadCleanupError):
                            self._motion_ended(message)
                        if failure:
                            raise RuntimeError(message) from exc
                        raise


if __name__ == "__main__":
    logsafe.install()
    os._exit(_queue_worker(sys.argv[1]))
