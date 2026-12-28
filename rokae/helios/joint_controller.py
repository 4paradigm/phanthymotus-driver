"""Shared Helios iNex HMI session and single-part waypoint backend."""

from __future__ import annotations

import asyncio
from contextlib import contextmanager
from dataclasses import replace
import json
import math
import os
from pathlib import Path
import socket
import sys
import threading
import time
from urllib.parse import urlsplit
from uuid import uuid4

import aiohttp

from .feedback import GROUPS, validate_url
from .inex_sdk_rpc import PART_AXES, PART_IDS
from .joint_move import (Feedback, LeaseReleaseUnconfirmed, MotionNotSubmitted, STATIONARY_SPEED_DEG_S,
                         finite)


#: Part IDs and axis counts come from inex_sdk_rpc, the table the native worker
#: uses, so the WebSocket and native paths cannot disagree.
PARTS = PART_IDS
# The WebSocket-only head PTP uses ROBOT_PART_HEAD from iNex SDK 1.0.3
# include/robot/robot_config.h:45. Its power bit is defined separately in
# include/robot_manager/robot_manager_msgs.h:69-70.
# https://github.com/4paradigm/phanthymotus-driver/pull/649
HEAD_PART = 3
HMI_PARTS = {**PARTS, "head": HEAD_PART}
#: Per part: joint/state group, plan/status group, axis count, powered_mask bit.
#: "body" is the four-axis waist: leg lift j1..j3 and waist yaw j4.
LAYOUT = {
    "left": ("left_arm", "left_arm", PART_AXES["left"], 0),
    "right": ("right_arm", "right_arm", PART_AXES["right"], 1),
    "body": ("waist", "body", PART_AXES["body"], 2),
    "head": ("head", "head", len(GROUPS["head"]), 3),
}
#: iNex robot modes that accept body motion: WholeBody(3) or BodyOnly(4).
BODY_ROBOT_MODES = (3, 4)
POWER_TIMEOUT_S = 12.0
#: Host artefacts the native motion backend needs, mounted read-only by
#: `deploy/service.yml`. Both are optional at deployment: a host without them
#: brings up every other card and `arm_control` says which one is missing,
#: instead of the whole container failing to start on a missing bind source.
INEX_SDK_DIR = Path("/opt/helios-inex-sdk")
INEX_MACHINE_ID_FILE = Path("/opt/helios-inex-config/machine_id")
SYSTEM, PLAN, ESTOP, JOINT = "robot/system_status", "plan/status", "safety/estop_status", "joint/state"
TOPICS = (SYSTEM, PLAN, ESTOP, JOINT)
IDLE_PLANNER_STATES = (0, 3)
MOVING_PLANNER_STATES = (1, 2)
FAULT_PLANNER_STATE = 4
STATIONARY_SAMPLES = 3
START_READY_TIMEOUT_S = 2.0
LEASE_HEARTBEAT_S = 0.4
RPC_REPLY_TIMEOUT_S = 2.0
RPC_SEND_TIMEOUT_S = 1.0
CONNECT_TIMEOUT_S = 3.0
FEEDBACK_TIMEOUT_S = 1.5
SOCKET_CLOSE_TIMEOUT_S = 1.0
#: The vendor iNex server can take several seconds to acknowledge
#: session/release on the robot (ms-1826), far beyond the normal RPC deadline.
LEASE_RELEASE_TIMEOUT_S = 12.0
#: InexJointController.release waits for the whole close(): native worker,
#: heartbeat, session/release, session/status and the socket close.
RELEASE_WAIT_S = LEASE_RELEASE_TIMEOUT_S + 8


class InexRejected(RuntimeError):
    """An explicit error from the HMI, distinct from an ambiguous transport failure."""

    def __init__(self, message, *, result=None):
        super().__init__(message)
        self.result = {} if result is None else result


def _integer(value, name):
    if type(value) is not int:
        raise RuntimeError(f"invalid iNex {name}")
    return value


def _vector(values, axes=7):
    if not isinstance(values, list) or len(values) != axes or not all(map(finite, values)):
        raise RuntimeError(f"invalid iNex {axes}-axis data")
    return values


def planner_state(plan, group):
    selected = plan.get(group)
    if not isinstance(selected, dict):
        raise RuntimeError(f"missing {group} planner feedback")
    return _integer(selected.get("planner_state"), "planner state")


def global_activity(plan):
    return _integer(plan.get("global_active"), "global activity")


def motion_state(system, powered, emergency, planners, active):
    if emergency or not powered or FAULT_PLANNER_STATE in planners or system not in (1, 2):
        return "fault"
    if active or system == 2 or any(state in MOVING_PLANNER_STATES for state in planners):
        return "running"
    if all(state in IDLE_PLANNER_STATES for state in planners):
        return "idle"
    raise RuntimeError("unknown iNex planner state")


def joint_values_deg(joints, field, group):
    data = joints.get(field)
    values = data.get(group) if isinstance(data, dict) else None
    angles = tuple(map(math.degrees, _vector(values, len(GROUPS[group]))))
    if not all(map(finite, angles)):
        raise RuntimeError(f"nonfinite iNex {field}.{group} feedback")
    return angles


def stationary(speeds_deg_s):
    return max(map(abs, speeds_deg_s)) <= STATIONARY_SPEED_DEG_S


def missing_motion_artifacts():
    """Name the host artefacts motion needs and does not have, for `info()`.

    A deployment reports this instead of refusing to start: the vendor SDK and
    the machine ID belong to the robot, not to the image, so a Helios host or
    test rig without them must still run joints, cameras, depth and odometry.
    """
    missing = []
    if not (INEX_SDK_DIR / "env.sh").is_file():
        missing.append(f"iNex SDK ({INEX_SDK_DIR}/env.sh)")
    if not INEX_MACHINE_ID_FILE.is_file():
        missing.append(f"machine ID ({INEX_MACHINE_ID_FILE})")
    certificate = os.environ.get("AGENT_CORE_CA_CERT")
    if not certificate or not Path(certificate).is_file():
        missing.append(f"Agent Core certificate ({certificate or 'AGENT_CORE_CA_CERT unset'})")
    return missing


class InexSession:
    rpc_send_timeout_s = RPC_SEND_TIMEOUT_S
    rpc_reply_timeout_s = RPC_REPLY_TIMEOUT_S
    halt_reply_may_omit_status = False

    def __init__(self, side):
        self.side = side
        self.part = HMI_PARTS[side]
        self.group, self.plan_group, self.axes, self.power_bit = LAYOUT[side]
        self.snapshot = None
        self.socket = None
        self.client = None
        self.lock = asyncio.Lock()
        self.messages = {}
        self.serial = self.sequence = 0
        self.task = None
        self.phase = None
        self.observed_running = False
        self.owned = False
        self.keepalive = None
        self.lease_error = None
        self.lease_renewed_at = 0.0
        self.stopping = False
        self.native = None
        self.native_reader = self.native_writer = None

    async def open_native(self, url, side):
        self.require_lease()
        root = INEX_SDK_DIR
        missing = missing_motion_artifacts()
        if missing:
            raise RuntimeError("native motion needs host artefacts that are not mounted: "
                               + ", ".join(missing))
        host = urlsplit(url).hostname
        host = f"[{host}]" if ":" in host else host
        parent, child = socket.socketpair()
        try:
            with child:
                self.native = await asyncio.create_subprocess_exec(
                    "/bin/bash", "-c",
                    'source "$1/env.sh" && exec "$2" -u -m rokae.helios.inex_sdk_worker "$3" "$4" "$5"',
                    "helios-joint-sdk", str(root), sys.executable, side, host, str(child.fileno()),
                    stdin=asyncio.subprocess.DEVNULL, pass_fds=(child.fileno(),),
                )
            self.native_reader, self.native_writer = await asyncio.open_connection(sock=parent)
        except BaseException:
            parent.close()
            raise
        if (await self._native_reply()).get("ready") is not True:
            raise RuntimeError("native iNex SDK worker not ready")

    async def _native_reply(self):
        try:
            line = await asyncio.wait_for(self.native_reader.readline(), 4)
        except (asyncio.TimeoutError, asyncio.CancelledError):
            if self.native.returncode is None:
                self.native.kill()
            raise
        if not line:
            raise RuntimeError("native iNex SDK worker exited before replying")
        message = json.loads(line)
        if "error" in message:
            raise RuntimeError(message["error"])
        return message

    async def send_heartbeat(self, **heartbeat_args):
        heartbeat = await self.rpc("session/heartbeat", heartbeat_args)
        if heartbeat.get("mine") is False:
            self.owned = False
        return heartbeat.get("ok") is not False

    async def renew_lease(self, **heartbeat_args):
        accepted = await self.send_heartbeat(**heartbeat_args)
        if not self.owned or not accepted:
            raise RuntimeError("cannot verify iNex control lease")
        await self._confirm_lease()
        self.lease_renewed_at = time.monotonic()

    async def _confirm_lease(self):
        status = await self.rpc("session/status", {})
        if not self.owned or status.get("mine") is not True:
            self.owned = False
            raise RuntimeError("cannot verify iNex control lease")

    async def _native_command(self, action, args, *, phase=None, cancel=None, lease=True):
        request = json.dumps([action, args], allow_nan=False).encode() + b"\n"
        if lease:
            await self.renew_lease()
        if cancel is not None and cancel.is_set():
            raise RuntimeError("motion interrupted")
        if phase is not None:
            # A failed write or a missing acknowledgement can leave a queue.
            self.phase = phase
        self.native_writer.write(request)
        await asyncio.wait_for(self.native_writer.drain(), 1)
        result = (await self._native_reply())["result"]
        if lease and action in ("start", "resume"):
            # The SDK reply can arrive with pre-start feedback still buffered
            # on the WebSocket. Consume earlier frames before sampling again.
            await self._confirm_lease()
        return result

    async def open(self, url, *, acquire=True, ready=True):
        """Subscribe, then take the lease. ready=False allows an unpowered body (power_on)."""
        self.client = aiohttp.ClientSession()
        self.socket = await asyncio.wait_for(
            self.client.ws_connect(url, max_msg_size=256 * 1024), CONNECT_TIMEOUT_S
        )
        await asyncio.wait_for(self.socket.send_json({
            "jsonrpc": "2.0", "method": "subscribe", "params": list(TOPICS),
        }), self.rpc_send_timeout_s)
        if not acquire:
            return
        await (self.ready_feedback(lease=False) if ready else self.sample())
        name = "Motus Helios Waist" if self.side == "body" else "Motus Helios Joint Move"
        await self.acquire_lease(name)
        if ready:
            await self.ready_feedback()
        self.keepalive = asyncio.create_task(self.heartbeat())

    async def acquire_lease(self, name, **lease_args):
        reply = await self.rpc("session/acquire", {"name": name, **lease_args, "force": False}, lease=False)
        if reply.get("mine") is not True:
            raise RuntimeError("iNex control is already owned")
        self.owned = True
        self.lease_renewed_at = time.monotonic()

    async def release_lease(self):
        if not self.owned:
            return
        # A release notification can arrive before the RPC reply.
        self.owned = False
        try:
            await self.rpc("session/release", {}, lease=False, timeout=LEASE_RELEASE_TIMEOUT_S)
            status = await self.rpc("session/status", {}, lease=False)
        except (TimeoutError, asyncio.TimeoutError) as exc:
            raise LeaseReleaseUnconfirmed(
                f"iNex did not acknowledge session/release within {LEASE_RELEASE_TIMEOUT_S:g} s"
            ) from exc
        if status.get("mine") is not False:
            raise RuntimeError("cannot confirm iNex control lease was released")

    async def close(self):
        if self.native_writer is not None:
            self.native_writer.close()
        if self.native is not None:
            try:
                await asyncio.wait_for(self.native.wait(), 1)
            except asyncio.TimeoutError:
                self.native.kill()
                await self.native.wait()
        if self.keepalive is not None:
            self.keepalive.cancel()
            await asyncio.gather(self.keepalive, return_exceptions=True)
        if self.client is not None:
            try:
                await self.release_lease()
            finally:
                try:
                    if self.socket is not None:
                        await asyncio.wait_for(self.socket.close(), SOCKET_CLOSE_TIMEOUT_S)
                except asyncio.TimeoutError:
                    pass
                finally:
                    await self.client.close()

    async def heartbeat(self):
        try:
            while True:
                await asyncio.sleep(LEASE_HEARTBEAT_S)
                async with self.lock:
                    await self.renew_lease()
        except Exception as exc:
            self.owned = False
            self.lease_error = str(exc)

    async def receive(self, deadline):
        remaining = deadline - time.monotonic()
        if remaining <= 0:
            raise TimeoutError("waiting for iNex reply or feedback")
        msg = await self.socket.receive_json(timeout=remaining)
        if not isinstance(msg, dict):
            raise RuntimeError("invalid iNex message")
        method, data = msg.get("method"), msg.get("params")
        if method == "session/control" and isinstance(data, dict) and data.get("mine") is False and self.owned:
            self.owned = False
            self.lease_error = "iNex control lease was lost"
            if not self.stopping:
                # stop() keeps going without the lease; any other call fails here.
                raise RuntimeError(self.lease_error)
        if method in TOPICS:
            if not isinstance(data, dict):
                raise RuntimeError(f"invalid iNex {method} feedback")
            self.messages[method] = (time.monotonic(), data)
            if method == JOINT:
                self.sequence += 1
            if method == PLAN and self.phase == "running":
                plan = data.get(self.plan_group, {})
                if isinstance(plan, dict) and plan.get("plan_mode") == 3 and plan.get("planner_state") == 1:
                    self.observed_running = True
        return msg

    def require_lease(self):
        if not self.owned:
            raise RuntimeError(self.lease_error or "iNex control lease is not held")

    async def rpc(self, method, params, *, lease=True, timeout=None, feedback_ack=False):
        if lease:
            self.require_lease()
        self.serial += 1
        request_id = self.serial
        await asyncio.wait_for(self.socket.send_json({"jsonrpc": "2.0", "id": request_id,
                                                      "method": method, "params": params}), self.rpc_send_timeout_s)
        deadline = time.monotonic() + (self.rpc_reply_timeout_s if timeout is None else timeout)
        while True:
            try:
                msg = await self.receive(deadline)
            except (TimeoutError, asyncio.TimeoutError) as exc:
                raise TimeoutError(f"waiting for iNex {method} reply") from exc
            if type(msg.get("id")) is not int or msg["id"] != request_id:
                continue
            reply = msg.get("result")
            if msg.get("error") is not None:
                raise InexRejected(f"iNex rejected {method}: {msg['error']}")
            if not isinstance(reply, dict):
                raise RuntimeError(f"iNex rejected {method}: {msg.get('error')}")
            for field in ("status", "reject_reason", "error_code"):
                if field in reply and _integer(reply[field], field) != 0:
                    raise InexRejected(f"iNex rejected {method}: {field}={reply[field]}", result=reply)
            # Some HMI replies omit status. Those callers verify the
            # motion result from feedback and still reject explicit errors.
            if not feedback_ack and not method.startswith("session/") and not ({"status", "error_code"} & reply.keys()):
                fields = ", ".join(sorted(reply)[:12]) or "none"
                raise RuntimeError(f"iNex {method} did not acknowledge success (result fields: {fields})")
            return reply

    async def wait_feedback(self, *, topics=TOPICS, deadline=math.inf):
        baseline = time.monotonic()
        deadline = min(deadline, baseline + FEEDBACK_TIMEOUT_S)
        while any(self.messages.get(topic, (0,))[0] < baseline for topic in topics):
            await self.receive(deadline)

    def joint_feedback(self, joints):
        return joint_values_deg(joints, "pos", self.group), joint_values_deg(joints, "vel", self.group)

    def controller_status(self):
        system = self.messages[SYSTEM][1]
        powered_mask = _integer(system.get("powered_mask"), "powered mask")
        estop = self.messages[ESTOP][1].get("estop_active")
        # iNex encodes e-stop as an integer or JSON boolean.
        emergency = int(estop) if type(estop) is bool else _integer(estop, "emergency stop")
        # A negative bitmask is invalid; its sign extension must not imply power.
        powered = powered_mask >= 0 and bool(powered_mask & (1 << self.power_bit))
        return _integer(system.get("state"), "system state"), powered, emergency

    async def sample(self, *, deadline=math.inf):
        await self.wait_feedback(deadline=deadline)
        stamp = min(self.messages[topic][0] for topic in TOPICS)
        sys, plan, joints = (self.messages[topic][1] for topic in (SYSTEM, PLAN, JOINT))
        planner = planner_state(plan, self.plan_group)
        active = global_activity(plan)
        system, powered, emergency = self.controller_status()
        robot_mode = _integer(sys.get("robot_mode"), "robot mode") if self.side == "body" else None
        angles, speeds = self.joint_feedback(joints)
        self.snapshot = {"powered": powered, "system_state": system, "planner_state": planner,
                         "global_active": active, "estop": emergency, "robot_mode": robot_mode}
        state = motion_state(system, powered, emergency, (planner,), active)
        if state == "idle" and self.phase == "paused":
            state = "paused"
        task = self.task if state != "idle" or self.observed_running else None
        reasons = []
        if emergency:
            reasons.append(f"emergency stop is active ({emergency})")
        if not powered:
            reasons.append(f"{self.group} is not powered (powered_mask={sys['powered_mask']})")
        if system != 1:
            reasons.append(f"system is not READY (state={system})")
        if active or planner not in IDLE_PLANNER_STATES:
            reasons.append(f"planner is not idle (global_active={active}, {self.plan_group}.planner_state={planner})")
        if robot_mode is not None and robot_mode not in BODY_ROBOT_MODES:
            reasons.append(f"robot_mode={robot_mode} does not allow body motion; use WholeBody(3) or BodyOnly(4)")
        return Feedback(self.sequence, stamp, angles, speeds, state, task, "; ".join(reasons) or None)

    async def ready_feedback(self, *, lease=True):
        deadline = time.monotonic() + START_READY_TIMEOUT_S
        previous_sequence = self.sequence
        stable = 0
        last_excess = None
        while (now := time.monotonic()) < deadline:
            if lease:
                self.require_lease()
                # The normal heartbeat shares the socket lock with readiness checks.
                if now - self.lease_renewed_at >= LEASE_HEARTBEAT_S:
                    await asyncio.wait_for(self.renew_lease(), deadline - now)
            try:
                sample = await self.sample(deadline=deadline)
            except (TimeoutError, asyncio.TimeoutError) as exc:
                if time.monotonic() < deadline:
                    raise RuntimeError("fresh iNex joint and safety feedback unavailable") from exc
                break
            if sample.not_ready:
                raise RuntimeError(sample.not_ready)
            if sample.state != "idle":
                raise RuntimeError(f"{self.group} is not idle in iNex")
            if time.monotonic() >= deadline:
                break
            if sample.sequence != previous_sequence + 1:
                stable = 0
            previous_sequence = sample.sequence
            axis, peak = max(enumerate(map(abs, sample.velocities_deg_s), 1), key=lambda item: item[1])
            if peak > STATIONARY_SPEED_DEG_S:
                stable = 0
                last_excess = f"Last excess was J{axis} at {peak:.3f} deg/s"
            else:
                stable += 1
                if stable == STATIONARY_SAMPLES:
                    return sample
        details = f". {last_excess}" if last_excess else ""
        raise TimeoutError(
            f"{self.group} did not report {STATIONARY_SAMPLES} consecutive stationary samples "
            f"at or below {STATIONARY_SPEED_DEG_S:g} deg/s within {START_READY_TIMEOUT_S:g} s{details}"
        )

    async def feedback(self):
        self.require_lease()
        return await self.sample()

    async def completion_feedback(self):
        sample = await self.feedback()
        if self.native is None or self.phase != "running" or sample.state != "idle":
            return sample

        # HMI can report idle with the pre-move angles while a native path runs.
        plan = await self._native_command("query", ())
        planner = _integer(plan.get("planner_state"), "native planner state")
        active = _integer(plan.get("global_active"), "native global activity")
        if planner == FAULT_PLANNER_STATE:
            raise RuntimeError(f"iNex native planner reported a fault for {self.group} ({plan['last_fault']})")
        if planner in MOVING_PLANNER_STATES or active:
            self.observed_running = self.observed_running or planner in MOVING_PLANNER_STATES
            return replace(sample, state="running", motion_id=self.task)
        if planner not in IDLE_PLANNER_STATES:
            raise RuntimeError("unknown native iNex planner state")

        # Use joint feedback collected after the controller confirms idle.
        await self._confirm_lease()
        return await self.feedback()

    async def soft_limits(self, target_side=None, *, lease=True):
        side = self.side if target_side is None else target_side
        axes = LAYOUT[side][2]
        part = HMI_PARTS[side]
        result = await self.rpc("robot/get_soft_limits", {"part": part}, lease=lease)
        if _integer(result.get("n"), "soft limit axis count") != axes:
            raise RuntimeError("invalid iNex soft limit count")
        return tuple(zip(_vector(result.get("q_min_deg"), axes), _vector(result.get("q_max_deg"), axes)))

    async def power(self, on):
        """Switch body power and wait until feedback confirms it. Never moves a joint."""
        if self.side != "body" or self.native is None:
            raise RuntimeError("power control needs the native iNex SDK and the body part")
        sample = await self.feedback()
        state = self.snapshot
        if (state["estop"] or state["system_state"] not in ((0, 1) if on else (1,))
                or state["robot_mode"] not in BODY_ROBOT_MODES
                or state["planner_state"] not in (0, 3) or state["global_active"]
                or max(map(abs, sample.velocities_deg_s)) > STATIONARY_SPEED_DEG_S):
            raise RuntimeError("body power changes need a fault-free, idle, stationary controller in "
                               f"WholeBody/BodyOnly mode ({sample.not_ready or 'not idle'})")
        await self._native_command("power", (int(bool(on)),))
        deadline = time.monotonic() + POWER_TIMEOUT_S
        while True:
            if time.monotonic() - self.lease_renewed_at >= LEASE_HEARTBEAT_S:
                await self.renew_lease()
            sample = await self.feedback()
            if self.snapshot["powered"] is bool(on):
                return sample
            if time.monotonic() >= deadline:
                raise TimeoutError(f"body power {'on' if on else 'off'} not confirmed within {POWER_TIMEOUT_S:g} s")
            await asyncio.sleep(0.1)

    async def move(self, target, velocity, cancel=None):
        try:
            await self.ready_feedback()
            if cancel is not None and cancel.is_set():
                raise RuntimeError("motion interrupted")
            await self.rpc("robot/set_motion_profile", {"part": self.part, "profile": 1})
            if self.native is None:
                if cancel is not None and cancel.is_set():
                    raise RuntimeError("motion interrupted")
                self.phase = "queue_only"
                await self.rpc("robot/load_joint_waypoints", {"part": self.part, "speed_scale": velocity / 100,
                                                               "waypoints": [{"joints": list(target), "blend_deg": 0}]})
            else:
                await self._native_command("load", (target, velocity / 100), phase="queue_only", cancel=cancel)
        except Exception as exc:
            if self.phase is None:
                raise MotionNotSubmitted(str(exc) or type(exc).__name__) from exc
            raise
        await self.ready_feedback()
        if cancel is not None and cancel.is_set():
            raise RuntimeError("motion interrupted")
        self.task = uuid4().hex  # locally correlated with one leased, single-arm queue
        self.observed_running = False
        if self.native is None:
            self.phase = "running"
            reply = await self.rpc("robot/start_joint_waypoint_path", {"part": self.part, "loop": 0})
        else:
            reply = await self._native_command("start", (), phase="running", cancel=cancel)
        if type(reply.get("motion_active")) is int and reply["motion_active"] == 1:
            self.observed_running = True
        return self.task

    async def pause(self):
        if self.phase != "running" or not self.observed_running or self.task is None:
            raise RuntimeError("no confirmed iNex waypoint path is running")
        await self.halt()
        self.phase = "paused"

    async def halt(self, *, lease=True):
        if self.native is None:
            await self.rpc("robot/halt", {"part": self.part, "brake_level": 0}, lease=lease,
                           feedback_ack=self.halt_reply_may_omit_status)
        else:
            await self._native_command("halt", (), lease=lease)

    async def resume(self):
        if self.phase != "paused" or self.task is None:
            raise RuntimeError("no paused iNex waypoint path")
        self.phase, self.observed_running = "running", False
        reply = (await self.rpc("robot/resume_joint_waypoint_path", {"part": self.part})
                 if self.native is None else await self._native_command("resume", ()))
        if type(reply.get("motion_active")) is int and reply["motion_active"] == 1:
            self.observed_running = True
        return self.task

    async def stop(self):
        """Halt, confirm standstill and clear the queue, with or without the lease.

        Stopping must still work when the lease is gone: another HMI client took
        control mid-motion, or a heartbeat failed. Halt, cancel, query and the
        standstill feedback therefore never require or renew the lease.
        """
        if self.phase is None:
            return
        self.stopping = True
        try:
            await self._stop()
        finally:
            self.stopping = False

    async def _stop(self):
        if self.phase != "queue_only":
            # A submitted start could have taken effect even if its reply was lost.
            self.phase = "stopping"
            await self.halt(lease=False)
            deadline = time.monotonic() + 4
            while True:
                sample = await self.sample()
                if sample.state in ("idle", "fault") and stationary(sample.velocities_deg_s):
                    break
                if time.monotonic() >= deadline:
                    raise TimeoutError("iNex halt did not reach standstill before cancel")
            self.phase = "queue_only"
        # Loading never starts motion. Cancel the selected queue without halting
        # a move we never started, including when the load acknowledgement is lost.
        if self.native is None:
            await self.rpc("plan/cancel", {"part": self.part}, lease=False)
        else:
            await self._native_command("cancel", (), lease=False)
            plan = await self._native_command("query", (), lease=False)
            if plan.get("queue_is_cleared") is not True:
                raise RuntimeError(f"native iNex cancel accepted but the {self.side} queue was not confirmed empty")
        self.phase = self.task = None
        self.observed_running = False


class InexJointController:
    """JointController API and shared owner for Helios iNex motion sessions.

    Arm, waist and head share one instance and one motion-session reservation.
    The head runs its PTP session on the caller's event loop.
    """

    def __init__(self, url):
        self.url = validate_url(url)
        self.native = os.environ.get("HELIOS_INEX_NATIVE_MOTION", "1") == "1"
        self._session = self._loop = self._thread = self._side = None
        self._owner = threading.Lock()

    def motion_artifacts(self):
        """Host artefacts this backend is missing; empty when motion can run."""
        return [] if not self.native else missing_motion_artifacts()

    def _reserve(self, side):
        with self._owner:
            if self._side is not None:
                raise RuntimeError(f"iNex session already in use by {self._side}")
            self._side = side

    @contextmanager
    def reserve_head(self):
        self._reserve("head")
        try:
            yield self.url
        finally:
            with self._owner:
                self._side = None

    def acquire(self, side, *, ready=True):
        if side not in PARTS:
            raise ValueError(f"unsupported waypoint part: {side}")
        self._reserve(side)
        self._loop = asyncio.new_event_loop()
        self._thread = threading.Thread(target=self._loop.run_forever, name="helios-inex", daemon=True)
        self._thread.start()

        async def open_session():
            self._session = InexSession(side)
            await self._session.open(self.url, ready=ready)
            if self.native:
                async with self._session.lock:
                    await self._session.open_native(self.url, side)

        try:
            self._wait(open_session(), 17)
        except Exception as exc:
            try:
                self.release(side)
            except Exception as release_error:
                raise exc from release_error
            raise

    def _wait(self, coroutine, timeout):
        future = asyncio.run_coroutine_threadsafe(coroutine, self._loop)
        try:
            return future.result(timeout=timeout)
        except TimeoutError:
            future.cancel()
            raise

    def _call(self, side, name, *args, timeout=6):
        if side != self._side or self._session is None:
            raise RuntimeError("selected arm does not hold the iNex session")

        async def invoke():
            async with self._session.lock:
                return await getattr(self._session, name)(*args)

        return self._wait(invoke(), timeout)

    def feedback(self, side):
        return self._call(side, "feedback")

    def completion_feedback(self, side):
        return self._call(side, "completion_feedback")

    def ready_feedback(self, side):
        return self._call(side, "ready_feedback")

    def soft_limits(self, side, target_side=None):
        return self._call(side, "soft_limits", target_side)

    def power(self, side, on):
        return self._call(side, "power", on, timeout=POWER_TIMEOUT_S + 6)

    def probe(self, side):
        """Read-only snapshot without the lease: feedback, lease owner, soft limits.

        Runs a short-lived WebSocket on the caller's thread; it never starts the
        SDK worker and never touches a held session.
        """
        async def read():
            session = InexSession(side)
            try:
                await session.open(self.url, acquire=False)
                sample = await session.sample()
                owner = await session.rpc("session/status", {}, lease=False)
                try:
                    limits = await session.soft_limits(lease=False)
                except Exception:                                   # noqa: BLE001
                    limits = None
                return sample, dict(session.snapshot), owner, limits
            finally:
                await session.close()

        async def bounded():
            return await asyncio.wait_for(read(), 5)

        return asyncio.run(bounded())

    def move(self, side, target, velocity, cancel=None):
        return self._call(side, "move", target, velocity, cancel, timeout=18)

    def pause(self, side):
        self._call(side, "pause")

    def resume(self, side):
        return self._call(side, "resume")

    def stop(self, side):
        self._call(side, "stop", timeout=30 if self.native else 15)

    def release(self, side):
        if side not in PARTS or side != self._side:
            raise RuntimeError("cannot release a different iNex session")
        try:
            if self._session is not None:
                self._wait(self._session.close(), RELEASE_WAIT_S)
        finally:
            self._loop.call_soon_threadsafe(self._loop.stop)
            self._thread.join(timeout=3)
            if not self._thread.is_alive():
                self._loop.close()
            with self._owner:
                self._session = self._loop = self._thread = self._side = None
