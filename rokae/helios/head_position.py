"""Discrete Helios-2.1 head position control through the iNex HMI."""

import asyncio
from concurrent.futures import TimeoutError as ResponseTimeout
from dataclasses import dataclass
from functools import partial
from math import ceil
import os
import threading
import time

from common.logsafe import scrub
from common.vendor_runtime import action_schema, tool
from .arm_teach import AcceptedTeachAction, core_tls_context, notify_core
from .feedback import GROUPS
from .joint_controller import (FEEDBACK_TIMEOUT_S, IDLE_PLANNER_STATES, JOINT, LEASE_HEARTBEAT_S,
                               MOVING_PLANNER_STATES, PLAN, SYSTEM, TOPICS, InexRejected, InexSession,
                               global_activity, joint_values_deg, motion_state, planner_state, stationary)
from .joint_move import LeaseReleaseUnconfirmed, RESPONSE_WAIT_S, finite


ANGLES = ("yaw", "pitch")
MOVE_ACTIONS = ("move_pos", "look_at")
MODEL_LIMITS = ((-90, 90), (-30, 40))
PRESETS = {"forward": (0, 0), "left": (45, 0), "right": (-45, 0),
           "up": (0, -20), "down": (0, 20)}
START_LIMIT_TOLERANCE_DEG = 0.5
MOTION_POLL_TIMEOUT = 0.1
MIN_MOTION_TIMEOUT_S = 20.0
STOP_CONFIRM_TIMEOUT = 3.0  # Allow braking and a fresh feedback cycle after the halt reply.
SHUTDOWN_TIMEOUT = 29.0  # One deadline for motion cleanup and ACP delivery within the 30 s service grace.
COMPLETION_OVERHEAD_S = 60  # Admission, preflight, cleanup and ACP retries.


@dataclass(frozen=True)
class HeadMotionSettings:
    speed_percent: int = 50
    target_tolerance_deg: float = 0.5
    nominal_speed_deg_s: float = 25.0  # At 100%, per PR #649. Used only for timing.
    max_motion_timeout_s: float = 60.0

    def __post_init__(self):
        if type(self.speed_percent) is not int or not 1 <= self.speed_percent <= 50:
            raise ValueError("head.speed_percent must be an integer from 1 to 50")
        if not finite(self.target_tolerance_deg) or not 0 < self.target_tolerance_deg <= 1:
            raise ValueError("head.target_tolerance_deg must be greater than 0 and at most 1")
        if not finite(self.nominal_speed_deg_s) or not 0 < self.nominal_speed_deg_s <= 25:
            raise ValueError("head.nominal_speed_deg_s must be greater than 0 and at most 25")
        if not finite(self.max_motion_timeout_s) or not MIN_MOTION_TIMEOUT_S <= self.max_motion_timeout_s <= 300:
            raise ValueError("head.max_motion_timeout_s must be from 20 to 300")

    def motion_timeout(self, travel_deg):
        # Apply the waist card's 10 s settle allowance and 2x travel estimate.
        expected = 10 + 2 * (travel_deg / self.nominal_speed_deg_s) / (self.speed_percent / 100)
        return min(self.max_motion_timeout_s, max(MIN_MOTION_TIMEOUT_S, expected))


class HeadCancelled(RuntimeError):
    """An accepted action received an operator or lifecycle cancellation."""

    release_warning: str | None = None


def error_text(error):
    return scrub(str(error) or type(error).__name__)


def target_angles(action, args):
    if action == "look_at":
        direction = args.get("target")
        if direction is None:
            direction = "forward"
        if not isinstance(direction, str) or direction not in PRESETS:
            raise ValueError("target must be forward, left, right, up, or down")
        return PRESETS[direction]
    target = tuple(0 if args.get(axis) is None else args[axis] for axis in ANGLES)
    for axis, value, (low, high) in zip(ANGLES, target, MODEL_LIMITS):
        if not finite(value) or not low <= value <= high:
            raise ValueError(f"{axis} must be a finite value from {low}° to {high}°")
    return target


class HeadPositionSession(InexSession):
    """Head PTP over the shared iNex HMI session."""

    rpc_send_timeout_s = 0.5
    rpc_reply_timeout_s = 1.5
    halt_reply_may_omit_status = True  # release() confirms braking from fresh feedback.

    def __init__(self, settings=HeadMotionSettings()):
        super().__init__("head")
        self.settings = settings
        self.submitted = False
        self.hold_requested = False

    async def acquire(self):
        await self.wait_feedback()
        # Use the PTP lease from PR #649. move() renews it with hold=True;
        # the waypoint keepalive does not carry the hold flag.
        await self.acquire_lease("Motus Helios Head Position", lease="")

    async def limits(self):
        bounds = tuple((max(low, model_low), min(high, model_high))
                       for (low, high), (model_low, model_high) in zip(await self.soft_limits(), MODEL_LIMITS))
        if any(low >= high for low, high in bounds):
            raise RuntimeError("The iNex soft limits do not overlap the model limits")
        return bounds

    def planner_feedback(self, groups):
        plan = self.messages[PLAN][1]
        # PTP feedback can omit idle partitions, unlike selected-part waypoint feedback.
        try:
            active = global_activity(plan)
            states = tuple(planner_state(plan, group) for group in groups if group in plan)
        except RuntimeError as exc:
            raise RuntimeError("iNex planner fault or unknown state") from exc
        if active not in (0, 1) or any(
            state not in IDLE_PLANNER_STATES + MOVING_PLANNER_STATES for state in states
        ):
            raise RuntimeError("iNex planner fault or unknown state")
        return active, states

    def is_moving(self):
        self.require_lease()
        now = time.monotonic()
        if any(topic not in self.messages or now - self.messages[topic][0] > FEEDBACK_TIMEOUT_S
               for topic in TOPICS):
            raise TimeoutError("iNex head feedback is missing or stale")
        system, powered, emergency = self.controller_status()
        if emergency:
            raise RuntimeError("The iNex emergency stop is active or its status is unknown")
        if not powered:
            raise RuntimeError("iNex reports that the head is not powered on")
        active, states = self.planner_feedback(("body", "left_arm", "right_arm", "head"))
        state = motion_state(system, powered, emergency, states, active)
        if state == "fault":
            raise RuntimeError(f"The iNex controller is not ready (system state {system})")
        # The HMI PTP command requires joint position profile (1).
        profile = self.messages[SYSTEM][1].get("profile")
        if type(profile) is not int or profile != 1:
            raise RuntimeError("The iNex head must be in joint position mode (profile 1)")
        return state == "running"

    def positions(self):
        joints = self.messages[JOINT][1]
        angles, speeds = self.joint_feedback(joints)
        positions = {self.group: list(angles)}
        # PTP carries the other partitions' current positions along with the head target.
        for group in GROUPS:
            if group == self.group:
                continue
            positions["body" if group == "waist" else group] = list(joint_values_deg(joints, "pos", group))
        return positions, speeds

    @staticmethod
    def check_cancel(cancel):
        if cancel.is_set():
            raise HeadCancelled("Head motion cancelled")

    async def move(self, target, cancel):
        bounds = await self.limits()
        await self.wait_feedback()
        self.check_cancel(cancel)
        self.hold_requested = True
        await self.renew_lease(hold=True)
        self.check_cancel(cancel)
        if self.is_moving():
            raise RuntimeError("The iNex planner is active")
        positions, speeds = self.positions()
        if not stationary(speeds):
            raise RuntimeError("Wait for the head to come to a stop")
        actual = positions["head"]
        if any(not low - START_LIMIT_TOLERANCE_DEG <= angle <= high + START_LIMIT_TOLERANCE_DEG
               for angle, (low, high) in zip(actual, bounds)):
            raise RuntimeError("The current head position is outside the allowed starting range")
        if any(not low <= angle <= high for angle, (low, high) in zip(target, bounds)):
            raise ValueError("The target angles exceed the iNex head soft limits")
        tolerance = self.settings.target_tolerance_deg
        travel = max(abs(a - b) for a, b in zip(actual, target))
        if travel <= tolerance:
            return actual
        timeout = self.settings.motion_timeout(travel)
        positions["head"] = list(target)
        # Once sent, a failed or missing acknowledgement can still leave the head moving.
        self.submitted = True
        reply = {}
        try:
            reply = await self.rpc("robot/start_movetojoint", {
                **positions, "part": self.part, "speed_scale": self.settings.speed_percent / 100,
            }, feedback_ack=True)
        except InexRejected as exc:
            reply = exc.result
            raise
        finally:
            active = reply.get("motion_active")
            if type(active) is int and active == 0:
                self.submitted = False
        if type(active) is not int or active != 1:
            raise RuntimeError("iNex did not confirm that head motion started")
        submitted_at = time.monotonic()
        deadline = submitted_at + timeout
        next_heartbeat = submitted_at
        while (now := time.monotonic()) < deadline:
            self.check_cancel(cancel)
            if now >= next_heartbeat:
                await self.renew_lease(hold=True)
                self.check_cancel(cancel)
                next_heartbeat = time.monotonic() + LEASE_HEARTBEAT_S
            moving = self.is_moving()
            if not moving and all(self.messages[topic][0] > submitted_at for topic in TOPICS):
                latest, speeds = self.positions()
                actual = latest["head"]
                if stationary(speeds) and all(
                    abs(a - b) <= tolerance for a, b in zip(actual, target)
                ):
                    self.submitted = False
                    return actual
            try:
                await self.receive(time.monotonic() + MOTION_POLL_TIMEOUT)
            except (TimeoutError, asyncio.TimeoutError):
                pass
        raise TimeoutError("The head did not reach the target and settle in time")

    async def confirm_standstill(self):
        deadline = time.monotonic() + STOP_CONFIRM_TIMEOUT
        while time.monotonic() < deadline:
            await self.wait_feedback(topics=(PLAN, JOINT), deadline=deadline)
            active, states = self.planner_feedback((self.plan_group,))
            # Without a head planner, require global idle before confirming standstill.
            idle = states[0] in IDLE_PLANNER_STATES if states else active == 0
            if idle:
                _, speeds = self.joint_feedback(self.messages[JOINT][1])
                if stationary(speeds):
                    return
        raise TimeoutError("iNex did not confirm that the head stopped")

    async def drop_hold(self):
        accepted = await self.send_heartbeat(hold=False)
        if self.owned and not accepted:
            raise RuntimeError("iNex did not acknowledge clearing the head motion hold")

    async def release(self):
        failures = []
        warning = None

        async def attempt(operation, description):
            try:
                await operation()
            except Exception as exc:
                failures.append(f"{description} ({error_text(exc)})")

        # Like arm and waist stop, halt the submitted part even after lease loss.
        self.stopping = True
        if self.submitted:
            await attempt(partial(self.halt, lease=False), "Head braking request failed")
        if self.owned and self.hold_requested:
            await attempt(self.drop_hold, "Failed to clear the head motion hold")
        if self.submitted:
            await attempt(self.confirm_standstill, "Head standstill unconfirmed")
        try:
            await self.release_lease()
        except LeaseReleaseUnconfirmed as exc:
            warning = f"Head control lease release unconfirmed ({error_text(exc)})"
        except Exception as exc:
            failures.append(f"Head control lease release unconfirmed ({error_text(exc)})")
        await attempt(self.close, "Failed to close the iNex session")
        if failures:
            if warning:
                failures.append(warning)
            raise RuntimeError(". ".join(failures))
        return warning


class HeliosHeadPosition:
    PREFIX = "head"

    def __init__(self, controller, *, motion_gate, completion=None, config=None):
        settings = (config or {}).get("head", {})
        if not isinstance(settings, dict):
            raise ValueError("head settings must be a mapping")
        self.motion_settings = HeadMotionSettings(**settings)
        self.control = controller
        self.motion_gate = motion_gate
        self.completion = completion
        self.condition = threading.Condition()
        self.enabled = False
        self.cancel = None
        self.pending_actions = 0
        self.last_result = None

    def get_tool(self):
        schema = action_schema({
            "move_pos": (["yaw", "pitch", "confirm_motion"], "Move the head to the specified joint angles in degrees"),
            "look_at": (["target", "confirm_motion"], "Look in a preset direction"),
            "cancel": ([], "Cancel the current head motion"),
            "status": ([], "Show the card status and the result of the last motion"),
        }, {
            **{axis: {"type": "number", "minimum": low, "maximum": high, "default": 0,
                      "description": f"{label} angle. Model limits are {low}° to {high}°."}
               for axis, (low, high), label in zip(ANGLES, MODEL_LIMITS, ("Yaw", "Pitch"))},
            "target": {"type": "string", "enum": list(PRESETS), "default": "forward",
                       "description": "Preset viewing direction"},
            "confirm_motion": {"type": "boolean", "description": "Confirm this head motion"},
        })
        for action in MOVE_ACTIONS:
            schema["x-action-params"][action]["required"] = ["confirm_motion"]
        schema["x-action-params"]["status"]["readOnly"] = True
        schema["x-completion"] = {
            "actions": list(MOVE_ACTIONS),
            "timeout": ceil(self.motion_settings.max_motion_timeout_s) + COMPLETION_OVERHEAD_S,
        }
        # Head, arm and body motions contend for the same robot-wide iNex lease.
        schema["x-resource"] = [self.PREFIX, "arm", "waist", "leg"]
        schema["x-is-dangerous"] = True
        schema["x-hooks"] = {event: {"action": "cancel"}
                             for event in ("on_interrupt_motion", "on_interrupt_all")}
        description = "Helios-2.1 two-axis head position control"
        if self.control is None:
            description += " (motion disabled)"
        return tool(self.PREFIX, "actuator", description, schema)

    def start(self):
        with self.condition:
            self.enabled = self.control is not None

    def stop(self):
        with self.condition:
            self.enabled = False
            if self.cancel is not None:
                self.cancel.set()
            return {"state": "idle"}

    def wait_for_shutdown(self, deadline):
        with self.condition:
            return self.condition.wait_for(
                lambda: self.cancel is None and self.pending_actions == 0,
                max(0, deadline - time.monotonic()),
            )

    def _cancel_motion(self):
        if self.cancel is None:
            return {"state": "ready" if self.enabled else "idle"}
        self.cancel.set()
        return {"state": "cancelling"}

    def dispatch(self, action, args):
        if action in ("info", self.PREFIX):
            return self.get_tool()
        if action == "start":
            self.start()
        if action == "stop":
            return self.stop()
        if action in ("start", "status", "cancel"):
            with self.condition:
                if action == "cancel":
                    return self._cancel_motion()
                if self.control is None:
                    return {"state": "unavailable", "reason": "HELIOS_JOINT_MOVE_ENABLED=0"}
                state = "moving" if self.cancel is not None else "ready" if self.enabled else "idle"
                result = {"state": state}
                if action == "status" and self.last_result is not None:
                    result["last_result"] = dict(self.last_result)
                return result
        if action not in MOVE_ACTIONS:
            return None
        if self.control is None:
            raise RuntimeError("Head motion is disabled (HELIOS_JOINT_MOVE_ENABLED=0)")
        if args.get("confirm_motion") is not True:
            raise ValueError("Set confirm_motion=true to confirm this head motion")
        target = target_angles(action, args)
        try:
            completion = self.completion
            if completion is None:
                endpoint = os.environ.get("AGENT_CORE_URL", "https://localhost:15678").rstrip("/")
                context = core_tls_context(endpoint)
                completion = partial(notify_core, endpoint=endpoint, context=context, tool_name=self.PREFIX)
        except ValueError as exc:
            raise ValueError("AGENT_CORE_URL must be a valid HTTPS URL") from exc
        except OSError as exc:
            raise RuntimeError(error_text(exc)) from exc
        with self.condition:
            if not self.enabled:
                raise RuntimeError("The head card is stopped")
            if not self.motion_gate.acquire(blocking=False):
                raise RuntimeError("The Helios driver is running another motion")
            admission = AcceptedTeachAction(self.PREFIX, prefix="helios-head")
            self.cancel = cancel = threading.Event()
            try:
                threading.Thread(target=self.run_action, args=(admission, target, cancel, completion),
                                 name=self.PREFIX, daemon=True).start()
            except RuntimeError:
                self.cancel = None
                self.motion_gate.release()
                raise
        return {"state": "running", "action_id": admission, "target_deg": dict(zip(ANGLES, target))}

    def response_sent(self, action_id):
        if isinstance(action_id, AcceptedTeachAction) and action_id.tool_name == self.PREFIX:
            if not action_id.written.done():
                action_id.written.set_result(None)

    def run_action(self, admission, target, cancel, completion):
        with self.condition:
            self.pending_actions += 1
        try:
            result = {"action_id": str(admission), "target_deg": dict(zip(ANGLES, target))}
            try:
                # Delay motion and terminal delivery until the MCP admission reply is written.
                try:
                    admission.written.result(timeout=RESPONSE_WAIT_S)
                except ResponseTimeout as exc:
                    raise RuntimeError("The MCP motion acceptance response was not sent in time") from exc
                details = asyncio.run(self._execute(target, cancel))
                result.update(state="completed", **details)
            except HeadCancelled as exc:
                result.update(state="cancelled")
                if exc.release_warning:
                    result["release_warning"] = exc.release_warning
            except Exception as exc:
                result.update(state="error", error=error_text(exc))
            finally:
                with self.condition:
                    self.last_result = result
                    self.cancel = None
                    self.motion_gate.release()
            # Release motion ownership promptly while keeping shutdown aware of the receipt.
            try:
                asyncio.run(completion(result))
            except Exception as exc:
                print(f"[{self.PREFIX}] ACP {admission}: {error_text(exc)}", flush=True)
        finally:
            with self.condition:
                self.pending_actions -= 1
                self.condition.notify_all()

    async def _execute(self, target, cancel):
        HeadPositionSession.check_cancel(cancel)
        with self.control.reserve_head() as url:
            return await self._move_head(url, target, cancel)

    async def _move_head(self, url, target, cancel):
        session = HeadPositionSession(self.motion_settings)
        motion_error = None
        try:
            await session.open(url, acquire=False)
            await session.acquire()
            session.check_cancel(cancel)
            actual = await session.move(target, cancel)
        except Exception as exc:
            motion_error = exc
            raise
        finally:
            try:
                warning = await session.release()
            except Exception as exc:
                if motion_error is None:
                    raise
                raise RuntimeError(f"{error_text(motion_error)}. Cleanup failed ({error_text(exc)})") from motion_error
            if warning:
                print(f"[{self.PREFIX}] {warning}", flush=True)
            if isinstance(motion_error, HeadCancelled):
                motion_error.release_warning = warning
            elif motion_error is not None and (session.submitted or warning):
                message = error_text(motion_error)
                if session.submitted:
                    message += ". Head standstill confirmed"
                if warning:
                    message += f". {warning}"
                raise RuntimeError(message) from motion_error
        details = {"actual_deg": dict(zip(ANGLES, actual))}
        if warning:
            details["release_warning"] = warning
        return details
