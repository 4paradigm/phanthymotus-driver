"""One finite FR3 force action. The servo and contact detector live in C++."""

from contextlib import ExitStack
from dataclasses import dataclass, field
import logging
import math
import os
import threading
import time
import uuid

from common.vendor_runtime import action_schema, tool
from device import JointControlPlugin
from franka.fr3.arm_ips import mapping
from hardware import canonical_ip


log = logging.getLogger(__name__)


def _env_flag(name, default):
    raw = os.environ.get(name, "").strip().lower()
    if raw == "":
        return default
    if raw in ("1", "true"):
        return True
    if raw in ("0", "false"):
        return False
    raise ValueError(f"{name} must be true/false or 1/0")


MODES = ("press", "wipe", "handover_give", "handover_receive")
AXES = {s + axis: sign * (i + 1) for s, sign in (("+", 1), ("-", -1))
        for i, axis in enumerate("xyz")}
BOUNDS = {"timeout_s": (1, 60), "force_n": (3, 15), "travel_mm": (1, 30),
          "speed_mm_s": (1, 10), "hold_s": (.1, 15), "stroke_mm": (1, 50),
          "width_mm": (5, 75)}


class Cancelled(Exception):
    pass


class Admission(str):
    __slots__ = ()
    response_mark = "fr3_force_admitted"


@dataclass
class Action:
    mode: str
    address: str
    fields: tuple
    width: float
    id: str = field(default_factory=lambda: uuid.uuid4().hex)
    cancelled: threading.Event = field(default_factory=threading.Event)
    replied: threading.Event = field(default_factory=threading.Event)
    session: object = None
    command: str = None
    arm: object = None
    phase: str = "connecting"
    result: dict = field(default_factory=dict)


def parameters(mode, args):
    def number(key):
        return JointControlPlugin._number(args.get(key), key, *BOUNDS[key])

    def axis(key):
        value = args.get(key)
        if not isinstance(value, str) or value not in AXES:
            raise ValueError(f"Select a signed axis for {key}")
        return AXES[value]

    frame = args.get("frame")
    if frame not in ("base", "tool"):
        raise ValueError("Select base or tool frame")
    normal = axis("axis")
    tangent = 0
    force = hold = travel = stroke = speed = width = 0.
    if mode in ("press", "wipe"):
        force = number("force_n")
        travel = number("travel_mm") / 1000
        speed = number("speed_mm_s") / 1000
        if mode == "press":
            hold = number("hold_s")
        else:
            tangent = axis("wipe_axis")
            if abs(tangent) == abs(normal):
                raise ValueError("wipe_axis must be perpendicular to axis")
            stroke = number("stroke_mm") / 1000
    elif mode == "handover_receive":
        width = number("width_mm") / 1000
    return (MODES.index(mode), int(frame == "tool"), normal, tangent, force,
            hold, travel, stroke, speed, number("timeout_s")), width


def fresh(session, timestamp="captured_ns", limit_ms=120):
    sample = session.snapshot()
    stamp = sample.get(timestamp)
    if (not sample.get("connected") or not sample.get("control_ready") or
            type(stamp) is not int or not 0 <= time.monotonic_ns()-stamp <= limit_ms*1e6):
        raise RuntimeError(sample.get("control_error") or "Fresh hardware feedback required")
    return sample


def check_hand(job, hand):
    sample = fresh(hand, "sdk_received_ns", 220)
    giving = job.mode == "handover_give"
    if sample["is_grasped"] is not giving:
        raise RuntimeError("Give requires a held object; receive requires an empty Hand")
    limit = min(.080, sample["max_width"])
    width = min(limit, sample["width"] + .012) if giving else job.width
    gap = width - sample["width"] if giving else sample["width"] - width
    if not 0 < width <= limit or gap < .004:
        raise RuntimeError("Check homing, initial opening and object width")
    return width


def next_sample(job, session, timestamp="captured_ns", limit_ms=120):
    after = time.monotonic_ns()
    while True:
        if job.cancelled.is_set():
            raise Cancelled("Force action cancelled")
        sample = fresh(session, timestamp, limit_ms)
        if sample[timestamp] > after:
            return sample
        if time.monotonic_ns()-after >= limit_ms*1e6:
            raise TimeoutError("No post-command sample")
        job.cancelled.wait(.005)


def recheck_trigger(arm, trigger):
    # Require a new physical sample after the terminal event. A delayed
    # completion or a released pull must never initiate a Hand movement.
    sample = fresh(arm)
    if (trigger["phase"] != "triggered" or sample["robot_mode"] != 1
            or not 0 <= time.monotonic_ns()-trigger["trigger_ns"] <= 200_000_000):
        raise RuntimeError("Idle arm and confirmed trigger required")
    raw = sample["O_F_ext_hat_K"]
    applied = [b - v for b, v in zip(trigger["baseline_n"], raw)]
    projection = sum(x*y for x, y in zip(applied, trigger["axis_base"]))
    lateral = [x-projection*y for x, y in zip(applied, trigger["axis_base"])]
    if not (projection >= 3 and abs(projection-trigger["normal_n"]) <= 1
            and math.hypot(*applied) <= 8 and math.hypot(*lateral) <= 2
            and math.hypot(*raw[:3]) < 25 and math.hypot(*raw[3:]) < 4):
        raise RuntimeError("Handover contact no longer confirmed")


class ForceInteractPlugin:
    PREFIX = "force_interact"
    _post_completion = JointControlPlugin._post_completion

    def __init__(self, config, arm_manager, hand_manager, controller_configuration=None,
                 acp_callback=None):
        self.arms, self.hands = arm_manager, hand_manager
        self.configuration = controller_configuration
        options = config.get(self.PREFIX, {})
        self.enabled = _env_flag("FRANKA_FORCE_INTERACT_ENABLED", options.get("enabled") is True)
        self.receive = _env_flag("FRANKA_FORCE_INTERACT_ALLOW_RECEIVE", options.get("allow_receive") is True)
        self.callback = acp_callback or self._post_completion
        self.lock = threading.RLock()
        self.active = self.last = None
        self.ready = True
        self.closed = False

    def get_tools(self):
        address = "arm" if self.configuration is not None else "robot_ip"
        common = [address, "frame", "axis", "timeout_s"]
        surface = common + ["force_n", "travel_mm", "speed_mm_s"]
        axes = {"type": "string", "enum": list(AXES)}
        props = {
            address: ({"type": "string", "enum": ["left", "right"]} if address == "arm"
                      else {"type": "string", "x-sensitive": True}),
            "frame": {"type": "string", "enum": ["base", "tool"]},
            "axis": {**axes, "description": "Push direction for contact or expected human force for transfer."},
            "wipe_axis": axes,
            **{name: {"type": "number", "minimum": low, "maximum": high}
               for name, (low, high) in BOUNDS.items()},
        }
        schema = action_schema({
            "press": (surface + ["hold_s"], "Press an aligned surface, hold then retreat."),
            "wipe": (surface + ["wipe_axis", "stroke_mm"], "One straight tangential stroke under force."),
            "handover_give": (common, "Open a loaded Hand after sustained directional pull."),
            "handover_receive": (common + ["width_mm"], "Guarded fixture only. Auto-grasp at 30 N."),
            "info": ([], "Read phase, external force, last outcome and ACP status."),
            "stopmotion": ([], "Cancel the current action without opening the Hand."),
        }, props)
        schema.update({"x-completion": {"actions": list(MODES), "timeout": 110},
                       "x-resource": "arm", "x-is-dangerous": True,
                       "x-hooks": {k: {"action": "stopmotion"}
                                   for k in ("on_interrupt_motion", "on_interrupt_all")}})
        return [tool(self.PREFIX, "actuator", "FR3 force interaction at a pre-positioned pose. "
                     "Requires supervised clearance. Never put fingers between jaws.", schema)]

    def start(self):
        pass

    def stop(self):
        with self.lock:
            self.closed = True
        try:
            self._cancel()
        except Exception as exc:
            log.warning("force_interact stop_motion failed during shutdown: %s", exc)

    def response_sent(self, action_id):
        with self.lock:
            if isinstance(action_id, Admission) and self.active and self.active.id == action_id:
                self.active.replied.set()

    def _cancel(self):
        with self.lock:
            job = self.active
            if job:
                job.cancelled.set()
                target = (job.session, job.id, job.command) if job.command else None
                reply = {"state": "stopping", "action_id": job.id}
            else:
                target = None
                reply = {"state": "ready" if self.ready and not self.closed else "idle"}
        if target is not None:
            session, job_id, command_id = target
            session.stop_motion(owner=job_id, command_id=command_id)
        return reply

    def _info(self):
        job = self.active
        info = {"enabled": self.enabled, "allow_receive": self.receive, "last": self.last,
                "state": "ready" if self.ready and not self.closed else "idle"}
        if job:
            info.update(state="stopping" if job.cancelled.is_set() else "running",
                        action_id=job.id, action=job.mode, phase=job.phase)
            if job.arm:
                sample = job.arm.snapshot()
                for key in ("O_F_ext_hat_K", "force", "connected", "data_age_ms"):
                    if key in sample:
                        info[key] = sample[key]
        return info

    def dispatch(self, action, args):
        if args.get("_tool_name", self.PREFIX) != self.PREFIX:
            return None
        with self.lock:
            if action in ("stopmotion", "Stop", "stop"):
                if action == "stop":
                    self.ready = False
                cancel_needed = True
            else:
                cancel_needed = False
                if action == "info":
                    return self._info()
                if self.closed:
                    raise RuntimeError("Driver shutting down")
                if action in ("start", "config"):
                    if action == "start":
                        self.ready = True
                    return {"state": "ready" if self.ready else "idle", "topic_out": []}
                if action not in MODES:
                    return None
                if not self.enabled or (action == "handover_receive" and not self.receive):
                    raise RuntimeError("Force action disabled by driver configuration")
                if not self.ready or self.active:
                    raise RuntimeError("Start the card and finish any previous action first")
                fields, width = parameters(action, args)
                if self.configuration is None:
                    address = canonical_ip(args.get("robot_ip"))
                else:
                    side = args.get("arm")
                    if side not in ("left", "right"):
                        raise ValueError("Select left or right")
                    try:
                        address = mapping(self.configuration.snapshot()[1])[side]
                    except RuntimeError as error:
                        return {"state": "error", "code": "CONTROLLER_CONFIGURATION_NOT_READY",
                                "message": str(error)}
                job = Action(action, address, fields, width)
                self.active = job
                try:
                    threading.Thread(target=self._run, args=(job,), name="fr3-force", daemon=True).start()
                except Exception:
                    self.active = None
                    raise
                return {"state": "running", "action_id": Admission(job.id)}
        if cancel_needed:
            return self._cancel()

    @staticmethod
    def _check(job):
        if job.cancelled.is_set():
            raise Cancelled("Force action cancelled")

    def _acquire(self, job, manager, stack, *, wait_connected=True):
        self._check(job)
        session = manager.acquire(job.address, job.id)
        stack.callback(manager.release, job.address, job.id)
        session.reserve_motion(job.id)
        deadline = time.monotonic()+5
        while wait_connected and not session.snapshot().get("connected"):
            self._check(job)
            if time.monotonic() >= deadline:
                raise TimeoutError("Session not ready")
            job.cancelled.wait(.02)
        return session

    def _execute(self, job, session, phase, submit, timeout):
        with self.lock:
            self._check(job)
            job.phase, job.session = phase, session
        cmd = submit()
        with self.lock:
            job.command = cmd
            cancelled_during_submit = job.cancelled.is_set()
        stop_sent = False
        try:
            if cancelled_during_submit:
                stop_sent = True
                session.stop_motion(owner=job.id, command_id=cmd)
            if phase == "hand":
                deadline = time.monotonic()+timeout
                while True:
                    try:
                        result = session.wait(cmd, timeout=.025)
                        break
                    except TimeoutError:
                        if time.monotonic() >= deadline:
                            raise
                        sample = fresh(job.arm)
                        wrench = sample["O_F_ext_hat_K"]
                        if (sample["robot_mode"] != 1 or math.hypot(*wrench[:3]) >= 25
                                or math.hypot(*wrench[3:]) >= 4):
                            raise RuntimeError("Arm feedback unsafe during Hand movement")
            else:
                result = session.wait(cmd, timeout=timeout)
        except Exception:
            if not stop_sent:
                session.stop_motion(owner=job.id, command_id=cmd)
            raise
        finally:
            with self.lock:
                job.command = None
        if "force" in result:
            job.result["force"] = result["force"]
        if result["status"] == "cancelled":
            raise Cancelled("Backend confirmed cancellation")
        if result["status"] != "succeeded":
            raise RuntimeError(result.get("error") or "Hardware command failed")
        if cancelled_during_submit:
            job.result["cancel_requested_during_submit"] = True
            raise Cancelled("Cancelled during submit after backend completed")

    def _transfer(self, job, hand):
        next_sample(job, job.arm)

        def submit():
            width = check_hand(job, hand)
            recheck_trigger(job.arm, job.result["force"])
            giving = job.mode == "handover_give"
            return hand.command(job.id, "set_position" if giving else "grasp",
                                width_m=width, speed_m_s=.010, force_n=30,
                                epsilon_inner_m=.003, epsilon_outer_m=.003, timeout_s=10)

        self._execute(job, hand, "hand", submit, 14)
        feedback = next_sample(job, hand, "sdk_received_ns", 220)
        job.result.update(width_mm=1000*feedback["width"], is_grasped=feedback["is_grasped"])
        if feedback["is_grasped"] != (job.mode == "handover_receive"):
            raise RuntimeError("Hand did not confirm transfer")

    def _run(self, job):
        status = "error"
        try:
            with ExitStack() as stack:
                transfer = job.mode.startswith("handover_")
                # Release the moving device first on exceptional exits. During
                # contact the Hand needs a reservation, even if it connects later.
                if not transfer:
                    self._acquire(job, self.hands, stack, wait_connected=False)
                arm = self._acquire(job, self.arms, stack)
                job.arm = arm
                if transfer:
                    hand = self._acquire(job, self.hands, stack)
                    check_hand(job, hand)
                fresh(arm)
                self._execute(job, arm, "arm", lambda: arm.force_interact(job.id, job.fields),
                              job.fields[-1]+5)
                if transfer:
                    self._transfer(job, hand)
            status = "completed"
        except Cancelled as exc:
            status = "cancelled"
            job.result["error"] = str(exc)
        except Exception as exc:
            job.result["error"] = str(exc)
        job.result.update(action=job.mode, status=status)
        # Even an immediate preflight failure must remain addressable by
        # response_sent until the HTTP admission has been written.
        job.replied.wait(3)
        with self.lock:
            self.active = None
            record = {"action_id": job.id, "status": status, "result": job.result, "acp": "pending"}
            self.last = record
        for attempt in range(3):
            try:
                self.callback(job.id, status, job.result)
                with self.lock:
                    record["acp"] = "accepted"
                return
            except Exception:
                if attempt < 2:
                    time.sleep(.25*(attempt+1))
        with self.lock:
            record["acp"] = "failed"
