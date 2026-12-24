"""One confirmed, finite MOVE outside the Servo command stream."""

import math
import time
from contextlib import ExitStack

from franka.fr3.servo_hand import HAND_OPEN, HAND_SPEED
from hardware import JOINT_LOWER, JOINT_MARGIN, JOINT_UPPER, NativeCommandChannelError


WORK_POSE = (0., -.6283185, 0., -2.5132741, 0., 1.8849556, 0.)
MIN_SPEED, MAX_SPEED = math.radians(.1), math.radians(10)
RESET_PROPERTIES = {
    "target_joints": {"type": "array", "items": {"type": "number"}, "minItems": 7, "maxItems": 7,
                      "default": list(WORK_POSE)},
    "speed_rad_s": {"type": "number", "minimum": MIN_SPEED, "default": .15,
                    "description": "MOVE speed in rad/s, capped at 10 degrees/s."},
    "open_gripper": {"type": "boolean", "default": True},
}


def _parameters(args):
    if args.get("confirm_motion") is not True:
        raise ValueError("reset_to_work requires confirm_motion=true")
    target = args.get("target_joints", WORK_POSE)
    if (not isinstance(target, (tuple, list)) or len(target) != 7 or
            not all(type(q) in (int, float) and lo + JOINT_MARGIN <= q <= hi - JOINT_MARGIN
                    for q, lo, hi in zip(target, JOINT_LOWER, JOINT_UPPER))):
        raise ValueError("target_joints must contain seven radians within the FR3 joint margins")
    speed = args.get("speed_rad_s", .15)
    if type(speed) not in (int, float) or not MIN_SPEED <= speed < math.inf:
        raise ValueError("speed_rad_s must be finite and at least 0.1 degrees/s")
    opening = args.get("open_gripper", True)
    if type(opening) is not bool:
        raise ValueError("open_gripper must be a boolean")
    return list(target), min(speed, MAX_SPEED), opening


def _ready(session, check):
    # A newly acquired reader connects asynchronously. Never submit on cached or stale data.
    deadline = time.monotonic() + 5
    while True:
        check()
        state = session.snapshot()
        if state.get("connected") is True:
            if state.get("control_ready") is True:
                return state
            raise RuntimeError(state.get("control_error") or "Native control is not ready")
        if time.monotonic() >= deadline:
            raise TimeoutError(state.get("error") or "No fresh reset feedback")
        time.sleep(.02)


def _wait(session, command_id, timeout, check):
    deadline = time.monotonic() + timeout + 3  # Native settling and stop margin.
    while True:
        check()
        try:
            return session.wait(command_id, timeout=.05)
        except TimeoutError:
            if time.monotonic() >= deadline:
                raise


def _stop(session, owner, command_id, *, gripper):
    if gripper:
        command_id = session.stop_gripper(owner)["command_id"]
    else:
        session.stop_motion(owner, command_id)
    stopped = session.wait(command_id, timeout=3.5)
    if (stopped.get("status") not in ("cancelled", "succeeded", "rejected") or
            (gripper and stopped.get("stop_status") != "stopped")):
        raise RuntimeError(stopped.get("error") or "no native acknowledgement")


def reset_to_work(plugin, card, selection, args, epoch):
    """Called under card.lock, only from idle or after a measured pause."""
    target, speed, opening = _parameters(args)
    ip, side = plugin._selected(selection, connect=True)
    run = card.run
    owner = run.owner if run else object()
    if run and (run.ip, run.side) != (ip, side):
        raise RuntimeError("Controller changed; stop Servo before reset")

    def check():
        if side is not None and plugin._selected(selection, connect=True) != (ip, side):
            raise RuntimeError("Controller changed during reset")
        # Stop closes this gate before waiting for card.lock.
        with plugin._lock:
            if plugin._closed or epoch != card.epoch or card.pending_halts:
                raise RuntimeError("reset_to_work cancelled")

    def fault(reason):
        if run:
            run.stop_fault, run.error = True, reason
        else:
            card.stop_error = reason
        raise RuntimeError(reason)

    def release(manager):
        try:
            manager.release(ip, owner)
        except Exception as exc:
            fault(f"Reset cleanup failed: {exc}")

    def execute(session, goal, *, timeout_s, **options):
        submit = hand.command if session is hand else arm.move
        check()
        try:
            command_id = submit(owner, goal, timeout_s=timeout_s, **options)
        except NativeCommandChannelError as exc:
            fault(f"Reset command delivery uncertain: {exc}")
        try:
            result = _wait(session, command_id, timeout_s, check)
        except Exception:
            try:
                _stop(session, owner, command_id, gripper=session is hand)
            except Exception as exc:
                fault(f"Reset stop was not confirmed: {exc}")
            raise
        # Both native MOVE implementations verify measured arrival before success.
        if result.get("status") != "succeeded":
            reason = result.get("error") or f"Reset motion {result.get('status')}"
            if result.get("status") not in ("cancelled", "rejected"):
                fault(reason)
            raise RuntimeError(reason)

    with ExitStack() as cleanup:
        if run:
            arm, hand = run.arm, run.hand
        else:
            check()
            arm = plugin._manager.acquire(ip, owner, exclusive=True, reason="servo control")
            cleanup.callback(release, plugin._manager)
            check()
            hand = plugin._hand_manager.acquire(ip, owner, exclusive=True, reason="servo control")
            cleanup.callback(release, plugin._hand_manager)
        _ready(arm, check)
        if opening:
            maximum = _ready(hand, check).get("max_width")
            if type(maximum) not in (int, float) or not HAND_OPEN <= maximum < math.inf:
                raise RuntimeError("Hand must be calibrated for the full opening before reset")
        execute(arm, target, speed_rad_s=speed, timeout_s=120)
        if opening:
            execute(hand, "set_position", width_m=HAND_OPEN, speed_m_s=HAND_SPEED, timeout_s=30)
        check()
    return dict(target_joints=target, speed_rad_s=speed, open_gripper=opening)
