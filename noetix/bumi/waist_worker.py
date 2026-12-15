"""Private SDK worker. The parent owns and terminates its persistent DDS sender."""
from __future__ import annotations

import json
import math
import select
import sys
import time


PREFIX = "BUMI_WAIST_RESULT "
WAIST_ID = 20
LIMIT_RAD = 1.57  # Shipped Bumi URDF waist bounds.


def joint_snapshot(controller):
    states = list(controller.get_joint_state())
    if len(states) != 21:
        raise ValueError("expected 21 measured joints")
    by_id = {int(state.motor_id): state for state in states}
    if set(by_id) != set(range(21)):
        raise ValueError("joint motor IDs must be unique and cover 0..20")
    positions = []
    for index in range(21):
        state = by_id[index]
        if int(state.error) != 0:
            raise ValueError(f"joint {index} reports raw error {int(state.error)}")
        position = float(state.pos)
        if not math.isfinite(position) or abs(position) > math.tau:
            raise ValueError("invalid measured joint position")
        positions.append(position)
    if abs(positions[WAIST_ID]) > LIMIT_RAD + 0.01:
        raise ValueError("measured waist angle is outside model bounds")
    return positions


def joint_commands(motor_type, held, waist_position):
    commands = []
    for index, position in enumerate(held):
        command = motor_type()
        command.motor_id = index
        command.pos = waist_position if index == WAIST_ID else position
        command.vel = 0.0
        command.tau = 0.0
        # Experimental supported-bench gains, pending robot calibration.
        command.kp = 10.0
        command.kd = 1.0
        commands.append(command)
    return commands


def move_waist(controller, motor_type, angle_deg, *, clock=time.monotonic, sleep=time.sleep,
               mode_reader=None):
    if isinstance(angle_deg, bool) or not isinstance(angle_deg, (int, float)):
        raise ValueError("invalid waist target")
    if not math.isfinite(angle_deg) or not -90 <= angle_deg <= 90:
        raise ValueError("waist target outside [-90, 90]")
    held = joint_snapshot(controller)
    # URDF z-up axis is positive-left. The task's input is positive-right.
    target = max(-LIMIT_RAD, min(LIMIT_RAD, -math.radians(angle_deg)))
    commanded = held[WAIST_ID]
    started = clock()
    reached_at = None
    sent = False
    while clock() - started < 20:
        if mode_reader is not None and mode_reader() != 0:
            raise RuntimeError("factory workmode changed during waist control")
        measured = joint_snapshot(controller)
        if any(abs(measured[i] - held[i]) > 0.15 for i in range(20)):
            raise RuntimeError("non-waist joints moved outside the supported-bench envelope")
        delta = max(-math.radians(20) * 0.02, min(math.radians(20) * 0.02, target - commanded))
        commanded += delta
        controller.set_joint(joint_commands(motor_type, held, commanded))
        sent = True
        if abs(measured[WAIST_ID] - target) <= math.radians(1) and abs(commanded - target) < 1e-8:
            if reached_at is None:
                reached_at = clock()
            if clock() - reached_at >= 0.2:
                return {"state": "completed", "angle_deg": -math.degrees(measured[WAIST_ID]),
                        "commanded_joint_rad": target, "position_verified": False,
                        "feedback_in_tolerance": True,
                        "verification_source": "SDK joint feedback", "hardware_command": sent,
                        "feedback_timestamp_source": "unavailable_in_SDK",
                        "control_scope": "all_21_joints", "holding": False,
                        "model_limit_applied": abs(math.radians(angle_deg)) > LIMIT_RAD}
        else:
            reached_at = None
        sleep(0.02)
    raise TimeoutError("waist target was not confirmed by joint feedback")


def parent_mode():
    """Require a fresh response from the high-level monitor for each write."""
    print(PREFIX + json.dumps({"state": "check_mode"}), flush=True)
    if sys.platform == "linux" and not select.select([sys.stdin], [], [], 0.25)[0]:
        raise TimeoutError("parent mode check timed out")
    if sys.stdin.readline() != "0\n":
        raise RuntimeError("parent did not confirm factory workmode")
    return 0


def main():
    try:
        request = json.loads(sys.stdin.readline())
        from lowcontrol_py import LowController, MotorCmd
        controller = LowController.instance()
        if controller.init() is not True:
            raise RuntimeError("LowController init failed")
        result = move_waist(controller, MotorCmd, request["angle_deg"], mode_reader=parent_mode)
    except Exception as exc:
        result = {"state": "error", "error": str(exc),
                  "hardware_command": None, "position_verified": False}
    print(PREFIX + json.dumps(result), flush=True)


if __name__ == "__main__":
    # A new interpreter does not inherit the bundle's atomic log writer.
    try:
        from common import logsafe
    except ImportError:
        pass  # Standalone SDK test without the packaged common module.
    else:
        logsafe.install(check_fd=False)
    main()
