"""Q5 card call argument normalization and shared READY->ACTIVE contract."""

from __future__ import annotations

import threading
import time

try:
    from std_srvs.srv import Trigger
except Exception:
    Trigger = None


# Visibility for older CONFIG_PATH mounts. Never insert an approval or
# enabled flag into the deployment configuration passed to a plugin.
DEFAULT_VISIBLE_CARDS = frozenset({"loco_servo"})
DEFAULT_SERVO_SOURCE = "mcp__actucore__navi"

# Publisher creation and discovery must agree on the sole cmd_vel writer.
BASE_DRIVE_PUBLISHER_NODE = "q5_base_drive_subproc"


def prepare_call_args(tool_def: dict, args: dict) -> dict:
    """Return the user-provided parameters without adding hidden approvals."""
    del tool_def
    return dict(args)


def q5_active_status(client) -> dict:
    """Read the Q5 FSM evidence required before a physical command."""
    reader = getattr(client, "sensor_snapshot", None)
    if not callable(reader):
        return {"available": False, "fresh": False, "state": None,
                "state_label": "UNAVAILABLE", "source": "/xbot_state"}
    try:
        raw = reader("robot_status") or {}
    except Exception:
        raw = {}
    state = raw.get("state")
    labels = {0: "INIT", 1: "SELF_TEST", 2: "IDLE", 3: "READY", 4: "ACTIVE",
              5: "SHUTDOWN", 6: "OTA", 7: "E_STOP", -1: "ERROR"}
    return {
        "available": bool(raw.get("available", False)),
        "fresh": bool(raw.get("fresh", False)),
        "state": state,
        "state_label": labels.get(state, "UNKNOWN"),
        "source": "/xbot_state",
    }


Q5_CONTROL_READY_STATES = (3, 4)


def q5_is_control_ready(client) -> tuple[bool, dict]:
    """Allow commands only when the fresh Q5 FSM reports READY or ACTIVE."""
    status = q5_active_status(client)
    status["control_ready_states"] = list(Q5_CONTROL_READY_STATES)
    return bool(status["available"] and status["fresh"] and
                status["state"] in Q5_CONTROL_READY_STATES), status


# Compatibility alias for cards that have not yet adopted the clearer name.
q5_is_active = q5_is_control_ready


def _contract_failure(code: str, message: str, **details) -> dict:
    return {"ok": False, "code": code, "message": message, "details": details}


def _wait_future(future, timeout_s: float, stop_event: threading.Event | None = None):
    deadline = time.monotonic() + timeout_s
    while not future.done() and time.monotonic() < deadline:
        if stop_event is not None:
            if stop_event.wait(0.02):
                return None
        else:
            time.sleep(0.02)
    return future.result() if future.done() else None


def q5_ensure_active(
    client,
    node=None,
    activate_client=None,
    stop_event: threading.Event | None = None,
) -> tuple[object | None, dict | None]:
    """Transition Q5 from READY(3) to ACTIVE(4) via /activate_service without moving arms.

    Returns (activate_client, error_dict_or_None) so callers can cache the ROS2
    service client across invocations and abort promptly when stop_event is set.
    """
    if stop_event is not None and stop_event.is_set():
        return activate_client, _contract_failure("CANCELLED", "Q5 activation cancelled before start")

    fsm = q5_active_status(client)
    if fsm.get("fresh") and fsm.get("state") == 4:
        return activate_client, None

    if activate_client is None and node is not None and Trigger is not None:
        activate_client = node.create_client(Trigger, "/activate_service")
    if activate_client is None or not activate_client.wait_for_service(timeout_sec=5.0):
        if stop_event is not None and stop_event.is_set():
            return activate_client, _contract_failure("CANCELLED", "Q5 activation cancelled")
        return activate_client, _contract_failure(
            "Q5_FSM_NOT_ACTIVE",
            "Q5 must be ACTIVE (or /activate_service available from READY) before motion",
            q5_fsm=fsm,
        )

    if stop_event is not None and stop_event.is_set():
        return activate_client, _contract_failure("CANCELLED", "Q5 activation cancelled")

    req = Trigger.Request() if Trigger is not None else None
    response = _wait_future(activate_client.call_async(req), 15.0, stop_event)
    if stop_event is not None and stop_event.is_set():
        return activate_client, _contract_failure("CANCELLED", "Q5 activation cancelled")
    if response is None or not getattr(response, "success", False):
        return activate_client, _contract_failure(
            "ACTIVATE_FAILED",
            "Q5 /activate_service did not confirm activation",
            activation_message=getattr(response, "message", "timeout") if response else "timeout",
            q5_fsm=fsm,
        )

    for _ in range(20):
        if stop_event is not None and stop_event.is_set():
            return activate_client, _contract_failure("CANCELLED", "Q5 activation cancelled")
        fsm = q5_active_status(client)
        if fsm.get("fresh") and fsm.get("state") == 4 and bool(client.snapshot().get("fresh", False)):
            return activate_client, None
        if stop_event is not None:
            if stop_event.wait(0.25):
                return activate_client, _contract_failure("CANCELLED", "Q5 activation cancelled")
        else:
            time.sleep(0.25)

    return activate_client, _contract_failure(
        "ACTIVATE_TIMEOUT",
        "Q5 did not reach ACTIVE with fresh /joint_states",
        q5_fsm=fsm,
    )
