"""PiPER's same-host gamepad wire adapter. No hardware or ROS imports."""
import copy
import json

from common.teleop_contract import (
    COMMAND_SCHEMA, MAX_WIRE_BYTES, canonical_instance, host_clock_id, validate_controls,
)

GAMEPAD_KIND = "gamepad"
GAMEPAD_FORMAT = "data/teleop-gamepad"
GAMEPAD_TOPIC = "/piper/gamepad"
MAX_GAMEPAD_AGE_NS = 150_000_000  # Engineering budget at 50 Hz, not a braking-distance measurement.
GAMEPAD_AXES = ("lx", "ly", "rx", "ry", "l2", "r2", "dpad_x", "dpad_y")
GAMEPAD_BUTTONS = (
    "cross",
    "circle",
    "triangle",
    "square",
    "l1",
    "r1",
    "l3",
    "r3",
    "options",
    "create",
    "ps",
)


def build_gamepad_input(
    *,
    instance_id,
    device_id,
    clock_id,
    sequence,
    connection_epoch,
    received_monotonic_ns,
    last_event_monotonic_ns,
    connected,
    active,
    deadman_left,
    deadman_right,
    boost,
    axes,
    buttons,
    space_epoch=0,
):
    """Build a `motus.teleop.command/1` (`kind: "gamepad"`) payload."""
    if not isinstance(axes, dict) or not isinstance(buttons, dict):
        raise ValueError("invalid_gamepad_controls")
    controls = {
        "axes": {
            name: {"available": True, "value": [value]}
            for name, value in axes.items()
        },
        "buttons": {
            name: {"available": True, "pressed": pressed}
            for name, pressed in buttons.items()
        },
    }
    frame = {
        "schema": COMMAND_SCHEMA,
        "kind": GAMEPAD_KIND,
        "instance_id": instance_id,
        "device_id": device_id,
        "clock_id": clock_id,
        "sequence": sequence,
        "connection_epoch": connection_epoch,
        "space_epoch": space_epoch,
        "received_monotonic_ns": received_monotonic_ns,
        "last_event_monotonic_ns": last_event_monotonic_ns,
        "connected": connected,
        "active": active,
        "deadman_left": deadman_left,
        "deadman_right": deadman_right,
        "boost": boost,
        "controls": controls,
    }
    # Validate at the sample timestamp; consumers still check age against their own clock.
    return validate_gamepad_input(frame, clock_id=clock_id, now_ns=received_monotonic_ns)


def validate_gamepad_input(value, *, clock_id, now_ns, instance_id=None,
                           max_age_ns=MAX_GAMEPAD_AGE_NS):
    """Require the gamepad baseline and retain validated optional controls."""
    if not isinstance(value, dict):
        raise ValueError("invalid_message")
    if len(json.dumps(value, allow_nan=False, separators=(',', ':')).encode()) > MAX_WIRE_BYTES:
        raise ValueError("message_too_large")
    if value.get("schema") != COMMAND_SCHEMA or value.get("kind") != GAMEPAD_KIND:
        raise ValueError("invalid_gamepad_schema")
    if (instance_id is not None
            and canonical_instance(value.get("instance_id")) != canonical_instance(instance_id)):
        raise ValueError("input_binding_mismatch")
    for key in ("instance_id", "device_id", "clock_id"):
        text = value.get(key)
        if not isinstance(text, str) or not 0 < len(text) <= 256:
            raise ValueError("invalid_" + key)
    if value["clock_id"] != clock_id:
        raise ValueError("input_clock_mismatch")
    for key in ("sequence", "space_epoch", "connection_epoch", "received_monotonic_ns",
                "last_event_monotonic_ns"):
        if type(value.get(key)) is not int or not 0 <= value[key] < 2**63:
            raise ValueError("invalid_" + key)
    if (type(now_ns) is not int or not 0 <= now_ns < 2**63
            or type(max_age_ns) is not int or not 0 < max_age_ns < 2**63
            or not 0 <= now_ns - value["received_monotonic_ns"] <= max_age_ns):
        raise ValueError("input_stale")
    for flag in ("connected", "active", "deadman_left", "deadman_right", "boost"):
        if type(value.get(flag)) is not bool:
            raise ValueError("invalid_" + flag)
    controls = validate_controls(value.get("controls"))
    axes = controls.get("axes", {})
    buttons = controls.get("buttons", {})
    if not set(GAMEPAD_AXES).issubset(axes):
        raise ValueError("invalid_gamepad_axes")
    for name in GAMEPAD_AXES:
        entry = axes[name]
        if entry["available"] is not True:
            raise ValueError("invalid_gamepad_axes")
        vec = entry["value"]
        if len(vec) != 1:
            raise ValueError("invalid_gamepad_axes")
        val = vec[0]
        if name in ("l2", "r2") and not 0.0 <= val <= 1.0:
            raise ValueError("invalid_trigger_range")
        if name in ("dpad_x", "dpad_y") and val not in (-1, 0, 1):
            raise ValueError("invalid_dpad_value")
    if not set(GAMEPAD_BUTTONS).issubset(buttons):
        raise ValueError("invalid_gamepad_buttons")
    for name in GAMEPAD_BUTTONS:
        entry = buttons[name]
        if entry["available"] is not True or type(entry.get("pressed")) is not bool:
            raise ValueError("invalid_gamepad_buttons")
    return copy.deepcopy(value)
