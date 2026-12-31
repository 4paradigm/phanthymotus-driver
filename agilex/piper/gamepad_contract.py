"""PiPER gamepad wire contract (`data/teleop-gamepad`, no ROS or robot dependencies).

Extends the shared `motus.teleop.command/1` envelope from
`common.teleop_contract` without modifying shared files while `agilex/piper` is
the only producer and consumer in this tree.
"""
from __future__ import annotations

import copy
import json
import math

from common.teleop_contract import (
    COMMAND_SCHEMA,
    MAX_WIRE_BYTES,
    canonical_instance,
    host_clock_id,
    validate_controls,
)

__all__ = [
    "COMMAND_SCHEMA",
    "GAMEPAD_AXES",
    "GAMEPAD_BUTTONS",
    "GAMEPAD_FORMAT",
    "GAMEPAD_KIND",
    "MAX_GAMEPAD_AGE_NS",
    "MAX_WIRE_BYTES",
    "build_gamepad_input",
    "host_clock_id",
    "validate_gamepad_input",
]

GAMEPAD_KIND = "gamepad"
GAMEPAD_FORMAT = "data/teleop-gamepad"
MAX_GAMEPAD_AGE_NS = 150_000_000  # Engineering budget at 50 Hz, not a braking-distance measurement.
# PiPER consumes dpad_y for wrist alignment. Its sensor sets boost=False;
# other producers may request momentary boost alongside the Triangle toggle.
GAMEPAD_AXES = ("lx", "ly", "rx", "ry", "l2", "r2", "dpad_x", "dpad_y")
# Keep the DualSense wire baseline compatible with #937. L3/R3, Options
# and Create are reported by the sensor but do not authorize PiPER actions.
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


def _text(value, name, *, maximum=256):
    if not isinstance(value, str) or not value or len(value) > maximum:
        raise ValueError("invalid_" + name)
    return value


def _integer(value, name, *, minimum=0):
    if type(value) is not int or not minimum <= value <= (1 << 63) - 1:
        raise ValueError("invalid_" + name)
    return value


def _number(value, name, *, lower=None, upper=None):
    if type(value) not in (int, float) or not math.isfinite(value):
        raise ValueError("invalid_" + name)
    if (lower is not None and value < lower) or (upper is not None and value > upper):
        raise ValueError("invalid_" + name)
    return value


def _wire(value):
    if not isinstance(value, dict):
        raise ValueError("invalid_message")
    try:
        encoded = json.dumps(value, allow_nan=False, separators=(",", ":"))
    except (TypeError, ValueError, OverflowError) as exc:
        raise ValueError("invalid_json") from exc
    if len(encoded.encode("utf-8")) > MAX_WIRE_BYTES:
        raise ValueError("message_too_large")


def _identity(value, *, clock_id):
    _text(value.get("instance_id"), "instance_id")
    _text(value.get("device_id"), "device_id")
    if value.get("clock_id") != clock_id:
        raise ValueError("input_clock_mismatch")
    _text(clock_id, "clock_id")
    for key in ("sequence", "connection_epoch", "space_epoch", "received_monotonic_ns"):
        _integer(value.get(key), key)


def _fresh(value, now_ns, max_age_ns):
    _integer(now_ns, "now_ns")
    _integer(max_age_ns, "max_age_ns", minimum=1)
    if not 0 <= now_ns - value <= max_age_ns:
        raise ValueError("input_stale")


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
            name: {"available": True, "value": [float(_number(value, f"axis_{name}", lower=-1, upper=1))]}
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
    _wire(value)
    if value.get("schema") != COMMAND_SCHEMA or value.get("kind") != GAMEPAD_KIND:
        raise ValueError("invalid_gamepad_schema")
    if (instance_id is not None
            and canonical_instance(value.get("instance_id")) != canonical_instance(instance_id)):
        raise ValueError("input_binding_mismatch")
    _identity(value, clock_id=clock_id)
    _integer(value.get("last_event_monotonic_ns"), "last_event_monotonic_ns")
    _fresh(value["received_monotonic_ns"], now_ns, max_age_ns)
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
