"""Shared local DDS, input and operator controls for PICO consumers."""
from __future__ import annotations

import math
import xml.etree.ElementTree as ET
from pathlib import Path

from common.teleop_contract import canonical_instance


def check_loopback_profile(path: str | Path, domain: int = 42) -> None:
    """Reject missing mounts and profiles that enable non-loopback transports."""
    if int(domain) != 42:
        raise ValueError("teleop_requires_domain_42")
    try:
        root = ET.parse(str(path))
    except (OSError, ET.ParseError) as exc:
        raise ValueError("teleop_dds_profile_unavailable") from exc
    profiles = root.findall(".//{*}participant[@is_default_profile='true']/{*}rtps")
    transports = root.findall(".//{*}transport_descriptor")
    if len(profiles) == len(transports) == 1:
        rtps, transport = profiles[0], transports[0]
        ids = rtps.findall("{*}userTransports/{*}transport_id")
        addresses = transport.findall("{*}interfaceWhiteList/{*}address")
        if (
            rtps.findtext("{*}useBuiltinTransports") == "false"
            and transport.findtext("{*}type") == "UDPv4"
            and len(ids) == 1
            and ids[0].text
            and ids[0].text == transport.findtext("{*}transport_id")
            and [a.text for a in addresses] == ["127.0.0.1"]
        ):
            return
    raise ValueError("teleop_requires_loopback_profile")


def host_clock_id() -> str:
    boot_id = Path("/proc/sys/kernel/random/boot_id")
    if boot_id.is_file():
        text = boot_id.read_text(encoding="utf-8").strip()
        if text:
            return text
    return "local-host-clock"


def unique_json_pairs(pairs):
    out = {}
    for key, value in pairs:
        if key in out:
            raise ValueError("duplicate_field")
        out[key] = value
    return out


def positive_finite(value, name: str, *, lower: float = 0.0, upper: float = 1e6,
                     inclusive_lower: bool = False) -> float:
    if isinstance(value, bool) or not isinstance(value, (int, float)):
        raise ValueError(f"invalid_{name}")
    try:
        num = float(value)
    except OverflowError as exc:
        raise ValueError(f"invalid_{name}") from exc
    if not math.isfinite(num):
        raise ValueError(f"invalid_{name}")
    if inclusive_lower:
        if num < lower or num > upper:
            raise ValueError(f"invalid_{name}")
    else:
        if num <= lower or num > upper:
            raise ValueError(f"invalid_{name}")
    return num


def _button_pressed(frame: dict, side: str, button: str) -> bool:
    controls = frame.get(side, {}).get("controls")
    if not isinstance(controls, dict):
        return False
    buttons = controls.get("buttons")
    if not isinstance(buttons, dict):
        return False
    state = buttons.get(button)
    if not isinstance(state, dict):
        return False
    return state.get("available") is True and state.get("pressed") is True


def operator_controls(frame: dict) -> tuple[bool, str | None]:
    left = frame["left"]["grip"] >= 0.5
    right = frame["right"]["grip"] >= 0.5
    confirm = _button_pressed(frame, "left", "x") and _button_pressed(frame, "right", "a")
    reset = _button_pressed(frame, "left", "y") and _button_pressed(frame, "right", "b")
    released = not (left or right)
    combo = None
    if confirm or reset:
        combo = "confirm" if confirm else "reset"
        if not released or (confirm and reset):
            combo = "conflict"
    return left and right, combo


def admit_frame(frame, identity, bound_instance, bound_device, previous_identity, sequence, previous):
    """Check binding and ordering against the current session under the caller's lock."""
    if bound_instance and canonical_instance(frame["instance_id"]) != bound_instance:
        raise ValueError("input_binding_mismatch")
    if bound_device is not None and frame["device_id"] != bound_device:
        raise ValueError("device_binding_mismatch")
    if previous_identity is None:
        return True
    if identity[1] < previous_identity[1] or identity[2] < previous_identity[2]:
        raise ValueError("old_input_generation")
    if identity != previous_identity:
        return True
    if frame["sequence"] <= sequence:
        return False
    return previous is None or frame["received_monotonic_ns"] >= previous["received_monotonic_ns"]


HOLD_CONFIRM_NS = 1_000_000_000


def track_operator_hold(since, combo, stamp_ns, *, interrupted):
    """Maintain a continuous confirm/reset hold across input frames."""
    if combo not in since or interrupted:
        since.clear()
    if combo in ("confirm", "reset"):
        since.setdefault(combo, stamp_ns)


def consume_operator_hold(since, combo, stamp_ns):
    """Return the hold start and consume a completed gesture exactly once."""
    started = since.get(combo)
    confirmed = started is not None and stamp_ns - started >= HOLD_CONFIRM_NS
    if confirmed:
        since[combo] = None
    return started, confirmed
