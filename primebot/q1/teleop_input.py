"""Q1 teleop input admission: loopback DDS check, frame ordering and X+A / Y+B holds."""
from __future__ import annotations

import xml.etree.ElementTree as ET
from pathlib import Path

from common.teleop_contract import HOLD_CONFIRM_NS, canonical_instance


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
