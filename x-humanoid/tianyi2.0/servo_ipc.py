"""Shared input rules and worker-process IPC for Tianyi 2.0 servos.

Keep input validation identical in the bundle and its isolated workers.
"""

from __future__ import annotations

import json
import os
import re
import signal
import socket
import struct
import sys
from pathlib import Path

MAX_RPC = 262144
VELOCITY_FORMATS = {"base": "control/velocity", "head": "control/head_velocity"}

# Retire only after Core #562 and driver #1082 are deployed together,
# every supported producer and relay preserves mandatory per-frame targets,
# and the canvas rejects mismatched wires even after a topic/source rename.
LEGACY_NAVI_PRIMARY = "mcp__actucore__navi"
LEGACY_NAVI_HEAD = "mcp__actucore__navi_head"
LEGACY_WRONG_SUFFIX = {"base": "/head_cmd", "head": "/navi/cmd"}


def next_stamp_ms(now: float) -> int:
    """An inclusive sink minimum must exclude the transition millisecond."""
    return int(now * 1000) + 1


def validated_input_topic(args: dict, *, resource: str) -> str:
    """Core may send both the first topic and the complete wiring list."""
    expected = VELOCITY_FORMATS[resource]
    topic = args.get("input_topic")
    if "input_topics" in args:
        topics = args["input_topics"]
        if not isinstance(topics, list) or len(topics) != 1:
            raise ValueError(f"input_topics 必须只包含一路 {expected}")
        if "input_topic" in args and topic != topics[0]:
            raise ValueError("input_topic 与 input_topics 不一致")
        topic = topics[0]
    if not isinstance(topic, str) or not topic.strip():
        raise ValueError(f"input_topic 必填，请连接一路 {expected}")
    topic = topic.strip()
    if not re.fullmatch(r"(?:/[A-Za-z_][A-Za-z0-9_]*)+", topic):
        raise ValueError("input_topic 必须是绝对 ROS 话题名")
    suffix = LEGACY_WRONG_SUFFIX[resource]
    if topic.endswith(suffix):
        raise ValueError(f"input_topic 不能接 {suffix}，请连接 {expected}")
    return topic


def velocity_stream_problem(command, descriptor: dict, *, resource: str) -> str | None:
    """Check every declared target, including between descriptor echoes."""
    if not isinstance(command, dict):
        return "velocity command must be an object"
    expected = VELOCITY_FORMATS[resource]
    source = command.get("source")
    if resource == "base" and source == LEGACY_NAVI_HEAD:
        return "Navi head_cmd cannot drive the chassis"
    # Port 0 yaw can drive either actuator. Never infer a head target from
    # the source name or a previous descriptor echo on the same topic.
    if resource == "head" and source == LEGACY_NAVI_PRIMARY and (
            command.get("format") != expected or command.get("resource") != resource):
        return "ambiguous or chassis Navi cmd cannot drive the head; connect head_cmd"
    echo = command.get("control_interface", {})
    if not isinstance(echo, dict):
        return "control_interface must be an object"
    for key in ("control_interface", "mode", "dof", "joint_names"):
        if key in echo and echo[key] != descriptor[key]:
            return f"control_interface.{key} conflicts with {resource} twist"
    frame = descriptor["frame"]
    for prefix, fields in (("", command), ("control_interface.", echo)):
        if fields.get("format", expected) != expected:
            return f"{prefix}format must be {expected}"
        if fields.get("resource", resource) != resource:
            return f"{prefix}resource must target {resource}"
        for key in ("frame", "frame_id"):
            if key not in fields or fields[key] == frame:
                continue
            if resource == "base" and not prefix and key == "frame" and fields[key] == "body":
                continue  # Legacy top-level alias for the chassis only.
            return f"{prefix}{key} must match {frame}"
        groups = fields.get("groups", [])
        if not isinstance(groups, list):
            return f"{prefix}groups must be a list"
        for index, group in enumerate(groups):
            if (not isinstance(group, dict) or group.get("resource", resource) != resource
                    or group.get("format", expected) != expected
                    or group.get("frame", frame) != frame or group.get("frame_id", frame) != frame):
                return f"{prefix}groups[{index}] must target {resource}"
        units = fields.get("units", {})
        if not isinstance(units, dict):
            return f"{prefix}units must be an object"
        for key, unit in descriptor["units"].items():
            if key in units and units[key] != unit:
                return f"{prefix}units.{key} must be {unit}"
    return None


def install_child_logging(
    worker_label: str,
    script_file: str,
) -> None:
    """Install atomic log writer and resolve import roots in a worker child.

    A fresh interpreter inherits file descriptors, not the parent's Python
    stream wrappers. Resolve `common/` before importing any controller code.
    Sources are nested in the repository, but the image flattens this file to
    `/work/`. Walk existing parents instead of indexing past the root.
    """
    script_path = Path(script_file).resolve()
    for source_root in script_path.parents:
        if (source_root / "common" / "logsafe.py").is_file():
            if str(source_root) not in sys.path:
                sys.path.insert(0, str(source_root))
            break
    try:
        from common import logsafe
        logsafe.install(check_fd=False)
    except ImportError as exc:
        sys.stderr.write(
            f"[{worker_label}] logsafe unavailable ({exc}); stdout unprotected\n"
        )


def send_packet(
    channel: socket.socket,
    value: dict,
    *,
    max_bytes: int = MAX_RPC,
) -> None:
    data = json.dumps(value, allow_nan=False).encode("utf-8")
    if len(data) > max_bytes:
        raise ValueError("control RPC exceeds size limit")
    channel.sendall(struct.pack("!I", len(data)) + data)


def recv_exact(channel: socket.socket, count: int) -> bytes:
    chunks = bytearray()
    while len(chunks) < count:
        part = channel.recv(count - len(chunks))
        if not part:
            raise EOFError("control channel closed")
        chunks.extend(part)
    return bytes(chunks)


def recv_packet(
    channel: socket.socket,
    *,
    max_bytes: int = MAX_RPC,
) -> dict:
    (size,) = struct.unpack("!I", recv_exact(channel, 4))
    if size > max_bytes:
        raise ValueError("control RPC exceeds size limit")
    return json.loads(recv_exact(channel, size).decode("utf-8"))


def terminate_process_group(
    process,
    *,
    wait_timeout_s: float | None = None,
) -> bool:
    """Kill the worker's owned process group; returns True if the whole group was targeted."""
    if process is None:
        return True
    group_targeted = True
    try:
        os.killpg(process.pid, signal.SIGKILL)
    except ProcessLookupError:
        pass  # No remaining member of this owned group.
    except OSError:
        group_targeted = False
        try:
            process.kill()
        except OSError:
            pass
    if wait_timeout_s is not None:
        try:
            process.wait(timeout=wait_timeout_s)
        except Exception:
            pass
    return group_targeted
