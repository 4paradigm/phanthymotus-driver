"""Shared worker-process IPC, logging, and teardown helpers for Tianyi 2.0 servos.

Used by both `loco_servo_process.py` and `head_servo_process.py` so framing,
child log protection, and process-group termination stay in one place.
"""

from __future__ import annotations

import json
import os
import signal
import socket
import struct
import sys
from pathlib import Path

MAX_RPC = 262144


def install_child_logging(
    worker_label: str,
    script_file: str,
    *,
    include_script_dir: bool = False,
) -> None:
    """Install atomic log writer and resolve import roots in a worker child.

    A fresh interpreter inherits file descriptors, not the parent's Python
    stream wrappers. Resolve `common/` before importing any controller code.
    Sources are nested in the repository, but the image flattens this file to
    `/work/`. Walk existing parents instead of indexing past the root.
    """
    script_path = Path(script_file).resolve()
    if include_script_dir and str(script_path.parent) not in sys.path:
        sys.path.insert(0, str(script_path.parent))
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
