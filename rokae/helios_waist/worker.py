"""Process boundary for the installed iNex Python extension."""

import json
import os
from pathlib import Path
import socket
import struct
import sys

from common import logsafe

from .rpc import InexBodyRpc


BODY_PART = 0
BODY_AXES = 4


def _configure_sdk_logging():
    """Silence vendor diagnostics unless an explicit debug flag is set."""
    if os.environ.get("HELIOS_INEX_DEBUG", "").lower() in ("1", "true", "yes", "on"):
        return
    os.environ["RUST_LOG"] = "off"
    try:
        import ctypes
        set_log_level = ctypes.CDLL("libinex_client.so").iox_set_loglevel
        set_log_level.argtypes = [ctypes.c_int]
        set_log_level.restype = None
        set_log_level(0)
    except Exception:
        pass


def _load_for_body(wire, target, scale):
    body = list(target) + [0.0] * (6 - len(target))
    entry = struct.pack(
        wire.FMT_JOINT_WP_ENTRY,
        *body,
        *([0.0] * 6),
        *([0.0] * 7),
        0.0,
    )
    return (
        struct.pack("<II", BODY_PART, 1)
        + entry
        + bytes(len(entry) * (wire.PLAN_MAX_WAYPOINTS - 1))
        + struct.pack("<d", scale)
    )


def serve(client, wire, requests, reply):
    rpc = InexBodyRpc(client, wire)
    if client.connect(timeout_ms=2000) != 0:
        raise RuntimeError("native iNex SDK could not connect")
    try:
        reply({"ready": True})
        for line in requests:
            try:
                action, args = json.loads(line)
                client.spin_once()
                if action == "power":
                    on, group = args
                    rpc.power(int(group), bool(on))
                    result = {}
                elif action == "load":
                    target, scale = args
                    if not isinstance(target, list) or len(target) != BODY_AXES:
                        raise ValueError("body target must have four axes")
                    rpc.load_waypoints(_load_for_body(wire, target, float(scale)), timeout_ms=2000)
                    result = {}
                elif action == "start":
                    result = rpc.start_waypoints(timeout_ms=2000)
                elif action == "halt":
                    result = rpc.halt(timeout_ms=2000)
                elif action == "cancel":
                    rpc.cancel(timeout_ms=2000)
                    result = {}
                elif action == "query":
                    plan = rpc.query(timeout_ms=2000)
                    result = {
                        "global_active": plan.global_active,
                        "planner_state": plan.planner_state,
                        "sequence": plan.sequence,
                        "waypoint_total": plan.waypoint_total,
                    }
                else:
                    raise ValueError("unsupported iNex worker operation")
                reply({"result": result})
            except Exception as exc:
                reply({"error": str(exc) or type(exc).__name__})
    finally:
        client.disconnect()


def main():
    logsafe.install()
    host, channel_fd = sys.argv[1:]
    with socket.socket(fileno=int(channel_fd)) as channel, \
            channel.makefile("r", encoding="utf-8") as requests, \
            channel.makefile("w", encoding="utf-8") as output:

        def reply(message):
            print(json.dumps(message, allow_nan=False), file=output, flush=True)

        try:
            os.environ["INEX_CONNECT"] = f"tcp/{host}:7447"
            machine_id = os.environ.get("HELIOS_MACHINE_ID_FILE", "/opt/helios-machine-id")
            os.environ["INEX_MACHINE_ID"] = Path(machine_id).read_text().strip()
            _configure_sdk_logging()
            from inex import Client
            import robot_wire

            serve(Client(), robot_wire, requests, reply)
        except Exception as exc:
            # The parent may have closed the socketpair while we were working
            # (e.g. a cancelled action). A dead peer must not produce an
            # uncaught traceback into the container log.
            try:
                reply({"error": str(exc) or type(exc).__name__})
            except (BrokenPipeError, ConnectionResetError):
                pass
            return 1
    return 0


if __name__ == "__main__":
    os._exit(main())
