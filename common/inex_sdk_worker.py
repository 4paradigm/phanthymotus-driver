"""Process boundary for the installed iNex Python extension."""

import ctypes
import json
import os
from pathlib import Path
import socket
import struct

from common import logsafe


def waypoint(wire, part, fields, scale):
    entry = struct.pack(wire.FMT_JOINT_WP_ENTRY, *fields, 0.0)
    return (struct.pack("<II", part, 1) + entry + bytes(len(entry) * (wire.PLAN_MAX_WAYPOINTS - 1))
            + struct.pack("<d", scale))


def serve_part(client, rpc, part, requests, reply, encode, *, resume=None, power=None):
    if client.connect(timeout_ms=2000) != 0:
        raise RuntimeError("native iNex SDK could not connect")
    try:
        reply({"ready": True})
        for line in requests:
            try:
                action, args = json.loads(line)
                client.spin_once()
                if action == "load":
                    target, scale = args
                    data = encode(target, scale)
                    rpc.load_waypoints(data, timeout_ms=2000)
                    result = {}
                elif action in ("start", "halt"):
                    method = rpc.start_part if action == "start" else rpc.halt_part
                    motion = method(part, timeout_ms=2000)
                    result = {"motion_active": int(motion.active)}
                    if part == 0:
                        result["mode"] = motion.mode
                elif action == "resume" and resume is not None:
                    result = {"motion_active": int(resume().active)}
                elif action == "power" and power is not None:
                    on, group = args
                    power(int(group), bool(on))
                    result = {}
                elif action == "cancel":
                    rpc.cancel_part(part, timeout_ms=2000)
                    result = {}
                elif action == "query":
                    plan = rpc.query_part(part, timeout_ms=2000)
                    result = {
                        "sequence": plan.sequence,
                        "planner_state": plan.planner_state,
                        "global_active": plan.global_active,
                    }
                    if part == 0:
                        result["waypoint_total"] = plan.waypoint_total
                    else:
                        result.update(queue_is_cleared=plan.queue_is_cleared, last_fault=plan.last_fault)
                else:
                    raise ValueError("unsupported iNex worker operation")
                reply({"result": result})
            except Exception as exc:
                reply({"error": str(exc) or type(exc).__name__})
    finally:
        client.disconnect()


def run_worker(serve, host, channel_fd, *, allow_debug=False):
    logsafe.install()
    with socket.socket(fileno=int(channel_fd)) as channel, \
            channel.makefile("r", encoding="utf-8") as requests, \
            channel.makefile("w", encoding="utf-8") as output:

        def reply(message):
            print(json.dumps(message, allow_nan=False), file=output, flush=True)

        try:
            os.environ["INEX_CONNECT"] = f"tcp/{host}:7447"
            path = os.environ.get("HELIOS_MACHINE_ID_FILE", "/opt/helios-inex-config/machine_id")
            os.environ["INEX_MACHINE_ID"] = Path(path).read_text().strip()
            debug = allow_debug and os.environ.get("HELIOS_INEX_DEBUG", "").lower() in ("1", "true", "yes", "on")
            if not debug:
                os.environ["RUST_LOG"] = "off"
            from inex import Client
            import robot_wire

            # The SDK bundles iceoryx. Configure its C logger before Client initializes it.
            if not debug:
                try:
                    set_log_level = ctypes.CDLL("libinex_client.so").iox_set_loglevel
                    set_log_level.argtypes = [ctypes.c_int]
                    set_log_level.restype = None
                    set_log_level(0)
                except (OSError, AttributeError):
                    if not allow_debug:
                        raise
            serve(Client(), robot_wire, requests, reply)
        except (BrokenPipeError, ConnectionResetError):
            return 1
        except Exception as exc:
            try:
                reply({"error": str(exc) or type(exc).__name__})
            except (BrokenPipeError, ConnectionResetError):
                pass
            return 1
    return 0
