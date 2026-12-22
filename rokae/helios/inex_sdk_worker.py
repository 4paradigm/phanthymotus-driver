"""Process boundary for the installed iNex Python extension."""

import ctypes
import json
import os
from pathlib import Path
import socket
import struct
import sys

from common import logsafe

from .inex_sdk_rpc import InexSdkRpc


#: Body iNex power group (the four-axis waist); arms are not powered from here.
BODY_POWER_GROUP = 3


def waypoint_entry(wire, side, target):
    """One joint waypoint: six body slots, six unused slots, seven arm slots, blend."""
    if side == "body":
        if len(target) != 4:
            raise ValueError("body target must have four axes")
        return struct.pack(wire.FMT_JOINT_WP_ENTRY, *target, *([0.0] * 15), 0.0)
    if len(target) != 7:
        raise ValueError("arm target must have seven axes")
    return struct.pack(wire.FMT_JOINT_WP_ENTRY, *([0.0] * 12), *target, 0.0)


def serve(client, wire, side, requests, reply):
    part = InexSdkRpc.part_id(side)
    rpc = InexSdkRpc(client, wire)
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
                    entry = waypoint_entry(wire, side, target)
                    data = (struct.pack("<II", part, 1) + entry + bytes(len(entry) * (wire.PLAN_MAX_WAYPOINTS - 1))
                            + struct.pack("<d", scale))
                    rpc.load_waypoints(data, timeout_ms=2000)
                    result = {}
                elif action == "power" and side == "body":
                    rpc.power(bool(args[0]), BODY_POWER_GROUP)
                    result = {}
                elif action in ("start", "halt", "resume"):
                    methods = {"start": rpc.start_waypoints, "halt": rpc.halt, "resume": rpc.resume_waypoints}
                    result = {"motion_active": int(methods[action](side, timeout_ms=2000).active)}
                elif action == "cancel":
                    rpc.cancel_waypoints(side, timeout_ms=2000)
                    result = {}
                elif action == "query":
                    plan = rpc.query_plan(side, timeout_ms=2000)
                    result = {
                        "queue_is_cleared": plan.queue_is_cleared,
                        "sequence": plan.sequence,
                        "planner_state": plan.planner_state,
                        "global_active": plan.global_active,
                        "last_fault": plan.last_fault,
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
    side, host, channel_fd = sys.argv[1:]
    with socket.socket(fileno=int(channel_fd)) as channel, \
            channel.makefile("r", encoding="utf-8") as requests, \
            channel.makefile("w", encoding="utf-8") as output:

        def reply(message):
            print(json.dumps(message, allow_nan=False), file=output, flush=True)

        try:
            os.environ["INEX_CONNECT"] = f"tcp/{host}:7447"
            os.environ["INEX_MACHINE_ID"] = Path("/opt/helios-inex-config/machine_id").read_text().strip()
            os.environ["RUST_LOG"] = "off"
            from inex import Client
            import robot_wire

            # The SDK bundles iceoryx. Configure its C logger before Client initializes it.
            set_log_level = ctypes.CDLL("libinex_client.so").iox_set_loglevel
            set_log_level.argtypes = [ctypes.c_int]
            set_log_level.restype = None
            set_log_level(0)  # Iceoryx_LogLevel_Off
            serve(Client(), robot_wire, side, requests, reply)
        except (BrokenPipeError, ConnectionResetError):
            return 1
        except Exception as exc:
            reply({"error": str(exc) or type(exc).__name__})
            return 1
    return 0


if __name__ == "__main__":
    os._exit(main())
