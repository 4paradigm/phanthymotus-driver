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


def serve(client, wire, side, requests, reply):
    part = InexSdkRpc._arm_part(side)
    rpc = InexSdkRpc(client, wire)
    if client.connect(timeout_ms=2000) != 0:
        raise RuntimeError("native iNex SDK could not connect")
    servo_sequence = 0
    servo_armed = False
    try:
        reply({"ready": True})
        for line in requests:
            try:
                action, args = json.loads(line)
                client.spin_once()
                if action == "load":
                    target, scale = args
                    entry = struct.pack(wire.FMT_JOINT_WP_ENTRY, *([0.0] * 12), *target, 0.0)
                    data = (struct.pack("<II", part, 1) + entry + bytes(len(entry) * (wire.PLAN_MAX_WAYPOINTS - 1))
                            + struct.pack("<d", scale))
                    rpc.load_waypoints(data, timeout_ms=2000)
                    result = {}
                elif action in ("start", "halt", "resume"):
                    methods = {"start": rpc.start_waypoints, "halt": rpc.halt, "resume": rpc.resume_waypoints}
                    result = {"motion_active": int(methods[action](side, timeout_ms=2000).active)}
                elif action == "servo_l_mode" and not servo_armed:
                    rpc.set_servo_l(side)
                    servo_armed = True
                    result = {}
                elif action == "servo_l_idle":
                    rpc.set_servo_l(side, enabled=False)
                    servo_armed = False
                    result = {}
                elif action == "servo_l_target" and servo_armed:
                    pose, deadline = args
                    servo_sequence += 1
                    rpc.publish_servo_l(side, servo_sequence, pose, deadline)
                    result = {}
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
