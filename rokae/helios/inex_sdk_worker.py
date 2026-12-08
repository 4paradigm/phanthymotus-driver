"""Process boundary for the installed iNex Python extension."""

import json
import os
from pathlib import Path
import struct
import sys

from .inex_sdk_rpc import InexSdkRpc


def serve(client, wire, side, requests, reply):
    part = InexSdkRpc._arm_part(side)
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
                    entry = struct.pack(wire.FMT_JOINT_WP_ENTRY, *([0.0] * 12), *target, 0.0)
                    data = (struct.pack("<II", part, 1) + entry + bytes(len(entry) * (wire.PLAN_MAX_WAYPOINTS - 1))
                            + struct.pack("<d", scale))
                    rpc.load_waypoints(data, timeout_ms=2000)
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
    # Keep vendor stdout out of the JSON pipe.
    output = os.fdopen(os.dup(sys.stdout.fileno()), "w", buffering=1)
    os.dup2(sys.stderr.fileno(), sys.stdout.fileno())

    def reply(message):
        print(json.dumps(message, allow_nan=False), file=output, flush=True)

    try:
        side, host = sys.argv[1:]
        os.environ["INEX_CONNECT"] = f"tcp/{host}:7447"
        os.environ["INEX_MACHINE_ID"] = Path("/opt/helios-machine-id").read_text().strip()
        from inex import Client
        import robot_wire

        serve(Client(), robot_wire, side, sys.stdin, reply)
    except Exception as exc:
        reply({"error": str(exc) or type(exc).__name__})
        os._exit(1)
    os._exit(0)


if __name__ == "__main__":
    main()
