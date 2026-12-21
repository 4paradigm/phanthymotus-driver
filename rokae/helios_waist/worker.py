"""Body worker: four axes in the six-slot body field; no arm resume."""

import os
import sys

from common.inex_sdk_worker import run_worker, serve_part, waypoint
from .rpc import BODY_PART, InexBodyRpc


def _load_for_body(wire, target, scale):
    if not isinstance(target, (list, tuple)) or len(target) != 4:
        raise ValueError("body target must have four axes")
    return waypoint(wire, BODY_PART, list(target) + [0.0] * (2 + 6 + 7), float(scale))


def serve(client, wire, requests, reply):
    rpc = InexBodyRpc(client, wire)
    serve_part(client, rpc, BODY_PART, requests, reply,
               lambda target, scale: _load_for_body(wire, target, scale), power=rpc.power)


def main():
    host, channel_fd = sys.argv[1:]
    return run_worker(serve, host, channel_fd, allow_debug=True)


if __name__ == "__main__":
    os._exit(main())
