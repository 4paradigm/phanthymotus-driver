"""Arm worker: bind the part once and encode the seven arm axes."""

import os
import sys

from common.inex_sdk_worker import run_worker, serve_part, waypoint
from .inex_sdk_rpc import InexSdkRpc


def serve(client, wire, side, requests, reply):
    part = InexSdkRpc._arm_part(side)
    rpc = InexSdkRpc(client, wire)

    def encode(target, scale):
        return waypoint(wire, part, [0.0] * 12 + list(target), scale)

    serve_part(client, rpc, part, requests, reply, encode,
               resume=lambda: rpc.resume_waypoints(side, timeout_ms=2000))


def main():
    side, host, channel_fd = sys.argv[1:]
    return run_worker(lambda client, wire, requests, reply: serve(client, wire, side, requests, reply),
                      host, channel_fd)


if __name__ == "__main__":
    os._exit(main())
