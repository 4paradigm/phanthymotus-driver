"""One VMR speed session in the SDK interpreter. No ROS imports or reconnects."""

import json
import math
import os
import signal
import socket
import sys
import threading
import time

from rokae.helios.relative_move_worker import RATE_HZ, Exceptions


def request(channel, name):
    channel.send(name.encode())
    return json.loads(channel.recv(512))


def drive(nav, channel, cancel, healthy, max_v, max_w):
    """Pull exactly one expiring command per write. A dead parent cannot feed the base."""
    period = 1 / RATE_HZ
    pull = "tick"
    while not cancel.is_set():
        began = time.monotonic()
        packet = request(channel, pull)
        if packet is None or cancel.is_set():
            return "stopped"
        vx, wz, until = packet
        if not all(math.isfinite(x) for x in packet) or not (0 <= vx <= max_v and abs(wz) <= max_w):
            return "invalid_command"
        if not healthy():
            return "chassis_fault"
        cmd = twist(nav, vx, wz)
        if time.monotonic() >= until:
            return "expired"
        if cancel.is_set():
            return "stopped"
        if not nav.send_third_expected_speed(cmd):
            return "write_refused"
        pull = "ack"
        cancel.wait(max(0, period - (time.monotonic() - began)))
    return "stopped"


def twist(nav, vx, wz):
    cmd = nav.Twist()
    cmd.linear, cmd.angular = nav.Vector3(), nav.Vector3()
    cmd.linear.x, cmd.linear.y, cmd.linear.z = vx, 0., 0.
    cmd.angular.x, cmd.angular.y, cmd.angular.z = 0., 0., wz
    return cmd


def run(nav, channel, cancel, healthy, max_v, max_w):
    if cancel.is_set() or not healthy() or not request(channel, "admit") or cancel.is_set():
        return "not_admitted", None, None
    if not healthy():
        return "not_admitted", None, None
    # Never retry or brake another owner on refusal. A timeout is ambiguous.
    if not nav.set_third_speed_ctrl():
        return "control_refused", None, None
    zeroed = released = False
    try:
        reason = drive(nav, channel, cancel, healthy, max_v, max_w)
    except (OSError, RuntimeError, ValueError, TypeError) as exc:
        reason = type(exc).__name__
    finally:
        try:
            zeroed = bool(nav.send_third_expected_speed(twist(nav, 0., 0.)))
        finally:
            released = bool(nav.close_third_speed_ctrl())
    return reason, zeroed, released


def main(fd, host, port, max_v, max_w):
    channel = socket.socket(fileno=int(fd))
    channel.settimeout(0.1)
    cancel = threading.Event()
    signal.signal(signal.SIGTERM, lambda *_: cancel.set())
    try:
        from common import logsafe
        logsafe.install()
    except Exception as exc:  # noqa: BLE001 - logging must not interfere with stopping
        print("logsafe unavailable:", type(exc).__name__, file=sys.stderr, flush=True)
    import exception
    import nav
    import py_client_common as rpc

    config = rpc.ClientConfig()
    config.ip, config.port = host, int(port)
    config.connect_timeout_ms, config.call_timeout_ms = 1000, 100
    if not rpc.init_client(config) or not nav.has_nav_dev() or not exception.has_exception_dev():
        channel.send(b'["sdk_unavailable",null,null]')
        return
    faults = Exceptions()
    latest = 0.

    def observe(sample):
        nonlocal latest
        faults.on_state(sample)
        latest = time.monotonic()

    def healthy():
        return faults.blocked() is None and time.monotonic() - latest < 0.3

    exception.exception_state(observe)
    faults.seen.wait(1)
    outcome = run(nav, channel, cancel, healthy, float(max_v), float(max_w))
    channel.send(json.dumps(outcome).encode())


if __name__ == "__main__":
    try:
        main(*sys.argv[1:])
    except Exception as exc:  # noqa: BLE001 - never hang in SDK teardown
        print(type(exc).__name__, file=sys.stderr, flush=True)
        os._exit(1)  # No final report means unconfirmed, even if the SDK may have stopped.
    os._exit(0)  # Vendor threads can block interpreter shutdown.
