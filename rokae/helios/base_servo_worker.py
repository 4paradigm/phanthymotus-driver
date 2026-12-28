"""One VMR speed session in the SDK interpreter. No ROS imports or reconnects."""

import json
import math
import os
import signal
import socket
import sys
import threading
import time

from rokae.helios import relative_move_worker as motion


class Health:
    """Classify each complete SDK sample once, before publishing its receipt time."""

    def __init__(self):
        self.faults = motion.Exceptions()
        self.latest = (0., None)
        self.seen = threading.Event()

    def observe(self, sample):
        self.faults.on_state(sample)
        level, codes, _ = self.faults.state
        state = None
        if level == 0:
            state = "ready"
        # The scheduler heartbeat alone is not evidence of motor wake-up.
        elif codes & (motion.WAKE_CODES - {(116, 1)}) and self.faults.blocked(waking=True) is None:
            state = "waking"
        self.latest = time.monotonic(), state
        self.seen.set()

    def __call__(self):
        stamp, state = self.latest
        return state if time.monotonic() - stamp < motion.FRESH_S else None


def request(channel, name):
    channel.send(name.encode())
    return json.loads(channel.recv(512))


def drive(nav, channel, cancel, health, max_v, max_w):
    """Pull exactly one expiring command per write. A dead parent cannot feed the base."""
    period = 1 / motion.RATE_HZ
    pull = "tick"
    started = time.monotonic()
    moved = False
    while not cancel.is_set():
        began = time.monotonic()
        packet = request(channel, pull)
        if packet is None or cancel.is_set():
            return "stopped"
        vx, wz, until, moving = packet
        if not all(math.isfinite(x) for x in packet) or not (0 <= vx <= max_v and abs(wz) <= max_w):
            return "invalid_command"
        moved = moved or moving
        state = health()
        wake_limit = motion.WAKE_S if moved else motion.WAKE_MAX_S
        if not state or (state == "waking" and time.monotonic() - started >= wake_limit):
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


def run(nav, channel, cancel, health, max_v, max_w):
    attempted = granted = False

    def acquire():
        nonlocal attempted, granted
        # Recheck the parent session, feedback and fault stream on every try.
        if not health() or not request(channel, "admit") or cancel.is_set() or not health():
            raise motion.Stopped
        attempted = True
        granted = bool(nav.set_third_speed_ctrl())
        if not granted and health() != "waking":
            raise motion.Stopped  # A generic refusal is not permission to retry.
        return granted

    try:
        motion.acquire_control(acquire, cancel, sleep=cancel.wait)
    except (motion.Stopped, TimeoutError):
        pass
    if not granted:
        return ("control_refused" if attempted else "not_admitted"), None, None
    zeroed = released = False
    try:
        reason = drive(nav, channel, cancel, health, max_v, max_w)
    except (OSError, RuntimeError, ValueError, TypeError) as exc:
        reason = type(exc).__name__
    finally:
        try:
            zeroed = bool(nav.send_third_expected_speed(twist(nav, 0., 0.)))
        finally:
            released = bool(nav.close_third_speed_ctrl())
    return reason, zeroed, released


def main(fd, host, port, max_v, max_w):
    motion.LOG_NAME = "base_servo"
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
        return "sdk_unavailable", None, None
    health = Health()
    exception.exception_state(health.observe)
    health.seen.wait(1)
    return run(nav, channel, cancel, health, float(max_v), float(max_w))


if __name__ == "__main__":
    try:
        outcome = main(*sys.argv[1:-1])
        os.write(int(sys.argv[-1]), json.dumps(outcome).encode())
    except Exception as exc:  # noqa: BLE001 - never hang in SDK teardown
        print(type(exc).__name__, file=sys.stderr, flush=True)
        os._exit(1)  # No final report means unconfirmed, even if the SDK may have stopped.
    os._exit(0)  # Vendor threads can block interpreter shutdown.
