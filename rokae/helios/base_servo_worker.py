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

    def __init__(self, resting=None):
        self.faults = motion.Exceptions(resting)
        self.saw_level_zero = False
        self.latest = (0., None)
        self.seen = threading.Event()

    def observe(self, sample):
        self.faults.on_state(sample)
        level, codes, _ = self.faults.state
        state = None
        if level == 0:
            self.saw_level_zero = True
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


def measured(stats, key, call, *args):
    started = time.monotonic()
    try:
        return call(*args)
    finally:
        elapsed = (time.monotonic() - started) * 1000
        stats[key] = max(stats.get(key, 0), elapsed)


def acknowledged(reply):
    # The pinned VMR nav binding documents true for bind, write and unbind.
    # A numeric status must not clear the interlock, including in stop_only.
    return reply is True


def drive(nav, channel, cancel, health, max_v, max_w, stats, timeout_ms):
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
        cmd = motion.twist(nav, vx, 0., wz)
        if time.monotonic() >= until:
            return "command_expired"
        if cancel.is_set():
            return "stopped"
        if not acknowledged(measured(stats, "write", nav.send_third_expected_speed, cmd)):
            return "write_refused"
        stats["writes"] += 1
        # A late return must go straight to zero/release, never a catch-up write.
        if stats["write"] >= timeout_ms:
            return "write_timeout"
        if time.monotonic() >= until:
            return "command_expired"
        pull = "ack"
        cancel.wait(max(0, period - (time.monotonic() - began)))
    return "stopped"


def run(nav, channel, cancel, health, max_v, max_w, *, stats=None, timeout_ms=100):
    if stats is None:
        stats = {}
    stats["writes"] = 0
    attempted = granted = uncertain = False

    def acquire():
        nonlocal attempted, granted, uncertain
        # Recheck the parent session, feedback and fault stream on every try.
        if not health() or not request(channel, "admit") or cancel.is_set() or not health():
            raise motion.Stopped
        attempted = True
        # Only an explicit refusal permits a wake retry. An exception may
        # follow a successful bind, so clean up on this client without driving.
        try:
            reply = measured(stats, "acquire", nav.set_third_speed_ctrl)
        except Exception:  # noqa: BLE001 - the vendor binding has no common RPC exception type
            reply = None
        if type(reply) is not bool:
            uncertain = True
            raise motion.Stopped
        granted = reply
        if not granted and health() != "waking":
            raise motion.Stopped  # A generic refusal is not permission to retry.
        return granted

    try:
        motion.acquire_control(acquire, cancel, sleep=cancel.wait)
    except (motion.Stopped, TimeoutError):
        pass
    if not granted and not uncertain:
        # No grant and no lost reply. Do not brake another controller.
        return ("control_refused" if attempted else "not_admitted"), None, None
    try:
        reason = "acquire_error" if uncertain else drive(
            nav, channel, cancel, health, max_v, max_w, stats, timeout_ms)
    except Exception as exc:  # noqa: BLE001 - report SDK errors after attempting both stop calls
        reason = type(exc).__name__
    finally:
        try:
            zero = motion.twist(nav, 0., 0., 0.)
            zeroed = acknowledged(measured(stats, "zero", nav.send_third_expected_speed, zero))
        except Exception:  # noqa: BLE001 - preserve the independent release receipt
            zeroed = None
        try:
            released = acknowledged(measured(stats, "release", nav.close_third_speed_ctrl))
        except Exception:  # noqa: BLE001 - unknown is distinct from an explicit refusal
            released = None
    return reason, zeroed, released


def main(fd, host, port, max_v, max_w, timeout_ms):
    motion.LOG_NAME = "base_servo"
    channel = socket.socket(fileno=int(fd))
    # Wait at most one 10 Hz Navi period for the parent. On timeout the
    # loop exits to zero/release instead of replaying the last command.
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
    # VMR exposes one client-wide timeout. Never give streaming writes the
    # multi-second stop_only budget, or swap clients while holding control.
    timeout_ms = int(timeout_ms)
    if not 0 < timeout_ms <= 100:
        raise ValueError("invalid live RPC budget")
    config.connect_timeout_ms, config.call_timeout_ms = 3000, timeout_ms
    if not rpc.init_client(config) or not nav.has_nav_dev() or not exception.has_exception_dev():
        return "sdk_unavailable", None, None, None, {}
    health = Health(motion.carried_resting())
    exception.exception_state(health.observe)
    health.seen.wait(1)
    stats = {}
    result = run(nav, channel, cancel, health, float(max_v), float(max_w), stats=stats, timeout_ms=timeout_ms)
    # Never pass a previous worker's notices on as a new observation.
    resting = health.faults.resting() if health.saw_level_zero else None
    return (*result, resting, stats)


if __name__ == "__main__":
    try:
        if sys.argv[1] == "stop_only":
            _, _, host, port, result_fd = sys.argv
            motion.LOG_NAME = "base_servo"
            os._exit(motion.serve(host, port, 15, result_fd, "stop_only", None, release_ack=acknowledged))
        outcome = main(*sys.argv[1:-1])
        data = json.dumps(outcome).encode()
        if len(data) > 512:  # Keep the stop evidence in a single small pipe write.
            data = json.dumps((*outcome[:3], None, outcome[4])).encode()
        os.write(int(sys.argv[-1]), data)
    except Exception as exc:  # noqa: BLE001 - never hang in SDK teardown
        print(type(exc).__name__, file=sys.stderr, flush=True)
        os._exit(1)  # No final report means unconfirmed, even if the SDK may have stopped.
    os._exit(0)  # Vendor threads can block interpreter shutdown.
