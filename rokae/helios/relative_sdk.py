"""Isolated VMR SDK process for closed-loop relative motion."""

from __future__ import annotations

import json
import os
import sys
import threading
import time

from .relative_worker import run_relative, subscribe as subscribe_relative_feedback

ZERO_REPEAT = 5
# Acquiring SDK speed control can time out while the chassis wakes and enables its
# idle motors (seen on the robot after a restart: "RPC call timeout: set_third_speed_ctrl").
# Each attempt is bounded by the RPC call timeout (3 s), so acquisition takes at most ~10 s.
ACQUIRE_ATTEMPTS = 3
ACQUIRE_RETRY_DELAY_S = 0.5
# Waking a resting base, the motor module reports 2/7 (resting) -> 2/1 (motors not enabled)
# -> 2/2 (brake), and the brake briefly raises the vehicle exception level to 1 before all
# clear (recorded on the robot; names from the chassis warning table). Only before the base
# has started moving, and only for these codes, such a level 1 is tolerated for this long.
WAKE_EXCEPTIONS = frozenset({(2, 1), (2, 2), (2, 7), (116, 1)})  # 116/1: scheduler heartbeat, always present
WAKE_MOTOR_CODES = frozenset({(2, 1), (2, 2)})
WAKE_TOLERANCE_S = 2.0


def _twist(nav, vx, vy, wz):
    twist = nav.Twist()
    twist.linear = nav.Vector3()
    twist.linear.x, twist.linear.y, twist.linear.z = float(vx), float(vy), 0.0
    twist.angular = nav.Vector3()
    twist.angular.x, twist.angular.y, twist.angular.z = 0.0, 0.0, float(wz)
    return twist


class SpeedSession:
    """One bounded speed command: acquire control, stream, zero, release."""

    def __init__(self, nav, rate_hz, clock=time.monotonic, sleep=time.sleep):
        if not 20 < rate_hz <= 100:
            raise ValueError("command rate must be above 20 Hz (vendor requirement) and at most 100 Hz")
        self._nav = nav
        self._period = 1.0 / rate_hz
        self._clock = clock
        self._sleep = sleep

    def _acquire(self, stop_event):
        """Return (acquired, reason). Retries; an SDK exception is a failed attempt, not a crash."""
        reason = "set_third_speed_ctrl failed"
        for attempt in range(ACQUIRE_ATTEMPTS):
            if stop_event.is_set():
                return False, "cancelled"
            try:
                if self._nav.set_third_speed_ctrl():
                    return True, ""
                reason = "set_third_speed_ctrl returned false"
            except Exception as exc:
                reason = f"set_third_speed_ctrl: {type(exc).__name__}: {exc}"
            if attempt + 1 < ACQUIRE_ATTEMPTS:
                self._sleep(ACQUIRE_RETRY_DELAY_S)
        return False, reason

    def send_velocity(self, vx, vy, wz):
        return self._nav.send_third_expected_speed(_twist(self._nav, vx, vy, wz))

    def zero_and_release(self):
        zero = None
        try:
            zero = _twist(self._nav, 0.0, 0.0, 0.0)
        except Exception:
            pass
        for _ in range(ZERO_REPEAT):
            try:
                if zero is not None:
                    self._nav.send_third_expected_speed(zero)
            except Exception:
                pass
            self._sleep(self._period)
        try:
            self._nav.close_third_speed_ctrl()
        except Exception:
            pass


class Worker:
    def __init__(self, nav, emit, rate_hz, exception_module=None, clock=time.monotonic):
        self._session = SpeedSession(nav, rate_hz)
        self._clock = clock
        self._exception_lock = threading.Lock()
        self._active_exceptions = frozenset()
        self._wake_since = None
        self.blocking_exception = {}
        self._emit = emit
        self._lock = threading.Lock()
        self._move = None  # (id, stop_event, thread)
        self.exception_level = None
        self._requires_exception_state = exception_module is not None
        if exception_module is not None:
            exception_module.exception_state(self._on_exception)

    def _on_exception(self, info):
        level = getattr(info.robot_exception, "value", info.robot_exception)
        level = int(level)
        active = []
        for item in getattr(info, "exceptions", None) or []:
            module = getattr(item, "exception_moudle", getattr(item, "exception_module", None))  # vendor spelling
            code = getattr(item, "exception_code", None)
            if isinstance(module, int) and isinstance(code, int):
                active.append({"module": module, "code": code})
        # The controller must judge the level and the codes from the same report.
        with self._exception_lock:
            self.exception_level = level
            self._active_exceptions = frozenset((e["module"], e["code"]) for e in active)
        self._emit({"event": "exception", "level": level, "exceptions": active[:20]})

    def _blocked(self, starting=False):
        with self._exception_lock:
            level, codes = self.exception_level, self._active_exceptions
        if self._requires_exception_state and level is None:
            self.blocking_exception = {"exception_level": None, "exception_codes": []}
            return "chassis exception state not received yet"
        if level in (None, 0):
            self._wake_since = None
            return None
        if (level == 1 and starting and codes <= WAKE_EXCEPTIONS
                and codes & WAKE_MOTOR_CODES):
            now = self._clock()
            if self._wake_since is None:
                self._wake_since = now
            if now - self._wake_since <= WAKE_TOLERANCE_S:
                return None  # motors waking / brake releasing before the first motion
        self.blocking_exception = {"exception_level": level, "exception_codes": sorted(codes)}
        return f"chassis exception level {level}"

    def handle(self, message):
        op = message.get("op")
        if op == "relative_move":
            return self._start_move(message)
        if op == "stop":
            return self.stop()
        raise ValueError(f"unknown op {op!r}")

    def _start_move(self, message):
        move_id = str(message["id"])
        with self._lock:
            if self._move is not None and self._move[2].is_alive():
                self._emit({"event": "move_done", "id": move_id, "status": "error",
                            "message": "another move is running"})
                return
            stop_event = threading.Event()
            thread = threading.Thread(target=run_relative, name="relative-move", daemon=True,
                                      args=(self, move_id, stop_event, message))
            self._move = (move_id, stop_event, thread)
            thread.start()

    def stop(self, timeout_s=3.0):
        with self._lock:
            move = self._move
        if move is not None:
            move[1].set()
            move[2].join(timeout_s)
        self._emit({"event": "stopped"})


def main(argv):
    # A separate interpreter does not inherit the Driver's stdout wrapper; install it
    # before the vendor SDK loads so its diagnostics are line-atomic as well.
    try:
        from common import logsafe
        logsafe.install()
    except Exception as exc:  # never block movement safety on the log wrapper
        sys.stderr.write(f"logsafe unavailable: {exc}\n")
    config = json.loads(argv[1])
    out_lock = threading.Lock()
    # The protocol has its own pipe from the Driver; stdout belongs to the vendor SDK's
    # diagnostics, which native code writes to fd 1 directly and not always line by line.
    events = os.fdopen(int(config["event_fd"]), "w", encoding="utf-8", buffering=1)

    def emit(payload):
        with out_lock:
            events.write(json.dumps(payload) + "\n")
            events.flush()

    try:
        import py_client_common as rpc
        import nav
    except Exception as exc:
        emit({"event": "fatal", "message": f"vendor SDK import failed ({type(exc).__name__}: {exc}); "
                                           f"check the SDK directory and that its Python ABI matches "
                                           f"{sys.version_info.major}.{sys.version_info.minor}"})
        return 2
    conf = rpc.ClientConfig()
    conf.ip = config["host"]
    conf.port = int(config["port"])
    conf.connect_timeout_ms = int(config.get("connect_timeout_ms", 3000))
    conf.call_timeout_ms = int(config.get("call_timeout_ms", 3000))
    if not rpc.init_client(conf):
        emit({"event": "fatal", "message": f"cannot connect to chassis RPC {conf.ip}:{conf.port}"})
        return 3
    worker = None
    try:
        if not nav.has_nav_dev():
            emit({"event": "fatal", "message": "chassis reports no navigation device"})
            return 4
        exception_module = None
        try:
            import exception as exception_module  # noqa: F811 - vendor module name
            if not exception_module.has_exception_dev():
                exception_module = None
        except Exception:
            exception_module = None
        worker = Worker(nav, emit, float(config.get("rate_hz", 50)), exception_module)
        worker.relative_feedback = subscribe_relative_feedback(config.get("relative_confidence_min", 0.5))
        emit({"event": "ready", "exception_state": exception_module is not None})
        for line in sys.stdin:
            line = line.strip()
            if not line:
                continue
            try:
                message = json.loads(line)
                if message.get("op") == "quit":
                    break
                worker.handle(message)
            except Exception as exc:
                emit({"event": "error", "message": f"{type(exc).__name__}: {exc}"})
        return 0
    finally:
        if worker is not None:
            worker.stop()
        try:
            rpc.close_client()
        except Exception:
            pass


if __name__ == "__main__":
    sys.exit(main(sys.argv))
