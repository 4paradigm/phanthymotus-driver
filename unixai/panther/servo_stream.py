"""Shared domain-42 motus.control/1 receiver and servo lifecycle for Panther.

Both ``base_servo`` and ``head_servo`` share the isolated FastDDS domain-42
receiver, ``ControlSink`` lease/watchdog wiring, admission gating, and
confirmed-stop lifecycle while supplying their own actuation and hold/zero
output semantics.
"""
from __future__ import annotations

import copy
import json
import math
import multiprocessing as mp
import os
import queue
import re
import threading
import time

from common.control import ControlSink, Verdict, parse_descriptor

MAX_HZ = 20.0
WATCHDOG_MS = 300
MAX_OBS_AGE_MS = 500
MAX_TTL_MS = 500
FUTURE_TOLERANCE_MS = 50
RESUME_LOG_INTERVAL_S = 2.0
STOP_CONFIRM_REPETITIONS = 3
ZERO = (0.0,) * 6


def positive_finite(config: dict, key: str, default: float, prefix: str) -> float:
    value = config.get(key, default)
    if (isinstance(value, bool) or not isinstance(value, (int, float))
            or not math.isfinite(value) or value <= 0):
        raise ValueError(f"{prefix}.{key} must be positive and finite")
    return float(value)


def receive(topic, domain, profile, inbox, ready, closing, node_name="panther_servo_input"):
    """Spawned FastDDS domain-42 receiver pushing latest JSON control payloads."""
    from common import logsafe
    logsafe.install(check_fd=False)
    os.environ["ROS_DOMAIN_ID"] = str(domain)
    os.environ["RMW_IMPLEMENTATION"] = "rmw_fastrtps_cpp"
    os.environ["FASTRTPS_DEFAULT_PROFILES_FILE"] = profile
    import rclpy
    from rclpy.node import Node
    from rclpy.qos import qos_profile_sensor_data
    from std_msgs.msg import String
    rclpy.init(domain_id=domain)
    node = Node(node_name, enable_rosout=False, start_parameter_services=False)

    def received(message):
        if len(message.data) > 65536:
            return
        try:
            item = (json.loads(message.data), time.monotonic())
        except (ValueError, TypeError):
            return
        try:
            inbox.put_nowait(item)
        except queue.Full:
            try:
                inbox.get_nowait()
            except queue.Empty:
                pass
            try:
                inbox.put_nowait(item)
            except queue.Full:
                pass

    node.create_subscription(String, topic, received, qos_profile_sensor_data)
    ready.set()
    try:
        while not closing.is_set():
            rclpy.spin_once(node, timeout_sec=0.02)
    finally:
        node.destroy_node()
        rclpy.shutdown()


class ControlStreamPlugin:
    """Common lifecycle for Panther continuous motus.control/1 actuator cards."""

    card_name: str = ""
    input_topic_default: str = ""
    receiver_node_name: str = "panther_servo_input"
    thread_name: str = "panther_servo"
    resume_unconfirmed_error: str = "previous stop is unconfirmed"
    config_busy_error: str = "pause/stop and confirm stop before configuration"
    handover_unconfirmed_error: str = "servo stop is unconfirmed; explicit motion refused"
    emit_hold_immediately: bool = False
    stop_terminates_unconfirmed_thread: bool = False

    def __init__(self, device, gate_lock, raw_descriptor: dict):
        self.device = device
        self._lock = gate_lock
        self._lifecycle_lock = threading.RLock()
        self._raw = raw_descriptor
        self._descriptor = parse_descriptor(self._raw)
        # rate.max_hz doubles as the internal admission ceiling in _step():
        # setting it equal to a jittered producer's expected_hz defers fresh
        # frames by up to 1/admission_hz while their ttl_ms lease is already
        # running, ratcheting into false command-expiry holds. Keep max_hz=20 Hz.
        self._admission_hz = float(self._raw["rate"]["max_hz"])
        self._dry_run = False
        self._ctx = mp.get_context("spawn")
        self._process = self._inbox = self._closing = None
        self._thread = None
        self._thread_end = threading.Event()
        self._stopped = threading.Event()
        self._stopped.set()
        self._running = self._paused = self._reserved = False
        self._sink = None
        self._input = ""
        self._values = ZERO
        self._lease_until = 0.0
        self._arm_time = 0.0
        self._last_publish = self._last_apply = 0.0
        self._pending = None
        self._confirm_count = 0
        self._stop_confirmed = True
        self._error = ""
        self._last_command = None
        self._resume_reason = None
        self._last_resume_log = float("-inf")
        self._applied = self._holds = self._rejected = 0

    @property
    def reserved(self) -> bool:
        with self._lock:
            return self._reserved

    def start(self):
        pass  # DriverBundle.start_all must never arm continuous motion.

    def stop(self):
        return self.dispatch("stop", {})

    def dispatch(self, action, args):
        with self._lifecycle_lock:
            return self._dispatch(action, args)

    def _dispatch(self, action, args):
        try:
            if action == "start":
                return self._start(args)
            if action in ("stop", "pause"):
                return self._halt(stop=action == "stop")
            with self._lock:
                if action == "resume":
                    if not self._running:
                        raise RuntimeError(f"start {self.card_name} before resume")
                    if not self._stop_confirmed:
                        raise RuntimeError(self.resume_unconfirmed_error)
                    self._check_available()
                    self._prepare()
                    if self._process is None or not self._process.is_alive():
                        raise RuntimeError("control input receiver exited; stop and start again")
                    self._arm(resume_reason="explicit resume")
                elif action == "config":
                    if self._reserved:
                        raise RuntimeError(self.config_busy_error)
                    self._apply_config(args)
                elif action != "info":
                    return {"state": "error", "error": "unknown action"}
                return self.info()
        except Exception as exc:
            return {"state": "error", "error": str(exc), "stop_confirmed": self._stop_confirmed}

    def _arm(self, resume_reason=None):
        self._arm_time = time.monotonic()
        self._sink = ControlSink(
            self._descriptor,
            self._apply,
            on_watchdog=lambda: self._hold("watchdog hold", emit=self.emit_hold_immediately),
            on_abort=lambda: self._hold("watchdog stand-down", emit=self.emit_hold_immediately),
            clock=lambda: time.monotonic() * 1000,
            wall_clock=lambda: time.time() * 1000,
            max_ttl_ms=MAX_TTL_MS,
            future_tolerance_ms=FUTURE_TOLERANCE_MS,
            require_observation=True,
            min_stamp_ms=time.time() * 1000,
            require_live_lease=True,
        )
        self._resume_reason = resume_reason
        self._sink.rebase(ZERO)
        self._paused = False
        self._reserved = True
        self._pending = None
        self._values = ZERO
        self._lease_until = 0.0
        self._confirm_count = 0
        self._stop_confirmed = False
        self._error = ""
        self._stopped.clear()
        self._on_arm()

    def _start(self, args):
        topic = args.get("input_topic") or self.input_topic_default
        if (not isinstance(topic, str)
                or not re.fullmatch(r"/[A-Za-z_][A-Za-z0-9_/]*", topic)
                or "//" in topic or topic.endswith("/")):
            raise ValueError("input_topic must be an absolute ROS topic")
        with self._lock:
            if self._running:
                if topic != self._input:
                    raise RuntimeError("stop before changing the input topic")
                if self._paused:
                    raise RuntimeError(f"{self.card_name} is paused; use resume")
                return {**self.info(), "state": "ready"}
            if self._reserved:
                raise RuntimeError("previous stop is unconfirmed")
            self._check_available()
            self._prepare()
            self._arm()
            self._running = True
            self._input = topic
            self._inbox = self._ctx.Queue(maxsize=1)
            self._closing = self._ctx.Event()
            ready = self._ctx.Event()
            self._process = self._ctx.Process(
                target=receive,
                args=(
                    topic,
                    int(os.environ.get("AGENT_CORE_ROS_DOMAIN_ID", "42")),
                    "/opt/phanthy-motus/dds-local.xml",
                    self._inbox,
                    ready,
                    self._closing,
                    self.receiver_node_name,
                ),
                daemon=True,
            )
            self._thread_end.clear()
            self._thread = threading.Thread(
                target=self._loop, daemon=True, name=self.thread_name
            )
            try:
                self._process.start()
                self._thread.start()
            except Exception:
                self._running = False
                self._paused = True
                self._reserved = False  # No output has been applied during setup.
                self._closing.set()
                self._stopped.set()
                if self._process.pid is not None and self._process.is_alive():
                    self._process.terminate()
                    self._process.join(timeout=2)
                raise
        if not ready.wait(8) or not self._process.is_alive():
            self._halt(stop=True)
            raise RuntimeError("control input receiver did not start")
        return {**self.info(), "state": "ready"}

    def _halt(self, stop=False):
        with self._lock:
            self._paused = True
            self._pending = None
            was_reserved = self._reserved
            self._hold(
                "explicit stop" if stop else "explicit pause",
                emit=self.emit_hold_immediately and was_reserved,
            )
            if stop:
                self._running = False
                if self._closing is not None:
                    self._closing.set()
                self._after_stop_hold()
            process = self._process if stop else None
            thread = self._thread if stop else None
            # If a previous stop already terminated the worker thread while the
            # reservation stayed unconfirmed, emit a bounded synchronous burst so
            # a subsequent stop can confirm once the subscriber returns.
            sync_recover = stop and self._reserved and thread is None
        if sync_recover:
            for _ in range(STOP_CONFIRM_REPETITIONS):
                with self._lock:
                    if not self._reserved or self._stop_confirmed:
                        break
                    self._emit_stop()
                    done = self._stop_confirmed
                if done:
                    break
                time.sleep(0.05)
        else:
            # The independent output thread must keep running while we await stop confirmation.
            self._stopped.wait(1.0)
        if stop and self.stop_terminates_unconfirmed_thread:
            self._thread_end.set()
        if process is not None:
            process.join(timeout=2)
            if process.is_alive():
                process.terminate()
                process.join(timeout=2)
        if thread is not None and thread is not threading.current_thread():
            if self.stop_terminates_unconfirmed_thread or self._stopped.is_set():
                thread.join(timeout=2)
        if stop:
            with self._lock:
                if thread is not None and not thread.is_alive():
                    self._thread = None
                if process is not None:
                    self._process = None
                    if self._inbox is not None:
                        self._inbox.close()
                        self._inbox = None
        with self._lock:
            return self.info()

    def pause_for_explicit_command(self, *, require_confirmed: bool = True) -> dict:
        if self._reserved:
            self._paused = True
            self._hold("explicit command", emit=False)
            # Called under the shared resource gate. Emit a bounded stop burst
            # synchronously; the normal output thread cannot take this lock.
            for _ in range(STOP_CONFIRM_REPETITIONS):
                self._emit_stop()
                if self._stop_confirmed:
                    break
                time.sleep(0.05)
            if require_confirmed and not self._stop_confirmed:
                raise RuntimeError(self.handover_unconfirmed_error)
        return {
            "reserved": self._reserved,
            "stop_confirmed": self._stop_confirmed,
            "error": self._error,
        }

    def _log_resume_if_needed(self, now: float) -> None:
        if self._resume_reason:
            reason, self._resume_reason = self._resume_reason, None
            if now - self._last_resume_log >= RESUME_LOG_INTERVAL_S:
                self._last_resume_log = now
                print(
                    f"[{self.card_name}] nonzero control resumed after {reason} "
                    f"(dry_run={self._dry_run})",
                    flush=True,
                )

    def _hold(self, resume_reason=None, *, emit: bool = False):
        if resume_reason:
            self._resume_reason = resume_reason
        self._values = ZERO
        self._lease_until = 0.0
        self._holds += 1
        self._on_hold()
        if self._sink is not None:
            self._sink.rebase(ZERO)
        if emit:
            self._emit_stop()

    def _record_stop_confirm(self, matched: bool) -> None:
        self._confirm_count = self._confirm_count + 1 if matched else 0
        if not matched:
            self._stop_confirmed = False
        self._last_publish = time.monotonic()
        if self._confirm_count >= STOP_CONFIRM_REPETITIONS:
            self._stop_confirmed = True
            if self._paused or not self._running:
                self._reserved = False
                self._stopped.set()

    def _accept(self, command, received):
        try:
            # The receiver's arrival time is local to this adapter. The sink
            # owns all checks on the timestamps inside the command.
            if received < self._arm_time:
                raise ValueError("command arrived before the current start/resume")
            values = command.get("values") if isinstance(command, dict) else None
            self._validate_values(values)
            outcome = self._sink.submit(command)
            self._last_command = {"verdict": outcome.verdict.value, "reason": outcome.reason}
            if outcome.applied:
                self._lease_until = outcome.expires_at_ms / 1000.0 if any(self._values) else 0.0
            else:
                self._rejected += 1
        except (ValueError, TypeError) as exc:
            self._rejected += 1
            self._last_command = {"verdict": Verdict.REJECTED.value, "reason": str(exc)}

    def _step(self):
        with self._lock:
            now = time.monotonic()
            if self._running and not self._paused:
                if self._process is not None and not self._process.is_alive():
                    self._error = "control input receiver exited"
                    self._paused = True
                    self._hold("receiver exited", emit=self.emit_hold_immediately)
                else:
                    if any(self._values) and now >= self._lease_until:
                        self._hold("command expiry", emit=True)
                    if self._inbox is not None:
                        try:
                            self._pending = self._inbox.get_nowait()
                        except queue.Empty:
                            pass
                    if self._pending is not None:
                        cmd, received = self._pending
                        explicit_zero = isinstance(cmd, dict) and cmd.get("values") == list(ZERO)
                        # ControlSink enforces max_delta_per_step (sized as
                        # acceleration / expected_hz) per admitted frame, so a
                        # producer sending at max_hz (20 Hz) can ramp at up to
                        # max_hz / expected_hz (2x) the nominal acceleration
                        # (matching base_servo).
                        if explicit_zero or now - self._last_apply + 1e-9 >= 1.0 / self._admission_hz:
                            self._pending = None
                            self._accept(cmd, received)
                    self._sink.tick()
            now = time.monotonic()
            if self._reserved and now - self._last_publish >= 1.0 / MAX_HZ:
                if self._running and not self._paused and self._lease_until > now and any(self._values):
                    self._republish_active(now)
                else:
                    if any(self._values):
                        self._hold("command expiry", emit=False)
                    self._emit_stop()

    def _loop(self):
        while not self._thread_end.wait(0.01):
            try:
                self._step()
            except Exception as exc:
                with self._lock:
                    self._error = str(exc)
                    self._paused = True
                    self._hold("runtime error", emit=self.emit_hold_immediately)
            with self._lock:
                if not self._running and not self._reserved:
                    return

    def info(self):
        with self._lock:
            if self._reserved and self._paused and not self._stop_confirmed:
                state = "stop_unconfirmed"
            elif not self._running:
                state = "idle"
            elif self._paused:
                state = "paused"
            elif self._lease_until > time.monotonic() and any(self._values):
                state = "running"
            else:
                state = "ready"
            return {
                "state": state,
                "input_topic": self._input,
                "dry_run": self._dry_run,
                **self._extra_info(),
                "reserved": self._reserved,
                "stop_confirmed": self._stop_confirmed,
                "error": self._error,
                "applied": self._applied,
                "holds": self._holds,
                "rejected": self._rejected,
                "last_command": self._last_command,
                "sink": self._sink.stats() if self._sink else None,
                "control_interface": copy.deepcopy(self._raw),
            }

    # --- Subclass hooks ---
    def _check_available(self):
        raise NotImplementedError

    def _prepare(self):
        raise NotImplementedError

    def _apply_config(self, args: dict):
        raise NotImplementedError

    def _validate_values(self, values):
        raise NotImplementedError

    def _on_arm(self):
        pass

    def _on_hold(self):
        pass

    def _after_stop_hold(self):
        pass

    def _apply(self, values, _gripper=None):
        raise NotImplementedError

    def _emit_stop(self):
        raise NotImplementedError

    def _republish_active(self, now: float):
        raise NotImplementedError

    def _extra_info(self) -> dict:
        return {}
