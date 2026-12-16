"""A3 numerical subprocess. Bounded JSON IPC; no ROS or robot API.

Only the coordinator's IPC thread waits for a solve. Cancellation shuts down
the socket and terminates the child; recovery requires explicit prepare().
"""
from __future__ import annotations

import json
import math
import os
from pathlib import Path
import platform
import secrets
import socket
import subprocess
import sys
import threading
import time

ROOT = Path(__file__).resolve().parents[2]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

from common.motion.worker import receive, send
from agibot.A3.teleop_kinematics import A3Kinematics, IKResult, MODEL_SHA256, finite_vector
from agibot.A3.teleop_session import IK_BUDGET_NS


def python_command():
    # A universal macOS interpreter otherwise may start as ARM64 even when the
    # parent and installed wheels run under Rosetta x86_64.
    prefix = ["/usr/bin/arch", "-" + platform.machine()] if sys.platform == "darwin" else []
    return prefix + [sys.executable]


class DeadlineSocket:
    def __init__(self, sock, deadline):
        self.socket, self.deadline = sock, deadline

    def _budget(self):
        remaining = self.deadline-time.monotonic()
        if remaining <= 0:
            raise TimeoutError("ik_worker_timeout")
        self.socket.settimeout(remaining)

    def recv(self, count):
        self._budget()
        try:
            return self.socket.recv(count)
        except socket.timeout as exc:
            # Python 3.9 socket.timeout is not yet an alias of TimeoutError.
            raise TimeoutError("ik_worker_timeout") from exc

    def sendall(self, data):
        self._budget()
        try:
            self.socket.sendall(data)
        except socket.timeout as exc:
            raise TimeoutError("ik_worker_timeout") from exc


class A3NumericalWorker:
    def __init__(self, *, startup_timeout=10., command=None):
        if (type(startup_timeout) not in (int, float)
                or not math.isfinite(startup_timeout) or not 0 < startup_timeout <= 30):
            raise ValueError("invalid_worker_startup_timeout")
        self.startup_timeout = startup_timeout
        # command is an injection point for subprocess fault fixtures, not a
        # card/config option and never supplied by PICO input.
        self.command = command
        self._call_lock = threading.Lock()
        self._state_lock = threading.Lock()
        self._socket = self._process = None
        self._closed = False
        self.epoch = None
        self.serial = 0
        self.last_timing = None
        self.prepare()

    @property
    def available(self):
        with self._state_lock:
            return self._process is not None and self._process.poll() is None and not self._closed

    @property
    def pid(self):
        with self._state_lock:
            return self._process.pid if self._process else None

    def _retire(self):
        # Caller owns _call_lock. Never wait for a process under _state_lock.
        with self._state_lock:
            sock, process = self._socket, self._process
            self._socket = self._process = None
        if sock:
            sock.close()
        if process:
            if process.poll() is None:
                process.terminate()
            try:
                process.wait(timeout=.2)
            except subprocess.TimeoutExpired:
                process.kill()
                process.wait(timeout=.5)

    def interrupt(self):
        """Wake an IPC waiter without acquiring its call lock or waiting."""
        with self._state_lock:
            if self._socket:
                try:
                    self._socket.shutdown(socket.SHUT_RDWR)
                except OSError:
                    pass
            if self._process and self._process.poll() is None:
                try:
                    self._process.terminate()
                except ProcessLookupError:
                    pass

    def prepare(self):
        """Create a ready child, without replaying any request or owning arms."""
        with self._call_lock:
            self._retire()
            parent, child = socket.socketpair()
            try:
                command = self.command or python_command() + [str(Path(__file__).resolve())]
                environment = dict(os.environ)
                for name in ("OPENBLAS_NUM_THREADS", "OMP_NUM_THREADS", "MKL_NUM_THREADS"):
                    environment[name] = "1"
                with self._state_lock:
                    if self._closed:
                        raise ValueError("ik_worker_closed")
                    self.epoch = secrets.token_hex(16)
                    self._socket = parent
                    self._process = subprocess.Popen(
                        [*command, str(child.fileno())], pass_fds=(child.fileno(),),
                        stdin=subprocess.DEVNULL, stdout=subprocess.DEVNULL,
                        stderr=None, env=environment)
                child.close()
                ready = receive(DeadlineSocket(parent, time.monotonic()+self.startup_timeout))
                if ready != {"ready": True, "model_sha256": MODEL_SHA256}:
                    raise ValueError("ik_worker_model_mismatch")
            except BaseException:
                child.close()
                parent.close()
                self._retire()
                raise
            return self.epoch

    @staticmethod
    def _result(raw):
        keys = {"accepted", "reason", "joints", "position_errors_m", "orientation_errors_rad", "iterations", "diagnostics"}
        if not isinstance(raw, dict) or set(raw) != keys or type(raw["accepted"]) is not bool:
            raise ValueError("ik_worker_invalid_result")
        if not isinstance(raw["reason"], str) or not 0 < len(raw["reason"]) <= 160:
            raise ValueError("ik_worker_invalid_result")
        positions = finite_vector(raw["position_errors_m"], 2, "position_errors")
        rotations = finite_vector(raw["orientation_errors_rad"], 2, "orientation_errors")
        if any(value < 0 for value in (*positions, *rotations)):
            raise ValueError("ik_worker_invalid_result")
        counts = raw["iterations"]
        if (not isinstance(counts, list) or len(counts) != 2
                or any(type(n) is not int or not 0 <= n <= 50 for n in counts)):
            raise ValueError("ik_worker_invalid_result")
        joints = finite_vector(raw["joints"], 14, "solution") if raw["accepted"] else None
        if (not raw["accepted"] and raw["joints"] is not None
                or raw["accepted"] != (raw["reason"] == "accepted")):
            raise ValueError("ik_worker_invalid_result")
        diagnostics = raw["diagnostics"]
        if diagnostics is not None:
            if not isinstance(diagnostics, dict) or set(diagnostics)-{"reference"} != {
                    "max_seed_delta_rad", "max_seed_delta_joint", "seed_delta_limit_rad", "seed_q", "candidate_q"}:
                raise ValueError("ik_worker_invalid_result")
            finite_vector(diagnostics["seed_q"], 14, "diagnostic_seed")
            finite_vector(diagnostics["candidate_q"], 14, "diagnostic_candidate")
            from agibot.A3.teleop_kinematics import JOINT_NAMES
            if diagnostics["max_seed_delta_joint"] not in JOINT_NAMES:
                raise ValueError("ik_worker_invalid_result")
            finite_vector([diagnostics["max_seed_delta_rad"], diagnostics["seed_delta_limit_rad"]], 2,
                          "diagnostic_delta")
            if "reference" in diagnostics:
                reference = diagnostics["reference"]
                if (not isinstance(reference, dict) or type(reference.get("requested_goal_reached")) is not bool
                        or type(reference.get("fraction")) not in (int, float)
                        or not 0 < reference["fraction"] <= 1):
                    raise ValueError("ik_worker_invalid_result")
        return IKResult(raw["accepted"], raw["reason"], joints, positions, rotations, tuple(counts), diagnostics)

    def solve(self, targets, seed, *, waist, timeout_ns=IK_BUDGET_NS, identity=None,
              translation_step_limit_m=None, rotation_step_limit_rad=None):
        if type(timeout_ns) is not int or not 0 < timeout_ns <= IK_BUDGET_NS:
            raise ValueError("invalid_solve_budget")
        call_ns = time.monotonic_ns()
        self.last_timing = None
        deadline = time.monotonic()+timeout_ns/1e9
        if not self._call_lock.acquire(timeout=max(0., deadline-time.monotonic())):
            raise ValueError("ik_worker_busy")
        try:
            lock_ns = time.monotonic_ns()
            comparable = not (sys.platform == "darwin" and sys.version_info < (3, 10))
            timing = {"call_ns": call_ns, "lock_ns": lock_ns,
                      "cross_process_clock_comparable": comparable}
            with self._state_lock:
                if self._closed:
                    raise ValueError("ik_worker_closed")
                sock, process = self._socket, self._process
            if sock is None or process is None or process.poll() is not None:
                self._retire()
                raise ValueError("ik_worker_prepare_required")
            self.serial += 1
            # JSON canonicalization makes context equality independent of tuple/list.
            context = json.loads(json.dumps(identity or {}, allow_nan=False))
            tag = {"worker_epoch": self.epoch, "request": self.serial, "context": context}
            try:
                wire = DeadlineSocket(sock, deadline)
                timing["send_start_ns"] = time.monotonic_ns()
                payload = {"identity": tag, "deadline": deadline,
                           "targets": targets, "seed": seed, "waist": waist}
                if translation_step_limit_m is not None:
                    payload["translation_step_limit_m"] = translation_step_limit_m
                if rotation_step_limit_rad is not None:
                    payload["rotation_step_limit_rad"] = rotation_step_limit_rad
                send(wire, payload)
                timing["send_end_ns"] = time.monotonic_ns()
                reply = receive(wire)
                timing["reply_received_ns"] = time.monotonic_ns()
                child_timing = reply.get("timing")
                if child_timing is not None:
                    required = ("request_received_ns", "solve_start_ns", "solve_end_ns", "solve_cpu_ns")
                    if (not isinstance(child_timing, dict) or set(child_timing) != set(required)
                            or any(type(child_timing[k]) is not int or child_timing[k] < 0 for k in required)
                            or not child_timing["request_received_ns"] <= child_timing["solve_start_ns"]
                                <= child_timing["solve_end_ns"]
                            or comparable and not call_ns <= child_timing["request_received_ns"]
                                <= child_timing["solve_end_ns"] <= timing["reply_received_ns"]):
                        raise ValueError("ik_worker_invalid_timing")
                    timing.update(child_timing)
                if time.monotonic() >= deadline:
                    raise TimeoutError("ik_worker_timeout")
                if reply.get("identity") != tag:
                    raise ValueError("ik_worker_identity_mismatch")
                if "error" in reply:
                    raise ValueError("ik_worker_solve_failed")
                return self._result(reply["result"])
            except (OSError, EOFError, ValueError, TypeError, KeyError) as exc:
                self._retire()
                if isinstance(exc, TimeoutError):
                    reason = "ik_worker_timeout"
                elif isinstance(exc, EOFError):
                    reason = "ik_worker_exited"
                elif isinstance(exc, ValueError) and str(exc).startswith("ik_worker_"):
                    reason = str(exc)
                else:
                    reason = "ik_worker_unavailable"
                raise ValueError(reason) from exc
        finally:
            if "timing" in locals():
                timing["call_end_ns"] = time.monotonic_ns()
                self.last_timing = timing
            self._call_lock.release()

    def close(self):
        with self._state_lock:
            self._closed = True
        self.interrupt()
        with self._call_lock:
            self._retire()


def serve(sock):
    from common import logsafe
    logsafe.install(check_fd=False)
    from dataclasses import asdict
    solver = A3Kinematics()
    send(sock, {"ready": True, "model_sha256": solver.descriptor()["model_sha256"]})
    while True:
        request = receive(sock)
        received_ns = time.monotonic_ns()
        tag = request["identity"]
        try:
            if not math.isfinite(request["deadline"]) or time.monotonic() >= request["deadline"]:
                raise ValueError("command_expired")
            solve_start_ns, cpu_start_ns = time.monotonic_ns(), time.thread_time_ns()
            solve_kwargs = {"waist": request["waist"]}
            if "translation_step_limit_m" in request:
                solve_kwargs["translation_step_limit_m"] = request["translation_step_limit_m"]
            if "rotation_step_limit_rad" in request:
                solve_kwargs["rotation_step_limit_rad"] = request["rotation_step_limit_rad"]
            solved = solver.solve_reference(request["targets"], request["seed"], **solve_kwargs)
            solve_end_ns, cpu_end_ns = time.monotonic_ns(), time.thread_time_ns()
            if time.monotonic() >= request["deadline"]:
                raise ValueError("command_expired")
            reply = {"identity": tag, "result": asdict(solved), "timing": {
                "request_received_ns": received_ns, "solve_start_ns": solve_start_ns,
                "solve_end_ns": solve_end_ns, "solve_cpu_ns": cpu_end_ns-cpu_start_ns}}
        except Exception as exc:
            reply = {"identity": tag, "error": str(exc)[:160]}
        send(sock, reply)


if __name__ == "__main__":
    try:
        with socket.socket(fileno=int(sys.argv[1])) as channel:
            serve(channel)
    except (EOFError, OSError):
        pass
