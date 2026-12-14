"""Low-frequency MCP proxy for a dedicated preview process tree.

Input, feedback/FK, session, numerical IPC and reference installation all live
outside the general A3 driver interpreter. No motion publisher is added.
Lifecycle/status use a bounded local socket, not per-frame Python callbacks.
"""
from __future__ import annotations

import os
import secrets
import signal
import socket
import subprocess
import sys
import threading
import time

from common.motion.worker import send, receive
from .teleop_card import TeleopPreviewCard
from .teleop_worker import DeadlineSocket, python_command


class TeleopProcessCard:
    PREFIX = "teleop_control"

    def __init__(self, plugin_config=None, namespace="agibot_a3", executor=None, *, command=None):
        self.plugin_config = dict(plugin_config or {})
        self.namespace, self.executor = namespace, executor
        self.command = command  # Internal fault fixture injection, never an MCP argument.
        self.lock = threading.Lock()
        self.state_lock = threading.Lock()
        self.cancel = threading.Event()
        self.process = self.channel = None
        self.epoch = None
        self.serial = 0
        self.error = None

    def get_tool(self):
        return TeleopPreviewCard.get_tool(self)

    def start(self):
        return self.info()

    def _idle(self):
        mode = self.plugin_config.get("default_mode", "preview")
        tool = self.get_tool()
        return {"state": "error" if self.error else "idle", "error": self.error,
            "mode": mode, "preview_only": mode != "live", "output_active": False,
            "physical_confirmed": False, "authority_released": None,
            "coordinator_pid": None, "topic_in": tool["topic_in"], "topic_out": tool["topic_out"]}

    def _rpc(self, action, args, timeout):
        self.serial += 1
        tag = {"epoch": self.epoch, "sequence": self.serial}
        wire = DeadlineSocket(self.channel, time.monotonic()+timeout)
        send(wire, {"identity": tag, "action": action, "args": args})
        reply = receive(wire)
        if reply.get("identity") != tag or not isinstance(reply.get("result"), dict):
            raise ValueError("coordinator_invalid_reply")
        return reply["result"]

    def _spawn(self):
        parent, child = socket.socketpair()
        try:
            command = self.command or python_command()+["-m", "agibot.A3.teleop_process"]
            with self.state_lock:
                if self.cancel.is_set():
                    raise ValueError("coordinator_start_cancelled")
                self.epoch = secrets.token_hex(16)
                env = dict(os.environ)
                if self.plugin_config.get("arm_output_lock"):
                    env["A3_OUTPUT_LOCK_PATH"] = str(self.plugin_config["arm_output_lock"])
                if self.plugin_config.get("default_mode"):
                    env["A3_TELEOP_DEFAULT_MODE"] = str(self.plugin_config["default_mode"])
                self.process = subprocess.Popen([*command, str(child.fileno())],
                    pass_fds=(child.fileno(),), start_new_session=True, env=env,
                    stdin=subprocess.DEVNULL, stdout=None, stderr=None)
                self.channel = parent
            child.close()
            ready = receive(DeadlineSocket(parent, time.monotonic()+5.))
            if ready != {"ready": True, "pid": self.process.pid}:
                raise ValueError("coordinator_start_failed")
        except BaseException:
            child.close()
            if self.channel is not parent:
                parent.close()
            raise

    @staticmethod
    def _signal_group(process, sig):
        if process:
            try:
                os.killpg(process.pid, sig)
            except ProcessLookupError:
                pass

    def _interrupt(self):
        # Shutdown wakes startup/status RPC even when another thread owns lock.
        with self.state_lock:
            if self.channel:
                try:
                    self.channel.shutdown(socket.SHUT_RDWR)
                except OSError:
                    pass
            self._signal_group(self.process, signal.SIGTERM)

    def _reap(self):
        with self.state_lock:
            process, channel = self.process, self.channel
            self.process = self.channel = None
        if channel:
            channel.close()
        if process:
            self._signal_group(process, signal.SIGTERM)
            try:
                process.wait(timeout=2.)
            except subprocess.TimeoutExpired:
                pass
            # A native library or orphaned descendant must not survive stop.
            # All descendants belong to the dedicated session/process group.
            self._signal_group(process, signal.SIGKILL)
            process.wait(timeout=1.)

    def dispatch(self, action, args):
        if action == "stop":
            self.stop()
            return self.info()
        if action == "info":
            return self.info()
        if action not in ("start", "prepare"):
            return {**self._idle(), "state": "error", "error": "unsupported_preview_action"}
        with self.lock:
            try:
                if action == "start":
                    mode = args.get("mode") or self.plugin_config.get("default_mode", "preview")
                    if args.get("input_topic") != "/teleop/command" or mode not in ("preview", "live"):
                        raise ValueError("preview_command_connection_required")
                    if mode == "live" and args.get("motion_player_stopped") is False:
                        raise ValueError("motion_player_stopped_confirmation_required")
                    if self.process is None:
                        self.cancel.clear()
                        self.error = None
                        self._spawn()
                elif self.process is None:
                    raise ValueError("preview_not_running")
                result = self._rpc(action, args, 25.)
                if self.cancel.is_set():
                    raise ValueError("coordinator_start_cancelled")
                if result.get("state") == "error":
                    raise ValueError(result.get("error") or "preview_start_failed")
                return {**result, "coordinator_pid": self.process.pid}
            except Exception as exc:
                self.error = str(exc)
                self._interrupt()
                self._reap()
                return self._idle()

    def info(self):
        with self.lock:
            if self.process is None:
                return self._idle()
            try:
                if self.process.poll() is not None:
                    raise ValueError("coordinator_exited")
                value = self._rpc("info", {}, 3.)
                return {**value, "coordinator_pid": self.process.pid}
            except Exception as exc:
                self.error = str(exc)
                self._interrupt()
                self._reap()
                return self._idle()

    def stop(self):
        self.cancel.set()
        # Normal stop requests runtime cleanup first. If a lifecycle call is
        # blocked, interrupt its entire process group instead of waiting on it.
        acquired = self.lock.acquire(blocking=False)
        if not acquired:
            self._interrupt()
            self.lock.acquire()
        try:
            if acquired and self.process and self.process.poll() is None:
                try:
                    self._rpc("stop", {}, 3.)
                except Exception:
                    pass
            self._interrupt()
            self._reap()
            self.error = None
        finally:
            self.lock.release()


def serve_runtime(channel, factory=TeleopPreviewCard):
    # stdout is not an IPC stream here, so both logs can use the standard writer.
    from common import logsafe
    logsafe.install(check_fd=False)
    runtime = factory()
    stopping = threading.Event()
    def stop_signal(signum, frame):
        stopping.set()
        try:
            channel.shutdown(socket.SHUT_RDWR)
        except OSError:
            pass
    signal.signal(signal.SIGTERM, stop_signal)
    send(channel, {"ready": True, "pid": os.getpid()})
    try:
        while not stopping.is_set():
            request = receive(channel)
            result = runtime.dispatch(request["action"], request.get("args", {}))
            send(channel, {"identity": request["identity"], "result": result})
    except (EOFError, OSError):
        pass
    finally:
        runtime.stop()


if __name__ == "__main__":
    with socket.socket(fileno=int(sys.argv[1])) as channel:
        serve_runtime(channel)
