"""Low-frequency MCP proxy for a dedicated teleoperation process tree.

Input, feedback/FK, session, numerical IPC and reference installation all live
outside the general A3 driver interpreter.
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
from common.snapshot_archive import CompletionGate, acp_notify
from .teleop_card import TeleopPreviewCard
from .teleop_motion_player import MotionPlayerHandoff
from .teleop_output import ArmLease
from .teleop_trajectory import DEFAULT_RECORDING_DIR, RECORDING_NAME, trajectory_store
from .teleop_worker import DeadlineSocket, python_command


class _AdmittedReplay(str):
    __slots__ = ()
    response_mark = "a3_replay_admitted"


class TeleopProcessCard:
    PREFIX = "teleop_control"

    def __init__(self, plugin_config=None, namespace="agibot_a3", executor=None, *, command=None,
                 auto_motion_player=True):
        self.plugin_config = dict(plugin_config or {})
        self.namespace, self.executor = namespace, executor
        self.command = command  # Internal fault fixture injection, never an MCP argument.
        self.lock = threading.Lock()
        self.auto_motion_player = auto_motion_player and self.plugin_config.get("default_mode") == "live"
        self.handoff = MotionPlayerHandoff(self.auto_motion_player)
        self.player_lease = ArmLease(self.plugin_config.get("arm_output_lock") or os.environ.get(
            "A3_OUTPUT_LOCK_PATH", "/opt/phanthy-motus/data/a3-arm-output.lock"))
        self.parked = False
        self.restore_pending = False
        self.switching = threading.Event()
        self.state_lock = threading.Lock()
        self.cancel = threading.Event()
        self.process = self.channel = None
        self.epoch = None
        self.serial = 0
        self.error = None
        self.input_topic = None
        self.store = trajectory_store(os.environ.get("A3_RECORDING_DIR", DEFAULT_RECORDING_DIR))
        self.completion_gate = CompletionGate()
        self.last_action = None
        self.last_recording = None

    def get_tool(self):
        tool = TeleopPreviewCard.get_tool(self)
        if self.auto_motion_player:
            tool["description"] += "真机启动时自动停用 motion_player，停止项目或回放交权后恢复原状态。"
        elif self.plugin_config.get("default_mode") == "live":
            tool["description"] += "手动模式需先停用 motion_player。"
        return tool

    def start(self):
        return self.info()

    def _idle(self):
        mode = self.plugin_config.get("default_mode", "preview")
        tool = self.get_tool()
        return {"state": "error" if self.error else "idle", "error": self.error,
            "mode": mode, "preview_only": mode != "live", "output_active": False,
            "physical_confirmed": False, "authority_released": None,
            "last_action": self.last_action, "last_recording": self.last_recording,
            "motion_player": self.handoff.status(),
            "coordinator_pid": None, "topic_in": tool["topic_in"], "topic_out": tool["topic_out"]}

    def _switch_player(self, *, restore):
        # Only called while holding lock, before live startup or after confirmed release.
        # A concurrent stop can wait here without killing an idle coordinator.
        if restore and not self.handoff.owned:
            self.handoff.restore()  # Clear an initially-stopped session without any I/O.
            self.restore_pending = False
            return
        self.restore_pending = restore
        self.switching.set()
        try:
            self.player_lease.acquire()
            if restore:
                self.handoff.restore()
                self.restore_pending = False
            else:
                self.handoff.acquire()
        except (OSError, ValueError) as exc:
            raise RuntimeError("motion_player_arm_output_busy") from exc
        finally:
            self.player_lease.release()
            self.switching.clear()

    def _restore_player(self):
        try:
            self._switch_player(restore=True)
        except RuntimeError as exc:
            self.error = str(exc) or "motion_player_restore_failed"
            return self.error
        return None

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
                env["A3_RECORDING_DIR"] = str(self.store.directory)
                if self.plugin_config.get("arm_output_lock"):
                    env["A3_OUTPUT_LOCK_PATH"] = str(self.plugin_config["arm_output_lock"])
                env["A3_TELEOP_DEFAULT_MODE"] = str(self.plugin_config.get("default_mode", "preview"))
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
        self.input_topic = None
        if not self.handoff.owned:
            self.handoff.restore()  # Forget a passive acquisition even after a child crash.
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

    def response_sent(self, action_id):
        if isinstance(action_id, _AdmittedReplay):
            self.completion_gate.release(str(action_id))

    def _admit_replay(self, filename):
        action_id = "a3_replay_" + secrets.token_hex(16)
        self.completion_gate.open(action_id)
        self.last_action = {"action_id": action_id, "status": "running", "filename": filename}
        try:
            threading.Thread(target=self._monitor_replay, args=(self.epoch, action_id, filename),
                             name="a3-replay-completion", daemon=True).start()
        except RuntimeError:
            self.completion_gate.close(action_id)
            self.last_action = None
            raise
        return {"state": "running", "status": "running", "action_id": _AdmittedReplay(action_id)}

    def _monitor_replay(self, epoch, action_id, filename):
        # Keep numerical work and high-rate publishing in the coordinator.
        while True:
            time.sleep(.05)
            with self.lock:
                result = {"filename": filename, "reason": "stopped"}
                if self.process is not None and self.epoch == epoch and self.cancel.is_set():
                    # Stop is waiting for this lock. Report its actual outcome after the stop RPC.
                    continue
                if self.process is not None and self.epoch == epoch:
                    try:
                        value = self._rpc("action_status", {}, 3.)
                        if value.get("active"):
                            continue
                        result.update(reason=value.get("reason") or "replay_failed", frames=value.get("frame"))
                        if self.handoff.owned:
                            if value.get("released") is not True:
                                self.error = result["reason"] = "arm_stop_unconfirmed"
                            else:
                                self.parked = True
                                result["reason"] = self._restore_player() or result["reason"]
                    except Exception as exc:
                        self.error = str(exc) or "coordinator_exited"
                        self._interrupt()
                        self._reap()
                        result["reason"] = self.error
                elif self.error and self.epoch == epoch:
                    result["reason"] = self.error
                status = {"replay_completed": "completed", "stopped": "cancelled"}.get(result["reason"], "error")
                if self.last_action and self.last_action["action_id"] == action_id:
                    self.last_action = {"action_id": action_id, "status": status, "result": result}
                break
        self.completion_gate.wait(action_id, 2.)
        acp_notify(action_id, status, result, self.PREFIX, retries=2)

    def dispatch(self, action, args):
        if action == "stop":
            self.stop()
            return self.info()
        if action in ("info", "config"):
            return self.info()
        if action == "recordings":
            return {"recordings": self.store.names()}
        if action == "inspect":
            try:
                return self.store.inspect(args.get("filename"))
            except (OSError, ValueError) as exc:
                return {"state": "error", "error": str(exc)}
        if action == "action_status":
            with self.lock:
                if self.last_action and self.last_action["action_id"] == args.get("action_id"):
                    return dict(self.last_action)
                return {"state": "error", "error": "unknown_action_id"}
        if action not in ("start", "record_start", "record_stop", "start_difference", "play"):
            return {**self._idle(), "state": "error", "error": "unsupported_preview_action"}
        # Internal handoff flags and the workbench's session binding are not MCP parameters.
        clean = {k: v for k, v in args.items() if k in (
            "mode", "motion_player_stopped", "input_topic", "instance_id", "filename", "execute")}
        with self.lock:
            return self._request(action, clean)

    def teaching(self, action, session_id, **args):
        with self.lock:
            if action not in ("record_start", "finish", "start_difference", "play"):
                raise ValueError("unsupported_teaching_action")
            if not session_id or session_id != self.epoch or self.cancel.is_set():
                return {"state": "error", "error": "teaching_session_changed"}
            return self._request(action, args)

    def _request(self, action, args):
        if self.last_action and self.last_action["status"] == "running":
            return {"state": "error", "error": "replay_active"}
        initial = action == "start" and self.process is None
        if ((initial and self.handoff.owned) or self.restore_pending
                or (self.error == "arm_stop_unconfirmed" and self.process is not None)):
            # A previous unconfirmed stop is not a fresh acquisition to roll back.
            return {"state": "error", "error": self.error or "motion_player_restore_pending"}
        if action == "start":
            if "mode" in args or "motion_player_stopped" in args:
                return {"state": "error", "error": "teleop_mode_is_driver_configured"}
            if args.get("input_topic") != "/teleop/command":
                return {"state": "error", "error": "preview_command_connection_required"}
        elif self.process is None:
            return {"state": "error", "error": "preview_not_running"}
        if action == "play" and args.get("execute") is not True:
            return {"state": "error", "error": "use_inspect_before_replay"}
        if action == "record_start" and self.parked:
            return {"state": "error", "error": "restart_teleop_after_replay"}
        reclaim = self.parked and action in ("start", "play")
        rollback = False
        try:
            if initial:
                self.cancel.clear()
                self.error = None
                self._spawn()
            if self.auto_motion_player and (initial or reclaim):
                if reclaim and action == "play":
                    # Check file integrity and feedback before interrupting the restored player.
                    check = self._rpc("start_difference", args, 25.)
                    if check.get("can_trial") is not True:
                        return {"state": "error", "error": check.get("error") or "replay_preflight_failed"}
                rollback = True
                try:
                    self._switch_player(restore=False)
                except RuntimeError as exc:
                    if initial:
                        raise
                    return {"state": "error", "error": self._restore_player() or str(exc)}
                if self.cancel.is_set():
                    self._restore_player()
                    return {"state": "error", "error": "coordinator_request_cancelled"}
                if reclaim:
                    args["resume_after_handoff"] = True
            if action == "play" and self.handoff.owned:
                args["park_after_replay"] = True
            # After sending the RPC, a lost reply is not evidence of a stopped arm.
            rollback = False
            result = self._rpc(action, args, 25.)
            if self.cancel.is_set():
                # A concurrent stop owns cleanup. Return the lock to it with
                # the RPC channel intact so it can obtain the stop receipt.
                return {"state": "error", "error": "coordinator_request_cancelled"}
            if result.get("state") == "error":
                if initial:
                    rollback = not result.get("output_active")
                    raise ValueError(result.get("error") or "preview_start_failed")
                if reclaim:
                    result["error"] = self._restore_player() or result["error"]
                return result
            if action == "start":
                self.input_topic = args["input_topic"]
                self.parked = False
                self.error = None
                result.update(session_id=self.epoch, motion_player=self.handoff.status())
            elif action == "play":
                if result.get("state") != "running":
                    raise ValueError("replay_admission_unconfirmed")
                self.parked = False
                return self._admit_replay(args["filename"])
            elif action in ("record_stop", "finish"):
                result = self._latest_recording(result) or {"complete": False, "reason": "no_recording"}
                self.last_recording = result
            return {**result, "coordinator_pid": self.process.pid}
        except Exception as exc:
            self.error = str(exc) or "coordinator_exited"
            self._interrupt()
            self._reap()
            if rollback:
                self._restore_player()
            return self._idle()

    def _latest_recording(self, result):
        # The worker can still report its old path after a workbench rename/delete.
        filename = (result or {}).get("filename")
        if (filename and result.get("complete") and RECORDING_NAME.fullmatch(filename)
                and not (self.store.directory / filename).is_file()):
            return self.last_recording
        return result or self.last_recording

    def info(self):
        with self.lock:
            if self.process is None:
                return self._idle()
            try:
                if self.process.poll() is not None:
                    raise ValueError("coordinator_exited")
                value = self._rpc("info", {}, 3.)
                if self.error:
                    value.update(state="error", error=self.error)
                return {**value, "coordinator_pid": self.process.pid, "last_action": self.last_action,
                        "last_recording": self._latest_recording(value.get("last_recording")),
                        "session_id": self.epoch, "motion_player": self.handoff.status(), "parked": self.parked}
            except Exception as exc:
                self.error = str(exc)
                self._interrupt()
                self._reap()
                return self._idle()

    def stop(self):
        self.cancel.set()
        # Normal stop requests runtime cleanup first. If a lifecycle call is
        # blocked, interrupt its entire process group instead of waiting on it.
        interrupted = False
        if not self.lock.acquire(timeout=.15):
            # Let a pending handoff finish or roll back under its own lock.
            # Only a forced interruption prevents asking for a stop receipt.
            if not self.switching.is_set():
                self._interrupt()
                interrupted = True
            self.lock.acquire()
        try:
            # A second stop without a coordinator provides no new evidence.
            # Keep an earlier stop error visible until the next explicit start.
            released = False
            if interrupted or self.input_topic or self.process:
                self.error = "coordinator_stop_unconfirmed"
            if not interrupted and self.process and self.process.poll() is None:
                try:
                    result = self._rpc("stop", {}, 5.)
                    released = result.get("released", result.get("state") == "idle") is True
                    self.last_recording = self._latest_recording(result.get("last_recording"))
                    if result.get("state") == "idle":
                        self.error = None
                    else:
                        self.error = result.get("error") or "coordinator_stop_failed"
                except Exception as exc:
                    self.error = str(exc) or "coordinator_stop_unconfirmed"
            self._interrupt()
            self._reap()
            self.parked = False
            if self.restore_pending or released:
                prior = None if self.restore_pending else self.error
                self.error = self._restore_player() or prior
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
