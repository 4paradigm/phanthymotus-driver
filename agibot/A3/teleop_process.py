"""Low-frequency MCP proxy for a dedicated teleoperation process tree.

Input, feedback/FK, session, numerical IPC and reference installation all live
outside the general A3 driver interpreter.
Lifecycle/status use a bounded local socket, not per-frame Python callbacks.
"""
from __future__ import annotations

from contextlib import contextmanager, nullcontext
from functools import partial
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
from .teleop_motion_player import DEFAULT_MDU_HOST, MDU_HOST_ENV, MotionPlayer
from .teleop_output import ArmLease, arm_output_lock_path
from .teleop_replay import validate_speed_scale
from .teleop_trajectory import DEFAULT_RECORDING_DIR, RECORDING_NAME, trajectory_store
from .teleop_worker import DeadlineSocket, python_command


class _AdmittedReplay(str):
    __slots__ = ()
    response_mark = "a3_replay_admitted"


class TeleopProcessCard:
    PREFIX = "teleop_control"

    def __init__(self, plugin_config=None, namespace="agibot_a3", executor=None, *, command=None,
                 lock_path=None, mdu_host=DEFAULT_MDU_HOST):
        self.plugin_config = dict(plugin_config or {})
        self.namespace, self.executor = namespace, executor
        self.command = command  # Internal fault fixture injection, never an MCP argument.
        self.lock = threading.Lock()
        # File edits and admissions serialize before the RPC lock. Status,
        # completion and both stop paths must never wait for this lock.
        self.recording_lock = threading.RLock()
        self.player = MotionPlayer(mdu_host)
        self.restore_error = None
        self.stop_lock = threading.Lock()
        self.player_guard = nullcontext
        self.output_released = True
        self.player_lease = ArmLease(arm_output_lock_path(lock_path or self.plugin_config.get("arm_output_lock")))
        self.state_lock = threading.Lock()
        self.cancel = threading.Event()
        self.process = self.channel = None
        self.pending_idle_rpc = None
        self.epoch = None
        self.serial = 0
        self.error = None
        self.input_topic = None
        self.store = trajectory_store(os.environ.get("A3_RECORDING_DIR", DEFAULT_RECORDING_DIR))
        self.completion_gate = CompletionGate()
        self.last_action = None
        self.last_recording = None

    def get_tool(self):
        return TeleopPreviewCard.get_tool(self)

    def start(self):
        return self.info()

    def _idle(self):
        mode = self.plugin_config.get("default_mode", "preview")
        tool = self.get_tool()
        error = self.restore_error or self.error
        return {"state": "error" if error else "idle", "error": error,
            "mode": mode, "preview_only": mode != "live", "output_active": False,
            "physical_confirmed": False, "authority_released": None,
            "last_action": self.last_action, "last_recording": self.last_recording,
            "motion_player": self.player.status(),
            "coordinator_pid": None, "topic_in": tool["topic_in"], "topic_out": tool["topic_out"]}

    def _switch_player(self, running):
        # Serialize with motion_play and the other arm writers only while
        # switching. The live coordinator will claim the same lease itself.
        if not self.output_released:
            raise RuntimeError("arm_stop_unconfirmed")
        with self.player_guard():
            try:
                self.player_lease.acquire()
            except (OSError, ValueError) as exc:
                raise RuntimeError("motion_player_arm_output_busy") from exc
            try:
                self.player.set_running(running)
            finally:
                self.player_lease.release()

    def _restart_player(self):
        if not self.player.restart_pending or not self.output_released:
            return
        try:
            self._switch_player(True)
            self.restore_error = None
        except (RuntimeError, OSError) as exc:
            # Retain the pending restart so a subsequent Control stop can retry.
            self.restore_error = str(exc) or "motion_player_start_app_failed"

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
                env["A3_OUTPUT_LOCK_PATH"] = str(self.player_lease.path)
                env[MDU_HOST_ENV] = self.player.host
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
                        if self.plugin_config.get("default_mode") == "live" and value.get("released") is not True:
                            self.error = result["reason"] = "arm_stop_unconfirmed"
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
        # Keep the cancellation token from entry. A queued action cannot
        # outlive the stop that cancelled it, even if a new project starts.
        cancel = self.cancel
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
        # The teaching workbench's session binding is not an MCP parameter.
        clean = {k: v for k, v in args.items() if k in (
            "mode", "motion_player_stopped", "input_topic", "instance_id", "filename", "execute")}
        if action == "play" and "speed_scale" in args:
            clean["speed_scale"] = args["speed_scale"]
        with self.recording_lock, self.lock:
            if cancel.is_set():
                return {"state": "error", "error": "coordinator_request_cancelled"}
            return self._request(action, clean)

    def teaching(self, action, session_id, **args):
        cancel = self.cancel
        with self.recording_lock, self.lock:
            if action not in ("record_start", "finish", "start_difference", "play"):
                raise ValueError("unsupported_teaching_action")
            if not session_id or session_id != self.epoch or cancel.is_set():
                return {"state": "error", "error": "teaching_session_changed"}
            return self._request(action, args)

    def recording_operation(self):
        # Capture before waiting for the workbench's draft lock. The same
        # thread may then enter teaching() for a recording or replay request.
        return self._recording_operation(self.cancel)

    @contextmanager
    def _recording_operation(self, cancel):
        with self.recording_lock:
            if cancel.is_set():
                raise ValueError("coordinator_request_cancelled")
            yield partial(self._edit_recording, cancel)

    def _edit_recording(self, cancel, clip, identity, *, name=None, replace=None, delete=False):
        # The workbench checked idle while holding recording_lock. Stop may
        # still have run during manifest validation or checksum calculation.
        with self.lock:
            if cancel.is_set():
                raise ValueError("coordinator_request_cancelled")
            if (self.last_action or {}).get("status") == "running":
                raise ValueError("robot_busy_wait_for_completion")
        filename = clip["filename"]
        if delete:
            self.store.delete(filename, identity)
            new = None
        elif replace:
            new = self.store.overwrite(filename, replace["target"], identity, replace["identity"])
        else:
            new = self.store.rename(filename, name, identity)
        with self.lock:
            latest = (self.last_recording or {}).get("filename")
            if latest == filename:
                self.last_recording = None if delete else dict(self.last_recording, filename=new)
            elif replace and latest == new:
                # The source clip contains only the merged trajectory frames.
                self.last_recording = {"filename": new, "complete": True, "active": False, "paused": False,
                                       "reason": "recording_overwritten", "frames": clip["frames"],
                                       "duration_s": clip["duration_s"]}
        return new

    def _request(self, action, args):
        if action == "play" and args.get("execute") is not True:
            return {"state": "error", "error": "user_confirmation_required"}
        if self.last_action and self.last_action["status"] == "running":
            return {"state": "error", "error": "replay_active"}
        initial = action == "start" and self.process is None
        if self.error == "arm_stop_unconfirmed" and self.process is not None:
            return {"state": "error", "error": self.error}
        if action == "start":
            if "mode" in args or "motion_player_stopped" in args:
                return {"state": "error", "error": "teleop_mode_is_driver_configured"}
            if args.get("input_topic") != "/teleop/command":
                return {"state": "error", "error": "preview_command_connection_required"}
        elif self.process is None:
            return {"state": "error", "error": "preview_not_running"}
        if action == "play":
            # Reject invalid speeds from both cards before serializing the RPC.
            try:
                validate_speed_scale(args.get("speed_scale", 1.))
            except ValueError as exc:
                return {"state": "error", "error": str(exc)}
        live_start = initial and self.plugin_config.get("default_mode") == "live"
        restart_was_pending = self.player.restart_pending
        try:
            if initial:
                self.error = None
                if live_start:
                    self._switch_player(False)
                    self.restore_error = None
                    if self.cancel.is_set():
                        raise ValueError("coordinator_start_cancelled")
                self._spawn()
                if self.cancel.is_set():
                    raise ValueError("coordinator_start_cancelled")
                self.output_released = False
            if live_start or action in ("finish", "record_stop"):
                self.pending_idle_rpc = action
            try:
                result = self._rpc(action, args, 25.)
            finally:
                self.pending_idle_rpc = None
            if initial and result.get("state") == "error":
                self.output_released = result.get("output_active") is False
                raise ValueError(result.get("error") or "preview_start_failed")
            if live_start and result.get("state") == "ready":
                # On normal project exit always enable the shared player,
                # including when it was already stopped before this session.
                self.player.restart_pending = True
            if self.cancel.is_set():
                # A concurrent stop owns cleanup. Return the lock to it with
                # the RPC channel intact so it can obtain the stop receipt.
                return {"state": "error", "error": "coordinator_request_cancelled"}
            if result.get("state") == "error":
                return result
            if action == "start":
                self.input_topic = args["input_topic"]
                self.error = None
                result.update(session_id=self.epoch, motion_player=self.player.status())
            elif action == "play":
                if result.get("state") != "running":
                    raise ValueError("replay_admission_unconfirmed")
                return {**self._admit_replay(args["filename"]), **result.get("speed", {})}
            elif action in ("record_stop", "finish"):
                result = self._latest_recording(result) or {"complete": False, "reason": "no_recording"}
                self.last_recording = result
            return {**result, "coordinator_pid": self.process.pid}
        except Exception as exc:
            self.error = str(exc) or "coordinator_exited"
            self._interrupt()
            self._reap()
            if live_start and not restart_was_pending:
                self._restart_player()
            return self._idle()

    def _latest_recording(self, result):
        # The worker can still report its old path after a workbench rename/delete.
        filename = (result or {}).get("filename")
        # Overwriting retains the destination name. The coordinator may
        # still report the frame count of the file it used to refer to.
        if (filename and self.last_recording and self.last_recording.get("filename") == filename
                and self.last_recording.get("reason") == "recording_overwritten"):
            return self.last_recording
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
                player = self.player.status()
                if value.get("motion_player_stopped") is False:
                    player = {"state": "unknown", "error": "motion_player_status_unverifiable"}
                # A coordinator can save a recording without a finish RPC.
                # Keep it available for subsequent workbench edits.
                self.last_recording = self._latest_recording(value.get("last_recording"))
                return {**value, "coordinator_pid": self.process.pid, "last_action": self.last_action,
                        "last_recording": self.last_recording,
                        "session_id": self.epoch, "motion_player": player}
            except Exception as exc:
                self.error = str(exc)
                self._interrupt()
                self._reap()
                return self._idle()

    def stop_teaching(self):
        # The workbench's Stop Motion ends arm output, not the canvas project.
        with self.stop_lock:
            self._stop(restart_player=False)
        return self.info()

    def stop(self):
        # Control and Teaching can receive shutdown concurrently. Never
        # interrupt another stop while it is collecting the release receipt.
        with self.stop_lock:
            self._stop(restart_player=True)

    def _wait_for_idle_rpc(self):
        # Loading the live bridge and saving a clip can outlast the normal
        # interrupt deadline. Only wait while the arms are unclaimed, and
        # still require the stop receipt before handing back to motion_player.
        action = self.pending_idle_rpc
        if not action or self.plugin_config.get("default_mode") != "live":
            return False
        lease = ArmLease(self.player_lease.path)
        try:
            lease.acquire()
        except (OSError, ValueError):
            return False
        try:
            return self.lock.acquire(timeout=25. if action == "start" else 5.)
        finally:
            lease.release()

    def _stop(self, *, restart_player):
        self.cancel.set()
        # Normal stop requests runtime cleanup first. If a lifecycle call is
        # blocked, interrupt its entire process group instead of waiting on it.
        interrupted = False
        if not self.lock.acquire(timeout=.15) and not self._wait_for_idle_rpc():
            if self.process is not None:
                self._interrupt()
                interrupted = True
            self.lock.acquire()
        try:
            # A second stop without a coordinator provides no new evidence.
            # Keep an earlier stop error visible until the next explicit start.
            if interrupted or self.input_topic or self.process:
                self.error = "coordinator_stop_unconfirmed"
            if not interrupted and self.process and self.process.poll() is None:
                try:
                    result = self._rpc("stop", {}, 5.)
                    preview_idle = self.plugin_config.get("default_mode") != "live" and result.get("state") == "idle"
                    self.output_released = result.get("released", preview_idle) is True
                    self.last_recording = self._latest_recording(result.get("last_recording"))
                    if not self.output_released:
                        self.error = result.get("error") or "arm_stop_unconfirmed"
                    elif result.get("state") == "idle":
                        self.error = None
                    else:
                        self.error = result.get("error") or "coordinator_stop_failed"
                except Exception as exc:
                    self.error = str(exc) or "coordinator_stop_unconfirmed"
            self._interrupt()
            self._reap()
            if restart_player:
                self._restart_player()
        finally:
            self.cancel = threading.Event()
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
