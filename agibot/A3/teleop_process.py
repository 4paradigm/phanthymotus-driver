"""Low-frequency MCP proxy for a dedicated teleoperation process tree.

Input, feedback/FK, session, numerical IPC and reference installation all live
outside the general A3 driver interpreter.
Lifecycle/status use a bounded local socket, not per-frame Python callbacks.
"""
from __future__ import annotations

from contextlib import nullcontext
import os
from pathlib import Path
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
from .teleop_motion_player import MotionPlayer
from .teleop_output import ArmLease
from .teleop_replay import validate_speed_scale
from .teleop_trajectory import DEFAULT_RECORDING_DIR, RECORDING_NAME, trajectory_store
from .teleop_worker import DeadlineSocket, python_command


class _AdmittedReplay(str):
    __slots__ = ()
    response_mark = "a3_replay_admitted"


class TeleopProcessCard:
    PREFIX = "teleop_control"

    def __init__(self, plugin_config=None, namespace="agibot_a3", executor=None, *, command=None):
        self.plugin_config = dict(plugin_config or {})
        self.namespace, self.executor = namespace, executor
        self.command = command  # Internal fault fixture injection, never an MCP argument.
        self.lock = threading.Lock()
        self.player = MotionPlayer()
        self.player_guard = nullcontext
        self.output_released = True
        self.player_lease = ArmLease(self.plugin_config.get("arm_output_lock") or os.environ.get(
            "A3_OUTPUT_LOCK_PATH", "/opt/phanthy-motus/data/a3-arm-output.lock"))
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
        schema = tool["inputSchema"]
        # Keep service management in the card's operator page, outside the
        # public teleoperation actions offered to automation.
        actions = schema["properties"]["action"]
        actions["enum"] = ["motion_player", *actions["enum"], "player_status", "player_start", "player_stop"]
        titles = {"motion_player": "motion_player 开关", "set_speed": "实时调速", "speed_info": "查询当前倍速"}
        actions["oneOf"] = [{"const": a, "title": titles.get(a, a)} for a in actions["enum"]]
        schema["x-workbench"] = {
            "protocol": "motus.workbench/1", "title": "A3 · motion_player 开关",
            "entry": "motion_player", "actions": ["info", "stop", "player_status", "player_start", "player_stop"],
        }
        tool["description"] += "遥操前请在本卡选择「motion_player 开关」并点击执行，手动关闭服务。停止项目后手动开启服务。"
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
            "motion_player": self.player.status(),
            "coordinator_pid": None, "topic_in": tool["topic_in"], "topic_out": tool["topic_out"]}

    def _switch_blocked(self):
        if self.plugin_config.get("default_mode") != "live":
            return "preview_only"
        if self.process is not None or (self.last_action and self.last_action["status"] == "running"):
            return "teleop_active"
        if not self.output_released:
            return "arm_stop_unconfirmed"
        return None

    def _manual_player(self, action, args):
        if action == "motion_player":
            page = Path(__file__).with_name("skill_workbench") / "motion_player.html"
            return {"protocol": "motus.workbench/1", "html": page.read_text(encoding="utf-8")}
        if action == "player_status":
            # No coordinator RPC or arm lease for a read, even during tracking.
            value = MotionPlayer().refresh()
            reason = self._switch_blocked() or value["error"]
            if not reason:
                try:
                    with self.player_guard():
                        pass
                except RuntimeError as exc:
                    reason = str(exc)
            return {"state": value["state"], "can_switch": not reason, "reason": reason}
        if args.get("execute") is not True:
            return {"state": "error", "error": "user_confirmation_required"}
        if not self.lock.acquire(blocking=False):
            return {"state": "error", "error": "motion_player_arm_output_busy"}
        try:
            reason = self._switch_blocked()
            if reason:
                return {"state": "error", "error": reason}
            with self.player_guard():
                self.player_lease.acquire()
                try:
                    value = self.player.set_running(action == "player_start")
                finally:
                    self.player_lease.release()
            if value["state"] == "stopped" and self.error in (
                    "motion_player_port_56444_still_listening", "motion_player_status_unverifiable"):
                self.error = None
            return {"state": value["state"], "can_switch": True, "reason": None}
        except (OSError, ValueError):
            return {"state": "error", "error": "motion_player_arm_output_busy"}
        except RuntimeError as exc:
            return {"state": "error", "error": str(exc)}
        finally:
            self.lock.release()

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
        if action in ("motion_player", "player_status", "player_start", "player_stop"):
            return self._manual_player(action, args)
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
        if action not in ("start", "record_start", "record_stop", "start_difference", "play", "set_speed", "speed_info"):
            return {**self._idle(), "state": "error", "error": "unsupported_preview_action"}
        # The teaching workbench's session binding is not an MCP parameter.
        clean = {k: v for k, v in args.items() if k in (
            "mode", "motion_player_stopped", "input_topic", "instance_id", "filename", "execute")}
        if action == "play" and "speed_scale" in args:
            clean["speed_scale"] = args["speed_scale"]
        if action in ("set_speed", "speed_info"):
            # A play may finish loading while this call waits for the lock.
            # Bind an implicit request to the action visible at entry, even if idle.
            clean = {"action_id": args.get("action_id", (self.last_action or {}).get("action_id")),
                     "speed_scale": args.get("speed_scale")}
        with self.lock:
            return self._request(action, clean)

    def teaching(self, action, session_id, **args):
        with self.lock:
            if action not in ("record_start", "finish", "start_difference", "play", "set_speed", "speed_info"):
                raise ValueError("unsupported_teaching_action")
            if not session_id or session_id != self.epoch or self.cancel.is_set():
                if action == "speed_info":
                    return {"active": False, "speed_scale": 1.}
                return {"state": "error", "error": "teaching_session_changed"}
            if action in ("set_speed", "speed_info") and not args.get("action_id"):
                return {"state": "error", "error": "no_adjustable_replay"}
            return self._request(action, args)

    def _request(self, action, args):
        adjusting = action in ("set_speed", "speed_info")
        running = self.last_action and self.last_action["status"] == "running"
        if adjusting:
            # The parent serializes admission, completion and tempo RPCs. Never
            # let a late workbench request adjust the next replay or session.
            if (not running or not self.process or self.cancel.is_set() or
                    args.get("action_id") != self.last_action["action_id"]):
                if action == "speed_info":
                    return {"active": False, "speed_scale": 1.}
                return {"state": "error", "error": "no_adjustable_replay"}
            args = {"speed_scale": args.get("speed_scale")} if action == "set_speed" else {}
        elif running:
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
        if action == "play" and args.get("execute") is not True:
            return {"state": "error", "error": "use_inspect_before_replay"}
        if action in ("play", "set_speed"):
            # Reject invalid JSON numbers before writing to the coordinator
            # socket. A bad tempo must not terminate an in-flight session.
            try:
                validate_speed_scale(args.get("speed_scale", 1.))
            except ValueError as exc:
                return {"state": "error", "error": str(exc)}
        try:
            if initial:
                self.cancel.clear()
                self.error = None
                if self.plugin_config.get("default_mode") == "live":
                    self.player.require_stopped()
                self._spawn()
                if self.cancel.is_set():
                    return {"state": "error", "error": "coordinator_request_cancelled"}
                self.output_released = False
            result = self._rpc(action, args, 3. if adjusting else 25.)
            if self.cancel.is_set():
                # A concurrent stop owns cleanup. Return the lock to it with
                # the RPC channel intact so it can obtain the stop receipt.
                return {"state": "error", "error": "coordinator_request_cancelled"}
            if result.get("state") == "error":
                if initial:
                    self.output_released = result.get("output_active") is False
                    raise ValueError(result.get("error") or "preview_start_failed")
                return result
            if adjusting:
                return {**result, "action_id": self.last_action["action_id"]}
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
                        "session_id": self.epoch, "motion_player": self.player.status()}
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
