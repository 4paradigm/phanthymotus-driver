"""Isolated worker process for Tianyi 2.0 `head_servo`.

Keeps `HeadServoPlugin` (domain-0 `/head/status`, `/power/board/key_status`,
`/head/cmd_pos`, domain-42 `BridgedSubscription` on `/actucore/navi/head_cmd`,
`ControlSink`, and the watchdog loop) in its own Python process so heavy
camera/depth/status threads in `main.py` cannot starve `head_servo` via the
GIL or delay incoming commands past their 200 ms TTL.

`main.py` only holds a lightweight MCP lifecycle facade (`start`, `stop`,
`pause`, `resume`, `info`, `config`) communicating over a private Unix
`socketpair`; zero ROS 2 data traffic crosses `main.py`.
"""

from __future__ import annotations

import sys
from pathlib import Path


_WORKER_DIR = str(Path(__file__).resolve().parent)
if _WORKER_DIR not in sys.path and (Path(_WORKER_DIR) / "servo_ipc.py").is_file():
    sys.path.insert(0, _WORKER_DIR)

from servo_ipc import (
    install_child_logging as _install_child_logging_shared,
    recv_exact as _recv_exact,
    recv_packet as _recv_packet,
    send_packet as _send_packet,
    terminate_process_group as _terminate_process_group,
)


def _install_child_logging():
    _install_child_logging_shared("head-servo-worker", __file__)


if __name__ == "__main__":
    _install_child_logging()

import copy
import json
import os
import socket
import subprocess
import threading
import uuid

from head_servo import HeadServoPlugin as _Core

_RPC_TIMEOUT_S = 5.0
_INIT_TIMEOUT_S = 10.0
_STOP_WAIT_S = 2.0
_FAULT_GRACE_S = 0.5
_CONFIG_KEYS = (
    "dry_run",
    "max_wy",
    "max_wz",
    "angular_acceleration",
    "pitch_min_deg",
    "pitch_max_deg",
    "yaw_min_deg",
    "yaw_max_deg",
    "max_lead_deg",
)


class _ChildROS2:
    """Private dual-domain ROS 2 runtime inside the `head_servo` worker process."""

    def __init__(self):
        vendor = "/work/dds_profile.xml"
        if not os.environ.get("FASTRTPS_DEFAULT_PROFILES_FILE") and os.path.exists(vendor):
            os.environ["FASTRTPS_DEFAULT_PROFILES_FILE"] = vendor

        import rclpy
        from rclpy.context import Context
        from rclpy.executors import SingleThreadedExecutor
        import bridge_integration

        self._rclpy = rclpy
        self._stop = threading.Event()

        self.ctx_tianyi = Context()
        rclpy.init(context=self.ctx_tianyi, domain_id=0)
        self.executor_tianyi = SingleThreadedExecutor(context=self.ctx_tianyi)

        self.ctx_core = Context()
        rclpy.init(context=self.ctx_core, domain_id=42)
        self.executor_core = SingleThreadedExecutor(context=self.ctx_core)

        # Route domain-42 subscriptions directly to socket_bridge.py so inbound
        # /actucore/navi/head_cmd bypasses main.py completely.
        bridge_integration.enable(self.ctx_core)

        self._threads = [
            threading.Thread(
                target=self._spin,
                args=(self.executor_tianyi, self.ctx_tianyi),
                name="head-servo-d0",
                daemon=True,
            ),
            threading.Thread(
                target=self._spin,
                args=(self.executor_core, self.ctx_core),
                name="head-servo-d42",
                daemon=True,
            ),
        ]
        for t in self._threads:
            t.start()

    def _spin(self, executor, ctx):
        while not self._stop.is_set() and self._rclpy.ok(context=ctx):
            try:
                executor.spin_once(timeout_sec=0.05)
            except Exception:
                if self._stop.is_set():
                    break

    def shutdown(self):
        self._stop.set()
        for t in self._threads:
            t.join(timeout=1.0)
        for executor, ctx in (
            (self.executor_tianyi, self.ctx_tianyi),
            (self.executor_core, self.ctx_core),
        ):
            try:
                executor.shutdown()
            except Exception:
                pass
            try:
                self._rclpy.shutdown(context=ctx)
            except Exception:
                pass


def _child(control_fd: int, *, ros2_factory=None) -> None:
    """Worker process main loop: owns ROS 2 subscriptions, ControlSink, and watchdog."""
    if ros2_factory is None:
        _install_child_logging()
    control = socket.socket(fileno=control_fd)
    ros2 = None
    core = None
    session = ""

    try:
        while True:
            request = _recv_packet(control)
            op = request.get("op")
            if core is None:
                if op != "init":
                    raise ValueError("head_servo worker must be initialized first")
                ros2 = (ros2_factory or _ChildROS2)()
                core = _Core(request["config"], request["namespace"], ros2)
                session = str(request.get("session") or "")
                result = core.dispatch("info", {})
            else:
                if request.get("session") != session:
                    raise ValueError("head_servo worker session mismatch")
                if op == "shutdown":
                    result = core.stop()
                else:
                    result = core.dispatch(op, request.get("args") or {})
            _send_packet(
                control,
                {"session": session, "id": request["id"], "result": result},
            )
            if op == "shutdown":
                break
    except (EOFError, OSError):
        pass
    finally:
        if core is not None:
            try:
                core.stop()
            except Exception:
                pass
            for attr in ("_pub_node", "_sub_node"):
                node = getattr(core, attr, None)
                if node is not None and hasattr(node, "destroy_node"):
                    try:
                        node.destroy_node()
                    except Exception:
                        pass
        if ros2 is not None:
            try:
                ros2.shutdown()
            except Exception:
                pass
        try:
            control.close()
        except OSError:
            pass


class HeadServoPlugin:
    """MCP facade in `main.py` backed by an isolated `head_servo_process` worker."""

    PREFIX = "head_servo"

    def __init__(self, config: dict, namespace: str, ros2, conflict=None):
        self._config = dict(config)
        self._namespace = namespace
        self._ros2 = ros2
        self._conflict = conflict or (lambda: "")
        # Local model serves get_tool(), idle config/info, and pre-RPC validation
        # without ever opening ROS 2 nodes in main.py.
        self._model = _Core(config, namespace, None)
        self._rpc_lock = threading.RLock()
        self._state_lock = threading.RLock()
        self._process: subprocess.Popen | None = None
        self._control_socket: socket.socket | None = None
        self._session = ""
        self._request_id = 0
        self._reserves_head = False
        self._stopping = False
        self._fault = ""
        self._last_info = self._model.dispatch("info", {})

    def get_tool(self) -> dict:
        return self._model.get_tool()

    def start(self):
        """Bundle lazy-start hook, intentionally inert."""

    def reserves_head(self) -> bool:
        with self._state_lock:
            return (
                self._reserves_head
                and not self._fault
                and not self._stopping
                and self._process is not None
                and self._process.poll() is None
            )

    def _sync_config_from_model(self) -> None:
        self._config.update({
            "dry_run": self._model._dry_run,
            "max_wy": self._model._max_wy,
            "max_wz": self._model._max_wz,
            "angular_acceleration": self._model._angular_accel,
            "pitch_min_deg": self._model._pitch_min_deg,
            "pitch_max_deg": self._model._pitch_max_deg,
            "yaw_min_deg": self._model._yaw_min_deg,
            "yaw_max_deg": self._model._yaw_max_deg,
            "max_lead_deg": self._model._max_lead_deg,
        })

    def _validate_start_topic(self, args: dict) -> str | None:
        raw_topic = args.get("input_topic")
        topic = raw_topic.strip() if isinstance(raw_topic, str) else ""
        if not topic:
            topics = args.get("input_topics")
            if isinstance(topics, list) and topics and isinstance(topics[0], str):
                topic = topics[0].strip()
        if not topic:
            return "input_topic is required; connect a control/head_velocity source"
        if not topic.startswith("/"):
            return "input_topic must be an absolute ROS topic"
        return None

    def _spawn(self) -> None:
        parent_control, child_control = socket.socketpair()
        parent_control.settimeout(_INIT_TIMEOUT_S)
        self._session = uuid.uuid4().hex
        try:
            self._process = subprocess.Popen(
                [
                    sys.executable,
                    "-u",
                    str(Path(__file__).resolve()),
                    "--control-fd",
                    str(child_control.fileno()),
                ],
                pass_fds=(child_control.fileno(),),
                stdin=subprocess.DEVNULL,
                close_fds=True,
                start_new_session=True,
            )
        except Exception:
            parent_control.close()
            raise
        finally:
            child_control.close()
        self._control_socket = parent_control
        self._rpc("init", config=self._config, namespace=self._namespace)
        parent_control.settimeout(_RPC_TIMEOUT_S)

    def _rpc(self, op: str, **extra):
        self._request_id += 1
        request_id = self._request_id
        _send_packet(
            self._control_socket,
            {"id": request_id, "session": self._session, "op": op, **extra},
        )
        reply = _recv_packet(self._control_socket)
        if reply.get("id") != request_id or reply.get("session") != self._session:
            raise RuntimeError("invalid head_servo worker acknowledgement")
        result = reply["result"]
        if isinstance(result, dict) and "counts" in result:
            self._last_info = copy.deepcopy(result)
        return result

    def _terminate_group(self) -> None:
        _terminate_process_group(self._process, wait_timeout_s=1.0)

    def _mark_fault(self, reason: str) -> None:
        with self._state_lock:
            self._reserves_head = False
            if self._fault or self._stopping:
                return
            self._fault = str(reason)
        # Wake the child via EOF first so its `finally: core.stop()` can publish
        # a feedback-anchored brake hold before we resort to SIGKILL.
        sock = self._control_socket
        if sock is not None:
            try:
                sock.shutdown(socket.SHUT_RDWR)
            except OSError:
                pass
        process = self._process
        if process is not None and process.poll() is None:
            try:
                process.wait(timeout=_FAULT_GRACE_S)
            except Exception:
                pass
            if process.poll() is None:
                self._terminate_group()

    def _decorate(self, result, *, is_info: bool = False):
        if not isinstance(result, dict):
            return result
        out = copy.deepcopy(result)
        if "counts" in out:
            alive = bool(
                self._process is not None
                and self._process.poll() is None
                and not self._fault
            )
            out["worker"] = {
                "mode": "process_worker",
                "pid": self._process.pid if self._process is not None else None,
                "alive": alive,
            }
            if self._fault:
                out["state"] = "error"
                out["last_error"] = self._fault
                out["last"] = {"verdict": "ERROR", "reason": self._fault}
                if not is_info:
                    out["error"] = self._fault
        return out

    def dispatch(self, action: str, args: dict):
        args = args or {}
        if action == "stop":
            return self.stop()
        if action not in ("start", "pause", "resume", "info", "config"):
            return None

        with self._rpc_lock:
            try:
                json.dumps(args, allow_nan=False)
            except (ValueError, TypeError) as exc:
                return {"state": "error", "error": str(exc)}

            if action == "start":
                topic_err = self._validate_start_topic(args)
                if topic_err:
                    return {"state": "error", "error": topic_err}
            if action in ("start", "config"):
                _, cfg_err = self._model._validate_config(args)
                if cfg_err:
                    return {"state": "error", "error": cfg_err}

            if (
                self._process is not None
                and self._process.poll() is not None
                and not self._stopping
            ):
                self._mark_fault(
                    "head_servo worker process exited; stop/start the card"
                )

            if self._fault:
                return self._decorate(self._last_info, is_info=(action == "info"))

            if action == "start" and self._process is None:
                problem = self._conflict()
                if problem:
                    return {"state": "error", "error": problem}
            elif action == "resume":
                problem = self._conflict()
                if problem:
                    return {"state": "error", "error": problem}

            if self._process is None:
                if action != "start":
                    result = self._model.dispatch(action, args)
                    if action == "config" and isinstance(result, dict) and result.get("state") != "error":
                        self._sync_config_from_model()
                    self._last_info = self._model.dispatch("info", {})
                    return self._decorate(result, is_info=(action == "info"))
                try:
                    self._spawn()
                except Exception as exc:
                    self._mark_fault(f"head_servo worker start failed: {exc}")
                    return self._decorate(self._last_info, is_info=False)

            try:
                result = self._rpc(action, args=args)
            except Exception as exc:
                self._mark_fault(f"head_servo worker RPC failed: {exc}")
                return self._decorate(self._last_info, is_info=(action == "info"))

            if isinstance(result, dict):
                state = result.get("state")
                if action in ("start", "pause", "resume") and state in ("running", "paused", "idle"):
                    with self._state_lock:
                        self._reserves_head = (state == "running")
                if action in ("start", "config") and state in ("idle", "running", "paused"):
                    cfg_patch = {k: args[k] for k in _CONFIG_KEYS if k in args}
                    if cfg_patch:
                        self._model.dispatch("config", cfg_patch)
                        self._sync_config_from_model()
            return self._decorate(result, is_info=(action == "info"))

    def _cleanup(self) -> None:
        sock, self._control_socket = self._control_socket, None
        if sock is not None:
            try:
                sock.close()
            except OSError:
                pass
        self._process = None
        self._session = ""

    def stop(self) -> dict:
        with self._rpc_lock:
            with self._state_lock:
                self._stopping = True
                self._reserves_head = False
            try:
                if self._process is not None:
                    if not self._fault and self._control_socket is not None:
                        try:
                            self._rpc("stop", args={})
                        except Exception:
                            pass
                        try:
                            self._rpc("shutdown")
                        except Exception:
                            pass
                    try:
                        self._process.wait(timeout=_STOP_WAIT_S)
                    except Exception:
                        self._terminate_group()
                self._cleanup()
                with self._state_lock:
                    self._fault = ""
                self._last_info = self._model.dispatch("info", {})
                return {"state": "idle"}
            finally:
                with self._state_lock:
                    self._stopping = False


if __name__ == "__main__":
    import argparse

    parser = argparse.ArgumentParser()
    parser.add_argument("--control-fd", required=True, type=int)
    options = parser.parse_args()
    _child(options.control_fd)
