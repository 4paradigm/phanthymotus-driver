"""Parent-side client for the CPython 3.12 VMR worker."""

from __future__ import annotations

import asyncio
import json
import os
from pathlib import Path
import socket
import subprocess
import threading
import time


class VmrUnavailable(RuntimeError):
    pass


class ChargeJob:
    def __init__(self, client, job_id):
        self.client = client
        self.job_id = job_id
        self.event = threading.Event()
        self.result = None
        self.error = None

    def wait(self, timeout):
        if not self.event.wait(timeout):
            raise TimeoutError(f"charge job {self.job_id} did not report completion")
        if self.error:
            raise RuntimeError(self.error)
        return self.result

    def cancel(self):
        return self.client.cancel(self.job_id)


class VmrClient:
    def __init__(self, config):
        runtime = Path(os.environ.get("HELIOS_VMR_RUNTIME", config.get("vmr_runtime", "/opt/vmr-runtime")))
        self.python = runtime / "sdk-python/bin/python3.12"
        self.lib = runtime / "vmr-sdk/lib"
        self.host = str(config.get("sdk_host", "192.168.0.100"))
        self.port = int(config.get("sdk_port", 9003))
        self._lock = threading.RLock()
        self._process = None
        self._socket = None
        self._reader = None
        self._serial = 0
        self._responses = {}
        self._jobs = {}
        self._pending_events = {}
        self._ready = False
        self._error = None
        self._watchdog = None
        # Standalone rear-dock perception process. It subscribes to the rear
        # depth-camera point cloud in its OWN interpreter so the high-rate C++
        # callback cannot starve the worker's RPC thread. Writes features to a
        # fixed atomic JSON file that the worker reads on demand.
        self._vision_process = None
        self._vision_env = None
        self.vision_state_path = os.environ.get(
            "HELIOS_DOCK_VISION_PATH", "/tmp/helios-dock-vision.json")
        self.dock_vision_enabled = bool(config.get("dock_vision_enabled", True))
        # Persistent per-run dock logs (the container /tmp is a tmpfs).
        self.trace_dir = str(config.get("dock_trace_dir") or os.path.join(
            os.path.dirname(str(config.get("db_path", "/var/lib/helios-home/docks.db"))),
            "traces"))

    @property
    def installed(self):
        return self.python.is_file() and self.lib.is_dir()

    @property
    def healthy(self):
        """True only when the worker process is alive and the channel is usable."""
        with self._lock:
            return bool(
                self._process is not None
                and self._process.poll() is None
                and self._ready
                and not self._error
            )

    def ensure_alive(self):
        """Restart the worker if it died, so callers never use a stale channel."""
        if not self.healthy:
            self.restart()

    def restart(self):
        self.close()
        self.start()

    def _fail_all(self, message, sock=None):
        """Fail every pending request/job so waiters never hang on a dead worker."""
        error = str(message) or "VMR worker failed"
        with self._lock:
            if sock is not None and self._socket is not sock:
                return
            if self._error is None:
                self._error = error
            self._ready = False
            for waiter in self._responses.values():
                waiter[1] = {"error": error}
                waiter[0].set()
            self._responses.clear()
            for job in self._jobs.values():
                if not job.error:
                    job.error = error
                job.event.set()
            self._jobs.clear()

    def _watchdog_loop(self, process):
        next_vision_check = time.monotonic() + 1.0
        while True:
            with self._lock:
                if self._process is not process:
                    return
            code = process.poll()
            if code is not None:
                print(f"[home] VMR worker exited unexpectedly (code {code})", flush=True)
                self._fail_all(f"VMR worker exited unexpectedly (code {code})")
                return
            if time.monotonic() >= next_vision_check:
                next_vision_check = time.monotonic() + 0.4
                self._revive_vision_process()
            time.sleep(0.2)

    def _revive_vision_process(self):
        """Reap and respawn a dead dock-vision process.

        On the robot the perception child died mid-session and stayed a
        zombie; every later dock then ran blind (or on a frozen state file).
        """
        with self._lock:
            proc = self._vision_process
            env = getattr(self, "_vision_env", None)
        if proc is None or env is None:
            return
        code = proc.poll()        # also reaps the zombie
        if code is None:
            return
        if code != 75:      # 75 = planned restart to flush the SDK queue
            print(f"[home] dock vision exited (code {code}); restarting", flush=True)
        else:
            self._vision_restarts = getattr(self, "_vision_restarts", 0) + 1
        with self._lock:
            if self._vision_process is proc:
                self._vision_process = None
        self._start_vision_process(env)

    def _start_vision_process(self, env):
        """Spawn the standalone dock-vision process (best-effort)."""
        if not self.dock_vision_enabled:
            return
        with self._lock:
            if self._vision_process is not None and self._vision_process.poll() is None:
                return
            self._vision_env = dict(env)
        ven = dict(env)
        ven["VMR_HOST"] = self.host
        ven["VMR_PORT"] = str(self.port)
        try:
            self._vision_process = subprocess.Popen(
                [str(self.python), "-P", "-m", "rokae.helios_home.dock_vision",
                 self.vision_state_path],
                stdin=subprocess.DEVNULL,
                stdout=subprocess.DEVNULL,
                stderr=None,
                env=ven,
            )
        except Exception:
            # Vision is optional; docking degrades to straight reverse.
            self._vision_process = None

    def _stop_vision_process(self):
        with self._lock:
            proc = self._vision_process
            self._vision_process = None
            self._vision_env = None
        if proc is not None and proc.poll() is None:
            proc.terminate()
            try:
                proc.wait(timeout=2)
            except subprocess.TimeoutExpired:
                proc.kill()
                proc.wait()

    def start(self):
        with self._lock:
            if (self._process is not None and self._process.poll() is None
                    and self._ready and not self._error):
                return
            if not self.installed:
                raise VmrUnavailable(f"VMR runtime is not installed under {self.python.parents[1]}")
            self._ready = False
            self._error = None
            self._responses.clear()
            self._jobs.clear()
            self._pending_events.clear()
            parent, child = socket.socketpair()
            env = dict(os.environ)
            env["HELIOS_DOCK_VISION_PATH"] = self.vision_state_path
            if self.trace_dir:
                env["HELIOS_DOCK_TRACE_DIR"] = self.trace_dir
            env["PYTHONPATH"] = os.pathsep.join(
                part for part in ("/driver", str(self.lib), env.get("PYTHONPATH")) if part)
            env["LD_LIBRARY_PATH"] = os.pathsep.join(
                part for part in (str(self.lib), env.get("LD_LIBRARY_PATH")) if part)
            try:
                with child:
                    self._process = subprocess.Popen(
                        [str(self.python), "-P", "-m", "rokae.helios_home.vmr_worker",
                         self.host, str(self.port), str(child.fileno())],
                        stdin=subprocess.DEVNULL,
                        stdout=subprocess.DEVNULL,
                        stderr=None,
                        pass_fds=(child.fileno(),),
                        env=env,
                    )
                self._socket = parent
                self._reader = threading.Thread(target=self._read_loop,
                                                name="helios-home-vmr", daemon=True)
                self._reader.start()
                self._watchdog = threading.Thread(target=self._watchdog_loop,
                                                  args=(self._process,),
                                                  name="helios-home-vmr-watchdog", daemon=True)
                self._watchdog.start()
            except BaseException:
                parent.close()
                raise
        # The worker retries its VMR connection (up to ~11 s worst case).
        deadline = time.monotonic() + 15
        while not self._ready:
            if self._process is not None and self._process.poll() is not None:
                raise VmrUnavailable("VMR worker exited during startup")
            if self._error:
                raise VmrUnavailable(self._error)
            if time.monotonic() >= deadline:
                raise VmrUnavailable("VMR worker did not become ready")
            time.sleep(0.05)
        # Start perception only after the worker holds its VMR connection, so
        # the two processes do not race the RPC server at startup.
        self._start_vision_process(env)

    def _read_loop(self):
        with self._lock:
            sock = self._socket
        try:
            with sock.makefile("r", encoding="utf-8") as stream:
                for line in stream:
                    try:
                        message = json.loads(line)
                    except ValueError:
                        continue
                    if message.get("ready") is True:
                        with self._lock:
                            self._ready = True
                        continue
                    request_id = message.get("id")
                    if request_id is not None:
                        with self._lock:
                            waiter = self._responses.pop(request_id, None)
                        if waiter is not None:
                            waiter[1] = message
                            waiter[0].set()
                        continue
                    if message.get("event") in ("charge_done", "undock_done"):
                        job_id = message.get("job_id")
                        with self._lock:
                            job = self._jobs.get(job_id)
                            if job is None:
                                self._pending_events[job_id] = message
                            else:
                                self._finish_job(job, message)
        except Exception as exc:
            self._fail_all(str(exc) or type(exc).__name__, sock)
        finally:
            # A clean EOF means the worker exited; never leave jobs pending.
            self._fail_all("VMR worker closed the connection", sock)

    def _finish_job(self, job, message):
        if message.get("ok") is True:
            job.result = message.get("result")
        else:
            job.error = message.get("error") or "charge task failed"
        job.event.set()
        self._jobs.pop(job.job_id, None)

    def _request(self, action, args=None, timeout=10):
        with self._lock:
            if self._process is None or self._error:
                raise VmrUnavailable(self._error or "VMR worker is not running")
            if self._process.poll() is not None:
                self._error = "VMR worker exited unexpectedly"
                raise VmrUnavailable(self._error)
            self._serial += 1
            request_id = self._serial
            waiter = [threading.Event(), None]
            self._responses[request_id] = waiter
        try:
            payload = json.dumps({"id": request_id, "action": action, "args": args or {}},
                                 ensure_ascii=False).encode() + b"\n"
            with self._lock:
                self._socket.sendall(payload)
        except Exception as exc:
            with self._lock:
                self._responses.pop(request_id, None)
            raise VmrUnavailable(f"VMR worker send failed: {exc}") from exc
        if not waiter[0].wait(timeout):
            with self._lock:
                self._responses.pop(request_id, None)
            raise TimeoutError(f"VMR {action} did not reply within {timeout}s")
        message = waiter[1]
        if message.get("error") is not None:
            raise RuntimeError(message["error"])
        return message.get("result")

    def snapshot(self):
        return self._request("snapshot", timeout=5)

    def set_dock_type(self, dock_type):
        return self._request("dock_type", {"dock_type": int(dock_type)})

    def undock(self, distance_m=0.4, angle_deg=180):
        response = self._request("undock", {"distance_m": float(distance_m),
                                            "angle_deg": float(angle_deg)}, timeout=10)
        job = ChargeJob(self, response["job_id"])
        with self._lock:
            pending = self._pending_events.pop(job.job_id, None)
            if pending is not None:
                self._finish_job(job, pending)
            else:
                self._jobs[job.job_id] = job
        return job

    def relay(self, state):
        return self._request("relay", {"state": bool(state)})

    def charge(self, x, y, theta, *, dock_type=None, timeout=900,
               stop_dist=None, slow_dist=None, approach=True, coarse_dock=True,
               coarse_max_distance=0.3, dock_method="vslot", dock_opts=None,
               navigate=True, nav_standoff=0.0):
        args = {"x": float(x), "y": float(y), "theta": float(theta), "timeout": timeout,
                "approach": bool(approach), "coarse_dock": bool(coarse_dock),
                "navigate": bool(navigate), "nav_standoff": float(nav_standoff or 0.0),
                "coarse_max_distance": float(coarse_max_distance),
                "dock_method": str(dock_method), "dock_opts": dock_opts or {}}
        if dock_type is not None:
            args["dock_type"] = int(dock_type)
        if stop_dist is not None:
            args["stop_dist"] = float(stop_dist)
        if slow_dist is not None:
            args["slow_dist"] = float(slow_dist)
        response = self._request("charge", args, timeout=10)
        job = ChargeJob(self, response["job_id"])
        with self._lock:
            pending = self._pending_events.pop(job.job_id, None)
            if pending is not None:
                self._finish_job(job, pending)
            else:
                self._jobs[job.job_id] = job
        return job

    def cancel(self, job_id):
        result = self._request("cancel", {"job_id": job_id}, timeout=10)
        if not isinstance(result, dict) or result.get("stopped") is not True:
            raise RuntimeError("VMR did not confirm the charge task stopped")
        with self._lock:
            job = self._jobs.pop(job_id, None)
        if job is not None:
            job.error = "charge task cancelled"
            job.event.set()
        return result

    def close(self):
        self._stop_vision_process()
        with self._lock:
            process = self._process
            sock = self._socket
            self._process = None
            self._ready = False
        # Intentional shutdown still has to release every waiter/job.
        self._fail_all("VMR worker stopped", sock)
        with self._lock:
            if self._socket is not None:
                try:
                    self._socket.close()
                except OSError:
                    pass
                self._socket = None
        if process is not None and process.poll() is None:
            process.terminate()
            try:
                process.wait(timeout=3)
            except subprocess.TimeoutExpired:
                process.kill()
                process.wait()
