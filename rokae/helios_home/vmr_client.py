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

    @property
    def installed(self):
        return self.python.is_file() and self.lib.is_dir()

    def start(self):
        with self._lock:
            if self._process is not None:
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
            except BaseException:
                parent.close()
                raise
        deadline = time.monotonic() + 8
        while not self._ready:
            if self._process is not None and self._process.poll() is not None:
                raise VmrUnavailable("VMR worker exited during startup")
            if self._error:
                raise VmrUnavailable(self._error)
            if time.monotonic() >= deadline:
                raise VmrUnavailable("VMR worker did not become ready")
            time.sleep(0.05)

    def _read_loop(self):
        try:
            with self._socket.makefile("r", encoding="utf-8") as stream:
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
                    if message.get("event") == "charge_done":
                        job_id = message.get("job_id")
                        with self._lock:
                            job = self._jobs.get(job_id)
                            if job is None:
                                self._pending_events[job_id] = message
                            else:
                                self._finish_job(job, message)
        except Exception as exc:
            with self._lock:
                self._error = str(exc) or type(exc).__name__
                for waiter in self._responses.values():
                    waiter[1] = {"error": self._error}
                    waiter[0].set()
                self._responses.clear()
                for job in self._jobs.values():
                    job.error = self._error
                    job.event.set()
                self._jobs.clear()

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
        return self._request("undock", {"distance_m": float(distance_m),
                                        "angle_deg": float(angle_deg)}, timeout=60)

    def relay(self, state):
        return self._request("relay", {"state": bool(state)})

    def charge(self, x, y, theta, *, dock_type=None, timeout=900):
        args = {"x": float(x), "y": float(y), "theta": float(theta), "timeout": timeout}
        if dock_type is not None:
            args["dock_type"] = int(dock_type)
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
        with self._lock:
            process = self._process
            self._process = None
            self._ready = False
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
