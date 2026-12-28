#!/usr/bin/env python3
"""Dedicated subprocess host + parent proxy for RgbdCameraPlugin.

Isolates the Orbbec RGB-D + IMU Domain-0 subscribers and image compression
worker into a separate Python interpreter / GIL so Tianyi's 2,249 msg/s
bodyctrl traffic in main.py cannot starve /camera/head/depth delivery.

Outbound topics (/camera/head, /camera/head/depth, /camera/rgbd/imu,
/camera/rgbd/body_mount) go directly from this child process to
socket_bridge.py via BridgedPublisher (zero extra IPC hops on the hot path).
Low-frequency lifecycle RPCs (acquire, release, status, stop), 20 Hz neck/body
FK joint snapshots, and throttled monitor heartbeats travel over stdin/stdout
JSON lines.
"""
from __future__ import annotations

import atexit
import json
import os
import subprocess
import sys
import threading
import time
from collections import deque
from pathlib import Path
from types import SimpleNamespace


class _PipeJointSource:
    """Minimal joint_source adapter fed by 20 Hz snapshots from parent StatePlugin."""

    def __init__(self):
        self._lock = threading.Lock()
        self._history = {
            "leg": deque(maxlen=64),
            "waist": deque(maxlen=64),
            "head": deque(maxlen=64),
        }

    def update(self, stamp_ns: int, groups: dict):
        if not isinstance(stamp_ns, int) or stamp_ns <= 0 or not isinstance(groups, dict):
            return
        with self._lock:
            for name in ("leg", "waist", "head"):
                vals = groups.get(name)
                if isinstance(vals, dict) and vals:
                    parsed = {int(k): float(v) for k, v in vals.items()}
                    self._history[name].append((stamp_ns, parsed))

    def sample_motor_positions(self, group: str, stamp_ns: int):
        with self._lock:
            buf = self._history.get(group)
            if not buf:
                return None
            # Find sample closest to stamp_ns (within 0.5 s).
            best = min(buf, key=lambda item: abs(item[0] - stamp_ns))
            if abs(best[0] - stamp_ns) > 500_000_000:
                return None
            return dict(best[1])


class _DummyExecutor:
    def add_node(self, node):
        pass

    def remove_node(self, node):
        pass


def _run_child(rpc_fd=None):
    """Child process entrypoint: hosts RgbdCameraPlugin on its own GIL."""
    script_dir = str(Path(__file__).resolve().parent)
    if script_dir not in sys.path:
        sys.path.insert(0, script_dir)

    # Install atomic line writer on inherited container stdout/stderr and send
    # JSON-RPC exclusively over the dedicated pipe fd (never touching fd 1/2).
    from common import logsafe
    logsafe.install()
    if rpc_fd is None:
        raise RuntimeError("_run_child requires --rpc-fd <fd>")
    rpc_out = os.fdopen(int(rpc_fd), "w", buffering=1)

    # Read initial startup config line from stdin before initializing ROS 2.
    init_line = sys.stdin.readline()
    if not init_line:
        return
    init_msg = json.loads(init_line)
    config = init_msg.get("config") or {}
    namespace = init_msg["namespace"]
    enable_bridge = bool(init_msg.get("enable_bridge", True))

    import rclpy
    from rclpy.context import Context
    import bridge_integration
    from device import CameraPlugin
    from rgbd_camera import RgbdCameraPlugin

    ctx_tianyi = Context()
    rclpy.init(context=ctx_tianyi, domain_id=0)
    ctx_core = Context()
    rclpy.init(context=ctx_core, domain_id=42)
    if enable_bridge:
        bridge_integration.enable(ctx_core)

    ros2_shim = SimpleNamespace(
        ctx_tianyi=ctx_tianyi,
        ctx_core=ctx_core,
        executor_core=_DummyExecutor(),
    )
    joint_source = _PipeJointSource()
    plugin = RgbdCameraPlugin(
        config,
        namespace,
        ros2_shim,
        clock_step_fn=CameraPlugin._orbbec_host_clock_step_ns,
        restart_camera_fn=CameraPlugin._restart_orbbec_service,
        joint_source=joint_source,
    )

    out_lock = threading.Lock()

    def _emit(payload: dict):
        line = json.dumps(payload, separators=(",", ":")) + "\n"
        with out_lock:
            try:
                rpc_out.write(line)
                rpc_out.flush()
            except Exception:
                pass

    last_color_hb = [0.0]
    last_imu_ev = {"gyro": 0.0, "accel": 0.0}

    def _on_color(_msg):
        now = time.monotonic()
        if now - last_color_hb[0] >= 0.25:
            last_color_hb[0] = now
            _emit({"event": "color_monitor"})

    def _on_imu(kind, msg):
        now = time.monotonic()
        if now - last_imu_ev.get(kind, 0.0) < 0.05:
            return
        last_imu_ev[kind] = now
        try:
            vec = msg.angular_velocity if kind == "gyro" else msg.linear_acceleration
            st = msg.header.stamp
            _emit({
                "event": "imu_observer",
                "kind": kind,
                "sec": int(st.sec),
                "nanosec": int(st.nanosec),
                "x": float(vec.x),
                "y": float(vec.y),
                "z": float(vec.z),
            })
        except Exception:
            pass

    plugin.color_monitor = _on_color
    plugin.imu_observer = _on_imu

    def _snapshot():
        with plugin.lock:
            return {
                "running": bool(plugin.running),
                "error": plugin.error,
                "client_epochs": dict(plugin.client_epochs),
                "outputs": plugin._outputs(),
                "declarations": plugin._declarations(),
                "imu_status": plugin._imu_status(),
                "body_mount_status": plugin._body_mount_status(),
                "source_status_none": plugin._source_status(None),
                "source_status_color": plugin._source_status("color"),
                "source_status_depth": plugin._source_status("depth"),
            }

    _emit({"event": "ready", "snapshot": _snapshot()})

    try:
        for raw_line in sys.stdin:
            raw_line = raw_line.strip()
            if not raw_line:
                continue
            try:
                req = json.loads(raw_line)
            except Exception:
                continue
            cmd = req.get("cmd")
            req_id = req.get("id")
            if cmd == "joints":
                joint_source.update(req.get("stamp_ns", 0), req.get("groups") or {})
                continue
            try:
                if cmd == "acquire":
                    plugin.acquire(req["kind"])
                    _emit({"id": req_id, "ok": True, "snapshot": _snapshot()})
                elif cmd == "release":
                    plugin.release(req["kind"])
                    _emit({"id": req_id, "ok": True, "snapshot": _snapshot()})
                elif cmd == "status":
                    _emit({"id": req_id, "ok": True, "snapshot": _snapshot()})
                elif cmd == "stop":
                    plugin.stop()
                    _emit({"id": req_id, "ok": True})
                    break
                else:
                    _emit({"id": req_id, "ok": False, "error": f"unknown cmd: {cmd}"})
            except Exception as exc:
                _emit({"id": req_id, "ok": False, "error": str(exc)})
    finally:
        try:
            plugin.stop()
        except Exception:
            pass
        for ctx in (ctx_core, ctx_tianyi):
            try:
                rclpy.shutdown(context=ctx)
            except Exception:
                pass


class RgbdCameraProcessProxy:
    """Parent-side proxy matching RgbdCameraPlugin's interface for RgbdInputCard."""

    def __init__(self, config: dict, namespace: str, *, enable_bridge: bool = True,
                 joint_source=None):
        self._config = dict(config or {})
        self._namespace = namespace
        self._enable_bridge = bool(enable_bridge)
        self.root = "/" + namespace + "/camera/rgbd"
        self.lock = threading.RLock()
        self.color_monitor = None
        self.imu_observer = None
        self.joint_source = joint_source
        self._stopped = False
        self._req_lock = threading.Lock()
        self._write_lock = threading.Lock()
        self._next_id = 1
        self._pending = {}
        self._ready = threading.Event()
        self._snapshot = {
            "running": False,
            "error": None,
            "client_epochs": {},
            "outputs": [],
            "declarations": [],
            "imu_status": {"state": "idle"},
            "body_mount_status": {"state": "idle"},
            "source_status_none": {"state": "idle"},
            "source_status_color": {"state": "idle"},
            "source_status_depth": {"state": "idle"},
        }
        self._last_status_fetch = 0.0

        rpc_r, rpc_w = os.pipe()
        try:
            self._proc = subprocess.Popen(
                [sys.executable, str(Path(__file__).resolve()), "--child", "--rpc-fd", str(rpc_w)],
                stdin=subprocess.PIPE,
                stdout=None,
                stderr=None,  # inherit parent stdout/stderr directly for container logs
                pass_fds=(rpc_w,),
                text=True,
                bufsize=1,
            )
        except Exception:
            os.close(rpc_r)
            os.close(rpc_w)
            raise
        os.close(rpc_w)
        self._rpc_rx = os.fdopen(rpc_r, "r", buffering=1)
        self._reader_thread = threading.Thread(
            target=self._read_loop, daemon=True, name="rgbd_proc_reader"
        )
        self._reader_thread.start()
        self._send_raw({
            "config": self._config,
            "namespace": self._namespace,
            "enable_bridge": self._enable_bridge,
        })
        if not self._ready.wait(timeout=15.0):
            self.stop()
            raise RuntimeError("rgbd_camera_process failed to become ready within 15s")
        self._joint_thread = threading.Thread(
            target=self._joint_push_loop, daemon=True, name="rgbd_proc_joints"
        )
        self._joint_thread.start()
        atexit.register(self.stop)

    @property
    def color_topic(self):
        return self.root.rsplit("/camera/rgbd", 1)[0] + "/camera/head"

    @property
    def depth_topic(self):
        return self.root.rsplit("/camera/rgbd", 1)[0] + "/camera/head/depth"

    @property
    def running(self):
        with self.lock:
            return bool(self._snapshot.get("running", False))

    @property
    def error(self):
        with self.lock:
            return self._snapshot.get("error")

    @property
    def client_epochs(self):
        with self.lock:
            return dict(self._snapshot.get("client_epochs") or {})

    def _send_raw(self, payload: dict):
        line = json.dumps(payload, separators=(",", ":")) + "\n"
        with self._write_lock:
            if self._proc.stdin is not None and self._proc.poll() is None:
                self._proc.stdin.write(line)
                self._proc.stdin.flush()

    def _rpc(self, cmd: str, timeout: float = 15.0, **kwargs):
        if self._proc.poll() is not None:
            raise RuntimeError("rgbd_camera_process is not running")
        ev = threading.Event()
        holder = {}
        with self._req_lock:
            req_id = self._next_id
            self._next_id += 1
            self._pending[req_id] = (ev, holder)
        try:
            self._send_raw({"id": req_id, "cmd": cmd, **kwargs})
            if not ev.wait(timeout=timeout):
                raise TimeoutError(f"rgbd_camera_process rpc '{cmd}' timed out")
            resp = holder.get("resp") or {}
            if not resp.get("ok"):
                raise RuntimeError(resp.get("error") or f"rgbd_camera_process rpc '{cmd}' failed")
            if "snapshot" in resp:
                with self.lock:
                    self._snapshot = resp["snapshot"]
                    self._last_status_fetch = time.monotonic()
            return resp
        finally:
            with self._req_lock:
                self._pending.pop(req_id, None)

    def _read_loop(self):
        rx = getattr(self, "_rpc_rx", None)
        if rx is None:
            return
        for line in rx:
            line = line.strip()
            if not line:
                continue
            try:
                msg = json.loads(line)
            except Exception:
                continue
            event = msg.get("event")
            if event == "ready":
                with self.lock:
                    self._snapshot = msg.get("snapshot") or self._snapshot
                    self._last_status_fetch = time.monotonic()
                self._ready.set()
            elif event == "color_monitor":
                cb = self.color_monitor
                if cb is not None:
                    try:
                        cb(None)
                    except Exception:
                        pass
            elif event == "imu_observer":
                cb = self.imu_observer
                if cb is not None:
                    try:
                        kind = msg["kind"]
                        vec = SimpleNamespace(x=msg["x"], y=msg["y"], z=msg["z"])
                        stamp = SimpleNamespace(sec=msg["sec"], nanosec=msg["nanosec"])
                        fake_msg = SimpleNamespace(
                            header=SimpleNamespace(stamp=stamp),
                            angular_velocity=vec,
                            linear_acceleration=vec,
                        )
                        cb(kind, fake_msg)
                    except Exception:
                        pass
            elif "id" in msg:
                with self._req_lock:
                    entry = self._pending.get(msg["id"])
                if entry is not None:
                    ev, holder = entry
                    holder["resp"] = msg
                    ev.set()
        # Unblock any waiting RPCs if child exits unexpectedly.
        with self._req_lock:
            for ev, holder in list(self._pending.values()):
                holder.setdefault("resp", {"ok": False, "error": "rgbd_camera_process exited"})
                ev.set()

    def _joint_push_loop(self):
        while not self._stopped and self._proc.poll() is None:
            src = self.joint_source
            if src is not None and self.running:
                try:
                    now_ns = time.time_ns()
                    groups = {}
                    for group in ("leg", "waist", "head"):
                        pos = src.sample_motor_positions(group, now_ns)
                        if isinstance(pos, dict) and pos:
                            groups[group] = {str(k): float(v) for k, v in pos.items()}
                    if groups:
                        self._send_raw({"cmd": "joints", "stamp_ns": now_ns, "groups": groups})
                except Exception:
                    pass
            time.sleep(0.05)

    def _refresh_status(self, max_age_s: float = 0.08):
        if time.monotonic() - self._last_status_fetch < max_age_s:
            return
        if self._proc.poll() is None:
            try:
                self._rpc("status", timeout=3.0)
            except Exception:
                pass

    def acquire(self, kind: str):
        self._rpc("acquire", kind=kind, timeout=20.0)

    def release(self, kind: str):
        self._rpc("release", kind=kind, timeout=10.0)

    def _outputs(self):
        self._refresh_status()
        with self.lock:
            return list(self._snapshot.get("outputs") or [])

    def _declarations(self):
        self._refresh_status()
        with self.lock:
            return list(self._snapshot.get("declarations") or [])

    def _imu_status(self):
        self._refresh_status()
        with self.lock:
            return dict(self._snapshot.get("imu_status") or {"state": "idle"})

    def _body_mount_status(self):
        self._refresh_status()
        with self.lock:
            return dict(self._snapshot.get("body_mount_status") or {"state": "idle"})

    def _source_status(self, kind=None):
        self._refresh_status()
        key = "source_status_none" if kind is None else f"source_status_{kind}"
        with self.lock:
            return dict(self._snapshot.get(key) or {"state": "idle"})

    def stop(self):
        if self._stopped:
            return
        self._stopped = True
        if self._proc.poll() is None:
            try:
                self._rpc("stop", timeout=5.0)
            except Exception:
                pass
            try:
                self._proc.wait(timeout=3.0)
            except subprocess.TimeoutExpired:
                self._proc.terminate()
                try:
                    self._proc.wait(timeout=2.0)
                except subprocess.TimeoutExpired:
                    self._proc.kill()
        rx = getattr(self, "_rpc_rx", None)
        if rx is not None:
            try:
                rx.close()
            except Exception:
                pass


if __name__ == "__main__":
    if "--child" in sys.argv:
        _rpc_fd = None
        if "--rpc-fd" in sys.argv:
            _idx = sys.argv.index("--rpc-fd")
            if _idx + 1 < len(sys.argv):
                _rpc_fd = int(sys.argv[_idx + 1])
        _run_child(rpc_fd=_rpc_fd)
