#!/usr/bin/env python3
"""Loopback-only JSON RPC worker that calls Cruzr Y1's documented ROSA APIs."""

from __future__ import annotations

# Install before importing the SDK, HTTP server or worker helpers. The installer
# bundles the shared module beside this file; source checkouts use repo common.
import sys
from pathlib import Path

_worker_root = Path(__file__).resolve().parent
_logsafe_root = (_worker_root if (_worker_root / "common/logsafe.py").is_file()
                 else Path(__file__).resolve().parents[4])
sys.path.insert(0, str(_logsafe_root))
from common import logsafe
logsafe.install()

import asyncio
import base64
import dataclasses
import json
import math
import os
import threading
from concurrent.futures import TimeoutError as FutureTimeout

from behavior import BehaviorBridge, current
from enum import Enum
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer


MAX_BODY_BYTES = 64 * 1024


def _jsonable(value):
    if value is None or isinstance(value, (str, int, float, bool)):
        if isinstance(value, float) and not math.isfinite(value):
            return None
        return value
    if isinstance(value, Enum):
        return value.name
    if dataclasses.is_dataclass(value):
        return _jsonable(dataclasses.asdict(value))
    if isinstance(value, dict):
        return {str(key): _jsonable(item) for key, item in value.items()}
    if isinstance(value, (list, tuple)):
        return [_jsonable(item) for item in value]
    slots = getattr(value, "__slots__", ())
    if slots:
        return {name.lstrip("_"): _jsonable(getattr(value, name))
                for name in slots if hasattr(value, name)}
    if hasattr(value, "__dict__"):
        return {key: _jsonable(item) for key, item in vars(value).items()
                if not key.startswith("_")}
    return str(value)


class AsyncRunner:
    """One asyncio loop for all ROSA calls, independent of HTTP request threads."""

    def __init__(self):
        self._loop = asyncio.new_event_loop()
        self._ready = threading.Event()
        self._thread = threading.Thread(target=self._run, name="rosa-worker-async", daemon=True)
        self._thread.start()
        if not self._ready.wait(timeout=5):
            raise RuntimeError("rosa_async_loop_start_timeout")

    def _run(self):
        asyncio.set_event_loop(self._loop)
        self._ready.set()
        self._loop.run_forever()

    def call(self, awaitable, timeout_s=10.0):
        future = asyncio.run_coroutine_threadsafe(awaitable, self._loop)
        try:
            return future.result(timeout=timeout_s)
        except FutureTimeout:
            future.cancel()
            raise

    def close(self):
        self._loop.call_soon_threadsafe(self._loop.stop)
        self._thread.join(timeout=3)
        if not self._thread.is_alive():
            self._loop.close()


class RosaBackend:
    """Thin adapter over the official Cruzr Y1 Python package."""

    def __init__(self, runner: AsyncRunner):
        from rosa import RobotAppContext
        from rosa.hardware import (
            Camera,
            Chassis,
            ChassisVelocity,
            ImuSensor,
            JointGroupController,
            JointControlService,
            JointTarget,
            Lidar2DSensor,
            LightColor,
            LightEffect,
            LightGroupController,
        )

        self._runner = runner
        async def make_lock():
            return asyncio.Lock()
        self._rosa_call_lock = runner.call(make_lock(), timeout_s=5.0)
        self._ChassisVelocity = ChassisVelocity
        self._JointTarget = JointTarget
        self._LightColor = LightColor
        self._LightEffect = LightEffect
        self._Camera = Camera
        context = RobotAppContext.instance()
        self._context = context
        chassis_service_id = os.environ.get("CRUZR_Y1_CHASSIS_SERVICE_ID", "chassis")
        self._chassis = context.get_system_service(Chassis, chassis_service_id)
        joint_service_id = os.environ.get("CRUZR_Y1_JOINT_CONTROL_SERVICE_ID", "")
        self._joint_control = (context.get_system_service(JointControlService, joint_service_id)
                               if joint_service_id else None)
        self._arms = context.get_system_entity(JointGroupController, "dual-arms")
        self._lights = context.get_system_entity(LightGroupController, "light-group-chassis")
        self._camera_entities = {
            "camera-head-rgbd": context.get_system_entity(Camera, "camera-head-rgbd"),
        }
        self._imu = context.get_system_entity(ImuSensor, "imu-chassis-front")
        self._lidar = context.get_system_entity(Lidar2DSensor, "lidar-chassis-front")
        self._behavior = None
        self._camera_locks = {}
        self._camera_open = {}
        self._camera_streams = {}

    def _camera_for(self, camera_id):
        if not isinstance(camera_id, str) or not camera_id:
            raise ValueError("camera_id_required")
        camera = self._camera_entities.get(camera_id)
        if camera is None:
            from rosa.hardware import Camera
            camera = self._context.get_system_entity(self._Camera, camera_id)
            self._camera_entities[camera_id] = camera
        self._camera_locks.setdefault(camera_id, asyncio.Lock())
        self._camera_open.setdefault(camera_id, False)
        self._camera_streams.setdefault(camera_id, set())
        return camera

    @staticmethod
    def _unwrap(result):
        error = getattr(result, "error", None)
        if error is not None:
            raise RuntimeError(getattr(error, "message", str(error)))
        return getattr(result, "value", None)

    async def _rosa_call(self, awaitable):
        """Keep individual SDK calls ordered while allowing feedback streams to run."""
        async with self._rosa_call_lock:
            return await awaitable

    @staticmethod
    def _number(value, name):
        if isinstance(value, bool) or not isinstance(value, (int, float)):
            raise ValueError(f"{name}_must_be_number")
        value = float(value)
        if not math.isfinite(value):
            raise ValueError(f"{name}_must_be_finite")
        return value

    async def dispatch(self, method: str, params: dict) -> dict:
        if method.startswith("skills."):
            if self._behavior is None:
                self._behavior = BehaviorBridge(self._context, self._unwrap, _jsonable)
            return await self._behavior.dispatch(method, params)
        if method in ("joints.latest", "joints.status"):
            controller = self._joint_control
            if controller is not None:
                ids = self._unwrap(await controller.get_joint_ids())
                view = (controller.observe_states(ids) if method == "joints.latest"
                        else controller.observe_statuses(ids))
                coverage = ids
            else:
                view = (self._arms.observe_states() if method == "joints.latest"
                        else self._arms.observe_statuses())
                coverage = list(self._arms.joint_ids)
            return {**_jsonable(await current(view)), "coverage": coverage,
                    "all_joints": controller is not None}
        if method == "chassis.odometry":
            return _jsonable(await current(self._chassis.observe_odometry()))
        if method == "chassis.status":
            return _jsonable(await current(self._chassis.observe_status()))
        if method == "arm.latest":
            return _jsonable(await current(self._arms.observe_states()))
        if method == "arm.status":
            return _jsonable(await current(self._arms.observe_statuses()))
        if method == "imu.info":
            info = self._unwrap(await self._rosa_call(self._imu.get_device_info()))
            return {"sensor_id": "imu-chassis-front", "device": _jsonable(info) or {}}
        if method == "imu.latest":
            measurement = self._unwrap(await self._rosa_call(self._imu.get_latest_measurement()))
            return {"sensor_id": "imu-chassis-front",
                    "measurement": _jsonable(measurement) if measurement is not None else None}
        if method == "lidar.info":
            info = self._unwrap(await self._rosa_call(self._lidar.get_device_info()))
            return {"sensor_id": "lidar-chassis-front", "device": _jsonable(info) or {}}
        if method == "lidar.start":
            self._unwrap(await self._rosa_call(self._lidar.start_scanning()))
            return {"accepted": True}
        if method == "lidar.stop":
            self._unwrap(await self._rosa_call(self._lidar.stop_scanning()))
            return {"accepted": True}
        if method == "lidar.latest":
            scan = self._unwrap(await self._rosa_call(self._lidar.get_latest_scan()))
            return {"sensor_id": "lidar-chassis-front",
                    "scan": _jsonable(scan) if scan is not None else None}
        if method == "camera.info":
            camera_id = params.get("camera_id", "camera-head-rgbd")
            camera = self._camera_for(camera_id)
            device_info = self._unwrap(await self._rosa_call(camera.get_device_info()))
            profiles = self._unwrap(await self._rosa_call(
                camera.list_supported_stream_profiles()))
            return {"device": _jsonable(device_info) or {},
                    "supported_profiles": _jsonable(profiles) or {},
                    "camera_id": camera_id}
        if method == "camera.start":
            camera_id = params.get("camera_id", "camera-head-rgbd")
            camera = self._camera_for(camera_id)
            streams = params.get("streams")
            if not streams:
                info = self._unwrap(await camera.get_device_info())
                kind, viewpoint = params.get("stream_type", "color"), params.get("viewpoint")
                candidates = [stream for stream in info.supported_streams
                              if stream.type.name.lower() == kind
                              and (not viewpoint or stream.viewpoint.name.lower() == viewpoint)]
                if len(candidates) != 1:
                    raise ValueError("camera_stream_missing_or_ambiguous; query camera.info and configure stream_id")
                streams = [candidates[0].stream_id]
            if not isinstance(streams, list) or not streams or not all(isinstance(s, str) for s in streams):
                raise ValueError("camera_streams_required")
            requested = set(streams)
            async with self._camera_locks[camera_id]:
                opened_here = not self._camera_open[camera_id]
                try:
                    if not self._camera_open[camera_id]:
                        self._unwrap(await camera.open())
                        self._camera_open[camera_id] = True
                    if params.get("stream_type") == "depth":
                        profiles = self._unwrap(await camera.list_supported_stream_profiles())
                        for stream_id in streams:
                            if stream_id in self._camera_streams[camera_id]:
                                continue
                            choices = [profile for profile in profiles if profile.stream_id == stream_id
                                       and profile.width == 640 and profile.height == 480
                                       and profile.encoding == "16UC1"]
                            if not choices:
                                raise ValueError("no_supported_640x480_16UC1_profile")
                            profile = min(choices, key=lambda p: p.frame_rate)
                            self._unwrap(await camera.set_stream_profile(profile))
                    new_streams = sorted(requested - self._camera_streams[camera_id])
                    if new_streams:
                        self._unwrap(await camera.start_streams(new_streams))
                    self._camera_streams[camera_id].update(requested)
                except Exception:
                    if opened_here and self._camera_open[camera_id] and not self._camera_streams[camera_id]:
                        self._unwrap(await camera.close())
                        self._camera_open[camera_id] = False
                    raise
            return {"accepted": True, "camera_id": camera_id,
                    "streams": list(streams),
                    "active_streams": sorted(self._camera_streams[camera_id])}
        if method == "camera.stop":
            camera_id = params.get("camera_id", "camera-head-rgbd")
            camera = self._camera_for(camera_id)
            async with self._camera_locks[camera_id]:
                if self._camera_open[camera_id]:
                    self._unwrap(await camera.stop_all_streams())
                    self._unwrap(await camera.close())
                    self._camera_open[camera_id] = False
                self._camera_streams[camera_id].clear()
            return {"accepted": True}
        if method == "camera.stop_streams":
            camera_id = params.get("camera_id", "camera-head-rgbd")
            camera = self._camera_for(camera_id)
            streams = params.get("streams")
            if not isinstance(streams, list) or not all(isinstance(s, str) for s in streams):
                raise ValueError("camera_streams_invalid")
            async with self._camera_locks[camera_id]:
                to_stop = sorted(set(streams) & self._camera_streams[camera_id])
                if self._camera_open[camera_id] and to_stop:
                    self._unwrap(await camera.stop_streams(to_stop))
                    self._camera_streams[camera_id].difference_update(to_stop)
                if self._camera_open[camera_id] and not self._camera_streams[camera_id]:
                    self._unwrap(await camera.close())
                    self._camera_open[camera_id] = False
            return {"accepted": True, "camera_id": camera_id,
                    "streams": sorted(self._camera_streams[camera_id])}
        if method == "camera.status":
            camera_id = params.get("camera_id", "camera-head-rgbd")
            self._camera_for(camera_id)
            return {"camera_id": camera_id, "open": self._camera_open[camera_id],
                    "streams": sorted(self._camera_streams[camera_id])}
        if method == "camera.capture_frame":
            camera_id = params.get("camera_id", "camera-head-rgbd")
            camera = self._camera_for(camera_id)
            stream_id = params.get("stream_id")
            if not isinstance(stream_id, str) or not stream_id:
                raise ValueError("stream_id_required")
            timeout_ms = params.get("timeout_ms", 1000)
            if type(timeout_ms) is not int or not 1 <= timeout_ms <= 5000:
                raise ValueError("timeout_ms_out_of_range")
            async with self._camera_locks[camera_id]:
                if not self._camera_open[camera_id] or stream_id not in self._camera_streams[camera_id]:
                    raise RuntimeError("camera_stream_not_active")
                result = self._unwrap(await asyncio.wait_for(
                    camera.capture_frame(stream_id), timeout=timeout_ms / 1000.0))
            return self._camera_frame(result)
        if method == "chassis.info":
            info = self._unwrap(await self._rosa_call(self._chassis.get_device_info()))
            return _jsonable(info) or {}
        if method == "chassis.drive":
            vx = self._number(params.get("vx"), "vx")
            vy = self._number(params.get("vy"), "vy")
            wz = self._number(params.get("wz"), "wz")
            watchdog_ms = params.get("watchdog_ms")
            if type(watchdog_ms) is not int or not 20 <= watchdog_ms <= 1000:
                raise ValueError("watchdog_ms_out_of_range")
            velocity = self._ChassisVelocity(linear_x=vx, linear_y=vy, angular_z=wz)
            self._unwrap(await self._rosa_call(
                self._chassis.drive(velocity, watchdog_ms * 1_000_000)))
            return {"accepted": True}
        if method == "chassis.stop":
            self._unwrap(await self._rosa_call(self._chassis.stop()))
            return {"accepted": True}
        if method == "chassis.park":
            self._unwrap(await self._rosa_call(self._chassis.park()))
            return {"accepted": True}
        if method == "chassis.enter_free_drive":
            self._unwrap(await self._rosa_call(self._chassis.enter_free_drive()))
            return {"accepted": True}
        if method == "arm.info":
            return {"group": self._arms.name, "joint_ids": list(self._arms.joint_ids)}
        if method == "arm.enable":
            self._unwrap(await self._rosa_call(self._arms.enable()))
            return {"accepted": True}
        if method == "arm.disable":
            self._unwrap(await self._rosa_call(self._arms.disable()))
            return {"accepted": True}
        if method == "arm.set_positions":
            groups = params.get("positions_deg")
            if not isinstance(groups, dict) or not groups:
                raise ValueError("positions_deg_required")
            targets = []
            target_positions = {}
            ids = list(self._arms.joint_ids)
            for side in ("left", "right"):
                positions = groups.get(side)
                if positions is None:
                    continue
                if len(positions) != 7:
                    raise ValueError(f"{side}_requires_seven_positions")
                prefix = "joint-l-" if side == "left" else "joint-r-"
                joint_ids = [prefix + name for name in ("shoulder-pitch", "shoulder-roll", "shoulder-yaw",
                             "elbow-roll", "elbow-yaw", "wrist-roll", "wrist-pitch")]
                if not all(joint_id in ids for joint_id in joint_ids):
                    raise RuntimeError(f"rosa_joint_group_mismatch:{side}:{len(joint_ids)}")
                for joint_id, degrees in zip(joint_ids, positions):
                    radians = math.radians(self._number(degrees, f"{side}_position"))
                    targets.append(self._JointTarget(joint_id=joint_id, position=radians, velocity=None, effort=None))
                    target_positions[joint_id] = radians
            await asyncio.wait_for(self._set_arm_targets(targets, target_positions), timeout=40.0)
            return {"completed": True, "joint_count": len(targets), "feedback_tolerance_rad": 0.02}
        if method == "light.turn_off":
            self._unwrap(await self._rosa_call(self._lights.turn_off()))
            return {"accepted": True}
        if method == "light.set_effect":
            effect = params.get("effect")
            if effect != "cyan_breathe":
                raise ValueError("unsupported_light_effect")
            self._unwrap(await self._rosa_call(
                self._lights.set_effect(self._LightEffect.breathe, self._LightColor.cyan)))
            return {"accepted": True, "effect": effect}
        raise ValueError("unknown_method")

    @staticmethod
    def _camera_frame(frame):
        if frame is None:
            raise RuntimeError("camera_empty_frame")
        data = getattr(frame, "data", None)
        if data is None:
            raise RuntimeError("camera_frame_data_missing")
        if not isinstance(data, (bytes, bytearray, memoryview)):
            data = bytes(data)
        fields = {
            "stream_id": getattr(frame, "stream_id", ""),
            "frame_id": getattr(frame, "frame_id", ""),
            "timestamp": getattr(frame, "timestamp", None),
            "width": getattr(frame, "width", 0),
            "height": getattr(frame, "height", 0),
            "encoding": getattr(frame, "encoding", ""),
            "is_big_endian": getattr(frame, "is_big_endian", False),
            "step": getattr(frame, "step", 0),
            "data_b64": base64.b64encode(bytes(data)).decode("ascii"),
        }
        return _jsonable(fields)

    async def _set_arm_targets(self, targets, target_positions):
        """Submit targets and wait for a measured state inside the target tolerance."""
        async with self._arms.observe_states().subscribe() as subscription:
            self._unwrap(await self._rosa_call(self._arms.set_targets(targets)))
            async for snapshot in subscription:
                if getattr(snapshot, "kind", None) != "current":
                    continue
                states = getattr(getattr(snapshot, "value", None), "states", ())
                measured = {getattr(state, "joint_id", ""): state for state in states}
                if not all(joint_id in measured for joint_id in target_positions):
                    continue
                reached = True
                for joint_id, target in target_positions.items():
                    state = measured[joint_id]
                    position = getattr(state, "position", None)
                    if position is None or not math.isfinite(float(position)) or abs(float(position) - target) > 0.02:
                        reached = False
                        break
                if reached:
                    return
        raise RuntimeError("joint_state_subscription_completed_before_target")


def make_handler(backend: RosaBackend, runner: AsyncRunner):
    # Shared across request handlers, bounded by this fixed method allowlist.
    hot_methods = frozenset({"camera.capture_frame", "chassis.drive", "chassis.status",
                             "chassis.odometry", "joints.latest", "joints.status",
                             "arm.latest", "arm.status", "imu.latest", "lidar.latest",
                             "skills.status"})
    counters = {}
    log_lock = threading.Lock()

    class Handler(BaseHTTPRequestHandler):
        def log_request(self, code="-", size="-"):
            method = getattr(self, "_rpc_method", None)
            failed = getattr(self, "_rpc_failed", False) or not isinstance(code, int) or code >= 400
            sample = None
            if method in hot_methods:
                with log_lock:
                    count, previous_failed = counters.get(method, (0, False))
                    count = 0 if failed else count + 1
                    counters[method] = (count, failed)
                if not failed and not previous_failed and count != 1 and count % 100:
                    return
                sample = f" rpc={method} outcome={'error' if failed else 'ok'} sample={count}"
            elif failed:
                sample = " outcome=error"
            self.log_message('"%s" %s %s%s', self.requestline, str(code), str(size), sample or "")

        def log_message(self, fmt, *args):
            safe = (fmt % args).encode("unicode_escape").decode("ascii")[:200]
            print(f"[worker-http] {self.address_string()} {safe}", flush=True)

        def _send(self, status: int, payload: dict):
            # RPC errors use HTTP 200, so inspect the envelope before logging.
            self._rpc_failed = "error" in payload
            body = json.dumps(payload, ensure_ascii=False, separators=(",", ":")).encode("utf-8")
            self.send_response(status)
            self.send_header("Content-Type", "application/json")
            self.send_header("Content-Length", str(len(body)))
            self.end_headers()
            self.wfile.write(body)

        def do_GET(self):
            if self.path == "/health":
                self._send(200, backend.health() if hasattr(backend, "health") else
                           {"state": "ready", "backend": "rosa", "api_version": "cruzry1"})
            else:
                self._send(404, {"error": "not_found"})

        def do_POST(self):
            if self.path != "/rpc":
                self._send(404, {"error": "not_found"})
                return
            try:
                length = int(self.headers.get("Content-Length", "0"))
                if not 0 < length <= MAX_BODY_BYTES:
                    raise ValueError("invalid_request_size")
                request = json.loads(self.rfile.read(length))
                request_id = request.get("id")
                method = request.get("method")
                params = request.get("params") or {}
                if not isinstance(method, str) or not isinstance(params, dict):
                    raise ValueError("invalid_request")
                self._rpc_method = method
                timeout_s = 45.0 if method == "arm.set_positions" else 10.0
                result = runner.call(backend.dispatch(method, params), timeout_s=timeout_s)
                self._send(200, {"id": request_id, "result": _jsonable(result)})
            except Exception as exc:
                self._send(200, {"id": locals().get("request_id"),
                                 "error": {"code": type(exc).__name__, "message": str(exc)[:500]}})

    return Handler


def main():
    import rosa

    host = os.environ.get("CRUZR_Y1_WORKER_HOST", "127.0.0.1")
    port = int(os.environ.get("CRUZR_Y1_WORKER_PORT", "18748"))
    if host not in ("127.0.0.1", "::1", "localhost"):
        raise RuntimeError("worker_must_bind_loopback_only")
    rosa.init()
    runner = AsyncRunner()
    server = None
    try:
        backend = RosaBackend(runner)
        server = ThreadingHTTPServer((host, port), make_handler(backend, runner))
        server.daemon_threads = True
        thread = threading.Thread(target=server.serve_forever, name="cruzr-y1-worker-http", daemon=True)
        thread.start()
        print(f"[rosa-worker] listening on http://{host}:{port}", flush=True)
        rosa.spin()
    finally:
        if server is not None:
            server.shutdown()
            server.server_close()
        runner.close()
        rosa.shutdown()


if __name__ == "__main__":
    main()
