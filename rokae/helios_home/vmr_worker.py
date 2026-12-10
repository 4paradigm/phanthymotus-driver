"""CPython 3.12 worker for the VMR charging/navigation SDK."""

from __future__ import annotations

import asyncio
import json
import math
import os
import socket
import sys
import threading
import time
import uuid

from common import logsafe


def _finite(*values):
    return all(isinstance(v, (int, float)) and not isinstance(v, bool) and math.isfinite(v)
               for v in values)


def _jsonable(value, depth=0):
    if depth > 4:
        return str(value)
    if value is None or isinstance(value, (bool, int, float, str)):
        return value
    if isinstance(value, (list, tuple)):
        return [_jsonable(v, depth + 1) for v in value]
    if isinstance(value, dict):
        return {str(k): _jsonable(v, depth + 1) for k, v in value.items()}
    if hasattr(value, "to_json"):
        try:
            return json.loads(value.to_json())
        except Exception:
            pass
    if hasattr(value, "data"):
        return {"data": _jsonable(value.data, depth + 1),
                "err_code": _jsonable(getattr(value, "err_code", None), depth + 1),
                "err_message": _jsonable(getattr(value, "err_message", None), depth + 1)}
    if hasattr(value, "result"):
        return {"result": _jsonable(value.result, depth + 1)}
    return str(value)


class Worker:
    def __init__(self, host, port, output):
        import localization
        import map_manager
        import py_client_common as rpc
        import nav
        import robot_task

        self.localization = localization
        self.nav = nav
        self.map_manager = map_manager
        self.robot_task = robot_task
        self.rpc = rpc
        self.output = output
        self.write_lock = threading.Lock()
        self.latest = None
        self.latest_lock = threading.Lock()
        self.jobs = {}
        self.jobs_lock = threading.Lock()

        config = rpc.ClientConfig()
        config.ip = host
        config.port = int(port)
        config.connect_timeout_ms = 3000
        config.call_timeout_ms = 3000
        if not rpc.init_client(config):
            raise RuntimeError("VMR client could not connect")
        if not localization.has_location_dev():
            raise RuntimeError("VMR localization device is unavailable")
        localization.loc_state(self._receive_location)

    def _receive_location(self, info):
        try:
            values = (info.x, info.y, info.theta)
            if not _finite(*values):
                return
            reading = {
                "x": float(info.x),
                "y": float(info.y),
                "yaw": float(info.theta),
                "confidence": _jsonable(getattr(info, "confidence", None)),
                "status": _jsonable(getattr(info, "status", None)),
                "source_stamp_ns": _jsonable(getattr(info, "timestamp_ns", None)),
                "received_at": time.monotonic(),
            }
        except Exception:
            return
        with self.latest_lock:
            self.latest = reading

    def snapshot(self):
        deadline = time.monotonic() + 2
        while True:
            with self.latest_lock:
                reading = self.latest
            if reading is not None:
                break
            if time.monotonic() >= deadline:
                raise RuntimeError("no fresh VMR localization sample")
            time.sleep(0.02)
        try:
            map_name = self.map_manager.get_current_map_name()
        except Exception as exc:
            raise RuntimeError(f"cannot read current map: {exc}") from exc
        pose = {key: reading[key] for key in ("x", "y", "yaw")}
        return {
            "map_name": map_name,
            "pose": pose,
            "confidence": reading["confidence"],
            "status": reading["status"],
            "source_stamp_ns": reading["source_stamp_ns"],
            "age_ms": round((time.monotonic() - reading["received_at"]) * 1000, 1),
        }

    def _emit(self, message):
        line = json.dumps(message, ensure_ascii=False, allow_nan=False) + "\n"
        with self.write_lock:
            self.output.write(line)
            self.output.flush()

    def _set_dock_type(self, value):
        if type(value) is not int or value not in (0, 1, 2):
            raise ValueError("dock_type must be 0, 1 or 2")
        enum = self.robot_task.ChargeDockType(value)
        if self.robot_task.set_charge_docktype(enum) is not True:
            raise RuntimeError("VMR rejected the charge dock type")

    def charge(self, args):
        x, y, theta = args.get("x"), args.get("y"), args.get("theta")
        if not _finite(x, y, theta):
            raise ValueError("charge pose must contain finite x, y and theta")
        dock_type = args.get("dock_type")
        if dock_type is not None:
            self._set_dock_type(dock_type)
        pose = self.robot_task.RobotPose()
        pose.x, pose.y, pose.theta = float(x), float(y), float(theta)
        job_id = uuid.uuid4().hex
        timeout = float(args.get("timeout", 900))
        with self.jobs_lock:
            self.jobs[job_id] = {"handle": None, "loop": None,
                                 "cancel": threading.Event(),
                                 "done": threading.Event()}
        threading.Thread(target=self._run_charge,
                         args=(job_id, pose, timeout),
                         name="helios-home-charge", daemon=True).start()
        return {"job_id": job_id, "accepted": True}

    async def _charge_async(self, job_id, pose, timeout):
        handle = self.robot_task.async_charge_task(pose)
        with self.jobs_lock:
            job = self.jobs.get(job_id)
            if job is None:
                raise RuntimeError("charge job disappeared")
            job["handle"] = handle
            job["loop"] = asyncio.get_running_loop()
        if job["cancel"].is_set():
            handle.cancel()
        future = handle.future
        try:
            result = await asyncio.wait_for(future, timeout)
        except asyncio.TimeoutError:
            handle.cancel()
            raise TimeoutError(f"charge task did not finish within {timeout:g}s")
        if job["cancel"].is_set():
            raise RuntimeError("charge task cancelled")
        return result

    def _run_charge(self, job_id, pose, timeout):
        try:
            result = asyncio.run(self._charge_async(job_id, pose, timeout))
            self._emit({"event": "charge_done", "job_id": job_id,
                        "ok": True, "result": _jsonable(result)})
        except Exception as exc:
            self._emit({"event": "charge_done", "job_id": job_id,
                        "ok": False, "error": str(exc) or type(exc).__name__})
        finally:
            with self.jobs_lock:
                job = self.jobs.pop(job_id, None)
            if job is not None:
                job["done"].set()

    def cancel(self, args):
        job_id = str(args.get("job_id", ""))
        with self.jobs_lock:
            job = self.jobs.get(job_id)
        if job is None:
            raise ValueError("unknown charge job")
        job["cancel"].set()
        handle, loop = job.get("handle"), job.get("loop")
        if handle is not None and loop is not None:
            loop.call_soon_threadsafe(handle.cancel)
        stopped = job["done"].wait(5.0)
        return {"job_id": job_id, "cancelled": True, "stopped": stopped}

    def relay(self, args):
        state = args.get("state")
        if type(state) is not bool:
            raise ValueError("relay state must be boolean")
        accepted = self.robot_task.charge_relay(state)
        return {"accepted": accepted is True, "relay": state}

    async def _undock_async(self, distance, angle):
        if (not _finite(distance, angle) or not 0.1 <= distance <= 1.5
                or not -180.0 <= angle <= 180.0):
            raise ValueError("undock requires distance 0.1..1.5 m and angle -180..180 deg")
        if self.robot_task.charge_relay(False) is not True:
            raise RuntimeError("VMR rejected charge relay open; undock aborted")
        move = self.nav.MoveRelativeInfo()
        move.move_dist = float(distance)
        move.move_angle = float(angle)
        handle = self.nav.async_moveRelative(move)
        try:
            return await asyncio.wait_for(handle.future, 45)
        except asyncio.TimeoutError:
            handle.cancel()
            raise TimeoutError("undock did not finish within 45s")

    def undock(self, args):
        distance = args.get("distance_m", 0.4)
        angle = args.get("angle_deg", 180)
        if (not _finite(distance, angle) or not 0.1 <= distance <= 1.5
                or not -180.0 <= angle <= 180.0):
            raise ValueError("undock requires distance 0.1..1.5 m and angle -180..180 deg")
        return {"undock": _jsonable(asyncio.run(self._undock_async(distance, angle)))}

    def dispatch(self, action, args):
        if action == "snapshot":
            return self.snapshot()
        if action == "charge":
            return self.charge(args)
        if action == "cancel":
            return self.cancel(args)
        if action == "relay":
            return self.relay(args)
        if action == "undock":
            return self.undock(args)
        if action == "dock_type":
            self._set_dock_type(args.get("dock_type"))
            return {"dock_type": args["dock_type"]}
        raise ValueError(f"unknown VMR action: {action}")


def _serve(worker, channel):
    with channel.makefile("r", encoding="utf-8") as requests, \
            channel.makefile("w", encoding="utf-8") as output:
        worker.output = output
        worker._emit({"ready": True})
        for line in requests:
            request = None
            try:
                request = json.loads(line)
                request_id = request.get("id")
                action = request.get("action")
                args = request.get("args") or {}
                if action is None:
                    raise ValueError("missing action")
                result = worker.dispatch(action, args)
                worker._emit({"id": request_id, "result": result})
            except Exception as exc:
                worker._emit({"id": request.get("id") if isinstance(request, dict) else None,
                              "error": str(exc) or type(exc).__name__})


def main():
    logsafe.install()
    host, port, channel_fd = sys.argv[1:]
    with socket.socket(fileno=int(channel_fd)) as channel:
        worker = Worker(host, port, None)
        _serve(worker, channel)
    return 0


if __name__ == "__main__":
    os._exit(main())
