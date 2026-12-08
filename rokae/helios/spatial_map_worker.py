"""Read the chassis map in the vendor SDK's CPython 3.12 process."""

import asyncio
import base64
import json
import math
import os
import struct
import sys
import time


class LocationFeedback:
    def __init__(self):
        self.latest = None

    def receive(self, info):
        stamp = info.timestamp_ns
        if stamp <= 0 or not all(math.isfinite(v) for v in (info.confidence, info.x, info.y, info.theta)):
            self.latest = None
            return
        if self.latest is None or self.latest[0] != stamp:
            # Copy the native values before the SDK releases the callback object.
            self.latest = (stamp, time.monotonic(), {
                "status_code": info.status, "confidence": info.confidence,
                "x": info.x, "y": info.y, "theta": info.theta,
                "timestamp_ns": str(stamp),
            })

    def fresh(self):
        sample = self.latest
        if sample and time.monotonic() - sample[1] < 3:
            return sample[2]
        return None


class MappingScan:
    """Sample both native lidar streams at a pose close to the scan timestamp."""
    def __init__(self, location):
        self.location = location
        self.frames = {}
        self.enabled = False

    def receive(self, cloud):
        pose = self.location.fresh()
        if not self.enabled or not pose or abs(cloud.timestamp_ns - int(pose["timestamp_ns"])) > 350_000_000:
            return
        old = self.frames.get(cloud.location)
        if old and cloud.timestamp_ns - old[0] < 250_000_000:
            return
        points = cloud.points
        c, s = math.cos(pose["theta"]), math.sin(pose["theta"])
        packed = bytearray()
        for p in points[::max(1, math.ceil(len(points)/1600))]:
            if all(map(math.isfinite, (p.x, p.y, p.z))):
                packed.extend(struct.pack("<fff", pose["x"] + c*p.x - s*p.y,
                                          pose["y"] + s*p.x + c*p.y, p.z))
        self.frames[cloud.location] = (cloud.timestamp_ns, packed)


def pose_of(location):
    value = location.fresh()
    return {"x": value["x"], "y": value["y"], "yaw": value["theta"]} if value else None


class Navigation:
    def __init__(self, manager, location, stream):
        self.manager, self.location, self.stream = manager, location, stream
        self.goal = self.handle = self.reason = None
        self.paused = False

    def launch(self, goal):
        import nav
        if self.manager.get_current_map_name() != goal["map_name"] or not self.location.fresh():
            raise ValueError("Active map changed or localization unavailable")
        params = nav.NavigateParams()
        target = nav.Pose()
        target.x, target.y, target.theta = goal["x"], goal["y"], goal["yaw"]
        params.target_position = target
        self.handle = nav.async_NavigateTo(params)
        self.handle.future.add_done_callback(self.finished)
        self.goal, self.reason, self.paused = goal, None, False
        self.last_pose, self.last_move = pose_of(self.location), time.monotonic()

    def complete(self, state, **data):
        result = {"action_id": self.goal["id"], "state": state, "target": self.goal["target"],
                  "elapsed": round(time.monotonic() - self.started, 1), **data}
        self.goal = self.reason = None
        self.paused = False
        emit(self.stream, {"navigation_finished": result})

    def finished(self, future):
        self.handle = None
        try:
            result = future.result()
            error = result.err_message if result.err_code else None
            cancelled = result.err_code and any(word in error.casefold() for word in ("cancel", "取消"))
        except asyncio.CancelledError:
            cancelled, error = True, "cancelled"
        except Exception as exc:
            cancelled, error = False, str(exc)
        if cancelled and self.reason == "pause":
            self.paused, self.reason = True, None
        elif self.reason in ("stall_timeout", "timeout_180s"):
            self.complete("error", error=self.reason)
        elif cancelled:
            self.complete("cancelled", reason=self.reason or error)
        elif error is not None:
            self.complete("error", error=error)
        else:
            self.complete("completed", pose=pose_of(self.location))

    async def cancel(self, reason):
        if self.handle and not self.handle.future.done():
            self.reason = reason
            self.handle.cancel()
        if self.handle:
            done, _ = await asyncio.wait([self.handle.future], timeout=8)
            if not done:
                raise ValueError("VMR has not acknowledged cancellation")
            await asyncio.sleep(0)
        elif self.paused and reason != "pause":
            self.complete("cancelled", reason=reason)

    async def command(self, action, req):
        if action == "navigate":
            await self.cancel("superseded")
            self.started = time.monotonic()
            self.launch(req)
            return {"action_id": req["id"]}
        if action == "stop_nav":
            await self.cancel("stopped")
            return {"status": "stopped"}
        if not self.goal:
            raise ValueError("No active navigation")
        if action == "pause_nav":
            await self.cancel("pause")
            if not self.paused:
                raise ValueError("Navigation finished before pause")
            return {"status": "paused"}
        if not self.paused:
            raise ValueError("Navigation is not paused")
        self.launch(self.goal)
        return {"status": "resumed"}

    def check_progress(self):
        expired = self.goal and time.monotonic() - self.started >= 180
        if expired and self.paused:
            self.complete("error", error="timeout_180s")
        if not self.handle or self.handle.future.done() or self.reason:
            return
        pose = pose_of(self.location)
        if pose and (not self.last_pose or math.hypot(pose["x"]-self.last_pose["x"], pose["y"]-self.last_pose["y"]) > .05):
            self.last_pose, self.last_move = pose, time.monotonic()
        if expired or time.monotonic() - self.last_move >= self.goal["stall_timeout"]:
            self.reason = "timeout_180s" if expired else "stall_timeout"
            self.handle.cancel()


async def serve_commands(manager, location, scans, stream, resume_mapping, navigation):
    import point_cloud
    reader = asyncio.StreamReader()
    transport, _ = await asyncio.get_running_loop().connect_read_pipe(lambda: asyncio.StreamReaderProtocol(reader), sys.stdin)
    subscribed = False

    def capture(enable):
        nonlocal subscribed
        if enable and not subscribed and point_cloud.has_point_cloud_dev():
            point_cloud.point_cloud_pub(scans.receive)
            subscribed = True
        if not enable:
            scans.frames.clear()
        scans.enabled = enable and subscribed
        return scans.enabled

    capture(bool(resume_mapping))
    try:
        while raw := await reader.readline():
            req = json.loads(raw)
            action, name = req["action"], req.get("map_name")
            try:
                if action == "list_maps":
                    data = {"maps": manager.get_map_list()}
                elif action == "pose":
                    data = {"map_name": name or manager.get_current_map_name(), "pose": pose_of(location)}
                elif action in ("navigate", "pause_nav", "resume_nav", "stop_nav"):
                    data = await navigation.command(action, req)
                elif action == "stop_record_cloud":
                    emit(stream, scan_batch(scans))
                    if not req["keep_capture"]:
                        capture(False)
                    data = {}
                elif action == "record_cloud":
                    if not capture(True):
                        raise ValueError("VMR point cloud unavailable")
                    data = {}
                elif action in ("start_mapping", "delete_map", "load_map", "stop_mapping"):
                    if navigation.goal:
                        raise ValueError("Navigation active")
                    if action == "start_mapping":
                        if name in manager.get_map_list():
                            raise ValueError("Map name already in use")
                        info = manager.MapInfo()
                        info.name = name
                        error = manager.start_mapping(info)
                        if error:
                            raise ValueError(error)
                        location.latest = None
                        capture(True)
                        data = {"status": "mapping", "map_name": name}
                    elif action == "delete_map":
                        active = manager.get_current_map_name()
                        if not active or name == active:
                            raise ValueError("Cannot delete the current map or delete while its identity is unknown")
                        error = manager.delete_map(name)
                        if error:
                            raise ValueError(error)
                        data = {"status": "deleted", "map_name": name}
                    elif action == "stop_mapping":
                        error = manager.stop_mapping()
                        if error:
                            raise ValueError(error)
                        if not req["keep_capture"]:
                            capture(False)
                        data = {"status": "stopped", "map_name": name}
                    else:
                        if name not in manager.get_map_list():
                            raise ValueError("Unknown chassis map")
                        handle = manager.async_change_map(name)
                        result = await handle.future
                        if result.err_code or result.data:
                            raise ValueError(result.err_message or str(result.data))
                        location.latest = None
                        data = {"status": "loaded", "map_name": name}
                        for _ in range(50):
                            if location.fresh() and manager.get_current_map_name() == name:
                                break
                            await asyncio.sleep(.2)
                        else:
                            data["warning"] = "Map loaded but localization not yet confirmed"
                        emit(stream, {"state": "online" if location.fresh() else "partial", "map_name": manager.get_current_map_name(),
                                      "localization": location.fresh()})
                else:
                    raise ValueError(f"Unknown command: {action}")
                emit(stream, {"reply": req["id"], "result": data})
            except Exception as exc:
                emit(stream, {"reply": req["id"], "error": str(exc)})
    finally:
        if navigation.handle and not navigation.handle.future.done():
            navigation.handle.cancel()
        transport.close()


def scan_batch(scans):
    points = b"".join(points for _, points in list(scans.frames.values()))
    return {"scan": base64.b64encode(points).decode()}


async def poll(manager, localization, location, scans, stream, navigation):
    subscribed = False
    while True:
        try:
            if not subscribed and localization.has_location_dev():
                localization.loc_state(location.receive)
                subscribed = True
            name = manager.get_current_map_name()
            pose = location.fresh()
            data = {"state": "online" if pose else "partial", "map_name": name, "localization": pose}
        except Exception as exc:
            data = {"state": "unavailable", "message": str(exc)}
        if scans.enabled:
            data.update(scan_batch(scans))
        navigation.check_progress()
        emit(stream, data)
        await asyncio.sleep(1)


async def run(host, port, snapshots, resume_mapping):
    import localization
    import map_manager
    import py_client_common as rpc

    config = rpc.ClientConfig()
    config.ip, config.port = host, port
    config.connect_timeout_ms = config.call_timeout_ms = 2000
    if not rpc.init_client(config):
        raise ConnectionError("VMR connection failed")
    try:
        if not map_manager.has_map_manager():
            raise ConnectionError("VMR map service unavailable")
        location = LocationFeedback()
        scans = MappingScan(location)
        navigation = Navigation(map_manager, location, snapshots)
        capture = asyncio.create_task(poll(map_manager, localization, location, scans, snapshots, navigation))
        try:
            await serve_commands(map_manager, location, scans, snapshots, resume_mapping, navigation)
        finally:
            capture.cancel()
            await asyncio.gather(capture, return_exceptions=True)
    finally:
        rpc.close_client()


def emit(snapshots, data):
    print(json.dumps(data, ensure_ascii=False, allow_nan=False), file=snapshots, flush=True)


if __name__ == "__main__":
    from common import logsafe

    logsafe.install(check_fd=False)
    with os.fdopen(int(sys.argv[3]), "w", encoding="utf-8") as snapshots:
        try:
            asyncio.run(run(sys.argv[1], int(sys.argv[2]), snapshots, bool(sys.argv[4])))
        except Exception as exc:
            emit(snapshots, {"state": "unavailable", "message": str(exc)})
            sys.exit(1)
