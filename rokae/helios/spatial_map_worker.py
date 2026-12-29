"""Read the chassis map in the vendor SDK's CPython 3.12 process."""

import asyncio
import base64
import json
import math
import os
import select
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


RPC_TIMEOUT_S = 2


class Navigation:
    # Provisional limits pending on-robot stopping and stall measurements (VALIDATION.md).
    DEFAULT_SPEED_FACTOR = 0.1
    MIN_SPEED_FACTOR = 0.05
    MAX_SPEED_FACTOR = 0.2
    DEFAULT_STALL_S = 15
    MAX_STALL_S = 30
    TIMEOUT_S = 600
    TIMEOUT_ERROR = f"timeout_{TIMEOUT_S}s"
    CANCEL_TIMEOUT = 8
    LOST_HANDLE = ("Navigation outcome unknown: original VMR handle unavailable. "
                   "Stop the chassis locally and verify the task in VMR before confirming inactivity.")

    def __init__(self, nav, manager, location, stream, stop_reader=None):
        self.nav = nav
        self.stop_reader = stop_reader
        self.uncertain_handle = None
        self.disconnected = False
        self.manager, self.location, self.stream = manager, location, stream
        self.goal = self.handle = self.reason = self.cancel_deadline = None
        self.paused = self.outcome_unknown = False

    def _interrupt_pending(self):
        return self.stop_reader is not None and bool(select.select([self.stop_reader], [], [], 0)[0])

    def _expired(self):
        return time.monotonic() - self.started >= self.TIMEOUT_S

    def launch(self, goal):
        if self.manager.get_current_map_name() != goal["map_name"] or not self.location.fresh():
            raise ValueError("Active map changed or localization unavailable")
        params = self.nav.NavigateParams()
        target = self.nav.Pose()
        target.x, target.y, target.theta = goal["x"], goal["y"], goal["yaw"]
        params.target_position = target
        if not self.nav.ctrl_speed_factor(goal["speed_factor"]):
            raise ValueError("VMR rejected speed_factor. Navigation was not started.")
        # A stop can arrive during a superseded task's cancellation or either SDK call above.
        if self._interrupt_pending():
            raise ValueError("Navigation interrupted before dispatch")
        # A paused goal keeps its original deadline, even while the SDK sets speed.
        if self.paused and self._expired():
            self.complete("error", error=self.TIMEOUT_ERROR)
            raise ValueError(self.TIMEOUT_ERROR)
        try:
            handle = self.nav.async_NavigateTo(params)
            if not callable(getattr(handle, "cancel", None)):
                raise ValueError("VMR returned no cancellable task")
            self.handle = handle
            handle.future.add_done_callback(self.finished)
        except Exception as exc:
            # The controller may already be moving. Keep a usable cancel handle
            # even if subscribing to the result failed, including on resume.
            self.mark_unknown(str(exc))
            self.retry_cancel()
            reason = "Navigation outcome unknown after cancel attempt." if self.uncertain_handle else self.LOST_HANDLE
            raise ValueError(f"{reason} {exc}") from exc
        self.goal, self.reason, self.paused = goal, None, False
        self.last_pose, self.last_move = pose_of(self.location), time.monotonic()

    def complete(self, state, **data):
        result = {"action_id": self.goal["id"], "state": state, "target": self.goal["target"],
                  "elapsed": round(time.monotonic() - self.started, 1), **data}
        self.goal = self.reason = self.cancel_deadline = None
        self.paused = False
        emit(self.stream, {"navigation_finished": result})

    def finished(self, future):
        if not self.handle or future is not self.handle.future:
            return
        try:
            result = future.result()
            error = None
            if result.err_code:
                error = result.err_message or f"VMR navigation failed (code {result.err_code})"
            # Only a requested cancellation on this handle can explain a nonzero terminal
            # result as a cancel. A successful arrival can still win the race.
            cancelled = self.reason is not None and error is not None
        except asyncio.CancelledError:
            cancelled, error = True, "cancelled"
        except Exception as exc:
            self.mark_unknown(f"VMR navigation result unavailable: {exc}")
            self.retry_cancel()
            return
        self.handle = self.cancel_deadline = None
        if cancelled and self.reason == "pause":
            self.paused, self.reason = True, None
        elif self.reason in ("stall_timeout", self.TIMEOUT_ERROR):
            self.complete("error", error=self.reason)
        elif cancelled:
            self.complete("cancelled", reason=self.reason or error)
        elif error is not None:
            self.complete("error", error=error)
        else:
            self.complete("completed", pose=pose_of(self.location))

    def mark_unknown(self, error):
        self.uncertain_handle, self.handle = self.handle, None
        self.outcome_unknown = True
        if self.goal:  # Initial submission may have failed before returning an action_id.
            self.complete("error", error=error, outcome_unknown=True)

    def retry_cancel(self):
        # Only the original Python handle exposes cancel(). Sending it is not a stop acknowledgement.
        if self.uncertain_handle:
            try:
                self.uncertain_handle.cancel()
            except Exception as exc:
                print(f"[helios] VMR cancel retry failed: {exc}", file=sys.stderr)

    def check_connection(self, connected):
        if not connected and self.handle:
            self.mark_unknown("VMR disconnected before the navigation outcome was known")
            self.retry_cancel()
        elif connected and self.disconnected:
            self.retry_cancel()
        self.disconnected = not connected

    def request_cancel(self, reason):
        if self.cancel_deadline is None:
            self.reason = reason
            self.cancel_deadline = time.monotonic() + self.CANCEL_TIMEOUT
            try:
                self.handle.cancel()
            except Exception as exc:
                self.mark_unknown(f"VMR cancellation failed: {exc}")

    async def cancel(self, reason):
        handle = self.handle
        if handle and not handle.future.done():
            self.request_cancel(reason)
            if self.handle:
                done, _ = await asyncio.wait([handle.future], timeout=max(0, self.cancel_deadline - time.monotonic()))
                if not done and self.handle:
                    self.mark_unknown("VMR has not acknowledged cancellation")
        if handle:
            await asyncio.sleep(0)
        if self.outcome_unknown:
            raise ValueError("Navigation outcome unknown; stop the chassis locally and verify the task in VMR")
        if self.paused and reason != "pause":
            self.complete("cancelled", reason=reason)

    async def command(self, action, req):
        if action == "stop_nav":
            # The byte vetoes launch. Never wait for it before cancelling a live handle.
            if req.get("interrupt_pending") and self._interrupt_pending():
                os.read(self.stop_reader, 1)
            if req.get("expected_id") and self.goal and req["expected_id"] != self.goal["id"]:
                return {"status": "superseded"}
            if self.outcome_unknown or req.get("outcome_unknown"):
                if not self.uncertain_handle:
                    raise ValueError(self.LOST_HANDLE)
                self.retry_cancel()
                raise ValueError("Navigation outcome unknown after cancel attempt; stop locally and verify in VMR")
            await self.cancel("stopped")
            return {"status": "stopped"}
        if self.outcome_unknown:
            raise ValueError("Navigation outcome unknown; verify the old task in VMR")
        if action == "navigate":
            await self.cancel("superseded")
            self.started = time.monotonic()
            self.launch(req)
            return {"action_id": req["id"]}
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
        expired = self.goal and self._expired()
        if expired and self.paused:
            self.complete("error", error=self.TIMEOUT_ERROR)
        if not self.handle or self.handle.future.done():
            return
        if self.cancel_deadline is not None:
            if time.monotonic() >= self.cancel_deadline:
                self.mark_unknown("VMR has not acknowledged cancellation")
            return
        pose = pose_of(self.location)
        if pose and (not self.last_pose or math.hypot(pose["x"]-self.last_pose["x"], pose["y"]-self.last_pose["y"]) > .05):
            self.last_pose, self.last_move = pose, time.monotonic()
        if expired or time.monotonic() - self.last_move >= self.goal["stall_timeout"]:
            self.request_cancel(self.TIMEOUT_ERROR if expired else "stall_timeout")


class VmrMaps:
    def __init__(self, nav, manager, location, stream, stop_reader=None):
        self.manager, self.location, self.stream = manager, location, stream
        self.scans = MappingScan(location)
        self.navigation = Navigation(nav, manager, location, stream, stop_reader)
        self.subscribed = False

    def capture(self, enabled):
        import point_cloud
        if enabled and not self.subscribed and point_cloud.has_point_cloud_dev():
            point_cloud.point_cloud_pub(self.scans.receive)
            self.subscribed = True
        self.scans.enabled = enabled and self.subscribed
        if not enabled:
            self.scans.frames.clear()
        return self.scans.enabled

    def scan_batch(self):
        points = b"".join(points for _, points in list(self.scans.frames.values()))
        return {"scan": base64.b64encode(points).decode()}

    def snapshot(self):
        name = self.manager.get_current_map_name()
        pose = self.location.fresh()
        return {"state": "online" if pose else "partial", "map_name": name, "localization": pose}

    async def poll(self):
        import localization
        import py_client_common as rpc
        listening = False
        next_discovery = time.monotonic() + 5
        while True:
            try:
                if self.navigation.handle or self.navigation.uncertain_handle:
                    self.navigation.check_connection(rpc.is_client_connected())
                if not listening and localization.has_location_dev():
                    localization.loc_state(self.location.receive)
                    listening = True
                data = self.snapshot()
                now = time.monotonic()
                if data["localization"] is not None:
                    next_discovery = now + 5
                elif now >= next_discovery:
                    next_discovery = now + 5
                    data["localization_epoch"] = next((dev.start_time for dev in rpc.get_sub_server_details().details
                                                       if dev.namespace_name == "localization"), None)
            except Exception as exc:
                data = {"state": "unavailable", "message": str(exc)}
            if self.scans.enabled:
                data.update(self.scan_batch())
            self.navigation.check_progress()
            emit(self.stream, data)
            await asyncio.sleep(1)

    async def relocalize(self, req):
        import localization

        name = req["map_name"]
        if name != self.manager.get_current_map_name():
            raise ValueError("Relocalization requires the active chassis map")
        seed = localization.ReLocationInfo()
        seed.x, seed.y, seed.theta = req["x"], req["y"], req["yaw"]
        seed.timestamp_ns = time.time_ns()
        before = self.location.latest
        localization.relocate(seed)
        for _ in range(50):
            await asyncio.sleep(.2)
            pose = self.location.fresh()
            if (not pose or (before and int(pose["timestamp_ns"]) <= before[0])
                    or pose["status_code"] != 0 or pose["confidence"] <= 0):
                continue
            # Reject unrelated updates from the previous localization.
            if (math.hypot(pose["x"] - seed.x, pose["y"] - seed.y) > 1
                    or abs(math.remainder(pose["theta"] - seed.theta, math.tau)) > math.pi / 4):
                continue
            data = self.snapshot()
            if data["map_name"] != name:
                raise ValueError("Active map changed during relocalization")
            emit(self.stream, data)
            return {"status": "localized", "map_name": name,
                    "pose": {"x": pose["x"], "y": pose["y"], "yaw": pose["theta"]}}
        raise ValueError("VMR did not confirm localization near the selected pose")

    async def command(self, req):
        manager, action, name = self.manager, req["action"], req.get("map_name")
        if action == "list_maps":
            return {"maps": manager.get_map_list()}
        if action == "pose":
            return {"map_name": name or manager.get_current_map_name(), "pose": pose_of(self.location)}
        if action in ("navigate", "pause_nav", "resume_nav", "stop_nav"):
            return await self.navigation.command(action, req)
        if action == "record_cloud":
            if not self.capture(True):
                raise ValueError("VMR point cloud unavailable")
            return {}
        if action == "stop_record_cloud":
            emit(self.stream, self.scan_batch())
            if not req["keep_capture"]:
                self.capture(False)
            return {}
        if self.navigation.outcome_unknown:
            raise ValueError("Navigation outcome unknown; verify the old task in VMR")
        if self.navigation.goal:
            raise ValueError("Navigation active")
        if action == "relocalize":
            return await self.relocalize(req)
        if action == "load_map":
            if name not in manager.get_map_list():
                raise ValueError("Unknown chassis map")
            handle = manager.async_change_map(name)
            result = await handle.future
            if result.err_code or result.data:
                raise ValueError(result.err_message or str(result.data))
            self.location.latest = None
            reply = {"status": "loaded", "map_name": name}
            for _ in range(50):
                if self.location.fresh() and manager.get_current_map_name() == name:
                    break
                await asyncio.sleep(.2)
            else:
                reply["warning"] = "Map loaded but localization not yet confirmed"
            emit(self.stream, self.snapshot())
            return reply
        if action == "start_mapping":
            if name in manager.get_map_list():
                raise ValueError("Map name already in use")
            info = manager.MapInfo()
            info.name = name
            error, status = manager.start_mapping(info), "mapping"
        elif action == "stop_mapping":
            error, status = manager.stop_mapping(), "stopped"
        elif action == "delete_map":
            active = manager.get_current_map_name()
            if not active or name == active:
                raise ValueError("Cannot delete the current map or delete while its identity is unknown")
            error, status = manager.delete_map(name), "deleted"
        else:
            raise ValueError(f"Unknown command: {action}")
        if error:
            raise ValueError(error)
        if action == "start_mapping":
            self.location.latest = None
            self.capture(True)
        elif action == "stop_mapping" and not req["keep_capture"]:
            self.capture(False)
        return {"status": status, "map_name": name}


async def run(host, port, stream, resume_capture, stop_reader):
    import map_manager
    import nav
    import py_client_common as rpc

    # VMR binds navigation result handlers when the RPC client starts.
    config = rpc.ClientConfig()
    config.ip, config.port = host, port
    config.connect_timeout_ms = config.call_timeout_ms = RPC_TIMEOUT_S * 1000
    if not rpc.init_client(config):
        raise ConnectionError("VMR connection failed")
    try:
        if not map_manager.has_map_manager():
            raise ConnectionError("VMR map service unavailable")
        maps = VmrMaps(nav, map_manager, LocationFeedback(), stream, stop_reader)
        maps.capture(resume_capture)
        reader = asyncio.StreamReader()
        pipe, _ = await asyncio.get_running_loop().connect_read_pipe(lambda: asyncio.StreamReaderProtocol(reader), sys.stdin)
        poll = asyncio.create_task(maps.poll())
        try:
            while raw := await reader.readline():
                req = json.loads(raw)
                try:
                    reply = {"result": await maps.command(req)}
                except Exception as exc:
                    reply = {"error": str(exc), "outcome_unknown": maps.navigation.outcome_unknown}
                emit(stream, {"reply": req["id"], **reply})
        finally:
            pipe.close()
            poll.cancel()
            if maps.navigation.handle and not maps.navigation.handle.future.done():
                maps.navigation.handle.cancel()
            await asyncio.gather(poll, return_exceptions=True)
    finally:
        rpc.close_client()


def emit(snapshots, data):
    print(json.dumps(data, ensure_ascii=False, allow_nan=False), file=snapshots, flush=True)


if __name__ == "__main__":
    from common import logsafe

    logsafe.install(check_fd=False)
    with os.fdopen(int(sys.argv[3]), "w", encoding="utf-8") as snapshots:
        try:
            asyncio.run(run(sys.argv[1], int(sys.argv[2]), snapshots, bool(sys.argv[4]), int(sys.argv[5])))
        except Exception as exc:
            emit(snapshots, {"state": "unavailable", "message": str(exc)})
            sys.exit(1)
