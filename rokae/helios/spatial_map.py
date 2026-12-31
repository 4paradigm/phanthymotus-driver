"""Helios map preview and chassis controls. The SDK worker runs only while the card is active."""

from array import array
import base64
from concurrent.futures import Future, ThreadPoolExecutor, TimeoutError as FutureTimeout
from contextlib import nullcontext
import json
import math
import os
from pathlib import Path
from queue import Full, Queue
import sqlite3
import subprocess
import sys
import threading
import time
from urllib.parse import quote, unquote, urlsplit
import uuid

from common.vendor_runtime import tool
from .controlled_spatial import ControlledSpatial, NavigationCompletion, definition
from .odometry import chassis_feedback
from .relative_move import HeliosRelativeMove, base_taken
from .spatial_map_worker import Navigation, RPC_TIMEOUT_S
from .spatial_cloud import MAX_POINTS, XYZ, SavedCloud, load_native_cloud, mapping_frame, save_pcd
from . import spatial_cloud


WORKBENCH_PROTOCOL = "motus.workbench/1"
RELOCALIZATION_UI = "open_relocalization"
# These operations replace or invalidate the pose used for closed-loop motion.
LOCALIZATION_CHANGES = ("relocalize", "load_map", "start_mapping")


class NavigationId(str):
    """A wire-format string whose terminal result is released after the MCP reply."""
    response_mark = "helios_navigation"

    def __init__(self, value):
        self.terminal = Future()


class HeliosSpatialMap:
    PREFIX = "controlled_spatial_map"

    def __init__(self, config, namespace="rokae_helios", ros2=None, client=None):
        self._peers = ()
        self._base_lock = HeliosRelativeMove._base_lock
        self._ros2 = ros2
        self._node = self._map_publisher = None
        self._last_preview = None
        self._map_topic = f"/{namespace}/controlled_spatial/map"
        self.recording = None
        self._unsaved_cloud = None
        self._sample_count = 0
        self._retried_localization_epoch = None
        self.chassis = client or chassis_feedback(config)["chassis"]
        endpoint = urlsplit(self.chassis.url)
        self.cloud = SavedCloud(("https://" if endpoint.scheme == "wss" else "http://") + endpoint.netloc)
        self.preview_map = None
        self._map_names = ()
        self.control = ControlledSpatial(config.get("spatial_db", "/var/lib/helios-spatial/tags.db"))
        self.voxels = {}
        self._pending = {}
        flag = os.getenv("HELIOS_SPATIAL_NAV_ENABLED")
        self._navigation_enabled = flag == "1" if flag else config.get("spatial_navigation_enabled") is True
        self._navigation = None
        self._navigation_uncertain = False
        self._completion = None
        self._callbacks = ThreadPoolExecutor(max_workers=1, thread_name_prefix="helios-acp")
        # MCP tag operations and preview publication share this lock. Info and
        # motion interrupts bypass it and must not read the SQLite connection.
        self._operations = threading.RLock()
        self._stop_count = 0
        self._maintenance = ThreadPoolExecutor(max_workers=1, thread_name_prefix="helios-map")
        self._reaper = ThreadPoolExecutor(max_workers=1, thread_name_prefix="helios-vmr-exit")
        self._closing = None
        self._startup_errors = {}
        self._stopped = False
        self._last_tick = None
        self._tick_failed = False
        self._python = Path("/opt/sdk-python/bin/python3.12")
        self._sdk = Path("/opt/helios-spatial-sdk") / "lib"
        self._host = config.get("odometry_sdk_host", "192.168.0.100")
        self._port = int(config.get("odometry_sdk_port", 9003))
        self._lock = threading.RLock()
        self._users = set()
        self._process = None
        self._data = {"state": "idle"}
        self._last_map_read = self._next_attempt = 0.0

    def get_tool(self) -> dict:
        actions = {
            "start": {"params": [], "description": "Start the map preview"},
            "stop": {"params": [], "description": "Stop the map preview"},
            "info": {"params": [], "description": "Show preview and recording status"},
            RELOCALIZATION_UI: {"params": [], "description": "Open the map relocalization workbench"},
            "refresh": {"params": [], "description": "Refresh the map catalog and preview"},
            "select_map": {"params": ["map_name"], "required": ["map_name"], "description": "Select a map to preview"},
            "list_maps": {"params": [], "description": "List available maps and their tags"},
            "save_cloud": {"params": [], "description": "Save the current preview cloud"},
            "record_cloud": {"params": ["map_name", "overwrite"], "required": ["map_name"],
                             "description": "Record a preview cloud under the given map name"},
            "stop_record_cloud": {"params": [], "description": "Stop recording and save the preview cloud"},
        }
        schema = {"type": "object", "x-action-params": actions, "properties": {
            "action": {"type": "string", "enum": list(actions), "description": "Optional map-view control action",
                       "oneOf": [{"const": action, "title": "重定位" if action == RELOCALIZATION_UI else action}
                                 for action in actions]},
            "map_name": {"type": "string", "description": "Map name for select_map or record_cloud"},
            "overwrite": {"type": "boolean", "default": False, "description": "Whether record_cloud may overwrite an existing cached cloud"},
        }}
        # The workbench calls inspect directly; it is not a selectable canvas action.
        schema["x-workbench"] = {"protocol": WORKBENCH_PROTOCOL, "entry": RELOCALIZATION_UI,
                                 "title": "地图重定位", "actions": ["info", "stop", "inspect", "relocalize"]}
        return tool(self.PREFIX, "sensor", "Controlled spatial map view — saved maps, tags, live robot pose, "
                    "and SLAM point cloud when available.", schema,
                    topic_out=[{"topic": self._map_topic, "format": "sensor/mapping"}])

    def get_tools(self):
        return [self.get_tool(), definition()]

    def start(self):
        if self._ros2 is None or self._node is not None:
            return
        from rclpy.node import Node
        from std_msgs.msg import UInt8MultiArray

        node = Node("helios_spatial_map", context=self._ros2.ctx_core)
        try:
            self._map_publisher = node.create_publisher(UInt8MultiArray, self._map_topic, 10)
            self._cloud_message = UInt8MultiArray
            node.create_timer(1.0, self._schedule_tick)
            self._ros2.executor_core.add_node(node)
            self._node = node
        except Exception:
            self._map_publisher = None
            node.destroy_node()
            raise

    def _launch(self):
        for module in ("map_manager", "point_cloud", "nav", "localization", "py_client_common"):
            if not any(p.suffix in (".so", ".py") and p.is_file() for p in self._sdk.glob(f"{module}.*")):
                raise FileNotFoundError(
                    f"Missing {module} in {self._sdk}. Mount the full Helios VMR SDK via HELIOS_VMR_SDK_DIR")
        env = dict(os.environ, PYTHONPATH=os.pathsep.join((str(self._sdk), str(Path(__file__).resolve().parents[2]))),
                   LD_LIBRARY_PATH=os.pathsep.join((str(self._sdk), str(self._python.parent.parent / "lib"))))
        reader, writer = os.pipe()
        stop_reader, stop_writer = os.pipe()
        try:
            with os.fdopen(writer, "wb") as output, os.fdopen(stop_reader, "rb") as interrupt:
                proc = subprocess.Popen(
                    [str(self._python), str(Path(__file__).with_name("spatial_map_worker.py")), self._host,
                     str(self._port), str(output.fileno()), self.control.building or self.recording or "",
                     str(interrupt.fileno())],
                    pass_fds=(output.fileno(), interrupt.fileno()), env=env, stdin=subprocess.PIPE, text=True)
        except OSError:
            os.close(reader)
            os.close(stop_writer)
            raise
        self._stop_writer = stop_writer
        self._process = proc
        self._startup_errors.clear()
        self._last_map_read = time.monotonic()
        threading.Thread(target=self._receive, args=(proc, reader), daemon=True).start()

    def _receive(self, proc, reader):
        # A full pipe blocks the worker's event loop, including stdin EOF and
        # handle.cancel(). Keep draining after detaching a retiring worker.
        lines = Queue(maxsize=8)

        def enqueue(line):
            while True:
                try:
                    lines.put(line, timeout=.1)
                    return
                except Full:
                    # A detached consumer can no longer make space during wait().
                    if proc is not self._process:
                        return

        def drain():
            try:
                with os.fdopen(reader, encoding="utf-8") as stream:
                    for line in stream:
                        if proc is self._process:
                            enqueue(line)
            finally:
                enqueue(None)

        threading.Thread(target=drain, name="helios-vmr-pipe", daemon=True).start()
        for line in iter(lines.get, None):
            if not line.endswith("\n"):
                break
            try:
                data = json.loads(line)
            except json.JSONDecodeError as exc:
                print(f"[helios] invalid spatial worker reply: {exc}", file=sys.stderr)
                continue
            with self._lock:
                if proc is not self._process:
                    return
                if "navigation_finished" in data:
                    self._finish_navigation(data["navigation_finished"])
                    continue
                if "reply" in data:
                    ident = data["reply"]
                    if data.get("outcome_unknown"):
                        self._navigation_uncertain = True
                    result = data.get("result", {})
                    if result.get("action_id") == ident:
                        self._navigation = result["action_id"] = NavigationId(ident)
                    pending = self._pending.pop(ident, None)
                    if pending:
                        _, future = pending
                        future.set_result(data)
                    continue
                scan = data.pop("scan", "")
                if scan and (self.control.building or self.recording):
                    raw = base64.b64decode(scan)
                    for offset in range(0, len(raw), XYZ.size):
                        cell = tuple(math.floor(v * 10) for v in XYZ.unpack_from(raw, offset))
                        self.voxels[cell] = raw[offset:offset + XYZ.size]
                        if len(self.voxels) > MAX_POINTS:
                            self.voxels.pop(next(iter(self.voxels)))
                if not data:
                    continue
                epoch = data.pop("localization_epoch", None)
                if data.get("localization") is not None:
                    self._sample_count += 1
                    self._retried_localization_epoch = None
                elif (epoch and epoch != self._retried_localization_epoch and not self._navigation
                      and not self._navigation_uncertain
                      and not self._pending and self._operations.acquire(blocking=False)):
                    try:
                        # Rediscover the localization service without interrupting a card action.
                        self._retried_localization_epoch = epoch
                        self._end_process()
                        self._data = {"state": "waiting"}
                        return
                    finally:
                        self._operations.release()
                if data["state"] in ("online", "partial"):
                    self._last_map_read = time.monotonic()
                elif data["state"] == "unavailable" and self._data["state"] != "unavailable":
                    print(f"[helios] spatial VMR unavailable: {data['message'][:256]!r}", flush=True)
                self._data = data

    def _finish_navigation(self, result):
        if result["action_id"] == self._navigation:
            self._navigation_uncertain = result.get("outcome_unknown", False)
            self._navigation.terminal.set_result(result)
            self._navigation = None

    def response_sent(self, action_id):
        # The runtime calls this hook in finally, including while a failed write unwinds.
        if not isinstance(action_id, NavigationId):
            return
        if sys.exc_info()[0] is not None:
            try:
                self.command("stop_nav", expected_id=action_id)
            except (OSError, ValueError, RuntimeError) as exc:
                print(f"[helios] failed to cancel unacknowledged navigation {action_id}: {exc}", file=sys.stderr)
            return
        action_id.terminal.add_done_callback(self._notify_navigation)

    def _notify_navigation(self, done):
        self._callbacks.submit(self._completion.notify, done.result())

    def _end_process(self):
        proc, self._process = self._process, None
        if self._navigation:
            self._finish_navigation({"action_id": str(self._navigation), "state": "error",
                                     "error": "VMR connection closed before the navigation outcome was known",
                                     "outcome_unknown": True})
        for action, future in self._pending.values():
            if action in ("navigate", "resume_nav"):
                self._navigation_uncertain = True
            future.set_exception(ConnectionError("VMR connection closed; check chassis state before retrying"))
        self._pending.clear()
        if proc is not None:
            # EOF on the interrupt pipe vetoes pending launches immediately.
            # Reserve the base until the worker exits, without holding either lock.
            os.close(self._stop_writer)
            self._closing = self._reaper.submit(self._reap, proc)

    @staticmethod
    def _reap(proc):
        try:
            proc.stdin.close()
        except BrokenPipeError:
            pass  # The worker already closed its end.
        # EOF requests cancellation. Allow an in-flight call, cancel and RPC close.
        # Process exit alone never confirms a stop.
        try:
            proc.wait(timeout=3 * RPC_TIMEOUT_S + 2)
        except subprocess.TimeoutExpired:
            proc.kill()
            proc.wait()

    def _reaping(self):
        closing = self._closing
        return closing is not None and (not closing.done() or closing.exception() is not None)

    def _wait_for_exit(self):
        if self._closing is not None:
            self._closing.result()

    def _restart_worker(self, now):
        self._end_process()
        if self._data["state"] != "unavailable":
            self._data = {"state": "unavailable", "message": "VMR worker stopped reporting"}
            print("[helios] spatial VMR worker stopped reporting", flush=True)
        self._next_attempt = now + 2

    def _schedule_tick(self):
        if not self._stopped and (self._last_tick is None or self._last_tick.done()):
            error = self._last_tick.exception() if self._last_tick else None
            if error and not self._tick_failed:
                print(f"[helios] spatial map update failed: {error}", file=sys.stderr)
            self._tick_failed = error is not None
            self._last_tick = self._maintenance.submit(self._tick)

    def _tick(self):
        with self._lock:
            # A queued tick must not resume a persisted mapping session on shutdown.
            if self._stopped or self._reaping() or self._release_if_unused():
                return
            now = time.monotonic()
            if self._process and self._process.poll() is not None:
                self._restart_worker(now)
            # Map RPC failures do not imply loss of the navigation service.
            # Keep the only cancellable handle until the worker reports a terminal result.
            elif (self._process and not self._navigation and not self._navigation_uncertain
                  and now - self._last_map_read > 10 and not self._pending
                  and self._operations.acquire(blocking=False)):
                try:
                    self._restart_worker(now)
                finally:
                    self._operations.release()
            if self._process is None and now >= self._next_attempt:
                try:
                    self._launch()
                except OSError as exc:
                    self._data = {"state": "unavailable", "message": str(exc)}
                    self._next_attempt = now + 2
        # Skip a busy card rather than holding up worker maintenance or navigation.
        if self._operations.acquire(blocking=False):
            try:
                self._publish()
            finally:
                self._operations.release()

    def payload(self):
        with self._lock:
            data = self._data
            if data["state"] in ("online", "partial") and time.monotonic() - self._last_map_read > 6:
                data = {"state": "stale"}
            return {"map_name": None, "localization": None, **data}

    def base_blocker(self):
        with self._lock:
            if self._navigation_uncertain:
                return {"state": "error", "error": "Navigation outcome unknown; verify task end and chassis stop "
                        "in VMR before using controlled_spatial.stop_nav(confirm_inactive=true)"}
            if self._reaping():
                return {"error": "another card is closing the VMR worker; wait before moving"}
            if any(a in LOCALIZATION_CHANGES for a, _ in self._pending.values()):
                return {"error": "another card is changing the map or relocalizing; wait before moving"}
            if self._navigation or any(a in ("navigate", "resume_nav", "stop_nav") for a, _ in self._pending.values()):
                return {"error": "another card is navigating, paused or stopping the base; use stop_nav first"}
        return None

    def command(self, action, *, stop_count=None, confirm_inactive=False, **args):
        ident, future = uuid.uuid4().hex, Future()
        motion = action in ("navigate", "resume_nav")
        uses_base = motion or action in LOCALIZATION_CHANGES
        try:
            # _receive replaces the pending reservation with the active goal under
            # _lock. Neither waiting for VMR nor interrupting it needs the base lock.
            with (self._base_lock if uses_base else nullcontext()), self._lock:
                proc = self._process
                if action == "stop_nav":
                    if args.get("expected_id"):
                        if args["expected_id"] != self._navigation:
                            return
                    else:
                        # Operator interrupts also invalidate queued goals and outstanding pose reads.
                        self._stop_count += 1
                    if self._navigation_uncertain and confirm_inactive:
                        self._end_process()
                        self._navigation_uncertain = False
                        self._data = {"state": "waiting"}
                        return {"status": "stopped", "confirmed_by": "operator"}
                    pending_motion = any(a in ("navigate", "resume_nav") for a, _ in self._pending.values())
                    if not (self._navigation or self._navigation_uncertain or pending_motion):
                        return {"status": "stopped"}
                    if proc is None or proc.poll() is not None:
                        self._end_process()
                        raise ValueError(Navigation.LOST_HANDLE)
                    if pending_motion and not args.get("expected_id"):
                        # The worker may be awaiting supersession or setting speed before launch.
                        os.write(self._stop_writer, b"!")
                        args["interrupt_pending"] = True
                    args["outcome_unknown"] = self._navigation_uncertain
                elif self._navigation_uncertain and action in (
                        "navigate", "pause_nav", "resume_nav", "load_map", "relocalize", "start_mapping", "delete_map"):
                    raise ValueError("Navigation outcome unknown; confirm the stopped task in VMR, then use stop_nav with confirm_inactive")
                if stop_count is not None and stop_count != self._stop_count:
                    raise ValueError("Navigation interrupted before dispatch")
                if proc is None or proc.poll() is not None:
                    raise ConnectionError("VMR worker unavailable")
                if uses_base:
                    blocker = base_taken(self)
                    if blocker:
                        raise ValueError(blocker["error"])
                if action == "navigate" and self._completion is None:
                    # Pin the validated destination across all pending callbacks.
                    # Recreate the driver after changing the Core address or CA.
                    self._completion = NavigationCompletion()
                self._pending[ident] = (action, future)
                try:
                    proc.stdin.write(json.dumps({"id": ident, "action": action, **args}) + "\n")
                    proc.stdin.flush()
                except OSError:
                    self._end_process()
                    raise
            # The workbench allows 20 s. Leave time after the 10 s pose poll for
            # the SDK calls and return the failure before the HTTP deadline.
            reply = future.result(timeout=17 if action == "relocalize" else 25)
            if "error" in reply:
                raise ValueError(reply["error"])
            return reply["result"]
        except FutureTimeout as exc:
            if action in LOCALIZATION_CHANGES:
                # A delayed pose reset must not race the next move.
                with self._lock:
                    if ident in self._pending:
                        self._end_process()
            if motion:
                # A late acceptance has no MCP owner. Queue cancellation before releasing the request.
                try:
                    self.command("stop_nav")
                except (ValueError, OSError, RuntimeError):
                    with self._lock:
                        if ident in self._pending:
                            self._navigation_uncertain = True
                    raise
            raise RuntimeError("VMR command timed out; check chassis state before retrying") from exc
        finally:
            with self._lock:
                self._pending.pop(ident, None)

    def change_map(self, action, args):
        stopping = action == "stop_mapping"
        name = self.control.building if stopping else args.get("map_name")
        if stopping and not name:
            raise ValueError("No active mapping session")
        if not isinstance(name, str) or not name.strip():
            raise ValueError("map_name is required")
        if not stopping and (self.control.building or self.recording):
            raise ValueError("Finish the current mapping or recording session first")
        if action == "delete_map" and not self.control.db.execute("SELECT 1 FROM owned_maps WHERE name=?", (name,)).fetchone():
            raise ValueError("Only maps created by this card can be deleted")
        if action == "load_map" and self.cloud_path(name).is_file() and name not in self.command("list_maps")["maps"]:
            raise ValueError("This map is a preview-only cloud; load a native chassis map")
        result = self.command(action, map_name=name, keep_capture=bool(self.recording))
        with self._lock, self.control.db:
            if action == "delete_map":
                self.control.db.execute("DELETE FROM tags WHERE map=?", (name,))
                self.control.db.execute("DELETE FROM owned_maps WHERE name=?", (name,))
                self.cloud_path(name).unlink(missing_ok=True)
                self.native_path(name).unlink(missing_ok=True)
                self._map_names = tuple(m for m in self._map_names if m != name)
                if self.preview_map == name:
                    self.preview_map = None
                return result
            if action == "start_mapping":
                self.control.db.execute("INSERT INTO mapping_session VALUES (?)", (name,))
                self.control.db.execute("INSERT OR REPLACE INTO owned_maps VALUES (?,?)", (name, int(time.time())))
                self.control.building = name
            if stopping:
                self.control.db.execute("DELETE FROM mapping_session")
        if action in ("load_map", "stop_mapping"):
            self.export_native(name, result)
        with self._lock:
            if stopping:
                self.control.building = None
            self.preview_map = name
            self.cloud.clear()
            if not self.recording:
                self.voxels.clear()
        return result

    def cloud_path(self, name):
        return self.control.path.parent / (quote(name, safe="") + ".pcd")

    def native_path(self, name):
        return self.control.path.parent / "native" / self.cloud_path(name).name

    def export_native(self, name, result):
        path = self.native_path(name)
        try:
            _, points = spatial_cloud.fetch_map(self.cloud.origin, name)
            path.parent.mkdir(exist_ok=True)
            save_pcd(path, points)
            result["pcd_path"] = str(path)
        except Exception as exc:
            result["pcd_path"] = None
            result["warning"] = (result.get("warning", "") + f" Map saved on chassis; local PCD export failed: {exc}").strip()

    def _catalog_names(self):
        # Workbench info runs outside _operations and must not use the SQLite connection.
        cached = (unquote(p.stem) for p in self.control.path.parent.glob("*.pcd"))
        unsaved = self._unsaved_cloud[0] if self._unsaved_cloud else None
        names = (*self._map_names, *cached, self.recording, self.control.building, unsaved)
        return dict.fromkeys(name for name in names if name)

    def maps(self, refresh=False, tags=False):
        if refresh:
            self._map_names = tuple(self.command("list_maps")["maps"])
        with self._lock:
            owned = dict(self.control.db.execute("SELECT name, created_at FROM owned_maps")) if self.control.db else {}
            rows = [{"name": name, "pcd_path": str(self.native_path(name) if name in self._map_names else self.cloud_path(name)), "created_at": owned.get(name)}
                    for name in self._catalog_names()]
            if tags:
                for row in rows:
                    row["tags"] = self.control.tags(row["name"])
                    cache = self.cloud_path(row["name"])
                    row["cloud_path"] = str(cache) if cache.is_file() else None
            return rows

    def display_name(self):
        return self.recording or self.control.building or self.preview_map or self.payload()["map_name"]

    def _points(self, name):
        with self._lock:
            if self.recording or self.control.building:
                # Each voxel holds one packed XYZ record from the worker.
                return b"".join(self.voxels.values())
            if not name:
                return b""
            if self._unsaved_cloud and self._unsaved_cloud[0] == name:
                return self._unsaved_cloud[1]
            return self.cloud.read(name, self.cloud_path(name), self.native_path(name))

    def _save(self):
        with self._lock:
            if self._unsaved_cloud:
                name, points = self._unsaved_cloud
            else:
                name = self.display_name()
                points = self._points(name)
        if not name or not points:
            return False
        save_pcd(self.cloud_path(name), points)
        with self._lock:
            self._unsaved_cloud = None
            self.cloud.clear()
        return True

    def _stop_recording(self):
        recording = bool(self.recording)
        name = self._unsaved_cloud[0] if self._unsaved_cloud else self.display_name()
        try:
            if recording:
                self.command("stop_record_cloud", keep_capture=bool(self.control.building))
        finally:
            if recording:
                # Freeze the final scan even on disconnect. Mapping can keep filling voxels.
                with self._lock:
                    points = self._points(name)
                    self.recording = None
                    if points:
                        self._unsaved_cloud = (name, points)
                    if not self.control.building:
                        self.voxels.clear()
            saved = self._unsaved_cloud is not None and self._save()
        return {"status": "stopped", "map_name": name, "was_recording": recording, "saved": saved}

    def _publish(self, *, force=False):
        # The caller holds _operations. Only snapshot mutable state under the command lock.
        with self._lock:
            if self.PREFIX not in self._users or self._map_publisher is None:
                return
            current = self.payload()
            name = self.display_name()
            active = self.control.building or self.recording or name == current["map_name"]
            pose = current["localization"] if active else None
            points = self._points(name)
            tags = self.control.tags(name)
        # The SDK updates its timestamp even when the displayed pose is unchanged.
        position = (pose["x"], pose["y"], pose["theta"]) if pose else None
        preview = (name, points, position, tags, self._map_publisher.get_subscription_count())
        if not force and preview == self._last_preview:
            return
        message = self._cloud_message()
        message.data = array("B", mapping_frame(points, pose, tags))
        self._map_publisher.publish(message)
        self._last_preview = preview

    def _info(self, state):
        with self._lock:
            busy = self._reaping() or self._navigation_uncertain or bool(self._navigation) or any(
                action == "navigate" or action in LOCALIZATION_CHANGES for action, _ in self._pending.values())
            return {"state": state, "busy": busy, "topic_out": self.get_tool()["topic_out"],
                    **self._catalog_info(len(self._catalog_names())), "slam_info_count": self._sample_count,
                    "startup_error": self._startup_errors.get(self.PREFIX, self._data.get("message"))}

    def _catalog_info(self, count):
        return {"active_map": self.display_name(), "cloud_dir": str(self.control.path.parent),
                "map_count": count, "recording": bool(self.recording),
                "unsaved_cloud": self._unsaved_cloud[0] if self._unsaved_cloud else None}

    def _preview(self, action, args):
        if action == RELOCALIZATION_UI:
            path = Path(__file__).with_name("resource") / "relocalization.html"
            return {"protocol": WORKBENCH_PROTOCOL, "html": path.read_text(encoding="utf-8")}
        if action == "relocalize":
            return self.control.execute(action, args, self)
        if action == "list_maps":
            maps = self.maps(refresh=True, tags=True)
            return {"maps": maps, **self._catalog_info(len(maps))}
        if action in ("select_map", "record_cloud"):
            name = args.get("map_name")
            if not isinstance(name, str) or not name.strip():
                raise ValueError("map_name is required")
            if (self.control.building or self.recording) and self.display_name() != name:
                raise ValueError("Cannot select another map while recording")
            if action == "select_map":
                if name not in [m["name"] for m in self.maps(refresh=True)]:
                    raise ValueError(f"Map '{name}' not found")
                with self._lock:
                    self.preview_map = name
                self._publish(force=True)
                return self._info("selected")
            result = {"status": "recording", "map_name": name, "cloud_path": str(self.cloud_path(name))}
            if self.recording == name:
                return result
            if self._unsaved_cloud:
                raise ValueError("Retry stop_record_cloud to save the previous recording first")
            if self.cloud_path(name).exists() and args.get("overwrite") is not True:
                raise ValueError("Cached cloud already exists. Set overwrite=true to replace it.")
            self.command("record_cloud")
            with self._lock:
                if not self.control.building:
                    self.voxels.clear()
                self.recording = self.preview_map = name
            return result
        if action == "stop_record_cloud":
            return self._stop_recording()
        if action == "save_cloud":
            saved = self._save()
            state = "saved" if saved else "ready"
            if not saved and not (self.recording or self.control.building) and self.cloud.loading:
                state = "loading"
            return {**self._info(state), "saved": saved}
        if action in (self.PREFIX, "refresh", "start"):
            self.maps(refresh=True)
            self._publish(force=True)
            return self._info("running" if action == "start" else "ready")
        raise ValueError(f"Unknown action: {action}")

    def _enable(self, key):
        with self._lock:
            if self._stopped:
                raise RuntimeError("Spatial driver has stopped")
            if self._reaping():
                raise RuntimeError("VMR worker is still shutting down")
            self.control.open()
            if self._process is None:
                try:
                    self._launch()
                except OSError as exc:
                    # Failed starts do not acquire a subscription. Retain the error
                    # across idle cleanup until this card is stopped or retried.
                    self._startup_errors[key] = str(exc)
                    self._data = {"state": "unavailable", "message": str(exc)}
                    raise
                self._data = {"state": "waiting"}
                self.chassis.start()
            self._users.add(key)

    def _release_if_unused(self):
        if self._users or self.control.building:
            return False
        # Keep the original VMR handle available for cancellation until the operator confirms.
        if (self._navigation or self._navigation_uncertain) and self._process is not None and self._process.poll() is None:
            return False
        if self.control.db is not None:
            self._disconnect()
        return True

    def _disconnect(self):
        self._end_process()
        self.chassis.stop()
        self.control.close()
        self.cloud.clear()
        self.preview_map = None
        self._data = {"state": "idle"}

    def stop(self):
        with self._operations, self._lock:
            self._stopped = True
            self._users.clear()
            self._startup_errors.clear()
            self._disconnect()
            self.cloud.pool.shutdown(wait=False, cancel_futures=True)
            if self._node is not None:
                self._ros2.executor_core.remove_node(self._node)
                self._node.destroy_node()
                self._node = self._map_publisher = None
        self._maintenance.shutdown(wait=True)
        self._reaper.shutdown(wait=True)
        self._callbacks.shutdown(wait=True)

    def _inspect(self):
        with self._operations:
            self._enable(self.PREFIX)
            name = self.command("pose")["map_name"]
        # Download outside _operations so the canvas can stop the map card during I/O.
        if not name:
            raise ValueError("请先加载原厂地图")
        points = load_native_cloud(self.cloud.origin, name, self.native_path(name))
        if not points:
            raise ValueError("当前原厂地图没有可显示的点")
        preview = spatial_cloud.sample_points(points)
        return {"map_name": name, "xyz_f32le": base64.b64encode(preview).decode("ascii")}

    def _card_info(self, key):
        with self._lock:
            if key in self._startup_errors:
                state = "unavailable"
            elif key not in self._users:
                state = "idle"
            elif self._data["state"] == "unavailable" or self._process is None or self._process.poll() is not None:
                state = "unavailable"
            else:
                state = "running" if key == self.PREFIX else "ready"
            if key == self.PREFIX:
                return self._info(state)
            info = {"state": state, "navigation_enabled": self._navigation_enabled}
            if key in self._startup_errors:
                info["startup_error"] = self._startup_errors[key]
            if self._navigation_uncertain:
                info.update(outcome_unknown=True,
                            warning="Navigation outcome unknown. Verify the chassis has stopped and the task ended in VMR.")
            return info

    def dispatch(self, action, args):
        key = args.get("_tool_name", self.PREFIX)
        stops = self._stop_count
        try:
            if action in ("navigate_to_pose", "navigate_to_tag", "resume_nav") and not self._navigation_enabled:
                raise ValueError("Navigation disabled (spatial_navigation_enabled / HELIOS_SPATIAL_NAV_ENABLED)")
            if key == self.PREFIX and action == "inspect":
                return self._inspect()
            if key == "controlled_spatial" and action == "stop_nav":
                if args.get("confirm_inactive") is True:
                    with self._operations:
                        result = self.command("stop_nav", confirm_inactive=True)
                        self._wait_for_exit()
                        return result
                return self.command("stop_nav")
            if key == "controlled_spatial" and action == "stop":
                # Interrupt before waiting for map I/O. Card lifecycle and motion outcome are independent.
                try:
                    self.command("stop_nav")
                except (ValueError, OSError, RuntimeError):
                    if not self._navigation_uncertain:
                        raise
            # The workbench asks for busy while another request awaits the VMR reply.
            if action == "info":
                return self._card_info(key)
            with self._operations:
                if action == "config":
                    return {"state": "configured"}
                if action == "stop":
                    try:
                        if key == self.PREFIX and (self.recording or self._unsaved_cloud):
                            self._stop_recording()
                    finally:
                        with self._lock:
                            self._users.discard(key)
                            self._startup_errors.pop(key, None)
                            if key == self.PREFIX:
                                self.preview_map = self._last_preview = None
                            self._release_if_unused()
                        self._wait_for_exit()
                    return self._card_info(key)
                if key == self.PREFIX and self._unsaved_cloud and action in ("stop_record_cloud", "save_cloud"):
                    return self._preview(action, args)
                if key == "controlled_spatial" and action in ("navigate_to_pose", "navigate_to_tag", "pause_nav", "resume_nav"):
                    if stops != self._stop_count:
                        return {"error": "Navigation interrupted before dispatch"}
                    self._enable(key)
                    return self.control.execute(action, args, self, stop_count=stops)
                self._enable(key)
                if key == self.PREFIX:
                    return self._preview(action, args)
                if action == "start":
                    return {"state": "ready"}
                return self.control.execute(action, args, self)
        except (ValueError, OSError, RuntimeError, sqlite3.Error) as exc:
            return {"error": str(exc)}
