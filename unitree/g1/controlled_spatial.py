"""
ControlledSpatialPlugin — 人工控制建图与导航 actuator。

用户流程：
1. start_mapping(map_name) → 开始建图，用遥控器控制机器人行走
2. tag_place(name) → 记录当前位置/朝向，关联语义 tag
3. list_tags → 列出当前地图所有 tag
4. stop_mapping → 停止建图并保存
5. list_maps → 列出所有已保存地图
6. delete_map(map_name) → 删除地图及关联数据
7. load_map(map_name) → 载入地图（机器人需站在初始点）
8. navigate_to_tag(tag_name) → 导航到指定 tag
"""

from __future__ import annotations

import json
import math
import os
import multiprocessing
import sqlite3
import threading
import time
from typing import NamedTuple

from safety_harness import NAV_ARRIVAL_RADIUS_M, unconfirmed_navigation


# ── RPC Error Codes ──────────────────────────────────────────────────────────

RPC_ERROR_DESCRIPTIONS = {
    3102: "send request failed",
    3103: "API not registered",
    3104: "request timeout",
    3105: "request/response mismatch",
    3106: "invalid response data",
    3107: "invalid lease",
    3201: "server send error",
    3202: "server internal error",
    3203: "server API not implemented",
    3204: "server API parameter error",
    3205: "server lease denied",
}


def _rpc_error(action: str, code: int, resp=None) -> dict:
    desc = RPC_ERROR_DESCRIPTIONS.get(code, "unknown error")
    return {"error": f"{action} failed: {desc} (code={code})", "response": resp}


# ── SLAM RPC Subprocess Proxy ────────────────────────────────────────────────
# The driver process has ~50 threads causing severe GIL contention. CycloneDDS
# listener callbacks (which need the GIL) get starved, so RPC responses arrive
# >5s late. Running SLAM RPC calls in a subprocess with minimal threads avoids
# this entirely — proven to work in <1s by standalone test.

def _slam_rpc_worker(cmd_queue: multiprocessing.Queue, result_queue: multiprocessing.Queue,
                     network_iface: str):
    """Subprocess: holds a dedicated SlamClient, processes RPC commands."""
    from unitree_sdk2py.core.channel import ChannelFactoryInitialize
    from unitree_sdk2py.g1.slam.slam_client import SlamClient

    ChannelFactoryInitialize(0, network_iface)
    client = SlamClient()
    client.Init()
    client.SetTimeout(10.0)  # must be AFTER Init() — Init() resets timeout to 5.0
    time.sleep(0.5)
    print("[SlamRpcWorker] ready", flush=True)

    while True:
        try:
            cmd = cmd_queue.get()
        except Exception:
            break
        if cmd is None:
            break

        method = cmd.get("method")
        request_id = cmd.get("id")
        args = cmd.get("args", {})
        try:
            if method == "StartMapping":
                code, resp = client.StartMapping()
            elif method == "StopMapping":
                code, resp = client.StopMapping(args["address"])
            elif method == "InitPose":
                code, resp = client.InitPose(**args)
            elif method == "NavigateTo":
                code, resp = client.NavigateTo(**args)
            elif method == "PauseNav":
                code, resp = client.PauseNav()
            elif method == "ResumeNav":
                code, resp = client.ResumeNav()
            else:
                code, resp = -1, f"unknown method: {method}"
        except Exception as e:
            code, resp = -1, str(e)
        result_queue.put({"id": request_id, "code": code, "resp": resp})


class _SlamRpcProxy:
    """Proxy that forwards SLAM RPC calls to a subprocess."""

    def __init__(self, network_iface: str = "eth0"):
        ctx = multiprocessing.get_context("spawn")  # 'spawn' starts fresh process (no inherited DDS state)
        self._cmd_q = ctx.Queue()
        self._result_q = ctx.Queue()
        self._proc = ctx.Process(
            target=_slam_rpc_worker,
            args=(self._cmd_q, self._result_q, network_iface),
            daemon=True,
        )
        self._proc.start()
        self._lock = threading.Lock()
        self._request_id = 0

    def _call(self, method: str, args: dict | None = None, timeout: float = 15.0) -> tuple:
        with self._lock:
            # A timed-out request may reply after the next stop has begun.
            self._request_id += 1
            self._cmd_q.put({"id": self._request_id, "method": method, "args": args or {}})
            deadline = time.monotonic() + timeout
            try:
                while (remaining := deadline - time.monotonic()) > 0:
                    result = self._result_q.get(timeout=remaining)
                    if result.get("id") == self._request_id:
                        return result["code"], result["resp"]
            except Exception:
                return 3104, None
            return 3104, None

    def StartMapping(self) -> tuple:
        return self._call("StartMapping")

    def StopMapping(self, address: str) -> tuple:
        return self._call("StopMapping", {"address": address})

    def InitPose(self, x=0.0, y=0.0, z=0.0, q_x=0.0, q_y=0.0, q_z=0.0, q_w=1.0, address="") -> tuple:
        return self._call("InitPose", {"x": x, "y": y, "z": z, "q_x": q_x, "q_y": q_y, "q_z": q_z, "q_w": q_w, "address": address})

    def NavigateTo(self, x, y, z=0.0, q_x=0.0, q_y=0.0, q_z=0.0, q_w=1.0, speed=0.5, mode=1) -> tuple:
        return self._call("NavigateTo", {"x": x, "y": y, "z": z, "q_x": q_x, "q_y": q_y, "q_z": q_z, "q_w": q_w, "speed": speed, "mode": mode})

    def PauseNav(self) -> tuple:
        return self._call("PauseNav")

    def ResumeNav(self) -> tuple:
        return self._call("ResumeNav")

    def stop(self):
        try:
            self._cmd_q.put(None)
            self._proc.join(timeout=3)
        except Exception:
            pass


# ── Database ─────────────────────────────────────────────────────────────────

class _ControlledSpatialDB:
    """SQLite storage for controlled maps and POIs."""

    def __init__(self, db_path: str):
        os.makedirs(os.path.dirname(db_path) if os.path.dirname(db_path) else '.', exist_ok=True)
        self._conn = sqlite3.connect(db_path, check_same_thread=False)
        self._conn.row_factory = sqlite3.Row
        self._migrate()

    def _migrate(self):
        c = self._conn.cursor()
        c.executescript("""
            CREATE TABLE IF NOT EXISTS maps (
                name TEXT PRIMARY KEY,
                pcd_path TEXT NOT NULL,
                created_at REAL DEFAULT (strftime('%s','now'))
            );
            CREATE TABLE IF NOT EXISTS poi (
                id INTEGER PRIMARY KEY AUTOINCREMENT,
                name TEXT NOT NULL,
                description TEXT DEFAULT '',
                x REAL NOT NULL, y REAL NOT NULL, yaw REAL DEFAULT 0,
                map_name TEXT NOT NULL,
                created_at REAL DEFAULT (strftime('%s','now')),
                UNIQUE(name, map_name)
            );
            CREATE TABLE IF NOT EXISTS state (
                key TEXT PRIMARY KEY,
                value TEXT,
                updated_at REAL DEFAULT (strftime('%s','now'))
            );
        """)
        self._conn.commit()

    def add_map(self, name: str, pcd_path: str):
        # Clear old POIs if map name already exists (re-mapping)
        self._conn.execute("DELETE FROM poi WHERE map_name = ?", (name,))
        self._conn.execute(
            "INSERT OR REPLACE INTO maps (name, pcd_path) VALUES (?, ?)", (name, pcd_path)
        )
        self._conn.commit()

    def get_map(self, name: str) -> dict | None:
        row = self._conn.execute("SELECT * FROM maps WHERE name = ?", (name,)).fetchone()
        return dict(row) if row else None

    def list_maps(self) -> list[dict]:
        rows = self._conn.execute("SELECT name, pcd_path, created_at FROM maps ORDER BY created_at DESC").fetchall()
        return [dict(r) for r in rows]

    def list_maps_with_pois(self) -> list[dict]:
        maps = self.list_maps()
        for item in maps:
            item["tags"] = self.list_pois(item["name"])
        return maps

    def set_state(self, key: str, value: str | None):
        if value is None:
            self._conn.execute("DELETE FROM state WHERE key = ?", (key,))
        else:
            self._conn.execute(
                "INSERT OR REPLACE INTO state (key, value, updated_at) VALUES (?, ?, strftime('%s','now'))",
                (key, value),
            )
        self._conn.commit()

    def get_state(self, key: str) -> str | None:
        row = self._conn.execute("SELECT value FROM state WHERE key = ?", (key,)).fetchone()
        return row["value"] if row else None

    def delete_map(self, name: str) -> bool:
        """Delete map record and associated POIs. PCD deletion is best-effort."""
        map_info = self.get_map(name)
        if not map_info:
            return False
        # Try to delete PCD file (may fail if running in container)
        pcd_path = map_info["pcd_path"]
        try:
            os.remove(pcd_path)
        except OSError:
            pass
        # Delete POIs and map record
        self._conn.execute("DELETE FROM poi WHERE map_name = ?", (name,))
        self._conn.execute("DELETE FROM maps WHERE name = ?", (name,))
        self._conn.commit()
        return True

    def add_poi(self, name: str, x: float, y: float, yaw: float, map_name: str, description: str = ""):
        self._conn.execute(
            "INSERT OR REPLACE INTO poi (name, description, x, y, yaw, map_name) VALUES (?, ?, ?, ?, ?, ?)",
            (name, description, x, y, yaw, map_name)
        )
        self._conn.commit()

    def delete_poi(self, name: str, map_name: str) -> bool:
        cur = self._conn.execute("DELETE FROM poi WHERE name = ? AND map_name = ?", (name, map_name))
        self._conn.commit()
        return cur.rowcount > 0

    def list_pois(self, map_name: str) -> list[dict]:
        rows = self._conn.execute(
            "SELECT name, description, x, y, yaw FROM poi WHERE map_name = ? ORDER BY name",
            (map_name,)
        ).fetchall()
        return [dict(r) for r in rows]

    def find_poi(self, query: str, map_name: str) -> dict | None:
        row = self._conn.execute(
            "SELECT name, description, x, y, yaw FROM poi WHERE map_name = ? AND name LIKE ?",
            (map_name, f"%{query}%")
        ).fetchone()
        return dict(row) if row else None


# ── Helpers ──────────────────────────────────────────────────────────────────

def _bearing_label(dx: float, dy: float) -> str:
    """Convert delta (x=forward, y=left) to bearing label."""
    angle = math.atan2(dy, dx)
    deg = math.degrees(angle)
    if -22.5 <= deg < 22.5:
        return "front"
    elif 22.5 <= deg < 67.5:
        return "left_front"
    elif 67.5 <= deg < 112.5:
        return "left"
    elif 112.5 <= deg < 157.5:
        return "left_behind"
    elif -67.5 <= deg < -22.5:
        return "right_front"
    elif -112.5 <= deg < -67.5:
        return "right"
    elif -157.5 <= deg < -112.5:
        return "right_behind"
    else:
        return "behind"


# ── Navigation arrival ───────────────────────────────────────────────────────
#
# The G1 SLAM service does **not** publish `ctrl_info`, so `is_arrived` never
# arrives — verified on the robot (rt/slam_info carries only `robot_data`,
# `pos_info` and `mapping_info`) and already noted in safety_harness.py. The one
# arrival signal that exists is the pose stream: the robot is there when it is
# within this radius of the target.
#
# That radius is `NAV_ARRIVAL_RADIUS_M`, imported at the top of this file rather
# than repeated here: there are two wait paths (SmartMotion's and the one below)
# and a robot that "arrives" at a different distance depending on which process is
# watching is a bug waiting to be blamed on the map.
#
# A pose only means "where the robot is now" while `pos_info` is flowing. It stops
# the moment localization is lost, and `_current_pose` then keeps reporting the
# last fix forever. Declaring arrival off such a reading would report a navigation
# that never started as complete, if the robot happened to be parked near the
# target — so a stale pose decides nothing and the stall timeout handles it.
POSE_FRESH_S = 3.0


# ── ACP Helper ───────────────────────────────────────────────────────────────

def _acp_notify(action_id: str, status: str, result: dict, tool: str = "controlled_spatial"):
    """POST action completion to Agent Core."""
    import urllib.request as _urllib
    import ssl as _ssl
    import os as _os

    agent_core_url = _os.environ.get("AGENT_CORE_URL", "https://localhost:15678")
    ctx = _ssl.create_default_context()
    ctx.check_hostname = False
    ctx.verify_mode = _ssl.CERT_NONE
    payload = json.dumps({
        "action_id": action_id,
        "status": status,
        "result": result,
        "tool": tool,
        "ts": time.time(),
    }).encode()
    try:
        req = _urllib.Request(
            f"{agent_core_url}/api/acp/complete",
            data=payload,
            headers={"Content-Type": "application/json"},
            method="POST",
        )
        _urllib.urlopen(req, timeout=5, context=ctx)
    except Exception as e:
        import sys
        print(f"[ACP] callback failed for {action_id}: {e}", file=sys.stderr)


# ── Plugin ───────────────────────────────────────────────────────────────────

class _NavWatch(NamedTuple):
    action_id: str
    target: str
    stall_timeout: float
    pose: dict
    generation: int = 0


class ControlledSpatialPlugin:
    """Controlled mapping & navigation — user drives the robot manually during mapping."""

    PREFIX = "controlled_spatial"
    _nav_dispatch_error: str | None = None  # Isolated SLAM has no SmartMotion state.

    def __init__(self, plugin_config: dict, namespace: str, executor, slam_client, smart_motion=None):
        # When smart_motion is available, ALL SLAM RPC calls are routed through it
        # so that InitPose (1804) and NavigateTo (1102) use the same SlamClient instance
        # in the same subprocess. This is critical: the SLAM service tracks client
        # sessions by request identity, and a NavigateTo from a different client
        # after InitPose is the primary cause of 3401 errors.
        self._smart_motion = smart_motion
        if smart_motion:
            self._client = None  # will use smart_motion for all SLAM RPC
        else:
            # Fallback: subprocess proxy when smart_motion is disabled
            network_iface = plugin_config.get("network_iface", "eth0")
            self._client = _SlamRpcProxy(network_iface)
        self._pcd_dir = plugin_config.get("native_slam_pcd_dir", "/home/unitree")  # SLAM 服务写 PCD 的机器人本机路径
        db_path = plugin_config.get("native_slam_db_path", "/opt/phanthy-motus/data/controlled_spatial.db")
        self._db = _ControlledSpatialDB(db_path)

        # State
        self._active_map: str | None = None
        self._is_mapping: bool = False
        self._current_pose: dict | None = None
        self._pose_ts: float = 0.0  # monotonic stamp of _current_pose
        self._map_status: str = "idle"  # idle | mapping | localized
        self._nav_target_pose: dict | None = None  # {x, y} of the nav in flight
        self._nav_arrived = threading.Event()
        self._nav_error: str | None = None
        self._nav_action_id: str | None = None  # current navigate ACP action_id
        self._nav_watch = None
        self._last_db_map_status: str | None = None
        self._lock = threading.Lock()
        # Serialize goal admission through both cards, including installation
        # of the watch. Never hold the pose lock across a motion RPC.
        self._nav_submit_lock = threading.Lock()

        # Subscribe DDS for pose updates
        self._dds_subs = []
        try:
            from unitree_sdk2py.core.channel import ChannelSubscriber
            from unitree_sdk2py.idl.std_msgs.msg.dds_ import String_
            info_sub = ChannelSubscriber("rt/slam_info", String_)
            info_sub.Init(self._on_slam_info, 10)
            self._dds_subs.append(info_sub)
            print("[ControlledSpatial] subscribed rt/slam_info")
        except Exception as e:
            print(f"[ControlledSpatial] failed to subscribe rt/slam_info: {e}")

    def get_tools(self) -> list:
        return [self._tool_def()]

    def _tool_def(self) -> dict:
        return {
            "name": "controlled_spatial",
            "type": "actuator",
            "multiInstance": False,
            "description": (
                "Controlled mapping & navigation — user manually drives the robot during mapping. "
                "Supports: start/stop mapping, tag places, list/delete maps, load map, navigate between tags."
            ),
            "inputSchema": {
                "type": "object",
                "properties": {
                    "action": {
                        "type": "string",
                        "enum": [
                            "start_mapping", "stop_mapping",
                            "tag_place", "untag_place", "list_tags",
                            "list_maps", "delete_map",
                            "load_map",
                            "navigate_to_tag", "navigate_to_pose",
                            "pause_nav", "resume_nav", "stop_nav",
                        ],
                        "description": "Action to perform",
                    },
                    "map_name": {"type": "string", "description": "Map name (for start_mapping, delete_map, load_map)"},
                    "name": {"type": "string", "description": "POI tag name"},
                    "description": {"type": "string", "description": "POI description"},
                    "tag_name": {"type": "string", "description": "Target tag name for navigation"},
                    "x": {"type": "number", "description": "Target X coordinate (meters)"},
                    "y": {"type": "number", "description": "Target Y coordinate (meters)"},
                    "yaw": {"type": "number", "description": "Target yaw (radians)"},
                    "speed": {"type": "number", "description": "Navigation speed 0.2-0.8 m/s (default 0.5)"},
                    "mode": {"type": "integer", "description": "Obstacle mode: 1=stop(default), 0=detour"},
                    "stall_timeout": {"type": "number", "description": "Seconds without movement before declaring timeout (default 90)"},
                },
                "required": ["action"],
                "x-completion": {
                    "actions": ["navigate_to_tag", "navigate_to_pose"],
                    "timeout": 180,
                },
                # Drives the chassis. Same channel as loco — the two must serialise
                # against each other, but a 180s navigation should not block speech.
                "x-resource": "base",
                "x-action-params": {
                    "start_mapping": {"params": ["map_name"], "description": "Start SLAM mapping with given map name"},
                    "stop_mapping": {"params": [], "description": "Stop mapping and save the map"},
                    "tag_place": {"params": ["name", "description"], "description": "Tag current position with a semantic name"},
                    "untag_place": {"params": ["name"], "description": "Remove a place tag"},
                    "list_tags": {"params": [], "description": "List all tags in current map with relative positions"},
                    "list_maps": {"params": [], "description": "List all saved maps"},
                    "delete_map": {"params": ["map_name"], "description": "Delete a map and its associated data"},
                    "load_map": {"params": ["map_name"], "description": "Load a map (robot must be at map origin)"},
                    "navigate_to_tag": {"params": ["tag_name", "speed", "mode"], "description": "Navigate to a tagged place. System automatically waits for arrival via ACP barrier."},
                    "navigate_to_pose": {"params": ["x", "y", "yaw", "speed", "mode"], "description": "Navigate to coordinates. System automatically waits for arrival via ACP barrier."},
                    "pause_nav": {"params": [], "description": "Pause navigation"},
                    "resume_nav": {"params": [], "description": "Resume navigation"},
                    "stop_nav": {"params": [], "description": "Stop and cancel navigation"},
                },
            },
        }

    def start(self) -> None:
        pass

    def stop(self) -> None:
        if self._client and hasattr(self._client, 'stop'):
            self._client.stop()

    # ── DDS callback ─────────────────────────────────────────────────────────

    def _on_slam_info(self, msg) -> None:
        try:
            data = json.loads(msg.data)
        except Exception:
            return

        msg_type = data.get("type", "")
        if msg_type in ("pos_info", "mapping_info"):
            pose_data = data.get("data", {}).get("currentPose")
            if pose_data:
                q_x = float(pose_data.get("q_x", 0.0))
                q_y = float(pose_data.get("q_y", 0.0))
                q_z = float(pose_data.get("q_z", 0.0))
                q_w = float(pose_data.get("q_w", 1.0))
                # G1 reports a full attitude quaternion. Ignoring q_x/q_y
                # produces a visibly wrong heading while the body is tilted.
                yaw = math.atan2(
                    2 * (q_w * q_z + q_x * q_y),
                    1 - 2 * (q_y * q_y + q_z * q_z),
                )
                with self._lock:
                    self._current_pose = {
                        "x": pose_data["x"],
                        "y": pose_data["y"],
                        "yaw": round(yaw, 3),
                    }
                    self._pose_ts = time.monotonic()
                    if msg_type == "pos_info":
                        self._map_status = "localized"
                    elif msg_type == "mapping_info":
                        self._map_status = "mapping"
                    map_status = self._map_status
                self._sync_db_state(map_status=map_status)

        elif msg_type == "ctrl_info":
            ctrl_data = data.get("data", {})
            obs = ctrl_data.get("obsInfo", {})
            with self._lock:
                if obs.get("state") and obs.get("time", 0) > 10:
                    self._nav_error = "blocked by obstacle for >10s"
                    self._nav_arrived.set()
                elif ctrl_data.get("is_arrived"):
                    self._nav_arrived.set()

    def _get_pose(self) -> dict | None:
        with self._lock:
            return dict(self._current_pose) if self._current_pose else None

    def _get_fresh_pose(self, max_age: float = POSE_FRESH_S) -> dict | None:
        """The current pose, or None if `pos_info` has gone quiet for `max_age`."""
        with self._lock:
            if not self._current_pose:
                return None
            if time.monotonic() - self._pose_ts > max_age:
                return None
            return dict(self._current_pose)

    def _arrived_at(self, target_pose: dict | None) -> float | None:
        """Distance to `target_pose` if a fresh pose says we are inside the arrival
        radius, else None. The one place the arrival rule is spelled out."""
        if not target_pose:
            return None
        pose = self._get_fresh_pose()
        if not pose:
            return None
        dist = math.hypot(pose["x"] - target_pose["x"], pose["y"] - target_pose["y"])
        return dist if dist < NAV_ARRIVAL_RADIUS_M else None

    def _wait_for_localization(self, timeout: float = 10.0) -> bool:
        """Wait until SLAM reports localization (pos_info via rt/slam_info)."""
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            if self._map_status == "localized":
                return True
            time.sleep(0.2)
        return self._map_status == "localized"

    def _sync_db_state(self, active_map: str | None = None, map_status: str | None = None):
        """Best-effort shared state for the read-only map card; never affects control flow."""
        try:
            if active_map is not None:
                self._db.set_state("active_map", active_map)
            if map_status is not None and map_status != self._last_db_map_status:
                self._db.set_state("map_status", map_status)
                self._last_db_map_status = map_status
        except Exception as e:
            print(f"[ControlledSpatial] failed to update map view state: {e}", flush=True)

    # ── ACP completion thread ────────────────────────────────────────────────

    def _navigate(self, x, y, yaw, args, tag_name=""):
        from uuid import uuid4
        speed = max(0.2, min(0.8, float(args.get("speed", 0.5))))
        stall_timeout = float(args.get("stall_timeout", 90))
        target = {"x": x, "y": y}
        action_id = f"g1_nav_{uuid4().hex[:8]}"
        watch = _NavWatch(action_id, tag_name or f"pose({x},{y})", stall_timeout, target)

        def accept_target():
            with self._lock:
                previous = self._nav_action_id
                self._nav_error = self._nav_dispatch_error = None
                self._nav_arrived.clear()
                self._nav_target_pose = target
                self._nav_action_id = action_id
                self._nav_watch = watch
                return previous

        # Force stop-on-obstacle mode. A rejected handoff leaves the prior
        # target, arrival event and completion owner intact.
        if self._smart_motion:
            with self._nav_submit_lock:
                result = self._smart_motion.navigate_to(x, y, yaw, tag_name, speed=speed, mode=1,
                                                        action_id=action_id)
                if result.get("status") != "navigating":
                    return result
                previous = accept_target()
        else:
            q_z, q_w = math.sin(yaw / 2), math.cos(yaw / 2)
            with self._nav_submit_lock:
                with self._lock:
                    if self._nav_dispatch_error:
                        return unconfirmed_navigation(self._nav_dispatch_error)
                    # A pose/arrival callback during the RPC cannot decide
                    # which target owns that observation.
                    self._nav_dispatch_error = "NavigateTo pending"
                error = resp = None
                try:
                    code, resp = self._client.NavigateTo(x, y, 0, 0, 0, q_z, q_w, speed=speed, mode=1)
                    if type(code) is not int or code != 0:
                        error = _rpc_error("NavigateTo", code, resp)["error"]
                except Exception as exc:
                    error = f"NavigateTo failed: {exc}"
                if error:
                    with self._lock:
                        self._nav_dispatch_error = error
                    return {**unconfirmed_navigation(error), "response": resp}
                previous = accept_target()
            pose = {**target, "yaw": yaw}
            result = {"status": "navigating", "target_pose": pose}
            if tag_name:
                result = {"status": "navigating", "target": tag_name, "pose": pose}

        try:
            if previous:
                _acp_notify(previous, "cancelled", {"reason": "superseded by new navigate"})
        finally:
            # A fast arrival must not overtake the prior cancellation. The
            # waiter rechecks watch identity if interrupted during notification.
            self._start_watch(watch)
        return {**result, "action_id": action_id}

    def _start_watch(self, watch):
        def wait():
            self._acp_wait_nav(watch.action_id, watch.target, watch.stall_timeout, watch.pose, watch=watch)
        threading.Thread(target=wait, daemon=True).start()

    def navigate_from_peer(self, *target):
        """The legacy spatial card cannot replace a tracked or paused goal."""
        if not self._nav_submit_lock.acquire(blocking=False):
            return {"error": "正在提交导航目标，拒绝并发接管"}
        try:
            with self._lock:
                if self._nav_watch is not None or self._nav_action_id is not None:
                    return {"error": "已有受控导航目标，请先停止原任务或等待结束"}
            return self._smart_motion.navigate_to(*target)
        finally:
            self._nav_submit_lock.release()

    def _control_direct_nav(self, action):
        rpc = "ResumeNav" if action == "resume_nav" else "PauseNav"
        cancelled = None
        with self._nav_submit_lock:
            if self._nav_dispatch_error and action != "stop_nav":
                return unconfirmed_navigation(self._nav_dispatch_error)
            if action == "resume_nav":
                with self._lock:
                    watch = self._nav_watch
                    if (watch is None or watch.action_id != self._nav_action_id
                            or self._nav_error or self._nav_arrived.is_set()):
                        return {"error": "ResumeNav requires an active navigation target",
                                "code": "NO_ACTIVE_NAVIGATION", "dispatched": False}
            try:
                code, resp = getattr(self._client, rpc)()
                if type(code) is not int or code != 0:
                    return _rpc_error(rpc, code, resp)
            except Exception as exc:
                return {"error": f"{rpc} failed: {exc}"}
            # The outer IPC caller may have lost our successful NavigateTo
            # reply. Retire the known action even in that case.
            if action == "stop_nav":
                with self._lock:
                    cancelled = self._nav_action_id
                    self._nav_watch = self._nav_action_id = self._nav_target_pose = None
                    self._nav_dispatch_error = None
                    self._nav_arrived.clear()
                    self._nav_error = "Navigation stopped"
        if cancelled:
            _acp_notify(cancelled, "cancelled", {"reason": "navigation stopped"})
        return {"status": {"pause_nav": "paused", "resume_nav": "resumed", "stop_nav": "stopped"}[action]}

    def control_smart_nav(self, action):
        if action not in ("resume_nav", "stop_nav"):
            return {"error": "Unknown navigation control"}
        with self._lock:
            watch = self._nav_watch
        result = self._smart_motion.resume_nav() if action == "resume_nav" else self._smart_motion.stop_nav()
        expected = "resumed" if action == "resume_nav" else "stopped"
        if result.get("error") or result.get("status") != expected:
            return result
        with self._lock:
            if watch is None or self._nav_watch is not watch or self._nav_action_id != watch.action_id:
                return result
            if result.get("status") == "resumed":
                # The prior pause reply can arrive after resume. Retain the
                # action ID but let only the new waiter report completion.
                self._nav_watch = resumed = watch._replace(generation=watch.generation + 1)
            else:
                self._nav_watch = self._nav_action_id = None
                resumed = None
        if resumed is not None:
            self._start_watch(resumed)
        else:
            _acp_notify(watch.action_id, "cancelled", {"reason": "navigation stopped"})
        return result

    def _acp_wait_nav(self, action_id: str, target: str, stall_timeout: float = 90,
                      target_pose: dict | None = None, watch=None):
        """Wait for navigation to complete, then fire ACP callback.

        `target_pose` ({x, y}) is what the fallback path below measures arrival
        against. It is not optional in practice — without it that path has no
        arrival signal at all, because `is_arrived` never comes.
        """
        with self._lock:
            if self._nav_dispatch_error or (watch is not None and self._nav_watch is not watch):
                return
            self._nav_action_id = action_id
        t0 = time.time()

        # Primary: delegate to SmartMotion subprocess which has reliable
        # pose-based arrival detection (dist < 0.3m from target).
        # The main process DDS callback for ctrl_info.is_arrived is unreliable
        # (SLAM service never publishes ctrl_info in practice).
        if self._smart_motion:
            result = self._smart_motion.wait_nav_done(
                stall_timeout=stall_timeout, action_id=action_id,
                wait_generation=watch.generation if watch is not None else 0)
            elapsed = round(time.time() - t0, 1)
            status = result.get("status", "error")
            with self._lock:
                if self._nav_action_id != action_id or self._nav_watch is not watch:
                    return
                if status in ("paused", "wait_superseded", "nav_unconfirmed"):
                    # A lost handoff reply also keeps the old watch until stop_nav.
                    # An old wait can return before the resume caller installs
                    # its successor. Only the latter may complete this action.
                    # Core's /api/acp/complete always releases the barrier.
                    # The worker reports progress via nav_paused and stop_move.
                    return
                self._nav_watch = self._nav_action_id = None
            if status in ("stopped", "replaced"):
                _acp_notify(action_id, "cancelled", {"target": target, "elapsed": elapsed})
            elif status == "arrived":
                _acp_notify(action_id, "completed", {
                    "target": target, "pose": result.get("pose"), "elapsed": elapsed,
                })
            else:
                # Validate: if status is unexpected (e.g. "navigating" from queue race),
                # treat as error with full result for debugging
                error_msg = result.get("error", status)
                if status not in ("error", "timeout"):
                    print(f'[ControlledSpatial] _acp_wait_nav unexpected status: {result}')
                _acp_notify(action_id, "error", {
                    "target": target,
                    "error": error_msg,
                    "elapsed": elapsed,
                })
            return

        # Fallback: no SmartMotion — this is the path the isolated subprocess takes,
        # since _controlled_spatial_process constructs the plugin with
        # smart_motion=None. Arrival here is decided by the pose stream, exactly as
        # SmartMotion decides it; `is_arrived` below is kept only for the day the
        # SLAM service starts publishing ctrl_info.
        last_pose = self._get_pose()
        last_move_time = time.time()

        def retire():
            # Called under _nav_submit_lock, so a target cannot retire
            # between the resume ownership check and the RPC.
            with self._lock:
                if (self._nav_dispatch_error or self._nav_action_id != action_id
                        or (watch is not None and self._nav_watch is not watch)):
                    return False, None
                # Both ACP and wait_navigation_done must see the same error
                # until another navigation request is actually accepted.
                self._nav_watch = self._nav_action_id = None
                return True, self._nav_error

        while True:
            with self._lock:
                if self._nav_action_id != action_id:
                    return

            if self._nav_arrived.wait(timeout=1.0):
                elapsed = round(time.time() - t0, 1)
                with self._nav_submit_lock:
                    owned, error = retire()
                if not owned:
                    return
                if error:
                    _acp_notify(action_id, "error", {
                        "target": target, "error": error, "elapsed": elapsed,
                    })
                else:
                    pose = self._get_pose()
                    _acp_notify(action_id, "completed", {
                        "target": target, "pose": pose, "elapsed": elapsed,
                        "via": "ctrl_info",
                    })
                return

            # Primary arrival signal on this path: close enough, on a fresh fix.
            dist = self._arrived_at(target_pose)
            if dist is not None:
                elapsed = round(time.time() - t0, 1)
                with self._nav_submit_lock:
                    owned, error = retire()
                if not owned:
                    return
                if error:
                    _acp_notify(action_id, "error", {
                        "target": target, "error": error, "elapsed": elapsed,
                    })
                    return
                pose = self._get_pose()
                print(f"[ControlledSpatial] nav arrived via pose after {elapsed}s, "
                      f"dist={dist:.3f}m, pose={pose}", flush=True)
                _acp_notify(action_id, "completed", {
                    "target": target, "pose": pose, "elapsed": elapsed,
                    "distance": round(dist, 3), "via": "pose",
                })
                return

            current_pose = self._get_pose()
            if current_pose and last_pose:
                dx = current_pose["x"] - last_pose["x"]
                dy = current_pose["y"] - last_pose["y"]
                moved = math.sqrt(dx * dx + dy * dy)
                if moved > 0.05:
                    last_pose = current_pose
                    last_move_time = time.time()
            elif current_pose:
                last_pose = current_pose
                last_move_time = time.time()

            if time.time() - last_move_time > stall_timeout:
                reason = f"stall_timeout ({stall_timeout}s)"
                with self._nav_submit_lock:
                    if not retire()[0]:
                        return
                    if self._client:
                        try:
                            code, resp = self._client.PauseNav()
                            if type(code) is not int or code != 0:
                                reason += "; " + _rpc_error("PauseNav", code, resp)["error"]
                        except Exception as exc:
                            reason += f"; PauseNav failed ({type(exc).__name__})"
                _acp_notify(action_id, "error", {
                    "target": target,
                    "error": reason,
                    "elapsed": round(time.time() - t0, 1),
                })
                return

            if time.time() - t0 > 180:
                with self._nav_submit_lock:
                    if not retire()[0]:
                        return
                _acp_notify(action_id, "error", {
                    "target": target, "error": "timeout_180s",
                    "elapsed": 180,
                })
                return

    # ── Dispatch ─────────────────────────────────────────────────────────────

    def dispatch(self, action: str, args: dict) -> dict | None:
        if action == "start":
            return {"state": "ready"}
        if action == "stop":
            return {"state": "idle"}
        if action == "info":
            return {"state": "running"}

        elif action == "start_mapping":
            map_name = args.get("map_name", "")
            if not map_name:
                return {"error": "map_name is required"}
            if self._smart_motion:
                result = self._smart_motion.start_mapping()
                code = result.get("code", -1)
                resp = result.get("response")
            else:
                code, resp = self._client.StartMapping()
            if code == 0:
                pcd_path = f"{self._pcd_dir}/controlled_{map_name}.pcd"
                self._active_map = map_name
                self._is_mapping = True
                self._db.add_map(map_name, pcd_path)
                self._sync_db_state(active_map=map_name, map_status="mapping")
                return {"status": "mapping", "map_name": map_name}
            return _rpc_error("StartMapping", code, resp)

        elif action == "stop_mapping":
            if not self._active_map:
                return {"error": "No active mapping session"}
            pcd_path = f"{self._pcd_dir}/controlled_{self._active_map}.pcd"
            map_name = self._active_map

            if self._smart_motion:
                result = self._smart_motion.stop_mapping(pcd_path)
                code = result.get("code", -1)
                resp = result.get("response")
            else:
                code, resp = self._client.StopMapping(pcd_path)
            if code == 0:
                self._is_mapping = False
                self._active_map = None
                self._sync_db_state(active_map=map_name, map_status="idle")
                return {"status": "stopped", "map_name": map_name, "pcd_path": pcd_path}

            return _rpc_error("StopMapping", code, resp)

        elif action == "tag_place":
            name = args.get("name", "")
            if not name:
                return {"error": "name is required"}
            pose = self._get_pose()
            if not pose:
                return {"error": "No current pose available (SLAM not running?)"}
            active_map = self._active_map
            if not active_map:
                return {"error": "No active map. Start mapping or load a map first."}
            desc = args.get("description", "")
            self._db.add_poi(name, pose["x"], pose["y"], pose["yaw"], active_map, desc)
            return {"status": "tagged", "name": name, "pose": pose, "map": active_map}

        elif action == "untag_place":
            name = args.get("name", "")
            if not name:
                return {"error": "name is required"}
            active_map = self._active_map
            if not active_map:
                return {"error": "No active map"}
            if self._db.delete_poi(name, active_map):
                return {"status": "deleted", "name": name}
            return {"error": f"Tag '{name}' not found in map '{active_map}'"}

        elif action == "list_tags":
            active_map = self._active_map
            if not active_map:
                return {"error": "No active map. Start mapping or load a map first."}
            pois = self._db.list_pois(active_map)
            pose = self._get_pose()
            result = []
            for poi in pois:
                entry = {"name": poi["name"], "description": poi["description"],
                         "x": poi["x"], "y": poi["y"], "yaw": poi["yaw"]}
                if pose:
                    dx = poi["x"] - pose["x"]
                    dy = poi["y"] - pose["y"]
                    dist = math.sqrt(dx * dx + dy * dy)
                    cos_yaw = math.cos(-pose["yaw"])
                    sin_yaw = math.sin(-pose["yaw"])
                    rx = dx * cos_yaw - dy * sin_yaw
                    ry = dx * sin_yaw + dy * cos_yaw
                    entry["distance"] = round(dist, 2)
                    entry["bearing"] = _bearing_label(rx, ry)
                result.append(entry)
            return {"tags": result, "map": active_map}

        elif action == "list_maps":
            maps = self._db.list_maps()
            return {"maps": maps}

        elif action == "delete_map":
            map_name = args.get("map_name", "")
            if not map_name:
                return {"error": "map_name is required"}
            if self._active_map == map_name:
                return {"error": f"Cannot delete active map '{map_name}'. Stop mapping or unload first."}
            if self._db.delete_map(map_name):
                try:
                    if self._db.get_state("active_map") == map_name:
                        self._db.set_state("active_map", None)
                except Exception:
                    pass
                return {"status": "deleted", "map_name": map_name}
            return {"error": f"Map '{map_name}' not found"}

        elif action == "load_map":
            map_name = args.get("map_name", "")
            if not map_name:
                return {"error": "map_name is required"}
            if self._is_mapping:
                return {"error": "Cannot load map while mapping is active. Stop mapping first."}
            map_info = self._db.get_map(map_name)
            if not map_info:
                return {"error": f"Map '{map_name}' not found"}
            pcd_path = map_info["pcd_path"]
            # InitPose with origin (robot at map start point)
            if self._smart_motion:
                result = self._smart_motion.init_pose(0, 0, 0, 0, 0, 0, 1.0, pcd_path)
                code = result.get("code", -1)
                resp = result.get("response")
            else:
                code, resp = self._client.InitPose(0, 0, 0, 0, 0, 0, 1.0, pcd_path)
            if code == 0:
                self._active_map = map_name
                self._sync_db_state(active_map=map_name, map_status="localizing")
                # Wait for SLAM localization to converge before returning success.
                # InitPose returning 0 only means the RPC was accepted; the SLAM
                # service still needs a few seconds to match the current laser scan
                # against the loaded PCD. If we return immediately, the caller
                # may issue NavigateTo before localization is stable, which is a
                # common cause of 3401 server errors.
                self._map_status = "localizing"
                if not self._wait_for_localization(timeout=10.0):
                    return {"status": "loaded", "map_name": map_name,
                            "pcd_path": pcd_path,
                            "warning": "Map loaded but localization not yet confirmed. Wait a few seconds before navigating."}
                self._sync_db_state(active_map=map_name, map_status="localized")
                return {"status": "loaded", "map_name": map_name, "pcd_path": pcd_path}
            return _rpc_error("InitPose (load map)", code, resp)

        elif action == "navigate_to_tag":
            tag_name = args.get("tag_name", "")
            if not tag_name:
                return {"error": "tag_name is required"}
            active_map = self._active_map
            if not active_map:
                return {"error": "No active map. Load a map first."}
            poi = self._db.find_poi(tag_name, active_map)
            if not poi:
                available = [p["name"] for p in self._db.list_pois(active_map)]
                return {"error": f"Tag '{tag_name}' not found", "available": available}
            return self._navigate(poi["x"], poi["y"], poi.get("yaw", 0), args, tag_name)

        elif action == "navigate_to_pose":
            return self._navigate(float(args.get("x", 0)), float(args.get("y", 0)),
                                  float(args.get("yaw", 0)), args)

        elif action == "wait_navigation_done":
            stall_timeout = float(args.get("stall_timeout", 60))

            # Delegate to smart_motion subprocess which has its own rt/slam_info
            # subscription and can reliably detect nav arrival via DDS callback
            # and pose-based distance check.
            if self._smart_motion:
                return self._smart_motion.wait_nav_done(stall_timeout=stall_timeout)

            # Fallback: decide arrival from the pose stream, the same way
            # _acp_wait_nav does — `is_arrived` below never fires on this robot.
            with self._lock:
                if self._nav_dispatch_error:
                    return unconfirmed_navigation(self._nav_dispatch_error)
            poll_interval = 1.0
            last_pose = self._get_pose()
            stall_start = time.time()
            with self._lock:
                target_pose = self._nav_target_pose

            def progress():
                # A new request gets a distinct target even for identical x/y.
                with self._lock:
                    if self._nav_dispatch_error:
                        return unconfirmed_navigation(self._nav_dispatch_error)
                    if self._nav_target_pose is not target_pose:
                        return {"status": "error", "error": "superseded by new navigate"}
                    if self._nav_error:
                        return {"status": "error", "error": self._nav_error}
                    arrived = self._nav_arrived.is_set()
                if arrived:
                    return {"status": "arrived", "pose": self._get_pose(), "via": "ctrl_info"}
                return None

            while True:
                result = progress()
                if result:
                    return result
                dist = self._arrived_at(target_pose)
                if dist is not None:
                    return progress() or {"status": "arrived", "pose": self._get_pose(),
                                          "distance": round(dist, 3), "via": "pose"}

                time.sleep(poll_interval)
                current_pose = self._get_pose()

                if current_pose and last_pose:
                    dx = current_pose["x"] - last_pose["x"]
                    dy = current_pose["y"] - last_pose["y"]
                    moved = math.sqrt(dx * dx + dy * dy)
                    if moved > 0.05:
                        stall_start = time.time()
                        last_pose = current_pose

                if time.time() - stall_start > stall_timeout:
                    with self._nav_submit_lock:
                        result = progress()
                        if result:
                            return result
                        code, resp = self._client.PauseNav()
                    if type(code) is not int or code != 0:
                        return {"status": "timeout", **_rpc_error("PauseNav", code, resp)}
                    return {"status": "timeout", "error": f"No movement for {stall_timeout}s, pause confirmed"}

        elif action in ("pause_nav", "resume_nav", "stop_nav"):
            if not self._smart_motion:
                return self._control_direct_nav(action)
            if action == "pause_nav":
                return self._smart_motion.pause_nav()
            return self.control_smart_nav(action)

        return None


# ── Isolated Process Mode ─────────────────────────────────────────────────────

def _controlled_spatial_process(plugin_config: dict, namespace: str, command_queue, result_queue):
    """Subprocess entry: runs ControlledSpatialPlugin with its own DDS + GIL."""
    # Spawned child: fresh interpreter, does not inherit the parent's sys.stdout.
    try:
        from common import logsafe
        logsafe.install(check_fd=False)
    except ImportError:
        pass

    import os as _os
    _os.setsid()

    try:
        from unitree_sdk2py.core.channel import ChannelFactoryInitialize
        network_iface = plugin_config.get("network_iface", "eth0")
        ChannelFactoryInitialize(0, network_iface)

        # NOTE: a fd-1 -> /dev/null shuffle used to live here. Removed: it made this
        # subprocess a second unsynchronised writer on the parent's log pipe, which
        # is how torn records were produced. SDK prints are gated at source now.

        child_config = dict(plugin_config)
        child_config["isolated_process"] = False
        # smart_motion=None is not a placeholder to be filled in later: SmartMotionProxy
        # owns queues, threads and a live process, none of which survive a spawn. The
        # child therefore always takes the plugin's *fallback* paths — its own
        # _SlamRpcProxy for RPC, and its own pose watch for arrival. That is why
        # _acp_wait_nav's fallback has to detect arrival on its own; when it did not,
        # every navigation on an isolated card ran to stall_timeout and was reported
        # as an error, because `is_arrived` never arrives.
        plugin = ControlledSpatialPlugin(child_config, namespace, None, slam_client=None, smart_motion=None)
        plugin.start()
        tool_def = plugin.get_tools()
        result_queue.put({"ready": True, "tools": tool_def})
    except Exception as e:
        result_queue.put({"ready": False, "error": str(e)})
        return

    print(f"[ControlledSpatial:subprocess] ready, pid={_os.getpid()}", flush=True)

    while True:
        try:
            cmd = command_queue.get()
        except Exception:
            break
        if cmd is None:
            break
        request_id = cmd.get("id")
        action = cmd.get("action", "")
        args = cmd.get("args", {})
        try:
            result = plugin.dispatch(action, args)
            result_queue.put({"id": request_id, "result": result})
        except Exception as e:
            failure = {"error": str(e)}
            if action in ("navigate_to_pose", "navigate_to_tag", "resume_nav"):
                failure["status"] = "nav_unconfirmed"
            result_queue.put({"id": request_id, "result": failure})

    plugin.stop()


class ControlledSpatialIsolatedProxy:
    """Main-process proxy: forwards dispatch calls to isolated subprocess via Queue."""

    PREFIX = "controlled_spatial"

    def __init__(self, plugin_config: dict, namespace: str, executor, slam_client=None, smart_motion=None):
        import multiprocessing as _mp
        import queue as _q

        self._ipc_lock = threading.Lock()
        self._nav_blocked = threading.Event()
        self._request_id = 0
        self._startup_error = None
        self._tools = None

        ctx = _mp.get_context("spawn")
        self._command_queue = ctx.Queue()
        self._result_queue = ctx.Queue()
        child_config = dict(plugin_config)
        child_config["isolated_process"] = False
        self._proc = ctx.Process(
            target=_controlled_spatial_process,
            args=(child_config, namespace, self._command_queue, self._result_queue),
            daemon=False,
            name="controlled_spatial",
        )
        self._proc.start()
        import atexit
        atexit.register(self.stop)
        try:
            result = self._result_queue.get(timeout=30.0)
        except _q.Empty:
            self._startup_error = "controlled_spatial subprocess startup timed out"
            print(f"[ControlledSpatial:proxy] {self._startup_error}", flush=True)
            return
        if not result.get("ready"):
            self._startup_error = result.get("error", "subprocess failed to start")
            print(f"[ControlledSpatial:proxy] {self._startup_error}", flush=True)
            return
        self._tools = result.get("tools", [])
        print(f"[ControlledSpatial:proxy] subprocess ready, pid={self._proc.pid}", flush=True)

    def get_tools(self) -> list:
        if self._tools:
            return self._tools
        # Fallback: return minimal tool def
        return [{"name": "controlled_spatial", "type": "actuator",
                 "description": "Controlled spatial navigation (degraded — subprocess not running)",
                 "inputSchema": {"type": "object", "properties": {"action": {"type": "string"}}, "required": ["action"]}}]

    def get_tool(self) -> dict:
        return self.get_tools()[0]

    def start(self) -> None:
        pass

    def stop(self) -> None:
        if self._proc and self._proc.is_alive():
            self._command_queue.put(None)
            self._proc.join(timeout=5)
            if self._proc.is_alive():
                self._proc.terminate()

    @property
    def navigation_blocked(self):
        return self._nav_blocked.is_set()

    def dispatch(self, action: str, args: dict) -> dict | None:
        pausing = action == "pause_nav"
        if not self._proc or not self._proc.is_alive():
            error = self._startup_error or "controlled_spatial subprocess is not running"
            if pausing:
                self._nav_blocked.set()
                return self._unconfirmed({"error": error})
            return {"error": error}
        import queue as _q
        with self._ipc_lock:
            motion = action in ("navigate_to_pose", "navigate_to_tag", "resume_nav")
            # A pause waiting behind the in-flight request must not
            # acknowledge an unknown target or clear its stop requirement.
            if (motion or pausing) and self.navigation_blocked:
                return self._unconfirmed()
            self._request_id += 1
            request_id = self._request_id
            if motion or pausing:
                # The child may have sent a command even if its reply never arrives.
                self._nav_blocked.set()
            try:
                self._command_queue.put({"id": request_id, "action": action, "args": dict(args)})
                deadline = time.monotonic() + 120.
                while True:
                    remaining = deadline - time.monotonic()
                    if remaining <= 0:
                        raise _q.Empty
                    result = self._result_queue.get(timeout=remaining)
                    if (isinstance(result, dict) and type(result.get("id")) is int
                            and result["id"] == request_id):
                        break
            except (_q.Empty, EOFError, OSError, ValueError) as exc:
                error = {"error": f"controlled_spatial {action}: no IPC confirmation ({type(exc).__name__})"}
                if motion or pausing:
                    return self._unconfirmed(error)
                return error

            reply = result.get("result")
            if isinstance(reply, dict) and reply.get("status") == "nav_unconfirmed":
                self._nav_blocked.set()
                return self._unconfirmed(reply)
            if pausing:
                # A missing or contradictory pause acknowledgement cannot
                # establish whether the previously accepted goal is moving.
                if not isinstance(reply, dict):
                    return self._unconfirmed()
                if (reply.get("status") != "paused" or "error" in reply
                        or reply.get("dispatched") is False
                        or ("ret" in reply and (type(reply["ret"]) is not int or reply["ret"] != 0))):
                    return self._unconfirmed(reply)
                self._nav_blocked.clear()
            elif motion:
                if not isinstance(reply, dict):
                    return self._unconfirmed()
                # A resume refusal is safe only when the child explicitly
                # rejected it before the SDK call. A lost reply stays latched.
                expected = "resumed" if action == "resume_nav" else "navigating"
                accepted = (reply.get("status") == expected and "error" not in reply
                            and (expected == "resumed" or bool(reply.get("action_id"))))
                local_resume_refusal = (reply.get("code") == "NO_ACTIVE_NAVIGATION"
                                        and reply.get("dispatched") is False)
                refused = ("status" not in reply and reply.get("error")
                           and (expected == "navigating" or local_resume_refusal))
                if not accepted and not refused:
                    return self._unconfirmed(reply)
                self._nav_blocked.clear()
            elif (action == "stop_nav" and isinstance(reply, dict)
                  and reply.get("status") == "stopped" and "error" not in reply):
                self._nav_blocked.clear()
            return reply

    @staticmethod
    def _unconfirmed(reply=None):
        reply = reply or {}
        error = str(reply.get("error") or "导航回执未确认")
        if "stop_nav" not in error:
            error += "，请先用 controlled_spatial.stop_nav 确认停止"
        return {**reply, "status": "nav_unconfirmed", "terminal": False, "base_available": False,
                "error": error}
