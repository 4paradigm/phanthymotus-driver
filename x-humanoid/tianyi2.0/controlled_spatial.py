"""
controlled_spatial — 天轶2.0 人工控制建图与导航插件。

通过 Slamtec HTTP REST API 实现与 G1 controlled_spatial.py 相同的功能：
1. start_mapping(map_name) → 开始建图，用遥控器控制机器人行走
2. tag_place(name) → 记录当前位置/朝向，关联语义 tag
3. list_tags → 列出当前地图所有 tag
4. stop_mapping → 停止建图并保存
5. list_maps → 列出所有已保存地图
6. delete_map(map_name) → 删除地图及关联数据
7. load_map(map_name) → 载入地图
8. navigate_to_tag(tag_name) → 导航到指定 tag

Artifact 功能（地图语义元素）：
9. list_walls / add_wall / remove_wall / clear_walls — 虚拟墙管理
10. list_tracks / add_track / remove_track / clear_tracks — 虚拟轨道管理
11. list_areas / add_area / edit_area / remove_area / clear_areas — 矩形区域管理
12. list_artifact_pois / add_artifact_poi / remove_artifact_poi / clear_artifact_pois — 地图POI管理

差异：G1 使用 DDS RPC (unitree_sdk2py.SlamClient)，tianyi2.0 使用 HTTP REST API。
"""

import json
import math
import os
import threading
import time
import sqlite3
import uuid
from typing import Optional

from common.stcm import decode_stcm


# ── Helpers ──────────────────────────────────────────────────────────────────

_MIN_LOCALIZATION_QUALITY = 30
_RELOCALIZE_TIMEOUT_S = 10.0
_ACTION_RESULTS = {0: "succeeded", -1: "failed", -2: "aborted"}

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
                key TEXT PRIMARY KEY, value TEXT,
                updated_at REAL DEFAULT (strftime('%s','now'))
            );
        """)
        self._conn.commit()

    def add_map(self, name: str, pcd_path: str):
        # Only update the map path, do NOT delete POIs — they are tagged during mapping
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
        map_info = self.get_map(name)
        if not map_info:
            return False
        pcd_path = map_info["pcd_path"]
        try:
            os.remove(pcd_path)
        except OSError:
            pass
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
        # Prefer an exact tag name so P1 cannot resolve to P10.
        row = self._conn.execute(
            "SELECT name, description, x, y, yaw FROM poi WHERE map_name = ? AND name = ?",
            (map_name, query)
        ).fetchone()
        if not row:
            row = self._conn.execute(
                "SELECT name, description, x, y, yaw FROM poi WHERE map_name = ? AND name LIKE ?",
                (map_name, f"%{query}%")
            ).fetchone()
        return dict(row) if row else None


# ── Plugin ───────────────────────────────────────────────────────────────────

class ControlledSpatialPlugin:
    """Controlled mapping & navigation via Slamtec HTTP REST API."""

    def __init__(self, plugin_config: dict, namespace: str, ros2, slamtec_client):
        self._slamtec = slamtec_client
        self._ros2 = ros2
        # Resolve paths relative to this script's directory (works in Docker /work/ and local dev)
        _script_dir = os.path.dirname(os.path.abspath(__file__))
        self._pcd_dir = os.path.join(_script_dir, "maps")
        db_path = os.path.join(_script_dir, "maps", "controlled_spatial.db")
        # Allow config overrides for explicit paths
        if plugin_config.get("native_slam_pcd_dir"):
            pcd_cfg = plugin_config["native_slam_pcd_dir"]
            self._pcd_dir = pcd_cfg if os.path.isabs(pcd_cfg) else os.path.join(_script_dir, pcd_cfg)
        if plugin_config.get("native_slam_db_path"):
            db_cfg = plugin_config["native_slam_db_path"]
            db_path = db_cfg if os.path.isabs(db_cfg) else os.path.join(_script_dir, db_cfg)
        os.makedirs(self._pcd_dir, exist_ok=True)
        self._db = _ControlledSpatialDB(db_path)

        # Password for protected operations
        self._password: str = str(plugin_config.get("password", "123456"))

        # Actions that require password verification
        self._protected_actions = {
            "start_mapping", "untag_place", "delete_map",
            "add_wall", "remove_wall", "clear_walls",
            "add_track", "remove_track", "clear_tracks",
            "add_area", "edit_area", "remove_area", "clear_areas",
            "add_artifact_poi", "remove_artifact_poi", "clear_artifact_pois",
        }

        # State
        self._active_map: str | None = None
        self._is_mapping: bool = False
        self._current_pose: dict | None = None
        self._map_status: str = "idle"  # idle | mapping | localized | localizing
        self._map_epoch = 0  # bumped on every _set_active_map; startup restore yields to it
        self._nav_arrived = threading.Event()
        self._nav_error: str | None = None
        self._nav_active: bool = False  # True when navigation is in progress
        self._nav_action_id: str | None = None  # Action ID returned by move_to
        self._nav_start_time: float = 0  # monotonic time when navigation was initiated
        self._nav_lost_count: int = 0  # consecutive polls where action was missing on chassis
        self._nav_stall_timeout: float = 60.0  # seconds without movement → stall
        self._nav_last_move_time: float = 0  # last time pose changed during nav
        self._nav_last_pose: dict | None = None  # last pose for stall detection
        self._lock = threading.Lock()
        self._poll_thread: Optional[threading.Thread] = None

        # Start polling thread for pose, nav status, map status
        self._poll_running = False

    def _acp_callback(self, action_id: str, status: str, result: dict):
        """POST 动作完成通知到 Agent Core。"""
        try:
            import urllib.request as _urllib
            import ssl as _ssl
            agent_core_url = os.environ.get("AGENT_CORE_URL", "https://localhost:15678")
            ctx = _ssl.create_default_context()
            ctx.check_hostname = False
            ctx.verify_mode = _ssl.CERT_NONE
            payload = json.dumps({
                "action_id": action_id,
                "status": status,
                "result": result,
                "tool": "controlled_spatial",
                "ts": time.time(),
            }).encode()
            req = _urllib.Request(
                f"{agent_core_url}/api/acp/complete",
                data=payload,
                headers={"Content-Type": "application/json"},
                method="POST",
            )
            _urllib.urlopen(req, timeout=3, context=ctx)
            print(f"[ControlledSpatial] ACP {status}: {action_id} | {json.dumps(result, ensure_ascii=False)[:120]}")
        except Exception as e:
            print(f"[ControlledSpatial] ACP callback failed: {e}")

    def get_tools(self) -> list:
        return [self._tool_def()]

    def _tool_def(self) -> dict:
        return {
            "name": "controlled_spatial",
            "type": "actuator",
            "multiInstance": False,
            "description": (
                "⚠ 受保护操作需要密码：执行以下操作前，必须先向操作者索取密码并通过 password 参数传入——"
                "start_mapping, untag_place, delete_map, add_wall, remove_wall, clear_walls, "
                "add_track, remove_track, clear_tracks, add_area, edit_area, remove_area, "
                "clear_areas, add_artifact_poi, remove_artifact_poi, clear_artifact_pois。\n\n"
                "Controlled mapping & navigation via Slamtec底盘 HTTP REST API — "
                "start/stop mapping, tag places, list/delete maps, load map, navigate between tags, "
                "manage virtual walls/tracks/areas (artifacts)."
            ),
            "configSchema": {
                "type": "object",
                "properties": {
                    "password": {
                        "type": "string",
                        "description": "受保护操作（建图、删除、增删虚拟墙/轨道/区域/POI等）所需的密码，初始密码为 123456",
                        "default": "123456",
                        "format": "password",
                        # 底盘的固定初始密码，不是用户秘密：打包成解决方案时保留，
                        # 清空只会让载入方重新敲一遍同一个默认值。
                        "x-sensitive": False,
                        "scope": "shared",
                    },
                },
            },
            "inputSchema": {
                "type": "object",
                "properties": {
                    "action": {
                        "type": "string",
                        "enum": [
                            "start_mapping", "stop_mapping",
                            "tag_place", "untag_place", "list_tags",
                            "list_maps", "delete_map",
                            "load_map", "unload_map",
                            "navigate_to_tag", "navigate_to_pose",
                            "stop_nav",
                            # Artifact — 虚拟墙
                            "list_walls", "add_wall", "remove_wall", "clear_walls",
                            # Artifact — 虚拟轨道
                            "list_tracks", "add_track", "remove_track", "clear_tracks",
                            # Artifact — 矩形区域
                            "list_areas", "add_area", "edit_area", "remove_area", "clear_areas",
                            # Artifact — 地图POI
                            "list_artifact_pois", "add_artifact_poi", "remove_artifact_poi", "clear_artifact_pois",
                            "get_pose", "get_localization_quality",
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
                    "speed": {"type": "number", "description": "Navigation speed ratio 0.1-1.0 (default 0.5)"},
                    "mode": {"type": "integer", "description": "Navigation mode: 0=free (default), 1=strict-track (stop on obstacle, requires tracks), 2=track-priority (detour on obstacle)"},
                    "fail_retry_count": {"type": "integer", "description": "Path planning retry count on failure (default 3)"},
                    "acceptable_precision": {"type": "number", "description": "Acceptable arrival distance in meters when target is occupied (default 0.18)"},
                    "stall_timeout": {"type": "number", "description": "Seconds without movement before declaring timeout (default 60)"},
                    "strategy": {"type": "string", "description": "Motion strategy: default, depot, inventory, delivery, low_speed"},
                    "ignore_dynamic_obstacles": {"type": "boolean", "description": "Ignore dynamic obstacles during path planning (default true)"},
                    "precise": {"type": "boolean", "description": "Enable precise navigation mode (default false)"},
                    # Artifact params
                    "artifact_id": {"type": "integer", "description": "Artifact element ID (for remove/edit)"},
                    "start_x": {"type": "number", "description": "Line/area start X coordinate (meters)"},
                    "start_y": {"type": "number", "description": "Line/area start Y coordinate (meters)"},
                    "end_x": {"type": "number", "description": "Line/area end X coordinate (meters)"},
                    "end_y": {"type": "number", "description": "Line/area end Y coordinate (meters)"},
                    "half_width": {"type": "number", "description": "Rectangle area half-width (meters)"},
                    "area_usage": {
                        "type": "string",
                        "enum": ["forbidden_area", "elevator_area", "dangerous_area", "coverage_area", "maintenance_area", "sensor_disable_area", "restricted_area"],
                        "description": "Rectangle area usage type",
                    },
                    "metadata": {"type": "object", "description": "Artifact metadata (key-value pairs, values as strings). For rectangle areas, auto-built if omitted — see area-specific params below."},
                    "lines": {
                        "type": "array",
                        "description": "Array of line objects for batch add/modify: [{id, start:{x,y}, end:{x,y}, metadata:{}}]",
                        "items": {"type": "object"},
                    },
                    "poi_id": {"type": "string", "description": "Artifact POI UUID"},
                    "display_name": {"type": "string", "description": "Artifact POI display name (in metadata)"},
                    "poi_type": {"type": "string", "description": "Artifact POI type (in metadata)"},
                    # Area-specific metadata params (used when metadata is not explicitly provided)
                    "escape_distance": {"type": "number", "description": "Forbidden area: escape distance in meters (default 0.4)"},
                    "dangerous_area_type": {"type": "string", "enum": ["0", "1"], "description": "Dangerous area type: 0=slope, 1=narrow corridor"},
                    "max_line_speed": {"type": "number", "description": "Dangerous area: max line speed in m/s"},
                    "elevator_id": {"type": "string", "description": "Elevator area: elevator device serial (UUID)"},
                    "elevator_sill_width": {"type": "number", "description": "Elevator area: sill width in meters (default 0.4)"},
                    "elevator_scheduling_point_dist": {"type": "number", "description": "Elevator area: scheduling point distance from door in meters (default 1)"},
                    "elevator_door_type": {"type": "string", "enum": ["0", "1", "2"], "description": "Elevator area: door direction 0=front, 1=back, 2=both"},
                    "sensor_type": {"type": "string", "description": "Sensor disable area: sensor types e.g. '[0,3]' (0=bump,1=fall,2=ultrasonic,3=depth)"},
                    "restricted_robots_number_limit": {"type": "integer", "description": "Restricted area: max simultaneous robots"},
                    "restricted_scheduling_points": {"type": "string", "description": "Restricted area: scheduling points JSON string"},
                    "password": {"type": "string", "description": "🔒 向操作者索取密码后传入。执行受保护操作（start_mapping, untag_place, delete_map, add_wall, remove_wall, clear_walls, add_track, remove_track, clear_tracks, add_area, edit_area, remove_area, clear_areas, add_artifact_poi, remove_artifact_poi, clear_artifact_pois）时必须提供。"},
                },
                "required": ["action"],
                "x-completion": {
                    "actions": ["navigate_to_tag", "navigate_to_pose"],
                    "timeout": 180
                },
                # Drives the chassis — same channel as the nav / home / chassis_raw
                # tools in device.py.
                "x-resource": "base",
                # Without this, stop_nav is an ordinary barrier-respecting actuator call:
                # it wants the same `base` resource as whatever navigate_to_tag/_pose is
                # already running, so it queues behind — waiting for the very navigation
                # it was called to cancel to finish on its own first. Measured on a live
                # session: 5-7s here, but nothing bounds it below the target action's own
                # duration, which elsewhere in the same session ran to 100+s. `nav.cancel`
                # and `home.cancel` in device.py already carry this same binding — this
                # tool superseded `nav` for actual navigation and never picked it up.
                "x-hooks": {"on_interrupt_motion": {"action": "stop_nav"}},
                "x-action-params": {
                    "start_mapping": {"params": ["map_name", "password"], "description": "🔒 向操作者索取密码后传入 password 字段。Start SLAM mapping with given map name."},
                    "stop_mapping": {"params": [], "description": "Stop mapping and save the map"},
                    "tag_place": {"params": ["name", "description"], "description": "Tag current position with a semantic name"},
                    "untag_place": {"params": ["name", "password"], "description": "🔒 向操作者索取密码后传入 password 字段。Remove a place tag."},
                    "list_tags": {"params": [], "description": "List all tags in current map with relative positions"},
                    "list_maps": {"params": [], "description": "List all saved maps"},
                    "delete_map": {"params": ["map_name", "password"], "description": "🔒 向操作者索取密码后传入 password 字段。Delete a map and its associated data."},
                    "load_map": {"params": ["map_name"], "description": "Load a saved map at the map origin and run in-place relocalization (synchronous, up to ~10 s). If the chassis already holds this map and quality >= 30, map and pose are left unchanged and status is 'already_loaded'; unload_map followed by load_map forces a full reload. Otherwise returns status: 'loaded' (relocalization succeeded and quality >= 30), 'loaded_poor' (quality < 30), or 'localizing' (relocalization did not finish with success), along with quality, pose, and relocalization outcome."},
                    "unload_map": {"params": [], "description": "Unload current map from chassis, clear map and all artifacts. Sets active map to idle."},
                    "navigate_to_tag": {"params": ["tag_name", "speed", "mode", "fail_retry_count", "acceptable_precision", "strategy", "ignore_dynamic_obstacles", "precise"], "description": "Navigate to a tagged place. System waits for arrival and notifies upon completion."},
                    "navigate_to_pose": {"params": ["x", "y", "yaw", "speed", "mode", "fail_retry_count", "acceptable_precision", "strategy", "ignore_dynamic_obstacles", "precise"], "description": "Navigate to coordinates. System waits for arrival and notifies upon completion."},
                    "stop_nav": {"params": [], "description": "Stop and cancel navigation"},
                    # Artifact — 虚拟墙
                    "list_walls": {"params": [], "description": "List all virtual walls on current map"},
                    "add_wall": {"params": ["start_x", "start_y", "end_x", "end_y", "password"], "description": "🔒 向操作者索取密码后传入 password 字段。Add a virtual wall (forbidden line segment on the map)."},
                    "remove_wall": {"params": ["artifact_id", "password"], "description": "🔒 向操作者索取密码后传入 password 字段。Remove a virtual wall by ID."},
                    "clear_walls": {"params": ["password"], "description": "🔒 向操作者索取密码后传入 password 字段。Remove all virtual walls."},
                    # Artifact — 虚拟轨道
                    "list_tracks": {"params": [], "description": "List all virtual tracks on current map"},
                    "add_track": {"params": ["start_x", "start_y", "end_x", "end_y", "password"], "description": "🔒 向操作者索取密码后传入 password 字段。Add a virtual track (path constraint line segment)."},
                    "remove_track": {"params": ["artifact_id", "password"], "description": "🔒 向操作者索取密码后传入 password 字段。Remove a virtual track by ID."},
                    "clear_tracks": {"params": ["password"], "description": "🔒 向操作者索取密码后传入 password 字段。Remove all virtual tracks."},
                    # Artifact — 矩形区域
                    "list_areas": {"params": ["area_usage"], "description": "List rectangle areas of given type (forbidden_area/elevator_area/dangerous_area/coverage_area/maintenance_area/sensor_disable_area/restricted_area)"},
                    "add_area": {"params": ["area_usage", "start_x", "start_y", "end_x", "end_y", "half_width", "metadata", "escape_distance", "dangerous_area_type", "max_line_speed", "elevator_id", "sensor_type", "restricted_robots_number_limit", "password"], "description": "🔒 向操作者索取密码后传入 password 字段。Add a rectangle area. Metadata auto-built from area-specific params if not provided explicitly."},
                    "edit_area": {"params": ["area_usage", "artifact_id", "start_x", "start_y", "end_x", "end_y", "half_width", "metadata", "password"], "description": "🔒 向操作者索取密码后传入 password 字段。Edit a rectangle area by ID."},
                    "remove_area": {"params": ["area_usage", "artifact_id", "password"], "description": "🔒 向操作者索取密码后传入 password 字段。Remove a rectangle area by ID."},
                    "clear_areas": {"params": ["area_usage", "password"], "description": "🔒 向操作者索取密码后传入 password 字段。Remove all rectangle areas of given type."},
                    # Artifact — 地图POI
                    "list_artifact_pois": {"params": [], "description": "List all POIs on current map (Slamtec artifact POIs, separate from local tag_place tags)"},
                    "add_artifact_poi": {"params": ["display_name", "poi_type", "x", "y", "yaw", "password"], "description": "🔒 向操作者索取密码后传入 password 字段。Add a POI to the map. If x/y/yaw omitted, chassis uses current robot pose and records sensor data for loop-closure adjustment (recommended during mapping)."},
                    "remove_artifact_poi": {"params": ["poi_id", "password"], "description": "🔒 向操作者索取密码后传入 password 字段。Remove a POI by UUID."},
                    "clear_artifact_pois": {"params": ["password"], "description": "🔒 向操作者索取密码后传入 password 字段。Remove all POIs from current map."},
                    # Pose & Localization
                    "get_pose": {"params": [], "description": "Get current robot pose (x, y, yaw) from Slamtec chassis"},
                    "get_localization_quality": {"params": [], "description": "Get current localization quality (0-100) from Slamtec chassis"},
                },
            },
        }

    def start(self) -> None:
        if self._poll_running:
            return
        self._poll_running = True
        self._poll_thread = threading.Thread(target=self._poll_loop, daemon=True)
        self._poll_thread.start()
        name = self._db.get_state("active_map")
        info = self._db.get_map(name) if name else None
        epoch = self._map_epoch
        threading.Thread(
            target=self._restore_active_map,
            args=(name, info, epoch),
            daemon=True,
            name="controlled_spatial_restore",
        ).start()
        print("[ControlledSpatial] poll thread started")

    def stop(self) -> None:
        self._poll_running = False

    # ── Polling loop (替代 DDS callback) ─────────────────────────────────────

    def _poll_loop(self):
        """Poll pose, nav status, map status via HTTP at 5Hz. Replaces DDS rt/slam_info subscription."""
        while self._poll_running:
            try:
                # Poll pose
                pose = self._slamtec.get_pose()
                if isinstance(pose, dict) and "x" in pose and "y" in pose:
                    yaw = pose.get("yaw", 0)
                    # Convert quaternion yaw if needed
                    with self._lock:
                        self._current_pose = {
                            "x": pose.get("x", 0),
                            "y": pose.get("y", 0),
                            "yaw": yaw,
                        }
                        if self._is_mapping:
                            self._map_status = "mapping"
                        else:
                            self._map_status = "localized"

                # Poll nav status
                # API ActionState.status: 0=NewBorn, 1=Working, 3=Paused, 4=Done
                # API ActionState.result: 0=Success, -1=Failed, -2=Aborted
                # action_state=-1 means no active action on chassis (not an error)
                nav_status = self._slamtec.get_nav_status()
                if self._nav_active and isinstance(nav_status, dict) and not nav_status.get("error"):
                    action_state = nav_status.get("action_state")
                    result_code = nav_status.get("result")
                    if action_state is not None:
                        action_state = int(action_state)
                    if result_code is not None:
                        result_code = int(result_code)

                    # Debug: log action state when nav is active
                    print(f"[ControlledSpatial] poll: action_state={action_state}, result={result_code}, "
                          f"stage={nav_status.get('stage')}, action_id={nav_status.get('action_id')}, "
                          f"action_name={nav_status.get('action_name')}, lost_count={self._nav_lost_count}")

                    if action_state == 4 and result_code == 0:
                        # Done + Success → arrived
                        self._nav_arrived.set()
                        self._nav_active = False
                        self._nav_lost_count = 0
                        self._map_status = "localized"
                        # ACP: callback Agent Core
                        if self._nav_action_id:
                            elapsed = time.monotonic() - self._nav_start_time
                            self._acp_callback(str(self._nav_action_id), "completed", {
                                "pose": self._current_pose,
                                "elapsed_s": round(elapsed, 1),
                                "action_id_chassis": str(self._nav_action_id),
                            })
                    elif action_state == 4 and result_code in (-1, -2):
                        # Done + Failed/Aborted
                        label = "failed" if result_code == -1 else "aborted"
                        reason = nav_status.get("reason", "")
                        self._nav_error = f"action {label}: result={result_code}" + (f", reason={reason}" if reason else "")
                        self._nav_arrived.set()
                        self._nav_active = False
                        self._nav_lost_count = 0
                        self._map_status = "localized"
                        # ACP: callback Agent Core
                        if self._nav_action_id:
                            elapsed = time.monotonic() - self._nav_start_time
                            self._acp_callback(str(self._nav_action_id), "error", {
                                "error": self._nav_error,
                                "result_code": result_code,
                                "reason": reason,
                                "elapsed_s": round(elapsed, 1),
                                "pose": self._current_pose,
                                "action_id_chassis": str(self._nav_action_id),
                            })
                    elif action_state == 3:
                        # Paused — still active, don't treat as lost
                        self._nav_lost_count = 0
                        self._map_status = "navigating"
                    elif action_state in (0, 1):
                        # NewBorn or Working
                        self._nav_lost_count = 0
                        self._map_status = "navigating"
                        # Stall detection: if pose hasn't changed for stall_timeout, fail
                        if self._nav_active and self._current_pose:
                            if self._nav_last_pose is None:
                                self._nav_last_pose = dict(self._current_pose)
                                self._nav_last_move_time = time.monotonic()
                            else:
                                dx = abs(self._current_pose.get('x', 0) - self._nav_last_pose.get('x', 0))
                                dy = abs(self._current_pose.get('y', 0) - self._nav_last_pose.get('y', 0))
                                if dx > 0.02 or dy > 0.02:
                                    self._nav_last_pose = dict(self._current_pose)
                                    self._nav_last_move_time = time.monotonic()
                                elif time.monotonic() - self._nav_last_move_time > self._nav_stall_timeout:
                                    print(f"[ControlledSpatial] STALL detected: no movement for {self._nav_stall_timeout}s")
                                    self._nav_error = f"Navigation stalled: no movement for {self._nav_stall_timeout:.0f}s"
                                    self._nav_arrived.set()
                                    self._nav_active = False
                                    self._nav_lost_count = 0
                                    # ACP: report stall as error
                                    if self._nav_action_id:
                                        elapsed = time.monotonic() - self._nav_start_time
                                        self._acp_callback(str(self._nav_action_id), "error", {
                                            "error": self._nav_error,
                                            "type": "stall",
                                            "stall_timeout_s": self._nav_stall_timeout,
                                            "elapsed_s": round(elapsed, 1),
                                            "pose": self._current_pose,
                                            "action_id_chassis": str(self._nav_action_id),
                                        })
                        # Verify the current action matches our expected action_id.
                        # If load_map left a RecoverLocalizationAction running,
                        # we'd see action_state=1 but for the WRONG action.
                        current_action_id = nav_status.get("action_id")
                        if (self._nav_action_id is not None
                                and current_action_id is not None
                                and str(current_action_id) != str(self._nav_action_id)):
                            print(f"[ControlledSpatial] WARNING: current action_id={current_action_id} "
                                  f"!= expected action_id={self._nav_action_id}. "
                                  f"action_name={nav_status.get('action_name')}, stage={nav_status.get('stage')}")
                    elif action_state == -1:
                        # No active action on chassis — action may have completed
                        # between polls. Query the specific action by ID to get
                        # the final result (API keeps last 20 actions for query).
                        if self._nav_active and self._nav_action_id is not None:
                            final = self._action_outcome(self._nav_action_id)
                            print(f"[ControlledSpatial] action_state=-1, querying action_id={self._nav_action_id}: {final}")
                            if final is not None:
                                final_action_state, final_result, final_reason = final

                                if final_action_state == 4 and final_result == 0:
                                    # Done + Success → arrived
                                    self._nav_arrived.set()
                                    self._nav_active = False
                                    self._nav_lost_count = 0
                                    self._map_status = "localized"
                                    # ACP callback
                                    if self._nav_action_id:
                                        elapsed = time.monotonic() - self._nav_start_time
                                        self._acp_callback(str(self._nav_action_id), "completed", {
                                            "pose": self._current_pose,
                                            "elapsed_s": round(elapsed, 1),
                                            "action_id_chassis": str(self._nav_action_id),
                                            "detection": "query_by_id",
                                        })
                                elif final_action_state == 4 and final_result in (-1, -2):
                                    # Done + Failed/Aborted
                                    label = "failed" if final_result == -1 else "aborted"
                                    reason = final_reason
                                    self._nav_error = f"action {label}: result={final_result}" + (f", reason={reason}" if reason else "")
                                    self._nav_arrived.set()
                                    self._nav_active = False
                                    self._nav_lost_count = 0
                                    self._map_status = "localized"
                                    # ACP callback
                                    if self._nav_action_id:
                                        elapsed = time.monotonic() - self._nav_start_time
                                        self._acp_callback(str(self._nav_action_id), "error", {
                                            "error": self._nav_error,
                                            "result_code": final_result,
                                            "elapsed_s": round(elapsed, 1),
                                            "pose": self._current_pose,
                                            "detection": "query_by_id",
                                        })
                                else:
                                    # Action exists but not done yet — shouldn't happen
                                    self._nav_lost_count += 1
                                    if self._nav_lost_count >= 5:
                                        self._nav_error = "Action lost on chassis"
                                        self._nav_arrived.set()
                                        self._nav_active = False
                                        self._nav_lost_count = 0
                                        # ACP callback
                                        if self._nav_action_id:
                                            self._acp_callback(str(self._nav_action_id), "error", {
                                                "error": "Action lost on chassis (query returned non-done state 5 times)",
                                                "detection": "lost_count",
                                            })
                            else:
                                # Can't query action by ID either — truly lost
                                self._nav_lost_count += 1
                                if self._nav_lost_count >= 5:
                                    self._nav_error = "Action lost on chassis"
                                    self._nav_arrived.set()
                                    self._nav_active = False
                                    self._nav_lost_count = 0
                                    # ACP callback
                                    if self._nav_action_id:
                                        self._acp_callback(str(self._nav_action_id), "error", {
                                            "error": "Action truly lost (can't query by ID)",
                                            "detection": "truly_lost",
                                        })
                else:
                    # HTTP error from chassis — don't count as "action lost"
                    # Could be transient network issue; just skip this poll cycle
                    pass

            except Exception:
                pass
            time.sleep(0.2)  # 5Hz

    # ── Pose helpers ─────────────────────────────────────────────────────────

    def _get_pose(self) -> dict | None:
        with self._lock:
            return dict(self._current_pose) if self._current_pose else None

    def _get_localization_quality(self) -> int | None:
        """Get current localization quality from chassis (0-100), or None if it cannot be read."""
        quality = self._slamtec.get_localization_quality()
        # API returns raw integer (IntegerResponse), but _get() wraps non-dict as {"raw": value}
        if isinstance(quality, dict):
            if "error" in quality:
                return None
            q = quality.get("raw", quality)
        else:
            q = quality
        try:
            q = int(q)
        except (TypeError, ValueError):
            return None
        return q

    def _set_active_map(self, name: str | None) -> None:
        """Record which map the chassis holds, in memory and in the shared state table."""
        with self._lock:
            self._active_map = name
            self._map_epoch += 1
        self._db.set_state("active_map", name)

    def _action_outcome(self, action_id) -> tuple | None:
        """(status, result, reason) of a chassis action, or None if the query fails.

        status: 0=NewBorn 1=Working 3=Paused 4=Done; result: 0=Success -1=Failed -2=Aborted.
        """
        info = self._slamtec.get_action_status(str(action_id))
        if not isinstance(info, dict) or info.get("error"):
            return None
        state = info.get("state")
        if isinstance(state, dict):
            status, result, reason = state.get("status"), state.get("result"), state.get("reason", "")
        else:
            status, result, reason = info.get("action_state"), info.get("result"), ""
        return (
            int(status) if status is not None else None,
            int(result) if result is not None else None,
            reason,
        )

    def _relocalize(self) -> dict:
        """Run RecoverLocalizationAction (NoMove) until done or timeout.

        Cancels the action only if it is still the chassis current action on timeout.
        """
        start = time.monotonic()
        res = self._slamtec.recover_localization()
        if res.get("error"):
            return {"outcome": "error", "elapsed_s": round(time.monotonic() - start, 1), "reason": res.get("error")}
        action_id = res.get("action_id") or res.get("id")
        if action_id is None:
            return {"outcome": "error", "elapsed_s": round(time.monotonic() - start, 1), "reason": "no action_id"}
        final = None
        while time.monotonic() - start < _RELOCALIZE_TIMEOUT_S:
            final = self._action_outcome(action_id)
            if final is not None and final[0] == 4:
                break
            time.sleep(0.5)
        else:
            final = self._action_outcome(action_id)
        elapsed_s = round(time.monotonic() - start, 1)
        if final is not None and final[0] == 4:
            out = {"outcome": _ACTION_RESULTS.get(final[1], f"result={final[1]}"), "elapsed_s": elapsed_s}
            if final[2]:
                out["reason"] = final[2]
            return out
        current = self._slamtec.get_nav_status()
        if isinstance(current, dict) and str(current.get("action_id")) == str(action_id):
            self._slamtec.cancel_current_action()
        return {"outcome": "timeout", "elapsed_s": elapsed_s}

    def _restore_active_map(self, name: str | None, info: dict | None, epoch: int) -> None:
        """Restore persisted active_map in memory after restart if chassis holds the same grid."""
        try:
            reason = self._chassis_map_mismatch(name, info)
        except Exception as exc:  # noqa: BLE001 — restore is best-effort; the reason is logged
            reason = f"check failed: {exc}"
        if reason is None:
            with self._lock:
                if self._map_epoch == epoch:
                    self._active_map = name
                else:
                    reason = "a map operation ran during the check"
        print(f"[ControlledSpatial] restore active_map={name!r}: {reason or 'restored'}")

    def _chassis_mapping_block(self) -> str | None:
        """Reason load_map must not touch the chassis, or None when no mapping session is active.

        A chassis that is still mapping (e.g. after a driver restart, where _is_mapping is False)
        or whose mapping status cannot be read must not be cleared and re-uploaded.
        """
        try:
            mapping = self._slamtec.get_mapping_status()
        except Exception as exc:  # noqa: BLE001 — report the failure instead of raising into dispatch
            return f"chassis mapping status check failed: {exc}"
        if not isinstance(mapping, dict):
            return f"chassis mapping status unreadable: {mapping!r}"
        if mapping.get("error"):
            return f"chassis mapping status unavailable: {mapping}"
        if mapping.get("raw") is not False:
            return f"chassis mapping status: {mapping}"
        return None

    def _chassis_map_mismatch(self, name: str | None, info: dict | None) -> str | None:
        """Why the chassis does not hold map `name`, or None when it does.

        Never raises: every failure is returned as a reason string so callers can report it.
        """
        if not name:
            return "no persisted active map"
        path = info.get("pcd_path") if isinstance(info, dict) else None
        if not path:
            return "map file missing"
        try:
            if not os.path.isfile(path):
                return "map file missing"
        except OSError as exc:
            return f"map file unreadable: {exc}"
        block = self._chassis_mapping_block()
        if block is not None:
            return block
        try:
            data, err = self._slamtec.get_current_map()
        except Exception as exc:  # noqa: BLE001
            return f"chassis map unavailable: {exc}"
        if err or not data:
            return f"chassis map unavailable: {err}"
        try:
            with open(path, "rb") as f:
                saved = f.read()
        except OSError as exc:
            return f"map file unreadable: {exc}"
        try:
            same = decode_stcm(data) == decode_stcm(saved)
        except ValueError as exc:
            return f"undecodable map: {exc}"
        return None if same else "chassis map differs from the saved file"

    def _clear_chassis_artifacts(self):
        """Clear all artifact data (walls, tracks, areas, POIs) from chassis.
        Best-effort: errors are logged but not propagated."""
        for usage in ("walls", "tracks"):
            result = self._slamtec.clear_lines(usage)
            if result.get("error"):
                print(f"[ControlledSpatial] clear_lines({usage}) warning: {result.get('error')}")
        for usage in ("forbidden_area", "elevator_area", "dangerous_area",
                      "coverage_area", "maintenance_area", "sensor_disable_area",
                      "restricted_area"):
            result = self._slamtec.clear_rectangle_areas(usage)
            if result.get("error"):
                print(f"[ControlledSpatial] clear_rectangle_areas({usage}) warning: {result.get('error')}")
        result = self._slamtec.clear_pois()
        if result.get("error"):
            print(f"[ControlledSpatial] clear_pois warning: {result.get('error')}")

    # ── Dispatch ─────────────────────────────────────────────────────────────

    def _check_password(self, args: dict) -> str | None:
        """Check password for protected actions. Returns error string or None if OK."""
        password = args.get("password", "")
        if not password:
            return (
                "此操作需要密码。请向操作者索取密码后，在 password 参数中传入。"
                "(This operation requires a password. Please ask the operator for the password "
                "and provide it via the 'password' parameter.)"
            )
        if password != self._password:
            return "密码错误 (Incorrect password)"
        return None

    def dispatch(self, action: str, args: dict) -> dict | None:
        # Agent Core 在 start 前会自动下发一次 action:config（卡片里存过配置时），
        # 少了这个分支就会 return None，被 main.py 翻译成 "Unknown tool"。
        if action == "config":
            if "password" in args:
                self._password = str(args["password"])
            return {"status": "configured"}
        if action == "start":
            return {"state": "ready"}
        if action == "stop":
            # **必须真的取消在飞的导航，不能只返回一个常量。**
            #
            # 这张卡没有生命周期状态（真实动作是 start_mapping / navigate_to_* 那
            # 些），所以 start/stop/info 一直是三个写死的返回值。对 start 和 info
            # 那是无害的；对 stop 不是 —— agent-core 的「停止智能控制」正是给每张
            # 卡片下发 `action: stop`，而这里收下之后什么都不做。
            #
            # 后果：**导航在飞的时候按停止，机器人继续走到目标点**，而界面显示已经
            # 停了。天轶实测 2026-09-22 发现（当时恰好没有在飞的动作，没出事）。
            #
            # 取消走和 `stop_nav` 同一条路，并且清掉同一组状态 —— 两处不一致的话，
            # 停止之后 `_nav_active` 还是 True，下一次导航的到达判断会读到上一次的
            # 残留。
            #
            # `cancel_current_action()` 只终止**运动**，不碰建图：建图中途按停止而
            # 把地图丢掉，比让它继续建完更糟。
            result = None
            if self._nav_active:
                try:
                    result = self._slamtec.cancel_current_action()
                except Exception as exc:      # noqa: BLE001
                    # 取消失败要说出来。吞掉的话就退回成原来那个"永远成功"的
                    # 返回值，而机器人还在走。
                    return {"state": "error",
                            "message": f"取消导航失败，机器人可能仍在移动：{exc}"}
            self._nav_arrived.clear()
            self._nav_active = False
            self._nav_action_id = None
            return {"state": "idle"} if result is None else {
                "state": "idle", "cancelled_nav": True, "api_result": result}
        if action == "info":
            return {"state": "running"}

        # Password check for protected actions
        if action in self._protected_actions:
            err = self._check_password(args)
            if err:
                return {"error": err, "action": action}

        # ── Mapping ────────────────────────────────────────────────────────

        # 独立的 if（不是 elif）：上面的密码块只在校验失败时 return，
        # 挂成 elif 会让所有通过校验的受保护操作直接跳过整条分支链。
        if action == "start_mapping":
            map_name = args.get("map_name", "")
            if not map_name:
                return {"error": "map_name is required"}
            if self._is_mapping:
                return {"error": "Mapping already active"}
            # Cancel any running navigation before starting mapping
            if self._nav_active:
                self._slamtec.cancel_current_action()
                self._nav_active = False
                self._nav_action_id = None
                self._nav_arrived.clear()
            # Stop mapping mode first (defensive: chassis might still be in
            # mapping mode e.g. after driver restart), then clear map and
            # artifacts to start with a clean slate.
            self._slamtec.stop_mapping()
            self._slamtec.clear_map()
            self._clear_chassis_artifacts()

            result = self._slamtec.start_mapping()
            if result.get("error"):
                return {"error": f"Start mapping failed: {result.get('error')}", "api_result": result}

            map_path = f"{self._pcd_dir}/controlled_{map_name}.stcm"
            self._set_active_map(map_name)
            self._is_mapping = True
            self._map_status = "mapping"
            self._db.add_map(map_name, map_path)
            return {"status": "mapping", "map_name": map_name, "map_path": map_path}

        elif action == "stop_mapping":
            if not self._is_mapping:
                return {"error": "No active mapping session"}
            map_name = self._active_map
            map_path = f"{self._pcd_dir}/controlled_{map_name}.stcm"

            # 1. Stop mapping mode on chassis
            result = self._slamtec.stop_mapping()
            if result.get("error"):
                return {"error": f"Stop mapping failed: {result.get('error')}", "api_result": result}

            # 2. Download map binary data from chassis and save to local file
            map_data, dl_error = self._slamtec.get_current_map()
            if dl_error or not map_data:
                self._is_mapping = False
                self._set_active_map(None)
                self._map_status = "idle"
                return {
                    "status": "stopped_no_save",
                    "map_name": map_name,
                    "warning": f"Map data download failed: {dl_error}. Map only exists in chassis memory.",
                }

            try:
                with open(map_path, "wb") as f:
                    f.write(map_data)
            except OSError as e:
                self._is_mapping = False
                self._set_active_map(None)
                self._map_status = "idle"
                return {
                    "status": "stopped_no_save",
                    "map_name": map_name,
                    "warning": f"Map file save failed: {e}. Map only exists in chassis memory.",
                }

            # 3. Update DB with actual file path
            self._db.add_map(map_name, map_path)

            self._is_mapping = False
            self._set_active_map(None)
            self._map_status = "idle"
            return {"status": "stopped", "map_name": map_name, "map_path": map_path, "size_bytes": len(map_data)}

        # ── POI Tagging ────────────────────────────────────────────────────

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
            self._db.add_poi(name, pose["x"], pose["y"], pose.get("yaw", 0), active_map, desc)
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
                entry = {
                    "name": poi["name"],
                    "description": poi["description"],
                    "x": poi["x"],
                    "y": poi["y"],
                    "yaw": poi["yaw"],
                }
                if pose:
                    dx = poi["x"] - pose["x"]
                    dy = poi["y"] - pose["y"]
                    dist = math.sqrt(dx * dx + dy * dy)
                    cos_yaw = math.cos(-pose.get("yaw", 0))
                    sin_yaw = math.sin(-pose.get("yaw", 0))
                    rx = dx * cos_yaw - dy * sin_yaw
                    ry = dx * sin_yaw + dy * cos_yaw
                    entry["distance"] = round(dist, 2)
                    entry["bearing"] = _bearing_label(rx, ry)
                result.append(entry)
            return {"tags": result, "map": active_map}

        # ── Map Management ─────────────────────────────────────────────────

        elif action == "list_maps":
            maps = self._db.list_maps()
            return {"maps": maps}

        elif action == "delete_map":
            map_name = args.get("map_name", "")
            if not map_name:
                return {"error": "map_name is required"}
            if not self._db.get_map(map_name):
                return {"error": f"Map '{map_name}' not found"}
            persisted = self._db.get_state("active_map")
            with self._lock:
                if self._active_map == map_name:
                    return {"error": f"Cannot delete active map '{map_name}'. Unload it first with unload_map."}
                if persisted == map_name:
                    # Bump epoch under the lock so an in-flight restore yields instead of restoring a deleted map.
                    self._map_epoch += 1
            if self._db.delete_map(map_name):
                if persisted == map_name:
                    self._db.set_state("active_map", None)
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
            map_path = map_info["pcd_path"]

            # Read the local file before touching the chassis.
            if not os.path.isfile(map_path):
                return {"error": f"Map file not found: {map_path}. The map data was not saved locally."}
            try:
                with open(map_path, "rb") as f:
                    map_data = f.read()
            except OSError as e:
                return {"error": f"Failed to read map file: {e}"}

            # Never clear a chassis that is still mapping: the mapping session would be lost.
            block = self._chassis_mapping_block()
            if block is not None:
                return {"error": f"Cannot load map: {block}"}

            # Re-uploading a map the chassis already holds would reset its pose to the origin.
            q = self._get_localization_quality()
            if q is None:
                return {"error": "Localization quality unavailable; map not loaded"}
            if q < _MIN_LOCALIZATION_QUALITY:
                reason = f"quality {q} < {_MIN_LOCALIZATION_QUALITY}"
            else:
                reason = self._chassis_map_mismatch(map_name, map_info)
            if reason is None:
                self._set_active_map(map_name)
                return {
                    "status": "already_loaded",
                    "map_name": map_name,
                    "map_path": map_path,
                    "quality": q,
                    "pose": self._get_pose(),
                    "relocalization": "skipped",
                }
            print(f"[ControlledSpatial] load_map {map_name!r}: full reload ({reason})")

            # Cancel any running navigation before loading a new map
            if self._nav_active:
                self._slamtec.cancel_current_action()
                self._nav_active = False
                self._nav_action_id = None
                self._nav_arrived.clear()

            # 1. Clear existing map on chassis (required before upload to avoid 403 Forbidden)
            clear_result = self._slamtec.clear_map()
            if clear_result.get("error"):
                # Non-fatal: chassis may have no map to clear
                print(f"[ControlledSpatial] clear_map warning: {clear_result.get('error')}")

            # 1.5 Clear all artifact data from previous map to avoid cross-map contamination
            self._clear_chassis_artifacts()
            self._set_active_map(None)

            # 2. Upload saved map file to chassis
            upload_result = self._slamtec.upload_map(map_data)
            if upload_result.get("error"):
                return {"error": f"Map upload failed: {upload_result.get('error')}", "api_result": upload_result}
            self._set_active_map(map_name)

            # 3. Set initial pose at origin
            result = self._slamtec.set_pose_init(0, 0, 0)
            if result.get("error"):
                return {"error": f"InitPose failed: {result.get('error')}", "api_result": result}

            # 4. Run relocalization until done or timeout
            self._map_status = "localizing"
            relocalization = self._relocalize()
            q = self._get_localization_quality()
            if q is None or q < _MIN_LOCALIZATION_QUALITY:
                status = "loaded_poor"
            elif relocalization.get("outcome") == "succeeded":
                status = "loaded"
                self._map_status = "localized"
            else:
                status = "localizing"
            return {
                "status": status,
                "map_name": map_name,
                "map_path": map_path,
                "quality": q,
                "pose": self._get_pose(),
                "relocalization": relocalization.get("outcome"),
            }

        # ── Navigation ─────────────────────────────────────────────────────

        elif action == "navigate_to_tag":
            tag_name = args.get("tag_name", "")
            if not tag_name:
                return {"error": "tag_name is required"}
            active_map = self._active_map
            if not active_map:
                return {"error": "No active map"}
            poi = self._db.find_poi(tag_name, active_map)
            if not poi:
                available = [p["name"] for p in self._db.list_pois(active_map)]
                return {"error": f"Tag '{tag_name}' not found", "available": available}

            # Check localization quality before navigating
            q = self._get_localization_quality()
            if q is None or q < _MIN_LOCALIZATION_QUALITY:
                return {"error": "Localization quality below navigation threshold",
                        "quality": q, "threshold": _MIN_LOCALIZATION_QUALITY}
            if q < 50:
                print(f"[ControlledSpatial] WARNING: localization quality={q} is marginal, navigation may fail")
            yaw = poi.get("yaw", 0)
            speed = max(0.1, min(1.0, float(args.get("speed", 0.5))))
            mode = int(args.get("mode", 0))
            fail_retry_count = int(args.get("fail_retry_count", 3))
            acceptable_precision = float(args.get("acceptable_precision", 0.18))
            strategy = args.get("strategy", "default")
            ignore_dynamic = bool(args.get("ignore_dynamic_obstacles", True))
            precise = bool(args.get("precise", False))

            self._slamtec.set_motion_strategy(strategy)

            # Disable poll thread's nav monitoring BEFORE cancel, to prevent
            # race where poll sees action_state=-1 and sets _nav_arrived.
            self._nav_active = False
            self._nav_action_id = None

            # Cancel any existing action (e.g. RecoverLocalizationAction from load_map)
            # before creating a new MoveToAction, to avoid monitoring the wrong action.
            cancel_result = self._slamtec.cancel_current_action()
            print(f"[ControlledSpatial] cancel before navigate: {cancel_result}")
            time.sleep(0.3)  # Wait for cancellation to take effect

            # mode: 0=free (default), 1=strict-track, 2=track-priority
            self._nav_arrived.clear()
            self._nav_error = None
            self._nav_active = True
            self._nav_start_time = time.monotonic()
            self._nav_lost_count = 0
            self._nav_last_pose = None
            self._nav_last_move_time = time.monotonic()
            result = self._slamtec.move_to(poi["x"], poi["y"], yaw=yaw, speed_ratio=speed, mode=mode,
                                           fail_retry_count=fail_retry_count,
                                           acceptable_precision=acceptable_precision,
                                           ignore_dynamic_obstacles=ignore_dynamic,
                                           precise=precise)
            if result.get("error"):
                self._nav_active = False
                return {"error": f"NavigateTo failed: {result.get('error')}", "api_result": result}
            self._nav_action_id = result.get("action_id") or result.get("id")
            print(f"[ControlledSpatial] navigate_to_tag '{tag_name}': action_id={self._nav_action_id}, api_result={result}")

            # Immediately verify the action is actually running on the chassis
            time.sleep(0.2)
            verify = self._slamtec.get_nav_status()
            print(f"[ControlledSpatial] verify after move_to: {verify}")

            # If the action already disappeared from :current, query by ID to get the final result
            if isinstance(verify, dict) and verify.get("action_state") == -1:
                final = self._action_outcome(self._nav_action_id)
                print(f"[ControlledSpatial] action {self._nav_action_id} already ended, query result: {final}")
                if final is not None and final[0] == 4:
                    final_result = final[1] if final[1] is not None else 0
                    reason = final[2]
                    if final_result == 0:
                        self._nav_arrived.set()
                        self._nav_active = False
                        return {"status": "arrived", "pose": self._get_pose()}
                    label = "failed" if final_result == -1 else "aborted"
                    self._nav_active = False
                    return {"status": "error", "error": f"Action {label}: result={final_result}, reason={reason}"}

            return {
                "status": "navigating",
                "action_id": str(self._nav_action_id) if self._nav_action_id else None,
                "target": tag_name,
                "pose": {"x": poi["x"], "y": poi["y"], "yaw": yaw},
            }

        elif action == "navigate_to_pose":
            x = float(args.get("x", 0))
            y = float(args.get("y", 0))
            yaw = float(args.get("yaw", 0))

            # Check localization quality before navigating
            q = self._get_localization_quality()
            if q is None or q < _MIN_LOCALIZATION_QUALITY:
                return {"error": "Localization quality below navigation threshold",
                        "quality": q, "threshold": _MIN_LOCALIZATION_QUALITY}
            if q < 50:
                print(f"[ControlledSpatial] WARNING: localization quality={q} is marginal, navigation may fail")
            speed = max(0.1, min(1.0, float(args.get("speed", 0.5))))
            mode = int(args.get("mode", 0))
            fail_retry_count = int(args.get("fail_retry_count", 3))
            acceptable_precision = float(args.get("acceptable_precision", 0.18))
            strategy = args.get("strategy", "default")
            ignore_dynamic = bool(args.get("ignore_dynamic_obstacles", True))
            precise = bool(args.get("precise", False))

            self._slamtec.set_motion_strategy(strategy)

            # Disable poll thread's nav monitoring BEFORE cancel
            self._nav_active = False
            self._nav_action_id = None

            # Cancel any existing action before creating a new MoveToAction
            cancel_result = self._slamtec.cancel_current_action()
            print(f"[ControlledSpatial] cancel before navigate: {cancel_result}")
            time.sleep(0.3)

            self._nav_arrived.clear()
            self._nav_error = None
            self._nav_active = True
            self._nav_start_time = time.monotonic()
            self._nav_lost_count = 0
            self._nav_last_pose = None
            self._nav_last_move_time = time.monotonic()
            result = self._slamtec.move_to(x, y, yaw=yaw, speed_ratio=speed, mode=mode,
                                           fail_retry_count=fail_retry_count, acceptable_precision=acceptable_precision,
                                           ignore_dynamic_obstacles=ignore_dynamic,
                                           precise=precise)
            if result.get("error"):
                self._nav_active = False
                return {"error": f"NavigateTo failed: {result.get('error')}", "api_result": result}
            self._nav_action_id = result.get("action_id") or result.get("id")
            print(f"[ControlledSpatial] navigate_to_pose ({x},{y}): action_id={self._nav_action_id}, api_result={result}")

            # Immediately verify the action is actually running on the chassis
            time.sleep(0.2)
            verify = self._slamtec.get_nav_status()
            print(f"[ControlledSpatial] verify after move_to: {verify}")

            # If the action already disappeared from :current, query by ID to get the final result
            if isinstance(verify, dict) and verify.get("action_state") == -1:
                final = self._action_outcome(self._nav_action_id)
                print(f"[ControlledSpatial] action {self._nav_action_id} already ended, query result: {final}")
                if final is not None and final[0] == 4:
                    final_result = final[1] if final[1] is not None else 0
                    reason = final[2]
                    if final_result == 0:
                        self._nav_arrived.set()
                        self._nav_active = False
                        return {"status": "arrived", "pose": self._get_pose()}
                    label = "failed" if final_result == -1 else "aborted"
                    self._nav_active = False
                    return {"status": "error", "error": f"Action {label}: result={final_result}, reason={reason}"}

            return {
                "status": "navigating",
                "action_id": str(self._nav_action_id) if self._nav_action_id else None,
                "target_pose": {"x": x, "y": y, "yaw": yaw},
            }

        elif action == "unload_map":
            if not self._active_map:
                return {"error": "No active map to unload"}
            if self._is_mapping:
                return {"error": "Cannot unload map while mapping is active. Stop mapping first."}
            # Cancel any running navigation
            if self._nav_active:
                self._slamtec.cancel_current_action()
                self._nav_active = False
                self._nav_action_id = None
                self._nav_arrived.clear()
            # Clear chassis map and all artifacts
            self._slamtec.clear_map()
            self._clear_chassis_artifacts()
            unloaded = self._active_map
            self._set_active_map(None)
            self._map_status = "idle"
            return {"status": "unloaded", "map_name": unloaded}

        elif action == "stop_nav":
            result = self._slamtec.cancel_current_action()
            self._nav_arrived.clear()
            self._nav_active = False
            self._nav_action_id = None
            return {"status": "stopped", "api_result": result}

        # ── Artifact — 虚拟墙 ──────────────────────────────────────────────

        elif action == "list_walls":
            result = self._slamtec.get_lines("walls")
            if result.get("error"):
                return {"error": f"List walls failed: {result.get('error')}"}
            walls = result if isinstance(result, list) else result.get("raw", [])
            return {"walls": walls}

        elif action == "add_wall":
            sx = args.get("start_x")
            sy = args.get("start_y")
            ex = args.get("end_x")
            ey = args.get("end_y")
            if sx is None or sy is None or ex is None or ey is None:
                return {"error": "start_x, start_y, end_x, end_y are required"}
            line = {
                "start": {"x": float(sx), "y": float(sy)},
                "end": {"x": float(ex), "y": float(ey)},
                "metadata": args.get("metadata", {}),
            }
            result = self._slamtec.add_lines("walls", [line])
            if result.get("error"):
                return {"error": f"Add wall failed: {result.get('error')}", "api_result": result}
            return {"status": "added", "wall": line}

        elif action == "remove_wall":
            wall_id = args.get("artifact_id")
            if wall_id is None:
                return {"error": "artifact_id is required"}
            result = self._slamtec.remove_line("walls", int(wall_id))
            if result.get("error"):
                return {"error": f"Remove wall failed: {result.get('error')}", "api_result": result}
            return {"status": "removed", "id": wall_id}

        elif action == "clear_walls":
            result = self._slamtec.clear_lines("walls")
            if result.get("error"):
                return {"error": f"Clear walls failed: {result.get('error')}", "api_result": result}
            return {"status": "cleared"}

        # ── Artifact — 虚拟轨道 ────────────────────────────────────────────

        elif action == "list_tracks":
            result = self._slamtec.get_lines("tracks")
            if result.get("error"):
                return {"error": f"List tracks failed: {result.get('error')}"}
            tracks = result if isinstance(result, list) else result.get("raw", [])
            return {"tracks": tracks}

        elif action == "add_track":
            sx = args.get("start_x")
            sy = args.get("start_y")
            ex = args.get("end_x")
            ey = args.get("end_y")
            if sx is None or sy is None or ex is None or ey is None:
                return {"error": "start_x, start_y, end_x, end_y are required"}
            line = {
                "start": {"x": float(sx), "y": float(sy)},
                "end": {"x": float(ex), "y": float(ey)},
                "metadata": args.get("metadata", {}),
            }
            result = self._slamtec.add_lines("tracks", [line])
            if result.get("error"):
                return {"error": f"Add track failed: {result.get('error')}", "api_result": result}
            return {"status": "added", "track": line}

        elif action == "remove_track":
            track_id = args.get("artifact_id")
            if track_id is None:
                return {"error": "artifact_id is required"}
            result = self._slamtec.remove_line("tracks", int(track_id))
            if result.get("error"):
                return {"error": f"Remove track failed: {result.get('error')}", "api_result": result}
            return {"status": "removed", "id": track_id}

        elif action == "clear_tracks":
            result = self._slamtec.clear_lines("tracks")
            if result.get("error"):
                return {"error": f"Clear tracks failed: {result.get('error')}", "api_result": result}
            return {"status": "cleared"}

        # ── Artifact — 矩形区域 ────────────────────────────────────────────

        elif action == "list_areas":
            area_usage = args.get("area_usage", "")
            if not area_usage:
                return {"error": "area_usage is required (forbidden_area/elevator_area/dangerous_area/coverage_area/maintenance_area/sensor_disable_area/restricted_area)"}
            result = self._slamtec.get_rectangle_areas(area_usage)
            if result.get("error"):
                return {"error": f"List areas failed: {result.get('error')}"}
            areas = result if isinstance(result, list) else result.get("raw", [])
            return {"areas": areas, "usage": area_usage}

        elif action == "add_area":
            area_usage = args.get("area_usage", "")
            if not area_usage:
                return {"error": "area_usage is required"}
            sx = args.get("start_x")
            sy = args.get("start_y")
            ex = args.get("end_x")
            ey = args.get("end_y")
            if sx is None or sy is None or ex is None or ey is None:
                return {"error": "start_x, start_y, end_x, end_y are required"}
            area = {
                "start": {"x": float(sx), "y": float(sy)},
                "end": {"x": float(ex), "y": float(ey)},
            }
            hw = args.get("half_width")
            if hw is not None:
                area["half_width"] = float(hw)
            metadata = args.get("metadata")
            # Auto-build required metadata for specific area types if not provided
            if metadata is None:
                if area_usage == "forbidden_area":
                    metadata = {"escape_distance": str(args.get("escape_distance", "0.4"))}
                elif area_usage == "dangerous_area":
                    metadata = {"dangerous_area_type": str(args.get("dangerous_area_type", "0"))}
                    if args.get("max_line_speed"):
                        metadata["max_line_speed"] = str(args["max_line_speed"])
                elif area_usage == "elevator_area":
                    if not args.get("elevator_id"):
                        return {"error": "elevator_id is required for elevator_area metadata"}
                    metadata = {
                        "elevator_id": str(args["elevator_id"]),
                        "elevator_sill_width": str(args.get("elevator_sill_width", "0.4")),
                        "elevator_scheduling_point_dist": str(args.get("elevator_scheduling_point_dist", "1")),
                    }
                    if args.get("elevator_door_type") is not None:
                        metadata["elevator_door_type"] = str(args["elevator_door_type"])
                elif area_usage == "coverage_area":
                    metadata = {}
                elif area_usage == "maintenance_area":
                    metadata = {}
                elif area_usage == "sensor_disable_area":
                    if args.get("sensor_type"):
                        metadata = {"sensor_type": str(args["sensor_type"])}
                    else:
                        metadata = {}
                elif area_usage == "restricted_area":
                    metadata = {}
                    if args.get("restricted_robots_number_limit"):
                        metadata["restricted_robots_number_limit"] = str(args["restricted_robots_number_limit"])
                    if args.get("restricted_scheduling_points"):
                        metadata["restricted_scheduling_points"] = str(args["restricted_scheduling_points"])
            result = self._slamtec.add_rectangle_area(area_usage, area, metadata)
            if result.get("error"):
                return {"error": f"Add area failed: {result.get('error')}", "api_result": result}
            return {"status": "added", "usage": area_usage, "area": area, "metadata": metadata}

        elif action == "edit_area":
            area_usage = args.get("area_usage", "")
            if not area_usage:
                return {"error": "area_usage is required"}
            area_id = args.get("artifact_id")
            if area_id is None:
                return {"error": "artifact_id is required"}
            area = None
            sx = args.get("start_x")
            sy = args.get("start_y")
            ex = args.get("end_x")
            ey = args.get("end_y")
            if sx is not None and sy is not None and ex is not None and ey is not None:
                area = {
                    "start": {"x": float(sx), "y": float(sy)},
                    "end": {"x": float(ex), "y": float(ey)},
                }
                hw = args.get("half_width")
                if hw is not None:
                    area["half_width"] = float(hw)
            metadata = args.get("metadata")
            result = self._slamtec.edit_rectangle_area(area_usage, int(area_id), area, metadata)
            if result.get("error"):
                return {"error": f"Edit area failed: {result.get('error')}", "api_result": result}
            return {"status": "edited", "usage": area_usage, "id": area_id}

        elif action == "remove_area":
            area_usage = args.get("area_usage", "")
            if not area_usage:
                return {"error": "area_usage is required"}
            area_id = args.get("artifact_id")
            if area_id is None:
                return {"error": "artifact_id is required"}
            result = self._slamtec.remove_rectangle_area(area_usage, int(area_id))
            if result.get("error"):
                return {"error": f"Remove area failed: {result.get('error')}", "api_result": result}
            return {"status": "removed", "usage": area_usage, "id": area_id}

        elif action == "clear_areas":
            area_usage = args.get("area_usage", "")
            if not area_usage:
                return {"error": "area_usage is required"}
            result = self._slamtec.clear_rectangle_areas(area_usage)
            if result.get("error"):
                return {"error": f"Clear areas failed: {result.get('error')}", "api_result": result}
            return {"status": "cleared", "usage": area_usage}

        # ── Artifact — 地图POI ─────────────────────────────────────────────

        elif action == "list_artifact_pois":
            result = self._slamtec.get_pois()
            if result.get("error"):
                return {"error": f"List POIs failed: {result.get('error')}"}
            pois = result if isinstance(result, list) else result.get("raw", [])
            return {"pois": pois}

        elif action == "add_artifact_poi":
            display_name = args.get("display_name", "")
            poi_type = args.get("poi_type", "")
            # If x/y/yaw provided, use them; otherwise omit pose entirely.
            # API recommends omitting pose during mapping so the chassis records
            # sensor observations and adjusts POI position after loop closure.
            px = args.get("x")
            py = args.get("y")
            pyaw = args.get("yaw")
            poi = {
                "id": str(uuid.uuid4()),
                "metadata": {},
            }
            if px is not None and py is not None:
                poi["pose"] = {"x": float(px), "y": float(py), "yaw": float(pyaw or 0)}
            # If x/y not provided, omit pose — chassis uses current robot position
            # and records sensor observations for loop-closure adjustment
            if display_name:
                poi["metadata"]["display_name"] = display_name
            if poi_type:
                poi["metadata"]["type"] = poi_type
            # Merge any extra metadata
            extra_meta = args.get("metadata")
            if isinstance(extra_meta, dict):
                poi["metadata"].update(extra_meta)
            result = self._slamtec.add_poi(poi)
            if result.get("error"):
                return {"error": f"Add POI failed: {result.get('error')}", "api_result": result}
            return {"status": "added", "poi": poi}

        elif action == "remove_artifact_poi":
            poi_id = args.get("poi_id", "")
            if not poi_id:
                return {"error": "poi_id is required"}
            result = self._slamtec.delete_poi(poi_id)
            if result.get("error"):
                return {"error": f"Remove POI failed: {result.get('error')}", "api_result": result}
            return {"status": "removed", "poi_id": poi_id}

        elif action == "clear_artifact_pois":
            result = self._slamtec.clear_pois()
            if result.get("error"):
                return {"error": f"Clear POIs failed: {result.get('error')}", "api_result": result}
            return {"status": "cleared"}

        # ── Pose & Localization ─────────────────────────────────────────────

        elif action == "get_pose":
            pose = self._get_pose()
            if not pose:
                return {"error": "No current pose available (SLAM not running?)"}
            return {"pose": pose, "map": self._active_map, "map_status": self._map_status}

        elif action == "get_localization_quality":
            q = self._get_localization_quality()
            return {"quality": q, "map_status": self._map_status}

        return None
