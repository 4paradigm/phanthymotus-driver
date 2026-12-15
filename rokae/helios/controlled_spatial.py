"""Map-scoped named poses and Helios canvas actions."""

import asyncio
import math
import os
from pathlib import Path
import sqlite3
import ssl
import sys
import time
from urllib.parse import urlsplit

import aiohttp

from common.vendor_runtime import action_schema, tool
from .spatial_map_worker import Navigation


def definition():
    actions = {
        "start_mapping": (["map_name"], "Start SLAM mapping with given map name"),
        "stop_mapping": ([], "Stop mapping and save the map"),
        "tag_place": (["name", "description"], "Tag current position with a semantic name"),
        "untag_place": (["name"], "Remove a place tag"),
        "list_tags": ([], "List all tags in current map with relative positions"),
        "list_maps": ([], "List all saved maps"),
        "delete_map": (["map_name"], "Delete a map and its associated data"),
        "load_map": (["map_name"], "Load a map (robot must be at map origin)"),
        "relocalize": (["map_name", "x", "y", "yaw"], "Relocalize on the active map from a pose picked in the map view"),
        "navigate_to_tag": (["tag_name", "speed", "mode", "stall_timeout", "speed_factor"], "Navigate to a tagged place. System automatically waits for arrival via ACP barrier."),
        "navigate_to_pose": (["x", "y", "yaw", "speed", "mode", "stall_timeout", "speed_factor"], "Navigate to coordinates. System automatically waits for arrival via ACP barrier."),
        "pause_nav": ([], "Pause navigation"),
        "resume_nav": ([], "Resume navigation"),
        "stop_nav": (["confirm_inactive"], "Stop and cancel navigation"),
    }
    schema = action_schema(actions, {
        "map_name": {"type": "string", "description": "Map name (for start_mapping, delete_map, load_map, relocalize)"},
        "name": {"type": "string", "description": "POI tag name"},
        "description": {"type": "string", "description": "POI description"},
        "tag_name": {"type": "string", "description": "Target tag name for navigation"},
        "x": {"type": "number", "description": "Target X coordinate (meters)"},
        "y": {"type": "number", "description": "Target Y coordinate (meters)"},
        "yaw": {"type": "number", "description": "Target yaw (radians)"},
        "speed": {"type": "number", "description": "Absolute speed is unsupported. Omit this field."},
        "speed_factor": {"type": "number", "minimum": 0, "maximum": 1,
                         "default": Navigation.DEFAULT_SPEED_FACTOR,
                         "description": "VMR navigation speed multiplier (0 to 1). Reapplied on resume."},
        "mode": {"type": "integer", "description": "Omit or use 0 for automatic detour; stop-on-obstacle is unsupported"},
        "confirm_inactive": {"type": "boolean", "description": "Confirm only after the vendor console shows the previous task ended and the chassis safely stopped"},
        "stall_timeout": {"type": "number", "description": "Seconds without movement before declaring timeout (default 90)"},
    })
    schema["x-action-params"]["navigate_to_pose"]["required"] = ["x", "y", "yaw"]
    schema["x-action-params"]["relocalize"]["required"] = ["map_name", "x", "y", "yaw"]
    schema["x-resource"] = "base"
    schema["x-hooks"] = {
        "on_interrupt_motion": {"action": "stop_nav"},
        "on_interrupt_all": {"action": "stop_nav"},
    }
    schema["x-completion"] = {"actions": ["navigate_to_tag", "navigate_to_pose"], "timeout": Navigation.TIMEOUT_S}
    return tool("controlled_spatial", "actuator",
                "Controlled mapping & navigation — user manually drives the robot during mapping. "
                "Supports: start/stop mapping, tag places, list/delete maps, load map, navigate between tags.", schema)


class NavigationCompletion:
    """Authenticated Core callback for navigation accepted by the VMR worker."""

    def __init__(self):
        endpoint = os.getenv("AGENT_CORE_URL", "https://127.0.0.1:15678").rstrip("/")
        core = urlsplit(endpoint)
        if core.scheme != "https" or not core.hostname:
            raise ValueError("Helios navigation completion requires an HTTPS AGENT_CORE_URL")
        self.url = endpoint + "/api/acp/complete"
        # Core's self-signed certificate names phanthy-motus on the loopback transport.
        self.server_hostname = ("phanthy-motus" if core.hostname in ("localhost", "127.0.0.1", "::1")
                                else core.hostname)
        cert = os.getenv("AGENT_CORE_CA_CERT")
        if not cert:
            raise ValueError("AGENT_CORE_CA_CERT is required for Helios navigation completion")
        self.context = ssl.create_default_context(cafile=cert)

    async def send(self, result):
        payload = {"action_id": result["action_id"], "status": result["state"],
                   "result": result, "tool": "controlled_spatial", "ts": time.time()}
        async with aiohttp.ClientSession(timeout=aiohttp.ClientTimeout(total=3)) as client:
            for attempt in range(3):
                try:
                    async with client.post(self.url, json=payload, ssl=self.context,
                                           server_hostname=self.server_hostname, allow_redirects=False) as response:
                        if 200 <= response.status < 300:
                            return
                        error = f"HTTP {response.status}"
                except (aiohttp.ClientError, asyncio.TimeoutError) as exc:
                    error = str(exc)
                if attempt < 2:
                    await asyncio.sleep(0.5)
        print(f"[helios] ACP completion {result['action_id']} failed: {error}", file=sys.stderr)


class ControlledSpatial:
    def __init__(self, path):
        self.path = Path(path)
        self.db = None
        self.building = None

    def open(self):
        if self.db is None:
            self.path.parent.mkdir(parents=True, exist_ok=True)
            self.db = sqlite3.connect(self.path, check_same_thread=False)
            self.db.row_factory = sqlite3.Row
            with self.db:
                self.db.execute("CREATE TABLE IF NOT EXISTS tags (map TEXT, name TEXT, description TEXT, "
                                "x REAL, y REAL, yaw REAL, PRIMARY KEY(map, name))")
                self.db.execute("CREATE TABLE IF NOT EXISTS mapping_session (name TEXT PRIMARY KEY)")
                self.db.execute("CREATE TABLE IF NOT EXISTS owned_maps (name TEXT PRIMARY KEY, created_at INTEGER)")
            row = self.db.execute("SELECT name FROM mapping_session").fetchone()
            self.building = row["name"] if row else None

    def close(self):
        if self.db:
            self.db.close()
            self.db = None

    def tags(self, name):
        if self.db is None or not name:
            return []
        return [dict(row) for row in self.db.execute(
            "SELECT name, description, x, y, yaw FROM tags WHERE map=? ORDER BY name", (name,))]

    def execute(self, action, args, sensor):
        if action == "list_maps":
            return {"maps": sensor.maps(refresh=True)}
        if action in ("pause_nav", "resume_nav", "stop_nav"):
            if action == "resume_nav":
                self.require_localization(sensor)
            if action == "stop_nav":
                return sensor.command(action, confirm_inactive=args.get("confirm_inactive") is True)
            return sensor.command(action)
        if action in ("start_mapping", "stop_mapping", "load_map", "delete_map"):
            return self.change_map(action, args, sensor)
        if action == "relocalize":
            chassis = sensor.chassis.snapshot()
            if self.building or sensor.recording or (chassis["available"] and chassis["chassis"].get("mapping")):
                raise ValueError("Finish mapping or recording before relocalizing")
            name = args.get("map_name")
            if not isinstance(name, str) or not name.strip():
                raise ValueError("map_name is required")
            coords = {key: args.get(key) for key in ("x", "y", "yaw")}
            if not all(type(value) in (int, float) and math.isfinite(value) for value in coords.values()):
                raise ValueError("Relocalization requires finite x, y and yaw")
            return sensor.command(action, map_name=name, **coords)
        if action not in ("tag_place", "untag_place", "list_tags", "navigate_to_tag", "navigate_to_pose"):
            raise ValueError(f"Unknown action: {action}")
        current = sensor.command("pose", map_name=self.building)
        name = self.building or current["map_name"]
        if not name:
            raise ValueError("No active map")
        pose = current["pose"]
        label = args.get("name")
        if action in ("tag_place", "untag_place") and not label:
            raise ValueError("name is required")
        if action == "untag_place":
            with self.db:
                if not self.db.execute("DELETE FROM tags WHERE map=? AND name=?", (name, label)).rowcount:
                    raise ValueError(f"Tag '{label}' not found")
            return {"status": "deleted", "name": label}
        if action == "list_tags":
            tags = self.tags(name)
            if pose:
                bearings = ("front", "left_front", "left", "left_behind", "behind", "right_behind", "right", "right_front")
                for tag in tags:
                    dx, dy = tag["x"] - pose["x"], tag["y"] - pose["y"]
                    angle = math.atan2(dy, dx) - pose["yaw"]
                    tag.update(distance=round(math.hypot(dx, dy), 2), bearing=bearings[math.floor(angle / (math.pi/4) + .5) % 8])
            return {"tags": tags, "map": name}
        if not pose:
            raise ValueError("No fresh map pose")
        if action != "tag_place" or not self.building:
            self.require_localization(sensor)
        if action == "tag_place":
            with self.db:
                self.db.execute("INSERT OR REPLACE INTO tags VALUES (?,?,?,?,?,?)",
                                (name, label, args.get("description", ""), pose["x"], pose["y"], pose["yaw"]))
            return {"status": "tagged", "name": label, "pose": pose, "map": name}
        if "speed" in args or args.get("mode", 0) != 0:
            raise ValueError("VMR requires automatic detour (mode=0). Omit speed and use speed_factor for scaling.")
        factor = args.get("speed_factor", Navigation.DEFAULT_SPEED_FACTOR)
        if type(factor) not in (int, float) or not 0 <= factor <= 1:
            raise ValueError("speed_factor must be a number between 0 and 1")
        tag = args.get("tag_name")
        if action == "navigate_to_tag":
            if not tag:
                raise ValueError("tag_name is required")
            row = self.db.execute("SELECT x,y,yaw FROM tags WHERE map=? AND name=?", (name, tag)).fetchone()
            if not row:
                return {"error": f"Tag '{tag}' not found", "available": [t["name"] for t in self.tags(name)]}
            coords = dict(row)
        else:
            if not {"x", "y", "yaw"}.issubset(args):
                raise ValueError("navigate_to_pose requires x, y and yaw")
            coords = {k: float(args[k]) for k in ("x", "y", "yaw")}
        timeout = float(args.get("stall_timeout", 90))
        if not all(map(math.isfinite, (*coords.values(), timeout))) or timeout <= 0:
            raise ValueError("Coordinates must be finite and stall_timeout must be positive")
        result = sensor.command("navigate", map_name=name, target=tag or "pose",
                                speed_factor=factor, stall_timeout=timeout, **coords)
        return {"status": "navigating", "action_id": result["action_id"], "speed_factor": factor,
                **({"target": tag, "pose": coords} if tag else {"target_pose": coords})}

    def change_map(self, action, args, sensor):
        stopping = action == "stop_mapping"
        name = self.building if stopping else args.get("map_name")
        if stopping and not name:
            raise ValueError("No active mapping session")
        if not isinstance(name, str) or not name.strip():
            raise ValueError("map_name is required")
        if not stopping and (self.building or sensor.recording):
            raise ValueError("Finish the current mapping or recording session first")
        if action == "delete_map" and not self.db.execute("SELECT 1 FROM owned_maps WHERE name=?", (name,)).fetchone():
            raise ValueError("Only maps created by this card can be deleted")
        if action == "load_map" and sensor.cloud_path(name).is_file() and name not in sensor.command("list_maps")["maps"]:
            raise ValueError("This map is a preview-only cloud; load a native chassis map")
        result = sensor.command(action, map_name=name, keep_capture=bool(sensor.recording))
        with sensor._lock, self.db:
            if action == "delete_map":
                self.db.execute("DELETE FROM tags WHERE map=?", (name,))
                self.db.execute("DELETE FROM owned_maps WHERE name=?", (name,))
                sensor.cloud_path(name).unlink(missing_ok=True)
                sensor.native_path(name).unlink(missing_ok=True)
                sensor._map_names = tuple(m for m in sensor._map_names if m != name)
                if sensor.preview_map == name:
                    sensor.preview_map = None
                return result
            if action == "start_mapping":
                self.db.execute("INSERT INTO mapping_session VALUES (?)", (name,))
                self.db.execute("INSERT OR REPLACE INTO owned_maps VALUES (?,?)", (name, int(time.time())))
                self.building = name
            if stopping:
                self.db.execute("DELETE FROM mapping_session")
        if action in ("load_map", "stop_mapping"):
            sensor.export_native(name, result)
        with sensor._lock:
            if stopping:
                self.building = None
            sensor.preview_map = name
            sensor.cloud.clear()
            if not sensor.recording:
                sensor.voxels.clear()
        return result

    def require_localization(self, sensor):
        chassis = sensor.chassis.snapshot()
        if self.building or not chassis["available"] or not chassis["chassis"].get("located") or chassis["chassis"].get("mapping"):
            raise ValueError("Load a map and wait for chassis localization")
