"""Map-scoped named poses and Helios canvas actions."""

import asyncio
import ipaddress
import json
import math
import os
from pathlib import Path
import sqlite3
import ssl
import time
from urllib.parse import urlsplit

import aiohttp

from common.vendor_runtime import action_schema, tool
from .feedback import positive_number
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
        "speed_factor": {"type": "number", "minimum": Navigation.MIN_SPEED_FACTOR,
                         "maximum": Navigation.MAX_SPEED_FACTOR, "default": Navigation.DEFAULT_SPEED_FACTOR,
                         "description": "VMR navigation speed multiplier. Reapplied on resume."},
        "mode": {"type": "integer", "description": "Omit or use 0 for automatic detour; stop-on-obstacle is unsupported"},
        "confirm_inactive": {"type": "boolean", "description": "Confirm only after the vendor console shows the previous task ended and the chassis safely stopped"},
        "stall_timeout": {"type": "number", "exclusiveMinimum": 0, "maximum": Navigation.MAX_STALL_S,
                          "default": Navigation.DEFAULT_STALL_S,
                          "description": "Seconds without movement before cancelling navigation"},
    })
    schema["x-action-params"]["navigate_to_pose"]["required"] = ["x", "y", "yaw"]
    schema["x-action-params"]["relocalize"]["required"] = ["map_name", "x", "y", "yaw"]
    schema["x-resource"] = "base"
    schema["x-hooks"] = {
        "on_interrupt_motion": {"action": "stop_nav"},
        "on_interrupt_all": {"action": "stop_nav"},
    }
    # Leave room for cancellation, polling and three 3 s ACP attempts with two backoffs.
    schema["x-completion"] = {"actions": ["navigate_to_tag", "navigate_to_pose"],
                              "timeout": Navigation.TIMEOUT_S + 30}
    return tool("controlled_spatial", "actuator",
                "Controlled mapping & navigation — user manually drives the robot during mapping. "
                "Supports: start/stop mapping, tag places, list/delete maps, load map, navigate between tags.", schema)


class NavigationCompletion:
    """Pin the verified Core endpoint before accepting any navigation."""

    def __init__(self):
        url = os.getenv("AGENT_CORE_URL", "https://127.0.0.1:15678").rstrip("/")
        core = urlsplit(url)
        if (core.scheme != "https" or not core.hostname or core.port == 0 or core.username is not None
                or "?" in url or "#" in url):
            raise ValueError("Navigation requires an HTTPS AGENT_CORE_URL without credentials, query or fragment")
        cert = os.getenv("AGENT_CORE_CA_CERT")
        if not cert:
            raise ValueError("AGENT_CORE_CA_CERT is required for navigation")
        self.context = ssl.create_default_context(cafile=cert)
        self.url = url + "/api/acp/complete"
        # common.acp_notify skips loopback hostname validation and permits redirects.
        # The local Core certificate identifies phanthy-motus, even over a loopback IP.
        try:
            local = ipaddress.ip_address(core.hostname).is_loopback
        except ValueError:
            local = core.hostname == "localhost"
        self.server_hostname = "phanthy-motus" if local else core.hostname

    def notify(self, result):
        ident = result["action_id"]
        try:
            body = json.dumps({"action_id": ident, "status": result["state"], "result": result,
                               "tool": "controlled_spatial", "ts": time.time()}, allow_nan=False).encode()
            asyncio.run(self._send(body))
        except Exception as exc:
            print(f"[controlled_spatial] ACP callback failed for action {ident}: {str(exc)[:256]!r}", flush=True)

    async def _send(self, body):
        async with aiohttp.ClientSession(timeout=aiohttp.ClientTimeout(total=3)) as client:
            for attempt in range(3):
                if attempt:
                    await asyncio.sleep(.5 * attempt)
                try:
                    async with client.post(self.url, data=body, headers={"Content-Type": "application/json"},
                                           ssl=self.context, server_hostname=self.server_hostname,
                                           allow_redirects=False) as response:
                        if 200 <= response.status < 300:
                            return
                        raise RuntimeError(f"HTTP {response.status}")
                except (aiohttp.ClientError, asyncio.TimeoutError, RuntimeError):
                    if attempt == 2:
                        raise


def _pose_coordinates(values):
    coords = {}
    for key in ("x", "y", "yaw"):
        value = values.get(key)
        if type(value) not in (int, float) or not math.isfinite(value):
            raise ValueError(f"{key} must be a finite number")
        coords[key] = float(value)
    return coords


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

    def execute(self, action, args, sensor, stop_count=None):
        if action == "list_maps":
            return {"maps": sensor.maps(refresh=True)}
        if action in ("pause_nav", "resume_nav"):
            if action == "resume_nav":
                self.require_localization(sensor)
            return sensor.command(action, stop_count=stop_count)
        if action in ("start_mapping", "stop_mapping", "load_map", "delete_map"):
            return sensor.change_map(action, args)
        if action == "relocalize":
            chassis = sensor.chassis.snapshot()
            if self.building or sensor.recording or (chassis["available"] and chassis["chassis"].get("mapping")):
                raise ValueError("Finish mapping or recording before relocalizing")
            name = args.get("map_name")
            if not isinstance(name, str) or not name.strip():
                raise ValueError("map_name is required")
            return sensor.command(action, map_name=name, **_pose_coordinates(args))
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
        if action != "tag_place" or not self.building:
            self.require_localization(sensor)
        if not pose:
            raise ValueError("No fresh map pose")
        if action == "tag_place":
            with self.db:
                self.db.execute("INSERT OR REPLACE INTO tags VALUES (?,?,?,?,?,?)",
                                (name, label, args.get("description", ""), pose["x"], pose["y"], pose["yaw"]))
            return {"status": "tagged", "name": label, "pose": pose, "map": name}
        if "speed" in args or args.get("mode", 0) != 0:
            raise ValueError("VMR requires automatic detour (mode=0). Omit speed and use speed_factor for scaling.")
        factor = args.get("speed_factor", Navigation.DEFAULT_SPEED_FACTOR)
        if type(factor) not in (int, float) or not Navigation.MIN_SPEED_FACTOR <= factor <= Navigation.MAX_SPEED_FACTOR:
            raise ValueError(f"speed_factor must be a number between {Navigation.MIN_SPEED_FACTOR} and "
                             f"{Navigation.MAX_SPEED_FACTOR}")
        tag = args.get("tag_name")
        if action == "navigate_to_tag":
            if not tag:
                raise ValueError("tag_name is required")
            row = self.db.execute("SELECT x,y,yaw FROM tags WHERE map=? AND name=?", (name, tag)).fetchone()
            if not row:
                return {"error": f"Tag '{tag}' not found", "available": [t["name"] for t in self.tags(name)]}
            target = dict(row)
        else:
            if not {"x", "y", "yaw"}.issubset(args):
                raise ValueError("navigate_to_pose requires x, y and yaw")
            target = args
        coords = _pose_coordinates(target)
        timeout = positive_number(args.get("stall_timeout", Navigation.DEFAULT_STALL_S), "stall_timeout")
        if timeout > Navigation.MAX_STALL_S:
            raise ValueError(f"stall_timeout must not exceed {Navigation.MAX_STALL_S} seconds")
        result = sensor.command("navigate", stop_count=stop_count, map_name=name, target=tag or "pose",
                                speed_factor=factor, stall_timeout=timeout, **coords)
        return {"status": "navigating", "action_id": result["action_id"], "speed_factor": factor,
                **({"target": tag, "pose": coords} if tag else {"target_pose": coords})}

    def require_localization(self, sensor):
        chassis = sensor.chassis.snapshot()
        if self.building or (chassis["available"] and chassis["chassis"].get("mapping")):
            raise ValueError("Finish mapping before using the active map")
        if not chassis["available"] or not chassis["chassis"].get("located"):
            raise ValueError("Load a map and wait for chassis localization")
        if chassis["chassis"].get("mapping") is not False:
            raise ValueError("Chassis mapping state unavailable")
