"""Controlled S10 map operations through the robot-side drmap CLI."""

from __future__ import annotations

import json
import ipaddress
import fcntl
import math
import os
from pathlib import Path
import shlex
import shutil
import socket
import struct
import subprocess
import time
import threading

from common.vendor_runtime import action_schema, tool


def _safe_remote_value(value, depth=0):
    """Bound and escape data returned by a remote CLI before exposing it via MCP."""
    if depth >= 5:
        return "[truncated]"
    if isinstance(value, str):
        escaped = "".join(char if char >= " " and char != "\x7f" else f"\\x{ord(char):02x}"
                          for char in value)
        return escaped[:512]
    if isinstance(value, list):
        return [_safe_remote_value(item, depth + 1) for item in value[:100]]
    if isinstance(value, dict):
        return {str(_safe_remote_value(key, depth + 1))[:128]: _safe_remote_value(item, depth + 1)
                for key, item in list(value.items())[:100]}
    if value is None or isinstance(value, (bool, int, float)):
        return value
    return str(type(value).__name__)


class S10ControlledSpatialPlugin:
    PREFIX = "controlled_spatial"

    # Keep old MCP calls working without duplicating controls in the canvas.
    LEGACY_ACTIONS = {
        "mapping_start": "start_mapping", "mapping_stop": "stop_mapping",
        "map_list": "list_maps", "map_delete": "delete_map",
        "cancel": "stop_nav",
    }
    ACTIONS = {
        "start_mapping": (["map_name"],
                          "Start mapping while stationary in normal mode and basic gait. Check LiDAR/IMU and plan a loop."),
        "stop_mapping": ([], "Stop mapping and verify the saved map."),
        "tag_place": (["name", "description"], "Tag the live SLAM pose during mapping or the localized pose afterwards. Existing names are not replaced."),
        "untag_place": (["name"], "Remove a tag from the current map."),
        "list_tags": ([], "List current map tags with relative positions when localized."),
        "list_maps": ([], "Show map storage, saved maps and the verified active map."),
        "delete_map": (["map_name"], "Delete an inactive map and its associated tags."),
        "navigate_to_tag": (["tag_name", "speed"], "执行后机器人将以原厂平地低速移动到当前地图的点位。距离 0.5–1.3 米、偏离正后方不超过 10°、横向偏差不超过 12 厘米且朝向差不超过 15° 时直线倒退，遇障停车，不绕行。其余情况自主避障。"),
        "navigate_to_pose": (["x", "y", "yaw", "speed", "mode"], "Navigate autonomously to a pose with obstacle avoidance. Yaw is in radians."),
        "stop_nav": ([], "Cancel the current navigation task."),
        "get_pose": ([], "Get current map pose in meters and radians."),
        "get_localization_quality": ([], "Get S10 localization confidence on a 0–100 scale."),
        # S10-specific capabilities without direct Tianyi equivalents.
        "route": (["waypoints", "gait", "speed", "reverse", "avoid_obstacles", "autonomous"], "Navigate through a sequence of map-coordinate waypoints."),
    }
    CONFIRM_ACTIONS = {"stop_nav", "map_activate", "load_map", "delete_map",
                       "localize", "goal", "route", "untag_place", "navigate_to_tag", "navigate_to_pose"}
    TAG_ACTIONS = {"tag_place", "list_tags", "untag_place", "navigate_to_tag"}
    GOAL_ACTIONS = {"goal", "route", "navigate_to_tag", "navigate_to_pose"}

    def __init__(self, config, navigation=None):
        self.navigation = navigation
        spatial = config.get("controlled_spatial", {})
        # Explicit opt-in for one exact inventory name. Never take a per-call
        # override from a canvas or change the policy on an unrelated map.
        self.line_map = os.environ.get("S10_TAG_LINE_MAP", "").strip()
        if self.line_map:
            self.ACTIONS = dict(self.ACTIONS)
            self.ACTIONS["navigate_to_tag"] = (["tag_name", "speed"],
                f"地图 {self.line_map} 按当前位姿选择低速直行或倒退，遇障停车。"
                "距离限 0.5–1.9 米，起终点对齐各限 40°。超限不执行，不自动绕行。"
                "先用 list_tags 预览方向并确认前后及转身净空。其他地图沿用原有选路。")
        self.requested_mode = os.environ.get("S10_DRMAP_MODE", spatial.get("mode", "auto"))
        self.control_host = str(os.environ.get("S10_BASIC_SERVER_HOST") or
                                config.get("basic_server", {}).get("host", "10.21.33.103"))
        self.host = str(os.environ.get("S10_DRMAP_SSH_HOST") or spatial.get("ssh_host") or "10.21.33.106")
        self.user = os.environ.get("S10_DRMAP_SSH_USER", spatial.get("ssh_user", "user"))
        self.password = os.environ.get("S10_DRMAP_PASSWORD", "")
        self.directory = os.environ.get("S10_DRMAP_DIRECTORY", spatial.get("directory", "/var/opt/robot/data/maps"))
        self.timeout = float(spatial.get("timeout", 30))
        self.tags_file = str(os.environ.get("S10_DRMAP_TAGS_FILE") or
                            spatial.get("tags_file", "/opt/phanthy-motus/data/s10_pro/tags.json"))
        self._spatial_lock = threading.Lock()
        self._dispatch_lock = threading.Lock()
        self._cancel_epoch = 0
        self._mapping_before = None
        self._pending_tags = {}
        self._pending_frame = None
        self._tags = {"maps": {}}
        self._tag_load_error = False
        self._navigation_timeout = max(10, math.ceil(float(config.get("navigation_task_timeout", 180))) + 10)
        self._load_tags()
        if self.requested_mode not in {"auto", "local", "ssh"}:
            raise ValueError("controlled_spatial.mode must be auto, local, or ssh")
        try:
            self.host_address = ipaddress.ip_address(self.host)
        except ValueError as exc:
            raise ValueError("S10 drmap SSH host must be an IP address for deployment detection") from exc
        if not self.directory.startswith("/") or "\n" in self.directory:
            raise ValueError("S10_DRMAP_DIRECTORY must be an absolute path")
        self.local_target = self._is_local_address(self.host_address)
        try:
            self.control_local = self._is_local_address(ipaddress.ip_address(self.control_host))
        except ValueError as exc:
            raise ValueError("S10 basic_server host must be an IP address for deployment detection") from exc
        local_drmap = shutil.which("drmap") is not None and os.path.isdir(self.directory)
        if self.requested_mode == "local" and not local_drmap:
            raise ValueError("local drmap mode requested but drmap or map directory is missing")
        if self.requested_mode == "local" and not self.local_target:
            raise ValueError("refusing local drmap execution: S10 NOS management host is not local")
        # A NOS address may be assigned locally while the driver image lacks
        # the vendor CLI/data mount. In auto mode use the documented SSH path
        # in that case; explicit local mode remains fail-closed above.
        self.mode = ("local" if self.local_target and local_drmap else "ssh") \
            if self.requested_mode == "auto" else self.requested_mode
        if self.mode == "ssh" and shutil.which("ssh") is None:
            raise ValueError("ssh client is required for robot-side drmap execution")

    @staticmethod
    def _is_local_address(address):
        with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as sock:
            for _, name in socket.if_nameindex():
                request = struct.pack("256s", name.encode()[:15])
                try:
                    raw = fcntl.ioctl(sock.fileno(), 0x8915, request)
                except OSError:
                    continue
                if ipaddress.ip_address(socket.inet_ntoa(raw[20:24])) == address:
                    return True
        return address.is_loopback

    def get_tool(self):
        result = tool(self.PREFIX, "actuator",
                      "山猫 S10 本体建图、地图管理、定位、打点和导航。请在定位正常后打点或导航。建图建议限于 50m×50m；开始前需确认机器人静止站立并处于常规模式-敏捷-基础步态、雷达无遮挡、IMU/雷达在线、环境静态且路线规划为闭环。激活/切换地图会重启定位；",
                      action_schema(self.ACTIONS, {
                           "map_name": {"type": "string", "description": "Optional map name; drmap appends a timestamp."},
                          "x": {"type": "number"}, "y": {"type": "number"},
                          "z": {"type": "number", "default": 0},
                          "yaw": {"type": "number", "description": "Target yaw in radians for navigate_to_pose."},
                          "yaw_degrees": {"type": "number", "description": "Map-frame target yaw in degrees."},
                          "point_type": {"type": "integer", "enum": [0, 1, 2, 3, 4], "description": "Native goal only (default 1)."},
                          "gait": {"type": "string", "enum": ["navigation_flat", "navigation_stairs"], "description": "Native goal/route only (default navigation_flat)."},
                          "speed": {"type": "number", "description": "navigate_to_tag 固定原厂低速，兼容 0.1–1.0 输入。navigate_to_pose uses a 0.1–1.0 ratio (default 0.5). Native goal/route use 0=normal, 1=low, 2=high."},
                          "reverse": {"type": "boolean", "default": False},
                          "avoid_obstacles": {"type": "boolean", "default": True},
                          "autonomous": {"type": "boolean", "default": False},
                          "waypoints": {"type": "array", "minItems": 1, "maxItems": 64,
                                         "items": {"type": "object"}},
                          "name": {"type": "string"}, "description": {"type": "string"},
                          "tag_name": {"type": "string", "description": "Target tag on the active map."},
                          "mode": {"type": "integer", "enum": [0], "default": 0,
                                   "description": "Free navigation with obstacle avoidance. S10 has no virtual tracks."},
                      }))
        result["inputSchema"]["allOf"] = [{
            "if": {"properties": {"action": {"enum": ["goal", "route"]}}},
            "then": {"properties": {"speed": {"enum": [0, 1, 2]}}},
            "else": {"properties": {"speed": {"minimum": 0.1, "maximum": 1.0}}},
        }]
        result["inputSchema"]["x-is-dangerous"] = True
        result["inputSchema"]["x-resource"] = "map"
        if self.navigation is not None:
            result["inputSchema"]["x-resource"] = ["base", "map"]
            result["inputSchema"]["x-completion"] = {
                "actions": ["goal", "route", "navigate_to_tag", "navigate_to_pose"],
                "timeout": self._navigation_timeout,
            }
            result["inputSchema"]["x-hooks"] = {
                "on_interrupt_motion": {"action": "stop_nav", "params": {"confirm": True}},
            }
        return result

    def start(self):
        # Bundle startup must not wait for NOS SSH. The card's MCP start reads the inventory.
        pass

    def response_sent(self, action_id):
        # Only the spatial card is registered in DriverBundle, not its navigation backend.
        if self.navigation is not None:
            self.navigation.response_sent(action_id)

    def stop(self):
        with self._dispatch_lock:
            self._cancel_epoch += 1
            if self.navigation is not None:
                return self.navigation.stop()

    def _load_tags(self):
        try:
            with open(self.tags_file, encoding="utf-8") as handle:
                data = json.load(handle)
            if not isinstance(data, dict):
                raise ValueError("invalid tag file")
            # Never assign legacy, unscoped points to an arbitrary live map.
            maps = data.get("maps", {"active": data})
            if not isinstance(maps, dict) or not all(
                isinstance(group, dict) and all(isinstance(tag, dict) for tag in group.values())
                for group in maps.values()
            ):
                raise ValueError("invalid tag groups")
            self._tags = {"maps": maps}
        except FileNotFoundError:
            pass
        except (OSError, ValueError, TypeError):
            self._tag_load_error = True

    def _commit_tags(self, active_map, maps):
        # Publish changes to readers only after the atomic file replacement succeeds.
        data = {"active_map": active_map, "maps": maps}
        path = Path(self.tags_file)
        try:
            path.parent.mkdir(parents=True, exist_ok=True)
            temp = path.with_suffix(path.suffix + ".tmp")
            temp.write_text(json.dumps(data, ensure_ascii=False, sort_keys=True, allow_nan=False),
                            encoding="utf-8")
            temp.replace(path)
        except (OSError, ValueError, TypeError):
            return False
        self._tags = data
        return True

    def _localization(self, *, strict=False):
        try:
            items = self.navigation.dispatch("pose", {})["PatrolDevice"]["Items"]
            # S10 localization protocol: Location=1 means lost even when XYZ is populated.
            if (type(items["Location"]) is not int or items["Location"] != 0
                    or type(items.get("Relocation")) is not int or items["Relocation"] not in (1, 2)):
                return None, None
            pose = {"x": items["PosX"], "y": items["PosY"], "z": items.get("PosZ", 0),
                    "yaw_degrees": items["YawDegrees"]}
            if all(type(v) in (int, float) and math.isfinite(v) for v in pose.values()):
                return pose, items.get("Confidence")
        except (KeyError, TypeError, ValueError, OverflowError, OSError):
            if strict:
                raise
        return None, None

    @staticmethod
    def _public_pose(pose):
        return {"x": pose["x"], "y": pose["y"], "yaw": math.radians(pose["yaw_degrees"])}

    def _location_info(self, action):
        if self._mapping_before is not None:
            return {"ok": False, "code": "MAPPING_ACTIVE", "map_status": "mapping",
                    "error": "localization unavailable during mapping"}
        active = self._active_map(self._map_inventory())
        if not active:
            return {"ok": False, "code": "MAP_UNAVAILABLE", "map_status": "idle",
                    "error": "no verified active map"}
        pose, confidence = self._localization()
        if pose is None:
            return {"ok": False, "code": "POSE_UNAVAILABLE", "map_status": "unlocalized",
                    "error": "no valid localization on the active map"}
        result = {"ok": True, "map": active,
                  "map_status": "navigating" if self.navigation.is_moving() else "localized"}
        if action == "get_pose":
            return {**result, "pose": self._public_pose(pose)}
        if type(confidence) not in (int, float) or not 0 <= confidence <= 1:
            return {**result, "ok": False, "code": "QUALITY_UNAVAILABLE", "error": "invalid S10 confidence"}
        return {**result, "quality": round(confidence * 100)}

    @staticmethod
    def _tag_entry(name, tag, pose):
        entry = {**tag, "name": name}
        if type(tag.get("yaw_degrees")) in (int, float):
            entry["yaw"] = math.radians(tag["yaw_degrees"])
        if pose and all(type(tag.get(k)) in (int, float) and math.isfinite(tag[k]) for k in ("x", "y")):
            dx, dy = tag["x"] - pose["x"], tag["y"] - pose["y"]
            entry["distance"] = round(math.hypot(dx, dy), 2)
            angle = math.degrees(math.atan2(dy, dx)) - pose["yaw_degrees"] if dx or dy else 0
            directions = ("front", "left_front", "left", "left_behind",
                          "behind", "right_behind", "right", "right_front")
            entry["bearing"] = directions[math.floor((angle + 22.5) / 45) % 8]
        return entry

    def _map_inventory(self):
        result = self._run_drmap(["--format", "json", "map", "list"])
        data = result.get("data")
        if not result.get("ok") or not isinstance(data, dict) or not isinstance(data.get("maps"), list):
            return None
        return data

    @staticmethod
    def _valid_maps(data):
        return {m["name"] for m in data["maps"] if isinstance(m, dict)
                and isinstance(m.get("name"), str) and m["name"] and m.get("is_valid") is True}

    @classmethod
    def _active_map(cls, data):
        if data is None:
            return None
        active = data.get("active_map")
        if not isinstance(active, str) or active not in cls._valid_maps(data):
            return None
        flags = [m.get("name") for m in data["maps"] if isinstance(m, dict) and m.get("is_active") is True]
        if flags != [active]:
            return None
        return active

    def _run_command(self, command, *, parse_json=False, grid=False):
        env = None
        if self.mode == "local":
            argv = ["/bin/sh", "-lc", command]
        else:
            target = f"{self.user}@{self.host}" if self.user else self.host
            known_hosts = os.environ.get(
                "S10_SSH_KNOWN_HOSTS",
                str(Path(__file__).with_name("resource") / "ssh_known_hosts"),
            )
            ssh_args = ["ssh", "-o", "ConnectTimeout=5", "-o", "StrictHostKeyChecking=yes",
                        "-o", f"UserKnownHostsFile={known_hosts}", "-o", "GlobalKnownHostsFile=/dev/null",
                        "-o", "ServerAliveInterval=5", "-o", "ServerAliveCountMax=2", "--", target, command]
            if self.password:
                argv = ["sshpass", "-e", *ssh_args]
                env = os.environ.copy()
                env["SSHPASS"] = self.password
            else:
                argv = [ssh_args[0], "-o", "BatchMode=yes", *ssh_args[1:]]
        try:
            result = subprocess.run(argv, capture_output=True, text=not grid, timeout=self.timeout,
                                    check=False, env=env)
        except (OSError, subprocess.TimeoutExpired) as exc:
            return {"ok": False, "code": "EXECUTION_FAILED", "error": str(exc), "mode": self.mode}
        if grid:
            return {"ok": result.returncode == 0, "grid": result.stdout}
        payload = {"ok": result.returncode == 0, "mode": self.mode,
                   "exit_code": result.returncode,
                   "stdout": _safe_remote_value(result.stdout[-12000:]),
                   "stderr": _safe_remote_value(result.stderr[-4000:])}
        if result.returncode:
            payload["code"] = "DRMAP_FAILED"
        if parse_json and result.returncode == 0:
            try:
                payload["data"] = _safe_remote_value(json.loads(result.stdout))
            except json.JSONDecodeError:
                payload.update(ok=False, code="INVALID_JSON_OUTPUT")
        return payload

    def _run_drmap(self, args):
        command = "cd -- {} && exec drmap {}".format(
            shlex.quote(self.directory), " ".join(shlex.quote(part) for part in args))
        return self._run_command(command, parse_json=args[:2] == ["--format", "json"])

    def saved_grid(self, requested, filename="occ_grid.pgm"):
        if filename not in ("occ_grid.pgm", "occ_grid.yaml", "full_cloud.pcd"):
            raise ValueError("INVALID_FILE")
        inventory = self._map_inventory()
        name = requested or self._active_map(inventory)
        if not inventory or not name or name not in self._valid_maps(inventory):
            raise ValueError("MAP_UNAVAILABLE")
        if name in (".", "..") or "/" in name or "\\" in name or not name.isprintable():
            raise ValueError("INVALID_MAP_NAME")
        limit = (96 if filename == "full_cloud.pcd" else 16) * 1024 * 1024
        command = (f'cd -- {shlex.quote(self.directory)} && dir={shlex.quote(name)} && '
                   f'test ! -L "$dir" && file="$dir/{filename}" && '
                   f'test ! -L "$file" && test -f "$file" && head -c {limit + 1} -- "$file"')
        result = self._run_command(command, grid=True)
        if not result.get("ok") or not 0 < len(result["grid"]) <= limit:
            raise ValueError("GRID_UNAVAILABLE")
        return name, result["grid"]

    def _mapping_status(self):
        # All commands are fixed and read-only; do not accept shell fragments from MCP.
        service_command = (
            "printf 'mapping.service='; systemctl is-active mapping.service 2>/dev/null || true; "
            "printf 'localization.service='; systemctl is-active localization.service 2>/dev/null || true; "
            "printf 'mapping_path.env='; cat /tmp/mapping_path.env 2>/dev/null || true"
        )
        status = self._run_drmap(["mapping", "status"])
        services = self._run_command(service_command)
        return {"ok": bool(status.get("ok") and services.get("ok")),
                "mode": self.mode, "mapping": status, "services": services}

    def dispatch(self, action, args):
        action = self.LEGACY_ACTIONS.get(action, action)
        if action in ("load_map", "map_apply"):
            return {"ok": False, "code": "INVALID_ACTION"}
        return self._dispatch_checked(action, args)

    def select_map(self, name, *, expected_generation=None):
        return self._dispatch_checked("load_map", {"map_name": name, "confirm": True}, expected_generation)

    def _dispatch_checked(self, action, args, expected_generation=None):
        if action in self.CONFIRM_ACTIONS and action in self.ACTIONS:
            args = {"confirm": True, **args}
        if action in self.CONFIRM_ACTIONS and args.get("confirm") is not True:
            return {"ok": False, "code": "INVALID_ARGUMENT", "error": f"{action} requires confirm=true"}
        if action == "start":
            epoch = self._cancel_epoch
            active = self._active_map(self._map_inventory())
            if epoch != self._cancel_epoch:
                return {"state": "idle"}
            return {"state": "ready", "active_map": active}
        # Never queue a stop behind a slow SSH operation.
        if action == "stop":
            result = self.stop()
            return result if result and result.get("state") == "error" else {"state": "idle"}
        if action in {"stop_nav", "pose", "status", "perception_status"}:
            if self.navigation is None:
                return {"ok": False, "code": "UNAVAILABLE", "error": "native navigation is unavailable"}
            if action == "stop_nav":
                with self._dispatch_lock:
                    self._cancel_epoch += 1
                    return self.navigation.dispatch("cancel", args)
            return self.navigation.dispatch(action, args)
        if action == "info":
            return {"state": "ready", "mode": self.mode,
                    "deployment": "aos" if self.control_local else "external",
                    "management_host": self.host,
                    "ssh_host": self.host if self.mode == "ssh" else None,
                    "directory": self.directory}
        if action == "list_maps":
            result = self._run_drmap(["--format", "json", "map", "list"])
            if result.get("ok"):
                data = result.get("data")
                if not isinstance(data, dict) or not isinstance(data.get("maps"), list):
                    return {"ok": False, "code": "INVALID_JSON_OUTPUT", "error": "missing map list"}
                active = self._active_map(data)
                valid = self._valid_maps(data)
                names = sorted({entry["name"] for entry in data["maps"] if isinstance(entry, dict)
                                and isinstance(entry.get("name"), str) and entry["name"]},
                               key=lambda name: (name != active, name not in valid, name))
                summary = [{"name": name, "status": "当前使用" if name == active else
                            "已保存" if name in valid else "未验证"} for name in names]
                disk = self._run_drmap(["map", "disk"])
                storage = disk.get("data") or disk.get("stdout") or disk
                return {"map_disk": storage, "ok": True, "active_map": active, "map_count": len(names),
                        "map_summary": summary, "maps": data["maps"], "data": data,
                        "mode": result.get("mode"), "exit_code": result.get("exit_code")}
            return result
        if action == "map_disk":
            return self._run_drmap(["map", "disk"])
        if action == "mapping_status":
            return self._mapping_status()
        if action not in self.CONFIRM_ACTIONS | self.TAG_ACTIONS | {
                "start_mapping", "stop_mapping", "get_pose", "get_localization_quality"}:
            return None
        if not self._spatial_lock.acquire(blocking=False):
            return {"ok": False, "code": "BUSY", "error": "another spatial operation is in progress"}
        try:
            if action in {"get_pose", "get_localization_quality"}:
                if self.navigation is None:
                    return {"ok": False, "code": "UNAVAILABLE", "error": "native navigation is unavailable"}
                return self._location_info(action)
            if expected_generation is not None:
                monitor = self._map_monitor
                if (not monitor._running or monitor._generation != expected_generation
                        or self._active_map(self._map_inventory()) != args["map_name"]):
                    return {"ok": False, "code": "SELECTION_CHANGED"}
            result = self._dispatch_spatial(action, args)
            if result and result.get("ok"):
                monitor = getattr(self, "_map_monitor", None)
                if action == "stop_mapping":
                    self._latest_saved = result["map_name"]
                elif action == "load_map":
                    self._latest_saved = None
                if monitor and action in ("start_mapping", "load_map", "stop_mapping"):
                    name = result.get("map_name") or args.get("map_name")
                    try:
                        monitor.live(name, active=result.get("active_map"),
                                     saved=action == "stop_mapping" and result.get("activated"))
                    except Exception as exc:
                        result["monitor_error"] = str(exc)
            return result
        finally:
            self._spatial_lock.release()

    def _mapping_tags(self, action, args):
        tags = self._pending_tags
        if action == "list_tags":
            entries = [self._tag_entry(k, v, None) for k, v in sorted(tags.items())]
            return dict(ok=True, pending=True, tag_count=len(tags), tag_names=sorted(tags), tags=entries)
        name = args.get("name")
        if not isinstance(name, str) or not 1 <= len(name.strip()) <= 64:
            return dict(ok=False, code="INVALID_ARGUMENT")
        name = name.strip()
        if name in tags:
            return dict(ok=False, code="TAG_EXISTS")
        if self._tag_load_error:
            return dict(ok=False, code="PERSISTENCE_FAILED")
        monitor = getattr(self, "_map_monitor", None)
        sample = monitor.mapping_sample() if monitor else None
        if not sample:
            return dict(ok=False, code="POSE_UNAVAILABLE", error="Wait for matching SLAM odometry")
        frame, (x, y, yaw) = sample
        if self._pending_frame and frame != self._pending_frame:
            return dict(ok=False, code="FRAME_CHANGED")
        tag = dict(x=x, y=y, z=0., yaw_degrees=math.degrees(yaw),
                   updated_at=time.time(), description=str(args.get("description") or ""))
        self._pending_frame = frame
        self._pending_tags = {**tags, name: tag}
        return dict(ok=True, status="pending", pending=True, name=name,
                    pose=self._public_pose(tag), frame_id=frame)

    def _finish_mapping_tags(self, result):
        pending = self._pending_tags
        if not pending:
            return
        name = result.get("map_name")
        maps = self._tags["maps"]
        if (result.get("ok") and name and not pending.keys() & maps.get(name, {}).keys()
                and self._commit_tags(name, {**maps, name: {**maps.get(name, {}), **pending}})):
            result["saved_tags"] = sorted(pending)
        else:
            result.update(tag_error="TAGS_NOT_COMMITTED", unsaved_tags=pending,
                          tag_frame=self._pending_frame)
        self._pending_tags = {}
        self._pending_frame = None

    def _dispatch_spatial(self, action, args):
        if self._mapping_before is not None and action in ("tag_place", "list_tags"):
            return self._mapping_tags(action, args)
        if action in self.GOAL_ACTIONS | {"tag_place", "localize"} and self.navigation is None:
            return {"ok": False, "code": "UNAVAILABLE", "error": "native navigation is unavailable"}
        if (action not in {"list_tags", "untag_place", "stop_mapping"}
                and self.navigation and self.navigation.is_moving()):
            return {"ok": False, "code": "ACTION_IN_PROGRESS", "error": "navigation is busy"}
        if self._mapping_before is not None and action not in {"stop_mapping", "list_tags"}:
            return {"ok": False, "code": "MAPPING_ACTIVE", "error": "stop mapping first"}
        if action == "localize":
            values = [args.get("x"), args.get("y"), args.get("z", 0), args.get("yaw_degrees")]
            if not all(type(v) in (int, float) and math.isfinite(v) for v in values):
                return {"ok": False, "code": "INVALID_ARGUMENT", "error": "expected finite coordinates and yaw_degrees"}
            return self.navigation.dispatch(action, args)
        if action in self.TAG_ACTIONS | self.GOAL_ACTIONS:
            return self._tags_or_navigation(action, args)
        if action in {"map_activate", "load_map", "delete_map"}:
            name = args.get("map_name")
            if (not isinstance(name, str) or not name.strip() or name.strip().startswith("-")
                    or len(name) > 64 or not name.isprintable()):
                return {"ok": False, "code": "INVALID_ARGUMENT", "error": "invalid map_name"}
            name = name.strip()
            if action == "delete_map":
                inventory = self._map_inventory()
                if not self._active_map(inventory) or name == inventory["active_map"]:
                    return {"ok": False, "code": "MAP_UNAVAILABLE", "error": "cannot verify inactive map"}
                if self._tag_load_error:
                    return {"ok": False, "code": "PERSISTENCE_FAILED", "error": "cannot read tag storage"}
                if not any(isinstance(m, dict) and m.get("name") == name for m in inventory["maps"]):
                    return {"ok": False, "code": "NOT_FOUND", "error": "unknown map"}
                result = self._run_drmap(["map", "delete", name])
                if not result.get("ok"):
                    return result
                after = self._map_inventory()
                active = self._active_map(after)
                if not active or any(not isinstance(m, dict) or not m.get("name") or m["name"] == name
                                     for m in after["maps"]):
                    return {"ok": False, "code": "MAP_NOT_VERIFIED", "error": "cannot verify deletion, tags retained"}
                if name in self._tags["maps"]:
                    remaining = self._tags["maps"].copy()
                    del remaining[name]
                    if not self._commit_tags(active, remaining):
                        return {"ok": False, "code": "PERSISTENCE_FAILED",
                                "error": "map deleted but tags could not be removed"}
                return {**result, "status": "deleted", "map_name": name}
            if action == "map_activate":
                result = self._run_drmap(["map", "activate", name])
            else:
                command = "cd -- {} && drmap map apply {} && systemctl restart localization.service".format(
                    shlex.quote(self.directory), shlex.quote(name))
                result = self._run_command(command)
            if result.get("ok"):
                active = self._active_map(self._map_inventory())
                result["active_map"] = active
                if active == name:
                    result.update(status="loaded", map_name=name)
                else:
                    result.update(ok=False, code="MAP_NOT_VERIFIED",
                                  error="map command ran but the requested map is not confirmed active")
            return result
        if action == "start_mapping":
            map_name = args.get("map_name")
            if map_name is not None and (not isinstance(map_name, str) or
                                         not map_name.strip() or map_name.strip().startswith("-") or
                                         len(map_name) > 64 or not map_name.isprintable()):
                return {"ok": False, "code": "INVALID_ARGUMENT",
                        "error": "map_name must be 1-64 printable characters"}
            map_name = map_name.strip() if map_name is not None else None
            before = self._map_inventory()
            if before is None:
                return {"ok": False, "code": "MAP_UNAVAILABLE", "error": "cannot read maps before mapping"}
            if map_name and any(isinstance(item, dict) and item.get("name") == map_name
                                for item in before["maps"]):
                return {"ok": False, "code": "MAP_EXISTS", "error": "map_name already exists"}
            command = ["mapping", "start"]
            if map_name:
                command.append(map_name)
            if args.get("no_activate") is True:
                command.append("--no-activate")
            if args.get("no_rviz") is True:
                command.append("--no-rviz")
            result = self._run_drmap(command)
            if result.get("ok"):
                result.update(status="mapping", map_name=map_name or None)
                self._mapping_before = (self._valid_maps(before), self._active_map(before),
                                        args.get("no_activate") is True)
            return result
        if action == "stop_mapping":
            result = self._run_drmap(["mapping", "stop"])
            if result.get("ok"):
                before, self._mapping_before = self._mapping_before, None
                after = self._map_inventory()
                active = self._active_map(after)
                old_maps, previous, no_activate = before or (set(), None, False)
                created = sorted(self._valid_maps(after) - old_maps) if after and before else []
                name = created[0] if len(created) == 1 else None
                result = {"map_name": name, "saved": True if name else None,
                          "activated": active == name if name and active else None,
                          "active_map": active, "new_maps": created}
                if len(created) != 1:
                    result.update(ok=False, code="MAP_NOT_VERIFIED",
                                  error="建图已停止，未能确认唯一新地图，请执行 list_maps 核对")
                elif active != (previous if no_activate else name):
                    result.update(ok=False, code="MAP_NOT_VERIFIED",
                                  error="新地图已保存，但当前地图与预期不符，请执行 list_maps 核对")
                else:
                    result.update(ok=True, status="stopped",
                                  message="地图已保存，未请求激活" if no_activate else "地图已保存并激活")
                self._finish_mapping_tags(result)
            return result
        return None

    def _tags_or_navigation(self, action, args):
        epoch = self._cancel_epoch
        active = self._active_map(self._map_inventory())
        if active is None:
            return {"ok": False, "code": "MAP_UNAVAILABLE", "error": "no verified active map"}
        if action in self.TAG_ACTIONS and self._tag_load_error:
            return {"ok": False, "code": "PERSISTENCE_FAILED", "error": "cannot read tag storage"}
        tags = self._tags["maps"].get(active, {})
        if action == "list_tags":
            pose = None
            if tags and self.navigation and self._mapping_before is None:
                pose, _ = self._localization()
            entries = [self._tag_entry(name, tag, pose) for name, tag in sorted(tags.items())]
            if active == self.line_map and pose:
                for entry in entries:
                    entry["line_preview"] = self._tag_line_plan(pose, entry)
            summary = [{key: entry[key] for key in ("name", "distance", "bearing") if key in entry}
                       for entry in entries]
            return {"ok": True, "tag_count": len(entries), "tag_names": sorted(tags),
                    "map": active, "tag_summary": summary, "tags": entries}
        name = None
        if action in self.TAG_ACTIONS:
            name = args.get("tag_name" if action == "navigate_to_tag" else "name")
            if not isinstance(name, str) or not name.strip() or len(name.strip()) > 64:
                return {"ok": False, "code": "INVALID_ARGUMENT", "error": "name must be 1-64 characters"}
            name = name.strip()
            if action != "tag_place" and name not in tags:
                return {"ok": False, "code": "NOT_FOUND", "error": "tag not found", "map": active}
            if action == "tag_place" and name in tags and args.get("overwrite") is not True:
                return {"ok": False, "code": "TAG_EXISTS", "error": "set overwrite=true to replace this tag"}
        if action != "untag_place":
            pose, _ = self._localization()
            if pose is None:
                return {"ok": False, "code": "POSE_UNAVAILABLE",
                        "error": "check pose: require Location=0 and idle or successful relocation"}
        if action in {"tag_place", "untag_place"}:
            updated = tags.copy()
            if action == "tag_place":
                updated[name] = {**pose, "description": str(args.get("description") or ""), "updated_at": time.time()}
            else:
                del updated[name]
            if not self._commit_tags(active, {**self._tags["maps"], active: updated}):
                return {"ok": False, "code": "PERSISTENCE_FAILED", "error": "tag storage is not writable"}
            if action == "untag_place":
                return {"ok": True, "state": "untagged", "status": "deleted", "name": name, "map": active}
            return {"ok": True, "state": "tagged", "status": "tagged", "name": name,
                    "pose": self._public_pose(pose), "map": active, "tag": {"name": name, **updated[name]}}
        return self._send_navigation(action, args, epoch, tags.get(name), active)

    def _line_rest_stamp(self):
        """Return the receive time of a fresh stationary report, or fail closed."""
        try:
            snapshot = self.navigation.native.snapshot()
            times = snapshot["report_received_at"]
            reports = snapshot["reports"]
            motion_key, basic_key = "1048577:15728640", "1048676:15728640"
            motion = reports[motion_key]["PatrolDevice"]["Items"]["MotionStatus"]
            basic = reports[basic_key]["PatrolDevice"]["Items"]["BasicStatus"]
            now = time.monotonic()
            if (snapshot["connected"] is not True or not 0 <= now - times[motion_key] < .35
                    or not 0 <= now - times[basic_key] < 1.5):
                return None
            required = {"MotionState": 17, "Gait": 12290, "ControlUsageMode": 1,
                        "HES": 0, "Charge": 0, "OTAStatus": 0}
            if any(basic[k] != v for k, v in required.items()):
                return None
            vx, vy, w = (motion[k] for k in ("LinearX", "LinearY", "AngularZ"))
            if (all(type(v) in (int, float) and math.isfinite(v) for v in (vx, vy, w))
                    and math.hypot(vx, vy) < .07 and abs(w) < .07):
                return times[motion_key]
        except (AttributeError, KeyError, TypeError, ValueError, OSError, RuntimeError):
            return None
        return None

    def _stable_tag_samples(self, *, check_line=False):
        samples = []
        last_report = None
        for index in range(3):
            if index:
                time.sleep(.25)
            requested = time.monotonic()
            pose, _ = self._localization()
            if not pose or self.navigation.is_moving():
                return None
            if check_line:
                stamp = self._line_rest_stamp()
                if (stamp is None or (last_report is not None and stamp <= last_report)
                        or time.monotonic() - requested >= .5):
                    return None
                last_report = stamp
            for prev in samples:
                distance = math.hypot(pose["x"] - prev["x"], pose["y"] - prev["y"])
                turn = math.remainder(pose["yaw_degrees"] - prev["yaw_degrees"], 360)
                if distance > .05 or abs(turn) > 4:
                    return None
            samples.append(pose)
        return samples

    @staticmethod
    def _tag_line_plan(start, goal):
        """Preview heading changes for a single line, without asserting clearance."""
        if not all(type(goal.get(k)) in (int, float) and math.isfinite(goal[k])
                   for k in ("x", "y", "yaw_degrees")):
            return {"eligible": False, "reason": "INVALID_TAG"}
        dx, dy = goal["x"] - start["x"], goal["y"] - start["y"]
        distance = math.hypot(dx, dy)
        if not math.isfinite(distance) or not .5 - 1e-10 <= distance <= 1.9 + 1e-10:
            return {"eligible": False, "reason": "DISTANCE_OUT_OF_RANGE"}
        bearing = math.degrees(math.atan2(dy, dx))
        # A reverse leg points the nose away from the direction of travel.
        # Heading differences must wrap even when crossing +/-180 degrees.
        options = []
        for mode, heading in (("straight_forward", bearing), ("straight_reverse", bearing + 180)):
            entry = math.remainder(heading - start["yaw_degrees"], 360)
            exit_turn = math.remainder(goal["yaw_degrees"] - heading, 360)
            options.append((abs(entry) + abs(exit_turn), abs(entry), mode, entry, exit_turn))
        _, _, mode, entry, exit_turn = min(options)
        geometry = {"distance_m": round(distance, 4), "entry_turn_deg": round(entry, 3),
                    "exit_turn_deg": round(exit_turn, 3), "native_navigation": mode}
        # Test the raw values, not the rounded preview. A line with a large
        # initial or final correction is outside this single-leg trial.
        if max(abs(entry), abs(exit_turn)) > 40 + 1e-10:
            return {**geometry, "eligible": False, "reason": "TURN_OUT_OF_RANGE"}
        return {**geometry, "eligible": True}

    def _line_navigation_idle(self):
        """The local worker does not see tasks launched by another client."""
        try:
            state = self.navigation.dispatch("status", {})["PatrolDevice"]["Items"]
            return (type(state["Status"]) is int and state["Status"] == 0
                    and type(state["RemainingCnt"]) is int and state["RemainingCnt"] == 0
                    and type(state["ErrorCode"]) is int and state["ErrorCode"] in (0, 0x2300, 0x2302))
        except (KeyError, TypeError, ValueError, OSError, RuntimeError):
            return False

    def _prepare_tag_line(self, active, goal, samples):
        line_plan = None
        # Recompute on execution. A prior list_tags preview is never authorization.
        for sample in samples:
            candidate = self._tag_line_plan(sample, goal)
            if not candidate["eligible"]:
                return {"ok": False, "code": "LINE_NOT_ELIGIBLE", "line_plan": candidate,
                        "error": "目标超出直线试验范围，未发送导航任务。"}
            if line_plan and candidate["native_navigation"] != line_plan["native_navigation"]:
                return {"ok": False, "code": "UNSTABLE_START", "error": "Travel direction changed."}
            line_plan = candidate
        # A map lookup may take seconds. Compare the pose again
        # after it, and keep the cancellation epoch until dispatch.
        if self._active_map(self._map_inventory()) != active:
            return {"ok": False, "code": "MAP_CHANGED", "error": "Active map changed or unavailable."}
        checked = time.monotonic()
        if not self._line_navigation_idle():
            return {"ok": False, "code": "NAV_NOT_IDLE",
                    "error": "Cannot confirm that native navigation is idle."}
        latest, _ = self._localization()
        if (not latest or self._line_rest_stamp() is None or time.monotonic() - checked >= .5
                or any(math.hypot(latest["x"] - p["x"], latest["y"] - p["y"]) > .05
                       or abs(math.remainder(latest["yaw_degrees"] - p["yaw_degrees"], 360)) > 4
                       for p in samples)):
            return {"ok": False, "code": "UNSTABLE_START", "error": "Start changed before dispatch."}
        final = self._tag_line_plan(latest, goal)
        if not final["eligible"] or final["native_navigation"] != line_plan["native_navigation"]:
            return {"ok": False, "code": "UNSTABLE_START", "error": "Line changed before dispatch."}
        return final

    @staticmethod
    def _use_straight_reverse(start, goal):
        dx, dy = goal["x"] - start["x"], goal["y"] - start["y"]
        yaw = math.radians(start["yaw_degrees"])
        # Project the target onto the robot's rear and left axes.
        rear = -dx * math.cos(yaw) - dy * math.sin(yaw)
        lateral = abs(dy * math.cos(yaw) - dx * math.sin(yaw))
        off_rear = math.degrees(math.atan2(lateral, rear))
        turn = abs(math.remainder(goal["yaw_degrees"] - start["yaw_degrees"], 360))
        # Allow only floating-point roundoff at the inclusive boundaries.
        eps = 1e-10
        return (.5 - eps <= math.hypot(dx, dy) <= 1.3 + eps and
                off_rear <= 10 + eps and lateral <= .12 + eps and turn <= 15 + eps)

    def _send_navigation(self, action, args, epoch, tag, active):
        public_goal = action in {"navigate_to_tag", "navigate_to_pose"}
        if public_goal:
            canvas_map = args.get("map_name")
            if canvas_map is not None and (not isinstance(canvas_map, str) or
                                           (canvas_map.strip() and canvas_map.strip() != active)):
                return {"ok": False, "code": "INVALID_ARGUMENT",
                        "error": "navigation map_name must be empty or match the verified active map"}
            canvas_name = args.get("name")
            if canvas_name is not None and (not isinstance(canvas_name, str) or
                                            (canvas_name.strip() and
                                             (action != "navigate_to_tag" or
                                              canvas_name.strip() != args["tag_name"].strip()))):
                return {"ok": False, "code": "INVALID_ARGUMENT",
                        "error": "navigation name must be empty or match tag_name"}
            # Older canvases send the free-mode selector for tag goals too.
            unsupported = set(args) - set(self.ACTIONS[action][0]) - {"confirm",
                "_tool_name", "point_type", "map_name", "name", "mode"}
            if args.get("gait") == "navigation_flat":
                unsupported.discard("gait")
            if unsupported:
                return {"ok": False, "code": "INVALID_ARGUMENT",
                        "error": "unsupported navigation options: " + ", ".join(sorted(unsupported))}
            if action == "navigate_to_tag":
                if not all(k in tag for k in ("x", "y", "yaw_degrees")):
                    return {"ok": False, "code": "INVALID_TAG", "error": "tag is missing coordinates"}
                goal = {k: tag[k] for k in ("x", "y", "yaw_degrees")}
                goal["z"] = tag.get("z", 0)
            else:
                yaw = args.get("yaw", 0)
                if type(yaw) not in (int, float) or not math.isfinite(yaw):
                    return {"ok": False, "code": "INVALID_ARGUMENT", "error": "yaw must be finite radians"}
                goal = {"x": args.get("x"), "y": args.get("y"), "yaw_degrees": math.degrees(yaw)}
            if not all(type(v) in (int, float) and math.isfinite(v) for v in goal.values()):
                return {"ok": False, "code": "INVALID_ARGUMENT", "error": "missing or invalid target pose"}
            speed = args.get("speed", 0.5)
            mode = args.get("mode", 0)
            if type(speed) not in (int, float) or not 0.1 <= speed <= 1:
                return {"ok": False, "code": "INVALID_ARGUMENT", "error": "expected speed ratio 0.1–1.0"}
            if not ((type(mode) in (int, float) and mode == 0) or mode in ("0", "0.0")):
                return {"ok": False, "code": "INVALID_ARGUMENT", "error": "S10 supports free mode 0 only"}
            # Vendor Speed is not ordinal: 1=low, 0=normal, 2=high.
            native_mode = "autonomous"
            line_plan = None
            if action == "navigate_to_tag":
                use_line = active == self.line_map
                samples = self._stable_tag_samples(check_line=use_line)
                if not samples:
                    return {"ok": False, "code": "UNSTABLE_START",
                            "error": ("Check fresh localization and standstill in flat navigation mode."
                                      if use_line else "Check localization and wait for a stable pose.")}
                if use_line:
                    line_plan = self._prepare_tag_line(active, goal, samples)
                    if line_plan.get("ok") is False:
                        return line_plan
                    native_mode = line_plan["native_navigation"]
                elif self._use_straight_reverse(samples[-1], goal):
                    native_mode = "straight_reverse"
                # Keep named goals on low even when a saved canvas sends speed=1.
                level = 1
            else:
                level = 1 if speed <= 0.5 else 0 if speed < 0.7 else 2
            command = dict(goal, speed=level, autonomous=True, avoid_obstacles=True, confirm=args["confirm"])
            if native_mode != "autonomous":
                # One vendor goal, with stop-on-obstacle. Estimated turns are
                # not extra waypoints and are never retried in autonomous mode.
                command.update(reverse=native_mode == "straight_reverse", autonomous=False)
        else:
            speed = args.get("speed", 0)
            if type(speed) not in (int, float) or speed not in (0, 1, 2):
                return {"ok": False, "code": "INVALID_ARGUMENT", "error": "native speed must be 0, 1 or 2"}
            command = args
        # A stop during map lookup or pose polling must invalidate the pending goal.
        with self._dispatch_lock:
            if self._cancel_epoch != epoch:
                return {"ok": False, "code": "CANCELLED", "error": "navigation cancelled before dispatch"}
            result = self.navigation.dispatch("goal" if public_goal else action, command)
        if not public_goal or result.get("state") != "accepted":
            return result
        # Preserve the marked action_id object for response_sent() and the ACP barrier.
        target = self._public_pose(goal)
        result = {**result, "action": action, "status": "navigating"}
        if action == "navigate_to_tag":
            return {**result, "target": args["tag_name"].strip(), "pose": target,
                    "native_speed": command["speed"],
                    "native_navigation": native_mode,
                    **({"line_plan": line_plan} if line_plan else {})}
        return {**result, "target_pose": target}
