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

    ACTIONS = {
        "info": ([], "Report auto-detected local or external execution path."),
        "map_list": ([], "List robot maps using drmap JSON output."),
        "map_disk": ([], "Check free space on the robot map filesystem."),
        "mapping_status": ([], "Read mapping/localization service status and current mapping path."),
        "map_activate": (["confirm", "map_name"],
                         "Activate a newly created map using the documented mapping-result workflow."),
        "map_apply": (["confirm", "map_name"],
                      "Switch to an existing map and restart localization."),
        "mapping_start": (["confirm", "map_name", "no_activate", "no_rviz"],
                          "Start body mapping; closes localization. Before confirming, verify the robot is stationary and standing in normal/agile/basic gait, sensors are online, the area is static and within 50x50 m, and the planned route forms a loop."),
        "mapping_stop": (["confirm"], "Stop the active mapping session."),
        # Compatibility names used by Tianyi/G1 controlled_spatial cards.
        "start_mapping": (["map_name", "confirm", "no_activate", "no_rviz"], "Start mapping."),
        "stop_mapping": (["confirm"], "Stop mapping and save the map."),
        "list_maps": ([], "List saved maps."),
        "delete_map": (["map_name", "confirm"], "Delete a saved map."),
        "load_map": (["map_name", "confirm"], "Load an existing map."),
        "tag_place": (["name", "description", "overwrite"], "Save the localized pose on the active map. Set overwrite=true to replace an existing tag."),
        "untag_place": (["name", "confirm"], "Remove a named tag."),
        "list_tags": ([], "List named tags on the current map."),
        "navigate_to_tag": (["tag_name", "speed", "mode", "confirm"], "Navigate to a named tag."),
        "navigate_to_pose": (["x", "y", "yaw", "speed", "mode", "confirm"], "Navigate to a map pose; yaw is radians, matching G1/Tianyi."),
        "stop_nav": (["confirm"], "Stop and cancel navigation."),
        "status": ([], "Read native navigation status."),
        "cancel": (["confirm"], "Cancel the active native navigation task."),
        "pose": ([], "Read the current localized map pose."),
        "perception_status": ([], "Read native localization and obstacle status."),
        "localize": (["x", "y", "z", "yaw_degrees", "confirm"], "Initialize localization at a map pose."),
        "goal": (["x", "y", "z", "yaw_degrees", "point_type", "gait", "speed", "reverse", "avoid_obstacles", "autonomous", "confirm"], "Navigate to one map-coordinate goal."),
        "route": (["waypoints", "gait", "speed", "reverse", "avoid_obstacles", "autonomous", "confirm"], "Navigate through a sequence of map-coordinate waypoints."),
    }
    CONFIRM_ACTIONS = {"cancel", "map_activate", "map_apply", "mapping_start", "mapping_stop", "map_delete",
                       "localize", "goal", "route", "untag_place", "navigate_to_tag", "navigate_to_pose"}
    TAG_ACTIONS = {"tag_place", "list_tags", "untag_place", "navigate_to_tag"}
    GOAL_ACTIONS = {"goal", "route", "navigate_to_tag", "navigate_to_pose"}

    def __init__(self, config, navigation=None):
        self.navigation = navigation
        spatial = config.get("controlled_spatial", {})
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
                      "山猫 S10 本体建图、地图管理、定位、打点和导航。请在定位正常后打点或导航。建图建议限于 50m×50m；开始前需确认机器人静止站立并处于常规模式-敏捷-基础步态、雷达无遮挡、IMU/雷达在线、环境静态且路线规划为闭环。激活/切换地图会重启定位；启动/停止建图也会切换 mapping/localization 服务，均需显式 confirm=true。",
                      action_schema(self.ACTIONS, {
                          "confirm": {"type": "boolean", "description": "Required true for map activation/application, mapping start/stop and navigation including cancel/stop_nav. For mapping start, confirms the documented robot posture/mode, sensor, environment, area-size, and loop-route preconditions."},
                          "map_name": {"type": "string", "description": "Optional map name; drmap appends a timestamp."},
                          "no_activate": {"type": "boolean", "description": "Create the map without activating it for localization/navigation."},
                          "no_rviz": {"type": "boolean", "description": "Disable RViz when running headless or remotely."},
                          "x": {"type": "number"}, "y": {"type": "number"},
                          "z": {"type": "number", "default": 0},
                          "yaw": {"type": "number", "description": "Target yaw in radians for navigate_to_pose."},
                          "yaw_degrees": {"type": "number", "description": "Map-frame target yaw in degrees."},
                          "point_type": {"type": "integer", "enum": [0, 1, 2, 3, 4], "default": 1},
                          "gait": {"type": "string", "enum": ["navigation_flat", "navigation_stairs"], "default": "navigation_flat"},
                          "speed": {"type": "number", "minimum": 0.2, "maximum": 0.8, "default": 0.5},
                          "reverse": {"type": "boolean", "default": False},
                          "avoid_obstacles": {"type": "boolean", "default": True},
                          "autonomous": {"type": "boolean", "default": False},
                          "waypoints": {"type": "array", "minItems": 1, "maxItems": 64,
                                         "items": {"type": "object"}},
                          "overwrite": {"type": "boolean", "default": False},
                          "name": {"type": "string"}, "description": {"type": "string"},
                          "tag_name": {"type": "string"}, "mode": {"type": "integer", "enum": [0, 1]},
                          "fail_retry_count": {"type": "integer", "default": 3},
                          "acceptable_precision": {"type": "number", "default": 0.18},
                          "strategy": {"type": "string", "default": "default"},
                          "ignore_dynamic_obstacles": {"type": "boolean", "default": True},
                          "precise": {"type": "boolean", "default": False},
                          "stall_timeout": {"type": "number", "default": 90},
                      }))
        result["inputSchema"]["x-is-dangerous"] = True
        result["inputSchema"]["x-resource"] = "map"
        if self.navigation is not None:
            result["inputSchema"]["x-resource"] = ["base", "map"]
            result["inputSchema"]["x-completion"] = {
                "actions": ["goal", "route", "navigate_to_tag", "navigate_to_pose"],
                "timeout": self._navigation_timeout,
            }
            result["inputSchema"]["x-hooks"] = {
                "on_interrupt_motion": {"action": "cancel", "params": {"confirm": True}},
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

    def _commit_tags(self, name, tags):
        # Publish changes to readers only after the atomic file replacement succeeds.
        data = {"active_map": name, "maps": {**self._tags["maps"], name: tags}}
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

    def _localized_pose(self):
        try:
            items = self.navigation.dispatch("pose", {})["PatrolDevice"]["Items"]
            # S10 localization protocol: Location=1 means lost even when XYZ is populated.
            if (type(items["Location"]) is not int or items["Location"] != 0
                    or type(items.get("Relocation")) is not int or items["Relocation"] not in (1, 2)):
                return None
            pose = {"x": items["PosX"], "y": items["PosY"], "z": items.get("PosZ", 0),
                    "yaw_degrees": items["YawDegrees"]}
            if all(type(v) in (int, float) and math.isfinite(v) for v in pose.values()):
                return pose
        except (KeyError, TypeError, ValueError, OverflowError, OSError):
            pass
        return None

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

    def _run_command(self, command, *, parse_json=False):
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
            result = subprocess.run(argv, capture_output=True, text=True, timeout=self.timeout,
                                    check=False, env=env)
        except (OSError, subprocess.TimeoutExpired) as exc:
            return {"ok": False, "code": "EXECUTION_FAILED", "error": str(exc), "mode": self.mode}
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
        aliases = {"start_mapping": "mapping_start", "stop_mapping": "mapping_stop",
                   "list_maps": "map_list", "load_map": "map_apply", "delete_map": "map_delete",
                   "stop_nav": "cancel"}
        action = aliases.get(action, action)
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
        if action in {"cancel", "pose", "status", "perception_status"}:
            if self.navigation is None:
                return {"ok": False, "code": "UNAVAILABLE", "error": "native navigation is unavailable"}
            if action == "cancel":
                with self._dispatch_lock:
                    self._cancel_epoch += 1
                    return self.navigation.dispatch(action, args)
            return self.navigation.dispatch(action, args)
        if action == "info":
            return {"state": "ready", "mode": self.mode,
                    "deployment": "aos" if self.control_local else "external",
                    "management_host": self.host,
                    "ssh_host": self.host if self.mode == "ssh" else None,
                    "directory": self.directory}
        if action == "map_list":
            return self._run_drmap(["--format", "json", "map", "list"])
        if action == "map_disk":
            return self._run_drmap(["map", "disk"])
        if action == "mapping_status":
            return self._mapping_status()
        if action not in self.CONFIRM_ACTIONS | self.TAG_ACTIONS:
            return None
        if not self._spatial_lock.acquire(blocking=False):
            return {"ok": False, "code": "BUSY", "error": "another spatial operation is in progress"}
        try:
            return self._dispatch_spatial(action, args)
        finally:
            self._spatial_lock.release()

    def _dispatch_spatial(self, action, args):
        if action in self.GOAL_ACTIONS | {"tag_place", "localize"} and self.navigation is None:
            return {"ok": False, "code": "UNAVAILABLE", "error": "native navigation is unavailable"}
        if (action not in {"list_tags", "untag_place", "mapping_stop"}
                and self.navigation and self.navigation.is_moving()):
            return {"ok": False, "code": "ACTION_IN_PROGRESS", "error": "navigation is busy"}
        if self._mapping_before is not None and action not in {"mapping_stop", "list_tags"}:
            return {"ok": False, "code": "MAPPING_ACTIVE", "error": "stop mapping first"}
        if action == "localize":
            values = [args.get("x"), args.get("y"), args.get("z", 0), args.get("yaw_degrees")]
            if not all(type(v) in (int, float) and math.isfinite(v) for v in values):
                return {"ok": False, "code": "INVALID_ARGUMENT", "error": "expected finite coordinates and yaw_degrees"}
            return self.navigation.dispatch(action, args)
        if action in self.TAG_ACTIONS | self.GOAL_ACTIONS:
            return self._tags_or_navigation(action, args)
        if action in {"map_activate", "map_apply", "map_delete"}:
            name = args.get("map_name")
            if (not isinstance(name, str) or not name.strip() or name.strip().startswith("-")
                    or len(name) > 64 or not name.isprintable()):
                return {"ok": False, "code": "INVALID_ARGUMENT", "error": "invalid map_name"}
            name = name.strip()
            if action == "map_delete":
                inventory = self._map_inventory()
                if not self._active_map(inventory) or name == inventory["active_map"]:
                    return {"ok": False, "code": "MAP_UNAVAILABLE", "error": "cannot verify inactive map"}
                return self._run_drmap(["map", "delete", name])
            if action == "map_activate":
                result = self._run_drmap(["map", "activate", name])
            else:
                command = "cd -- {} && drmap map apply {} && systemctl restart localization.service".format(
                    shlex.quote(self.directory), shlex.quote(name))
                result = self._run_command(command)
            if result.get("ok"):
                active = self._active_map(self._map_inventory())
                result["active_map"] = active
                if active != name:
                    result.update(ok=False, code="MAP_NOT_VERIFIED",
                                  error="map command ran but the requested map is not confirmed active")
            return result
        if action == "mapping_start":
            map_name = args.get("map_name")
            if map_name is not None and (not isinstance(map_name, str) or
                                         not map_name.strip() or map_name.strip().startswith("-") or
                                         len(map_name) > 64 or not map_name.isprintable()):
                return {"ok": False, "code": "INVALID_ARGUMENT",
                        "error": "map_name must be 1-64 printable characters"}
            command = ["mapping", "start"]
            if map_name:
                command.append(map_name.strip())
            if args.get("no_activate") is True:
                command.append("--no-activate")
            if args.get("no_rviz") is True:
                command.append("--no-rviz")
            before = self._map_inventory()
            if before is None:
                return {"ok": False, "code": "MAP_UNAVAILABLE", "error": "cannot read maps before mapping"}
            result = self._run_drmap(command)
            if result.get("ok"):
                self._mapping_before = (self._valid_maps(before), self._active_map(before),
                                        args.get("no_activate") is True)
            return result
        if action == "mapping_stop":
            result = self._run_drmap(["mapping", "stop"])
            if result.get("ok"):
                before, self._mapping_before = self._mapping_before, None
                after = self._map_inventory()
                result["active_map"] = self._active_map(after)
                old_maps, previous, no_activate = before or (set(), None, False)
                created = sorted(self._valid_maps(after) - old_maps) if after and before else []
                result["new_maps"] = created
                if len(created) != 1:
                    result.update(ok=False, code="MAP_NOT_VERIFIED",
                                  error="mapping stopped, check map_list for the saved map before continuing")
                elif result["active_map"] != (previous if no_activate else created[0]):
                    result.update(ok=False, code="MAP_NOT_VERIFIED",
                                  error="map created but the active map differs from the expected map")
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
            return {"ok": True, "map": active, "tags": [
                {**tag, "name": name} for name, tag in sorted(tags.items())]}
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
            pose = self._localized_pose()
            if pose is None:
                return {"ok": False, "code": "POSE_UNAVAILABLE",
                        "error": "check pose: require Location=0 and idle or successful relocation"}
        if action in {"tag_place", "untag_place"}:
            updated = tags.copy()
            if action == "tag_place":
                updated[name] = {**pose, "description": str(args.get("description") or ""), "updated_at": time.time()}
            else:
                del updated[name]
            if not self._commit_tags(active, updated):
                return {"ok": False, "code": "PERSISTENCE_FAILED", "error": "tag storage is not writable"}
            if action == "untag_place":
                return {"ok": True, "state": "untagged", "name": name, "map": active}
            return {"ok": True, "state": "tagged", "map": active, "tag": {"name": name, **updated[name]}}
        return self._send_navigation(action, args, epoch, tags.get(name))

    def _send_navigation(self, action, args, epoch, tag):
        if action in {"navigate_to_tag", "navigate_to_pose"}:
            args = {k: args[k] for k in self.ACTIONS[action][0] if k in args}
            if action == "navigate_to_tag":
                if not all(k in tag for k in ("x", "y", "yaw_degrees")):
                    return {"ok": False, "code": "INVALID_TAG", "error": "tag is missing coordinates"}
                args.update(x=tag["x"], y=tag["y"], z=tag.get("z", 0), yaw_degrees=tag["yaw_degrees"])
            else:
                yaw = args.get("yaw", 0)
                if type(yaw) not in (int, float) or not math.isfinite(yaw):
                    return {"ok": False, "code": "INVALID_ARGUMENT", "error": "yaw must be finite radians"}
                args["yaw_degrees"] = math.degrees(yaw)
            speed = args.get("speed", 0.5)
            mode = args.get("mode", 0)
            if (type(speed) not in (int, float) or not 0.2 <= speed <= 0.8
                    or type(mode) is not int or mode not in (0, 1)):
                return {"ok": False, "code": "INVALID_ARGUMENT", "error": "invalid speed or mode"}
            args["speed"] = 0 if speed < 0.4 else 1 if speed < 0.7 else 2
            args["avoid_obstacles"] = mode != 1
            action = "goal"
        # A stop during map lookup or pose polling must invalidate the pending goal.
        with self._dispatch_lock:
            if self._cancel_epoch != epoch:
                return {"ok": False, "code": "CANCELLED", "error": "navigation cancelled before dispatch"}
            return self.navigation.dispatch(action, args)
