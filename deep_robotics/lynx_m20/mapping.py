"""Explicitly configured M20 Pro manual SLAM session on the NOS host."""
from __future__ import annotations

import ipaddress
import json
import math
import re
import shlex
import subprocess
import threading
import time
from pathlib import PurePosixPath

from common.vendor_runtime import action_schema, tool

NAME = re.compile(r"[A-Za-z0-9][A-Za-z0-9_-]{0,47}\Z")
MAP_DIR = re.compile(r"[A-Za-z0-9][A-Za-z0-9_-]{0,63}\Z")


def validate_map_dir(name):
    if not isinstance(name, str) or not MAP_DIR.fullmatch(name) or name == "active":
        raise ValueError("choose a valid map_name from list_maps")


# Fixed script: no caller supplied shell expressions, no map contents or secrets.
STATUS = r"""
import json, os, pathlib, subprocess
root = pathlib.Path('/var/opt/robot/data/maps')
def service(name):
    p = subprocess.run(['systemctl', 'show', '-p', 'ActiveState', '--value', name],
                       capture_output=True, text=True, timeout=5)
    if p.returncode or not p.stdout.strip():
        raise RuntimeError('service unavailable')
    return p.stdout.strip()
active = root / 'active'
resolved = active.resolve() if active.is_symlink() else None
maps = {}
for p in root.iterdir():
    if p.is_symlink() or not p.is_dir():
        continue
    maps[p.name] = all((p / n).is_file() and (p / n).stat().st_size > 0
                      for n in ('full_cloud.pcd', 'occ_grid.pgm', 'occ_grid.yaml'))
print(json.dumps({'mapping':service('mapping.service'),
                  'localization':service('localization.service'),
                  'active_map':resolved.name if resolved and resolved.parent == root else None,
                  'maps':maps}))
"""


def native_code(value):
    if type(value) is int:
        return value
    if type(value) is str:
        return int(value, 16 if value.lower().startswith("0x") else 10)
    raise ValueError("invalid native status value")


class NosMappingBackend:
    """Dedicated key and pinned known_hosts mounted by the operator, never passwords."""
    def __init__(self, config):
        address = ipaddress.IPv4Address(config.get("host", "10.21.31.106"))
        if str(address) not in ("10.21.31.106", "10.21.33.106"):
            raise ValueError("mapping host must be the M20 NOS address")
        user = config.get("user", "user")
        if not isinstance(user, str) or not re.fullmatch(r"[a-z_][a-z0-9_-]{0,31}", user):
            raise ValueError("invalid NOS user")
        def path(field):
            v = config.get(field)
            if not isinstance(v, str) or not PurePosixPath(v).is_absolute() or "\n" in v or "\r" in v:
                raise ValueError(f"absolute {field} mount path required")
            return v
        self.ssh = [
            "ssh", "-F", "/dev/null", "-n", "-T",
            "-o", "BatchMode=yes", "-o", "IdentitiesOnly=yes",
            "-o", "StrictHostKeyChecking=yes", "-o", "GlobalKnownHostsFile=/dev/null",
            "-o", "UserKnownHostsFile=" + path("known_hosts"),
            "-o", "ConnectTimeout=5", "-o", "ServerAliveInterval=5",
            "-o", "ServerAliveCountMax=2", "-i", path("identity_file"),
            f"{user}@{address}",
        ]

    def run(self, argv, timeout):
        return self._execute(shlex.join(argv), timeout)

    def _execute(self, command, timeout):
        result = subprocess.run([*self.ssh, command], capture_output=True,
                                text=True, timeout=timeout, check=False)
        if result.returncode:
            # Do not echo remote stderr/path details or private key information.
            raise RuntimeError(f"NOS command failed ({result.returncode})")
        return result.stdout

    def status(self):
        data = json.loads(self.run(["python3", "-c", STATUS], 15))
        if (not isinstance(data, dict) or data.get("mapping") not in
                ("active", "inactive", "activating", "deactivating", "failed")
                or data.get("localization") not in
                ("active", "inactive", "activating", "deactivating", "failed")
                or not isinstance(data.get("maps"), dict)
                or any(type(k) is not str or type(v) is not bool for k, v in data["maps"].items())
                or (data.get("active_map") is not None and data["active_map"] not in data["maps"])):
            raise RuntimeError("invalid NOS status")
        return data

    def begin(self, name, activate):
        if not isinstance(name, str) or not NAME.fullmatch(name) or type(activate) is not bool:
            raise ValueError("invalid mapping arguments")
        # This is the legacy M20/M20 Pro CLI, NOT the M20s subcommand syntax.
        args = ["sudo", "-n", "drmap", "mapping", "-n", name, "-s"]
        if not activate:
            args.append("-b")
        self.run(args, 60)

    def switch_map(self, name):
        validate_map_dir(name)
        apply = shlex.join(["sudo", "-n", "drmap", "apply", name])
        self._execute("cd /var/opt/robot/data/maps && " + apply +
                      " && sudo -n systemctl restart localization.service", 120)

    def save(self):
        self.run(["sudo", "-n", "drmap", "stop_mapping"], 180)


class M20MappingPlugin:
    def __init__(self, nodes, config, backend=None):
        self.nodes = nodes
        self.backend = backend or NosMappingBackend(config)
        self.lock = threading.RLock()
        self.session = None
        self.pending_switch = None

    def get_tool(self):
        return tool("map_building", "actuator",
                    "M20 Pro 手动建图、保存、查询与切换历史地图；不发送移动或导航指令",
                    action_schema({
                        "begin": (["name", "activate", "operator_confirmed"],
                                  "启动建图；现场遥控器人工行走，明确选择是否激活新地图"),
                        "save": (["operator_confirmed"], "人工走完并静止后保存本次地图"),
                        "switch_map": (["map_name", "operator_confirmed"],
                                       "现场确认后切换完整地图并重启定位，需重新核实定位"),
                        "list_maps": ([], "列出地图、文件检查结果和当前激活地图"),
                        "status": ([], "读取 NOS 建图、定位服务、地图与本次会话状态"),
                    }, {
                        "name": {"type": "string", "pattern": "^[A-Za-z0-9][A-Za-z0-9_-]{0,47}$", "maxLength": 48},
                        "map_name": {"type": "string", "maxLength": 64,
                                     "pattern": "^[A-Za-z0-9][A-Za-z0-9_-]{0,63}$",
                                     "description": "list_maps 返回的完整目录名，包含日期时间"},
                        "activate": {"type": "boolean", "default": False},
                        "operator_confirmed": {"type": "boolean", "default": False},
                    }))

    def start(self):
        pass

    def stop(self):
        # Never implicitly save or terminate an externally managed mapping run.
        pass

    def guard(self, *, starting=False):
        now = time.monotonic()
        def push(cmd):
            t, payload = self.nodes.native.report(1002, cmd)
            if t is None or not 0 <= now - t <= 3:
                raise ValueError("fresh native status required")
            body = payload["PatrolDevice"]
            if (body["Type"], body["Command"]) != (1002, cmd):
                raise ValueError("invalid native status")
            return body["Items"]
        basic = push(6)["BasicStatus"]
        if (basic.get("Version") != "PRO" or any(native_code(basic[k]) != expected
                for k, expected in {"MotionState":17, "Charge":0, "Sleep":0,
                                    "HES":0, "ControlUsageMode":0}.items())):
            raise ValueError("awake standing normal-mode M20 Pro required")
        if starting and native_code(push(7)["NavStatus"]["Status"]) != 0:
            raise ValueError("navigation task must be idle")
        with self.nodes.lock:
            stamp = self.nodes._received_at.get("motion_info")
            data = self.nodes.values.get("motion_info", {}).get("data", {})
            if stamp is None or not 0 <= time.monotonic() - stamp <= 0.5:
                raise ValueError("fresh motion telemetry required")
            rates = [data.get(k) for k in ("vel_x", "vel_y", "vel_yaw")]
            if any(type(v) not in (float, int) or not math.isfinite(v) or abs(v) >= 0.05 for v in rates):
                raise ValueError("robot must be stationary")

    def status(self):
        data = self.backend.status()
        result = dict(data)
        if self.pending_switch is not None:
            result.update(state="unconfirmed", requested_map=self.pending_switch)
            return result
        if self.session is None:
            result["state"] = "external_mapping" if data["mapping"] == "active" else "idle"
            return result
        session = self.session
        candidates = [n for n in data["maps"] if n not in session["before"]
                      and n.startswith(session["name"] + "-")]
        result.update(name=session["name"], requested_activate=session["activate"],
                      new_maps=candidates)
        if data["mapping"] == "active":
            result["state"] = "mapping" if len(candidates) == 1 else "unconfirmed"
        elif (data["mapping"] == "inactive" and data["localization"] == "active"
              and len(candidates) == 1 and data["maps"][candidates[0]]
              and ((session["activate"] and data["active_map"] == candidates[0])
                   or (not session["activate"] and data["active_map"] == session["previous_active"]))):
            result.update(state="saved", saved_map=candidates[0])
        else:
            result["state"] = "unconfirmed"
        return result

    def _switch_map(self, name):
        validate_map_dir(name)
        before = self.status()
        if (before["state"] not in ("idle", "saved") or before["mapping"] != "inactive"
                or before["localization"] != "active"):
            raise ValueError("switch requires idle mapping and active localization")
        if before["maps"].get(name) is not True:
            raise ValueError("map missing or incomplete")
        self.guard(starting=True)
        if before["active_map"] == name:
            return dict(before, state="already_active")

        # A lost SSH reply can mean apply succeeded but restart did not.
        # Keep the interlock until both commands and the readback succeed.
        self.pending_switch = name
        self.backend.switch_map(name)
        after = self.status()
        if (after["mapping"] != "inactive" or after["localization"] != "active"
                or after["active_map"] != name or after["maps"].get(name) is not True):
            return after
        self.pending_switch = None
        self.session = None  # A saved session describes the previous activation.
        return dict(after, state="switched", previous_map=before["active_map"])

    def require_navigation_idle(self):
        state = self.status()
        if state["mapping"] != "inactive" or state["state"] not in ("idle", "saved"):
            raise ValueError("mapping is active or unconfirmed")

    def dispatch(self, action, args):
        with self.lock:
            if action in ("info", "start"):
                return {"state": "ready", "manual_mapping": True}
            if action == "stop":
                return {"state": "idle", "mapping_not_stopped": True}
            if action in ("status", "list_maps"):
                return self.status()
            if action not in ("begin", "save", "switch_map"):
                raise ValueError("unsupported map action")
            if args.get("operator_confirmed") is not True:
                raise ValueError("on-site operator confirmation required")
            if action == "switch_map":
                return self._switch_map(args.get("map_name"))
            if action == "begin":
                name, activate = args.get("name"), args.get("activate")
                if not isinstance(name, str) or not NAME.fullmatch(name) or type(activate) is not bool:
                    raise ValueError("name and explicit activation choice required")
                old = self.status()
                if old["state"] not in ("idle", "saved") or old["mapping"] != "inactive":
                    raise ValueError("mapping service not idle or unresolved session")
                self.guard(starting=True)
                if any(n == name or n.startswith(name + "-") for n in old["maps"]):
                    raise ValueError("map name already exists; choose a new name")
                self.session = {"name": name, "activate": activate, "before": set(old["maps"]),
                                "previous_active": old["active_map"]}
                # A transport failure is ambiguous: preserve ownership, never auto-retry.
                self.backend.begin(name, activate)
                return self.status()
            current = self.status()
            if current["state"] != "mapping":
                raise ValueError("no confirmed owned mapping session to save")
            self.guard()
            self.backend.save()
            return self.status()
