#!/usr/bin/env python3
"""x-humanoid/omni/main.py — X-humanoid Omni (Omni-Ultra 21-DOF) driver bundle entry point.

Loads plugins from config.yaml and exposes them as an MCP HTTP server (JSON-RPC 2.0
over POST /mcp + file uploads over POST /file/upload). Bridges Omni's host ROS 2
stack (domain 0, 127.0.0.1) to Phanthy Motus Agent Core (domain 42, 127.0.0.1).
"""
from __future__ import annotations

import pathlib as _pathlib
import sys as _sys


def _ensure_repo_root() -> None:
    root = str(_pathlib.Path(__file__).resolve().parents[2])
    if root not in _sys.path:
        _sys.path.insert(0, root)


# Install atomic line writer before anything prints so Docker logs stay valid.
try:
    from common import logsafe
    logsafe.install()
except ImportError as _e:
    _ensure_repo_root()
    try:
        from common import logsafe
        logsafe.install()
    except ImportError:
        _sys.stderr.write(f"[bundle] logsafe unavailable ({_e}); stdout unprotected\n")

import json
import os
import re
import signal
import socket
import ssl
import sys
import threading
import time
import urllib.request
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
from typing import Any

import yaml

try:
    from common import lifecycle as _lifecycle
except ImportError:
    _ensure_repo_root()
    from common import lifecycle as _lifecycle


# ── Config ────────────────────────────────────────────────────────────────────

_ALLOWED_MCP_HOSTS = frozenset({"127.0.0.1", "::1", "localhost"})


def _load_config() -> dict:
    config_path = os.environ.get("CONFIG_PATH", str(Path(__file__).parent / "config.yaml"))
    with open(config_path, encoding="utf-8") as f:
        return yaml.safe_load(f) or {}


def _load_driver_id() -> str:
    """Read bundle id from driver.yaml so registration cannot drift from manifest."""
    driver_path = Path(__file__).parent / "driver.yaml"
    try:
        meta = yaml.safe_load(driver_path.read_text(encoding="utf-8")) or {}
        driver_id = str(meta.get("id", "")).strip()
        if driver_id:
            return driver_id
    except Exception:
        pass
    return "omni-driver"


def _resolve_mcp_host(cfg: dict) -> str:
    """Enforce loopback-only MCP bind host so unauthenticated motion/config APIs never expose on LAN."""
    host = str((cfg or {}).get("mcp_host", "127.0.0.1")).strip() or "127.0.0.1"
    if host not in _ALLOWED_MCP_HOSTS:
        raise ValueError(
            f"Refusing non-loopback mcp_host={host!r}; Omni MCP endpoint must bind loopback only "
            f"({', '.join(sorted(_ALLOWED_MCP_HOSTS))})."
        )
    return host


def _resolve_namespace(cfg: dict) -> str:
    ns = str(cfg.get("ros_namespace", "")).strip()
    if ns:
        return re.sub(r"[^a-zA-Z0-9_]", "_", ns)
    return re.sub(r"[^a-zA-Z0-9_]", "_", socket.gethostname())


# ── Bundle ────────────────────────────────────────────────────────────────────

class OmniDeviceBundle:
    """Aggregates all enabled Omni plugins and dispatches MCP tool calls."""

    def __init__(
        self,
        cfg: dict,
        namespace: str,
        ros2: Any = None,
        *,
        hub: Any = None,
        motion_backend: Any = None,
    ):
        self._cfg = dict(cfg or {})
        self._namespace = namespace
        self._ros2 = ros2
        self._plugins: list[Any] = []

        plugins_cfg = self._cfg.get("plugins", {})
        state_cfg = plugins_cfg.get("state", {})
        loco_state_cfg = plugins_cfg.get("loco_state", {})
        loco_cfg = plugins_cfg.get("loco", {})

        from omni_state import OmniTelemetryHub
        self._hub = hub or OmniTelemetryHub(
            ros2,
            status_topic=str(loco_state_cfg.get("status_topic", "/hric/motion/status")),
            tilt_warn_deg=float(state_cfg.get("tilt_warn_deg", 20.0)),
            fallen_deg=float(state_cfg.get("fallen_deg", 45.0)),
        )

        from loco import OmniMotionBackend
        self._motion_backend = motion_backend or OmniMotionBackend(
            ros2,
            cmd_vel_topic=str(loco_cfg.get("cmd_vel_topic", "/hric/robot/cmd_vel")),
            set_mode_service=str(loco_cfg.get("set_mode_service", "/hric/motion/set_motion_mode")),
            sbus_topic=str(loco_cfg.get("sbus_topic", "/sbus_data/event")),
            service_timeout_s=float(loco_cfg.get("service_call_timeout_s", 3.0)),
        )

        if state_cfg.get("enabled", True):
            from omni_state import StatePlugin
            self._plugins.append(StatePlugin(state_cfg, namespace, ros2, self._hub))
            print("[bundle] StatePlugin loaded", flush=True)

        if loco_state_cfg.get("enabled", True):
            from omni_state import LocoStatePlugin
            self._plugins.append(LocoStatePlugin(loco_state_cfg, namespace, ros2, self._hub))
            print("[bundle] LocoStatePlugin loaded", flush=True)

        loco_plugin = None
        if loco_cfg.get("enabled", True):
            from loco import LocoPlugin
            loco_plugin = LocoPlugin(loco_cfg, namespace, self._hub, self._motion_backend)
            self._plugins.append(loco_plugin)
            print("[bundle] LocoPlugin (loco + switch_mode) loaded", flush=True)

        loco_servo_plugin = None
        if plugins_cfg.get("loco_servo", {}).get("enabled", True):
            from loco_servo import OmniLocoServoPlugin
            loco_servo_plugin = OmniLocoServoPlugin(
                plugins_cfg["loco_servo"],
                namespace,
                ros2,
                self._hub,
                self._motion_backend,
                can_start=loco_plugin.is_base_available if loco_plugin else None,
            )
            if loco_plugin is not None:
                loco_plugin.set_loco_servo(loco_servo_plugin)
            self._plugins.append(loco_servo_plugin)
            print("[bundle] OmniLocoServoPlugin loaded (dry_run default)", flush=True)

        if plugins_cfg.get("speaker", {}).get("enabled", False):
            from audio_devices import SpeakerPlugin
            self._plugins.append(SpeakerPlugin(plugins_cfg["speaker"], namespace, ros2))
            print("[bundle] SpeakerPlugin loaded", flush=True)

        if plugins_cfg.get("lidar", {}).get("enabled", True):
            from omni_state import LidarPlugin
            self._plugins.append(LidarPlugin(plugins_cfg["lidar"], namespace, ros2))
            print("[bundle] LidarPlugin loaded", flush=True)

        if plugins_cfg.get("camera", {}).get("enabled", False):
            from camera import CameraPlugin
            self._plugins.append(CameraPlugin(plugins_cfg["camera"], namespace, ros2))
            print("[bundle] CameraPlugin (camera_rgb + camera_depth) loaded", flush=True)

        if plugins_cfg.get("ext_mic", {}).get("enabled", True):
            from ext_devices import ExtMicPlugin
            self._plugins.append(ExtMicPlugin(plugins_cfg["ext_mic"], namespace, ros2))
            print("[bundle] ExtMicPlugin loaded (multiInstance)", flush=True)

        if plugins_cfg.get("ext_camera", {}).get("enabled", True):
            from ext_devices import ExtCameraPlugin
            self._plugins.append(ExtCameraPlugin(plugins_cfg["ext_camera"], namespace, ros2))
            print("[bundle] ExtCameraPlugin loaded (multiInstance)", flush=True)

        # Static tool-name -> (plugin, tool_type) index so dispatch() is O(1)
        # without rebuilding tool schema dicts on every call.
        self._tool_index: dict[str, tuple[Any, str]] = {}
        for plugin in self._plugins:
            plugin_tools = plugin.get_tools() if hasattr(plugin, "get_tools") else [plugin.get_tool()]
            for tool_def in plugin_tools:
                self._tool_index[tool_def["name"]] = (plugin, tool_def["type"])

    @property
    def hub(self) -> Any:
        return self._hub

    def start_all(self) -> None:
        self._hub.start()
        for i, plugin in enumerate(self._plugins):
            try:
                plugin.start()
            except Exception as exc:
                print(f"[bundle] Plugin {i} ({type(plugin).__name__}) start() failed: {exc}", flush=True)
        print(f"[bundle] All {len(self._plugins)} plugins started", flush=True)

    def stop_all(self) -> None:
        # Stop motion actuators (STOP_PRIORITY=0) first before tearing down telemetry hub
        ordered = sorted(self._plugins, key=lambda p: getattr(p, "STOP_PRIORITY", 10))
        for plugin in ordered:
            try:
                plugin.stop()
            except Exception as exc:
                print(f"[bundle] {type(plugin).__name__}.stop() error: {exc}", flush=True)
        try:
            self._hub.stop()
        except Exception:
            pass
        print("[bundle] All plugins stopped", flush=True)

    def get_all_tools(self) -> list[dict]:
        tools: list[dict] = []
        for plugin in self._plugins:
            if hasattr(plugin, "get_tools"):
                tools.extend(plugin.get_tools())
            else:
                tools.append(plugin.get_tool())
        return tools

    def dispatch(self, tool_name: str, args: dict) -> dict | None:
        entry = self._tool_index.get(tool_name)
        if entry is None:
            return None
        plugin, tool_type = entry
        call_args = dict(args or {})
        if tool_type == "resource":
            return plugin.dispatch(tool_name, call_args)
        action = call_args.pop("action", tool_name)
        call_args["_tool_name"] = tool_name
        result = plugin.dispatch(action, call_args)
        if action in _lifecycle.LIFECYCLE_ACTIONS and _lifecycle.is_declined(result):
            return _lifecycle.reply(action)
        return result


# ── MCP HTTP Server ───────────────────────────────────────────────────────────

_bundle: OmniDeviceBundle | None = None


def make_handler():
    class Handler(BaseHTTPRequestHandler):
        def log_message(self, fmt, *args):
            msg = fmt % args
            if '"POST /mcp' in msg and "200" in msg:
                return
            safe = msg.encode("unicode_escape").decode("ascii")[:200]
            print(f"[mcp] {self.address_string()} {safe}", flush=True)

        def _send(self, status: int, body: str):
            encoded = body.encode("utf-8")
            self.send_response(status)
            self.send_header("Content-Type", "application/json")
            self.send_header("Content-Length", str(len(encoded)))
            self.end_headers()
            self.wfile.write(encoded)

        def do_GET(self):
            if self.headers.get("Origin"):
                self._send(403, json.dumps({"error": "Cross-origin browser requests are forbidden"}))
                return
            self._send(404, json.dumps({"error": "Not found"}))

        def do_OPTIONS(self):
            # MCP endpoint is strictly server-to-server (Agent Core on loopback); never emit CORS.
            self._send(405, json.dumps({"error": "Method not allowed"}))

        def do_POST(self):
            # Must run before rfile.read(...) and before any self.path check.
            # Imported inside do_POST so AST-lifted tests remain self-contained.
            try:
                from common import file_intake as _file_intake
            except ImportError:
                _file_intake = None
            if _file_intake is not None and _file_intake.serve_upload(self):
                return

            # Block cross-origin browser requests (Agent Core's Python HTTP client never sends Origin).
            if self.headers.get("Origin"):
                self._send(403, json.dumps({"error": "Cross-origin browser requests are forbidden"}))
                return

            if self.path not in ("/mcp", "/"):
                self._send(404, json.dumps({"error": "Not found"}))
                return

            try:
                length = int(self.headers.get("Content-Length", "0"))
            except (TypeError, ValueError):
                length = -1
            if length < 0:
                self._send(400, json.dumps({
                    "jsonrpc": "2.0", "id": None,
                    "error": {"code": -32700, "message": "Invalid Content-Length"},
                }))
                return
            if length > 1_048_576:
                self._send(413, json.dumps({
                    "jsonrpc": "2.0", "id": None,
                    "error": {"code": -32600, "message": "Request body too large"},
                }))
                return
            raw = self.rfile.read(length)
            try:
                rpc = json.loads(raw)
            except Exception:
                self._send(400, json.dumps({
                    "jsonrpc": "2.0", "id": None,
                    "error": {"code": -32700, "message": "Parse error"},
                }))
                return

            rid = rpc.get("id")
            method = rpc.get("method", "")
            params = rpc.get("params") or {}

            if rid is None:
                self.send_response(202)
                self.end_headers()
                return

            def ok(result):
                self._send(200, json.dumps({"jsonrpc": "2.0", "id": rid, "result": result}, ensure_ascii=False))

            def err(code, message):
                self._send(200, json.dumps({
                    "jsonrpc": "2.0", "id": rid,
                    "error": {"code": code, "message": message},
                }, ensure_ascii=False))

            try:
                if method == "initialize":
                    ok({
                        "protocolVersion": "2024-11-05",
                        "capabilities": {"tools": {}},
                        "serverInfo": {"name": "x-humanoid-omni-bundle", "version": "1.0.0"},
                    })
                elif method == "tools/list":
                    ok({"tools": _bundle.get_all_tools() if _bundle else []})
                elif method == "tools/call":
                    name = params.get("name", "")
                    args = params.get("arguments") or {}
                    result = _bundle.dispatch(name, args) if _bundle else None
                    if result is None:
                        err(-32601, f"Unknown tool: {name}")
                    else:
                        ok({"content": [{"type": "text", "text": json.dumps(result, ensure_ascii=False)}]})
                else:
                    err(-32601, f"Method not found: {method}")
            except Exception as exc:
                err(-32603, str(exc))

    return Handler


def _start_registration(mcp_port: int, name: str, category: str, driver_id: str | None = None) -> None:
    """Register with Agent Core and send a 30s heartbeat."""
    agent_core_url = os.environ.get("AGENT_CORE_URL", "https://localhost:15678")
    payload = json.dumps({
        "id": driver_id or _load_driver_id(),
        "name": name,
        "url": f"http://localhost:{mcp_port}/mcp",
        "category": category,
        "transport": "http",
    }).encode("utf-8")

    ctx = ssl.create_default_context()
    ctx.check_hostname = False
    ctx.verify_mode = ssl.CERT_NONE

    def _loop():
        last_err: str | None = None
        last_err_log = 0.0
        while True:
            try:
                req = urllib.request.Request(
                    f"{agent_core_url}/api/mcp",
                    data=payload,
                    headers={"Content-Type": "application/json"},
                    method="POST",
                )
                with urllib.request.urlopen(req, timeout=3, context=ctx):
                    pass
                if last_err is not None:
                    print("[register] reconnected to Agent Core", flush=True)
                    last_err = None
                time.sleep(30)
            except Exception as exc:
                err_str = str(exc)
                now = time.monotonic()
                if err_str != last_err or (now - last_err_log) >= 60.0:
                    print(f"[register] failed: {err_str}, retrying in 5s", flush=True)
                    last_err = err_str
                    last_err_log = now
                time.sleep(5)

    threading.Thread(target=_loop, daemon=True, name="omni_register").start()


def main() -> None:
    global _bundle

    cfg = _load_config()
    mcp_host = _resolve_mcp_host(cfg)
    namespace = _resolve_namespace(cfg)
    mcp_port = int(cfg.get("mcp_port", 15753))
    robot_domain_id = int(cfg.get("robot_domain_id", 0))
    core_domain_id = int(cfg.get("core_domain_id", 42))

    print(
        f"[bundle] X-humanoid Omni starting namespace={namespace} "
        f"mcp_port={mcp_port} domains={robot_domain_id}->{core_domain_id}",
        flush=True,
    )

    from domain_bridge import DualDomainROS2
    ros2 = DualDomainROS2(robot_domain_id=robot_domain_id, core_domain_id=core_domain_id)

    _bundle = OmniDeviceBundle(cfg, namespace, ros2)
    _bundle.start_all()
    ros2.start_spin()

    from host_services import start_host_services_async
    start_host_services_async(cfg.get("host_services"), hub=_bundle.hub)

    _start_registration(mcp_port, cfg.get("name", "X-humanoid Omni Bundle"), "driver", _load_driver_id())

    server = ThreadingHTTPServer((mcp_host, mcp_port), make_handler())
    print(f"[bundle] MCP server listening on http://{mcp_host}:{mcp_port}/mcp", flush=True)

    def _shutdown(signum, _frame):
        print(f"[bundle] signal {signum}, shutting down", flush=True)
        threading.Thread(target=server.shutdown, daemon=True).start()

    signal.signal(signal.SIGTERM, _shutdown)
    signal.signal(signal.SIGINT, _shutdown)

    try:
        server.serve_forever()
    finally:
        try:
            _bundle.stop_all()
        finally:
            ros2.shutdown()


if __name__ == "__main__":
    main()
