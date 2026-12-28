#!/usr/bin/env python3
"""Small shared runtime for vendor ROS2/DDS MCP drivers.

The vendor-specific modules own all robot contracts.  This module only owns the
common dual-domain ROS lifecycle, MCP transport, registration and tool dispatch.
It deliberately imports ROS lazily so HTTP and schema contracts can be tested on
development machines without ROS installed.
"""

from __future__ import annotations

import dataclasses
import ipaddress
import json
import os
import re
import signal
import socket
import threading
from collections.abc import Mapping
from enum import Enum
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
from typing import Any, Callable, Iterable


def load_config(driver_file: str) -> dict:
    import yaml

    default = Path(driver_file).with_name("config.yaml")
    path = Path(os.environ.get("CONFIG_PATH", str(default)))
    with path.open(encoding="utf-8") as handle:
        return yaml.safe_load(handle) or {}


def resolve_namespace(config: dict) -> str:
    raw = os.environ.get("ROS_NAMESPACE") or str(config.get("ros_namespace", "")).strip() or socket.gethostname()
    return re.sub(r"[^a-zA-Z0-9_]", "_", raw)


def configure_cyclonedds(config: dict) -> str:
    ros = config.get("ros", {})
    interface = os.environ.get("NETWORK_INTERFACE") or str(ros.get("robot_interface", "eth0"))
    if not re.fullmatch(r"[a-zA-Z0-9_.:-]+", interface):
        raise ValueError(f"invalid robot network interface: {interface}")
    configured_uri = ros.get("cyclonedds_uri")
    if configured_uri:
        os.environ.setdefault("CYCLONEDDS_URI", str(configured_uri))
        return interface
    os.environ.setdefault(
        "CYCLONEDDS_URI",
        "<CycloneDDS><Domain><General><Interfaces>"
        f"<NetworkInterface name='{interface}'/>"
        "</Interfaces></General></Domain></CycloneDDS>",
    )
    return interface


class DriverStopping(RuntimeError):
    """Raised for MCP requests that arrive after shutdown has begun."""


class DualDomainROS2:
    """Separate vendor and Agent Core DDS domains with independent executors."""

    def __init__(self, robot_domain_id: int, core_domain_id: int):
        import rclpy
        import rclpy.executors
        from rclpy.context import Context

        self.rclpy = rclpy
        self.ctx_robot = Context()
        rclpy.init(context=self.ctx_robot, domain_id=robot_domain_id)
        self.executor_robot = rclpy.executors.MultiThreadedExecutor(context=self.ctx_robot)
        self.ctx_core = None
        self.executor_core = None
        if core_domain_id is not None:
            self.ctx_core = Context()
            rclpy.init(context=self.ctx_core, domain_id=core_domain_id)
            self.executor_core = rclpy.executors.MultiThreadedExecutor(context=self.ctx_core)
        self._threads: list[threading.Thread] = []

    def start_spin(self) -> None:
        def spin(executor, context, label):
            try:
                while self.rclpy.ok(context=context):
                    executor.spin_once(timeout_sec=0.1)
            except Exception as exc:
                print(f"[ros2] {label} executor stopped: {exc}", flush=True)

        domains = [(self.executor_robot, self.ctx_robot, "robot")]
        if self.executor_core is not None:
            domains.append((self.executor_core, self.ctx_core, "core"))
        for executor, context, label in domains:
            thread = threading.Thread(target=spin, args=(executor, context, label), daemon=True)
            thread.start()
            self._threads.append(thread)

    def shutdown(self) -> None:
        self.executor_robot.shutdown()
        if self.executor_core is not None:
            self.executor_core.shutdown()
        if self.rclpy.ok(context=self.ctx_robot):
            self.rclpy.shutdown(context=self.ctx_robot)
        if self.ctx_core is not None and self.rclpy.ok(context=self.ctx_core):
            self.rclpy.shutdown(context=self.ctx_core)
        for thread in self._threads:
            thread.join(timeout=1)


def jsonable(value: Any) -> Any:
    """Convert ROS messages, numpy values and SDK records to JSON-safe values."""
    if value is None or isinstance(value, (str, int, float, bool)):
        return value
    if isinstance(value, Enum):
        return value.name
    if dataclasses.is_dataclass(value):
        return jsonable(dataclasses.asdict(value))
    if isinstance(value, dict):
        return {str(key): jsonable(item) for key, item in value.items()}
    if isinstance(value, (list, tuple)):
        return [jsonable(item) for item in value]
    if hasattr(value, "tolist"):
        return jsonable(value.tolist())
    slots = getattr(value, "__slots__", None)
    if slots:
        return {name.lstrip("_"): jsonable(getattr(value, name)) for name in slots if hasattr(value, name)}
    if hasattr(value, "__dict__"):
        return {key: jsonable(item) for key, item in vars(value).items() if not key.startswith("_")}
    return str(value)


def marked_strings(value):
    """Every string in *value* that carries ``response_mark``.

    A card opts in by returning a ``str`` subclass with that attribute; plain
    strings are never returned.  Lists, tuples and dicts are searched one level
    at a time, so a result of any nesting reports its marked values.
    """
    found = []
    if isinstance(value, str):
        if getattr(type(value), "response_mark", None) is not None:
            found.append(value)
    elif isinstance(value, dict):
        for item in value.values():
            found.extend(marked_strings(item))
    elif isinstance(value, (list, tuple)):
        for item in value:
            found.extend(marked_strings(item))
    return found


def action_schema(actions: dict[str, tuple[list[str], str]], properties: dict[str, dict]) -> dict:
    props = {"action": {"type": "string", "enum": list(actions), "description": "Action to perform"}}
    props.update(properties)
    return {
        "type": "object",
        "properties": props,
        "required": ["action"],
        "x-action-params": {
            name: {"params": params, "description": description}
            for name, (params, description) in actions.items()
        },
    }


def tool(
    name: str,
    kind: str,
    description: str,
    schema: dict | None = None,
    *,
    topic_out: list[dict] | None = None,
    topic_in: list[dict] | None = None,
) -> dict:
    """One tool definition.

    `topic_in` marks a card that consumes a stream rather than only answering
    calls — a speaker taking `audio/pcm-16k`, or a command card taking
    `control/joint` (see README_dev § "Continuous Control"). agent-core resolves
    the upstream card's `topic_out` and passes it as `input_topic` to `start`.
    """
    result = {
        "name": name,
        "type": kind,
        "multiInstance": False,
        "description": description,
        "inputSchema": schema or {"type": "object", "properties": {}},
    }
    if topic_out:
        result["topic_out"] = topic_out
    if topic_in:
        result["topic_in"] = topic_in
    return result


class DriverBundle:
    def __init__(self, plugins: Iterable[Any]):
        # Most drivers return a list, while config-gated drivers may retain a
        # name -> plugin mapping for tests and lookup.  Iterating a mapping
        # yields its string keys, which later produces misleading errors such
        # as "str has no attribute get_tool" and "str has no attribute start".
        self.plugins = list(plugins.values()) if isinstance(plugins, Mapping) else list(plugins)

    def start_all(self) -> None:
        for plugin in self.plugins:
            try:
                plugin.start()
                print(f"[bundle] {type(plugin).__name__} started", flush=True)
            except Exception as exc:
                print(f"[bundle] {type(plugin).__name__} start failed: {exc}", flush=True)

    def stop_all(self) -> None:
        for plugin in reversed(self.plugins):
            try:
                plugin.stop()
            except Exception as exc:
                print(f"[bundle] {type(plugin).__name__} stop failed: {exc}", flush=True)

    def get_all_tools(self) -> list[dict]:
        definitions: list[dict] = []
        for plugin in self.plugins:
            definitions.extend(plugin.get_tools() if hasattr(plugin, "get_tools") else [plugin.get_tool()])
        return definitions

    def dispatch(self, tool_name: str, arguments: dict) -> dict | None:
        for plugin in self.plugins:
            definitions = plugin.get_tools() if hasattr(plugin, "get_tools") else [plugin.get_tool()]
            if not any(definition["name"] == tool_name for definition in definitions):
                continue
            args = dict(arguments)
            action = tool_name if next(d for d in definitions if d["name"] == tool_name)["type"] == "resource" else args.pop("action", tool_name)
            args["_tool_name"] = tool_name
            return plugin.dispatch(action, args)
        return None

    def action_response_sent(self, action_id):
        """Notify plugins after writing the MCP response for *action_id*.

        Async actuators must not emit their ACP completion before Agent Core has
        registered the pending action; an immediate failure otherwise races the
        dispatch response and the completion is lost. Legacy markers also get
        this notification after a failed attempt. Set require_response_write
        on the marked string class to require a successful write and flush.
        """
        self._notify_response("response_sent", action_id)

    def action_response_failed(self, action_id):
        """Report a failed admission write without releasing the success gate."""
        self._notify_response("response_failed", action_id)

    def _notify_response(self, name, action_id):
        if not action_id:
            return
        for plugin in self.plugins:
            hook = getattr(plugin, name, None)
            if hook is None:
                continue
            try:
                hook(action_id)
            except Exception as exc:
                print(f"[bundle] {type(plugin).__name__} response hook failed: {exc}",
                      flush=True)


def make_handler(
    bundle_getter: Callable[[], DriverBundle],
    server_name: str,
    driver_id: str,
    *,
    local_only_tools: tuple[str, ...] = (),
    upload_max_bytes: int | None = None,
    block_browser: bool = False,
):
    """MCP handler. `block_browser=True` answers any request carrying an `Origin`
    header with 403 and never sends CORS headers: Agent Core calls drivers
    server-to-server, so only a web page would send one, and a loopback driver
    that moves a robot must not be reachable from a page (simple-request CSRF).
    """
    cors = {} if block_browser else {
        "Access-Control-Allow-Origin": "*",
        "Access-Control-Allow-Methods": "GET, POST, OPTIONS",
        "Access-Control-Allow-Headers": "Content-Type, Accept",
    }
    class Handler(BaseHTTPRequestHandler):
        def log_message(self, fmt, *args):
            msg = fmt % args
            if '"POST /mcp' not in msg or "200" not in msg:
                # The request line is attacker-controlled: keep it ASCII-safe
                # (no control chars / homoglyph noise via escapes) and capped,
                # so a hostile client cannot forge or bloat log records.
                safe = msg.encode("unicode_escape").decode("ascii")[:200]
                print(f"[mcp] {self.address_string()} {safe}")

        def send_json(self, status: int, payload: dict) -> None:
            body = json.dumps(payload, ensure_ascii=False).encode()
            self.send_response(status)
            self.send_header("Content-Type", "application/json")
            self.send_header("Content-Length", str(len(body)))
            for key, value in cors.items():
                self.send_header(key, value)
            self.end_headers()
            if self.wfile.write(body) != len(body):
                raise OSError("incomplete MCP response write")

        def _send_tool_result(self, bundle, result, ok):
            legacy, admissions = [], {}
            for value in marked_strings(result):
                if getattr(type(value), "require_response_write", False) is True:
                    # An ID may appear in several nested fields. Keep distinct
                    # card-specific marker types even when their text matches.
                    admissions.setdefault((type(value), str(value)), value)
                else:
                    legacy.append(value)

            written = False
            try:
                text = json.dumps(jsonable(result), ensure_ascii=False)
                try:
                    ok({"content": [{"type": "text", "text": text}]})
                    if admissions:
                        self.wfile.flush()
                except OSError:
                    # Do not append a JSON-RPC error to a partial HTTP reply.
                    self.close_connection = True
                    return
                written = True
            finally:
                for value in admissions.values():
                    if written:
                        bundle.action_response_sent(value)
                    else:
                        bundle.action_response_failed(value)
                for value in legacy:
                    bundle.action_response_sent(value)

        def refuse_browser(self) -> bool:
            if block_browser and self.headers.get("Origin"):
                self.send_json(403, {"error": "cross-origin browser requests are forbidden"})
                return True
            return False

        def do_GET(self):
            if self.refuse_browser():
                return
            if self.path == "/health":
                self.send_json(200, {"state": "running", "driver": driver_id})
            else:
                self.send_json(404, {"error": "not found"})

        def do_OPTIONS(self):
            if block_browser:
                self.send_json(405, {"error": "method not allowed"})
                return
            self.send_response(204)
            for key, value in cors.items():
                self.send_header(key, value)
            self.end_headers()

        def do_POST(self):
            if self.refuse_browser():
                return
            if upload_max_bytes is not None:
                from common import file_intake

                if file_intake.serve_upload(self, max_bytes=upload_max_bytes):
                    return
            if self.path != "/mcp":
                self.send_json(404, {"error": "not found"})
                return
            try:
                length = int(self.headers.get("Content-Length", 0))
                rpc = json.loads(self.rfile.read(length))
            except Exception:
                self.send_json(400, {"jsonrpc": "2.0", "id": None, "error": {"code": -32700, "message": "Parse error"}})
                return
            request_id = rpc.get("id")
            if request_id is None:
                self.send_response(202)
                self.end_headers()
                return

            def ok(result):
                self.send_json(200, {"jsonrpc": "2.0", "id": request_id, "result": result})

            def error(code, message):
                self.send_json(200, {"jsonrpc": "2.0", "id": request_id, "error": {"code": code, "message": message}})

            method = rpc.get("method", "")
            params = rpc.get("params") or {}
            try:
                bundle = bundle_getter()
                if method == "initialize":
                    ok({"protocolVersion": "2024-11-05", "capabilities": {"tools": {}},
                        "serverInfo": {"name": server_name, "version": "1.0.0"}})
                elif method == "tools/list":
                    ok({"tools": bundle.get_all_tools()})
                elif method == "tools/call":
                    name = params.get("name", "")
                    if name in local_only_tools and (
                        "Origin" in self.headers
                        or not ipaddress.ip_address(self.client_address[0]).is_loopback
                    ):
                        error(-32600, f"{name} requires loopback without Origin")
                        return
                    result = bundle.dispatch(name, params.get("arguments") or {})
                    if result is None:
                        error(-32601, f"Unknown tool: {name}")
                    else:
                        self._send_tool_result(bundle, result, ok)
                else:
                    error(-32601, f"Method not found: {method}")
            except (TypeError, ValueError) as exc:
                error(-32602, str(exc))
            except DriverStopping as exc:
                error(-32000, str(exc))
            except Exception as exc:
                import traceback
                traceback.print_exc()
                error(-32603, str(exc))

    return Handler


def start_registration(
    port: int,
    config: dict,
    driver_id: str,
    advertise_host: str = "localhost",
    *,
    refresh_event: threading.Event | None = None,
    min_refresh_interval_s: float = 5.0,
) -> None:
    """Register periodically, with optional coalesced early heartbeats between successful attempts."""
    import ssl
    import time
    import urllib.request

    url = os.environ.get("AGENT_CORE_URL", "https://localhost:15678")
    payload = json.dumps({
        "id": driver_id,
        "name": config.get("name", driver_id),
        "url": f"http://{advertise_host}:{port}/mcp",
        "transport": "http",
        "category": "driver",
    }).encode()
    context = ssl.create_default_context()
    context.check_hostname = False
    context.verify_mode = ssl.CERT_NONE

    wake = refresh_event if refresh_event is not None else threading.Event()
    min_interval = max(0.0, float(min_refresh_interval_s))

    def loop():
        announced = False
        failures = 0
        while True:
            try:
                wake.clear()
                request = urllib.request.Request(f"{url}/api/mcp", data=payload, headers={"Content-Type": "application/json"}, method="POST")
                with urllib.request.urlopen(request, timeout=3, context=context):
                    pass
                last_ok = time.monotonic()
                if not announced:
                    print(
                        f"[register] registered {config.get('name', driver_id)} "
                        f"at http://{advertise_host}:{port}/mcp",
                        flush=True,
                    )
                    announced = True
                failures = 0
                if wake.wait(30) and min_interval > 0:
                    remaining = min_interval - (time.monotonic() - last_ok)
                    if remaining > 0:
                        time.sleep(remaining)
            except Exception as exc:
                failures += 1
                if failures == 1 or failures % 12 == 0:
                    # Exception strings may contain an attacker-controlled URL
                    # or response text. Log only the bounded type and sample
                    # persistent failures instead of emitting every retry.
                    kind = type(exc).__name__[:80]
                    print(
                        f"[register] attempt {failures} failed ({kind}); "
                        "retrying in 5s",
                        flush=True,
                    )
                time.sleep(5)

    threading.Thread(target=loop, daemon=True, name="register").start()


def run_driver(
    driver_file: str,
    driver_id: str,
    server_name: str,
    build_plugins: Callable[[dict, str, DualDomainROS2], Iterable[Any]],
    *,
    listen_host: str = "",
    config: dict | None = None,
    registration_refresh: threading.Event | None = None,
    block_browser: bool = False,
) -> None:
    # Every driver routed through this helper gets the atomic line writer, so a
    # noisy plugin cannot tear a Docker log record. Idempotent if main.py already
    # installed it.
    try:
        from common import logsafe
        logsafe.install()
    except ImportError:
        pass
    config = load_config(driver_file) if config is None else config
    namespace = resolve_namespace(config)
    interface = configure_cyclonedds(config)
    ros_cfg = config.get("ros", {})
    port = int(config["mcp_port"])
    robot_domain = int(ros_cfg.get("robot_domain_id", 0))
    configured_core_domain = ros_cfg.get("core_domain_id", 42)
    core_domain = None if configured_core_domain is None else int(configured_core_domain)
    print(f"[bundle] {driver_id} namespace={namespace} domains={robot_domain}->{core_domain} interface={interface} port={port}")

    ros2 = DualDomainROS2(robot_domain, core_domain)
    ros2.start_spin()
    bundle = DriverBundle(build_plugins(config, namespace, ros2))
    bundle.start_all()
    stopping = threading.Lock()

    def active_bundle():
        if stopping.locked():
            raise DriverStopping("Driver is stopping")
        return bundle

    server = ThreadingHTTPServer((listen_host, port), make_handler(active_bundle, server_name, driver_id, block_browser=block_browser))

    def shutdown(signum=None, _frame=None):
        # One-shot gate. A second signal can interrupt the first handler on the main thread.
        if not stopping.acquire(blocking=False):
            return
        bundle.stop_all()
        if signum is not None:
            print(f"[bundle] signal {signum}; stopping", flush=True)
            threading.Thread(target=server.shutdown, daemon=True).start()

    signal.signal(signal.SIGTERM, shutdown)
    signal.signal(signal.SIGINT, shutdown)
    try:
        # Agent Core can probe MCP as soon as it receives the registration.
        start_registration(port, config, driver_id, refresh_event=registration_refresh)
        server.serve_forever()
    finally:
        shutdown()
        ros2.shutdown()
