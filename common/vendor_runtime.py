#!/usr/bin/env python3
"""Small shared runtime for vendor ROS2/DDS MCP drivers.

The vendor-specific modules own all robot contracts.  This module only owns the
common dual-domain ROS lifecycle, MCP transport, registration and tool dispatch.
It deliberately imports ROS lazily so HTTP and schema contracts can be tested on
development machines without ROS installed.
"""

from __future__ import annotations

import dataclasses
import json
import os
import re
import signal
import socket
import threading
import time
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
        self._domain_threads: dict[str, threading.Thread] = {}
        self._health_lock = threading.Lock()
        self._health: dict[str, dict[str, Any]] = {}

    def start_spin(self) -> None:
        try:
            from rclpy.exceptions import InvalidHandle
        except Exception:
            InvalidHandle = None

        def spin(executor, context, label):
            with self._health_lock:
                self._health[label] = {
                    "last_progress": time.monotonic(),
                    "failure": None,
                    "recoveries": 0,
                }
            try:
                while self.rclpy.ok(context=context):
                    try:
                        executor.spin_once(timeout_sec=0.1)
                    except Exception as exc:
                        if InvalidHandle is not None and isinstance(exc, InvalidHandle) and self.rclpy.ok(context=context):
                            with self._health_lock:
                                state = self._health[label]
                                state["recoveries"] += 1
                                count = state["recoveries"]
                            if count == 1 or count % 100 == 0:
                                print(f"[ros2] {label} recovering destroyed entity handle (count={count})", flush=True)
                            time.sleep(0.01)
                            continue
                        raise
                    with self._health_lock:
                        self._health[label]["last_progress"] = time.monotonic()
            except Exception as exc:
                with self._health_lock:
                    self._health[label]["failure"] = f"{type(exc).__name__}: {exc}"[:300]
                print(f"[ros2] {label} executor stopped: {exc}", flush=True)

        domains = [(self.executor_robot, self.ctx_robot, "robot")]
        if self.executor_core is not None:
            domains.append((self.executor_core, self.ctx_core, "core"))
        for executor, context, label in domains:
            thread = threading.Thread(target=spin, args=(executor, context, label), daemon=True)
            thread.start()
            self._threads.append(thread)
            self._domain_threads[label] = thread

    def executor_status(self, label: str = "robot", progress_timeout_s: float = 3.0) -> dict[str, Any]:
        context = self.ctx_robot if label == "robot" else self.ctx_core
        with self._health_lock:
            state = dict(self._health.get(label, {"last_progress": time.monotonic(), "failure": None, "recoveries": 0}))
        age = max(0.0, time.monotonic() - state["last_progress"])
        error, recoveries = state["failure"], state["recoveries"]
        thread = self._domain_threads.get(label)
        alive = bool(thread and thread.is_alive())
        if not error:
            if context is None or not self.rclpy.ok(context=context):
                error = f"{label} ROS context is shut down"
            elif not alive:
                error = f"{label} ROS executor thread has stopped"
            elif age > progress_timeout_s:
                error = f"{label} ROS executor has made no progress for {age:.1f} seconds"
        return {
            "state": "error" if error else "running",
            "error": error,
            "thread_alive": alive,
            "last_spin_age_s": round(age, 3),
            "recoveries": recoveries,
        }

    def shutdown(self) -> None:
        self.executor_robot.shutdown()
        if self.executor_core is not None:
            self.executor_core.shutdown()
        if self.rclpy.ok(context=self.ctx_robot):
            self.rclpy.shutdown(context=self.ctx_robot)
        if self.ctx_core is not None and self.rclpy.ok(context=self.ctx_core):
            self.rclpy.shutdown(context=self.ctx_core)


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


def make_handler(
    bundle_getter: Callable[[], DriverBundle], server_name: str, driver_id: str,
    *, config_error_tools: frozenset[str] = frozenset(),
):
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
            self.send_header("Access-Control-Allow-Origin", "*")
            self.send_header("Access-Control-Allow-Methods", "GET, POST, OPTIONS")
            self.send_header("Access-Control-Allow-Headers", "Content-Type, Accept")
            self.end_headers()
            self.wfile.write(body)

        def do_GET(self):
            if self.path == "/health":
                self.send_json(200, {"state": "running", "driver": driver_id})
            else:
                self.send_json(404, {"error": "not found"})

        def do_OPTIONS(self):
            self.send_response(204)
            self.send_header("Access-Control-Allow-Origin", "*")
            self.send_header("Access-Control-Allow-Methods", "GET, POST, OPTIONS")
            self.send_header("Access-Control-Allow-Headers", "Content-Type, Accept")
            self.end_headers()

        def do_POST(self):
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
                    args = params.get("arguments") or {}
                    result = bundle.dispatch(name, args)
                    if result is None:
                        error(-32601, f"Unknown tool: {name}")
                    elif (name in config_error_tools and isinstance(args, dict) and args.get("action") == "config"
                          and isinstance(result, dict)
                          and (result.get("ok") is False or result.get("state") == "error")):
                        # Canvas startup checks the JSON-RPC error before sending start.
                        error(-32000, result.get("message") or f"{name} configuration failed")
                    else:
                        ok({"content": [{"type": "text", "text": json.dumps(jsonable(result), ensure_ascii=False)}]})
                else:
                    error(-32601, f"Method not found: {method}")
            except (TypeError, ValueError) as exc:
                error(-32602, str(exc))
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
) -> None:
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

    def loop():
        announced = False
        failures = 0
        while True:
            try:
                request = urllib.request.Request(f"{url}/api/mcp", data=payload, headers={"Content-Type": "application/json"}, method="POST")
                with urllib.request.urlopen(request, timeout=3, context=context):
                    pass
                if not announced:
                    print(
                        f"[register] registered {config.get('name', driver_id)} "
                        f"at http://{advertise_host}:{port}/mcp",
                        flush=True,
                    )
                    announced = True
                failures = 0
                time.sleep(30)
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
    config_error_tools: frozenset[str] = frozenset(),
) -> None:
    # Every driver routed through this helper gets the atomic line writer, so a
    # noisy plugin cannot tear a Docker log record. Idempotent if main.py already
    # installed it.
    try:
        from common import logsafe
        logsafe.install()
    except ImportError:
        pass
    config = load_config(driver_file)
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
    start_registration(port, config, driver_id)
    handler = make_handler(lambda: bundle, server_name, driver_id, config_error_tools=config_error_tools)
    server = ThreadingHTTPServer(("", port), handler)
    stopping = threading.Event()

    def shutdown(signum, _frame):
        if stopping.is_set():
            return
        stopping.set()
        print(f"[bundle] signal {signum}; stopping", flush=True)
        bundle.stop_all()
        threading.Thread(target=server.shutdown, daemon=True).start()

    signal.signal(signal.SIGTERM, shutdown)
    signal.signal(signal.SIGINT, shutdown)
    try:
        server.serve_forever()
    finally:
        bundle.stop_all()
        ros2.shutdown()
