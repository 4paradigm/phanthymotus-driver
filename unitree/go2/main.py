#!/usr/bin/env python3
"""
drivers/unitree/go2/main.py — Unitree Go2 四足机器狗 设备 bundle 统一入口。

读取 config.yaml，按插件配置加载插件，聚合成一个 MCP HTTP server 对外暴露。
驱动启动时自动 start 所有插件，关闭时自动 stop。

MCP 工具命名规则：直接使用 tool name（mic, speaker, vui, loco, switch_gait, gesture, acrobatics, obstacles_avoid, camera_front, state, motion_switcher, controlled_spatial, asr）

用法：
    python3 main.py <networkInterface>

环境变量：
    CONFIG_PATH — config.yaml 路径（默认同目录下）
"""

# Make every log line one atomic, control-character-free write, so concurrent
# writers cannot tear a Docker log record. Must run before anything prints.
try:
    from common import logsafe
    logsafe.install()
except ImportError as _e:  # running outside the container image
    import sys as _sys
    _sys.stderr.write(f"[bundle] logsafe unavailable ({_e}); stdout unprotected\n")


import json
import os
import re
import signal
import socket
import sys
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path

import yaml

import rclpy
import rclpy.executors

from unitree_sdk2py.core.channel import ChannelFactoryInitialize
from rpc_proxy import RpcProxy
try:
    from common import lifecycle as _lifecycle
except ImportError:  # a checkout rather than the container image, where
    # common/ is copied in beside this file. Load-bearing, so it resolves the
    # repo root rather than degrading to a no-op the way logsafe does.
    import sys as _sys, pathlib as _pathlib
    _sys.path.insert(0, str(_pathlib.Path(__file__).resolve().parents[2]))
    from common import lifecycle as _lifecycle


# ── Config ────────────────────────────────────────────────────────────────────

def _load_config() -> dict:
    config_path = os.environ.get("CONFIG_PATH", str(Path(__file__).parent / "config.yaml"))
    with open(config_path) as f:
        return yaml.safe_load(f)


def _resolve_namespace(cfg: dict) -> str:
    ns = cfg.get("ros_namespace", "").strip()
    if ns:
        return re.sub(r"[^a-zA-Z0-9_]", "_", ns)
    return re.sub(r"[^a-zA-Z0-9_]", "_", socket.gethostname())


# ── Bundle ────────────────────────────────────────────────────────────────────

class Go2DeviceBundle:
    def __init__(self, cfg: dict, namespace: str, executor, rpc_proxy: RpcProxy, network_iface: str = "eth0"):
        self._plugins: list = []
        self._rpc_proxy = rpc_proxy
        plugins_cfg = cfg.get("plugins", {})

        if plugins_cfg.get("mic", {}).get("enabled", False):
            from device import MicPlugin
            self._plugins.append(MicPlugin(plugins_cfg["mic"], namespace, executor))
            print("[bundle] MicPlugin loaded")

        if plugins_cfg.get("speaker", {}).get("enabled", False):
            from device import SpeakerPlugin
            self._plugins.append(SpeakerPlugin(plugins_cfg["speaker"], namespace, executor, rpc_proxy, network_iface=network_iface))
            print("[bundle] SpeakerPlugin loaded")

        if plugins_cfg.get("vui", {}).get("enabled", False):
            from device import VuiPlugin
            self._plugins.append(VuiPlugin(plugins_cfg["vui"], namespace, executor, rpc_proxy))
            print("[bundle] VuiPlugin loaded")

        if plugins_cfg.get("loco", {}).get("enabled", False):
            from device import LocoStatePlugin, LocoPlugin
            self._plugins.append(LocoStatePlugin(plugins_cfg["loco"], namespace, executor))
            self._plugins.append(LocoPlugin(plugins_cfg["loco"], namespace, executor, rpc_proxy))
            print("[bundle] LocoStatePlugin + LocoPlugin loaded")

        if plugins_cfg.get("obstacles_avoid", {}).get("enabled", False):
            from device import ObstaclesAvoidPlugin
            self._plugins.append(ObstaclesAvoidPlugin(plugins_cfg["obstacles_avoid"], namespace, executor, rpc_proxy))
            print("[bundle] ObstaclesAvoidPlugin loaded")

        if plugins_cfg.get("camera", {}).get("enabled", False):
            from device import CameraPlugin
            self._plugins.append(CameraPlugin(plugins_cfg["camera"], namespace, executor, rpc_proxy))
            print("[bundle] CameraPlugin loaded")

        if plugins_cfg.get("state", {}).get("enabled", False):
            from device import StatePlugin
            self._plugins.append(StatePlugin(plugins_cfg["state"], namespace, executor))
            print("[bundle] StatePlugin loaded")

        if plugins_cfg.get("motion_switcher", {}).get("enabled", False):
            from device import MotionSwitcherPlugin
            self._plugins.append(MotionSwitcherPlugin(plugins_cfg["motion_switcher"], namespace, executor, rpc_proxy))
            print("[bundle] MotionSwitcherPlugin loaded")

        if plugins_cfg.get("lidar", {}).get("enabled", False):
            from lidar import LidarPlugin
            self._plugins.append(LidarPlugin(plugins_cfg["lidar"], namespace, executor))
            print("[bundle] LidarPlugin loaded")

        if plugins_cfg.get("controlled_spatial", {}).get("enabled", False):
            from controlled_spatial import ControlledSpatialPlugin
            controlled_cfg = dict(plugins_cfg["controlled_spatial"])
            controlled_cfg["network_iface"] = network_iface
            self._plugins.append(ControlledSpatialPlugin(controlled_cfg, namespace, executor))
            print("[bundle] ControlledSpatialPlugin loaded")

        if plugins_cfg.get("spatial", {}).get("enabled", False):
            from spatial import SpatialPlugin
            spatial_cfg = dict(plugins_cfg["spatial"])
            spatial_cfg["network_iface"] = network_iface
            self._plugins.append(SpatialPlugin(spatial_cfg, namespace, executor, rpc_proxy))
            print("[bundle] SpatialPlugin loaded")

        if plugins_cfg.get("asr", {}).get("enabled", False):
            from device import AsrPlugin
            self._plugins.append(AsrPlugin(plugins_cfg["asr"], namespace, executor))
            print("[bundle] AsrPlugin loaded")

        if plugins_cfg.get("ext_mic", {}).get("enabled", False):
            from ext_devices import ExtMicPlugin
            self._plugins.append(ExtMicPlugin(plugins_cfg["ext_mic"], namespace, executor))
            print("[bundle] ExtMicPlugin loaded")

        external_camera = None
        if plugins_cfg.get("ext_camera", {}).get("enabled", False):
            from ext_devices import ExtCameraPlugin
            external_camera = ExtCameraPlugin(plugins_cfg["ext_camera"], namespace, executor)
            self._plugins.append(external_camera)
            print("[bundle] ExtCameraPlugin loaded")

        if plugins_cfg.get("vision_capture", {}).get("enabled", False):
            from vision_capture import VisionCapturePlugin
            self._plugins.append(VisionCapturePlugin(
                plugins_cfg["vision_capture"], namespace, executor, external_camera))
            print("[bundle] VisionCapturePlugin loaded")

        relative_cfg = plugins_cfg.get("loco_relative_move", {})
        if relative_cfg.get("enabled", False):
            self._point_card = self._load_relative_move(relative_cfg, namespace, executor)
            self._plugins.append(self._point_card)
            print("[bundle] LocoRelativeMovePlugin loaded (direct SDK)")

    def _plugin(self, prefix: str):
        return next((p for p in self._plugins if getattr(p, "PREFIX", "") == prefix), None)

    def _load_relative_move(self, cfg: dict, namespace: str, executor):
        """Closed-loop relative move ported from G1; only the SDK adapter is Go2-specific."""
        loco_state, loco = self._plugin("loco_state"), self._plugin("loco")
        state, spatial = self._plugin("state"), self._plugin("spatial")
        if loco_state is None or loco is None:
            raise ValueError("loco_relative_move requires the loco_state publisher (enable loco)")
        if state is None:
            raise ValueError("loco_relative_move requires state.enabled for remote takeover detection")
        allowed_modes = cfg.get("allowed_modes")
        if not isinstance(allowed_modes, list) or not allowed_modes or any(
                type(m) is not int or not 0 <= m <= 255 for m in allowed_modes):
            raise ValueError("loco_relative_move.allowed_modes requires a non-empty list of verified uint8 modes")
        from loco_relative_move import LocoRelativeMovePlugin, PointBackend
        from relative_feedback import PoseFeedback, RelativeController, create_feedback_node
        from common.snapshot_archive import acp_notify
        from unitree_sdk2py.go2.sport.sport_client import SportClient
        client = SportClient()
        client.SetTimeout(0.05)  # Move is no-reply; this only bounds the local DDS write.
        client.Init()
        feedback = PoseFeedback(timeout=cfg.get("safety", {}).get("feedback_timeout_s", .5))
        feedback_node = create_feedback_node(namespace, feedback)

        def close_feedback():  # stop_all runs twice on SIGTERM (handler + finally).
            if feedback_node in executor.get_nodes():
                executor.remove_node(feedback_node)
                feedback_node.destroy_node()

        def admission():
            sport = loco_state.sport_mode
            age = time.monotonic() - sport["ts"] if sport else None
            remote = state.motion_remote
            if isinstance(remote, dict) and remote.get("active") is True:
                remote_status = "operator_input"
            elif not isinstance(remote, dict) or remote.get("available") is not True:
                remote_status = "unavailable"
            elif remote.get("fresh") is not True:
                remote_status = "stale"
            else:
                remote_status = "idle" if remote.get("active") is False else "unavailable"
            remote_blocked = remote_status != "idle"
            admitted = (age is not None and 0 <= age < 1.0 and sport["mode"] in allowed_modes
                        and sport["progress"] == 0 and not remote_blocked)
            return dict(admitted=admitted, sport_mode=sport, age_s=age, allowed_modes=allowed_modes.copy(),
                        remote_controller_blocked=remote_blocked, remote_controller_status=remote_status,
                        source="rt/sportmodestate", max_age_s=1.0)

        def base_available():
            busy = []
            if loco.continuous_move_active:
                busy.append("loco_continuous_move")
            if spatial is not None and spatial.nav_executing:
                busy.append("spatial_navigation")
            try:
                pose = feedback.snapshot()
                if (pose["speed"] > RelativeController.STOP_SPEED
                        or pose["angular_speed"] > RelativeController.STOP_YAW_RATE):
                    busy.append("base_moving")
            except Exception as exc:
                busy.append(f"feedback_unavailable: {exc}")
            return {"available": not busy, "busy": busy}

        try:
            plugin = LocoRelativeMovePlugin(cfg, PointBackend(client, feedback, close_feedback),
                                            acp_notify, can_start=base_available, admission=admission)
            executor.add_node(feedback_node)
        except Exception:
            feedback_node.destroy_node()
            raise
        return plugin

    def start_all(self) -> None:
        for i, p in enumerate(self._plugins):
            try:
                p.start()
            except Exception as e:
                print(f"[bundle] Plugin {i} ({type(p).__name__}) start() FAILED: {e}", flush=True)
                import traceback
                traceback.print_exc()
        print(f"[bundle] All {len(self._plugins)} plugins started", flush=True)

    def stop_all(self) -> None:
        # Stop the closed-loop card before other base plugins; its feedback
        # node closes inside its own stop().
        point = [p for p in self._plugins if getattr(p, "PREFIX", "") == "loco_relative_move"]
        for p in point + [p for p in self._plugins if p not in point]:
            p.stop()
        print("[bundle] All plugins stopped")

    def get_all_tools(self) -> list:
        tools = [self._model_tool()]
        for p in self._plugins:
            if hasattr(p, 'get_tools'):
                tools.extend(p.get_tools())
            else:
                tools.append(p.get_tool())
        return tools

    def _model_tool(self) -> dict:
        return {
            "name": "model",
            "type": "resource",
            "description": "Go2 quadruped robot model descriptor for skeleton renderer",
            "inputSchema": {"type": "object", "properties": {}},
        }

    def dispatch(self, tool_name: str, args: dict) -> dict | None:
        if tool_name == "model":
            urdf_path = Path(__file__).parent / "resource" / "go2_model.urdf"
            return {"urdf": urdf_path.read_text()}
        for p in self._plugins:
            plugin_tools = p.get_tools() if hasattr(p, 'get_tools') else [p.get_tool()]
            for tool_def in plugin_tools:
                if tool_def["name"] == tool_name:
                    if tool_def["type"] == "resource":
                        return p.dispatch(tool_name, args)
                    action = args.pop("action", tool_name)
                    args['_tool_name'] = tool_name
                    point = getattr(self, "_point_card", None)
                    resource = tool_def.get("inputSchema", {}).get("x-resource")
                    uses_base = resource == "base" or (isinstance(resource, list) and "base" in resource)
                    if point and p is not point and uses_base and tool_def["type"] == "actuator":
                        result = point.dispatch_base(p, action, args)
                    else:
                        result = p.dispatch(action, args)
                    # A plugin that only knows its own verbs declines these
                    # rather than failing at them — see common/lifecycle.py.
                    if action in _lifecycle.LIFECYCLE_ACTIONS and _lifecycle.is_declined(result):
                        return _lifecycle.reply(action)
                    return result
        return None


# ── MCP HTTP server ───────────────────────────────────────────────────────────

_bundle: Go2DeviceBundle | None = None


def make_handler():
    class Handler(BaseHTTPRequestHandler):
        def log_message(self, fmt, *args):
            msg = fmt % args
            if '"POST /mcp' in msg and '200' in msg:
                return
            # Escape and cap: msg embeds the raw request line, which on host
            # networking is remote-controlled bytes going straight into the
            # Docker log framer (log injection / control-byte corruption).
            safe = msg.encode("unicode_escape").decode("ascii")[:200]
            print(f"[mcp] {self.address_string()} {safe}")

        def _send(self, status: int, body: str):
            encoded = body.encode()
            self.send_response(status)
            self.send_header("Content-Type", "application/json")
            self.send_header("Content-Length", str(len(encoded)))
            self.send_header("Access-Control-Allow-Origin", "*")
            self.send_header("Access-Control-Allow-Methods", "GET, POST, OPTIONS")
            self.send_header("Access-Control-Allow-Headers", "Content-Type, Accept")
            self.end_headers()
            self.wfile.write(encoded)

        def do_GET(self):
            self.send_response(404)
            self.end_headers()

        def do_OPTIONS(self):
            self.send_response(204)
            self.send_header("Access-Control-Allow-Origin", "*")
            self.send_header("Access-Control-Allow-Methods", "GET, POST, OPTIONS")
            self.send_header("Access-Control-Allow-Headers", "Content-Type, Accept")
            self.end_headers()

        def do_POST(self):
            # Receive a file into this container: `POST /file/upload`, the way a
            # `format: file` tool argument reaches a service that shares no
            # filesystem with agent-core. See common/file_intake.py.
            #
            # Two ordering requirements, both silent when violated: this must
            # precede `self.rfile.read(...)`, which would consume the body the
            # upload needs, and any `self.path not in ("/mcp", ...)` check, which
            # would 404 the upload before it is recognised.
            #
            # Imported here rather than at module level on purpose: several tests
            # lift this handler out of main.py by AST and exec only the selected
            # definitions, so a module global would be undefined there -- a
            # NameError on every POST, including ordinary JSON-RPC.
            try:
                from common import file_intake as _file_intake
            except ImportError:  # a checkout without common/ on the path
                _file_intake = None
            if _file_intake is not None and _file_intake.serve_upload(self):
                return
            length = int(self.headers.get("Content-Length", 0))
            raw = self.rfile.read(length)
            try:
                rpc = json.loads(raw)
            except Exception:
                self._send(400, json.dumps({"jsonrpc": "2.0", "id": None,
                                             "error": {"code": -32700, "message": "Parse error"}}))
                return

            rid    = rpc.get("id")
            method = rpc.get("method", "")
            params = rpc.get("params") or {}

            if rid is None:
                self.send_response(202)
                self.end_headers()
                return

            def ok(result):
                self._send(200, json.dumps({"jsonrpc": "2.0", "id": rid, "result": result}))

            def err(code, msg):
                self._send(200, json.dumps({"jsonrpc": "2.0", "id": rid,
                                             "error": {"code": code, "message": msg}}))

            try:
                if method == "initialize":
                    ok({
                        "protocolVersion": "2024-11-05",
                        "capabilities": {"tools": {}},
                        "serverInfo": {"name": "go2-device-bundle", "version": "1.0.0"},
                    })
                elif method == "tools/list":
                    ok({"tools": _bundle.get_all_tools()})
                elif method == "tools/call":
                    name   = params.get("name", "")
                    args   = params.get("arguments") or {}
                    result = _bundle.dispatch(name, args)
                    if result is None:
                        err(-32601, f"Unknown tool: {name}")
                    else:
                        ok({"content": [{"type": "text", "text": json.dumps(result)}]})
                else:
                    err(-32601, f"Method not found: {method}")
            except Exception as e:
                err(-32603, str(e))

    return Handler


# ── Entry point ───────────────────────────────────────────────────────────────


def _start_registration(mcp_port: int, name: str, category: str):
    """Register this driver with agent-core in a background thread, then heartbeat every 30s."""
    import urllib.request as _urllib
    import ssl as _ssl
    agent_core_url = os.environ.get("AGENT_CORE_URL", "https://localhost:15678")
    payload = json.dumps({
        "name": name,
        "url":  f"http://localhost:{mcp_port}/mcp",
        "category": category,
    }).encode()
    # agent-core uses self-signed cert, skip verification for localhost
    _ctx = _ssl.create_default_context()
    _ctx.check_hostname = False
    _ctx.verify_mode = _ssl.CERT_NONE
    def _run():
        import time as _t
        while True:
            try:
                req = _urllib.Request(
                    f"{agent_core_url}/api/mcp", data=payload,
                    headers={"Content-Type": "application/json"}, method="POST",
                )
                with _urllib.urlopen(req, timeout=3, context=_ctx):
                    pass
                _t.sleep(30)
            except Exception as e:
                print(f"[register] failed: {e}, retrying in 5s")
                _t.sleep(5)
    threading.Thread(target=_run, daemon=True, name="register").start()


def main():
    global _bundle

    network_iface = sys.argv[1] if len(sys.argv) >= 2 else ""
    cfg           = _load_config()
    namespace     = _resolve_namespace(cfg)
    mcp_port      = int(cfg.get("mcp_port", 15703))

    print(f"[bundle] namespace={namespace} mcp_port={mcp_port}")

    # DDS init — try specified interface, fallback to interface holding 192.168.123.x
    dds_ok = False
    ifaces_to_try = [network_iface]
    try:
        import netifaces
        for iface_name in netifaces.interfaces():
            addrs = netifaces.ifaddresses(iface_name).get(netifaces.AF_INET, [])
            for addr in addrs:
                if addr["addr"].startswith("192.168.123."):
                    if iface_name not in ifaces_to_try:
                        ifaces_to_try.append(iface_name)
    except ImportError:
        pass
    ifaces_to_try.append("")  # auto-detect as last resort

    for iface in ifaces_to_try:
        try:
            ChannelFactoryInitialize(0, iface)
            print(f"[bundle] DDS initialized on interface: {iface or '(auto)'}")
            dds_ok = True
            break
        except Exception as e:
            print(f"[bundle] DDS init failed on '{iface}': {e}")
    if not dds_ok:
        print("[bundle] WARNING: DDS unavailable — robot communication disabled, MCP server still starting")

    # NOTE: a fd-1 -> /dev/null shuffle used to live here to "suppress C++ layer
    # stdout". The noise was actually Python `print()` in the vendored SDK, and
    # the shuffle broke the "fd 1 is the docker log" invariant: two buffered
    # writers on one pipe (non-atomic above PIPE_BUF -> torn log records) and
    # every spawned subprocess silently lost stdout. SDK prints are now gated at
    # source (UNITREE_RPC_DEBUG), so no redirection is needed.

    # RPC Proxy — runs SportClient + ObstaclesAvoidClient + VuiClient + VideoClient + MotionSwitcherClient
    # in a subprocess to avoid GIL contention.
    rpc_iface = iface if dds_ok else network_iface
    rpc_proxy = RpcProxy(network_iface=rpc_iface)
    print("[bundle] RpcProxy subprocess started (sport, obstacles_avoid, vui, video, motion_switcher)")

    # ROS2
    rclpy.init()
    executor = rclpy.executors.MultiThreadedExecutor()

    _bundle = Go2DeviceBundle(cfg, namespace, executor, rpc_proxy, network_iface=rpc_iface)
    _bundle.start_all()

    def _spin():
        while rclpy.ok():
            executor.spin_once(timeout_sec=0.1)

    spin_thread = threading.Thread(target=_spin, daemon=True, name="bundle_spin")
    spin_thread.start()

    _start_registration(mcp_port, cfg.get("name", "Unitree Go2"), "driver")

    server = ThreadingHTTPServer(("", mcp_port), make_handler())
    print(f"[bundle] MCP server → http://localhost:{mcp_port}")

    def _shutdown(signum, frame):
        print(f"[bundle] signal {signum}, shutting down")
        _bundle.stop_all()
        rpc_proxy.stop()
        threading.Thread(target=server.shutdown, daemon=True).start()

    signal.signal(signal.SIGTERM, _shutdown)
    signal.signal(signal.SIGINT, _shutdown)

    try:
        server.serve_forever()
    finally:
        _bundle.stop_all()
        rpc_proxy.stop()
        executor.shutdown()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
