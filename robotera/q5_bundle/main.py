#!/usr/bin/env python3
"""
q5_bundle/main.py — RobotEra Q5 只读状态驱动入口。

一个驱动 = 一个 MCP server。本 bundle 按 config.yaml 里启用的卡名自动 import
同名模块并装配（约定：config key == 模块名 == 文件名 == 卡名）。
新增一张卡 = 新建 `<卡名>.py` + 在 config.yaml 打开它，不用改本文件。

所有卡共享同一个只读 ROS2 客户端（Q5SdkClient）。无 rclpy 或无硬件时自动 STUB
（server 仍能起、注册、列 tool）。

用法： python3 main.py   环境变量： CONFIG_PATH / AGENT_CORE_URL
"""

from __future__ import annotations

# Make every log line one atomic, control-character-free write, so concurrent
# writers cannot tear a Docker log record. Must run before anything prints.
try:
    from common import logsafe
    logsafe.install()
except ImportError as _e:  # running outside the container image
    import sys as _sys
    _sys.stderr.write(f"[bundle] logsafe unavailable ({_e}); stdout unprotected\n")


import importlib
import json
import os
import re
import signal
import socket
import sys
import threading
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path

import yaml

from control_contract import prepare_call_args

_HAS_ROS2 = False


def _load_rclpy():
    """Load ROS 2 only in the driver process, never during spawn re-import."""
    global _HAS_ROS2, rclpy
    try:
        import rclpy as _rclpy
        import rclpy.executors
    except Exception:
        _HAS_ROS2 = False
        return None
    rclpy = _rclpy
    _HAS_ROS2 = True
    return _rclpy


def _load_config() -> dict:
    config_path = os.environ.get("CONFIG_PATH", str(Path(__file__).parent / "config.yaml"))
    with open(config_path) as f:
        return yaml.safe_load(f)


def _resolve_namespace(cfg: dict) -> str:
    ns = cfg.get("ros_namespace", "").strip()
    if ns:
        return re.sub(r"[^a-zA-Z0-9_]", "_", ns)
    return re.sub(r"[^a-zA-Z0-9_]", "_", socket.gethostname())


# Cards that drive the base through the shared BaseCommandRouter (base_command.py).
BASE_CARDS = ("base_drive", "loco_relative_move", "loco_servo")


class Q5Bundle:
    """按 config 装配启用的卡片；对外提供 tools 列表与 dispatch。"""

    def __init__(self, cfg, namespace, executor, client, *, bridge=None):
        self._plugins = []
        pc = cfg.get("plugins", {}) or {}
        # base_drive, loco_relative_move, and loco_servo share one cmd_vel
        # publisher and one owner lease; the bundle builds it once and hands it
        # to all base cards.
        router = None
        if any(isinstance(pc.get(c), dict) and pc[c].get("enabled") for c in BASE_CARDS):
            base_cfg = pc.get("base_drive") if isinstance(pc.get("base_drive"), dict) else {}
            try:
                from base_command import (
                    MAX_ANGULAR_Z_RADPS,
                    MAX_LINEAR_X_MPS,
                    create_base_router,
                )

                router = create_base_router(
                    executor,
                    publish_rate=float(base_cfg.get("publish_rate_hz", 10.0)),
                    stop_repetitions=int(base_cfg.get("stop_repetitions", 3)),
                    frame_id=str(base_cfg.get("frame_id", "")),
                    max_linear_x_mps=float(base_cfg.get("max_linear_x_mps", MAX_LINEAR_X_MPS)),
                    max_angular_z_radps=float(base_cfg.get("max_angular_z_radps", MAX_ANGULAR_Z_RADPS)),
                )
            except Exception as e:
                print(f"[bundle] 共享 base router 初始化失败: {e}", flush=True)
        head_cards = frozenset()
        body_router = None
        try:
            from body_command import HEAD_CARDS as head_cards, get_router as get_body_router

            if any(isinstance(pc.get(c), dict) and pc[c].get("enabled") for c in head_cards):
                body_router = get_body_router(client, executor)
        except Exception as e:
            print(f"[bundle] 共享 body router 初始化失败: {e}", flush=True)
        for card, conf in pc.items():
            if not (isinstance(conf, dict) and conf.get("enabled")):
                continue
            if card in BASE_CARDS and router is None:
                print(f"[bundle] 卡 '{card}' 缺少共享 base router，跳过", flush=True)
                continue
            try:
                mod = importlib.import_module(card)
                if card in BASE_CARDS:
                    extra = {"router": router}
                elif card in head_cards and body_router is not None:
                    extra = {"router": body_router}
                    if card == "head_servo" and bridge is not None:
                        extra["bridge"] = bridge
                else:
                    extra = {}
                self._plugins.append(mod.make_plugin(conf, namespace, executor, client, **extra))
            except Exception as e:
                print(f"[bundle] 卡 '{card}' 加载失败，跳过: {e}", flush=True)
        print(f"[bundle] {len(self._plugins)} plugins: {[type(p).__module__ for p in self._plugins]}", flush=True)

    def start_all(self):
        for i, p in enumerate(self._plugins):
            start = getattr(p, "start", None)
            if not callable(start):
                continue
            try:
                start()
            except Exception as e:
                print(f"[bundle] Plugin {i} ({type(p).__module__}) start() FAILED: {e}", flush=True)
        print(f"[bundle] All {len(self._plugins)} plugins started", flush=True)

    def stop_all(self):
        # Stop plugins in reverse load order, matching common.vendor_runtime.DriverBundle.
        for p in reversed(self._plugins):
            stop = getattr(p, "stop", None)
            if not callable(stop):
                continue
            try:
                stop()
            except Exception:
                pass
        print("[bundle] All plugins stopped")

    def action_response_sent(self, action_id: str) -> None:
        """Release cards' ACP completion once the MCP response carrying action_id is sent."""
        if not action_id:
            return
        for p in self._plugins:
            hook = getattr(p, "response_sent", None)
            if not callable(hook):
                continue
            try:
                hook(action_id)
            except Exception as e:
                print(f"[bundle] {type(p).__name__} response hook failed: {e}", flush=True)

    def get_all_tools(self):
        tools = []
        for p in self._plugins:
            tools.extend(p.get_tools() if hasattr(p, "get_tools") else [p.get_tool()])
        return tools

    def dispatch(self, tool_name, args):
        for p in self._plugins:
            for tool_def in (p.get_tools() if hasattr(p, "get_tools") else [p.get_tool()]):
                if tool_def["name"] == tool_name:
                    call_args = prepare_call_args(tool_def, args)
                    action = call_args.pop("action", tool_name)
                    return p.dispatch(action, call_args)
        return None


_bundle = None


def make_handler():
    class Handler(BaseHTTPRequestHandler):
        def log_message(self, fmt, *args):
            msg = fmt % args
            if '"POST /mcp' in msg and "200" in msg:
                return
            # Escape and cap: msg embeds the raw request line, which on host
            # networking is remote-controlled bytes going straight into the
            # Docker log framer (log injection / control-byte corruption).
            safe = msg.encode("unicode_escape").decode("ascii")[:200]
            print(f"[mcp] {self.address_string()} {safe}")

        def _send(self, status, body):
            enc = body.encode()
            self.send_response(status)
            self.send_header("Content-Type", "application/json")
            self.send_header("Content-Length", str(len(enc)))
            self.send_header("Access-Control-Allow-Origin", "*")
            self.send_header("Access-Control-Allow-Methods", "GET, POST, OPTIONS")
            self.send_header("Access-Control-Allow-Headers", "Content-Type, Accept")
            self.end_headers()
            self.wfile.write(enc)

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
            rid = rpc.get("id")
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
                    ok({"protocolVersion": "2024-11-05", "capabilities": {"tools": {}},
                        "serverInfo": {"name": "q5-bundle", "version": "0.1.0"}})
                elif method == "tools/list":
                    ok({"tools": _bundle.get_all_tools()})
                elif method == "tools/call":
                    name = params.get("name", "")
                    args = params.get("arguments") or {}
                    result = _bundle.dispatch(name, args)
                    if result is None:
                        err(-32601, f"Unknown tool: {name}")
                    else:
                        try:
                            ok({"content": [{"type": "text", "text": json.dumps(result)}]})
                        finally:
                            # Same contract as common.vendor_runtime's response gate:
                            # cards hold their ACP completion until this response is out.
                            action_id = result.get("action_id") if isinstance(result, dict) else None
                            notify_sent = getattr(_bundle, "action_response_sent", None)
                            if isinstance(action_id, str) and action_id and callable(notify_sent):
                                notify_sent(action_id)
                else:
                    err(-32601, f"Method not found: {method}")
            except Exception as e:
                err(-32603, str(e))

    return Handler


def _start_registration(mcp_port, name, category):
    import urllib.request as _urllib
    import ssl as _ssl
    agent_core_url = os.environ.get("AGENT_CORE_URL", "https://localhost:15678")
    advertise_host = os.environ.get("MCP_ADVERTISE_HOST", "localhost")
    payload = json.dumps({"name": name, "url": f"http://{advertise_host}:{mcp_port}/mcp", "category": category}).encode()
    _ctx = _ssl.create_default_context()
    _ctx.check_hostname = False
    _ctx.verify_mode = _ssl.CERT_NONE

    def _run():
        import time as _t
        while True:
            try:
                req = _urllib.Request(f"{agent_core_url}/api/mcp", data=payload,
                                      headers={"Content-Type": "application/json"}, method="POST")
                with _urllib.urlopen(req, timeout=3, context=_ctx):
                    pass
                _t.sleep(30)
            except Exception as e:
                print(f"[register] failed: {e}, retrying in 5s")
                _t.sleep(5)

    threading.Thread(target=_run, daemon=True, name="register").start()


def main():
    global _bundle
    _load_rclpy()
    cfg = _load_config()
    namespace = _resolve_namespace(cfg)
    mcp_port = int(cfg.get("mcp_port", 15793))

    print(f"[bundle] namespace={namespace} mcp_port={mcp_port}")

    executor = None
    if _HAS_ROS2:
        try:
            if not rclpy.ok():
                rclpy.init()
            executor = rclpy.executors.MultiThreadedExecutor()
            print("[bundle] ROS2 executor ready")
        except Exception as e:
            print(f"[bundle] ROS2 init 失败，状态卡走 MCP 轮询: {e}")
    else:
        print("[bundle] 未检测到 rclpy，状态卡走 MCP 轮询")

    from q5_sdk_client import Q5SdkClient
    client = Q5SdkClient(cfg.get("joint_state_position_unit", "radians"))
    client.start(executor)
    print(f"[bundle] SDK client started ({'live' if client.available else 'STUB'})")

    # Preserve the verified live PCM/media path while keeping RobotEra's
    # dynamic plugin factory. The bridge owns Domain 42/FastDDS; the bundle
    # process remains on the vendor Q5 domain.
    bridge = None
    camera_worker = None
    camera_forwarder = None
    try:
        from q5_media_bridge import BridgeWorker
        bridge = BridgeWorker(namespace, debug=False)
        bridge.start()
        client.publish_audio = bridge.push_audio
        client.publish_media = bridge.push_media
        client.publish_loco_state = bridge.push_loco_state
        client.publish_laser_scan = bridge.push_laser_scan
        client.configure_speaker = bridge.configure_speaker
        client.pop_speaker_chunk = bridge.pop_speaker_chunk
        client.configure_velocity_input = bridge.configure_velocity_input
        client.clear_velocity_input = bridge.clear_velocity_input
        client.pop_velocity_commands = bridge.pop_velocity_commands
        client.head_servo_bridge = bridge
        print("[bundle] Q5 media/audio bridge started (Domain 42/FastDDS)", flush=True)
    except Exception as exc:
        print(f"[bundle] media/audio bridge unavailable: {exc}", flush=True)

    # Camera subscriptions and NumPy/Pillow work run in a separate ROS2
    # process so D455 processing cannot starve control-card callbacks.
    try:
        from q5_camera_worker import CameraWorker
        camera_configs = {
            "namespace": namespace,
            "joint_state_position_unit": cfg.get("joint_state_position_unit", "radians"),
            "plugins": {
                name: dict(cfg.get("plugins", {}).get(name) or {})
                for name in ("camera_rgb", "camera_depth", "camera_pointcloud")
                if cfg.get("plugins", {}).get(name, {}).get("enabled")
            },
        }
        camera_worker = CameraWorker(camera_configs)
        camera_worker.start()
        client.camera_worker = camera_worker
        # ``drain`` updates CameraWorker's parent-process frame cache before it
        # invokes the sender. Keep it running even if the optional media bridge
        # failed so vision_capture can still take photos and record videos.
        camera_sender = bridge.push_media if bridge is not None else (lambda frame: None)

        def _forward_camera_media():
            while camera_worker and camera_worker._running:
                camera_worker.drain(camera_sender)
                time.sleep(0.005)

        import time
        camera_forwarder = threading.Thread(target=_forward_camera_media,
                                            daemon=True, name="q5_camera_forwarder")
        camera_forwarder.start()
        print("[bundle] Q5 camera worker started", flush=True)
    except Exception as exc:
        print(f"[bundle] camera worker unavailable, using in-process cards: {exc}", flush=True)

    _bundle = Q5Bundle(cfg, namespace, executor, client, bridge=bridge)
    _bundle.start_all()

    if executor is not None:
        def _spin():
            while rclpy.ok():
                executor.spin_once(timeout_sec=0.1)
        threading.Thread(target=_spin, daemon=True, name="bundle_spin").start()

    _start_registration(mcp_port, cfg.get("name", "RobotEra Q5 (Bundle)"), "driver")

    server = ThreadingHTTPServer(("", mcp_port), make_handler())
    print(f"[bundle] MCP server -> http://localhost:{mcp_port}")

    def _shutdown(signum, frame):
        print(f"[bundle] signal {signum}, shutting down")
        _bundle.stop_all()
        if camera_worker is not None:
            camera_worker.stop()
        if bridge is not None:
            bridge.shutdown()
        client.stop()
        threading.Thread(target=server.shutdown, daemon=True).start()

    signal.signal(signal.SIGTERM, _shutdown)
    signal.signal(signal.SIGINT, _shutdown)
    try:
        server.serve_forever()
    finally:
        _bundle.stop_all()
        if camera_worker is not None:
            camera_worker.stop()
        if bridge is not None:
            bridge.shutdown()
        client.stop()
        if executor is not None:
            executor.shutdown()
            rclpy.shutdown()


if __name__ == "__main__":
    main()
