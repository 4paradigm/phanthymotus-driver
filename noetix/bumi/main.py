#!/usr/bin/env python3
"""
drivers/noetix/bumi/main.py — Noetix Bumi-EDU 设备 bundle 统一入口。

读取 config.yaml，按插件配置加载插件，聚合成一个 MCP HTTP server 对外暴露。
驱动启动时自动 start 所有插件，关闭时自动 stop。

用法：
    python3 main.py

环境变量：
    CONFIG_PATH — config.yaml 路径（默认同目录下）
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


import json
import os
import re
import signal
import socket
import subprocess
import sys
import threading
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path

import yaml

from common.vendor_runtime import marked_strings

import rclpy
import rclpy.executors


# ── Config ────────────────────────────────────────────────────────────────────

def _load_config() -> dict:
    config_path = os.environ.get("CONFIG_PATH", str(Path(__file__).parent / "config.yaml"))
    with open(config_path, encoding="utf-8") as f:
        cfg = yaml.safe_load(f)

    # Older mounted files predate the waist card. Supply only its read-only
    # default in memory, preserving explicit opt-outs and other plugin settings.
    plugins = cfg.setdefault("plugins", {})
    waist = plugins.get("waist_control", {})
    if isinstance(waist, dict):
        waist = {"enabled": True, **waist}
        # The retired bench config shipped with simulation preselected.
        if waist.get("backend") == "simulation" and "supported_low_level_bench" in waist:
            waist["backend"] = "read_only"
            print("[bundle] Legacy waist bench configuration: using read_only", flush=True)
        plugins["waist_control"] = waist
    return cfg


def _resolve_namespace(cfg: dict) -> str:
    ns = cfg.get("ros_namespace", "").strip()
    if ns:
        return re.sub(r"[^a-zA-Z0-9_]", "_", ns)
    return re.sub(r"[^a-zA-Z0-9_]", "_", socket.gethostname())


# ── Bundle ────────────────────────────────────────────────────────────────────

# The factory App video-transfer service opens Bumi's RealSense device before
# this driver starts. librealsense then cannot negotiate the RGB+depth profile
# and the camera worker exits with "Couldn't resolve requests". Bumi supports
# either App video transfer or this driver's direct camera Card, not both. The
# service deployment shares the host PID namespace and is privileged, so nsenter
# can invoke the host's systemctl rather than a non-existent systemd here.
_VENDOR_VIDEO_CAPTURE_SERVICE = "noetix-video-capture.service"


def _disable_vendor_video_capture_service(cfg: dict) -> None:
    """Stop and disable the host service that monopolizes the RealSense camera.

    This is best-effort: failing to access the host's systemd must not prevent
    the non-camera Bumi cards from registering. The service name is fixed in
    code instead of accepting an arbitrary command from YAML.
    """
    camera_cfg = cfg.get("plugins", {}).get("camera", {})
    if not camera_cfg.get("enabled", False):
        return
    if not camera_cfg.get("disable_vendor_capture_service", False):
        return

    command = [
        "nsenter", "--target", "1", "--mount", "--",
        "systemctl", "disable", "--now", "--no-ask-password",
        _VENDOR_VIDEO_CAPTURE_SERVICE,
    ]
    try:
        result = subprocess.run(
            command, capture_output=True, text=True, timeout=15, check=False,
        )
    except FileNotFoundError:
        print(
            "[camera] WARNING: nsenter is unavailable; cannot release host "
            f"camera service {_VENDOR_VIDEO_CAPTURE_SERVICE}", flush=True,
        )
        return
    except subprocess.TimeoutExpired:
        print(
            "[camera] WARNING: timed out while releasing host camera service "
            f"{_VENDOR_VIDEO_CAPTURE_SERVICE}", flush=True,
        )
        return

    if result.returncode == 0:
        print(
            "[camera] App video-transfer service stopped and disabled; "
            "Phanthy camera/depth Cards may now use the RealSense directly: "
            f"{_VENDOR_VIDEO_CAPTURE_SERVICE}", flush=True,
        )
        return

    detail = (result.stderr or result.stdout).strip()
    print(
        "[camera] WARNING: could not stop/disable host camera service "
        f"{_VENDOR_VIDEO_CAPTURE_SERVICE} (exit {result.returncode}): {detail}",
        flush=True,
    )

class BumiDeviceBundle:
    def __init__(self, cfg: dict, namespace: str, executor, high_ctrl, media_ctrl):
        self._plugins: list = []
        plugins_cfg = cfg.get("plugins", {})
        camera_plugin = None
        loco_plugin = None
        servo_plugin = None
        # The camera subprocess reads this env var; set it before any plugin can
        # start that subprocess, so the raw RGB-D branch is published only when
        # the visual odometry card is enabled.
        if plugins_cfg.get("visual_odometry", {}).get("enabled", False):
            os.environ["BUMI_VISUAL_ODOMETRY"] = "1"
            os.environ["BUMI_VISUAL_ODOMETRY_MAX_FPS"] = str(
                plugins_cfg["visual_odometry"].get("max_rate_hz", 10))
        else:
            # A stale environment must not keep a configured-off raw branch
            # publishing in the camera child.
            os.environ.pop("BUMI_VISUAL_ODOMETRY", None)
            os.environ.pop("BUMI_VISUAL_ODOMETRY_MAX_FPS", None)
        if plugins_cfg.get("state", {}).get("enabled", False) and high_ctrl is not None:
            from device import StatePlugin
            state_plugin = StatePlugin(plugins_cfg["state"], namespace, executor, high_ctrl)
            self._plugins.append(state_plugin)
            print("[bundle] StatePlugin loaded")

        if plugins_cfg.get("loco", {}).get("enabled", False) and high_ctrl is not None:
            from device import LocoPlugin
            loco_plugin = LocoPlugin(
                plugins_cfg["loco"], namespace, executor, high_ctrl)
            self._plugins.append(loco_plugin)
            print("[bundle] LocoPlugin loaded")

        if (plugins_cfg.get("loco_servo", {}).get("enabled", False)
                and high_ctrl is not None):
            from loco_servo import LocoServoPlugin
            servo_plugin = LocoServoPlugin(
                plugins_cfg["loco_servo"], namespace, executor, high_ctrl,
                # When the call-shaped card is enabled, both paths share its
                # lock/rate limiter and explicit actions preempt the stream.
                loco_plugin=loco_plugin,
            )
            self._plugins.append(servo_plugin)
            print("[bundle] LocoServoPlugin loaded")

        if plugins_cfg.get("mic", {}).get("enabled", False) and media_ctrl is not None:
            from device import MicPlugin
            self._plugins.append(MicPlugin(plugins_cfg["mic"], namespace, executor, media_ctrl))
            print("[bundle] MicPlugin loaded")

        if plugins_cfg.get("sound_direction", {}).get("enabled", False) and media_ctrl is not None:
            from direction_card import SoundDirectionPlugin
            self._plugins.append(SoundDirectionPlugin(
                plugins_cfg["sound_direction"], namespace, executor, media_ctrl))
            print("[bundle] SoundDirectionPlugin loaded")

        if plugins_cfg.get("speaker", {}).get("enabled", False) and media_ctrl is not None:
            from device import SpeakerPlugin
            self._plugins.append(SpeakerPlugin(plugins_cfg["speaker"], namespace, executor, media_ctrl))
            print("[bundle] SpeakerPlugin loaded")

        if plugins_cfg.get("camera", {}).get("enabled", False):
            from device import CameraPlugin
            camera_plugin = CameraPlugin(plugins_cfg["camera"], namespace, executor)
            self._plugins.append(camera_plugin)
            print("[bundle] CameraPlugin loaded")

        if plugins_cfg.get("visual_odometry", {}).get("enabled", False):
            if camera_plugin is None:
                print("[bundle] VisualOdometryPlugin needs plugins.camera.enabled; skipped")
            else:
                from visual_odometry import VisualOdometryPlugin
                self._plugins.append(VisualOdometryPlugin(
                    plugins_cfg["visual_odometry"], namespace, executor,
                    high_ctrl=high_ctrl))
                print("[bundle] VisualOdometryPlugin loaded")

        if plugins_cfg.get("motion_state", {}).get("enabled", False) and high_ctrl is not None:
            from device import MotionStatePlugin
            motion_state_plugin = MotionStatePlugin(
                plugins_cfg["motion_state"], namespace, executor, high_ctrl)
            self._plugins.append(motion_state_plugin)
            print("[bundle] MotionStatePlugin loaded")

        if plugins_cfg.get("vision_capture", {}).get("enabled", False):
            from device import VisionCapturePlugin
            self._plugins.append(VisionCapturePlugin(
                plugins_cfg["vision_capture"], camera_plugin, namespace=namespace,
                executor=executor, mic_enabled=bool(plugins_cfg.get("mic", {}).get("enabled", False)
                                                   and media_ctrl is not None)))
            print("[bundle] VisionCapturePlugin loaded")

        if plugins_cfg.get("live_stream", {}).get("enabled", False):
            from live_stream import LiveStreamPlugin
            self._plugins.append(LiveStreamPlugin(
                plugins_cfg["live_stream"], namespace, executor))
            print("[bundle] LiveStreamPlugin loaded")

        waist_cfg = plugins_cfg.get("waist_control", {})
        if not isinstance(waist_cfg, dict):
            print("[bundle] Invalid waist_control configuration, skipping card", flush=True)
        elif "enabled" in waist_cfg and not isinstance(waist_cfg["enabled"], bool):
            print("[bundle] waist_control.enabled must be a boolean, skipping card", flush=True)
        elif waist_cfg.get("enabled") is True:
            if waist_cfg.get("backend", "read_only") not in ("read_only", "simulation"):
                print("[bundle] Unsupported waist_control backend, skipping card", flush=True)
            else:
                from waist_control import WaistControlPlugin

                def chassis_busy():
                    if loco_plugin is not None and loco_plugin.is_moving():
                        return True
                    return servo_plugin is not None and servo_plugin.is_active()

                self._plugins.append(WaistControlPlugin(
                    waist_cfg, namespace, executor, high_ctrl, chassis_busy=chassis_busy,
                    loco=loco_plugin))
                print("[bundle] WaistControlPlugin loaded")

    def start_all(self) -> None:
        failed = 0
        for i, p in enumerate(self._plugins):
            try:
                if p.start() is False:
                    failed += 1
                    print(f"[bundle] Plugin {i} ({type(p).__name__}) start() FAILED: returned False", flush=True)
            except Exception as e:
                failed += 1
                print(f"[bundle] Plugin {i} ({type(p).__name__}) start() FAILED: {e}", flush=True)
                import traceback
                traceback.print_exc()
        if failed:
            print(f"[bundle] {len(self._plugins) - failed}/{len(self._plugins)} plugins started", flush=True)
        else:
            print(f"[bundle] All {len(self._plugins)} plugins started", flush=True)

    def stop_all(self) -> None:
        # Stop media consumers before tearing down the camera producer.
        for p in reversed(self._plugins):
            p.stop()
        print("[bundle] All plugins stopped")

    def get_all_tools(self) -> list:
        tools = []
        for p in self._plugins:
            if hasattr(p, 'get_tools'):
                tools.extend(p.get_tools())
            else:
                tools.append(p.get_tool())
        return tools

    def dispatch(self, tool_name: str, args: dict) -> dict | None:
        for p in self._plugins:
            plugin_tools = p.get_tools() if hasattr(p, 'get_tools') else [p.get_tool()]
            for tool_def in plugin_tools:
                if tool_def["name"] == tool_name:
                    if tool_def["type"] == "resource":
                        return p.dispatch(tool_name, args)
                    action = args.pop("action", tool_name)
                    args['_tool_name'] = tool_name
                    result = p.dispatch(action, args)
                    return result
        return None

    def action_response_sent(self, action_id):
        for plugin in self._plugins:
            hook = getattr(plugin, "response_sent", None)
            if hook is not None:
                try:
                    hook(action_id)
                except Exception as exc:
                    print(f"[bundle] {type(plugin).__name__} response hook failed: {exc}", flush=True)


# ── MCP HTTP server ───────────────────────────────────────────────────────────

_bundle: BumiDeviceBundle | None = None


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
                        "serverInfo": {"name": "bumi-device-bundle", "version": "1.0.0"},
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
                        for value in marked_strings(result):
                            _bundle.action_response_sent(value)
                else:
                    err(-32601, f"Method not found: {method}")
            except Exception as e:
                import traceback
                traceback.print_exc()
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

    cfg       = _load_config()
    namespace = _resolve_namespace(cfg)
    mcp_port  = int(cfg.get("mcp_port", 15704))

    print(f"[bundle] namespace={namespace} mcp_port={mcp_port}")

    # Must happen before the CameraPlugin creates its RealSense pipeline.
    _disable_vendor_video_capture_service(cfg)

    # ── Initialize Noetix SDK ──
    high_ctrl = None
    media_ctrl = None

    try:
        sys.path.insert(0, "/work/noetix_sdk_bumi/build")
        from highcontrol_py import HighController
        high_ctrl = HighController.instance()

        # init() may block indefinitely if robot is unreachable (GIL held in C++).
        # Use subprocess probe to check if DDS connection is possible first.
        probe_code = (
            "import sys; sys.path.insert(0, '/work/noetix_sdk_bumi/build'); "
            "from highcontrol_py import HighController; "
            "ctrl = HighController.instance(); ctrl.init(); "
            "print('OK')"
        )
        try:
            result = subprocess.run(
                [sys.executable, "-c", probe_code],
                capture_output=True, text=True, timeout=10,
            )
            if "OK" in result.stdout:
                # Probe succeeded, safe to init in main process
                high_ctrl.init()
                print("[bundle] HighController initialized")
            else:
                print(f"[bundle] WARNING: HighController probe failed: {result.stderr.strip()}")
                high_ctrl = None
        except subprocess.TimeoutExpired:
            print("[bundle] WARNING: HighController.init() timed out (robot unreachable?)")
            print("[bundle] MCP server will start without robot connection")
            high_ctrl = None
    except Exception as e:
        print(f"[bundle] WARNING: HighController init failed: {e}")
        high_ctrl = None

    if high_ctrl is not None:
        try:
            from mediacontrol_py import MediaController
            media_ctrl = MediaController.instance()

            probe_code2 = (
                "import sys; sys.path.insert(0, '/work/noetix_sdk_bumi/build'); "
                "from mediacontrol_py import MediaController; "
                "ctrl = MediaController.instance(); ctrl.init(); "
                "print('OK')"
            )
            result = subprocess.run(
                [sys.executable, "-c", probe_code2],
                capture_output=True, text=True, timeout=10,
            )
            if "OK" in result.stdout:
                media_ctrl.init()
                import time
                time.sleep(5)  # Wait for data sync per SDK docs
                print("[bundle] MediaController initialized")
            else:
                print(f"[bundle] MediaController probe failed: {result.stderr.strip()}")
                media_ctrl = None
        except subprocess.TimeoutExpired:
            print("[bundle] MediaController timed out")
            media_ctrl = None
        except Exception as e:
            print(f"[bundle] MediaController unavailable: {e}")
            media_ctrl = None

    # ── ROS2 ──
    rclpy.init()
    executor = rclpy.executors.MultiThreadedExecutor()

    _bundle = BumiDeviceBundle(cfg, namespace, executor, high_ctrl, media_ctrl)
    _bundle.start_all()

    def _spin():
        while rclpy.ok():
            executor.spin_once(timeout_sec=0.1)

    spin_thread = threading.Thread(target=_spin, daemon=True, name="bundle_spin")
    spin_thread.start()

    _start_registration(mcp_port, "Noetix Bumi", "driver")

    server = ThreadingHTTPServer(("", mcp_port), make_handler())
    print(f"[bundle] MCP server → http://localhost:{mcp_port}")

    def _shutdown(signum, frame):
        print(f"[bundle] signal {signum}, shutting down")
        _bundle.stop_all()
        threading.Thread(target=server.shutdown, daemon=True).start()

    signal.signal(signal.SIGTERM, _shutdown)
    signal.signal(signal.SIGINT, _shutdown)

    try:
        server.serve_forever()
    finally:
        _bundle.stop_all()
        executor.shutdown()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
