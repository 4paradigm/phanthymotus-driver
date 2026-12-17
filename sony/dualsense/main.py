#!/usr/bin/env python3
"""Independent Sony DualSense PS5 MCP Driver; importing opens no sockets."""

from __future__ import annotations

import asyncio
import ipaddress
import json
import os
import signal
import ssl
from pathlib import Path
from urllib.parse import urlsplit

import yaml
from aiohttp import ClientSession, ClientTimeout, TCPConnector, web

from device import DualSensePlugin


DRIVER_ID = "sony-dualsense-driver"
DRIVER_NAME = "Sony DualSense PS5 Controller"
DRIVER_VERSION = "1.0.0"
MAX_MCP_BODY_BYTES = 65536
PLUGIN_KEY = web.AppKey("plugin", DualSensePlugin)


def _is_loopback_peer(request: web.Request) -> bool:
    peer = request.remote
    if not peer:
        return True  # In-process test client without TCP peer
    try:
        return ipaddress.ip_address(peer).is_loopback
    except ValueError:
        return False


def _json_response(value: dict, status: int = 200) -> web.Response:
    return web.Response(
        status=status,
        text=json.dumps(value, ensure_ascii=False, allow_nan=False),
        content_type="application/json",
    )


def create_app(plugin: DualSensePlugin) -> web.Application:
    """Create the aiohttp MCP + health HTTP application."""
    app = web.Application(client_max_size=MAX_MCP_BODY_BYTES)
    app[PLUGIN_KEY] = plugin

    async def health(_request: web.Request) -> web.Response:
        status = plugin.info()
        return _json_response(
            {
                "status": "ok",
                "driver": DRIVER_ID,
                "state": status["state"],
                "connected": status["connected"],
            }
        )

    async def mcp(request: web.Request) -> web.Response:
        if request.headers.get("Origin") is not None or not _is_loopback_peer(request):
            return _json_response({"error": "local_mcp_only"}, status=403)

        rid = None
        try:
            raw = await request.read()
            if not 0 < len(raw) <= MAX_MCP_BODY_BYTES:
                raise ValueError("invalid_request_size")
            message = json.loads(raw)
            if not isinstance(message, dict):
                raise ValueError("invalid_request")
            rid = message.get("id")
            method = message.get("method")
            params = message.get("params") or {}

            if method == "initialize":
                result = {
                    "protocolVersion": "2024-11-05",
                    "capabilities": {"tools": {}},
                    "serverInfo": {"name": DRIVER_ID, "version": DRIVER_VERSION},
                }
            elif method == "notifications/initialized":
                return _json_response({}, status=200)
            elif method == "tools/list":
                result = {"tools": plugin.get_tools()}
            elif method == "tools/call":
                if params.get("name") != DualSensePlugin.PREFIX:
                    raise ValueError("unknown_tool")
                args = params.get("arguments") or {}
                action = args.get("action", "info")
                # Offload blocking start/stop thread joins so event loop stays responsive
                value = await asyncio.to_thread(plugin.dispatch, action, args)
                if value is None:
                    raise ValueError("unknown_action")
                result = {
                    "content": [
                        {
                            "type": "text",
                            "text": json.dumps(value, ensure_ascii=False, allow_nan=False),
                        }
                    ],
                    "isError": value.get("state") == "error",
                }
            else:
                raise ValueError("unknown_method")

            return _json_response({"jsonrpc": "2.0", "id": rid, "result": result})
        except Exception as exc:
            return _json_response(
                {
                    "jsonrpc": "2.0",
                    "id": rid,
                    "error": {"code": -32000, "message": str(exc)[:240]},
                }
            )

    async def on_shutdown(_app: web.Application) -> None:
        await asyncio.to_thread(plugin.close)

    app.router.add_get("/health", health)
    app.router.add_post("/mcp", mcp)
    app.on_shutdown.append(on_shutdown)
    return app


async def register_loop(stop_event: asyncio.Event, mcp_port: int) -> None:
    """Periodically register this driver with Agent Core."""
    agent = os.environ.get("AGENT_CORE_URL", "https://127.0.0.1:15678").rstrip("/")
    parsed = urlsplit(agent)
    ssl_ctx: ssl.SSLContext | bool = (
        False
        if parsed.hostname in ("127.0.0.1", "localhost", "::1")
        else ssl.create_default_context()
    )
    payload = {
        "id": DRIVER_ID,
        "name": DRIVER_NAME,
        "url": f"http://127.0.0.1:{mcp_port}/mcp",
        "transport": "http",
        "category": "driver",
    }
    headers = {"Content-Type": "application/json"}
    if os.environ.get("ACCESS_TOKEN"):
        headers["Authorization"] = "Bearer " + os.environ["ACCESS_TOKEN"]

    connector = TCPConnector(ssl=ssl_ctx)
    async with ClientSession(connector=connector, trust_env=False) as session:
        logged_unavailable = False
        while not stop_event.is_set():
            try:
                async with session.post(
                    agent + "/api/mcp",
                    json=payload,
                    headers=headers,
                    timeout=ClientTimeout(total=5),
                ) as resp:
                    await resp.read()
                logged_unavailable = False
                wait_s = 30.0
            except Exception:
                if not logged_unavailable:
                    print("[dualsense] Core registration unavailable; retrying", flush=True)
                    logged_unavailable = True
                wait_s = 5.0
            try:
                await asyncio.wait_for(stop_event.wait(), timeout=wait_s)
            except asyncio.TimeoutError:
                pass


def load_config(path: str | Path | None = None) -> dict:
    cfg_path = Path(path or os.environ.get("CONFIG_PATH", Path(__file__).with_name("config.yaml")))
    data = yaml.safe_load(cfg_path.read_text(encoding="utf-8"))
    return data if isinstance(data, dict) else {}


async def _serve(config: dict) -> None:
    mcp_port = int(config.get("mcp_port", 15752))
    plugin = DualSensePlugin(config)
    app = create_app(plugin)
    runner = web.AppRunner(app, access_log=None)
    await runner.setup()
    site = web.TCPSite(runner, "127.0.0.1", mcp_port)
    await site.start()
    print(f"[dualsense] MCP server listening on http://127.0.0.1:{mcp_port}/mcp", flush=True)

    stop_event = asyncio.Event()
    loop = asyncio.get_running_loop()
    for sig in (signal.SIGTERM, signal.SIGINT):
        try:
            loop.add_signal_handler(sig, stop_event.set)
        except NotImplementedError:  # pragma: no cover
            pass

    reg_task = asyncio.create_task(register_loop(stop_event, mcp_port))
    try:
        await stop_event.wait()
    finally:
        stop_event.set()
        reg_task.cancel()
        await asyncio.gather(reg_task, return_exceptions=True)
        await runner.cleanup()


def main() -> None:
    from common import logsafe

    logsafe.install()
    config = load_config()
    asyncio.run(_serve(config))


if __name__ == "__main__":
    main()
